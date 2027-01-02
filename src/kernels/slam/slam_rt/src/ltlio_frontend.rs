#![forbid(unsafe_code)]

//! Complete LiDAR-Inertial frontend pipeline (`LtlioFrontend`).
//!
//! Orchestrates `ImuProcess`, `lingtu_slam_core::{deskew, voxelizer, ikd_map,
//! correspondence, esekf, elevator}` into a pure safe Rust LTLIO frontend
//! matching `src/localization/ltlio/detail/{LidarPipeline,ESEKF,ElevatorProcess,ElevatorSelfExit}`
//! and `src/localization/ltlio/frontend.cpp`.

use lingtu_slam_core::correspondence::{
    compute_map_point_covariances_aniso_floored, LtSlamLocalizabilityResult, LtSlamMatchParams,
    ScanMatchCache, LT_SLAM_LOCALIZABILITY_OBSERVABLE, LT_SLAM_LOCALIZABILITY_PARTIAL,
    LT_SLAM_LOCALIZABILITY_UNOBSERVABLE,
};
use lingtu_slam_core::deskew::{
    select_timed_points, undistort_scan_points, LtSlamDeskewConfig, LtSlamEndState,
    LtSlamExtrinsic, LtSlamPoint, LtSlamRawTimedPoint,
};
use lingtu_slam_core::dynamic_filter::SphericalDynamicFilter;
use lingtu_slam_core::elevator::{
    apply_zupt_z, mode_exit, DoorDetector, LtSlamDoorConfig, LtSlamSelfExitConfig,
    LtSlamSelfExitFrame, SelfExitMachine, LT_SLAM_ELEV_PHASE_ACCELERATING,
    LT_SLAM_ELEV_PHASE_CONSTANT_SPEED, LT_SLAM_ELEV_PHASE_DECELERATING, LT_SLAM_ELEV_PHASE_IDLE,
    LT_SLAM_ELEV_PHASE_STOP_CHECK,
};
use lingtu_slam_core::esekf::{
    joseph_update, pose6_finalize_cov, pose6_iter_step, quat_conj, quat_mul, quat_normalize,
    skew3, LtSlamEskfState, POSE_DIM, STATE_AZ, STATE_BA, STATE_BW, STATE_DIM, STATE_G, STATE_P,
    STATE_R, STATE_V, STATE_VZ, STATE_Z,
};
use lingtu_slam_core::ikd_map::{IkdMap, LtSlamIkdMapConfig};
use lingtu_slam_core::math::{
    add3, cross3, dot3, mat3_vec, norm3, quat_wxyz_to_rot, row_major_to_mat3, scale3, sub3,
    sym_eigen, transpose3,
};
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
const MAPPING_LOCKOUT_RECOVERY_REJECTIONS: u64 = 10;
const DEGEN_POSE6_REL_EIGEN_THRESH: f64 = 1.0e-3;
const DEGEN_VEL_REL_EIGEN_THRESH: f64 = 0.015;

/// Softly bounds runaway speed along strictly unobservable translation eigenvectors
/// (`lambda_t < 0.015 * lambda_t_max`) without altering accel bias `ba`, gravity `g`,
/// or attitude `q`, preventing `velocity_limit_rejected` reset/lockout spirals in
/// featureless tunnels while leaving normal motion untouched.
fn stabilize_degenerate_motion(
    hth_rm: &[f64; 36],
    state: &mut LtSlamEskfState,
    max_vel_mps: f64,
) {
    if !(max_vel_mps > 0.0) {
        return;
    }
    let mut h_tt = [[0.0_f64; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            h_tt[r][c] = 0.5 * (hth_rm[(r + 3) * 6 + (c + 3)] + hth_rm[(c + 3) * 6 + (r + 3)]);
        }
    }
    let Some((evals, evecs)) = sym_eigen::<3>(&h_tt) else {
        return;
    };
    let max_eval = evals[2];
    if !max_eval.is_finite() || !(max_eval > 0.0) {
        return;
    }
    let thresh = DEGEN_VEL_REL_EIGEN_THRESH * max_eval;
    if evals[0] >= thresh {
        return;
    }

    let soft_cap = 0.55 * max_vel_mps;
    for mode in 0..3 {
        if evals[mode] >= thresh {
            continue;
        }
        let u_w = [evecs[0][mode], evecs[1][mode], evecs[2][mode]];
        let v_cur = dot3(state.v, u_w);
        if v_cur.abs() > soft_cap {
            let target = v_cur.signum() * soft_cap;
            let dv = 0.5 * (target - v_cur);
            state.v = add3(state.v, scale3(u_w, dv));
        }
    }
}

fn build_block_damping_projector(block: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let (evals, evecs) = sym_eigen::<3>(block)?;
    let max_eval = evals[2];
    if !max_eval.is_finite() || !(max_eval > 0.0) {
        return None;
    }
    let thresh = DEGEN_POSE6_REL_EIGEN_THRESH * max_eval;
    if evals[0] >= thresh {
        return None;
    }
    let mut proj = [[0.0_f64; 3]; 3];
    for mode in 0..3 {
        let alpha = (evals[mode].max(0.0) / thresh).clamp(0.0, 1.0);
        if alpha <= 0.0 {
            continue;
        }
        let u = [evecs[0][mode], evecs[1][mode], evecs[2][mode]];
        for r in 0..3 {
            for c in 0..3 {
                proj[r][c] += alpha * u[r] * u[c];
            }
        }
    }
    Some(proj)
}

/// Softly projects out degenerate rotation/translation directions (`lambda < 1e-3 * lambda_max`)
/// before `pose6_iter_step` so noisy grazing returns in open outdoor scenes or featureless
/// corridors cannot drive spurious updates along unobservable DOFs.
fn damp_degenerate_pose6(hth_rm: &[f64; 36], htr: &[f64; 6]) -> ([f64; 36], [f64; 6]) {
    let mut h_rr = [[0.0_f64; 3]; 3];
    let mut h_tt = [[0.0_f64; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            h_rr[r][c] = 0.5 * (hth_rm[r * 6 + c] + hth_rm[c * 6 + r]);
            h_tt[r][c] = 0.5 * (hth_rm[(r + 3) * 6 + (c + 3)] + hth_rm[(c + 3) * 6 + (r + 3)]);
        }
    }
    let pr = build_block_damping_projector(&h_rr);
    let pt = build_block_damping_projector(&h_tt);
    if pr.is_none() && pt.is_none() {
        return (*hth_rm, *htr);
    }
    let eye = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let pr = pr.unwrap_or(eye);
    let pt = pt.unwrap_or(eye);
    let mut p6 = [[0.0_f64; 6]; 6];
    for r in 0..3 {
        for c in 0..3 {
            p6[r][c] = pr[r][c];
            p6[r + 3][c + 3] = pt[r][c];
        }
    }
    let mut ph = [[0.0_f64; 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            let mut acc = 0.0;
            for k in 0..6 {
                acc += p6[r][k] * hth_rm[k * 6 + c];
            }
            ph[r][c] = acc;
        }
    }
    let mut out_h = [0.0_f64; 36];
    for r in 0..6 {
        for c in 0..6 {
            let mut acc = 0.0;
            for k in 0..6 {
                acc += ph[r][k] * p6[k][c];
            }
            out_h[r * 6 + c] = acc;
        }
    }
    let mut out_b = [0.0_f64; 6];
    for r in 0..6 {
        let mut acc = 0.0;
        for k in 0..6 {
            acc += p6[r][k] * htr[k];
        }
        out_b[r] = acc;
    }
    (out_h, out_b)
}

fn bounded_recovery_covariance() -> [f64; STATE_DIM * STATE_DIM] {
    let mut cov = [0.0_f64; STATE_DIM * STATE_DIM];
    let set_block = |cov: &mut [f64; STATE_DIM * STATE_DIM], start: usize, len: usize, val: f64| {
        for i in 0..len {
            let idx = start + i;
            cov[idx * STATE_DIM + idx] = val;
        }
    };
    set_block(&mut cov, STATE_R, 3, 1.0e-2);
    set_block(&mut cov, STATE_P, 3, 2.5e-1);
    set_block(&mut cov, STATE_V, 3, 1.0e-1);
    set_block(&mut cov, STATE_BW, 3, 1.0e-4);
    set_block(&mut cov, STATE_BA, 3, 1.0e-2);
    set_block(&mut cov, STATE_G, 3, 1.0e-3);
    set_block(&mut cov, STATE_Z, 1, 1.0e-3);
    set_block(&mut cov, STATE_VZ, 1, 1.0e-2);
    set_block(&mut cov, STATE_AZ, 1, 1.0e-1);
    cov
}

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
    pub dynamic_filter_enabled: bool,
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
            dynamic_filter_enabled: true,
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
    dynamic_filter: SphericalDynamicFilter,
    scratch_dyn_mask: Vec<bool>,
    scale_voxelizer: ScaleAwareVoxelizer,
    adaptive_voxel_size: f64,
    door_detector: DoorDetector,
    self_exit: SelfExitMachine,
    init_frames_accumulated: usize,
    map_ready: bool,
    attempt_sequence: u64,
    consecutive_rejections: u64,
    previous_rejection_reason: String,
    lockout_recovery_enabled: bool,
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

fn build_voxel_map_config(cfg: &LtlioFrontendConfig) -> VoxelMapConfig {
    let max_layer = cfg.voxel_map_max_layer.clamp(1, 5);
    let root_voxel_size_m = if cfg.voxel_map_enabled {
        cfg.voxel_map_root_size_m
    } else if cfg.map_resolution.is_finite() && cfg.map_resolution > 0.0 {
        let scale = (1usize << ((max_layer - 1) as u32)) as f64;
        (cfg.map_resolution * scale).max(0.5)
    } else {
        cfg.voxel_map_root_size_m
    };
    VoxelMapConfig {
        root_voxel_size_m,
        max_layer,
        max_points_per_cell: cfg.voxel_map_max_points_per_cell,
        plane_fit_rmse_threshold: cfg.plane_fit_rmse_threshold,
        hybrid_enabled: cfg.hybrid_enabled,
        ..VoxelMapConfig::default()
    }
}

impl LtlioFrontend {
    pub fn new(mut cfg: LtlioFrontendConfig) -> Self {
        Self::sync_elevator_flags(&mut cfg);
        let mut ikd_map = IkdMap::new(cfg.ikd_map)
            .unwrap_or_else(|| IkdMap::new(LtSlamIkdMapConfig::default()).expect("default ikd map"));
        let _ = ikd_map.init(cfg.map_resolution);
        let _ = ikd_map.enable_voxel_map(build_voxel_map_config(&cfg));
        let max_scale_leaf = if cfg.scan_resolution > 0.0 {
            (cfg.scan_resolution * 1.4).clamp(0.25, 0.40)
        } else {
            0.35
        };
        let mut scale_cfg = cfg.scale_voxel;
        if cfg.scan_resolution > 0.0 {
            scale_cfg.initial_leaf = cfg.scan_resolution.clamp(0.05, max_scale_leaf);
        }
        let mut scale_voxelizer = ScaleAwareVoxelizer::new(scale_cfg)
            .unwrap_or_else(|| ScaleAwareVoxelizer::new(LtSlamScaleVoxelConfig::default()).expect("default scale voxelizer"));
        scale_voxelizer.set_leaf_bounds(0.05, max_scale_leaf);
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
            dynamic_filter: SphericalDynamicFilter::new(),
            scratch_dyn_mask: Vec::new(),
            scale_voxelizer,
            adaptive_voxel_size,
            door_detector: DoorDetector::new(),
            self_exit: SelfExitMachine::new(300),
            init_frames_accumulated: 0,
            map_ready: false,
            attempt_sequence: 0,
            consecutive_rejections: 0,
            previous_rejection_reason: "none".to_owned(),
            lockout_recovery_enabled: true,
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

    pub fn set_lockout_recovery_enabled(&mut self, enabled: bool) {
        self.lockout_recovery_enabled = enabled;
    }

    pub fn reset(&mut self) {
        self.imu.configure(self.cfg.imu);
        self.ikd_map = IkdMap::new(self.cfg.ikd_map)
            .unwrap_or_else(|| IkdMap::new(LtSlamIkdMapConfig::default()).expect("default ikd map"));
        let _ = self.ikd_map.init(self.cfg.map_resolution);
        let _ = self.ikd_map.enable_voxel_map(build_voxel_map_config(&self.cfg));
        self.match_cache = ScanMatchCache::new();
        self.dynamic_filter.clear();
        let max_scale_leaf = if self.cfg.scan_resolution > 0.0 {
            (self.cfg.scan_resolution * 1.4).clamp(0.25, 0.40)
        } else {
            0.35
        };
        let mut scale_cfg = self.cfg.scale_voxel;
        if self.cfg.scan_resolution > 0.0 {
            scale_cfg.initial_leaf = self.cfg.scan_resolution.clamp(0.05, max_scale_leaf);
        }
        let _ = self.scale_voxelizer.configure(scale_cfg);
        self.scale_voxelizer.set_leaf_bounds(0.05, max_scale_leaf);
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

    /// Applies an atomic, physics-consistent `(bw, ba, g)` calibration update from the
    /// tight-coupled fixed-lag FGO smoother at `stamp_s` and re-integrates buffered tail IMU.
    pub fn apply_fgo_calibration(
        &mut self,
        stamp_s: f64,
        bw: [f64; 3],
        ba: [f64; 3],
        g: [f64; 3],
    ) -> bool {
        if !self.imu.is_initialized()
            || !stamp_s.is_finite()
            || !bw.iter().all(|v| v.is_finite())
            || !ba.iter().all(|v| v.is_finite())
            || !g.iter().all(|v| v.is_finite())
        {
            return false;
        }
        let g_norm_ref = self.imu.gravity_norm();
        let g_norm_new = norm3(g);
        if !(g_norm_ref > 1.0) || (g_norm_new - g_norm_ref).abs() > 0.05 * g_norm_ref {
            return false;
        }
        let Some(mut state) = self.imu.get_state_at_t(stamp_s) else {
            return false;
        };
        if state.in_elevator != 0 {
            return false;
        }
        state.bw = bw;
        state.ba = ba;
        state.g = g;
        self.imu.set_state_at_t(stamp_s, state, false)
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
        let cov_arg = if compute_map_point_covariances_aniso_floored(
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

    fn is_imu_quiet_window(&self, scan_start_s: f64, scan_end_s: f64) -> bool {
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
        let window = self.imu.entries_in_range(scan_start_s - 0.1, scan_end_s);
        if window.is_empty() {
            return false;
        }
        let max_gyr_peak = 3.0 * gyro_thresh;
        let max_acc_peak = 3.0 * acc_thresh;
        let mut sum_gyr_sq = 0.0_f64;
        let mut sum_acc_dev_sq = 0.0_f64;
        let mut sum_gyr_vec = [0.0_f64; 3];
        for (s, raw) in &window {
            let gyr_unbiased = sub3(raw.gyr, s.bw);
            let gyr_norm = norm3(gyr_unbiased);
            let acc_unbiased = sub3(raw.acc, s.ba);
            let g_norm = norm3(s.g).max(1.0e-3);
            let acc_dev = (norm3(acc_unbiased) - g_norm).abs();
            if !gyr_norm.is_finite()
                || !acc_dev.is_finite()
                || gyr_norm > max_gyr_peak
                || acc_dev > max_acc_peak
            {
                return false;
            }
            sum_gyr_sq += gyr_norm * gyr_norm;
            sum_acc_dev_sq += acc_dev * acc_dev;
            sum_gyr_vec = add3(sum_gyr_vec, gyr_unbiased);
        }
        let inv_n = 1.0 / (window.len() as f64);
        let rms_gyr = (sum_gyr_sq * inv_n).sqrt();
        let rms_acc_dev = (sum_acc_dev_sq * inv_n).sqrt();
        let mean_gyr_norm = norm3(scale3(sum_gyr_vec, inv_n));
        rms_gyr <= gyro_thresh && mean_gyr_norm <= gyro_thresh && rms_acc_dev <= acc_thresh
    }

    /// Bounded recovery after sustained rejections in Mapping mode when the 200 Hz IMU
    /// proves the body is quiet/stationary: damp diverged velocity, bound exploded
    /// covariance, and softly re-anchor the local rolling map so updates resume cleanly.
    fn apply_quiet_lockout_recovery(
        &mut self,
        state_t: f64,
        final_state: &mut LtSlamEskfState,
        mapping_pts: &[LtSlamPoint],
    ) {
        let v_norm = norm3(final_state.v);
        if !v_norm.is_finite() {
            final_state.v = [0.0; 3];
        } else if v_norm > 0.25 {
            let target = (v_norm * 0.1).min(0.20);
            final_state.v = scale3(final_state.v, target / v_norm);
        }
        let (fin, pos_d, trace) = cov_checks(&final_state.cov);
        if !fin
            || !pos_d
            || (self.cfg.max_pos_cov_trace > 0.0 && trace > 0.5 * self.cfg.max_pos_cov_trace)
        {
            final_state.cov = bounded_recovery_covariance();
        }
        let mut h = [0.0_f64; 3 * STATE_DIM];
        h[STATE_V] = 1.0;
        h[STATE_DIM + STATE_V + 1] = 1.0;
        h[2 * STATE_DIM + STATE_V + 2] = 1.0;
        let r_vec = [-final_state.v[0], -final_state.v[1], -final_state.v[2]];
        let sigma_v = self.cfg.zupt_vel_sigma_mps.max(0.05);
        let var = sigma_v * sigma_v;
        let r_cov = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, var];
        let _ = joseph_update(final_state, 3, &h, &r_vec, &r_cov);
        let _ = self.imu.set_state_at_t(state_t, *final_state, false);

        let reanchor_window = self.cfg.init_lidar_accum_frames.clamp(2, 5) as u64;
        let offset = (self.consecutive_rejections - MAPPING_LOCKOUT_RECOVERY_REJECTIONS)
            % MAPPING_LOCKOUT_RECOVERY_REJECTIONS;
        if offset < reanchor_window && mapping_pts.len() >= self.cfg.min_effective_points {
            self.dynamic_filter.clear();
            self.last_insert_pos = None;
            self.last_insert_q = None;
            self.insert_into_map(mapping_pts, final_state);
        }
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
        let imu_quiet = self.is_imu_quiet_window(scan_start_s, scan_end_s);

        if vel_ok && disp <= disp_limit && ang_disp <= ang_limit && imu_quiet {
            self.static_frame_count += 1;
            let start = *self.static_start_s.get_or_insert(scan_end_s);
            if self.static_frame_count >= self.cfg.zupt_min_static_frames
                && (scan_end_s - start) >= self.cfg.zupt_min_static_duration_s
            {
                let mut h = [0.0_f64; 6 * STATE_DIM];
                h[STATE_V] = 1.0;
                h[STATE_DIM + STATE_V + 1] = 1.0;
                h[2 * STATE_DIM + STATE_V + 2] = 1.0;
                let mut r_vec = [-state.v[0], -state.v[1], -state.v[2], 0.0, 0.0, 0.0];
                let var_v = self.cfg.zupt_vel_sigma_mps * self.cfg.zupt_vel_sigma_mps;

                // Observe static gravity inclination (`a_meas = R^T(-g) + ba`) alongside
                // ZUPT velocity so stair-accumulated roll/pitch drift levels out on pauses
                // while leaving yaw in the exact nullspace of `[R^T(-g)]_x`.
                let mut meas_dim = 3usize;
                let mut up_b_for_ba: Option<[f64; 3]> = None;
                let window = self.imu.entries_in_range(scan_start_s - 0.1, scan_end_s);
                if !window.is_empty() {
                    let inv_n = 1.0 / (window.len() as f64);
                    let mut acc_mean = [0.0_f64; 3];
                    for (_, raw) in &window {
                        acc_mean = add3(acc_mean, raw.acc);
                    }
                    acc_mean = scale3(acc_mean, inv_n);
                    let g_norm = norm3(state.g);
                    if g_norm.is_finite()
                        && g_norm > 1.0e-3
                        && (norm3(acc_mean) - g_norm).abs() <= 0.35
                    {
                        if let Some(r_wb) = quat_wxyz_to_rot(state.q_wxyz) {
                            let r_bw = transpose3(&r_wb);
                            let up_b = mat3_vec(&r_bw, scale3(state.g, -1.0));
                            let pred = add3(up_b, state.ba);
                            let innov = sub3(acc_mean, pred);
                            if innov.iter().all(|v| v.is_finite()) && norm3(innov) <= 2.5 {
                                let sk = skew3(up_b);
                                for row in 0..3 {
                                    let base = (3 + row) * STATE_DIM;
                                    for col in 0..3 {
                                        h[base + STATE_R + col] = sk[row][col];
                                    }
                                    h[base + STATE_BA + row] = 1.0;
                                    r_vec[3 + row] = innov[row];
                                }
                                meas_dim = 6;
                                up_b_for_ba = Some(up_b);
                            }
                        }
                    }
                }

                let mut r_cov = [0.0_f64; 36];
                if meas_dim == 3 {
                    r_cov[0] = var_v;
                    r_cov[4] = var_v;
                    r_cov[8] = var_v;
                } else {
                    // Conservative 0.20 m/s^2 (~1.1 deg) per quiet frame avoids fighting LiDAR
                    // while converging residual roll/pitch drift to <0.3 deg across pauses.
                    let var_g = 0.20_f64 * 0.20_f64;
                    for i in 0..3 {
                        r_cov[i * 6 + i] = var_v;
                        r_cov[(3 + i) * 6 + (3 + i)] = var_g;
                    }
                }
                if joseph_update(state, meas_dim, &h, &r_vec, &r_cov).is_ok() {
                    // Break the stair-descent `(roll/pitch, ba)` nullspace with a soft zero-mean
                    // prior on the 2D component of `ba` perpendicular to gravity (`u_hat`).
                    // Leaving `ba` along `u_hat` unconstrained preserves immunity to `acc_scale` error.
                    if let Some(up_b) = up_b_for_ba {
                        let u_norm = norm3(up_b);
                        if u_norm > 1.0e-3 {
                            let u_hat = scale3(up_b, 1.0 / u_norm);
                            let ref_axis = if u_hat[0].abs() < 0.9 {
                                [1.0, 0.0, 0.0]
                            } else {
                                [0.0, 1.0, 0.0]
                            };
                            let e1_raw = cross3(u_hat, ref_axis);
                            let e1_norm = norm3(e1_raw);
                            if e1_norm > 1.0e-6 {
                                let e1 = scale3(e1_raw, 1.0 / e1_norm);
                                let e2 = cross3(u_hat, e1);
                                let mut h_ba = [0.0_f64; 2 * STATE_DIM];
                                for col in 0..3 {
                                    h_ba[STATE_BA + col] = e1[col];
                                    h_ba[STATE_DIM + STATE_BA + col] = e2[col];
                                }
                                let r_ba = [-dot3(e1, state.ba), -dot3(e2, state.ba)];
                                let var_ba = 0.20_f64 * 0.20_f64;
                                let r_cov_ba = [var_ba, 0.0, 0.0, var_ba];
                                let _ = joseph_update(state, 2, &h_ba, &r_ba, &r_cov_ba);
                            }
                        }
                    }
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

        // Near-field retention down to 0.20 m in confined spaces is only safe when
        // body_self_filter_box explicitly strips robot chassis/limb hits in body frame.
        let adaptive_near_field =
            self.cfg.scale_aware_sampling_enabled && self.cfg.body_self_filter_box.is_some();
        let intake_blind_m = if adaptive_near_field {
            self.cfg.blind_m.min(0.20)
        } else {
            self.cfg.blind_m
        };
        let deskew_cfg = LtSlamDeskewConfig {
            blind_m: intake_blind_m,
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
        let (sampling_leaf_size_m, sampling_scale_m) = if scale_aware {
            let effective_blind_m = if adaptive_near_field {
                let s = self.scale_voxelizer.last_scale_indicator();
                let t = if s > 0.0 {
                    ((s - 2.5) / 1.5).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                let narrow_min = self.cfg.blind_m.min(0.20);
                narrow_min + t * (self.cfg.blind_m - narrow_min)
            } else {
                self.cfg.blind_m
            };
            let stats = self
                .scale_voxelizer
                .process_points(
                    &selected,
                    scan_end_s,
                    effective_blind_m,
                    &mut mapping_buffer,
                    &mut est_pts,
                )
                .map_err(|e| format!("scale_voxel_failed: {e}"))?;
            mapping_buffer.truncate(stats.mapping_count);
            est_pts.truncate(stats.estimation_count);
            (stats.leaf_size, stats.scale_indicator)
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
            (leaf, 0.0)
        };

        // Strip high-confidence moving obstacles (seen in front of prior background rays across
        // >=2 scans) from IESKF registration and ikd_map insertion while keeping raw deskewed
        // points intact for downstream navd and SaveMap.
        let mut dynamic_filtered_points = 0u64;
        if self.cfg.dynamic_filter_enabled && self.map_ready && prior.in_elevator == 0 {
            let min_keep = self.cfg.min_effective_points.max(24);
            let n_dyn = self.dynamic_filter.classify_lidar_points(
                &est_pts,
                &ext,
                prior.q_wxyz,
                prior.p,
                min_keep,
                &mut self.scratch_dyn_mask,
            );
            if n_dyn > 0 {
                let mut idx = 0usize;
                let mask = &self.scratch_dyn_mask;
                est_pts.retain(|_| {
                    let keep = !mask[idx];
                    idx += 1;
                    keep
                });
                dynamic_filtered_points = n_dyn as u64;
            }
            if scale_aware {
                let n_map_dyn = self.dynamic_filter.classify_lidar_points(
                    &mapping_buffer,
                    &ext,
                    prior.q_wxyz,
                    prior.p,
                    min_keep,
                    &mut self.scratch_dyn_mask,
                );
                if n_map_dyn > 0 {
                    let mut idx = 0usize;
                    let mask = &self.scratch_dyn_mask;
                    mapping_buffer.retain(|_| {
                        let keep = !mask[idx];
                        idx += 1;
                        keep
                    });
                }
            }
        }
        let mapping_pts: &[LtSlamPoint] = if scale_aware {
            mapping_buffer.as_slice()
        } else {
            est_pts.as_slice()
        };

        let mut diag = LtlioLidarUpdateDiagnostics {
            downsampled_points: est_pts.len() as u64,
            dynamic_filtered_points,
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
            if self.cfg.dynamic_filter_enabled && prior.in_elevator == 0 {
                self.dynamic_filter
                    .record_lidar_scan(&selected, &ext, prior.q_wxyz, prior.p);
            }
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
                hybrid_enabled: u8::from(self.cfg.hybrid_enabled && prior.in_elevator == 0),
                correspondence_pruning_enabled: u8::from(self.cfg.correspondence_pruning_enabled),
                kd_research_en: 1,
                _pad: [0; 5],
            };

            let mut rejection: Option<&'static str> = None;
            let mut last_update_x = [0.0_f64; STATE_DIM];
            let mut last_k_x = [0.0_f64; STATE_DIM * POSE_DIM];
            let mut last_iter_p = s_next.cov;
            let mut last_full_p = s_next.cov;
            let mut last_hth_rm = [0.0_f64; 36];
            let mut ran_any_step = false;
            converged = false;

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
                    last_hth_rm = eval.hth_rm;

                    let step_res = if self.cfg.use_pose6_update {
                        let (damped_hth, damped_htr) = damp_degenerate_pose6(&eval.hth_rm, &eval.htr);
                        pose6_iter_step(
                            &prior,
                            &mut s_next,
                            &damped_hth,
                            &damped_htr,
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
                    // Accept IESKF convergence as soon as max pose step < converge_eps
                    // (aligned with FAST-LIO2 use-ikfom.hpp).
                    if max_pose_delta < self.cfg.converge_eps {
                        converged = true;
                        break;
                    }
                    converged = false;
                    match_params.kd_research_en =
                        u8::from(self.cfg.ieskf_rematch_every_iter || iter + 2 >= max_iters);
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

                if rejection.is_none() && prior.in_elevator == 0 {
                    stabilize_degenerate_motion(
                        &last_hth_rm,
                        &mut s_next,
                        self.cfg.max_update_velocity_mps,
                    );
                }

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
                if self.lockout_recovery_enabled
                    && self.consecutive_rejections >= MAPPING_LOCKOUT_RECOVERY_REJECTIONS
                    && final_state.in_elevator == 0
                    && self.is_imu_quiet_window(scan_start_s, scan_end_s)
                {
                    self.apply_quiet_lockout_recovery(state_t, &mut final_state, mapping_pts);
                }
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
                    self.dynamic_filter.clear();
                    self.last_insert_pos = None;
                    self.last_insert_q = None;
                    self.insert_into_map(mapping_pts, &final_state);
                } else if final_state.in_elevator == 0
                    && !(localizability.detected != 0 && !converged)
                    && self.should_insert_map(&final_state)
                {
                    self.insert_into_map(mapping_pts, &final_state);
                }
                if self.cfg.dynamic_filter_enabled && final_state.in_elevator == 0 {
                    self.dynamic_filter.record_lidar_scan(
                        &selected,
                        &ext,
                        final_state.q_wxyz,
                        final_state.p,
                    );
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::PointXyzit;

    // Well-conditioned 6-DoF HTH is untouched; Z-only open-plaza HTH damps degenerate X/Y noise.
    #[test]
    fn degenerate_pose6_damping() {
        let mut healthy_h = [0.0_f64; 36];
        for i in 0..6 {
            healthy_h[i * 6 + i] = 100.0;
        }
        let b = [1.0, -2.0, 3.0, 4.0, -5.0, 6.0];
        let (h_out, b_out) = damp_degenerate_pose6(&healthy_h, &b);
        assert_eq!(h_out, healthy_h);
        assert_eq!(b_out, b);

        // Open plaza: strong Z plane (1000) and roll/pitch (500), tiny noisy grazing X (0.1), 0 Y/yaw.
        let mut degen_h = [0.0_f64; 36];
        degen_h[0] = 500.0;
        degen_h[7] = 500.0;
        degen_h[14] = 0.0; // unobservable yaw
        degen_h[21] = 0.1; // weak grazing X (< 1e-3 * 1000)
        degen_h[28] = 0.0; // unobservable Y
        degen_h[35] = 1000.0; // strong ground Z
        let degen_b = [2.0, -3.0, 5.0, 8.0, 7.0, 9.0];
        let (dh, db) = damp_degenerate_pose6(&degen_h, &degen_b);
        assert!((db[0] - 2.0).abs() < 1e-12);
        assert!((db[1] + 3.0).abs() < 1e-12);
        assert!(db[2].abs() < 1e-12, "unobservable yaw must be zeroed");
        assert!((db[3] - 0.8).abs() < 1e-12, "weak X damped 10x: {}", db[3]);
        assert!(db[4].abs() < 1e-12, "unobservable Y must be zeroed");
        assert!((db[5] - 9.0).abs() < 1e-12, "observable Z must stay exact");
        assert!((dh[35] - 1000.0).abs() < 1e-12);
        assert!(dh[21] < 0.01);
    }

    // 1-DoF tunnel degeneracy freezes accel-bias drift and damps runaway velocity only on the unobservable axis.
    #[test]
    fn degenerate_tunnel_stabilization() {
        let mut hth = [0.0_f64; 36];
        hth[0] = 500.0;
        hth[7] = 500.0;
        hth[14] = 500.0;
        hth[21] = 2.0; // X unobservable (< 0.015 * 1000)
        hth[28] = 1000.0; // Y walls
        hth[35] = 1000.0; // Z floor/ceiling

        let mut prior = LtSlamEskfState::default();
        prior.ba = [0.05, -0.02, 0.01];
        prior.v = [0.9, 0.0, 0.0];
        for i in 0..STATE_DIM {
            prior.cov[i * STATE_DIM + i] = 0.04;
        }

        let mut s_next = prior;
        s_next.ba = [0.25, -0.08, 0.03]; // +0.20 spurious X bias, -0.06 observable Y bias
        s_next.v = [4.6, 0.1, -0.05]; // runaway along degenerate X

        let g_before = s_next.g;
        stabilize_degenerate_motion(&hth, &mut s_next, 5.0);
        assert_eq!(s_next.ba, [0.25, -0.08, 0.03], "ba must not be distorted");
        assert_eq!(s_next.g, g_before, "gravity must not be tilted");
        assert!(s_next.v[0] < 4.5, "runaway X velocity must be damped: {}", s_next.v[0]);
        assert!((s_next.v[1] - 0.1).abs() < 1e-12, "observable Y velocity must stay untouched");
    }

    fn room_frame(stamp_s: f64) -> LidarFrame {
        let mut points = Vec::new();
        for ix in -4..=4 {
            for iy in -4..=4 {
                points.push(PointXyzit {
                    x: ix as f32 * 0.6,
                    y: iy as f32 * 0.6,
                    z: 0.0,
                    intensity: 10.0,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
            }
        }
        for iz in 1..=4 {
            for k in -4..=4 {
                points.push(PointXyzit {
                    x: 2.5,
                    y: k as f32 * 0.5,
                    z: iz as f32 * 0.5,
                    intensity: 10.0,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
                points.push(PointXyzit {
                    x: k as f32 * 0.5,
                    y: 2.5,
                    z: iz as f32 * 0.5,
                    intensity: 10.0,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
            }
        }
        LidarFrame {
            stamp_s,
            frame_id: "lidar".to_owned(),
            points,
        }
    }

    // Sustained Mapping rejections with diverged velocity & escaped map recover cleanly when IMU is quiet.
    #[test]
    fn mapping_lockout_recovery() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.init_lidar_accum_frames = 2;
        cfg.check_livox_tag = false;
        cfg.skip_first = false;
        cfg.use_deskew = false;
        cfg.max_update_velocity_mps = 5.0;
        let mut fe = LtlioFrontend::new(cfg);

        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                az: 9.80665,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        for _ in 0..3 {
            let out = fe.process_scan(&room_frame(t - 0.005)).unwrap();
            assert!(out.update_accepted);
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample {
                    stamp_s: t,
                    az: 9.80665,
                    ..Default::default()
                });
                t += 0.01;
            }
        }
        assert!(fe.is_map_ready());

        // Inject diverged state far from the initial map with runaway velocity (12 m/s).
        let mut diverged = fe.latest_state().unwrap();
        diverged.p = [30.0, 30.0, 0.0];
        diverged.v = [12.0, 0.0, 0.0];
        let latest_t = fe.imu_process().latest_time().unwrap();
        assert!(fe.imu.set_state_at_t(latest_t, diverged, false));

        // Feed quiet stationary IMU + room scans: first 10 reject, 10th triggers bounded recovery,
        // and the next scan accepts cleanly with near-zero velocity.
        let mut recovered = false;
        for _ in 0..14 {
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample {
                    stamp_s: t,
                    az: 9.80665,
                    ..Default::default()
                });
                t += 0.01;
            }
            let out = fe.process_scan(&room_frame(t - 0.005)).unwrap();
            if out.update_accepted {
                recovered = true;
                assert!(norm3(out.state.v) < 0.5, "velocity stayed diverged: {:?}", out.state.v);
                break;
            }
        }
        assert!(recovered, "frontend stayed permanently locked out in Mapping mode");
    }

    // Stationary scan on an existing room map converges on the first < converge_eps step.
    #[test]
    fn ieskf_single_step_convergence() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.init_lidar_accum_frames = 2;
        cfg.check_livox_tag = false;
        cfg.skip_first = false;
        cfg.use_deskew = false;
        let mut fe = LtlioFrontend::new(cfg);

        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                az: 9.80665,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        for _ in 0..2 {
            let out = fe.process_scan(&room_frame(t - 0.005)).unwrap();
            assert!(out.update_accepted);
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample {
                    stamp_s: t,
                    az: 9.80665,
                    ..Default::default()
                });
                t += 0.01;
            }
        }
        assert!(fe.is_map_ready());

        let out = fe.process_scan(&room_frame(t - 0.005)).unwrap();
        assert!(out.update_accepted);
        assert!(out.converged, "expected convergence on single < converge_eps step");
        assert_eq!(out.iter_num, 1, "should break immediately once max_pose_delta < converge_eps");
    }

    // Standing vibration spikes within 3x peak guard keep RMS quiet for ZUPT/lockout recovery,
    // while sustained motion (> RMS thresh) or shock spikes (> 3x peak guard) reject.
    #[test]
    fn quiet_window_tolerates_vibration() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.imu.static_gyro_thresh = 0.05;
        cfg.imu.static_acc_thresh = 0.35;
        let mut fe = LtlioFrontend::new(cfg);

        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                az: 9.80665,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        // Window 1: 20 samples with two brief quadruped servo buzz spikes (1.6x thresh < 3x peak).
        let w1_start = t + 0.1;
        for i in 0..20 {
            let (gz, da) = if i == 5 {
                (0.08, 0.55)
            } else if i == 14 {
                (-0.08, -0.55)
            } else {
                (0.005, 0.02)
            };
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                gz,
                az: 9.80665 + da,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(
            fe.is_imu_quiet_window(w1_start, t),
            "standing servo vibration should pass RMS + 3x peak quiet check"
        );

        // Window 2: sustained rotation above gyro RMS threshold must reject.
        let w2_start = t + 0.1;
        for _ in 0..20 {
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                gz: 0.07,
                az: 9.80665,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(
            !fe.is_imu_quiet_window(w2_start, t),
            "sustained rotation above RMS threshold must not be quiet"
        );

        // Window 3: single shock spike (> 3x acc_thresh) must reject despite low RMS.
        let w3_start = t + 0.1;
        for i in 0..20 {
            let da = if i == 10 { 1.25 } else { 0.0 };
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                az: 9.80665 + da,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(
            !fe.is_imu_quiet_window(w3_start, t),
            "single shock exceeding 3x peak guard must not be quiet"
        );
    }

    // Quiet-window ZUPT gravity observation levels a 4 deg stair-accumulated pitch drift
    // back to <0.5 deg while leaving heading yaw untouched.
    #[test]
    fn zupt_levels_pitched_attitude() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.imu.static_gyro_thresh = 0.05;
        cfg.imu.static_acc_thresh = 0.35;
        cfg.zupt_min_static_frames = 3;
        cfg.zupt_min_static_duration_s = 0.2;
        let mut fe = LtlioFrontend::new(cfg);

        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                az: 9.80665,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        // Inject 4 deg pitch drift + 30 deg yaw with realistic post-stair attitude covariance.
        let mut drifted = fe.latest_state().unwrap();
        let yaw = 30.0_f64.to_radians();
        let pitch = 4.0_f64.to_radians();
        let q_yaw = [ (0.5 * yaw).cos(), 0.0, 0.0, (0.5 * yaw).sin() ];
        let q_pitch = [ (0.5 * pitch).cos(), 0.0, (0.5 * pitch).sin(), 0.0 ];
        drifted.q_wxyz = quat_normalize(quat_mul(q_yaw, q_pitch)).unwrap();
        for i in 0..3 {
            drifted.cov[(STATE_R + i) * STATE_DIM + (STATE_R + i)] = 2.0e-3;
            drifted.cov[(STATE_BA + i) * STATE_DIM + (STATE_BA + i)] = 1.0e-4;
        }
        let latest_t = fe.imu_process().latest_time().unwrap();
        assert!(fe.imu.set_state_at_t(latest_t, drifted, false));

        // Feed quiet upright IMU frames (body actually level on 1F floor) and invoke ZUPT.
        let mut state = drifted;
        for _ in 0..12 {
            let scan_start = t;
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample {
                    stamp_s: t,
                    az: 9.80665,
                    ..Default::default()
                });
                t += 0.01;
            }
            let scan_end = t - 0.01;
            state.time = scan_end;
            let _ = fe.observe_ground_zupt(scan_start, scan_end, scan_end, &mut state);
        }

        let r_wb = quat_wxyz_to_rot(state.q_wxyz).unwrap();
        let tilt_deg = r_wb[2][2].clamp(-1.0, 1.0).acos().to_degrees();
        let yaw_after = r_wb[1][0].atan2(r_wb[0][0]).to_degrees();
        assert!(
            tilt_deg < 0.5,
            "expected ZUPT gravity observation to level 4 deg pitch to <0.5 deg, got {tilt_deg:.3} deg"
        );
        assert!(
            (yaw_after - 30.0).abs() < 0.15,
            "gravity observation must not alter yaw: expected ~30 deg, got {yaw_after:.3} deg"
        );
    }

    // Adversarial: standing still on a real 20 deg slope preserves 20 deg true attitude
    // (never flattens to 0 deg) and pulls a 24 deg drifted pose back to 20.0 deg.
    #[test]
    fn stress_zupt_preserves_20deg_slope() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.imu.static_gyro_thresh = 0.05;
        cfg.imu.static_acc_thresh = 0.35;
        cfg.zupt_min_static_frames = 3;
        cfg.zupt_min_static_duration_s = 0.2;
        let mut fe = LtlioFrontend::new(cfg);

        let g = 9.80665_f64;
        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample { stamp_s: t, az: g, ..Default::default() });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        // True body attitude is pitched +20 deg (nose-down ramp); true body acc = R_true^T * [0, 0, g].
        let true_pitch = 20.0_f64.to_radians();
        let true_acc = [-g * true_pitch.sin(), 0.0, g * true_pitch.cos()];

        // Estimated attitude drifted to +24 deg (+4 deg error on top of the 20 deg slope).
        let drifted_pitch = 24.0_f64.to_radians();
        let mut state = fe.latest_state().unwrap();
        state.q_wxyz = [(0.5 * drifted_pitch).cos(), 0.0, (0.5 * drifted_pitch).sin(), 0.0];
        for i in 0..3 {
            state.cov[(STATE_R + i) * STATE_DIM + (STATE_R + i)] = 2.0e-3;
            state.cov[(STATE_BA + i) * STATE_DIM + (STATE_BA + i)] = 1.0e-4;
        }
        let latest_t = fe.imu_process().latest_time().unwrap();
        assert!(fe.imu.set_state_at_t(latest_t, state, false));

        for _ in 0..14 {
            let scan_start = t;
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample {
                    stamp_s: t,
                    ax: true_acc[0],
                    ay: true_acc[1],
                    az: true_acc[2],
                    ..Default::default()
                });
                t += 0.01;
            }
            let scan_end = t - 0.01;
            state.time = scan_end;
            let _ = fe.observe_ground_zupt(scan_start, scan_end, scan_end, &mut state);
        }

        let r_wb = quat_wxyz_to_rot(state.q_wxyz).unwrap();
        let est_pitch_deg = (-r_wb[2][0]).clamp(-1.0, 1.0).asin().to_degrees();
        assert!(
            (est_pitch_deg - 20.0).abs() < 0.6,
            "expected ZUPT on 20 deg slope to converge to 20.0 deg (not 0 deg!), got {est_pitch_deg:.3} deg"
        );
    }

    // Adversarial: coupled pitch + accelerometer-bias drift (`ba` absorbed 3.5 deg of gravity
    // during violent stair descent: `R^T(-g) + ba == acc_meas`) still recovers if ba is regularized.
    #[test]
    fn stress_zupt_coupled_ba_pitch_nullspace() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.imu.static_gyro_thresh = 0.05;
        cfg.imu.static_acc_thresh = 0.35;
        cfg.zupt_min_static_frames = 3;
        cfg.zupt_min_static_duration_s = 0.2;
        let mut fe = LtlioFrontend::new(cfg);

        let g = 9.80665_f64;
        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample { stamp_s: t, az: g, ..Default::default() });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        // Inject +3.5 deg pitch error AND exact compensating ba so `R^T(-g) + ba == [0, 0, g]`.
        let err_pitch = 3.5_f64.to_radians();
        let mut state = fe.latest_state().unwrap();
        state.q_wxyz = [(0.5 * err_pitch).cos(), 0.0, (0.5 * err_pitch).sin(), 0.0];
        let r_wb = quat_wxyz_to_rot(state.q_wxyz).unwrap();
        let up_b = mat3_vec(&transpose3(&r_wb), [0.0, 0.0, g]);
        state.ba = sub3([0.0, 0.0, g], up_b); // exact nullspace ~[+0.60, 0, +0.02] m/s^2!
        for i in 0..3 {
            state.cov[(STATE_R + i) * STATE_DIM + (STATE_R + i)] = 2.0e-3;
            state.cov[(STATE_BA + i) * STATE_DIM + (STATE_BA + i)] = 2.0e-2;
        }
        let latest_t = fe.imu_process().latest_time().unwrap();
        assert!(fe.imu.set_state_at_t(latest_t, state, false));

        for _ in 0..20 {
            let scan_start = t;
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample { stamp_s: t, az: g, ..Default::default() });
                t += 0.01;
            }
            let scan_end = t - 0.01;
            state.time = scan_end;
            let _ = fe.observe_ground_zupt(scan_start, scan_end, scan_end, &mut state);
        }

        let r_after = quat_wxyz_to_rot(state.q_wxyz).unwrap();
        let tilt_after_deg = r_after[2][2].clamp(-1.0, 1.0).acos().to_degrees();
        assert!(
            tilt_after_deg < 1.2,
            "coupled (pitch + ba) stair nullspace stayed stuck at {tilt_after_deg:.2} deg (ba={:?})",
            state.ba
        );
    }

    // Adversarial: 2% accelerometer scale mismatch + all 4 yaw quadrants (including +/-179 deg
    // branch cut) + elevator lockout must remain finite, non-divergent, and yaw-invariant.
    #[test]
    fn stress_zupt_scale_mismatch_yaws_and_elevator() {
        let g = 9.80665_f64;
        for &yaw_deg in &[-179.0_f64, -90.0, 90.0, 179.0] {
            let mut cfg = LtlioFrontendConfig::default();
            cfg.imu.imu_init_samples = 5;
            cfg.imu.static_gyro_thresh = 0.05;
            cfg.imu.static_acc_thresh = 0.35;
            cfg.zupt_min_static_frames = 3;
            cfg.zupt_min_static_duration_s = 0.2;
            let mut fe = LtlioFrontend::new(cfg);

            let mut t = 1.0_f64;
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample { stamp_s: t, az: g, ..Default::default() });
                t += 0.01;
            }
            let mut state = fe.latest_state().unwrap();
            let y = yaw_deg.to_radians();
            let p = 3.5_f64.to_radians();
            let r = (-2.5_f64).to_radians();
            let qy = [(0.5 * y).cos(), 0.0, 0.0, (0.5 * y).sin()];
            let qp = [(0.5 * p).cos(), 0.0, (0.5 * p).sin(), 0.0];
            let qr = [(0.5 * r).cos(), (0.5 * r).sin(), 0.0, 0.0];
            state.q_wxyz = quat_normalize(quat_mul(quat_mul(qy, qp), qr)).unwrap();
            for i in 0..3 {
                state.cov[(STATE_R + i) * STATE_DIM + (STATE_R + i)] = 2.0e-3;
                state.cov[(STATE_BA + i) * STATE_DIM + (STATE_BA + i)] = 1.0e-3;
            }
            let latest_t = fe.imu_process().latest_time().unwrap();
            assert!(fe.imu.set_state_at_t(latest_t, state, false));

            // Feed quiet IMU with +2% scale error (az = 10.00 m/s^2).
            for _ in 0..14 {
                let scan_start = t;
                for _ in 0..10 {
                    let _ = fe.feed_imu(&ImuSample { stamp_s: t, az: g * 1.02, ..Default::default() });
                    t += 0.01;
                }
                let scan_end = t - 0.01;
                state.time = scan_end;
                let _ = fe.observe_ground_zupt(scan_start, scan_end, scan_end, &mut state);
            }
            let r_wb = quat_wxyz_to_rot(state.q_wxyz).unwrap();
            let tilt_deg = r_wb[2][2].clamp(-1.0, 1.0).acos().to_degrees();
            let yaw_after = r_wb[1][0].atan2(r_wb[0][0]).to_degrees();
            let mut dyaw = (yaw_after - yaw_deg).rem_euclid(360.0);
            if dyaw > 180.0 {
                dyaw -= 360.0;
            }
            assert!(tilt_deg < 0.6, "yaw={yaw_deg}: tilt stayed {tilt_deg:.3} deg");
            assert!(dyaw.abs() < 0.2, "yaw={yaw_deg}: yaw shifted by {dyaw:.3} deg");
            assert!(norm3(state.v) < 0.05, "yaw={yaw_deg}: velocity={:?}", state.v);

            // Elevator lockout: ZUPT must never fire when in_elevator == 1.
            state.in_elevator = 1;
            let q_before = state.q_wxyz;
            assert!(!fe.observe_ground_zupt(t - 0.1, t, t, &mut state));
            assert_eq!(state.q_wxyz, q_before);
        }
    }

    // Chaos fuzz: 50-scan sequence combining gyro spikes (25 rad/s), IMU dropout gap (0.6 s),
    // NaN/Inf LiDAR points, sparse 4-point scan, footstep shocks (+/-4 m/s^2), and quiet pause
    // must never panic, leak NaN into state/covariance, or permanently lock out updates.
    #[test]
    fn stress_frontend_chaos_no_nan_or_lockout() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.init_lidar_accum_frames = 2;
        cfg.check_livox_tag = false;
        cfg.skip_first = false;
        cfg.use_deskew = false;
        let mut fe = LtlioFrontend::new(cfg);

        let g = 9.80665_f64;
        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample { stamp_s: t, az: g, ..Default::default() });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        for step in 0..45usize {
            // Inject 0.6 s IMU gap on step 15 (> max_imu_gap_s=0.25 -> sample safely dropped).
            if step == 15 {
                t += 0.60;
            }
            for k in 0..10 {
                let (gx, az) = if step == 8 && k == 3 {
                    (25.0, g) // gyro spike
                } else if (10..14).contains(&step) {
                    (0.02, g + if k % 2 == 0 { 4.0 } else { -4.0 }) // violent footstep shocks
                } else if step == 18 && k == 2 {
                    (f64::NAN, f64::INFINITY) // corrupt IMU sample
                } else {
                    (0.0, g)
                };
                let _ = fe.feed_imu(&ImuSample { stamp_s: t, gx, az, ..Default::default() });
                t += 0.01;
            }
            let mut frame = room_frame(t - 0.005);
            if step == 12 {
                // Corrupt half the scan with NaN/Inf points.
                for p in frame.points.iter_mut().step_by(2) {
                    p.x = f32::NAN;
                    p.z = f32::INFINITY;
                }
            } else if step == 20 {
                // Starved 4-point scan (< min_effective_points).
                frame.points.truncate(4);
            }
            let _ = fe.process_scan(&frame);
            let st = fe.latest_state().expect("state must survive chaos");
            assert!(st.p.iter().all(|v| v.is_finite()), "step {step}: non-finite p {:?}", st.p);
            assert!(st.v.iter().all(|v| v.is_finite()), "step {step}: non-finite v {:?}", st.v);
            assert!(st.q_wxyz.iter().all(|v| v.is_finite()), "step {step}: non-finite q");
            assert!(st.cov.iter().all(|v| v.is_finite()), "step {step}: non-finite cov");
        }

        // After quiet recovery window, normal scans must accept cleanly.
        let mut accepted_after = false;
        for _ in 0..15 {
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample { stamp_s: t, az: g, ..Default::default() });
                t += 0.01;
            }
            if let Ok(out) = fe.process_scan(&room_frame(t - 0.005)) {
                if out.update_accepted {
                    accepted_after = true;
                    break;
                }
            }
        }
        assert!(accepted_after, "frontend remained permanently locked out after chaos");
    }

    // Pedestrian walking in front of an established room wall must be filtered out of
    // IESKF registration and ikd_map insertion while deskewed_points_lidar stays raw.
    #[test]
    fn dynamic_filter_shields_registration_and_ikd_map() {
        let mut cfg = LtlioFrontendConfig::default();
        cfg.imu.imu_init_samples = 5;
        cfg.init_lidar_accum_frames = 3;
        cfg.check_livox_tag = false;
        cfg.skip_first = false;
        cfg.use_deskew = false;
        cfg.scan_resolution = 0.20;
        let mut fe = LtlioFrontend::new(cfg);

        let mut t = 1.0_f64;
        for _ in 0..10 {
            let _ = fe.feed_imu(&ImuSample {
                stamp_s: t,
                az: 9.80665,
                ..Default::default()
            });
            t += 0.01;
        }
        assert!(fe.is_imu_initialized());

        let build_hall = |stamp_s: f64, person_y: Option<f32>| -> LidarFrame {
            let mut points = Vec::new();
            // Dense 3.0 m back wall at x = 5.0 m, side wall at y = 3.0 m, floor at z = -0.45 m.
            for iy in -18..=18 {
                for iz in -3..=18 {
                    points.push(PointXyzit {
                        x: 5.0,
                        y: iy as f32 * 0.14,
                        z: iz as f32 * 0.14,
                        intensity: 20.0,
                        ..Default::default()
                    });
                }
            }
            for ix in -10..=24 {
                for iz in -3..=10 {
                    points.push(PointXyzit {
                        x: ix as f32 * 0.20,
                        y: 3.0,
                        z: iz as f32 * 0.18,
                        intensity: 20.0,
                        ..Default::default()
                    });
                }
            }
            for ix in -6..=20 {
                for iy in -12..=12 {
                    points.push(PointXyzit {
                        x: ix as f32 * 0.22,
                        y: iy as f32 * 0.22,
                        z: -0.45,
                        intensity: 15.0,
                        ..Default::default()
                    });
                }
            }
            if let Some(py) = person_y {
                for dy in [-0.15_f32, 0.0, 0.15] {
                    for dz in [0.0_f32, 0.22, 0.44, 0.66, 0.88] {
                        points.push(PointXyzit {
                            x: 2.0,
                            y: py + dy,
                            z: dz,
                            intensity: 30.0,
                            ..Default::default()
                        });
                    }
                }
            }
            LidarFrame {
                stamp_s,
                frame_id: "lidar".to_owned(),
                points,
            }
        };

        // 4 static frames warm up ikd_map + spherical depth history.
        for _ in 0..4 {
            let out = fe.process_scan(&build_hall(t - 0.005, None)).unwrap();
            assert!(out.update_accepted);
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample {
                    stamp_s: t,
                    az: 9.80665,
                    ..Default::default()
                });
                t += 0.01;
            }
        }
        assert!(fe.is_map_ready());

        // Pedestrian steps across the hall at x = 2.0 in front of the x = 5.0 wall.
        let mut total_filtered = 0u64;
        for py in [-0.3_f32, 0.0, 0.3] {
            let out = fe.process_scan(&build_hall(t - 0.005, Some(py))).unwrap();
            assert!(out.update_accepted);
            assert!(
                norm3(out.state.p) < 0.08,
                "moving pedestrian must not pull pose: {:?}",
                out.state.p
            );
            total_filtered += out.lidar_update_diag.dynamic_filtered_points;
            // Raw deskewed cloud must still carry the pedestrian for navd MotionLayer.
            let raw_has_person = out
                .deskewed_points_lidar
                .iter()
                .any(|p| (p.x - 2.0).abs() < 0.15 && (p.y - py).abs() < 0.20 && p.z > 0.1);
            assert!(raw_has_person, "deskewed_points_lidar must keep raw returns for navd");
            for _ in 0..10 {
                let _ = fe.feed_imu(&ImuSample {
                    stamp_s: t,
                    az: 9.80665,
                    ..Default::default()
                });
                t += 0.01;
            }
        }
        assert!(
            total_filtered >= 15,
            "expected pedestrian points filtered from IESKF/ikd_map, got {total_filtered}"
        );

        let ghost_pts = fe
            .snapshot_ikd_map()
            .into_iter()
            .filter(|p| (p.x - 2.0).abs() < 0.35 && p.y.abs() < 0.8 && p.z > -0.15)
            .count();
        assert_eq!(
            ghost_pts, 0,
            "ikd_map must stay ghost-free when pedestrians cross an observed corridor"
        );
    }
}
