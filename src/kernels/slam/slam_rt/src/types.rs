#![forbid(unsafe_code)]

//! Core SLAM runtime data types and backend trait ported from
//! `src/localization/slam/cpp/slam.hpp`, `slam.cpp`, and `native_relocalizer.hpp`.

use std::str::FromStr;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Status {
    pub ok: bool,
    pub message: String,
}

impl Default for Status {
    fn default() -> Self {
        Self {
            ok: false,
            message: String::new(),
        }
    }
}

impl Status {
    pub fn ok(message: impl Into<String>) -> Self {
        Self {
            ok: true,
            message: message.into(),
        }
    }

    pub fn ok_default() -> Self {
        Self::ok("ok")
    }

    pub fn error(message: impl Into<String>) -> Self {
        Self {
            ok: false,
            message: message.into(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SlamMode {
    #[default]
    Mapping,
    Localization,
}

impl SlamMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Mapping => "mapping",
            Self::Localization => "localization",
        }
    }
}

impl FromStr for SlamMode {
    type Err = String;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "mapping" => Ok(Self::Mapping),
            "localization" => Ok(Self::Localization),
            other => Err(format!("unsupported SLAM mode: {other}")),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RelocalizationSearch {
    #[default]
    Automatic,
    LocalRecovery,
    Global,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SlamState {
    #[default]
    Unconfigured,
    Initializing,
    Mapping,
    Localizing,
    Tracking,
    Degraded,
    Lost,
    Failed,
}

impl SlamState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Unconfigured => "UNCONFIGURED",
            Self::Initializing => "INITIALIZING",
            Self::Mapping => "MAPPING",
            Self::Localizing => "LOCALIZING",
            Self::Tracking => "TRACKING",
            Self::Degraded => "DEGRADED",
            Self::Lost => "LOST",
            Self::Failed => "FAILED",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SlamConfig {
    pub backend: String,
    pub config_path: String,
    pub map_frame: String,
    pub odom_frame: String,
    pub body_frame: String,
}

impl Default for SlamConfig {
    fn default() -> Self {
        Self {
            backend: "ltlio".to_owned(),
            config_path: String::new(),
            map_frame: "map".to_owned(),
            odom_frame: "odom".to_owned(),
            body_frame: "body".to_owned(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose3d {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
}

impl Default for Pose3d {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        }
    }
}

impl Pose3d {
    pub fn translation(x: f64, y: f64, z: f64) -> Self {
        Self {
            x,
            y,
            z,
            ..Self::default()
        }
    }

    pub fn is_finite(&self) -> bool {
        self.x.is_finite()
            && self.y.is_finite()
            && self.z.is_finite()
            && self.qx.is_finite()
            && self.qy.is_finite()
            && self.qz.is_finite()
            && self.qw.is_finite()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Transform3d {
    pub frame_id: String,
    pub child_frame_id: String,
    pub pose: Pose3d,
}

impl Default for Transform3d {
    fn default() -> Self {
        Self {
            frame_id: "map".to_owned(),
            child_frame_id: "odom".to_owned(),
            pose: Pose3d::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub stamp_s: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
    pub gx: f64,
    pub gy: f64,
    pub gz: f64,
    pub ax: f64,
    pub ay: f64,
    pub az: f64,
}

impl Default for ImuSample {
    fn default() -> Self {
        Self {
            stamp_s: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            gx: 0.0,
            gy: 0.0,
            gz: 0.0,
            ax: 0.0,
            ay: 0.0,
            az: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PointXyzit {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
    pub offset_time_ns: i64,
    pub line: u8,
    pub tag: u8,
}

#[derive(Clone, Debug, PartialEq)]
pub struct LidarFrame {
    pub stamp_s: f64,
    pub frame_id: String,
    pub points: Vec<PointXyzit>,
}

impl Default for LidarFrame {
    fn default() -> Self {
        Self {
            stamp_s: 0.0,
            frame_id: "lidar".to_owned(),
            points: Vec::new(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OdomSample {
    pub stamp_s: f64,
    pub odom_body: Pose3d,
    pub has_velocity: bool,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyTwist {
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub wx: f64,
    pub wy: f64,
    pub wz: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct GnssFixSample {
    pub stamp_s: f64,
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    pub fix_type: i32,
    pub position_covariance: [f64; 9],
    pub num_sat: u32,
    pub num_sat_used: u32,
    pub hdop: f64,
    pub rtcm_age_s: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct GnssHeadingSample {
    pub stamp_s: f64,
    pub yaw_enu_rad: f64,
    pub yaw_std_rad: f64,
    pub heading_deg: f64,
    pub pitch_rad: f64,
    pub baseline_m: f64,
    pub heading_fix_type: i32,
    pub num_sat: u32,
    pub num_sat_used: u32,
    pub rtcm_age_s: f64,
    pub valid: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Cloud {
    pub stamp_s: f64,
    pub frame_id: String,
    pub points: Vec<PointXyzit>,
}

impl Default for Cloud {
    fn default() -> Self {
        Self {
            stamp_s: 0.0,
            frame_id: "map".to_owned(),
            points: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct GnssFusionHealth {
    pub enabled: bool,
    pub alignment_locked: bool,
    pub last_fix_type: String,
    pub last_gnss_age_s: f64,
    pub last_residual_m: f64,
    pub relock_count: i32,
}

impl Default for GnssFusionHealth {
    fn default() -> Self {
        Self {
            enabled: false,
            alignment_locked: false,
            last_fix_type: "NONE".to_owned(),
            last_gnss_age_s: 0.0,
            last_residual_m: 0.0,
            relock_count: 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct LtlioLidarUpdateDiagnostics {
    pub attempted: bool,
    pub accepted: bool,
    pub attempt_sequence: u64,
    pub rejection_reason: String,
    pub previous_rejection_reason: String,
    pub consecutive_rejections: u64,
    pub downsampled_points: u64,
    pub dynamic_filtered_points: u64,
    pub effective_points: u64,
    pub plane_matches: u64,
    pub point_matches: u64,
    pub mapping_points: u64,
    pub sampling_leaf_size_m: f64,
    pub sampling_scale_m: f64,
    pub candidate_translation_m: f64,
    pub candidate_rotation_rad: f64,
    pub candidate_velocity_mps: f64,
    pub candidate_velocity_delta_mps: f64,
    pub max_update_translation_m: f64,
    pub max_update_rotation_rad: f64,
    pub max_update_velocity_mps: f64,
    pub max_update_velocity_delta_mps: f64,
    pub information_ldlt_evaluated: bool,
    pub information_ldlt_decomposition_success: bool,
    pub information_ldlt_positive: bool,
    pub candidate_covariance_evaluated: bool,
    pub candidate_covariance_finite: bool,
    pub candidate_covariance_positive_diagonal: bool,
    pub posterior_covariance_evaluated: bool,
    pub posterior_covariance_finite: bool,
    pub posterior_covariance_positive_diagonal: bool,
}

impl Default for LtlioLidarUpdateDiagnostics {
    fn default() -> Self {
        Self {
            attempted: false,
            accepted: false,
            attempt_sequence: 0,
            rejection_reason: "none".to_owned(),
            previous_rejection_reason: "none".to_owned(),
            consecutive_rejections: 0,
            downsampled_points: 0,
            dynamic_filtered_points: 0,
            effective_points: 0,
            plane_matches: 0,
            point_matches: 0,
            mapping_points: 0,
            sampling_leaf_size_m: 0.0,
            sampling_scale_m: 0.0,
            candidate_translation_m: 0.0,
            candidate_rotation_rad: 0.0,
            candidate_velocity_mps: 0.0,
            candidate_velocity_delta_mps: 0.0,
            max_update_translation_m: 0.0,
            max_update_rotation_rad: 0.0,
            max_update_velocity_mps: 0.0,
            max_update_velocity_delta_mps: 0.0,
            information_ldlt_evaluated: false,
            information_ldlt_decomposition_success: false,
            information_ldlt_positive: false,
            candidate_covariance_evaluated: false,
            candidate_covariance_finite: false,
            candidate_covariance_positive_diagonal: false,
            posterior_covariance_evaluated: false,
            posterior_covariance_finite: false,
            posterior_covariance_positive_diagonal: false,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ElevatorStatus {
    pub mode: String,
    pub phase: String,
    pub active: bool,
    pub height_m: f64,
    pub velocity_mps: f64,
    pub acceleration_mps2: f64,
    pub range_quantile_m: f64,
    pub velocity_variance: f64,
    pub entries: u64,
    pub exits: u64,
}

impl Default for ElevatorStatus {
    fn default() -> Self {
        Self {
            mode: "off".to_owned(),
            phase: "idle".to_owned(),
            active: false,
            height_m: 0.0,
            velocity_mps: 0.0,
            acceleration_mps2: 0.0,
            range_quantile_m: -1.0,
            velocity_variance: 0.0,
            entries: 0,
            exits: 0,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct RelocalizationProgressSnapshot {
    pub active: bool,
    pub phase: String,
    pub progress: f64,
    pub attempt: u32,
    pub elapsed_s: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SlamOutputs {
    pub state: SlamState,
    pub stamp_s: f64,
    pub confidence: f64,
    pub reason: String,

    pub odometry_odom_body: Option<Pose3d>,
    pub state_estimation_at_scan: Option<Pose3d>,
    pub odometry_twist_body: Option<BodyTwist>,
    pub registered_cloud_body: Option<Arc<Cloud>>,
    pub map_cloud_map: Option<Arc<Cloud>>,
    pub saved_map_cloud_map: Option<Arc<Cloud>>,
    pub saved_map_revision: u64,
    pub saved_map_observation_sequence: u64,
    pub global_map_cloud: Option<Arc<Cloud>>,
    pub global_map_revision: u64,
    pub global_map_keyframes: usize,
    pub global_map_registered_keyframes: usize,
    pub global_map_rejected_keyframes: usize,
    pub global_map_dropped_frames: usize,
    pub global_map_loops: usize,
    pub global_map_optimizations: usize,
    pub global_map_optimization_failures: usize,
    pub global_map_busy: bool,
    pub global_map_state: String,
    pub map_odom_tf: Option<Transform3d>,
    pub observation_sequence: u64,
    pub source_epoch: u64,

    pub saved_map_points: i32,
    pub alive: bool,
    pub mode: String,
    pub map_loaded: bool,
    pub map_frame_jump: bool,
    pub map_frame_jump_sequence: u64,
    pub relocalization_supported: bool,
    pub global_relocalization_supported: bool,
    pub saved_map_relocalization_supported: bool,
    pub relocalization_state: String,
    pub relocalization_progress: RelocalizationProgressSnapshot,
    pub last_relocalization_message: String,
    pub relocalization_engine: String,
    pub relocalization_quality: f64,
    pub relocalization_map_body: Option<Pose3d>,
    pub relocalization_refine_backend: String,
    pub relocalization_refine_iterations: i32,
    pub relocalization_refine_inliers: i32,
    pub relocalization_min_inliers: i32,
    pub relocalization_min_evaluated_points: i32,
    pub relocalization_refine_input_points: i32,
    pub relocalization_refine_evaluated_points: i32,
    pub relocalization_refine_support_ratio: f64,
    pub relocalization_refine_overlap_inlier_ratio: f64,
    pub relocalization_refine_converged: bool,
    pub relocalization_refine_pos_cov_trace: f64,

    pub localization_quality: f64,
    pub gnss_fusion_health: GnssFusionHealth,
    pub scene_mode: String,

    pub scan_start_s: f64,
    pub scan_end_s: f64,
    pub last_imu_s: f64,
    pub imu_batch: i32,
    pub sync_wait_count: i32,
    pub imu_rollback_count: i32,
    pub lidar_rollback_count: i32,

    pub imu_buffer: i32,
    pub lidar_buffer: i32,
    pub dropped_lidar_frames: i32,
    pub dropped_imu_frames: i32,

    pub odom_prior_enabled: bool,
    pub odom_prior_active: bool,
    pub odom_prior_age_s: f64,
    pub odom_prior_error_xy_m: f64,
    pub odom_prior_map_points: i32,

    pub ltlio_velocity_x: f64,
    pub ltlio_velocity_y: f64,
    pub ltlio_velocity_z: f64,
    pub ltlio_degeneracy_detected: bool,
    pub ltlio_geometry_available: bool,
    pub ltlio_rotation_scale_m: f64,
    pub ltlio_geometry_eigenvalues: [f64; 6],
    pub ltlio_principal_directions: [[f64; 6]; 6],
    pub ltlio_geometry_categories: [String; 6],
    pub ltlio_geometry_support_ratios: [f64; 6],
    pub ltlio_geometry_update_applied: bool,
    pub ltlio_geometry_guidance: String,
    pub ltlio_degenerate_dof_count: i32,
    pub ltlio_condition_number: f64,
    pub ltlio_min_eigenvalue: f64,
    pub ltlio_max_eigenvalue: f64,
    pub ltlio_effective_ratio: f64,
    pub ltlio_pos_cov_trace: f64,
    pub ltlio_iter_num: i32,
    pub ltlio_converged: bool,
    pub ltlio_lidar_update: LtlioLidarUpdateDiagnostics,
    pub elevator: ElevatorStatus,
}

impl Default for SlamOutputs {
    fn default() -> Self {
        Self {
            state: SlamState::Unconfigured,
            stamp_s: 0.0,
            confidence: 0.0,
            reason: String::new(),
            odometry_odom_body: None,
            state_estimation_at_scan: None,
            odometry_twist_body: None,
            registered_cloud_body: None,
            map_cloud_map: None,
            saved_map_cloud_map: None,
            saved_map_revision: 0,
            saved_map_observation_sequence: 0,
            global_map_cloud: None,
            global_map_revision: 0,
            global_map_keyframes: 0,
            global_map_registered_keyframes: 0,
            global_map_rejected_keyframes: 0,
            global_map_dropped_frames: 0,
            global_map_loops: 0,
            global_map_optimizations: 0,
            global_map_optimization_failures: 0,
            global_map_busy: false,
            global_map_state: "inactive".to_owned(),
            map_odom_tf: None,
            observation_sequence: 0,
            source_epoch: 0,
            saved_map_points: 0,
            alive: false,
            mode: String::new(),
            map_loaded: false,
            map_frame_jump: false,
            map_frame_jump_sequence: 0,
            relocalization_supported: false,
            global_relocalization_supported: false,
            saved_map_relocalization_supported: false,
            relocalization_state: "unsupported".to_owned(),
            relocalization_progress: RelocalizationProgressSnapshot::default(),
            last_relocalization_message: String::new(),
            relocalization_engine: String::new(),
            relocalization_quality: -1.0,
            relocalization_map_body: None,
            relocalization_refine_backend: String::new(),
            relocalization_refine_iterations: -1,
            relocalization_refine_inliers: -1,
            relocalization_min_inliers: 0,
            relocalization_min_evaluated_points: 0,
            relocalization_refine_input_points: 0,
            relocalization_refine_evaluated_points: 0,
            relocalization_refine_support_ratio: -1.0,
            relocalization_refine_overlap_inlier_ratio: -1.0,
            relocalization_refine_converged: false,
            relocalization_refine_pos_cov_trace: -1.0,
            localization_quality: 0.0,
            gnss_fusion_health: GnssFusionHealth::default(),
            scene_mode: "unknown".to_owned(),
            scan_start_s: 0.0,
            scan_end_s: 0.0,
            last_imu_s: 0.0,
            imu_batch: 0,
            sync_wait_count: 0,
            imu_rollback_count: 0,
            lidar_rollback_count: 0,
            imu_buffer: 0,
            lidar_buffer: 0,
            dropped_lidar_frames: 0,
            dropped_imu_frames: 0,
            odom_prior_enabled: false,
            odom_prior_active: false,
            odom_prior_age_s: -1.0,
            odom_prior_error_xy_m: -1.0,
            odom_prior_map_points: 0,
            ltlio_velocity_x: 0.0,
            ltlio_velocity_y: 0.0,
            ltlio_velocity_z: 0.0,
            ltlio_degeneracy_detected: false,
            ltlio_geometry_available: false,
            ltlio_rotation_scale_m: 0.0,
            ltlio_geometry_eigenvalues: [0.0; 6],
            ltlio_principal_directions: [[0.0; 6]; 6],
            ltlio_geometry_categories: std::array::from_fn(|_| String::new()),
            ltlio_geometry_support_ratios: [0.0; 6],
            ltlio_geometry_update_applied: false,
            ltlio_geometry_guidance: "awaiting_lidar_geometry".to_owned(),
            ltlio_degenerate_dof_count: 0,
            ltlio_condition_number: 0.0,
            ltlio_min_eigenvalue: 0.0,
            ltlio_max_eigenvalue: 0.0,
            ltlio_effective_ratio: 0.0,
            ltlio_pos_cov_trace: 0.0,
            ltlio_iter_num: 0,
            ltlio_converged: true,
            ltlio_lidar_update: LtlioLidarUpdateDiagnostics::default(),
            elevator: ElevatorStatus::default(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct MapGeometrySnapshot {
    pub reset_epoch: u64,
    pub graph_revision: u64,
    pub captured_sequence: u64,
    pub frame_id: String,
    pub frozen_dir: String,
    pub keyframe_count: u64,
    pub captured_stamp_ns: i64,
    pub map_body: Pose3d,
    pub sensor_origin_z_m: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LoadedMapMetadata {
    pub bounds_valid: bool,
    pub min_x: f64,
    pub min_y: f64,
    pub min_z: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub max_z: f64,
    pub point_count: usize,
}

/// Monotonic source epoch matching `lingtu::slam::newSourceEpoch()`.
pub fn new_source_epoch() -> u64 {
    const RESET_COUNTER_BITS: u32 = 16;
    static LAST_EPOCH: AtomicU64 = AtomicU64::new(0);

    let now_ms = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis().min(u64::MAX as u128) as u64)
        .unwrap_or(1)
        .max(1);
    let wall_epoch = now_ms.wrapping_shl(RESET_COUNTER_BITS);

    let mut observed = LAST_EPOCH.load(Ordering::Relaxed);
    loop {
        let candidate = wall_epoch.max(observed.saturating_add(1));
        match LAST_EPOCH.compare_exchange_weak(
            observed,
            candidate,
            Ordering::Relaxed,
            Ordering::Relaxed,
        ) {
            Ok(_) => return candidate,
            Err(actual) => observed = actual,
        }
    }
}

pub trait SlamBackend {
    fn configure(&mut self, config: &SlamConfig) -> Status;
    fn set_mode(&mut self, mode: SlamMode, map_path: &str) -> Status;
    fn start_odometry(&mut self) -> Status {
        let st = self.reset();
        if !st.ok {
            return st;
        }
        let st = self.set_mode(SlamMode::Mapping, "");
        if !st.ok {
            return st;
        }
        self.pause_mapping(true)
    }
    fn pause_mapping(&mut self, _paused: bool) -> Status {
        Status::error("mapping_pause_unsupported")
    }
    fn restore_mapping(&mut self, _map_path: &str) -> Status {
        Status::error("mapping_restore_unsupported")
    }
    fn restore_mapping_loaded(&mut self, map_path: &str) -> Status {
        self.restore_mapping(map_path)
    }
    fn set_elevator(&mut self, _active: bool) -> Status {
        Status::error("elevator_unsupported")
    }

    fn feed_imu(&mut self, sample: &ImuSample) -> Status;
    fn feed_lidar(&mut self, frame: &LidarFrame) -> Status;
    fn feed_visual_odom(&mut self, sample: &OdomSample) -> Status;
    fn feed_gnss_fix(&mut self, _sample: &GnssFixSample) -> Status {
        Status::ok_default()
    }
    fn feed_gnss_heading(&mut self, _sample: &GnssHeadingSample) -> Status {
        Status::ok_default()
    }

    fn set_initial_pose(&mut self, pose: &Pose3d) -> Status;
    fn relocalize(&mut self, guess: Option<&Pose3d>, search: RelocalizationSearch) -> Status;

    fn start_relocalize_async(
        &mut self,
        _guess: Option<&Pose3d>,
        _search: RelocalizationSearch,
    ) -> Status {
        Status::error("async_relocalization_unsupported")
    }
    fn poll_relocalize_async(&mut self) -> Option<Status> {
        None
    }
    fn relocalize_async_in_flight(&self) -> bool {
        false
    }
    fn cancel_relocalize_async(&mut self) {}

    fn tick(&mut self) -> Status;
    fn save_map(&mut self, pcd_path: &str) -> Status;
    fn start_save_map_async(&mut self, pcd_path: &str) -> Status {
        self.save_map(pcd_path)
    }
    fn save_map_async_in_flight(&self) -> bool {
        false
    }
    fn poll_save_map_async(&mut self) -> Option<Status> {
        None
    }
    fn load_map(&mut self, pcd_path: &str) -> Status;
    fn start_load_map_async(&mut self, pcd_path: &str) -> Status {
        self.load_map(pcd_path)
    }
    fn load_map_async_in_flight(&self) -> bool {
        false
    }
    fn poll_load_map_async(&mut self) -> Option<Status> {
        None
    }
    fn outputs(&self) -> SlamOutputs;
    fn drain_keyframe_map_updates(&mut self) -> (Vec<Vec<u8>>, Option<Vec<u8>>) {
        (Vec::new(), None)
    }
    fn map_geometry_snapshot(&mut self) -> Option<MapGeometrySnapshot> {
        None
    }
    fn acknowledge_map_geometry(
        &mut self,
        _reset_epoch: u64,
        _graph_revision: u64,
        _applied: bool,
        _message: &str,
    ) {
    }
    fn reset(&mut self) -> Status;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slam_mode_and_state_string_contracts() {
        assert_eq!(SlamMode::Mapping.as_str(), "mapping");
        assert_eq!(SlamMode::Localization.as_str(), "localization");
        assert_eq!("mapping".parse::<SlamMode>(), Ok(SlamMode::Mapping));
        assert_eq!(
            "localization".parse::<SlamMode>(),
            Ok(SlamMode::Localization)
        );
        assert_eq!(
            "nav".parse::<SlamMode>(),
            Err("unsupported SLAM mode: nav".to_owned())
        );

        assert_eq!(SlamState::Unconfigured.as_str(), "UNCONFIGURED");
        assert_eq!(SlamState::Initializing.as_str(), "INITIALIZING");
        assert_eq!(SlamState::Mapping.as_str(), "MAPPING");
        assert_eq!(SlamState::Localizing.as_str(), "LOCALIZING");
        assert_eq!(SlamState::Tracking.as_str(), "TRACKING");
        assert_eq!(SlamState::Degraded.as_str(), "DEGRADED");
        assert_eq!(SlamState::Lost.as_str(), "LOST");
        assert_eq!(SlamState::Failed.as_str(), "FAILED");
    }

    #[test]
    fn source_epoch_is_strictly_monotonic() {
        let a = new_source_epoch();
        let b = new_source_epoch();
        let c = new_source_epoch();
        assert!(a > 0);
        assert!(b > a);
        assert!(c > b);
    }
}
