#![forbid(unsafe_code)]

//! Complete pure-Rust `LtlioBackend` implementing `crate::types::SlamBackend`.
//!
//! Ported from `src/localization/slam/cpp/ltlio.cpp`, composing:
//! - `profile` YAML profile loading & `defaults:` merging
//! - `LtlioFrontend` (IMU + LiDAR ESKF + IkdMap + elevator FSM + localizability)
//! - `OnlineLoopBackend` (pose graph + preview grid + keyframe archive)
//! - `NativeRelocalizer` (`SpatialChunkStore` + `MapIcp` + `GlobalLocalizer`)
//! - `RelocalizationGate` (initial & periodic alignment acceptance checks)

use std::collections::VecDeque;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use lingtu_map_opt_core::se3::{quat_from_rot, LtMapOptPoint};
use lingtu_slam_core::esekf::LtSlamEskfState;
use lingtu_slam_core::math::{
    add3, cross3, mat3_mul, mat3_vec, quat_wxyz_to_rot, row_major_to_mat3, sub3, transpose3,
};

use crate::frames::{compose_poses, inverse_pose};
use crate::gnss_fusion::{
    GnssFusionConfig, GnssFusionEngine, GnssRelocSeed, GnssSaveSnapshot, GnssScanContext,
    FIX_TYPE_RTK_FIXED,
};
use crate::ltlio_frontend::{localizability_category_name, LtlioFrontend, LtlioFrontendConfig};
use crate::ltlio_geometry_json::ltlio_geometry_json;
use crate::map_chunks::{ChunkPoint, SpatialChunkStore};
use crate::map_icp::MapIcp;
use crate::native_relocalizer::{
    Bbs3dGlobalLocalizer, GlobalLocalizer, NativeRelocalizer, NativeRelocalizerConfig,
    RelocalizationProgress, RelocalizeOutcome, UnavailableGlobalLocalizer,
};
use crate::online_fgo::OnlineImuFgo;
use crate::online_loop::{OnlineLoopBackend, OnlineMappingConfig};
use crate::profile::{read_profile, YamlValue};
use crate::relocalization_gate::{
    evaluate_relocalization_gate, RelocalizationGateConfig, RelocalizationGateInput,
};
use crate::types::{
    new_source_epoch, BodyTwist, Cloud, GnssFixSample, GnssHeadingSample, ImuSample, LidarFrame,
    LoadedMapMetadata, MapGeometrySnapshot, OdomSample, PointXyzit, Pose3d,
    RelocalizationProgressSnapshot, RelocalizationSearch, SlamBackend, SlamConfig, SlamMode,
    SlamOutputs, SlamState, Status, Transform3d,
};

const DEFAULT_MAP_BOUNDS_MARGIN_M: f64 = 2.0;
const DEFAULT_MAX_LIDAR_BUFFER: usize = 64;
const DEFAULT_MAX_SENSOR_TIME_JUMP_S: f64 = 5.0;
const SUSTAINED_IMU_ROLLBACK_RESET: u32 = 10;
const SUSTAINED_LIDAR_ROLLBACK_RESET: u32 = 3;

#[derive(Clone, Debug)]
struct BackendRuntimeParams {
    r_bi: [[f64; 3]; 3],
    t_bi: [f64; 3],
    map_bounds_margin_m: f64,
    max_lidar_buffer: usize,
    max_sensor_time_jump_s: f64,
    gnss_fusion: GnssFusionConfig,
}

impl Default for BackendRuntimeParams {
    fn default() -> Self {
        Self {
            r_bi: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t_bi: [0.0; 3],
            map_bounds_margin_m: DEFAULT_MAP_BOUNDS_MARGIN_M,
            max_lidar_buffer: DEFAULT_MAX_LIDAR_BUFFER,
            max_sensor_time_jump_s: DEFAULT_MAX_SENSOR_TIME_JUMP_S,
            gnss_fusion: GnssFusionConfig::default(),
        }
    }
}

fn identity_mat3() -> [[f64; 3]; 3] {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

fn pose_from_rt(r: &[[f64; 3]; 3], t: [f64; 3]) -> Pose3d {
    let q = quat_from_rot(r);
    Pose3d {
        x: t[0],
        y: t[1],
        z: t[2],
        qx: q[1],
        qy: q[2],
        qz: q[3],
        qw: q[0],
    }
}

fn rot_from_pose(pose: &Pose3d) -> [[f64; 3]; 3] {
    quat_wxyz_to_rot([pose.qw, pose.qx, pose.qy, pose.qz]).unwrap_or_else(identity_mat3)
}

struct AsyncRelocalizeJob {
    job_id: u64,
    done: Arc<AtomicBool>,
    cancelled: Arc<AtomicBool>,
    outcome: Arc<Mutex<Option<RelocalizeOutcome>>>,
    global_cancel: Option<Arc<AtomicBool>>,
    handle: Option<JoinHandle<()>>,
    alignment_update: bool,
    odom_body: Pose3d,
    started_at: Instant,
}

struct AsyncSaveJob {
    done: Arc<AtomicBool>,
    result: Arc<Mutex<Option<(Status, usize)>>>,
    handle: Option<JoinHandle<()>>,
    captured_observation_sequence: u64,
}

struct AsyncLoadMapJob {
    done: Arc<AtomicBool>,
    cancel: Arc<AtomicBool>,
    result: Arc<Mutex<Option<Result<NativeRelocalizer, String>>>>,
    handle: Option<JoinHandle<()>>,
    started_at: Instant,
    map_path: PathBuf,
}

pub struct LtlioBackend {
    slam_config: SlamConfig,
    frontend: LtlioFrontend,
    online_fgo: OnlineImuFgo,
    online_loop: OnlineLoopBackend,
    gnss_fusion: GnssFusionEngine,
    relocalizer: Arc<Mutex<NativeRelocalizer>>,
    reloc_cfg_cache: NativeRelocalizerConfig,
    global_localizer_enabled: bool,
    map_icp: Arc<MapIcp>,
    global_cancel: Option<Arc<AtomicBool>>,
    reloc_progress: Arc<RelocalizationProgress>,
    reloc_attempt: u32,
    reloc_job_seq: u64,
    localizing_since: Option<Instant>,
    reloc_gate_cfg: RelocalizationGateConfig,
    track_gate_cfg: RelocalizationGateConfig,
    chunk_size_m: f32,
    min_points_for_chunking: usize,
    configured: bool,
    mode: SlamMode,
    odometry_only: bool,
    mapping_paused: bool,
    pending_relocalized_link: bool,
    last_imu_stamp_s: f64,
    last_lidar_stamp_s: f64,
    consecutive_imu_rollbacks: u32,
    consecutive_lidar_rollbacks: u32,
    imu_samples_since_lidar: i32,
    latest_registered_body: Vec<ChunkPoint>,
    last_map_geometry_revision: u64,
    r_bi: [[f64; 3]; 3],
    t_bi: [f64; 3],
    imu_from_body: Pose3d,
    r_bl: [[f64; 3]; 3],
    t_bl: [f64; 3],
    frontend_anchor: Pose3d,
    frontend_anchored: bool,
    map_bounds_margin_m: f64,
    max_lidar_buffer: usize,
    max_sensor_time_jump_s: f64,
    pending_lidar: VecDeque<LidarFrame>,
    outputs: SlamOutputs,
    async_relocalize: Option<AsyncRelocalizeJob>,
    retired_relocalize_jobs: Vec<AsyncRelocalizeJob>,
    async_save: Option<AsyncSaveJob>,
    async_load_map: Option<AsyncLoadMapJob>,
    retired_load_jobs: Vec<AsyncLoadMapJob>,
}

impl Default for LtlioBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for LtlioBackend {
    fn drop(&mut self) {
        self.cancel_relocalize_async();
        self.cancel_load_map_async();
        for mut job in self.retired_relocalize_jobs.drain(..) {
            if let Some(h) = job.handle.take() {
                let _ = h.join();
            }
        }
        if let Some(mut job) = self.async_save.take() {
            if let Some(h) = job.handle.take() {
                let _ = h.join();
            }
        }
        for mut job in self.retired_load_jobs.drain(..) {
            if let Some(h) = job.handle.take() {
                let _ = h.join();
            }
        }
    }
}

fn state_to_pose(s: &LtSlamEskfState) -> Pose3d {
    Pose3d {
        x: s.p[0],
        y: s.p[1],
        z: s.p[2] + s.z,
        qx: s.q_wxyz[1],
        qy: s.q_wxyz[2],
        qz: s.q_wxyz[3],
        qw: s.q_wxyz[0],
    }
}

fn state_to_body_twist(
    s: &LtSlamEskfState,
    raw_gyro: [f64; 3],
    r_bi: &[[f64; 3]; 3],
    t_bi: [f64; 3],
    frontend_anchor: &Pose3d,
    odom_body: &Pose3d,
) -> BodyTwist {
    let omega_imu = [raw_gyro[0] - s.bw[0], raw_gyro[1] - s.bw[1], raw_gyro[2] - s.bw[2]];
    let angular = mat3_vec(r_bi, omega_imu);
    let r_anchor = rot_from_pose(frontend_anchor);
    let v_world = mat3_vec(&r_anchor, [s.v[0], s.v[1], s.v[2] + s.vz]);
    let r_body = rot_from_pose(odom_body);
    let v_body = sub3(mat3_vec(&transpose3(&r_body), v_world), cross3(angular, t_bi));
    BodyTwist {
        vx: v_body[0],
        vy: v_body[1],
        vz: v_body[2],
        wx: angular[0],
        wy: angular[1],
        wz: angular[2],
    }
}

fn yaml_f64(doc: &YamlValue, key: &str) -> Option<f64> {
    doc.get(key).and_then(YamlValue::as_f64)
}

fn yaml_bool(doc: &YamlValue, key: &str) -> Option<bool> {
    doc.get(key).and_then(YamlValue::as_bool)
}

fn yaml_i64(doc: &YamlValue, key: &str) -> Option<i64> {
    doc.get(key).and_then(YamlValue::as_i64)
}

fn yaml_str<'a>(doc: &'a YamlValue, key: &str) -> Option<&'a str> {
    doc.get(key).and_then(YamlValue::as_str)
}

fn yaml_vec_f64(doc: &YamlValue, key: &str, expected: usize) -> Option<Vec<f64>> {
    let seq = doc.get(key)?.as_seq()?;
    if seq.len() != expected {
        return None;
    }
    let mut out = Vec::with_capacity(expected);
    for item in seq {
        out.push(item.as_f64()?);
    }
    Some(out)
}

fn apply_online_env(om: &mut OnlineMappingConfig, get_env: impl Fn(&str) -> Option<String>) {
    if let Some(raw) = get_env("LINGTU_SLAM_MAX_PATCH_SNAPSHOTS") {
        if let Ok(v) = raw.trim().parse::<usize>() {
            om.max_patch_snapshots = v;
        }
    }
}

fn parse_env_bool(raw: &str) -> Option<bool> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "1" | "true" | "yes" | "on" => Some(true),
        "0" | "false" | "no" | "off" => Some(false),
        _ => None,
    }
}

/// Apply per-robot GNSS physical calibration overrides compiled from `robot.yaml` into `session.env`.
fn apply_gnss_env(gf: &mut GnssFusionConfig, get_env: impl Fn(&str) -> Option<String>) {
    if let Some(raw) = get_env("LINGTU_SLAM_GNSS_ENABLED") {
        if let Some(v) = parse_env_bool(&raw) {
            gf.enabled = v;
        }
    }
    if let Some(raw) = get_env("LINGTU_SLAM_GNSS_ANTENNA_OFFSET_M") {
        let parts: Vec<f64> = raw
            .split(',')
            .filter_map(|p| p.trim().parse::<f64>().ok())
            .filter(|v| v.is_finite())
            .collect();
        if parts.len() == 3 {
            gf.antenna_offset_body_m = [parts[0], parts[1], parts[2]];
        }
    }
    if let Some(raw) = get_env("LINGTU_SLAM_GNSS_BASELINE_LENGTH_M") {
        if let Ok(v) = raw.trim().parse::<f64>() {
            if v.is_finite() && v >= 0.0 {
                gf.baseline_length_nominal_m = v;
            }
        }
    }
    if let Some(raw) = get_env("LINGTU_SLAM_GNSS_BASELINE_LENGTH_TOL_M") {
        if let Ok(v) = raw.trim().parse::<f64>() {
            if v.is_finite() && v > 0.0 {
                gf.baseline_length_tol_m = v;
            }
        }
    }
    if let Some(raw) = get_env("LINGTU_SLAM_GNSS_MAX_RTCM_AGE_S") {
        if let Ok(v) = raw.trim().parse::<f64>() {
            if v.is_finite() && v > 0.0 {
                gf.max_rtcm_age_s = v;
            }
        }
    }
    if let Some(raw) = get_env("LINGTU_SLAM_GNSS_INDOOR_CEILING_GUARD") {
        if let Some(v) = parse_env_bool(&raw) {
            gf.indoor_ceiling_guard = v;
        }
    }
}

fn parse_profile_configs(
    doc: &YamlValue,
) -> (
    LtlioFrontendConfig,
    OnlineMappingConfig,
    NativeRelocalizerConfig,
    RelocalizationGateConfig,
    RelocalizationGateConfig,
    BackendRuntimeParams,
) {
    // Support both resolved profiles (flat keys) and standalone `slam.yaml` files (`slam: { ... }`).
    let doc = doc.get("slam").filter(|v| v.is_map()).unwrap_or(doc);
    let mut fe = LtlioFrontendConfig::default();
    let mut om = OnlineMappingConfig::default();
    let mut reloc = NativeRelocalizerConfig::default();
    let mut rt = BackendRuntimeParams::default();
    let mut gate = RelocalizationGateConfig {
        max_fitness: 0.5,
        min_inliers: 30,
        min_evaluated_points: 100,
        max_pos_cov_trace: 1.0,
        ..RelocalizationGateConfig::default()
    };
    let mut track_gate = RelocalizationGateConfig {
        max_fitness: 0.5,
        min_inliers: 30,
        min_evaluated_points: 100,
        max_pos_cov_trace: 1.0,
        max_alignment_translation_m: 0.60,
        max_alignment_yaw_rad: 8.0_f64.to_radians(),
        max_alignment_tilt_rad: 5.0_f64.to_radians(),
        require_alignment_degeneracy_metrics: true,
    };

    let set_f64 = |d: &YamlValue, k: &str, out: &mut f64| {
        if let Some(v) = yaml_f64(d, k) {
            *out = v;
        }
    };
    let set_pos_f64 = |d: &YamlValue, k: &str, out: &mut f64| {
        if let Some(v) = yaml_f64(d, k).filter(|v| *v > 0.0 && v.is_finite()) {
            *out = v;
        }
    };
    let set_nonneg_f64 = |d: &YamlValue, k: &str, out: &mut f64| {
        if let Some(v) = yaml_f64(d, k).filter(|v| *v >= 0.0 && v.is_finite()) {
            *out = v;
        }
    };
    let set_bool = |d: &YamlValue, k: &str, out: &mut bool| {
        if let Some(v) = yaml_bool(d, k) {
            *out = v;
        }
    };

    if let Some(v) = yaml_i64(doc, "imu_init_num") {
        fe.imu.imu_init_samples = v.max(1) as usize;
    }
    if let Some(v) = yaml_i64(doc, "max_imu_buffer") {
        fe.imu.buffer_capacity = v.max(64) as usize;
    }
    if let Some(v) = yaml_i64(doc, "max_lidar_buffer") {
        rt.max_lidar_buffer = v.max(1) as usize;
    }
    set_pos_f64(doc, "max_imu_gap_s", &mut fe.imu.max_imu_gap_s);
    set_pos_f64(doc, "max_sensor_time_jump_s", &mut rt.max_sensor_time_jump_s);
    set_pos_f64(doc, "acc_scale", &mut fe.imu.acc_scale);
    if let Some(v) = yaml_f64(doc, "time_diff_lidar_to_imu").filter(|v| v.is_finite()) {
        fe.time_diff_lidar_to_imu = v;
    }
    if let Some(v) = yaml_f64(doc, "imu_static_acc_thresh") {
        fe.imu.static_acc_thresh = v.max(0.0);
    }
    if let Some(v) = yaml_f64(doc, "imu_static_gyro_thresh") {
        fe.imu.static_gyro_thresh = v.max(0.0);
    }
    if let Some(r) = yaml_vec_f64(doc, "navigation_body_from_imu_rotation", 9) {
        let mut arr = [0.0_f64; 9];
        arr.copy_from_slice(&r);
        rt.r_bi = row_major_to_mat3(&arr);
    }
    if let Some(t) = yaml_vec_f64(doc, "navigation_body_from_imu_translation", 3) {
        rt.t_bi = [t[0], t[1], t[2]];
    }
    for (key, dst) in [
        ("na", &mut fe.imu.noise.acc_noise_var),
        ("ng", &mut fe.imu.noise.gyro_noise_var),
        ("nba", &mut fe.imu.noise.acc_bias_rw_var),
        ("nbg", &mut fe.imu.noise.gyro_bias_rw_var),
    ] {
        if let Some(v) = yaml_f64(doc, key) {
            *dst = v * v;
        }
    }

    if let Some(r) = yaml_vec_f64(doc, "imu_from_lidar_rotation", 9)
        .or_else(|| yaml_vec_f64(doc, "extrinsic_R", 9))
        .or_else(|| yaml_vec_f64(doc, "r_il", 9))
    {
        fe.imu_from_lidar_rotation.copy_from_slice(&r);
    }
    if let Some(t) = yaml_vec_f64(doc, "imu_from_lidar_translation", 3)
        .or_else(|| yaml_vec_f64(doc, "extrinsic_T", 3))
        .or_else(|| yaml_vec_f64(doc, "t_il", 3))
    {
        fe.imu_from_lidar_translation.copy_from_slice(&t);
    }

    if let Some(v) = yaml_f64(doc, "blind").or_else(|| yaml_f64(doc, "lidar_min_range")) {
        fe.blind_m = v.max(0.0);
    }
    if let Some(v) = yaml_f64(doc, "max_range").or_else(|| yaml_f64(doc, "lidar_max_range")) {
        fe.max_range_m = v.max(fe.blind_m);
    }
    if let Some(b) = yaml_vec_f64(doc, "body_self_filter_box", 6) {
        if b.iter().all(|v| v.is_finite()) && b[0] <= b[1] && b[2] <= b[3] && b[4] <= b[5] {
            fe.body_self_filter_box = Some([b[0], b[1], b[2], b[3], b[4], b[5]]);
        }
    }
    if let Some(v) = yaml_i64(doc, "point_filter_num").or_else(|| yaml_i64(doc, "lidar_filter_num"))
    {
        fe.point_filter_num = v.max(1) as i32;
    }
    set_bool(doc, "check_livox_tag", &mut fe.check_livox_tag);
    set_f64(doc, "scan_resolution", &mut fe.scan_resolution);
    if let Some(v) = yaml_f64(doc, "map_resolution").filter(|v| *v > 0.0) {
        fe.map_resolution = v;
        fe.ikd_map.default_map_resolution = v;
    }
    if let Some(v) = yaml_f64(doc, "det_range").filter(|v| *v > 0.0) {
        fe.det_range_m = v;
        fe.ikd_map.local_map_detect_range = v;
    }
    set_pos_f64(doc, "cube_len", &mut fe.ikd_map.local_map_cube_len);
    set_pos_f64(doc, "move_thresh", &mut fe.ikd_map.local_map_move_threshold);
    if let Some(v) = yaml_i64(doc, "max_map_points").filter(|v| *v > 0) {
        fe.ikd_map.max_map_points = v as usize;
    }
    if let Some(v) = yaml_i64(doc, "max_iteration").or_else(|| yaml_i64(doc, "ieskf_max_iter")) {
        fe.max_iterations = v.max(1) as usize;
    }
    set_bool(doc, "use_pose6_lidar_update", &mut fe.use_pose6_update);
    if let Some(v) = yaml_f64(doc, "lidar_cov_inv").filter(|v| *v > 0.0 && v.is_finite()) {
        fe.lidar_prior_scale = 1.0 / v;
    }
    set_pos_f64(doc, "lidar_prior_scale", &mut fe.lidar_prior_scale);
    set_nonneg_f64(doc, "stationary_thresh", &mut fe.stationary_insert_thresh_m);
    set_pos_f64(doc, "hybrid_point_weight", &mut fe.hybrid_point_weight);
    set_pos_f64(
        doc,
        "hybrid_point_initial_threshold_m",
        &mut fe.hybrid_point_initial_threshold_m,
    );
    set_pos_f64(doc, "plane_fit_rmse_threshold", &mut fe.plane_fit_rmse_threshold);
    set_bool(doc, "voxel_map_enabled", &mut fe.voxel_map_enabled);
    set_pos_f64(doc, "voxel_map_root_size_m", &mut fe.voxel_map_root_size_m);
    if let Some(v) = yaml_i64(doc, "voxel_map_max_layer").filter(|v| (1..=5).contains(v)) {
        fe.voxel_map_max_layer = v as i32;
    }
    if let Some(v) = yaml_i64(doc, "voxel_map_max_points_per_cell").filter(|v| *v >= 6) {
        fe.voxel_map_max_points_per_cell = v as usize;
    }
    set_nonneg_f64(doc, "lidar_range_sigma_m", &mut fe.lidar_range_sigma_m);
    set_nonneg_f64(doc, "lidar_angle_sigma_deg", &mut fe.lidar_angle_sigma_deg);
    set_bool(doc, "ieskf_rematch_every_iter", &mut fe.ieskf_rematch_every_iter);
    if let Some(v) = yaml_i64(doc, "knn").or_else(|| yaml_i64(doc, "near_search_num")) {
        fe.knn = v.max(4) as i32;
        fe.ikd_map.knn = fe.knn;
    }
    if let Some(v) = yaml_i64(doc, "zupt_min_static_frames") {
        fe.zupt_min_static_frames = v.max(1) as usize;
    }
    set_pos_f64(doc, "zupt_sigma_v", &mut fe.zupt_vel_sigma_mps);
    set_bool(
        doc,
        "scale_aware_sampling_enabled",
        &mut fe.scale_aware_sampling_enabled,
    );
    set_bool(doc, "hybrid_enabled", &mut fe.hybrid_enabled);
    set_bool(
        doc,
        "correspondence_pruning_enabled",
        &mut fe.correspondence_pruning_enabled,
    );
    set_nonneg_f64(doc, "max_update_translation_m", &mut fe.max_update_translation_m);
    set_nonneg_f64(doc, "max_update_rotation_rad", &mut fe.max_update_rotation_rad);
    set_nonneg_f64(doc, "max_update_velocity_mps", &mut fe.max_update_velocity_mps);
    set_nonneg_f64(
        doc,
        "max_update_velocity_delta_mps",
        &mut fe.max_update_velocity_delta_mps,
    );
    set_nonneg_f64(doc, "ltlio_max_pos_cov_trace", &mut fe.max_pos_cov_trace);
    if let Some(mode) = yaml_str(doc, "elevator_mode").filter(|m| matches!(*m, "off" | "manual" | "auto")) {
        fe.elevator_mode = mode.to_owned();
    }
    if let Some(entry) = doc.get("elevator_entry") {
        set_f64(entry, "range_m", &mut fe.door_config.dist_threshold);
        set_f64(entry, "hold_s", &mut fe.door_config.time_threshold);
        set_f64(entry, "motion_m", &mut fe.door_config.entry_motion_m);
        set_f64(entry, "cooldown_s", &mut fe.door_config.cooldown_time);
        set_f64(entry, "filter_percent", &mut fe.door_config.filter_percent);
    }

    if let Some(v) = yaml_f64(doc, "relocalization_max_fitness") {
        gate.max_fitness = v;
        track_gate.max_fitness = v;
        if v.is_finite() && v > 0.0 {
            reloc.map_icp.seed_max_mse = v;
        }
    }
    if let Some(v) = yaml_i64(doc, "relocalization_min_inliers") {
        gate.min_inliers = v.max(0) as i32;
        track_gate.min_inliers = gate.min_inliers;
    }
    if let Some(v) = yaml_i64(doc, "relocalization_min_evaluated_points") {
        gate.min_evaluated_points = v.max(0) as i32;
        track_gate.min_evaluated_points = gate.min_evaluated_points;
    }
    if let Some(v) = yaml_f64(doc, "relocalization_max_pos_cov_trace") {
        gate.max_pos_cov_trace = v;
        track_gate.max_pos_cov_trace = v;
    }
    set_f64(
        doc,
        "track_against_map_max_translation_m",
        &mut track_gate.max_alignment_translation_m,
    );
    if let Some(v) = yaml_f64(doc, "track_against_map_max_yaw_deg") {
        track_gate.max_alignment_yaw_rad = v.to_radians();
    }
    if let Some(v) = yaml_f64(doc, "track_against_map_max_tilt_deg") {
        let tilt_rad = v.to_radians();
        track_gate.max_alignment_tilt_rad = tilt_rad;
        gate.max_alignment_tilt_rad = tilt_rad;
    }
    reloc.map_icp.max_refine_tilt_rad = track_gate.max_alignment_tilt_rad;
    set_bool(
        doc,
        "track_against_map_require_degeneracy_metrics",
        &mut track_gate.require_alignment_degeneracy_metrics,
    );

    set_f64(doc, "rough_map_resolution", &mut reloc.map_icp.rough_map_resolution);
    set_f64(doc, "rough_scan_resolution", &mut reloc.map_icp.rough_scan_resolution);
    set_f64(doc, "refine_map_resolution", &mut reloc.map_icp.refine_map_resolution);
    set_f64(doc, "refine_scan_resolution", &mut reloc.map_icp.refine_scan_resolution);
    set_f64(doc, "refine_score_thresh", &mut reloc.map_icp.refine_score_thresh);
    set_pos_f64(doc, "global_relocalization_max_fitness", &mut reloc.global_max_fitness);
    if let Some(v) = yaml_f64(doc, "global_relocalization_min_overlap").filter(|v| (0.0..=1.0).contains(v)) {
        reloc.global_min_overlap = v;
    }
    set_nonneg_f64(doc, "relocalization_scan_max_range_m", &mut reloc.scan_max_range_m);
    if let Some(sec) = doc.get("bbs3d") {
        set_pos_f64(sec, "min_level_res", &mut reloc.bbs3d.min_level_res);
        if let Some(v) = yaml_i64(sec, "max_level").filter(|v| *v >= 0) {
            reloc.bbs3d.max_level = (v as usize).min(10);
        }
        set_nonneg_f64(sec, "trans_search_margin", &mut reloc.bbs3d.trans_search_margin);
        if let Some(v) = yaml_f64(sec, "roll_pitch_margin_rad")
            .or_else(|| yaml_f64(sec, "roll_pitch_margin"))
            .filter(|v| *v >= 0.0 && v.is_finite())
        {
            reloc.bbs3d.roll_pitch_margin = v;
        }
        if let Some(v) = yaml_f64(sec, "score_threshold").filter(|v| (0.0..=1.0).contains(v)) {
            reloc.bbs3d.score_threshold = v;
        }
        set_nonneg_f64(sec, "source_voxel_size", &mut reloc.bbs3d.source_voxel_size);
        set_nonneg_f64(sec, "source_max_range", &mut reloc.bbs3d.source_max_range);
        if let Some(v) = yaml_i64(sec, "timeout_ms").filter(|v| *v >= 0) {
            reloc.bbs3d.timeout_ms = v as u64;
        }
        if let Some(v) = yaml_i64(sec, "num_threads").filter(|v| *v >= 1) {
            reloc.bbs3d.num_threads = (v as usize).min(16);
        }
    }
    if let Ok(raw) = std::env::var("LINGTU_SLAM_THREADS") {
        if let Some(cap) = raw.trim().parse::<usize>().ok().filter(|c| *c >= 1) {
            let capped = cap.min(16);
            reloc.bbs3d.num_threads = reloc.bbs3d.num_threads.min(capped);
            reloc.map_icp.num_threads = reloc.map_icp.num_threads.min(capped as i32);
        }
    }

    set_nonneg_f64(doc, "relocalization_map_bounds_margin_m", &mut rt.map_bounds_margin_m);
    if let Some(v) = yaml_i64(doc, "max_patch_snapshots").filter(|v| *v >= 0) {
        om.max_patch_snapshots = v as usize;
    }
    set_pos_f64(doc, "patch_min_translation_m", &mut om.keyframe_distance_m);
    set_pos_f64(doc, "patch_min_rotation_rad", &mut om.keyframe_angle_rad);
    set_nonneg_f64(doc, "patch_min_interval_s", &mut om.keyframe_min_interval_s);
    set_nonneg_f64(doc, "patch_voxel_m", &mut om.patch_voxel_m);

    if let Some(sec) = doc.get("online_mapping") {
        set_bool(sec, "enabled", &mut om.enabled);
        if let Some(v) = yaml_f64(sec, "keyframe_distance_m") {
            om.keyframe_distance_m = v.max(0.01);
        }
        if let Some(v) = yaml_f64(sec, "keyframe_angle_rad") {
            om.keyframe_angle_rad = v.max(0.01);
        }
        set_pos_f64(sec, "preview_voxel_m", &mut om.preview_voxel_m);
        set_nonneg_f64(sec, "patch_voxel_m", &mut om.patch_voxel_m);
        set_pos_f64(sec, "radius_m", &mut om.online_config.radius_m);
        set_nonneg_f64(sec, "min_time_s", &mut om.online_config.min_time_s);
        if let Some(v) = yaml_i64(sec, "submap_half_window") {
            om.online_config.submap_half_window = v.clamp(0, 100) as i32;
        }
        set_pos_f64(sec, "voxel_m", &mut om.online_config.voxel_m);
        set_pos_f64(sec, "max_fitness", &mut om.online_config.max_fitness);
        set_pos_f64(sec, "correspondence_m", &mut om.online_config.correspondence_m);
        set_pos_f64(sec, "inlier_distance_m", &mut om.online_config.inlier_distance_m);
        if let Some(v) = yaml_f64(sec, "min_overlap").filter(|v| *v > 0.0 && *v <= 1.0) {
            om.online_config.min_overlap = v;
        }
        set_pos_f64(sec, "translation_sigma_m", &mut om.online_config.translation_sigma_m);
        set_pos_f64(sec, "rotation_sigma_rad", &mut om.online_config.rotation_sigma_rad);
        set_pos_f64(sec, "huber_k", &mut om.online_config.huber_k);
        set_pos_f64(sec, "confirm_distance_m", &mut om.online_config.confirm_distance_m);
        set_pos_f64(sec, "consistency_m", &mut om.online_config.consistency_m);
        set_pos_f64(sec, "consistency_rad", &mut om.online_config.consistency_rad);
        if let Some(v) = yaml_i64(sec, "max_patch_snapshots").filter(|v| *v >= 0) {
            om.max_patch_snapshots = v as usize;
        }
        if let Some(var) = yaml_vec_f64(sec, "odom_variance", 6) {
            if var.iter().all(|v| v.is_finite() && *v > 0.0) {
                om.online_config.odom_variance.copy_from_slice(&var);
            }
        }
    }

    if let Some(sec) = doc.get("gnss_fusion") {
        let gf = &mut rt.gnss_fusion;
        set_bool(sec, "enabled", &mut gf.enabled);
        if let Some(off) = yaml_vec_f64(sec, "antenna_offset_m", 3) {
            if off.iter().all(|v| v.is_finite()) {
                gf.antenna_offset_body_m = [off[0], off[1], off[2]];
            }
        }
        set_nonneg_f64(sec, "baseline_length_m", &mut gf.baseline_length_nominal_m);
        set_pos_f64(sec, "baseline_length_tol_m", &mut gf.baseline_length_tol_m);
        set_pos_f64(sec, "max_rtcm_age_s", &mut gf.max_rtcm_age_s);
        set_pos_f64(sec, "max_heading_age_s", &mut gf.max_heading_age_s);
        set_pos_f64(sec, "max_fix_age_s", &mut gf.max_fix_age_s);
        set_pos_f64(sec, "outage_gap_s", &mut gf.outage_gap_s);
        set_pos_f64(sec, "max_delta_pos_err_m", &mut gf.max_delta_pos_err_m);
        set_pos_f64(sec, "z_variance_scale", &mut gf.z_variance_scale);
        set_pos_f64(
            sec,
            "sky_occlusion_elevation_deg",
            &mut gf.sky_occlusion_elevation_deg,
        );
        set_pos_f64(
            sec,
            "max_sky_occlusion_variance_scale",
            &mut gf.max_sky_occlusion_variance_scale,
        );
        set_bool(sec, "indoor_ceiling_guard", &mut gf.indoor_ceiling_guard);
        if let Some(v) = yaml_f64(sec, "indoor_occlusion_threshold").filter(|v| (0.1..=1.0).contains(v)) {
            gf.indoor_occlusion_threshold = v;
        }
        if let Some(v) = yaml_i64(sec, "sliding_window_size").filter(|v| *v >= 3) {
            gf.sliding_window_size = (v as usize).min(60);
        }
        set_pos_f64(sec, "cauchy_delta_m", &mut gf.cauchy_delta_m);
        set_pos_f64(
            sec,
            "max_smooth_trans_step_m",
            &mut gf.max_smooth_trans_step_m,
        );
        if let Some(v) = yaml_f64(sec, "max_smooth_yaw_step_deg").filter(|v| *v > 0.0 && v.is_finite()) {
            gf.max_smooth_yaw_step_rad = v.to_radians();
        }
        set_bool(sec, "mapless_auto_anchor", &mut gf.mapless_auto_anchor);
        set_nonneg_f64(
            sec,
            "reloc_false_lock_veto_m",
            &mut gf.reloc_false_lock_veto_m,
        );
        set_pos_f64(
            sec,
            "min_traj_lock_distance_m",
            &mut gf.min_traj_lock_distance_m,
        );
    }

    (fe, om, reloc, gate, track_gate, rt)
}

fn commit_staged_directory(stage_dir: &Path, target_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(target_dir)
        .map_err(|e| format!("failed to create target map dir {}: {e}", target_dir.display()))?;
    for entry in fs::read_dir(stage_dir)
        .map_err(|e| format!("failed to read staging dir: {e}"))?
        .flatten()
    {
        let src = entry.path();
        let dst = target_dir.join(entry.file_name());
        if dst.is_dir() {
            let _ = fs::remove_dir_all(&dst);
        } else if dst.exists() {
            let _ = fs::remove_file(&dst);
        }
        fs::rename(&src, &dst)
            .map_err(|e| format!("failed to commit {} -> {}: {e}", src.display(), dst.display()))?;
    }
    let _ = fs::remove_dir_all(stage_dir);
    Ok(())
}

impl LtlioBackend {
    pub fn new() -> Self {
        Self::with_global_localizer(Box::new(Bbs3dGlobalLocalizer::default()))
    }

    pub fn with_global_localizer(global_localizer: Box<dyn GlobalLocalizer>) -> Self {
        let reloc_cfg = NativeRelocalizerConfig::default();
        let relocalizer =
            NativeRelocalizer::with_global_localizer(reloc_cfg.clone(), global_localizer);
        let global_localizer_enabled = relocalizer.global_localizer_available();
        let map_icp = Arc::clone(relocalizer.map_icp());
        let global_cancel = relocalizer.global_cancel_flag();
        let reloc_progress = relocalizer.progress_handle();
        let mut om_cfg = OnlineMappingConfig::default();
        apply_online_env(&mut om_cfg, |k| std::env::var(k).ok());
        let online_loop = OnlineLoopBackend::new(om_cfg)
            .expect("default online loop backend");
        let mut outputs = SlamOutputs::default();
        outputs.source_epoch = new_source_epoch();
        outputs.relocalization_supported = true;
        outputs.saved_map_relocalization_supported = true;
        outputs.global_relocalization_supported = global_localizer_enabled;
        outputs.relocalization_state = "unloaded".to_owned();
        let mut backend = Self {
            slam_config: SlamConfig::default(),
            frontend: LtlioFrontend::new(LtlioFrontendConfig::default()),
            online_fgo: OnlineImuFgo::default(),
            online_loop,
            gnss_fusion: GnssFusionEngine::default(),
            relocalizer: Arc::new(Mutex::new(relocalizer)),
            reloc_cfg_cache: reloc_cfg,
            global_localizer_enabled,
            map_icp,
            global_cancel,
            reloc_progress,
            reloc_attempt: 0,
            reloc_job_seq: 0,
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
            consecutive_imu_rollbacks: 0,
            consecutive_lidar_rollbacks: 0,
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
            max_sensor_time_jump_s: DEFAULT_MAX_SENSOR_TIME_JUMP_S,
            pending_lidar: VecDeque::new(),
            outputs,
            async_relocalize: None,
            retired_relocalize_jobs: Vec::new(),
            async_save: None,
            async_load_map: None,
            retired_load_jobs: Vec::new(),
        };
        backend.recompute_extrinsics();
        backend
    }

    fn recompute_extrinsics(&mut self) {
        let body_from_imu = pose_from_rt(&self.r_bi, self.t_bi);
        self.imu_from_body = inverse_pose(&body_from_imu);
        let fe_cfg = self.frontend.config();
        let r_il = row_major_to_mat3(&fe_cfg.imu_from_lidar_rotation);
        self.r_bl = mat3_mul(&self.r_bi, &r_il);
        self.t_bl = add3(self.t_bi, mat3_vec(&self.r_bi, fe_cfg.imu_from_lidar_translation));
        self.frontend.set_body_from_lidar(self.r_bl, self.t_bl);
    }

    fn anchor_frontend_output(&mut self) {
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

    fn body_pose_from_imu_state(&self, state: &LtSlamEskfState) -> Pose3d {
        let raw_body = compose_poses(&state_to_pose(state), &self.imu_from_body);
        compose_poses(&self.frontend_anchor, &raw_body)
    }

    fn transform_lidar_to_body(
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

    fn transform_body_to_map(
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

    fn frame_end_stamp_s(&self, frame: &LidarFrame) -> f64 {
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
            self.global_localizer_enabled = guard.global_localizer_available();
            self.outputs.global_relocalization_supported = self.global_localizer_enabled;
        }
    }

    pub fn configure_frontend(&mut self, cfg: LtlioFrontendConfig) {
        self.frontend.configure(cfg);
        self.recompute_extrinsics();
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
        self.reloc_cfg_cache.chunk_size_m = chunk_size_m;
        self.reloc_cfg_cache.min_points_for_chunking = min_points_for_chunking;
        if let Ok(mut guard) = self.relocalizer.lock() {
            let mut rcfg = guard.config();
            rcfg.map_icp = self.map_icp.config();
            rcfg.chunk_size_m = chunk_size_m;
            rcfg.min_points_for_chunking = min_points_for_chunking;
            self.reloc_cfg_cache = rcfg.clone();
            guard.set_config(rcfg);
        }
    }

    pub fn frontend(&self) -> &LtlioFrontend {
        &self.frontend
    }

    pub fn enable_async_online_loop(&mut self) {
        self.online_loop
            .enable_async_worker(self.slam_config.map_frame.clone());
    }

    pub fn online_loop(&self) -> &OnlineLoopBackend {
        &self.online_loop
    }

    pub fn fgo_solve_count(&self) -> u64 {
        self.online_fgo.solve_count()
    }

    pub fn fgo_feedback_updates(&self) -> u64 {
        self.online_fgo.feedback_updates()
    }

    pub fn fgo_last_tilt_rad(&self) -> f64 {
        self.online_fgo.last_tilt_rad()
    }

    pub fn fgo_last_biases(&self) -> ([f64; 3], [f64; 3]) {
        self.online_fgo.last_biases()
    }

    pub fn fgo_latest_state(&self) -> Option<lingtu_map_opt_core::imu_preint::NavState> {
        self.online_fgo.latest_state()
    }

    pub fn state(&self) -> SlamState {
        self.outputs.state
    }

    pub fn gnss_georef(&self) -> Option<&lingtu_map_opt_core::georef::MapGeoRef> {
        self.gnss_fusion.georef()
    }

    pub fn gnss_is_indoor(&self) -> bool {
        self.gnss_fusion.is_indoor_occluded()
    }

    pub fn gnss_sky_occlusion(&self) -> f64 {
        self.gnss_fusion.sky_occlusion_ratio()
    }

    pub fn gnss_config(&self) -> &GnssFusionConfig {
        self.gnss_fusion.config()
    }

    pub fn gnss_antenna_offset_m(&self) -> [f64; 3] {
        self.gnss_fusion.config().antenna_offset_body_m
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
        self.apply_relocalize_outcome(outcome, true, Some(odom_body))
    }

    fn apply_relocalize_outcome(
        &mut self,
        outcome: RelocalizeOutcome,
        alignment_update: bool,
        odom_body: Option<Pose3d>,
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

        if !alignment_update {
            let now_s = if self.outputs.scan_end_s > 0.0 {
                self.outputs.scan_end_s
            } else {
                self.outputs.stamp_s
            };
            if let Some(veto_reason) = self.gnss_fusion.veto_false_reloc(&outcome.map_body, now_s) {
                self.outputs.last_relocalization_message = veto_reason.clone();
                self.outputs.relocalization_state = "failed".to_owned();
                return Status::error(veto_reason);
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
        let current_map_body = if alignment_update {
            odom_body.map(|ob| compose_poses(&current_map_odom, &ob))
        } else {
            None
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
            current_map_body,
            candidate_map_body: current_map_body.map(|_| outcome.map_body),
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
        let alignment_while_lost = alignment_update && self.outputs.state == SlamState::Lost;
        if !alignment_while_lost {
            self.outputs.localization_quality = (1.0 - icp.fitness.max(0.0)).clamp(0.0, 1.0);
        }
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
        if !alignment_update || decision.jump_override {
            self.outputs.source_epoch = new_source_epoch();
            self.outputs.map_frame_jump = true;
            self.outputs.map_frame_jump_sequence += 1;
            if !alignment_update {
                self.pending_relocalized_link = true;
            }
        }
        if self.mode == SlamMode::Localization && !alignment_while_lost {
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

    fn sync_online_loop_outputs(&mut self, stamp_s: f64) {
        let sum = self.online_loop.summary();
        let preview = if sum.keyframes > 0 {
            Some(Arc::new(
                self.online_loop
                    .preview_cloud(stamp_s, &self.slam_config.map_frame),
            ))
        } else {
            None
        };
        self.apply_online_loop_summary(stamp_s, sum, preview);
    }

    fn apply_online_loop_summary(
        &mut self,
        stamp_s: f64,
        sum: crate::online_loop::OnlineLoopSummary,
        preview: Option<Arc<Cloud>>,
    ) {
        let prev_loops = self.outputs.global_map_loops;
        let prev_optimizations = self.outputs.global_map_optimizations;
        let prev_map_odom = self.outputs.map_odom_tf.as_ref().map(|t| t.pose);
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
            if let Some(cloud) = preview {
                self.outputs.global_map_cloud = Some(cloud);
            }
            if let Some(map_odom) = sum.latest_map_odom {
                if self.mode == SlamMode::Mapping && !self.pending_relocalized_link {
                    let tf_shifted = prev_map_odom.is_some_and(|prev| {
                        let d_trans = ((map_odom.x - prev.x).powi(2)
                            + (map_odom.y - prev.y).powi(2)
                            + (map_odom.z - prev.z).powi(2))
                        .sqrt();
                        let n_cur = (map_odom.qx * map_odom.qx
                            + map_odom.qy * map_odom.qy
                            + map_odom.qz * map_odom.qz
                            + map_odom.qw * map_odom.qw)
                            .sqrt();
                        let n_prev = (prev.qx * prev.qx
                            + prev.qy * prev.qy
                            + prev.qz * prev.qz
                            + prev.qw * prev.qw)
                            .sqrt();
                        let q_dot = if n_cur > 1e-12 && n_prev > 1e-12 {
                            ((map_odom.qx * prev.qx
                                + map_odom.qy * prev.qy
                                + map_odom.qz * prev.qz
                                + map_odom.qw * prev.qw)
                                / (n_cur * n_prev))
                                .abs()
                                .clamp(0.0, 1.0)
                        } else {
                            1.0
                        };
                        let d_rot = 2.0 * q_dot.acos();
                        d_trans > 0.05 || d_rot > 0.0087
                    });
                    self.outputs.map_odom_tf = Some(Transform3d {
                        frame_id: self.slam_config.map_frame.clone(),
                        child_frame_id: self.slam_config.odom_frame.clone(),
                        pose: map_odom,
                    });
                    // Online loop closure shifted map->odom: bump source_epoch & map_frame_jump
                    // so mapd resets live grids and navd observes the frame jump cleanly, and
                    // recompute map_cloud_map in the post-loop frame for this tick.
                    if tf_shifted
                        && (sum.loops > prev_loops
                            || sum.optimizations > prev_optimizations
                            || prev_map_odom.is_some())
                    {
                        self.outputs.source_epoch = new_source_epoch();
                        self.outputs.map_frame_jump = true;
                        self.outputs.map_frame_jump_sequence += 1;
                        if self.mode == SlamMode::Mapping {
                            self.outputs.reason = "online_loop_closure".to_owned();
                        }
                        if !self.latest_registered_body.is_empty() {
                            if let Some(odom_pose) = self.outputs.odometry_odom_body.as_ref() {
                                let map_body = compose_poses(&map_odom, odom_pose);
                                self.outputs.map_cloud_map =
                                    Some(Arc::new(Self::transform_body_to_map(
                                        &self.latest_registered_body,
                                        &map_body,
                                        stamp_s,
                                        &self.slam_config.map_frame,
                                    )));
                            }
                        }
                    }
                }
            }
        }
    }

    fn update_saved_map_outputs(&mut self) {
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
        if self.mode == SlamMode::Localization {
            // Switching saved maps invalidates any previous map->odom transform.
            self.outputs.map_odom_tf = None;
            self.outputs.map_cloud_map = None;
            self.outputs.state = SlamState::Localizing;
            self.outputs.confidence = 0.0;
            self.outputs.reason = "awaiting_relocalization".to_owned();
            self.outputs.source_epoch = new_source_epoch();
            self.localizing_since = Some(Instant::now());
        }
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

    fn resolve_save_map_dir(pcd_path: &str) -> Result<PathBuf, String> {
        if pcd_path.is_empty() {
            return Err("empty_map_path".to_owned());
        }
        let target = PathBuf::from(pcd_path);
        Ok(if target.extension().and_then(|s| s.to_str()) == Some("pcd") {
            target
                .parent()
                .filter(|p| !p.as_os_str().is_empty())
                .unwrap_or_else(|| Path::new("."))
                .to_path_buf()
        } else {
            target
        })
    }

    fn snapshot_fallback_cloud_if_needed(&self) -> Vec<LtMapOptPoint> {
        if self.online_loop.keyframe_count() > 0 {
            return Vec::new();
        }
        // Transform ikd_map points (stored in raw un-anchored IMU odom frame) into map frame.
        let map_from_imu_world = self
            .outputs
            .map_odom_tf
            .as_ref()
            .map(|tf| compose_poses(&tf.pose, &self.frontend_anchor))
            .unwrap_or(self.frontend_anchor);
        let r_mi = rot_from_pose(&map_from_imu_world);
        self.frontend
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
            .collect()
    }

    fn prepare_save_inputs(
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
            GnssSaveSnapshot,
        ),
        String,
    > {
        let map_dir = Self::resolve_save_map_dir(pcd_path)?;
        let snapshot = self.online_loop.snapshot_for_save();
        let fallback_cloud = self.snapshot_fallback_cloud_if_needed();
        let gnss_snapshot = self.gnss_fusion.snapshot_for_save();
        Ok((
            map_dir,
            snapshot,
            fallback_cloud,
            self.t_bl,
            self.chunk_size_m,
            self.min_points_for_chunking,
            gnss_snapshot,
        ))
    }

    fn execute_staged_save(
        map_dir: &Path,
        snapshot: &crate::online_loop::SaveArchiveSnapshot,
        fallback_cloud: &[LtMapOptPoint],
        lidar_origin_in_patch: [f64; 3],
        chunk_size_m: f32,
        min_points_for_chunking: usize,
        gnss_snapshot: &GnssSaveSnapshot,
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

        if let Err(err) = gnss_snapshot.write_for_saved_map(&stage_dir) {
            let _ = fs::remove_dir_all(&stage_dir);
            return (Status::error(err), 0);
        }

        // Skip redundant `.chunks/` pre-warm inside temporary SaveMap `.save_jobs` capture dirs;
        // `maps_rt::save_coord` runs PGO + DUFO and pre-warms `.chunks/` on the final committed map.
        let is_temp_capture_dir = map_dir
            .components()
            .any(|c| c.as_os_str() == ".save_jobs");
        if !is_temp_capture_dir {
            let staged_pcd = stage_dir.join("map.pcd");
            let mut chunk_store = SpatialChunkStore::default();
            let _ = chunk_store.open_or_build(&staged_pcd, chunk_size_m, min_points_for_chunking);
        }

        if let Err(err) = commit_staged_directory(&stage_dir, map_dir) {
            let _ = fs::remove_dir_all(&stage_dir);
            return (Status::error(err), 0);
        }
        (Status::ok(format!("saved_{saved_points}_points")), saved_points)
    }

    fn fresh_empty_relocalizer(&self) -> NativeRelocalizer {
        if self.global_localizer_enabled {
            NativeRelocalizer::new(self.reloc_cfg_cache.clone())
        } else {
            NativeRelocalizer::with_global_localizer(
                self.reloc_cfg_cache.clone(),
                Box::new(UnavailableGlobalLocalizer),
            )
        }
    }

    fn install_relocalizer(&mut self, fresh: NativeRelocalizer) {
        let mut fresh_opt = Some(fresh);
        let swapped_in_place = if let Ok(mut guard) = self.relocalizer.try_lock() {
            *guard = fresh_opt.take().unwrap();
            self.map_icp = Arc::clone(guard.map_icp());
            self.global_cancel = guard.global_cancel_flag();
            self.reloc_progress = guard.progress_handle();
            self.reloc_cfg_cache = guard.config();
            self.global_localizer_enabled = guard.global_localizer_available();
            true
        } else {
            false
        };
        if !swapped_in_place {
            let fresh = fresh_opt.take().unwrap();
            self.map_icp = Arc::clone(fresh.map_icp());
            self.global_cancel = fresh.global_cancel_flag();
            self.reloc_progress = fresh.progress_handle();
            self.reloc_cfg_cache = fresh.config();
            self.global_localizer_enabled = fresh.global_localizer_available();
            self.relocalizer = Arc::new(Mutex::new(fresh));
        }
    }

    fn clear_loaded_relocalizer(&mut self) {
        let cleared_in_place = if let Ok(mut reloc) = self.relocalizer.try_lock() {
            reloc.clear();
            true
        } else {
            false
        };
        if !cleared_in_place {
            let empty = self.fresh_empty_relocalizer();
            self.install_relocalizer(empty);
        }
        self.outputs.map_loaded = false;
        self.outputs.saved_map_cloud_map = None;
        self.outputs.saved_map_points = 0;
        self.outputs.saved_map_observation_sequence = 0;
        self.outputs.relocalization_state = "unloaded".to_owned();
    }

    fn cancel_load_map_async(&mut self) {
        if let Some(job) = self.async_load_map.take() {
            job.cancel.store(true, Ordering::Release);
            self.retired_load_jobs.push(job);
        }
        self.reap_retired_jobs();
    }

    fn reap_retired_jobs(&mut self) {
        let mut idx = 0;
        while idx < self.retired_relocalize_jobs.len() {
            if self.retired_relocalize_jobs[idx].done.load(Ordering::Acquire) {
                let mut job = self.retired_relocalize_jobs.swap_remove(idx);
                if let Some(h) = job.handle.take() {
                    let _ = h.join();
                }
            } else {
                idx += 1;
            }
        }
        if self.retired_relocalize_jobs.is_empty() && self.async_relocalize.is_none() {
            self.map_icp.clear_cancel();
            if let Some(flag) = self.global_cancel.as_ref() {
                flag.store(false, Ordering::Release);
            }
        }
        let mut lidx = 0;
        while lidx < self.retired_load_jobs.len() {
            if self.retired_load_jobs[lidx].done.load(Ordering::Acquire) {
                let mut job = self.retired_load_jobs.swap_remove(lidx);
                if let Some(h) = job.handle.take() {
                    let _ = h.join();
                }
            } else {
                lidx += 1;
            }
        }
    }

    fn enter_mapping_mode(&mut self, clear_relocalizer: bool) -> Status {
        self.cancel_relocalize_async();
        self.reloc_attempt = 0;
        self.reloc_progress.reset();
        self.mode = SlamMode::Mapping;
        self.odometry_only = false;
        self.localizing_since = None;
        self.mapping_paused = false;
        self.frontend
            .set_lockout_recovery_enabled(clear_relocalizer);
        if clear_relocalizer {
            // Free previously loaded localization map RAM before mapping a new site.
            self.clear_loaded_relocalizer();
            self.gnss_fusion.clear_map_georef();
        } else {
            // Clear preview cloud so saves never leak it while preserving relocalizer for fast nav re-entry.
            self.outputs.saved_map_cloud_map = None;
            self.outputs.saved_map_points = 0;
            self.outputs.saved_map_observation_sequence = 0;
        }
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

    fn reset_frontend_keeping_map(&mut self) {
        self.cancel_relocalize_async();
        self.frontend.reset();
        self.online_fgo.reset();
        self.last_imu_stamp_s = f64::NEG_INFINITY;
        self.last_lidar_stamp_s = f64::NEG_INFINITY;
        self.consecutive_imu_rollbacks = 0;
        self.consecutive_lidar_rollbacks = 0;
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

    fn handle_sensor_time_jump(&mut self, detail: &str) {
        eprintln!("ltlio_backend: sensor time discontinuity ({detail}); resetting frontend");
        if self.mode == SlamMode::Localization || self.odometry_only {
            self.reset_frontend_keeping_map();
            self.outputs.reason = "sensor_time_jump_relocalization_required".to_owned();
        } else {
            // Preserve accumulated `online_loop` keyframes across transient IMU/LiDAR gaps so
            // long mapping runs are never wiped; anchor the re-initialized frontend at the last pose.
            let prev_map_body = self
                .outputs
                .map_odom_tf
                .as_ref()
                .zip(self.outputs.odometry_odom_body.as_ref())
                .map(|(tf, odom)| compose_poses(&tf.pose, odom));
            self.reset_frontend_keeping_map();
            if self.online_loop.has_submitted_keyframe() {
                self.online_loop.mark_session_discontinuity();
                self.pending_relocalized_link = true;
                if let Some(pose) = prev_map_body {
                    self.outputs.map_odom_tf = Some(Transform3d {
                        frame_id: self.slam_config.map_frame.clone(),
                        child_frame_id: self.slam_config.odom_frame.clone(),
                        pose,
                    });
                }
            }
            self.outputs.reason = "sensor_time_jump_reset_mapping".to_owned();
        }
    }

    fn process_ready_lidar(&mut self, frame: &LidarFrame) -> Status {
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

        let map_body_opt = self
            .outputs
            .map_odom_tf
            .as_ref()
            .map(|tf| compose_poses(&tf.pose, &scan_body_pose));
        self.outputs.map_cloud_map = map_body_opt.as_ref().map(|map_body| {
            Arc::new(Self::transform_body_to_map(
                &self.latest_registered_body,
                map_body,
                scan_out.scan_end_s,
                &self.slam_config.map_frame,
            ))
        });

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

        // Poll any completed background online-loop worker results before submitting new frames.
        if let Some((sum, preview)) = self.online_loop.poll_async_update() {
            self.apply_online_loop_summary(scan_out.scan_end_s, sum, preview);
        }

        // Fuse dual-antenna RTK GNSS (active mapping records priors & locks georef without
        // fighting online_loop; mapless / localization modes smoothly steer `map -> odom`).
        // Never tie `active_mapping` to single-scan `update_accepted`, or a rejected scan
        // would drop out of active mapping and let GNSS overwrite `map_odom_tf`.
        let active_mapping = scan_out.map_ready
            && !self.mapping_paused
            && !self.odometry_only
            && self.mode == SlamMode::Mapping
            && !scan_out.elevator.active;
        if scan_out.map_ready && !scan_out.elevator.active {
            let gnss_ctx = GnssScanContext {
                stamp_s: scan_out.scan_end_s,
                odom_body: scan_body_pose,
                current_map_odom: self.outputs.map_odom_tf.as_ref().map(|tf| tf.pose),
                scan_body: &self.latest_registered_body,
                map_loaded: self.outputs.map_loaded,
                active_mapping,
                lidar_degenerate: loc.detected != 0 || !scan_out.update_accepted,
                map_tracking_degraded: self.outputs.state == SlamState::Degraded
                    || self.outputs.state == SlamState::Lost,
            };
            if let Some(upd) = self.gnss_fusion.on_lidar_scan(&gnss_ctx) {
                self.outputs.map_odom_tf = Some(Transform3d {
                    frame_id: self.slam_config.map_frame.clone(),
                    child_frame_id: self.slam_config.odom_frame.clone(),
                    pose: upd.map_odom,
                });
                let new_map_body = compose_poses(&upd.map_odom, &scan_body_pose);
                self.outputs.map_cloud_map = Some(Arc::new(Self::transform_body_to_map(
                    &self.latest_registered_body,
                    &new_map_body,
                    scan_out.scan_end_s,
                    &self.slam_config.map_frame,
                )));
                if upd.jump {
                    self.outputs.source_epoch = new_source_epoch();
                    self.outputs.map_frame_jump = true;
                    self.outputs.map_frame_jump_sequence += 1;
                }
                if !self.outputs.map_loaded && self.mode == SlamMode::Localization {
                    self.outputs.state = SlamState::Tracking;
                    self.outputs.confidence = self.outputs.confidence.max(0.8);
                    self.outputs.reason = upd.reason.to_owned();
                }
            }
            self.outputs.gnss_fusion_health = self.gnss_fusion.health(scan_out.scan_end_s);
        }

        // Step the tight-coupled 15-DoF fixed-lag IMU-LiDAR-GNSS factor graph at keyframe
        // cadence to maintain smoothed `(R, p, v, bg, ba)` and live gravity-tilt diagnostics
        // without mutating `LtlioFrontend`'s constant-gravity `odom` frame mid-run (which
        // would bend `poses.raw.txt` under transient canopy RTK before global leveling).
        if scan_out.map_ready && scan_out.update_accepted && !scan_out.elevator.active {
            let map_from_imu_world = self
                .outputs
                .map_odom_tf
                .as_ref()
                .map(|tf| compose_poses(&tf.pose, &self.frontend_anchor))
                .unwrap_or(self.frontend_anchor);
            let fgo_gnss = self.gnss_fusion.latest_mapping_prior(scan_out.scan_end_s, 0.5);
            let t_imu_body = [
                self.imu_from_body.x,
                self.imu_from_body.y,
                self.imu_from_body.z,
            ];
            let _ = self.online_fgo.on_accepted_scan(
                scan_out.scan_end_s,
                &scan_out.state,
                self.frontend.imu_process(),
                fgo_gnss,
                &map_from_imu_world,
                t_imu_body,
            );
        }

        if active_mapping {
            let is_first = !self.online_loop.has_submitted_keyframe();
            let force = is_first || self.pending_relocalized_link;
            if self
                .online_loop
                .should_accept_keyframe(scan_out.scan_end_s, &scan_body_pose, force)
            {
                let reloc_link = self.pending_relocalized_link;
                let map_body = map_body_opt.unwrap_or(scan_body_pose);
                let initial_map_pose = (reloc_link || is_first).then_some(&map_body);
                let gnss_prior = self.gnss_fusion.latest_mapping_prior(scan_out.scan_end_s, 0.5);
                if self.online_loop.is_async_worker_enabled() {
                    if self.online_loop.submit_keyframe_with_gnss_async(
                        scan_out.scan_end_s,
                        &scan_body_pose,
                        initial_map_pose,
                        Arc::clone(&reg_body_cloud),
                        reloc_link,
                        force,
                        gnss_prior,
                    ) {
                        self.pending_relocalized_link = false;
                        self.outputs.global_map_busy = true;
                    }
                } else if self
                    .online_loop
                    .append_keyframe_with_gnss(
                        scan_out.scan_end_s,
                        &scan_body_pose,
                        initial_map_pose,
                        &reg_body_cloud.points,
                        reloc_link,
                        gnss_prior,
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

impl SlamBackend for LtlioBackend {
    fn configure(&mut self, config: &SlamConfig) -> Status {
        self.cancel_load_map_async();
        self.cancel_relocalize_async();
        self.slam_config = config.clone();

        if !config.config_path.is_empty() {
            let doc = match read_profile(Path::new(&config.config_path)) {
                Ok(d) => d,
                Err(err) => return Status::error(format!("profile_load_failed: {err}")),
            };
            let (fe_cfg, mut om_cfg, mut reloc_cfg, gate_cfg, track_gate_cfg, rt_params) =
                parse_profile_configs(&doc);
            apply_online_env(&mut om_cfg, |k| std::env::var(k).ok());
            reloc_cfg.chunk_size_m = self.chunk_size_m;
            reloc_cfg.min_points_for_chunking = self.min_points_for_chunking;
            self.frontend.configure(fe_cfg);
            let noise = self.frontend.config().imu.noise;
            self.online_fgo.configure_noise(
                noise.acc_noise_var,
                noise.gyro_noise_var,
                noise.acc_bias_rw_var,
                noise.gyro_bias_rw_var,
            );
            self.online_fgo.reset();
            if let Err(err) = self.online_loop.configure(om_cfg) {
                return Status::error(format!("online_mapping_config_failed: {err}"));
            }
            if self.online_loop.is_async_worker_enabled() {
                self.online_loop
                    .enable_async_worker(self.slam_config.map_frame.clone());
            }
            self.reloc_cfg_cache = reloc_cfg.clone();
            if let Ok(mut reloc) = self.relocalizer.lock() {
                reloc.set_config(reloc_cfg);
            }
            self.reloc_gate_cfg = gate_cfg;
            self.track_gate_cfg = track_gate_cfg;
            self.r_bi = rt_params.r_bi;
            self.t_bi = rt_params.t_bi;
            self.map_bounds_margin_m = rt_params.map_bounds_margin_m;
            self.max_lidar_buffer = rt_params.max_lidar_buffer;
            self.max_sensor_time_jump_s = rt_params.max_sensor_time_jump_s;
            let mut gnss_cfg = rt_params.gnss_fusion;
            apply_gnss_env(&mut gnss_cfg, |k| std::env::var(k).ok());
            self.gnss_fusion.configure(gnss_cfg);
        } else {
            let mut om_cfg = OnlineMappingConfig::default();
            apply_online_env(&mut om_cfg, |k| std::env::var(k).ok());
            if let Err(err) = self.online_loop.configure(om_cfg) {
                return Status::error(format!("online_mapping_config_failed: {err}"));
            }
            if self.online_loop.is_async_worker_enabled() {
                self.online_loop
                    .enable_async_worker(self.slam_config.map_frame.clone());
            }
            let mut gnss_cfg = GnssFusionConfig::default();
            apply_gnss_env(&mut gnss_cfg, |k| std::env::var(k).ok());
            self.gnss_fusion.configure(gnss_cfg);
        }
        self.recompute_extrinsics();
        self.frontend
            .set_lockout_recovery_enabled(self.mode == SlamMode::Mapping && !self.odometry_only);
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
        match mode {
            SlamMode::Mapping => self.enter_mapping_mode(true),
            SlamMode::Localization => {
                self.cancel_relocalize_async();
                self.reloc_attempt = 0;
                self.reloc_progress.reset();
                self.mode = SlamMode::Localization;
                self.frontend.set_lockout_recovery_enabled(false);
                if !map_path.is_empty() {
                    let st = self.load_map(map_path);
                    if !st.ok {
                        return st;
                    }
                } else if self.outputs.map_loaded && self.outputs.saved_map_cloud_map.is_none() {
                    self.update_saved_map_outputs();
                }
                self.odometry_only = false;
                self.mapping_paused = true;
                self.localizing_since = Some(Instant::now());
                self.outputs.map_odom_tf = None;
                self.outputs.map_cloud_map = None;
                self.outputs.state = SlamState::Localizing;
                self.outputs.confidence = 0.0;
                self.outputs.reason = "awaiting_relocalization".to_owned();
                self.outputs.source_epoch = new_source_epoch();
                if self.outputs.map_loaded {
                    self.outputs.relocalization_state = "ready".to_owned();
                }
                Status::ok("mode_localization")
            }
        }
    }

    fn start_odometry(&mut self) -> Status {
        let st = self.reset();
        if !st.ok {
            return st;
        }
        let st = self.enter_mapping_mode(false);
        if !st.ok {
            return st;
        }
        let st = self.pause_mapping(true);
        if st.ok {
            self.odometry_only = true;
            self.frontend.set_lockout_recovery_enabled(false);
            self.outputs.global_map_state = "odometry_only".to_owned();
        }
        st
    }

    fn pause_mapping(&mut self, paused: bool) -> Status {
        self.mapping_paused = paused;
        if !paused {
            self.odometry_only = false;
        }
        self.frontend
            .set_lockout_recovery_enabled(self.mode == SlamMode::Mapping && !self.odometry_only);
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
        self.gnss_fusion.load_map_georef(map_dir, true);
        self.mode = SlamMode::Localization;
        self.frontend.set_lockout_recovery_enabled(false);
        if self.outputs.map_loaded && self.outputs.saved_map_cloud_map.is_none() {
            self.update_saved_map_outputs();
        }
        self.odometry_only = false;
        self.mapping_paused = true;
        self.localizing_since = Some(Instant::now());
        self.outputs.map_odom_tf = None;
        self.outputs.map_cloud_map = None;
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
        if self.last_imu_stamp_s.is_finite() {
            let dt = sample.stamp_s - self.last_imu_stamp_s;
            if dt < 0.0 {
                self.outputs.imu_rollback_count += 1;
                self.consecutive_imu_rollbacks = self.consecutive_imu_rollbacks.saturating_add(1);
                if -dt > self.max_sensor_time_jump_s
                    || self.consecutive_imu_rollbacks >= SUSTAINED_IMU_ROLLBACK_RESET
                {
                    self.handle_sensor_time_jump("imu_backward_jump");
                } else {
                    return Status::error("imu_timestamp_rollback");
                }
            } else if dt > self.max_sensor_time_jump_s {
                self.handle_sensor_time_jump("imu_forward_jump");
            } else if self.frontend.is_imu_initialized()
                && self.frontend.config().imu.max_imu_gap_s > 0.0
                && dt > self.frontend.config().imu.max_imu_gap_s
            {
                self.handle_sensor_time_jump("imu_gap_exceeded");
            }
        }
        self.consecutive_imu_rollbacks = 0;

        let was_initialized = self.frontend.is_imu_initialized();
        let fed_state = self.frontend.feed_imu(sample);
        if was_initialized && fed_state.is_none() {
            // Do not advance last_imu_stamp_s when the frontend rejected this IMU sample.
            self.outputs.dropped_imu_frames += 1;
            return Status::error("imu_sample_rejected");
        }
        self.last_imu_stamp_s = sample.stamp_s;
        self.outputs.last_imu_s = sample.stamp_s;
        self.imu_samples_since_lidar += 1;

        if let Some(state) = fed_state {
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
        if self.last_lidar_stamp_s.is_finite() {
            let dt = frame.stamp_s - self.last_lidar_stamp_s;
            if dt < 0.0 {
                self.outputs.lidar_rollback_count += 1;
                self.consecutive_lidar_rollbacks =
                    self.consecutive_lidar_rollbacks.saturating_add(1);
                if -dt > self.max_sensor_time_jump_s
                    || self.consecutive_lidar_rollbacks >= SUSTAINED_LIDAR_ROLLBACK_RESET
                {
                    self.handle_sensor_time_jump("lidar_backward_jump");
                } else {
                    return Status::error("lidar_timestamp_rollback");
                }
            } else if dt > self.max_sensor_time_jump_s {
                self.handle_sensor_time_jump("lidar_forward_jump");
            } else if dt > 3.0
                && self.frontend.is_imu_initialized()
                && (self.mode == SlamMode::Localization || self.odometry_only)
            {
                eprintln!(
                    "ltlio_backend: LiDAR gap {:.2}s exceeded 3.0s; resetting frontend",
                    dt
                );
                self.reset_frontend_keeping_map();
            }
        }
        self.consecutive_lidar_rollbacks = 0;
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

    fn feed_gnss_fix(&mut self, sample: &GnssFixSample) -> Status {
        self.gnss_fusion.feed_fix(sample);
        let now_s = if self.outputs.stamp_s > 0.0 {
            self.outputs.stamp_s
        } else {
            sample.stamp_s
        };
        self.outputs.gnss_fusion_health = self.gnss_fusion.health(now_s);
        Status::ok_default()
    }

    fn feed_gnss_heading(&mut self, sample: &GnssHeadingSample) -> Status {
        self.gnss_fusion.feed_heading(sample);
        Status::ok_default()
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
        let local_recovery = search == RelocalizationSearch::LocalRecovery;
        let mut effective_guess = if global_search { None } else { guess.copied() };
        let mut alignment_update = false;
        if !global_search && effective_guess.is_none() {
            if let Some(current_tf) = self.outputs.map_odom_tf.as_ref() {
                effective_guess = Some(compose_poses(&current_tf.pose, &odom_body));
                alignment_update = !local_recovery;
            }
        }
        let now_s = if self.outputs.scan_end_s > 0.0 {
            self.outputs.scan_end_s
        } else {
            self.outputs.stamp_s
        };
        let gnss_seed = if !global_search && !local_recovery && effective_guess.is_none() {
            self.gnss_fusion.reloc_seed(now_s, &odom_body)
        } else {
            None
        };
        let outcome = {
            let Ok(mut reloc) = self.relocalizer.lock() else {
                return Status::error("relocalizer_lock_poisoned");
            };
            reloc.clear_cancel();
            run_relocalize_strategy(
                &mut reloc,
                &self.latest_registered_body,
                &odom_body,
                effective_guess,
                gnss_seed,
                global_search,
                local_recovery,
                alignment_update,
            )
        };
        self.apply_relocalize_outcome(outcome, alignment_update, Some(odom_body))
    }

    fn start_relocalize_async(
        &mut self,
        guess: Option<&Pose3d>,
        search: RelocalizationSearch,
    ) -> Status {
        self.reap_retired_jobs();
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
        let local_recovery = search == RelocalizationSearch::LocalRecovery;
        let mut effective_guess = if global_search { None } else { guess.copied() };
        let mut alignment_update = false;
        if !global_search && effective_guess.is_none() {
            if let Some(current_tf) = self.outputs.map_odom_tf.as_ref() {
                effective_guess = Some(compose_poses(&current_tf.pose, &odom_body));
                alignment_update = !local_recovery;
            }
        }
        let now_s = if self.outputs.scan_end_s > 0.0 {
            self.outputs.scan_end_s
        } else {
            self.outputs.stamp_s
        };
        let gnss_seed = if !global_search && !local_recovery && effective_guess.is_none() {
            self.gnss_fusion.reloc_seed(now_s, &odom_body)
        } else {
            None
        };

        // Reset progress state before spawning so the worker's first phase write is never clobbered.
        if !alignment_update {
            self.reloc_attempt = self.reloc_attempt.saturating_add(1);
            self.reloc_progress.reset();
            self.outputs.relocalization_state = "localizing".to_owned();
            if self.localizing_since.is_none() {
                self.localizing_since = Some(Instant::now());
            }
        }
        self.reloc_job_seq = self.reloc_job_seq.wrapping_add(1);
        let job_id = self.reloc_job_seq;
        let scan_clone = self.latest_registered_body.clone();
        let reloc_arc = Arc::clone(&self.relocalizer);
        let done = Arc::new(AtomicBool::new(false));
        let cancelled = Arc::new(AtomicBool::new(false));
        let outcome_slot = Arc::new(Mutex::new(None));
        let done_worker = Arc::clone(&done);
        let cancel_worker = Arc::clone(&cancelled);
        let outcome_worker = Arc::clone(&outcome_slot);
        let started_at = Instant::now();

        let handle = thread::spawn(move || {
            let outcome = match reloc_arc.lock() {
                Ok(mut reloc) => {
                    if cancel_worker.load(Ordering::Acquire) {
                        RelocalizeOutcome {
                            cancelled: true,
                            message: "relocalization_cancelled".to_owned(),
                            ..RelocalizeOutcome::default()
                        }
                    } else {
                        // Safe to clear cancel flags once we hold `reloc` exclusively
                        // (any prior cancelled worker on this instance has already exited).
                        reloc.clear_cancel();
                        run_relocalize_strategy(
                            &mut reloc,
                            &scan_clone,
                            &odom_body,
                            effective_guess,
                            gnss_seed,
                            global_search,
                            local_recovery,
                            alignment_update,
                        )
                    }
                }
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
            job_id,
            done,
            cancelled,
            outcome: outcome_slot,
            global_cancel: self.global_cancel.clone(),
            handle: Some(handle),
            alignment_update,
            odom_body,
            started_at,
        });
        Status::ok("async_relocalization_started")
    }

    fn poll_relocalize_async(&mut self) -> Option<Status> {
        self.reap_retired_jobs();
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
        if job.job_id != self.reloc_job_seq || job.cancelled.load(Ordering::Acquire) {
            return None;
        }
        if self.outputs.elevator.active {
            self.outputs.last_relocalization_message =
                "async_relocalization_transport_changed".to_owned();
            return Some(Status::error("async_relocalization_transport_changed"));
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
        Some(self.apply_relocalize_outcome(outcome, job.alignment_update, Some(job.odom_body)))
    }

    fn relocalize_async_in_flight(&self) -> bool {
        self.async_relocalize.is_some()
    }

    fn cancel_relocalize_async(&mut self) {
        self.reloc_job_seq = self.reloc_job_seq.wrapping_add(1);
        self.map_icp.cancel();
        if let Some(flag) = self.global_cancel.as_ref() {
            flag.store(true, Ordering::Release);
        } else if let Ok(reloc) = self.relocalizer.try_lock() {
            reloc.cancel();
        }
        if let Some(job) = self.async_relocalize.take() {
            job.cancelled.store(true, Ordering::Release);
            if let Some(flag) = job.global_cancel.as_ref() {
                flag.store(true, Ordering::Release);
            }
            self.retired_relocalize_jobs.push(job);
        }
        // Reap finished handles non-blockingly; never call blocking `handle.join()` on the 50 Hz tick.
        self.reap_retired_jobs();
    }

    fn tick(&mut self) -> Status {
        self.reap_retired_jobs();
        // Clear one-shot jump flag at the start of the next tick so downstream
        // consumers observe each discrete relocalization jump exactly once.
        self.outputs.map_frame_jump = false;
        // Detect dead LiDAR while IMU keeps advancing stamp_s.
        if self.frontend.is_imu_initialized()
            && self.outputs.state == SlamState::Tracking
            && self.last_lidar_stamp_s.is_finite()
            && self.last_imu_stamp_s.is_finite()
            && self.last_imu_stamp_s - self.last_lidar_stamp_s > 3.0
        {
            self.outputs.state = SlamState::Lost;
            self.outputs.reason = "lidar_stream_stale".to_owned();
            self.outputs.localization_quality = 0.0;
        }
        Status::ok_default()
    }

    fn save_map(&mut self, pcd_path: &str) -> Status {
        let (map_dir, snapshot, fallback_cloud, origin_z, chunk_size, min_pts, gnss_snapshot) =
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
            &gnss_snapshot,
        );
        if status.ok {
            self.outputs.saved_map_points = saved_points.min(i32::MAX as usize) as i32;
            self.outputs.saved_map_observation_sequence = self.outputs.observation_sequence;
            self.outputs.saved_map_revision += 1;
            self.outputs.saved_map_cloud_map = None;
        }
        status
    }

    fn start_save_map_async(&mut self, pcd_path: &str) -> Status {
        if self.save_map_async_in_flight() {
            return Status::error("map_snapshot_in_progress");
        }
        let map_dir = match Self::resolve_save_map_dir(pcd_path) {
            Ok(d) => d,
            Err(err) => return Status::error(err),
        };
        // Resolve the online_loop snapshot inside the spawned save thread so the 50 Hz
        // `slamd` tick never blocks behind an in-flight loop-closure PGO/ICP cycle.
        let pending_snapshot = self.online_loop.request_snapshot_for_save();
        let fallback_cloud = self.snapshot_fallback_cloud_if_needed();
        let gnss_snapshot = self.gnss_fusion.snapshot_for_save();
        let origin = self.t_bl;
        let chunk_size = self.chunk_size_m;
        let min_pts = self.min_points_for_chunking;
        let captured_observation_sequence = self.outputs.observation_sequence;
        let done = Arc::new(AtomicBool::new(false));
        let res_slot = Arc::new(Mutex::new(None));
        let done_w = Arc::clone(&done);
        let res_w = Arc::clone(&res_slot);
        let handle = thread::spawn(move || {
            let snapshot = pending_snapshot.recv();
            let outcome = Self::execute_staged_save(
                &map_dir,
                &snapshot,
                &fallback_cloud,
                origin,
                chunk_size,
                min_pts,
                &gnss_snapshot,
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
            captured_observation_sequence,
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
            self.outputs.saved_map_observation_sequence = job.captured_observation_sequence;
            self.outputs.saved_map_revision += 1;
            self.outputs.saved_map_cloud_map = None;
        }
        Some(status)
    }

    fn load_map(&mut self, pcd_path: &str) -> Status {
        if pcd_path.is_empty() {
            return Status::error("empty_map_path");
        }
        self.cancel_load_map_async();
        self.cancel_relocalize_async();
        let target = Path::new(pcd_path);
        let load_res = {
            let Ok(mut reloc) = self.relocalizer.lock() else {
                return Status::error("relocalizer_lock_poisoned");
            };
            if self.outputs.map_loaded && reloc.matches_loaded_map(target) {
                reloc.refresh_saved_pose_candidates();
                Ok(true)
            } else {
                reloc.load_map(target).map(|_| false)
            }
        };
        match load_res {
            Ok(true) => {
                self.gnss_fusion.load_map_georef(target, false);
                if self.outputs.saved_map_cloud_map.is_none() {
                    self.update_saved_map_outputs();
                }
                Status::ok("map_already_loaded")
            }
            Ok(false) => {
                self.gnss_fusion.load_map_georef(target, false);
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
        self.reap_retired_jobs();
        if self.load_map_async_in_flight() {
            return Status::error("map_load_in_progress");
        }
        self.cancel_relocalize_async();
        let target = Path::new(pcd_path);
        let check = {
            let mut locked_check = None;
            let locked = if let Ok(mut reloc) = self.relocalizer.try_lock() {
                if self.outputs.map_loaded && reloc.matches_loaded_map(target) {
                    reloc.refresh_saved_pose_candidates();
                } else {
                    let cfg = reloc.config();
                    let global_enabled = reloc.global_localizer_available();
                    // Free Map A before spawning Map B load to avoid 2x peak RAM OOM.
                    reloc.clear();
                    locked_check = Some((cfg, global_enabled));
                }
                true
            } else {
                false
            };
            if locked {
                locked_check
            } else {
                // Retired relocalize worker still briefly holds old relocalizer; detach it now.
                let empty = self.fresh_empty_relocalizer();
                self.install_relocalizer(empty);
                Some((self.reloc_cfg_cache.clone(), self.global_localizer_enabled))
            }
        };
        let Some((reloc_cfg, global_enabled)) = check else {
            if self.outputs.saved_map_cloud_map.is_none() {
                self.update_saved_map_outputs();
            }
            return Status::ok("map_already_loaded");
        };
        // Clear Map A TF & outputs immediately so stale Map A poses never leak while Map B loads.
        self.outputs.map_loaded = false;
        self.outputs.saved_map_points = 0;
        self.outputs.saved_map_cloud_map = None;
        self.outputs.map_odom_tf = None;
        self.outputs.map_cloud_map = None;
        self.outputs.relocalization_map_body = None;
        self.outputs.relocalization_state = "loading".to_owned();
        self.outputs.localization_quality = 0.0;
        self.outputs.source_epoch = new_source_epoch();

        let path_owned = PathBuf::from(pcd_path);
        let job_map_path = path_owned.clone();
        let done = Arc::new(AtomicBool::new(false));
        let cancel = Arc::new(AtomicBool::new(false));
        let result = Arc::new(Mutex::new(None));
        let done_w = Arc::clone(&done);
        let cancel_w = Arc::clone(&cancel);
        let result_w = Arc::clone(&result);
        let handle = thread::spawn(move || {
            let outcome = if cancel_w.load(Ordering::Acquire) {
                Err("map_load_cancelled".to_owned())
            } else {
                let mut fresh = if global_enabled {
                    NativeRelocalizer::new(reloc_cfg)
                } else {
                    NativeRelocalizer::with_global_localizer(
                        reloc_cfg,
                        Box::new(UnavailableGlobalLocalizer),
                    )
                };
                match fresh.load_map(&path_owned) {
                    Ok(_) if cancel_w.load(Ordering::Acquire) => {
                        drop(fresh);
                        Err("map_load_cancelled".to_owned())
                    }
                    Ok(_) => Ok(fresh),
                    Err(err) => Err(err),
                }
            };
            if let Ok(mut guard) = result_w.lock() {
                *guard = Some(outcome);
            }
            done_w.store(true, Ordering::Release);
        });
        self.async_load_map = Some(AsyncLoadMapJob {
            done,
            cancel,
            result,
            handle: Some(handle),
            started_at: Instant::now(),
            map_path: job_map_path,
        });
        Status::ok("async_load_map_started")
    }

    fn load_map_async_in_flight(&self) -> bool {
        self.async_load_map.is_some()
    }

    fn poll_load_map_async(&mut self) -> Option<Status> {
        self.reap_retired_jobs();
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
        if job.cancel.load(Ordering::Acquire) {
            return None;
        }
        let outcome = job
            .result
            .lock()
            .ok()
            .and_then(|mut g| g.take())
            .unwrap_or_else(|| Err("async_load_map_empty_result".to_owned()));
        match outcome {
            Ok(fresh) => {
                self.install_relocalizer(fresh);
                self.gnss_fusion.load_map_georef(&job.map_path, false);
                self.update_saved_map_outputs();
                Some(Status::ok("map_loaded"))
            }
            Err(err) => {
                if !self.outputs.map_loaded {
                    self.outputs.relocalization_state = "unloaded".to_owned();
                }
                Some(Status::error(err))
            }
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

    fn drain_keyframe_map_updates(&mut self) -> (Vec<Vec<u8>>, Option<Vec<u8>>) {
        self.online_loop.drain_keyframe_map_updates()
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
        self.cancel_load_map_async();
        self.cancel_relocalize_async();
        self.reloc_attempt = 0;
        self.reloc_progress.reset();
        self.localizing_since = None;
        self.frontend.reset();
        self.online_fgo.reset();
        self.online_loop.reset();
        self.gnss_fusion.reset_session(self.outputs.map_loaded);
        self.last_imu_stamp_s = f64::NEG_INFINITY;
        self.last_lidar_stamp_s = f64::NEG_INFINITY;
        self.consecutive_imu_rollbacks = 0;
        self.consecutive_lidar_rollbacks = 0;
        self.imu_samples_since_lidar = 0;
        self.latest_registered_body.clear();
        self.pending_relocalized_link = false;
        self.last_map_geometry_revision = 0;
        self.frontend_anchor = Pose3d::default();
        self.frontend_anchored = false;
        self.pending_lidar.clear();

        let map_loaded = self.outputs.map_loaded;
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

// Shared relocalization dispatch supporting explicit guesses, local recovery,
// dual-antenna UM982 RTK seeds (fast verify_seed ICP with bounded local BBS3D fallback),
// and blind global BBS3D.
#[allow(clippy::too_many_arguments)]
fn run_relocalize_strategy(
    reloc: &mut NativeRelocalizer,
    scan: &[ChunkPoint],
    odom_body: &Pose3d,
    effective_guess: Option<Pose3d>,
    gnss_seed: Option<GnssRelocSeed>,
    global_search: bool,
    local_recovery: bool,
    alignment_update: bool,
) -> RelocalizeOutcome {
    match effective_guess {
        Some(seed) if local_recovery => reloc.local_bbs3d_relocalize(scan, odom_body, &seed),
        Some(seed) if !global_search => reloc.relocalize(scan, odom_body, &seed, alignment_update),
        None if !global_search => {
            if let Some(seed) = gnss_seed {
                if seed.effective_fix_type == FIX_TYPE_RTK_FIXED && seed.has_fixed_heading {
                    let fast = reloc.relocalize(scan, odom_body, &seed.map_body, false);
                    if fast.ok || fast.cancelled {
                        return fast;
                    }
                    return reloc.local_bbs3d_relocalize_bounded(
                        scan,
                        odom_body,
                        &seed.map_body,
                        6.0,
                    );
                }
                let radius = (seed.horizontal_std_m * 3.5).clamp(6.0, 20.0);
                return reloc.local_bbs3d_relocalize_bounded(
                    scan,
                    odom_body,
                    &seed.map_body,
                    radius,
                );
            }
            reloc.global_relocalize(scan, odom_body)
        }
        _ => reloc.global_relocalize(scan, odom_body),
    }
}

// Schmitt-trigger hysteresis: 1-2 transient rejections while already tracking bridge on IMU;
// >=3 sustained rejections degrade and >=5 mark tracking lost.
fn rejected_scan_state(prev_state: SlamState, consecutive_rejections: u64) -> SlamState {
    if consecutive_rejections >= 5 {
        SlamState::Lost
    } else if consecutive_rejections >= 3 || prev_state != SlamState::Tracking {
        SlamState::Degraded
    } else {
        SlamState::Tracking
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Barrier;

    // Verify 1-2 transient rejections while tracking hold Tracking; >=3 degrade and >=5 lose tracking.
    #[test]
    fn rejection_hysteresis_filters_single_frame_spikes() {
        assert_eq!(rejected_scan_state(SlamState::Tracking, 1), SlamState::Tracking);
        assert_eq!(rejected_scan_state(SlamState::Tracking, 2), SlamState::Tracking);
        assert_eq!(rejected_scan_state(SlamState::Tracking, 3), SlamState::Degraded);
        assert_eq!(rejected_scan_state(SlamState::Tracking, 4), SlamState::Degraded);
        assert_eq!(rejected_scan_state(SlamState::Tracking, 5), SlamState::Lost);
        // Non-tracking states (e.g. recovering from Degraded/Lost) cannot mask rejections as Tracking.
        assert_eq!(rejected_scan_state(SlamState::Degraded, 1), SlamState::Degraded);
        assert_eq!(rejected_scan_state(SlamState::Lost, 1), SlamState::Degraded);
        assert_eq!(rejected_scan_state(SlamState::Localizing, 1), SlamState::Degraded);
    }

    // Verify odometry_only frontend reset restores identity map_odom_tf instead of clearing TF.
    #[test]
    fn odometry_reset_restores_identity_tf() {
        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);
        let dyn_backend: &mut dyn SlamBackend = &mut backend;
        assert!(dyn_backend.start_odometry().ok);
        assert!(backend.odometry_only);
        assert_eq!(backend.outputs().mode, "odometry");

        backend.reset_frontend_keeping_map();
        let after = backend.outputs();
        assert_eq!(after.mode, "odometry");
        let tf = after.map_odom_tf.expect("odometry reset must keep identity TF");
        assert_eq!(tf.pose, Pose3d::default());

        // Localization reset must still clear map_odom_tf until relocalized.
        backend.odometry_only = false;
        backend.mode = SlamMode::Localization;
        backend.reset_frontend_keeping_map();
        assert!(backend.outputs().map_odom_tf.is_none());
    }

    // Verify reset clears relocalization progress state and restore_mapping_loaded starts elapsed timer.
    #[test]
    fn reloc_progress_reset_and_restore() {
        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);

        backend.reloc_attempt = 4;
        backend
            .reloc_progress
            .set(crate::native_relocalizer::RELOC_PHASE_GLOBAL_SEARCH, 500);
        backend.localizing_since = Some(Instant::now() - std::time::Duration::from_secs(5));
        assert!(backend.reset().ok);
        assert_eq!(backend.reloc_attempt, 0);
        assert!(backend.localizing_since.is_none());
        assert_eq!(backend.reloc_progress.snapshot().0, "waiting_scan");

        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-restore-progress-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        let mut ol = OnlineLoopBackend::new(OnlineMappingConfig::default()).expect("online loop");
        let sparse = vec![PointXyzit {
            x: 1.0,
            y: 0.5,
            z: 0.2,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        }];
        ol.append_keyframe(1.0, &Pose3d::default(), None, &sparse, false)
            .expect("append keyframe");
        ol.write_archive(&dir, &[], [0.0; 3])
            .expect("write archive");
        let map_pcd = dir.join("map.pcd");
        let restore_st = backend.restore_mapping_loaded(map_pcd.to_str().unwrap());
        assert!(restore_st.ok, "restore_mapping_loaded failed: {}", restore_st.message);
        assert!(backend.localizing_since.is_some());
        std::thread::sleep(std::time::Duration::from_millis(15));
        let progress = backend.outputs().relocalization_progress;
        assert!(progress.active);
        assert_eq!(progress.phase, "waiting_scan");
        assert_eq!(progress.attempt, 1);
        assert!(progress.elapsed_s > 0.0);
        let _ = fs::remove_dir_all(&dir);
    }

    // Verify worker phase written during async global relocalization is not clobbered by spawn-time reset.
    #[test]
    fn async_reloc_keeps_worker_phase() {
        use crate::native_relocalizer::GlobalLocalizationResult;

        struct BarrierLocalizer {
            entered: Arc<Barrier>,
            release: Arc<Barrier>,
        }

        impl GlobalLocalizer for BarrierLocalizer {
            fn available(&self) -> bool {
                true
            }
            fn set_map(&mut self, _: &[ChunkPoint]) -> Result<(), String> {
                Ok(())
            }
            fn has_map(&self) -> bool {
                true
            }
            fn localize(&self, _: &[ChunkPoint], _: &[f64; 9]) -> GlobalLocalizationResult {
                self.entered.wait();
                self.release.wait();
                GlobalLocalizationResult {
                    success: false,
                    message: "mock_done".to_owned(),
                    ..GlobalLocalizationResult::default()
                }
            }
        }

        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-async-progress-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        let map_pcd = dir.join("map.pcd");
        fs::write(
            &map_pcd,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4\nDATA ascii\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n",
        )
        .expect("write pcd");

        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        let mut backend = LtlioBackend::with_global_localizer(Box::new(BarrierLocalizer {
            entered: Arc::clone(&entered),
            release: Arc::clone(&release),
        }));
        assert!(backend.configure(&SlamConfig::default()).ok);
        assert!(backend.load_map(map_pcd.to_str().unwrap()).ok);
        backend.outputs.odometry_odom_body = Some(Pose3d::default());
        backend.latest_registered_body = vec![ChunkPoint {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            intensity: 1.0,
        }];

        let st = backend.start_relocalize_async(None, RelocalizationSearch::Global);
        assert!(st.ok, "start_relocalize_async failed: {}", st.message);
        entered.wait();
        let snap = backend.outputs().relocalization_progress;
        assert!(snap.active);
        assert_eq!(snap.phase, "global_search");
        assert_eq!(snap.attempt, 1);
        release.wait();
        backend.cancel_relocalize_async();
        let _ = fs::remove_dir_all(&dir);
    }

    // Async relocalization completing after elevator entry must be discarded without updating map->odom.
    #[test]
    fn async_reloc_discards_result_on_elevator_entry() {
        use crate::native_relocalizer::GlobalLocalizationResult;

        struct SucceedingBarrierLocalizer {
            entered: Arc<Barrier>,
            release: Arc<Barrier>,
        }

        impl GlobalLocalizer for SucceedingBarrierLocalizer {
            fn available(&self) -> bool {
                true
            }
            fn set_map(&mut self, _: &[ChunkPoint]) -> Result<(), String> {
                Ok(())
            }
            fn has_map(&self) -> bool {
                true
            }
            fn localize(&self, _: &[ChunkPoint], _: &[f64; 9]) -> GlobalLocalizationResult {
                self.entered.wait();
                self.release.wait();
                GlobalLocalizationResult {
                    success: true,
                    pose_col_major: [
                        1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 3.0, 4.0, 0.0,
                        1.0,
                    ],
                    score_percentage: 0.95,
                    message: "mock_ok".to_owned(),
                    ..GlobalLocalizationResult::default()
                }
            }
        }

        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-elev-discard-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        let map_pcd = dir.join("map.pcd");
        fs::write(
            &map_pcd,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4\nDATA ascii\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n",
        )
        .expect("write pcd");

        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        let mut backend = LtlioBackend::with_global_localizer(Box::new(SucceedingBarrierLocalizer {
            entered: Arc::clone(&entered),
            release: Arc::clone(&release),
        }));
        assert!(backend.configure(&SlamConfig::default()).ok);
        assert!(backend.load_map(map_pcd.to_str().unwrap()).ok);
        backend.outputs.odometry_odom_body = Some(Pose3d::default());
        backend.latest_registered_body = vec![ChunkPoint {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            intensity: 1.0,
        }];

        assert!(backend.start_relocalize_async(None, RelocalizationSearch::Global).ok);
        entered.wait();
        backend.outputs.elevator.active = true;
        release.wait();

        let deadline = Instant::now() + std::time::Duration::from_secs(2);
        let completed = loop {
            if let Some(st) = backend.poll_relocalize_async() {
                break st;
            }
            assert!(Instant::now() < deadline, "async relocalize timed out");
            std::thread::sleep(std::time::Duration::from_millis(5));
        };
        assert!(!completed.ok);
        assert_eq!(completed.message, "async_relocalization_transport_changed");
        assert!(backend.outputs().map_odom_tf.is_none());
        let _ = fs::remove_dir_all(&dir);
    }

    // YAML bbs3d overrides merge over defaults and survive async map loads.
    #[test]
    fn profile_bbs3d_config_survives_async_load() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-bbs3d-cfg-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        fs::write(
            dir.join("common.yaml"),
            "slam:\n  global_relocalization_max_fitness: 0.0144\n  global_relocalization_min_overlap: 0.80\n  bbs3d:\n    min_level_res: 0.2\n    max_level: 5\n    trans_search_margin: 1.0\n    roll_pitch_margin_rad: 0.02\n    score_threshold: 0.75\n    source_voxel_size: 0.5\n    source_max_range: 8.0\n    timeout_ms: 30000\n    num_threads: 2\n",
        )
        .expect("write common yaml");
        let cfg_path = dir.join("slam_outdoor.yaml");
        fs::write(
            &cfg_path,
            "defaults: common.yaml\nglobal_relocalization_max_fitness: 0.04\nglobal_relocalization_min_overlap: 0.65\nbbs3d:\n  min_level_res: 0.5\n  max_level: 6\n  source_max_range: 20.0\n  roll_pitch_margin_rad: 0.05\n  score_threshold: 0.65\n  timeout_ms: 15000\n  num_threads: 4\n",
        )
        .expect("write yaml");
        let map_pcd = dir.join("map.pcd");
        fs::write(
            &map_pcd,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4\nDATA ascii\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n",
        )
        .expect("write pcd");

        let mut backend = LtlioBackend::new();
        let mut slam_cfg = SlamConfig::default();
        slam_cfg.config_path = cfg_path.to_string_lossy().into_owned();
        assert!(backend.configure(&slam_cfg).ok);

        {
            let reloc = backend.relocalizer.lock().unwrap();
            let bbs = reloc.bbs3d_config().expect("bbs3d config");
            assert!((bbs.source_max_range - 20.0).abs() < 1e-9);
            assert!((bbs.min_level_res - 0.5).abs() < 1e-9);
            assert_eq!(bbs.max_level, 6);
            assert!((bbs.trans_search_margin - 1.0).abs() < 1e-9);
            assert!((bbs.source_voxel_size - 0.5).abs() < 1e-9);
            assert!((bbs.roll_pitch_margin - 0.05).abs() < 1e-9);
            assert!((bbs.score_threshold - 0.65).abs() < 1e-9);
            assert_eq!(bbs.timeout_ms, 15_000);
            assert_eq!(bbs.num_threads, 4);
            assert!((reloc.config().global_max_fitness - 0.04).abs() < 1e-9);
            assert!((reloc.config().global_min_overlap - 0.65).abs() < 1e-9);
        }

        assert!(backend.start_load_map_async(map_pcd.to_str().unwrap()).ok);
        let deadline = Instant::now() + std::time::Duration::from_secs(5);
        loop {
            if let Some(st) = backend.poll_load_map_async() {
                assert!(st.ok, "async map load failed: {}", st.message);
                break;
            }
            assert!(Instant::now() < deadline, "async map load timed out");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let reloc = backend.relocalizer.lock().unwrap();
        let bbs = reloc.bbs3d_config().expect("bbs3d config after async load");
        assert!((bbs.source_max_range - 20.0).abs() < 1e-9);
        assert_eq!(bbs.timeout_ms, 15_000);
        assert_eq!(bbs.num_threads, 4);
        let _ = fs::remove_dir_all(&dir);
    }

    // IMU gap / backward clock jump triggers recovery reset; mid-turn init is rejected.
    #[test]
    fn imu_gap_jump_recovery_and_turn_init_guard() {
        let mut backend = LtlioBackend::new();
        let mut fe = LtlioFrontendConfig::default();
        fe.imu.imu_init_samples = 5;
        fe.imu.static_acc_thresh = 0.3;
        fe.imu.static_gyro_thresh = 0.02;
        fe.imu.max_imu_gap_s = 0.25;
        backend.configure_frontend(fe);
        assert!(backend.configure(&SlamConfig::default()).ok);

        let mk_imu = |stamp_s: f64, gz: f64| ImuSample {
            stamp_s,
            ax: 0.0,
            ay: 0.0,
            az: 9.81,
            gx: 0.0,
            gy: 0.0,
            gz,
            ..ImuSample::default()
        };

        // Constant turning (0.5 rad/s) must NOT pass static IMU initialization.
        for i in 0..8 {
            let _ = backend.feed_imu(&mk_imu(1.0 + i as f64 * 0.01, 0.5));
        }
        assert!(!backend.frontend().is_imu_initialized());

        // Stationary samples flush any leftover turning samples and initialize cleanly.
        for i in 0..10 {
            assert!(backend.feed_imu(&mk_imu(2.0 + i as f64 * 0.01, 0.005)).ok);
        }
        assert!(backend.frontend().is_imu_initialized());

        // Forward IMU gap > 0.25 s triggers clean reset instead of ESKF blowup.
        let _ = backend.feed_imu(&mk_imu(2.60, 0.0));
        assert!(!backend.frontend().is_imu_initialized());
        assert_eq!(backend.outputs().reason, "sensor_time_jump_reset_mapping");

        // Re-initialize at t = 2.6..2.65, then backward jump > 5 s recovers instead of wedging.
        for i in 1..=6 {
            assert!(backend.feed_imu(&mk_imu(2.60 + i as f64 * 0.01, 0.0)).ok);
        }
        assert!(backend.frontend().is_imu_initialized());
        for i in 0..6 {
            assert!(backend.feed_imu(&mk_imu(100.0 + i as f64 * 0.01, 0.0)).ok);
        }
        assert!(backend.frontend().is_imu_initialized());
        for i in 0..6 {
            assert!(backend.feed_imu(&mk_imu(1.0 + i as f64 * 0.01, 0.0)).ok);
        }
        assert!(backend.frontend().is_imu_initialized());
    }

    // YAML body_self_filter_box strips rear leg points beyond blind_m while keeping exterior hits.
    #[test]
    fn body_self_filter_drops_legs() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-self-filter-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        let cfg_path = dir.join("thunder.yaml");
        fs::write(
            &cfg_path,
            concat!(
                "imu_init_num: 5\n",
                "blind: 0.5\n",
                "r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n",
                "t_il: [-0.011, -0.02329, 0.04412]\n",
                "navigation_body_from_imu_rotation: [0.707106781186548, 0.0, 0.707106781186548, 0.0, -1.0, 0.0, 0.707106781186548, 0.0, -0.707106781186548]\n",
                "navigation_body_from_imu_translation: [0.379456698274331, -0.02329, 0.097177670845584]\n",
                "body_self_filter_box: [-0.42, 0.42, -0.29, 0.29, -0.42, 0.23]\n",
            ),
        )
        .expect("write yaml");

        let mut backend = LtlioBackend::new();
        let mut slam_cfg = SlamConfig::default();
        slam_cfg.config_path = cfg_path.to_string_lossy().into_owned();
        assert!(backend.configure(&slam_cfg).ok);
        assert_eq!(
            backend.frontend().config().body_self_filter_box,
            Some([-0.42, 0.42, -0.29, 0.29, -0.42, 0.23])
        );

        let r_lb = transpose3(&backend.r_bl);
        let t_bl = backend.t_bl;
        let to_lidar = |bp: [f64; 3], offset_ns: i64| -> PointXyzit {
            let p = mat3_vec(&r_lb, sub3(bp, t_bl));
            PointXyzit {
                x: p[0] as f32,
                y: p[1] as f32,
                z: p[2] as f32,
                intensity: 10.0,
                offset_time_ns: offset_ns,
                line: 0,
                tag: 0,
            }
        };

        let mk_imu = |stamp_s: f64| ImuSample {
            stamp_s,
            az: 9.81,
            ..ImuSample::default()
        };
        for i in 0..8 {
            assert!(backend.feed_imu(&mk_imu(1.0 + i as f64 * 0.01)).ok);
        }
        assert!(backend.frontend().is_imu_initialized());

        // Rear wheel-leg hits sit 0.7-0.9 m from the nose LiDAR (> blind_m = 0.5 m).
        let leg_body_pts = [
            [-0.38, 0.25, -0.35],
            [-0.38, -0.25, -0.35],
            [-0.15, 0.24, -0.30],
        ];
        let ext_body_pts = [
            [2.5, 0.0, 0.2],
            [2.5, 0.4, 0.2],
            [0.0, 2.5, 0.2],
            [0.0, -2.5, 0.2],
            [-2.5, 0.0, 0.2],
            [1.5, 0.0, -0.39],
        ];
        let mut pts = Vec::new();
        // Index 0 may be skipped when skip_first=true; duplicate first exterior point there.
        pts.push(to_lidar(ext_body_pts[0], 0));
        for (i, bp) in leg_body_pts.iter().enumerate() {
            let p = to_lidar(*bp, ((i + 1) * 1000) as i64);
            assert!(
                lingtu_slam_core::math::norm3([p.x as f64, p.y as f64, p.z as f64]) > 0.55,
                "test leg point must lie beyond blind_m"
            );
            pts.push(p);
        }
        for (i, bp) in ext_body_pts.iter().enumerate() {
            pts.push(to_lidar(*bp, ((i + 10) * 1000) as i64));
        }

        let frame = LidarFrame {
            stamp_s: 1.05,
            frame_id: "lidar".to_owned(),
            points: pts,
        };
        assert!(backend.feed_lidar(&frame).ok);
        assert!(backend.feed_imu(&mk_imu(1.08)).ok);

        let outputs = backend.outputs();
        let reg = outputs
            .registered_cloud_body
            .as_ref()
            .expect("registered body cloud");
        assert_eq!(reg.points.len(), ext_body_pts.len());
        for p in &reg.points {
            let inside = p.x >= -0.42
                && p.x <= 0.42
                && p.y >= -0.29
                && p.y <= 0.29
                && p.z >= -0.42
                && p.z <= 0.23;
            assert!(!inside, "leg point leaked into registered cloud: {p:?}");
        }

        // Invalid inverted bounds are ignored at YAML boundary.
        let bad_path = dir.join("bad.yaml");
        fs::write(&bad_path, "body_self_filter_box: [0.5, -0.5, -0.2, 0.2, -0.3, 0.2]\n")
            .expect("write bad yaml");
        let mut bad_cfg = SlamConfig::default();
        bad_cfg.config_path = bad_path.to_string_lossy().into_owned();
        assert!(backend.configure(&bad_cfg).ok);
        assert!(backend.frontend().config().body_self_filter_box.is_none());
        let _ = fs::remove_dir_all(&dir);
    }

    // YAML max_patch_snapshots and LINGTU_SLAM_MAX_PATCH_SNAPSHOTS wire into OnlineMappingConfig.
    #[test]
    fn patch_cap_env() {
        struct EnvGuard(&'static str, Option<String>);
        impl Drop for EnvGuard {
            fn drop(&mut self) {
                match self.1 {
                    Some(ref v) => std::env::set_var(self.0, v),
                    None => std::env::remove_var(self.0),
                }
            }
        }

        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-patch-cap-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        fs::write(
            dir.join("common.yaml"),
            "slam:\n  max_patch_snapshots: 42\n",
        )
        .expect("write common yaml");
        let cfg_path = dir.join("slam.yaml");
        fs::write(&cfg_path, "defaults: common.yaml\n").expect("write yaml");

        let mut backend = LtlioBackend::new();
        let mut slam_cfg = SlamConfig::default();
        slam_cfg.config_path = cfg_path.to_string_lossy().into_owned();
        assert!(backend.configure(&slam_cfg).ok);
        assert_eq!(backend.online_loop().config().max_patch_snapshots, 42);

        let mut om = OnlineMappingConfig::default();
        apply_online_env(&mut om, |k| match k {
            "LINGTU_SLAM_MAX_PATCH_SNAPSHOTS" => Some("12".to_owned()),
            _ => None,
        });
        assert_eq!(om.max_patch_snapshots, 12);

        let _g_cap = EnvGuard(
            "LINGTU_SLAM_MAX_PATCH_SNAPSHOTS",
            std::env::var("LINGTU_SLAM_MAX_PATCH_SNAPSHOTS").ok(),
        );
        std::env::set_var("LINGTU_SLAM_MAX_PATCH_SNAPSHOTS", "16");
        assert!(backend.configure(&slam_cfg).ok);
        assert_eq!(backend.online_loop().config().max_patch_snapshots, 16);

        let _ = fs::remove_dir_all(&dir);
    }

    // Parses relocalization_scan_max_range_m and verifies shipped slam.yaml thresholds.
    #[test]
    fn reloc_scan_range_and_yaml() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-scan-range-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");

        let cfg_path = dir.join("custom.yaml");
        fs::write(&cfg_path, "relocalization_scan_max_range_m: 9.5\n").expect("write yaml");
        let doc = read_profile(&cfg_path).expect("read yaml");
        let (_, _, reloc, _, _, _) = parse_profile_configs(&doc);
        assert!((reloc.scan_max_range_m - 9.5).abs() < 1e-9);

        fs::write(&cfg_path, "relocalization_scan_max_range_m: -3.0\n").expect("write neg yaml");
        let neg_doc = read_profile(&cfg_path).expect("read neg yaml");
        let (_, _, neg_reloc, _, _, _) = parse_profile_configs(&neg_doc);
        assert_eq!(neg_reloc.scan_max_range_m, 0.0);

        let shipped = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../../../config/system/settings/slam.yaml");
        let shipped_raw = read_profile(&shipped).expect("read slam.yaml");
        let shipped_doc = shipped_raw.get("slam").expect("slam section");
        let (s_fe, s_om, s_reloc, _, s_track, _) = parse_profile_configs(shipped_doc);
        let (raw_fe, _, _, _, _, raw_rt) = parse_profile_configs(&shipped_raw);
        assert!((raw_fe.max_range_m - 45.0).abs() < 1e-9);
        assert!(raw_rt.gnss_fusion.enabled);
        assert!((s_fe.max_range_m - 45.0).abs() < 1e-9);
        assert_eq!(s_fe.imu.imu_init_samples, 100);
        assert!((s_fe.imu.noise.acc_noise_var - 0.02236_f64.powi(2)).abs() < 1e-12);
        assert!((s_fe.imu.noise.gyro_noise_var - 0.02236_f64.powi(2)).abs() < 1e-12);
        assert!((s_fe.imu.noise.acc_bias_rw_var - 0.000707_f64.powi(2)).abs() < 1e-15);
        assert!((s_fe.imu.noise.gyro_bias_rw_var - 0.000707_f64.powi(2)).abs() < 1e-15);
        assert!((s_fe.ikd_map.local_map_cube_len - 160.0).abs() < 1e-9);
        assert!(s_fe.hybrid_enabled);
        assert!((s_fe.lidar_range_sigma_m - 0.02).abs() < 1e-9);
        assert!((s_fe.lidar_angle_sigma_deg - 0.05).abs() < 1e-9);
        assert_eq!(s_om.max_patch_snapshots, 12_000);
        assert!((s_om.keyframe_distance_m - 0.25).abs() < 1e-9);
        assert!((s_om.keyframe_min_interval_s - 0.35).abs() < 1e-9);
        assert!((s_om.patch_voxel_m - 0.06).abs() < 1e-9);
        assert_eq!(s_om.online_config.submap_half_window, 16);
        assert!((s_om.online_config.voxel_m - 0.25).abs() < 1e-9);
        assert!((s_om.online_config.min_time_s - 12.0).abs() < 1e-9);
        assert!((s_om.online_config.confirm_distance_m - 0.6).abs() < 1e-9);
        assert!((s_track.max_alignment_translation_m - 1.50).abs() < 1e-9);
        assert!((s_reloc.global_max_fitness - 0.045).abs() < 1e-9);
        assert!((s_reloc.global_min_overlap - 0.62).abs() < 1e-9);
        assert!((s_reloc.scan_max_range_m - 25.0).abs() < 1e-9);
        assert!((s_reloc.bbs3d.source_max_range - 25.0).abs() < 1e-9);
        assert!((s_reloc.bbs3d.score_threshold - 0.60).abs() < 1e-9);
        assert_eq!(s_reloc.bbs3d.roll_pitch_margin, 0.0);
        assert_eq!(s_reloc.bbs3d.num_threads, 3);

        let _ = fs::remove_dir_all(&dir);
    }

    // Switching from localization to mapping clears stale saved_map_cloud_map and async save
    // preserves capture-time observation_sequence without resurrecting the previous map cloud.
    #[test]
    fn mapping_save_clears_stale_cloud() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-stale-save-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");

        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);

        // Build and save Map A via OnlineLoopBackend so we can load it in localization mode.
        let map_a_dir = dir.join("map_a");
        fs::create_dir_all(&map_a_dir).expect("mkdir map_a");
        let mut ol = OnlineLoopBackend::new(OnlineMappingConfig::default()).expect("online loop");
        let mut room_pts = Vec::new();
        for ix in -4..=4 {
            for iy in -4..=4 {
                room_pts.push(PointXyzit {
                    x: ix as f32 * 0.5,
                    y: iy as f32 * 0.5,
                    z: 0.0,
                    intensity: 1.0,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
            }
        }
        ol.append_keyframe(1.0, &Pose3d::default(), None, &room_pts, false)
            .expect("append kf");
        ol.write_archive(&map_a_dir, &[], [0.0; 3]).expect("write map_a");
        let map_a_pcd = map_a_dir.join("map.pcd");

        assert!(backend.load_map(map_a_pcd.to_str().unwrap()).ok);
        assert!(backend.outputs().map_loaded);
        assert!(backend.outputs().saved_map_cloud_map.is_some());

        // Switching to mapping clears relocalizer RAM, stale saved_map_cloud_map, and points.
        assert!(backend.start_mapping().ok);
        assert!(!backend.outputs().map_loaded);
        assert!(backend.outputs().saved_map_cloud_map.is_none());
        assert_eq!(backend.outputs().saved_map_points, 0);

        // Re-loading Map A loads cleanly and restores saved_map_cloud_map.
        let reload = backend.load_map(map_a_pcd.to_str().unwrap());
        assert!(reload.ok && reload.message == "map_loaded");
        assert!(backend.outputs().saved_map_cloud_map.is_some());

        // Enter mapping again, advance observation_sequence before and during async save.
        assert!(backend.start_mapping().ok);
        assert!(backend.outputs().saved_map_cloud_map.is_none());
        backend
            .online_loop
            .append_keyframe(2.0, &Pose3d::default(), None, &room_pts, false)
            .expect("append mapping kf");
        backend.outputs.observation_sequence = 42;

        let map_b_pcd = dir.join("map_b").join("map.pcd");
        assert!(backend.start_save_map_async(map_b_pcd.to_str().unwrap()).ok);
        assert!(backend.save_map_async_in_flight());
        // Simulate new LiDAR frames arriving while async save runs.
        backend.outputs.observation_sequence = 77;

        let mut done = None;
        for _ in 0..400 {
            if let Some(st) = backend.poll_save_map_async() {
                done = Some(st);
                break;
            }
            thread::sleep(std::time::Duration::from_millis(5));
        }
        let st = done.expect("async save timed out");
        assert!(st.ok, "async save failed: {}", st.message);
        let out = backend.outputs();
        assert!(out.saved_map_cloud_map.is_none());
        assert!(out.saved_map_points > 0);
        assert_eq!(out.saved_map_observation_sequence, 42);

        let _ = fs::remove_dir_all(&dir);
    }

    // restore_mapping and restore_mapping_loaded must keep saved_map_cloud_map and
    // saved_map_points populated while preserving the relocalization-required contract.
    #[test]
    fn restore_mapping_keeps_saved_map() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-restore-map-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        let map_dir = dir.join("saved_map");
        fs::create_dir_all(&map_dir).expect("mkdir saved_map");

        let mut ol = OnlineLoopBackend::new(OnlineMappingConfig::default()).expect("online loop");
        let mut pts = Vec::new();
        for ix in -4..=4 {
            for iy in -4..=4 {
                pts.push(PointXyzit {
                    x: ix as f32 * 0.5,
                    y: iy as f32 * 0.5,
                    z: 0.0,
                    intensity: 1.0,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
            }
        }
        ol.append_keyframe(1.0, &Pose3d::default(), None, &pts, false)
            .expect("append kf");
        ol.write_archive(&map_dir, &[], [0.0; 3])
            .expect("write archive");
        let map_pcd = map_dir.join("map.pcd");
        let map_pcd_str = map_pcd.to_str().unwrap();

        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);

        let st = backend.restore_mapping(map_pcd_str);
        assert!(st.ok, "restore_mapping failed: {}", st.message);
        let out = backend.outputs();
        assert!(out.map_loaded);
        assert!(out.saved_map_points > 0);
        assert!(out.saved_map_cloud_map.is_some());
        assert_eq!(out.state, SlamState::Localizing);
        assert_eq!(out.reason, "mapping_restored_relocalization_required");

        // Direct restore_mapping_loaded after load_map must satisfy the same contract.
        let st2 = backend.restore_mapping_loaded(map_pcd_str);
        assert!(st2.ok, "restore_mapping_loaded failed: {}", st2.message);
        let out2 = backend.outputs();
        assert!(out2.map_loaded);
        assert!(out2.saved_map_points > 0);
        assert!(out2.saved_map_cloud_map.is_some());
        assert_eq!(out2.state, SlamState::Localizing);
        assert_eq!(out2.reason, "mapping_restored_relocalization_required");

        let _ = fs::remove_dir_all(&dir);
    }

    // Transient IMU/LiDAR time jump during Mapping resets frontend only and preserves online_loop keyframes.
    #[test]
    fn time_jump_preserves_mapping() {
        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);
        assert!(backend.start_mapping().ok);

        let pts = vec![PointXyzit {
            x: 2.0,
            y: 1.0,
            z: 0.0,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        }];
        backend
            .online_loop
            .append_keyframe(10.0, &Pose3d::translation(5.0, 2.0, 0.0), None, &pts, false)
            .expect("kf1");
        backend
            .online_loop
            .append_keyframe(12.0, &Pose3d::translation(8.0, 2.0, 0.0), None, &pts, false)
            .expect("kf2");
        backend.outputs.odometry_odom_body = Some(Pose3d::translation(8.0, 2.0, 0.0));
        backend.outputs.map_odom_tf = Some(Transform3d::default());

        backend.handle_sensor_time_jump("imu_gap_exceeded");
        assert_eq!(backend.online_loop().keyframe_count(), 2);
        assert!(backend.pending_relocalized_link);
        let anchor_tf = backend
            .outputs()
            .map_odom_tf
            .expect("mapping jump keeps map_odom_tf anchor")
            .pose;
        assert!((anchor_tf.x - 8.0).abs() < 1e-9);
        assert!((anchor_tf.y - 2.0).abs() < 1e-9);
        // Even a backward timestamp after discontinuity rebases cleanly without wiping history.
        assert!(backend
            .online_loop
            .should_accept_keyframe(1.0, &Pose3d::default(), true));
    }

    // Online loop adjustments only bump source_epoch / map_frame_jump above 5 cm or 0.5 deg.
    #[test]
    fn loop_epoch_bump_throttled() {
        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);
        assert!(backend.start_mapping().ok);
        backend.outputs.map_odom_tf = Some(Transform3d {
            frame_id: "map".to_owned(),
            child_frame_id: "odom".to_owned(),
            pose: Pose3d::default(),
        });
        let epoch0 = backend.outputs.source_epoch;
        let jump0 = backend.outputs.map_frame_jump_sequence;

        // 2 cm adjustment: updates map_odom_tf smoothly without bumping source_epoch.
        let mut tiny = crate::online_loop::OnlineLoopSummary::default();
        tiny.keyframes = 5;
        tiny.loops = 1;
        tiny.optimizations = 1;
        tiny.latest_map_odom = Some(Pose3d::translation(0.02, 0.0, 0.0));
        backend.apply_online_loop_summary(10.0, tiny, None);
        assert_eq!(backend.outputs.source_epoch, epoch0);
        assert_eq!(backend.outputs.map_frame_jump_sequence, jump0);
        assert!((backend.outputs.map_odom_tf.as_ref().unwrap().pose.x - 0.02).abs() < 1e-9);

        // 12 cm jump: bumps source_epoch and map_frame_jump_sequence.
        let mut big = crate::online_loop::OnlineLoopSummary::default();
        big.keyframes = 6;
        big.loops = 2;
        big.optimizations = 2;
        big.latest_map_odom = Some(Pose3d::translation(0.14, 0.0, 0.0));
        backend.apply_online_loop_summary(11.0, big, None);
        assert!(backend.outputs.source_epoch > epoch0);
        assert_eq!(backend.outputs.map_frame_jump_sequence, jump0 + 1);
        assert!(backend.outputs.map_frame_jump);
    }

    // Stale alignment_update completing while state is Lost must not overwrite Lost -> Tracking.
    #[test]
    fn alignment_keeps_lost_state() {
        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);
        backend.mode = SlamMode::Localization;
        backend.outputs.map_odom_tf = Some(Transform3d::default());
        backend.outputs.state = SlamState::Lost;
        backend.outputs.reason = "lidar_stream_stale".to_owned();
        backend.outputs.localization_quality = 0.0;
        backend.outputs.confidence = 0.0;

        let mut outcome = RelocalizeOutcome::default();
        outcome.ok = true;
        outcome.engine = "icp_refine".to_owned();
        outcome.message = "aligned".to_owned();
        outcome.map_odom = Pose3d::translation(0.05, 0.0, 0.0);
        outcome.map_body = Pose3d::translation(0.05, 0.0, 0.0);
        outcome.icp.converged = true;
        outcome.icp.fitness = 0.01;
        outcome.icp.inliers = 120;
        outcome.icp.evaluated_points = 150;
        outcome.icp.pos_cov_trace = 0.02;

        let st = backend.apply_relocalize_outcome(outcome.clone(), true, Some(Pose3d::default()));
        assert!(st.ok);
        assert_eq!(backend.outputs.state, SlamState::Lost);
        assert_eq!(backend.outputs.reason, "lidar_stream_stale");
        assert_eq!(backend.outputs.localization_quality, 0.0);

        // Non-alignment full relocalization can recover from Lost -> Tracking.
        let st_full = backend.apply_relocalize_outcome(outcome, false, Some(Pose3d::default()));
        assert!(st_full.ok);
        assert_eq!(backend.outputs.state, SlamState::Tracking);
    }

    // Map A->B async load clears Map A relocalizer + TF immediately, and start_odometry preempts load.
    #[test]
    fn async_load_cancel_and_clear() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-load-cancel-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("mkdir");
        let pcd_body = "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4\nDATA ascii\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n";
        let map_a = dir.join("map_a.pcd");
        let map_b = dir.join("map_b.pcd");
        fs::write(&map_a, pcd_body).expect("write map_a");
        fs::write(&map_b, pcd_body).expect("write map_b");

        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);
        assert!(backend.load_map(map_a.to_str().unwrap()).ok);
        backend.outputs.map_odom_tf = Some(Transform3d {
            frame_id: "map".to_owned(),
            child_frame_id: "odom".to_owned(),
            pose: Pose3d::translation(9.0, 4.0, 0.0),
        });

        // Starting Map B async load clears Map A TF and loaded state immediately before load finishes.
        assert!(backend.start_load_map_async(map_b.to_str().unwrap()).ok);
        assert!(backend.load_map_async_in_flight());
        assert!(!backend.outputs().map_loaded);
        assert!(backend.outputs().map_odom_tf.is_none());

        // Preempting with start_odometry cancels the load cleanly and discards stale results.
        assert!(backend.start_odometry().ok);
        assert!(!backend.load_map_async_in_flight());
        assert!(backend.poll_load_map_async().is_none());
        assert!(!backend.outputs().map_loaded);

        let _ = fs::remove_dir_all(&dir);
    }

    // cancel_relocalize_async returns immediately without blocking on a slow GlobalLocalizer.
    #[test]
    fn nonblocking_reloc_cancel() {
        use crate::native_relocalizer::GlobalLocalizationResult;

        struct SlowLocalizer {
            entered: Arc<Barrier>,
            release: Arc<Barrier>,
        }
        impl GlobalLocalizer for SlowLocalizer {
            fn available(&self) -> bool {
                true
            }
            fn set_map(&mut self, _: &[ChunkPoint]) -> Result<(), String> {
                Ok(())
            }
            fn has_map(&self) -> bool {
                true
            }
            fn localize(&self, _: &[ChunkPoint], _: &[f64; 9]) -> GlobalLocalizationResult {
                self.entered.wait();
                self.release.wait();
                GlobalLocalizationResult {
                    success: false,
                    message: "cancelled".to_owned(),
                    ..Default::default()
                }
            }
        }

        let dir = std::env::temp_dir().join(format!(
            "lingtu-ltlio-nb-cancel-{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("mkdir");
        let map_pcd = dir.join("map.pcd");
        fs::write(
            &map_pcd,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4\nDATA ascii\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n",
        )
        .expect("write pcd");

        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        let mut backend = LtlioBackend::with_global_localizer(Box::new(SlowLocalizer {
            entered: Arc::clone(&entered),
            release: Arc::clone(&release),
        }));
        assert!(backend.configure(&SlamConfig::default()).ok);
        assert!(backend.load_map(map_pcd.to_str().unwrap()).ok);
        backend.outputs.odometry_odom_body = Some(Pose3d::default());
        backend.latest_registered_body = vec![ChunkPoint {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            intensity: 1.0,
        }];

        assert!(backend
            .start_relocalize_async(None, RelocalizationSearch::Global)
            .ok);
        entered.wait();

        // Worker is still blocked on `release`; cancel_relocalize_async MUST return immediately!
        let t0 = Instant::now();
        backend.cancel_relocalize_async();
        assert!(
            t0.elapsed() < std::time::Duration::from_millis(200),
            "cancel_relocalize_async blocked on worker join"
        );
        assert!(!backend.relocalize_async_in_flight());
        assert!(backend.poll_relocalize_async().is_none());

        // Release retired worker and verify tick reaps it cleanly.
        release.wait();
        let deadline = Instant::now() + std::time::Duration::from_secs(2);
        while !backend.retired_relocalize_jobs.is_empty() && Instant::now() < deadline {
            let _ = backend.tick();
            thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(backend.retired_relocalize_jobs.is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    // High-confidence jump_override on alignment_update must bump source_epoch and
    // map_frame_jump_sequence without setting pending_relocalized_link.
    #[test]
    fn jump_override_emits_frame_jump() {
        let mut backend = LtlioBackend::new();
        assert!(backend.configure(&SlamConfig::default()).ok);
        backend.mode = SlamMode::Localization;
        backend.outputs.state = SlamState::Tracking;
        backend.outputs.map_odom_tf = Some(Transform3d::default());
        backend.pending_relocalized_link = false;
        let epoch0 = backend.outputs.source_epoch;
        let jump0 = backend.outputs.map_frame_jump_sequence;

        // Default track_gate max_alignment_translation_m is 0.60 m; a 1.0 m high-conf
        // millimeter fit passes via decision.jump_override and must emit map_frame_jump.
        let mut outcome = RelocalizeOutcome::default();
        outcome.ok = true;
        outcome.engine = "icp_refine".to_owned();
        outcome.message = "refined".to_owned();
        outcome.map_odom = Pose3d::translation(1.0, 0.0, 0.0);
        outcome.map_body = Pose3d::translation(1.0, 0.0, 0.0);
        outcome.icp.converged = true;
        outcome.icp.fitness = 0.0012;
        outcome.icp.inliers = 1200;
        outcome.icp.evaluated_points = 1250;
        outcome.icp.pos_cov_trace = 0.0001;

        let st = backend.apply_relocalize_outcome(outcome, true, Some(Pose3d::default()));
        assert!(st.ok, "high-conf jump_override rejected: {}", st.message);
        assert!(backend.outputs.source_epoch > epoch0);
        assert!(backend.outputs.map_frame_jump);
        assert_eq!(backend.outputs.map_frame_jump_sequence, jump0 + 1);
        assert!(!backend.pending_relocalized_link);

        // parse_profile_configs syncs track_against_map_max_tilt_deg into MapIcp and gates.
        let mut map = std::collections::BTreeMap::new();
        map.insert(
            "track_against_map_max_tilt_deg".to_owned(),
            YamlValue::Float(8.0),
        );
        let doc = YamlValue::Map(map);
        let (_, _, reloc, gate, track_gate, _) = parse_profile_configs(&doc);
        let expected = 8.0_f64.to_radians();
        assert!((track_gate.max_alignment_tilt_rad - expected).abs() < 1e-12);
        assert!((gate.max_alignment_tilt_rad - expected).abs() < 1e-12);
        assert!((reloc.map_icp.max_refine_tilt_rad - expected).abs() < 1e-12);
    }

    // End-to-end LtlioBackend test: mapping records GNSS priors & georef.json on save_map,
    // load_map restores georef.json, RTK-seeded relocalize succeeds WITHOUT global BBS3D,
    // and a 12 m false-corridor relocalization candidate is vetoed.
    #[test]
    fn gnss_save_load_rtk_seed_and_veto() {
        use lingtu_map_opt_core::georef::{
            enu_to_lla, read_georef_json, read_gnss_priors_txt, GEOREF_FILENAME,
            GNSS_PRIORS_FILENAME,
        };

        let dir = std::env::temp_dir().join(format!(
            "lingtu_gnss_e2e_{}_{}",
            std::process::id(),
            new_source_epoch()
        ));
        let map_dir = dir.join("outdoor_map");
        fs::create_dir_all(&map_dir).expect("mkdir");

        // Build a consistent 3D outdoor courtyard (ground + 4 vertical walls at +-4 m)
        // with deterministic in-plane jitter to avoid periodic lattice aliasing in ICP.
        let mut world_pts: Vec<[f32; 3]> = Vec::new();
        let mut h_idx: u32 = 1;
        let mut jitter = || -> f32 {
            h_idx = h_idx.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (((h_idx >> 8) as f32) / ((1u32 << 24) as f32) - 0.5) * 0.18
        };
        for ix in -16..=16 {
            for iy in -16..=16 {
                world_pts.push([ix as f32 * 0.25 + jitter(), iy as f32 * 0.25 + jitter(), 0.0]);
            }
        }
        for i in -16..=16 {
            for iz in 1..=10 {
                let c = i as f32 * 0.25;
                let z = iz as f32 * 0.25;
                world_pts.push([c + jitter(), 4.0, z + jitter() * 0.4]);
                world_pts.push([c + jitter(), -4.0, z + jitter() * 0.4]);
                world_pts.push([4.0, c + jitter(), z + jitter() * 0.4]);
                world_pts.push([-4.0, c + jitter(), z + jitter() * 0.4]);
            }
        }
        let scan_at_x = |robot_x: f32| -> (Vec<PointXyzit>, Vec<ChunkPoint>) {
            let mut b = Vec::with_capacity(world_pts.len());
            let mut c = Vec::with_capacity(world_pts.len());
            for &[wx, wy, wz] in &world_pts {
                let x = wx - robot_x;
                b.push(PointXyzit {
                    x,
                    y: wy,
                    z: wz,
                    intensity: 15.0,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
                c.push(ChunkPoint { x, y: wy, z: wz, intensity: 15.0 });
            }
            (b, c)
        };
        let (_, chunk_pts_origin) = scan_at_x(0.0);

        // Use UnavailableGlobalLocalizer to prove blind global BBS3D is NOT used!
        let mut backend =
            LtlioBackend::with_global_localizer(Box::new(UnavailableGlobalLocalizer));
        assert!(backend.configure(&SlamConfig::default()).ok);
        assert!(backend.set_mode(SlamMode::Mapping, "").ok);

        let origin = [31.3025, 121.5092, 6.0];
        let make_fix = |stamp_s: f64, enu: [f64; 3]| {
            let (lat, lon, alt) = enu_to_lla(enu, origin[0], origin[1], origin[2]);
            GnssFixSample {
                stamp_s,
                latitude: lat,
                longitude: lon,
                altitude: alt,
                fix_type: FIX_TYPE_RTK_FIXED,
                position_covariance: [0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0008],
                num_sat: 28,
                num_sat_used: 22,
                hdop: 0.7,
                rtcm_age_s: 0.4,
            }
        };
        let make_hdg = |stamp_s: f64, yaw_enu: f64| GnssHeadingSample {
            stamp_s,
            yaw_enu_rad: yaw_enu,
            yaw_std_rad: 0.5_f64.to_radians(),
            heading_deg: 90.0,
            pitch_rad: 0.0,
            baseline_m: 0.50,
            heading_fix_type: FIX_TYPE_RTK_FIXED,
            num_sat: 24,
            num_sat_used: 20,
            rtcm_age_s: 0.4,
            valid: true,
        };

        // Record 2 mapping keyframes with synchronized UM982 RTK fixes + dual-antenna heading.
        for (t, x) in [(10.0_f64, 0.0_f64), (12.0_f64, 1.5_f64)] {
            let (kf_body_pts, kf_chunk_pts) = scan_at_x(x as f32);
            let pose = Pose3d::translation(x, 0.0, 0.0);
            backend.feed_gnss_heading(&make_hdg(t, 0.0));
            backend.feed_gnss_fix(&make_fix(t, [x, 0.0, 0.0]));
            let ctx = GnssScanContext {
                stamp_s: t,
                odom_body: pose,
                current_map_odom: Some(Pose3d::default()),
                scan_body: &kf_chunk_pts,
                map_loaded: false,
                active_mapping: true,
                lidar_degenerate: false,
                map_tracking_degraded: false,
            };
            assert!(backend.gnss_fusion.on_lidar_scan(&ctx).is_none());
            backend
                .online_loop
                .append_keyframe(t, &pose, (x == 0.0).then_some(&pose), &kf_body_pts, false)
                .expect("append kf");
        }

        let map_pcd = map_dir.join("map.pcd");
        let save_st = backend.save_map(map_pcd.to_str().unwrap());
        assert!(save_st.ok, "save_map failed: {}", save_st.message);

        let georef = read_georef_json(&map_dir.join(GEOREF_FILENAME)).expect("georef.json");
        assert!(georef.locked);
        let priors =
            read_gnss_priors_txt(&map_dir.join(GNSS_PRIORS_FILENAME)).expect("gnss_priors.txt");
        assert_eq!(priors.len(), 2, "expected 2 timestamp-matched GNSS priors");

        // Switch to Localization mode, load saved map, feed live RTK fix near x=0.15 m,
        // and verify relocalize(None, Automatic) succeeds using ONLY the RTK seed (no BBS3D).
        let loc_st = backend.set_mode(SlamMode::Localization, map_pcd.to_str().unwrap());
        assert!(loc_st.ok, "set_mode(Localization) failed: {}", loc_st.message);
        backend.outputs.stamp_s = 20.0;
        backend.outputs.scan_end_s = 20.0;
        backend.outputs.odometry_odom_body = Some(Pose3d::default());
        backend.outputs.state_estimation_at_scan = Some(Pose3d::default());
        backend.latest_registered_body = chunk_pts_origin.clone();

        // Feed 2 consecutive RTK fixes with 0.35 m offset from true origin (0,0,0) so ICP must
        // genuinely converge from the RTK seed back to (0,0,0) without global BBS3D.
        for t in [19.5_f64, 20.0_f64] {
            backend.feed_gnss_heading(&make_hdg(t, 0.0));
            backend.feed_gnss_fix(&make_fix(t, [0.35, -0.20, 0.0]));
            let ctx = GnssScanContext {
                stamp_s: t,
                odom_body: Pose3d::default(),
                current_map_odom: None,
                scan_body: &chunk_pts_origin,
                map_loaded: true,
                active_mapping: false,
                lidar_degenerate: false,
                map_tracking_degraded: false,
            };
            backend.gnss_fusion.on_lidar_scan(&ctx);
        }

        let reloc_st = backend.relocalize(None, RelocalizationSearch::Automatic);
        assert!(
            reloc_st.ok,
            "RTK-seeded relocalization without BBS3D failed: {}",
            reloc_st.message
        );
        let map_body = backend
            .outputs()
            .relocalization_map_body
            .expect("localized map_body");
        assert!(
            map_body.x.hypot(map_body.y) < 0.08,
            "expected RTK-seeded ICP lock within 8 cm of origin, got ({:.3}, {:.3})",
            map_body.x,
            map_body.y
        );

        // A 5 m in-bounds false-corridor lock (> 3.5 m from verified RTK Fixed) must be vetoed.
        let mut fake = RelocalizeOutcome::default();
        fake.ok = true;
        fake.engine = "global_bbs3d".to_owned();
        fake.map_body = Pose3d::translation(5.0, 0.0, 0.0);
        fake.map_odom = Pose3d::translation(5.0, 0.0, 0.0);
        fake.icp.converged = true;
        fake.icp.fitness = 0.01;
        fake.icp.inliers = 200;
        fake.icp.evaluated_points = 250;
        fake.icp.pos_cov_trace = 0.01;
        let veto_st = backend.apply_relocalize_outcome(fake, false, Some(Pose3d::default()));
        assert!(!veto_st.ok, "12 m false corridor lock must be vetoed");
        assert!(
            veto_st.message.starts_with("gnss_relocalization_veto"),
            "unexpected rejection reason: {}",
            veto_st.message
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn gnss_fusion_yaml_profile_parsed() {
        let mut gf_map = std::collections::BTreeMap::new();
        gf_map.insert("enabled".to_owned(), YamlValue::Bool(true));
        gf_map.insert(
            "antenna_offset_m".to_owned(),
            YamlValue::Seq(vec![
                YamlValue::Float(0.18),
                YamlValue::Float(-0.05),
                YamlValue::Float(0.32),
            ]),
        );
        gf_map.insert("baseline_length_m".to_owned(), YamlValue::Float(0.48));
        gf_map.insert("baseline_length_tol_m".to_owned(), YamlValue::Float(0.04));
        gf_map.insert("max_rtcm_age_s".to_owned(), YamlValue::Float(4.5));
        gf_map.insert("mapless_auto_anchor".to_owned(), YamlValue::Bool(false));
        gf_map.insert("reloc_false_lock_veto_m".to_owned(), YamlValue::Float(2.8));

        let mut root = std::collections::BTreeMap::new();
        root.insert("gnss_fusion".to_owned(), YamlValue::Map(gf_map));
        let (_, _, _, _, _, rt) = parse_profile_configs(&YamlValue::Map(root));
        assert!(rt.gnss_fusion.enabled);
        assert_eq!(rt.gnss_fusion.antenna_offset_body_m, [0.18, -0.05, 0.32]);
        assert!((rt.gnss_fusion.baseline_length_nominal_m - 0.48).abs() < 1e-12);
        assert!((rt.gnss_fusion.baseline_length_tol_m - 0.04).abs() < 1e-12);
        assert!((rt.gnss_fusion.max_rtcm_age_s - 4.5).abs() < 1e-12);
        assert!(!rt.gnss_fusion.mapless_auto_anchor);
        assert!((rt.gnss_fusion.reloc_false_lock_veto_m - 2.8).abs() < 1e-12);

        // Per-robot env overrides compiled from robot.yaml override shared slam.yaml defaults.
        let mut gf = rt.gnss_fusion;
        apply_gnss_env(&mut gf, |k| match k {
            "LINGTU_SLAM_GNSS_ENABLED" => Some("0".to_owned()),
            "LINGTU_SLAM_GNSS_ANTENNA_OFFSET_M" => Some("0.10,0.02,0.35".to_owned()),
            "LINGTU_SLAM_GNSS_BASELINE_LENGTH_M" => Some("0.52".to_owned()),
            "LINGTU_SLAM_GNSS_BASELINE_LENGTH_TOL_M" => Some("0.03".to_owned()),
            "LINGTU_SLAM_GNSS_MAX_RTCM_AGE_S" => Some("3.5".to_owned()),
            "LINGTU_SLAM_GNSS_INDOOR_CEILING_GUARD" => Some("false".to_owned()),
            _ => None,
        });
        assert!(!gf.enabled);
        assert_eq!(gf.antenna_offset_body_m, [0.10, 0.02, 0.35]);
        assert!((gf.baseline_length_nominal_m - 0.52).abs() < 1e-12);
        assert!((gf.baseline_length_tol_m - 0.03).abs() < 1e-12);
        assert!((gf.max_rtcm_age_s - 3.5).abs() < 1e-12);
        assert!(!gf.indoor_ceiling_guard);
    }

    #[test]
    fn check_livox_tag_yaml_override() {
        let mut root = std::collections::BTreeMap::new();
        let (fe_def, _, _, _, _, _) = parse_profile_configs(&YamlValue::Map(root.clone()));
        assert!(fe_def.check_livox_tag);

        root.insert("check_livox_tag".to_owned(), YamlValue::Bool(false));
        let (fe_off, _, _, _, _, _) = parse_profile_configs(&YamlValue::Map(root));
        assert!(!fe_off.check_livox_tag);
    }
}
