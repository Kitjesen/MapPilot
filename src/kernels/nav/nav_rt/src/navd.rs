//! Pure-Rust navigation daemon core components:
//! - `NavdConfig`: CLI and environment configuration compatible with `navd`
//! - `OperatorAuthority`: lease-based teleop claim/hold/release + deadman/freshness gating
//! - `ObstacleScene3D`: 3D `LocalObstacleMap` + `ScanGrid` + `evaluate_final_safety_with_grid`
//! - `GlobalPlanWorker`: async background `PlannerSession` (OctoPlanner3D + `.nav/` cache)
//! - `RollingSegmentPlanner`: A* corridor planner over live `ExplorationExecutionGrid`
//! - `PathTracker`: lookahead & heading-align path follower with smooth deceleration

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, VecDeque};
use std::env;
use std::f64::consts::PI;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
use std::sync::mpsc::{self, Receiver, Sender, SyncSender};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::client::now_header;

use lingtu_map_core_rs::terrain_semantics::{
    CombinedTerrainSemantics, TerrainCostParams, DEFAULT_MIN_OBSERVED,
};
use lingtu_mls_core::planner::{LtMlsExternalBlockedRegion, LtMlsPlannerConfig};
use lingtu_mls_core::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use lingtu_mls_core::session::{
    default_planner_config, MapIdentity as MlsMapIdentity, ObservedClearColumn,
    PlanRequest as MlsPlanRequest, PlanResult as MlsPlanResult, PlannerSession, TemporaryOverlay,
};
use lingtu_nav_core::control::{
    apply_braking_scale, evaluate_final_safety_with_grid_pitched, linear_speed, LtNavAxisLimits,
    LtNavCmdSafetyConfig, LtNavCmdSafetyDecision, LtNavFinalEvalInput, LtNavFinalSafetyParams,
    LtNavSmootherConfig, LtNavTwist, LT_NAV_FEEDBACK_OPEN_LOOP, LT_SAFETY_REASON_CMD_LIMITED,
};
use lingtu_nav_core::dyn_astar::{search_pool_size, DynAStar, LT_SCAN_ASTAR_SUCCESS};
use lingtu_nav_core::local_map::{LocalMapConfig, LocalMapMeta, LocalObstacleMap};
use lingtu_nav_core::motion_layer::{
    LtMotionLayerConfig, LtSensorOrigin, MotionLayer, DYNAMIC_PREDICTION_HORIZON_S,
};
use lingtu_nav_core::mppi_3d::Mppi3dConfig;
use lingtu_nav_core::nav_fsm::{LtNavFsmConfig, NavOverlay};
use lingtu_nav_core::recovery::LtNavRecoveryConfig;
use lingtu_nav_core::scan_grid::{
    BodyProfile3d, LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid, ScanGridView,
};
use lingtu_nav_core::surface_classify::{LocalSurfaceClassifier, LocalSurfaceConfig};
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::depth_supplement::{DepthConfig, DepthFrame, DepthIntrinsics, DepthStats};
use crate::geofence::GeofenceStore;
use crate::traversability::RigidTransform;


mod gates;
mod scene;
#[cfg(test)]
mod tests;

pub use gates::*;
pub use scene::*;
pub const SEGMENT_CMD_EXECUTE: i32 = 1;
pub const SEGMENT_CMD_CANCEL: i32 = 2;
pub const SEGMENT_STATE_ACCEPTED: i32 = 1;
pub const SEGMENT_STATE_EXECUTING: i32 = 2;
pub const SEGMENT_STATE_REACHED: i32 = 3;
pub const SEGMENT_STATE_FAILED: i32 = 4;
pub const SEGMENT_STATE_CANCELLED: i32 = 5;
pub const SEGMENT_STATE_STALE_BINDING: i32 = 6;

#[derive(Clone, Debug)]
pub struct NavdConfig {
    pub domain_id: i32,
    pub tick_hz: f64,
    pub status_s: f64,
    pub control_mode: i32,
    pub product: String,
    pub product_session_id: String,
    pub map_path: String,
    pub map_id: String,
    pub map_content_epoch: i64,
    pub map_frame: String,
    pub status_file: Option<PathBuf>,
    pub stop_file: Option<PathBuf>,
    pub estop_latch_file: Option<PathBuf>,
    pub geofence_file: Option<PathBuf>,
    pub inspection_dir: Option<PathBuf>,
    pub publish_cmd_vel: bool,
    pub check_obstacle: bool,
    pub allow_teleop_takeover: bool,
    pub teleop_local_planner: bool,
    pub teleop_cmd_max_age_s: f64,
    pub teleop_max_speed_mps: f64,
    pub teleop_max_yaw_rate: f64,
    pub teleop_min_motion_speed_mps: f64,
    pub max_speed_mps: f64,
    pub min_speed_mps: f64,
    pub max_accel_mps2: f64,
    pub max_yaw_rate_rad_s: f64,
    pub max_yaw_accel_rad_s2: f64,
    pub smoother_x_decel_mps2: Option<f64>,
    pub smoother_y_decel_mps2: Option<f64>,
    pub smoother_yaw_decel_rad_s2: Option<f64>,
    pub heading_align_enter_rad: f64,
    pub heading_align_exit_rad: f64,
    pub lookahead_m: f64,
    pub waypoint_reached_m: f64,
    pub goal_reached_m: f64,
    pub goal_height_tolerance_m: f64,
    pub recovery_translation_speed_mps: f64,
    pub local_block_replan_timeout_s: f64,
    pub max_recoveries: i32,
    pub recovery_backoff_s: f64,
    pub recovery_progress_reset_m: f64,
    pub recovery_rotate_speed: f64,
    pub recovery_escape_distance_m: f64,
    pub recovery_timeout_s: f64,
    pub velocity_smoother_enabled: bool,
    pub obstacle_voxel_size_m: f64,
    pub live_obstacle_inflation_radius_m: f64,
    pub live_obstacle_ray_clear_max_range_m: f64,
    pub collision_cylinder_radius_m: f64,
    pub collision_cylinder_offset_m: f64,
    /// Half-length and half-width for turns and MPPI, including the platform's XY margin.
    pub turn_half_extents_m: Option<[f64; 2]>,
    pub collision_clearance_below_m: f64,
    pub collision_clearance_above_m: f64,
    pub max_step_height_m: f64,
    pub min_tread_depth_m: f64,
    pub max_climb_pitch_rad: f64,
    pub lower_body_half_length_m: f64,
    pub lower_body_half_width_m: f64,
    pub wheelbase_half_length_m: f64,
    pub track_half_width_m: f64,
    pub sensor_offset_x_m: f64,
    pub sensor_offset_y_m: f64,
    pub sensor_offset_z_m: f64,
    pub sensor_roll_rad: f64,
    pub sensor_pitch_rad: f64,
    pub sensor_yaw_rad: f64,
    pub segment_max_distance_m: f64,
    pub segment_max_waypoints: usize,
    pub segment_risk_stop: f64,
    pub segment_risk_resume: f64,
    pub segment_map_max_age_s: f64,
    pub odom_max_age_s: f64,
    pub cloud_max_age_s: f64,
    pub tf_max_age_s: f64,
    pub localization_health_max_age_s: f64,
    pub driver_control_max_age_s: f64,
    pub require_localization_health: Option<bool>,
    pub control_loop_deadline_miss_ratio_limit: f64,
    pub control_loop_p95_utilization_limit: f64,
    pub local_map_debug_points: usize,
    pub depth_supplement: DepthConfig,
    pub glass_guard_enabled: bool,
    pub glass_guard_class_id: u32,
    pub glass_spec_intensity_min: f32,
    pub octo_options: LtMlsPlannerConfig,
    pub terrain_semantics_enabled: bool,
    pub terrain_cost_params: TerrainCostParams,
    pub terrain_semantics_bspline_weight: f64,
}

impl Default for NavdConfig {
    fn default() -> Self {
        Self {
            domain_id: 0,
            tick_hz: 20.0,
            status_s: 0.5,
            control_mode: enums::NavigationControlMode::TELEOP_AVOID,
            product: String::new(),
            product_session_id: String::new(),
            map_path: String::new(),
            map_id: String::new(),
            map_content_epoch: 1,
            map_frame: "map".to_owned(),
            status_file: None,
            stop_file: None,
            estop_latch_file: None,
            geofence_file: None,
            inspection_dir: None,
            publish_cmd_vel: true,
            check_obstacle: true,
            allow_teleop_takeover: true,
            teleop_local_planner: true,
            teleop_cmd_max_age_s: 0.35,
            teleop_max_speed_mps: 0.8,
            teleop_max_yaw_rate: 1.2,
            teleop_min_motion_speed_mps: 0.03,
            max_speed_mps: 0.8,
            min_speed_mps: 0.05,
            max_accel_mps2: 1.2,
            max_yaw_rate_rad_s: 1.2,
            max_yaw_accel_rad_s2: 2.0,
            smoother_x_decel_mps2: None,
            smoother_y_decel_mps2: None,
            smoother_yaw_decel_rad_s2: None,
            heading_align_enter_rad: 0.9,
            heading_align_exit_rad: 0.35,
            lookahead_m: 0.6,
            waypoint_reached_m: 0.35,
            goal_reached_m: 0.25,
            goal_height_tolerance_m: 0.75,
            recovery_translation_speed_mps: 0.42,
            local_block_replan_timeout_s: 1.5,
            max_recoveries: 3,
            recovery_backoff_s: 0.5,
            recovery_progress_reset_m: 0.5,
            recovery_rotate_speed: 0.85,
            recovery_escape_distance_m: 0.35,
            recovery_timeout_s: 10.0,
            velocity_smoother_enabled: true,
            obstacle_voxel_size_m: 0.05,
            live_obstacle_inflation_radius_m: 0.0,
            live_obstacle_ray_clear_max_range_m: 5.0,
            collision_cylinder_radius_m: 0.28,
            collision_cylinder_offset_m: 0.15,
            turn_half_extents_m: None,
            collision_clearance_below_m: 0.20,
            collision_clearance_above_m: 0.80,
            max_step_height_m: 0.25,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.75,
            lower_body_half_length_m: 0.0,
            lower_body_half_width_m: 0.0,
            wheelbase_half_length_m: 0.0,
            track_half_width_m: 0.0,
            sensor_offset_x_m: 0.0,
            sensor_offset_y_m: 0.0,
            sensor_offset_z_m: 0.35,
            sensor_roll_rad: 0.0,
            sensor_pitch_rad: 0.0,
            sensor_yaw_rad: 0.0,
            // Match rolling exploration window diagonal (~8.5 m) and TARE local_route_radius_m (12 m).
            segment_max_distance_m: 12.0,
            segment_max_waypoints: 128,
            // Align with traversability graded_risk_cost ([40, 80) slowdown, >= hard -> 100) so
            // walkable <= 30.5 deg ramps and 16x28 cm stairs stay executable while >= 35 deg stays blocked.
            segment_risk_stop: 75.0,
            segment_risk_resume: 68.0,
            segment_map_max_age_s: 0.35,
            odom_max_age_s: 1.5,
            cloud_max_age_s: 2.0,
            tf_max_age_s: 1.0,
            localization_health_max_age_s: 2.0,
            driver_control_max_age_s: 1.0,
            require_localization_health: None,
            control_loop_deadline_miss_ratio_limit: 0.05,
            control_loop_p95_utilization_limit: 0.85,
            local_map_debug_points: 0,
            depth_supplement: DepthConfig::default(),
            glass_guard_enabled: false,
            glass_guard_class_id: 0,
            glass_spec_intensity_min: crate::specular_glass::DEFAULT_SPEC_INTENSITY_MIN,
            octo_options: default_planner_config(),
            terrain_semantics_enabled: true,
            terrain_cost_params: TerrainCostParams::default(),
            terrain_semantics_bspline_weight: 1.5,
        }
    }
}

fn env_opt(name: &str) -> Option<String> {
    env::var(name).ok().filter(|s| !s.is_empty())
}

fn parse_bool(raw: &str, name: &str) -> Result<bool, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "1" | "true" | "yes" | "on" => Ok(true),
        "0" | "false" | "no" | "off" => Ok(false),
        _ => Err(format!("{name} expects true/false or 1/0")),
    }
}

fn parse_csv_pose6(raw: &str, name: &str) -> Result<[f64; 6], String> {
    let parts: Vec<&str> = raw.split(',').map(str::trim).collect();
    if parts.len() != 6 {
        return Err(format!("{name} expects 6 comma-separated floats (x,y,z,roll,pitch,yaw)"));
    }
    let mut out = [0.0f64; 6];
    for (idx, tok) in parts.iter().enumerate() {
        let v: f64 = tok
            .parse()
            .map_err(|_| format!("invalid {name} component"))?;
        if !v.is_finite() {
            return Err(format!("non-finite value in {name}"));
        }
        out[idx] = v;
    }
    Ok(out)
}

pub fn parse_control_mode(raw: &str) -> Result<i32, String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "autonomy" | "autonomous" | "nav" => Ok(enums::NavigationControlMode::AUTONOMY),
        "teleop" => Ok(enums::NavigationControlMode::TELEOP),
        "teleop_avoid" => Ok(enums::NavigationControlMode::TELEOP_AVOID),
        _ => Err(format!(
            "invalid control mode '{raw}': expects autonomy, teleop, or teleop_avoid"
        )),
    }
}

pub fn control_mode_name(mode: i32) -> &'static str {
    match mode {
        enums::NavigationControlMode::AUTONOMY => "autonomy",
        enums::NavigationControlMode::TELEOP => "teleop",
        enums::NavigationControlMode::TELEOP_AVOID => "teleop_avoid",
        _ => "unknown",
    }
}

impl NavdConfig {
    pub fn parse_args(args: &[String]) -> Result<Option<Self>, String> {
        let mut cfg = Self::default();

        let env_f64 = |name: &str| -> Result<Option<f64>, String> {
            match env_opt(name) {
                Some(v) => v
                    .parse::<f64>()
                    .map(Some)
                    .map_err(|_| format!("invalid {name}")),
                None => Ok(None),
            }
        };

        if let Some(v) = env_opt("LINGTU_DDS_DOMAIN_ID")
            .or_else(|| env_opt("LINGTU_DDS_DOMAIN"))
            .or_else(|| env_opt("CYCLONEDDS_DOMAIN_ID"))
        {
            cfg.domain_id = v.parse().map_err(|_| "invalid LINGTU_DDS_DOMAIN_ID")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_DDS_TICK_HZ")? {
            cfg.tick_hz = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_STATUS_S")? {
            cfg.status_s = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_CONTROL_MODE") {
            cfg.control_mode = parse_control_mode(&v)?;
        }
        if let Some(v) = env_opt("LINGTU_PRODUCT") {
            cfg.product = v;
        }
        if let Some(v) = env_opt("LINGTU_PRODUCT_SESSION_ID") {
            cfg.product_session_id = v;
        }
        if let Some(v) = env_opt("OCTOPLANNER_MAP_PATH") {
            cfg.map_path = v;
        }
        if let Some(v) = env_opt("LINGTU_MAP_ID") {
            cfg.map_id = v;
        }
        if let Some(v) = env_opt("LINGTU_MAP_CONTENT_EPOCH") {
            cfg.map_content_epoch = v.parse().map_err(|_| "invalid LINGTU_MAP_CONTENT_EPOCH")?;
        }
        if let Some(v) = env_opt("LINGTU_MAP_FRAME") {
            cfg.map_frame = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_STATUS_FILE") {
            cfg.status_file = Some(PathBuf::from(v));
        } else if let Some(root) = env_opt("LINGTU_SESSION_ROOT") {
            cfg.status_file = Some(PathBuf::from(root).join("nav.status.json"));
        }
        if let Some(v) = env_opt("LINGTU_NAV_STOP_FILE") {
            cfg.stop_file = Some(PathBuf::from(v));
        }
        if let Some(v) = env_opt("LINGTU_NAV_ESTOP_LATCH_FILE") {
            cfg.estop_latch_file = Some(PathBuf::from(v));
        }
        if let Some(v) = env_opt("LINGTU_NAV_GEOFENCE_FILE") {
            cfg.geofence_file = Some(PathBuf::from(v));
        }
        if let Some(v) = env_opt("LINGTU_INSPECTION_DIR") {
            cfg.inspection_dir = Some(PathBuf::from(v));
        }
        if let Some(v) = env_opt("LINGTU_NAV_PUBLISH_CMD_VEL") {
            cfg.publish_cmd_vel = parse_bool(&v, "LINGTU_NAV_PUBLISH_CMD_VEL")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_CHECK_OBSTACLE") {
            cfg.check_obstacle = parse_bool(&v, "LINGTU_NAV_CHECK_OBSTACLE")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_ALLOW_TELEOP_TAKEOVER") {
            cfg.allow_teleop_takeover = parse_bool(&v, "LINGTU_NAV_ALLOW_TELEOP_TAKEOVER")?;
        }
        if let Some(v) = env_opt("LINGTU_TELEOP_LOCAL_PLANNER") {
            cfg.teleop_local_planner = parse_bool(&v, "LINGTU_TELEOP_LOCAL_PLANNER")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_MAX_SPEED_MPS")?
            .or(env_f64("LINGTU_NAV_PATH_FOLLOWER_MAX_SPEED_MPS")?)
        {
            cfg.max_speed_mps = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_PATH_FOLLOWER_MIN_SPEED_MPS")? {
            cfg.min_speed_mps = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_MAX_ACCEL_MPS2")?
            .or(env_f64("LINGTU_NAV_PATH_FOLLOWER_MAX_ACCEL_MPS2")?)
        {
            cfg.max_accel_mps2 = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_RATE_RAD_S")? {
            cfg.max_yaw_rate_rad_s = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_ACCEL_RAD_S2")? {
            cfg.max_yaw_accel_rad_s2 = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_PATH_FOLLOWER_LOOKAHEAD_M")? {
            cfg.lookahead_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_ENTER_RAD")? {
            cfg.heading_align_enter_rad = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_EXIT_RAD")? {
            cfg.heading_align_exit_rad = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_WAYPOINT_REACHED_M")? {
            cfg.waypoint_reached_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_GOAL_HEIGHT_TOLERANCE_M")? {
            cfg.goal_height_tolerance_m = v;
        }
        if let Some(v) = env_f64("LINGTU_TELEOP_CMD_MAX_AGE_S")? {
            if v.is_finite() && v > 0.0 {
                cfg.teleop_cmd_max_age_s = v.clamp(0.05, 2.0);
            }
        }
        if let Some(v) = env_f64("LINGTU_TELEOP_MAX_SPEED_MPS")? {
            cfg.teleop_max_speed_mps = v;
        }
        if let Some(v) = env_f64("LINGTU_TELEOP_MAX_YAW_RATE")? {
            cfg.teleop_max_yaw_rate = v;
        }
        if let Some(v) = env_f64("LINGTU_TELEOP_MIN_MOTION_SPEED_MPS")? {
            cfg.teleop_min_motion_speed_mps = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_SMOOTHER_ENABLED") {
            cfg.velocity_smoother_enabled = parse_bool(&v, "LINGTU_NAV_SMOOTHER_ENABLED")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SMOOTHER_X_DECEL_MPS2")? {
            if v.is_finite() && v > 0.0 {
                cfg.smoother_x_decel_mps2 = Some(v.clamp(0.5, 10.0));
            }
        }
        if let Some(v) = env_f64("LINGTU_NAV_SMOOTHER_Y_DECEL_MPS2")? {
            if v.is_finite() && v > 0.0 {
                cfg.smoother_y_decel_mps2 = Some(v.clamp(0.5, 10.0));
            }
        }
        if let Some(v) = env_f64("LINGTU_NAV_SMOOTHER_YAW_DECEL_RADPS2")? {
            if v.is_finite() && v > 0.0 {
                cfg.smoother_yaw_decel_rad_s2 = Some(v.clamp(0.5, 15.0));
            }
        }
        if let Some(v) = env_f64("LINGTU_NAV_GOAL_REACHED_M")?
            .or(env_f64("LINGTU_NAV_PATH_FOLLOWER_GOAL_TOLERANCE_M")?)
        {
            cfg.goal_reached_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SENSOR_OFFSET_X_M")? {
            cfg.sensor_offset_x_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SENSOR_OFFSET_Y_M")? {
            cfg.sensor_offset_y_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SENSOR_OFFSET_Z_M")? {
            cfg.sensor_offset_z_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SENSOR_ROLL_RAD")? {
            cfg.sensor_roll_rad = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SENSOR_PITCH_RAD")? {
            cfg.sensor_pitch_rad = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SENSOR_YAW_RAD")? {
            cfg.sensor_yaw_rad = v;
        }
        let mut length = env_f64("LINGTU_NAV_VEHICLE_LENGTH_M")?;
        let mut width = env_f64("LINGTU_NAV_VEHICLE_WIDTH_M")?;
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M")? {
            cfg.collision_cylinder_radius_m = v;
        } else if let Some(w) = width {
            if w > 0.0 {
                cfg.collision_cylinder_radius_m = (0.5 * w).max(0.15);
            }
        }
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M")? {
            cfg.collision_cylinder_offset_m = v;
        } else if let Some(l) = length {
            if l > 0.0 {
                cfg.collision_cylinder_offset_m =
                    (0.5 * l - cfg.collision_cylinder_radius_m).clamp(0.0, 0.5);
            }
        }
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M")? {
            cfg.collision_clearance_below_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M")? {
            cfg.collision_clearance_above_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_MAX_STEP_HEIGHT_M")? {
            cfg.max_step_height_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_MIN_TREAD_DEPTH_M")? {
            cfg.min_tread_depth_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_MAX_CLIMB_PITCH_RAD")? {
            cfg.max_climb_pitch_rad = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_LOWER_BODY_HALF_LENGTH_M")? {
            cfg.lower_body_half_length_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_LOWER_BODY_HALF_WIDTH_M")? {
            cfg.lower_body_half_width_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_WHEELBASE_HALF_LENGTH_M")? {
            cfg.wheelbase_half_length_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_TRACK_HALF_WIDTH_M")? {
            cfg.track_half_width_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OBSTACLE_VOXEL_SIZE_M")?
            .or(env_f64("LINGTU_NAV_SCAN_VOXEL_RESOLUTION_M")?)
        {
            cfg.obstacle_voxel_size_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SEGMENT_MAX_DISTANCE_M")? {
            cfg.segment_max_distance_m = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_SEGMENT_MAX_WAYPOINTS") {
            cfg.segment_max_waypoints = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_SEGMENT_MAX_WAYPOINTS")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SEGMENT_RISK_STOP")? {
            cfg.segment_risk_stop = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SEGMENT_RISK_RESUME")? {
            cfg.segment_risk_resume = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S")? {
            cfg.segment_map_max_age_s = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_LOCAL_MAP_DEBUG_POINTS") {
            cfg.local_map_debug_points = v
                .parse::<usize>()
                .map_err(|_| "invalid LINGTU_NAV_LOCAL_MAP_DEBUG_POINTS")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_LIVE_OBSTACLE_INFLATION_RADIUS_M")? {
            cfg.live_obstacle_inflation_radius_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_LIVE_OBSTACLE_RAY_CLEAR_MAX_RANGE_M")? {
            cfg.live_obstacle_ray_clear_max_range_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_ODOM_MAX_AGE_S")? {
            cfg.odom_max_age_s = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_CLOUD_MAX_AGE_S")? {
            cfg.cloud_max_age_s = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_TF_MAX_AGE_S")? {
            cfg.tf_max_age_s = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_LOCALIZATION_HEALTH_MAX_AGE_S")? {
            cfg.localization_health_max_age_s = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_DRIVER_CONTROL_MAX_AGE_S")? {
            cfg.driver_control_max_age_s = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_REQUIRE_LOCALIZATION_HEALTH") {
            cfg.require_localization_health =
                Some(parse_bool(&v, "LINGTU_NAV_REQUIRE_LOCALIZATION_HEALTH")?);
        }
        if let Some(v) = env_f64("LINGTU_NAV_CONTROL_LOOP_DEADLINE_MISS_RATIO_LIMIT")? {
            cfg.control_loop_deadline_miss_ratio_limit = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_CONTROL_LOOP_P95_UTILIZATION_LIMIT")? {
            cfg.control_loop_p95_utilization_limit = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_DEPTH_SUPPLEMENT_ENABLED") {
            cfg.depth_supplement.enabled =
                parse_bool(&v, "LINGTU_NAV_DEPTH_SUPPLEMENT_ENABLED")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_GLASS_GUARD_ENABLED") {
            cfg.glass_guard_enabled = parse_bool(&v, "LINGTU_NAV_GLASS_GUARD_ENABLED")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_GLASS_GUARD_CLASS_ID") {
            cfg.glass_guard_class_id = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_GLASS_GUARD_CLASS_ID")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_GLASS_SPEC_INTENSITY_MIN")? {
            if !v.is_finite() || v <= 0.0 {
                return Err("invalid LINGTU_NAV_GLASS_SPEC_INTENSITY_MIN".to_owned());
            }
            cfg.glass_spec_intensity_min = v.clamp(1.0, 65535.0) as f32;
        }
        if let Some(v) = env_opt("LINGTU_NAV_CAMERA_TO_BODY") {
            cfg.depth_supplement.camera_to_body =
                parse_csv_pose6(&v, "LINGTU_NAV_CAMERA_TO_BODY")?;
            cfg.depth_supplement.extrinsic_set = true;
        }
        if let Some(v) = env_f64("LINGTU_NAV_DEPTH_SCALE")? {
            if !v.is_finite() || v <= 0.0 {
                return Err("invalid LINGTU_NAV_DEPTH_SCALE".to_owned());
            }
            cfg.depth_supplement.depth_scale = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_DEPTH_MIN_RANGE_M")? {
            cfg.depth_supplement.min_range_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_DEPTH_MAX_RANGE_M")? {
            cfg.depth_supplement.max_range_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_DEPTH_MAX_HZ")? {
            cfg.depth_supplement.max_hz = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_DEPTH_STRIDE") {
            cfg.depth_supplement.pixel_stride = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_DEPTH_STRIDE")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_DEPTH_CONFIRM_FRAMES") {
            cfg.depth_supplement.confirm_frames = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_DEPTH_CONFIRM_FRAMES")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_DEPTH_TTL_S")? {
            cfg.depth_supplement.ttl_s = v;
        }
        if let Some(v) =
            env_opt("LINGTU_NAV_DEPTH_SHM").or_else(|| env_opt("LINGTU_CAMERA_DEPTH_SHM"))
        {
            cfg.depth_supplement.shm_name = Some(v);
        }
        if let Some(v) = env_f64("LINGTU_NAV_LOCAL_BLOCK_REPLAN_TIMEOUT_S")? {
            cfg.local_block_replan_timeout_s = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_MAX_RECOVERIES") {
            cfg.max_recoveries = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_MAX_RECOVERIES")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_RECOVERY_TRANSLATION_SPEED_MPS")? {
            cfg.recovery_translation_speed_mps = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_RECOVERY_ROTATE_SPEED")? {
            cfg.recovery_rotate_speed = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_RECOVERY_TIMEOUT_S")? {
            cfg.recovery_timeout_s = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_SEARCH_RESOLUTION_M")? {
            cfg.octo_options.search_resolution_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_SURFACE_CLOSING_RADIUS_M")? {
            cfg.octo_options.surface_closing_radius_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_FLOOR_CHANGE_PENALTY")? {
            cfg.octo_options.floor_change_penalty = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M")? {
            cfg.octo_options.max_step_height = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_MAX_SLOPE")? {
            cfg.octo_options.max_slope = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_MAX_ITERATIONS") {
            cfg.octo_options.max_iterations = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_OCTO_MAX_ITERATIONS")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_GROUND_SUPPORT") {
            cfg.octo_options.ground_support =
                u8::from(parse_bool(&v, "LINGTU_NAV_OCTO_GROUND_SUPPORT")?);
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M")? {
            cfg.octo_options.support_height_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_SUPPORT_HEIGHT_TOLERANCE_M")? {
            cfg.octo_options.support_height_tolerance_m = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_SNAP_RADIUS_CELLS") {
            cfg.octo_options.snap_search_radius_cells = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_OCTO_SNAP_RADIUS_CELLS")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_TERMINAL_GOAL_TOLERANCE_M")? {
            cfg.octo_options.terminal_goal_tolerance_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_TERMINAL_GOAL_XY_TOLERANCE_M")? {
            cfg.octo_options.terminal_goal_xy_tolerance_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_TERMINAL_GOAL_Z_TOLERANCE_M")? {
            cfg.octo_options.terminal_goal_z_tolerance_m = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_BODY_COLLISION") {
            cfg.octo_options.body_collision =
                u8::from(parse_bool(&v, "LINGTU_NAV_OCTO_BODY_COLLISION")?);
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_DIRECT_SUPPORT_ONLY") {
            cfg.octo_options.direct_support_only =
                u8::from(parse_bool(&v, "LINGTU_NAV_OCTO_DIRECT_SUPPORT_ONLY")?);
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_ENABLE_PREBLOCKED_COSTMAP") {
            cfg.octo_options.enable_preblocked_costmap =
                u8::from(parse_bool(&v, "LINGTU_NAV_OCTO_ENABLE_PREBLOCKED_COSTMAP")?);
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_LOWEST_TRAVERSABLE_ONLY") {
            cfg.octo_options.lowest_traversable_only =
                u8::from(parse_bool(&v, "LINGTU_NAV_OCTO_LOWEST_TRAVERSABLE_ONLY")?);
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_SAME_FLOOR_PREFERENCE") {
            cfg.octo_options.same_floor_preference =
                u8::from(parse_bool(&v, "LINGTU_NAV_OCTO_SAME_FLOOR_PREFERENCE")?);
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_SAME_FLOOR_Z_TOLERANCE_M")? {
            cfg.octo_options.same_floor_z_tolerance = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_SUPPORT_DEPTH_CELLS") {
            cfg.octo_options.support_depth_cells = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_OCTO_SUPPORT_DEPTH_CELLS")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_SUPPORT_PATCH_RADIUS_CELLS") {
            cfg.octo_options.support_patch_radius_cells = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_OCTO_SUPPORT_PATCH_RADIUS_CELLS")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_SUPPORT_PATCH_MIN_SAMPLES") {
            cfg.octo_options.support_patch_min_samples = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_OCTO_SUPPORT_PATCH_MIN_SAMPLES")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_PREBLOCKED_RADIUS_CELLS") {
            cfg.octo_options.preblocked_costmap_radius_cells = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_OCTO_PREBLOCKED_RADIUS_CELLS")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_PREBLOCKED_WEIGHT")? {
            cfg.octo_options.preblocked_costmap_weight = v;
        }
        if let Some(v) = env_opt("LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_RADIUS_CELLS") {
            cfg.octo_options.obstacle_clearance_radius_cells = v
                .parse()
                .map_err(|_| "invalid LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_RADIUS_CELLS")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_WEIGHT")? {
            cfg.octo_options.obstacle_clearance_weight = v;
        }

        let mut i = 0usize;
        while i < args.len() {
            let a = args[i].as_str();
            let next = |idx: &mut usize| -> Result<String, String> {
                *idx += 1;
                args.get(*idx)
                    .cloned()
                    .ok_or_else(|| format!("missing value for {a}"))
            };
            let parse_f64 = |idx: &mut usize, name: &str| -> Result<f64, String> {
                let raw = next(idx)?;
                raw.trim()
                    .parse::<f64>()
                    .map_err(|_| format!("{name} expects a number"))
            };
            let parse_i32 = |idx: &mut usize, name: &str| -> Result<i32, String> {
                let raw = next(idx)?;
                raw.trim()
                    .parse::<i32>()
                    .map_err(|_| format!("{name} expects an integer"))
            };

            match a {
                "-h" | "--help" => {
                    println!(
                        "usage: navd [--control-mode autonomy|teleop|teleop_avoid] \
                         [--domain-id N] [--tick-hz HZ] [--map PATH] [--map-id ID] \
                         [--max-speed-mps MPS] [--max-accel-mps2 MPS2] \
                         [--check-obstacle true|false] [--teleop-local-planner true|false] \
                         [--publish-cmd-vel true|false] [--status-file PATH] \
                         [--stop-file PATH] [--estop-latch-file PATH] \
                         [--geofence-file PATH] [--inspection-dir DIR]"
                    );
                    return Ok(None);
                }
                "--domain-id" | "--domain" => cfg.domain_id = parse_i32(&mut i, a)?,
                "--tick-hz" => cfg.tick_hz = parse_f64(&mut i, a)?,
                "--status-s" => cfg.status_s = parse_f64(&mut i, a)?,
                "--control-mode" => cfg.control_mode = parse_control_mode(&next(&mut i)?)?,
                "--product" => cfg.product = next(&mut i)?,
                "--global-planner" => {
                    let v = next(&mut i)?;
                    let low = v.to_ascii_lowercase();
                    if low != "octoplanner3d" && low != "octo" {
                        return Err("--global-planner expects octoplanner3d".to_owned());
                    }
                }
                "--local-planner" => {
                    let v = next(&mut i)?;
                    if !v.eq_ignore_ascii_case("scan") {
                        return Err("--local-planner expects scan".to_owned());
                    }
                }
                "--map" => cfg.map_path = next(&mut i)?,
                "--map-id" => cfg.map_id = next(&mut i)?,
                "--map-content-epoch" => {
                    cfg.map_content_epoch = next(&mut i)?
                        .parse()
                        .map_err(|_| "--map-content-epoch expects integer")?;
                }
                "--map-frame" => cfg.map_frame = next(&mut i)?,
                "--status-file" => cfg.status_file = Some(PathBuf::from(next(&mut i)?)),
                "--stop-file" => cfg.stop_file = Some(PathBuf::from(next(&mut i)?)),
                "--estop-latch-file" => cfg.estop_latch_file = Some(PathBuf::from(next(&mut i)?)),
                "--geofence-file" => cfg.geofence_file = Some(PathBuf::from(next(&mut i)?)),
                "--inspection-dir" => cfg.inspection_dir = Some(PathBuf::from(next(&mut i)?)),
                "--publish-cmd-vel" => cfg.publish_cmd_vel = parse_bool(&next(&mut i)?, a)?,
                "--check-obstacle" => cfg.check_obstacle = parse_bool(&next(&mut i)?, a)?,
                "--allow-teleop-takeover" => {
                    cfg.allow_teleop_takeover = parse_bool(&next(&mut i)?, a)?;
                }
                "--teleop-local-planner" => {
                    cfg.teleop_local_planner = parse_bool(&next(&mut i)?, a)?;
                }
                "--depth-supplement" => {
                    cfg.depth_supplement.enabled = parse_bool(&next(&mut i)?, a)?;
                }
                "--glass-guard" => {
                    cfg.glass_guard_enabled = parse_bool(&next(&mut i)?, a)?;
                }
                "--glass-guard-class-id" => {
                    cfg.glass_guard_class_id = next(&mut i)?
                        .parse()
                        .map_err(|_| "--glass-guard-class-id expects unsigned integer")?;
                }
                "--glass-spec-intensity-min" => {
                    let v = parse_f64(&mut i, a)?;
                    if !v.is_finite() || v <= 0.0 {
                        return Err("--glass-spec-intensity-min expects positive number".to_owned());
                    }
                    cfg.glass_spec_intensity_min = v.clamp(1.0, 65535.0) as f32;
                }
                "--max-speed-mps" | "--path-follower-max-speed-mps" => {
                    cfg.max_speed_mps = parse_f64(&mut i, a)?;
                }
                "--path-follower-min-speed-mps" => cfg.min_speed_mps = parse_f64(&mut i, a)?,
                "--max-accel-mps2" | "--path-follower-max-accel-mps2" => {
                    cfg.max_accel_mps2 = parse_f64(&mut i, a)?;
                }
                "--path-follower-max-yaw-rate-rad-s" => {
                    cfg.max_yaw_rate_rad_s = parse_f64(&mut i, a)?;
                }
                "--path-follower-max-yaw-accel-rad-s2" => {
                    cfg.max_yaw_accel_rad_s2 = parse_f64(&mut i, a)?;
                }
                "--path-follower-lookahead-m" => cfg.lookahead_m = parse_f64(&mut i, a)?,
                "--waypoint-reached-m" => cfg.waypoint_reached_m = parse_f64(&mut i, a)?,
                "--goal-reached-m" | "--path-follower-goal-tolerance-m" => {
                    cfg.goal_reached_m = parse_f64(&mut i, a)?;
                }
                "--obstacle-voxel-size-m" => cfg.obstacle_voxel_size_m = parse_f64(&mut i, a)?,
                "--live-obstacle-inflation-radius-m" => {
                    cfg.live_obstacle_inflation_radius_m = parse_f64(&mut i, a)?;
                }
                "--live-obstacle-ray-clear-max-range-m" => {
                    cfg.live_obstacle_ray_clear_max_range_m = parse_f64(&mut i, a)?;
                }
                "--vehicle-length-m" => length = Some(parse_f64(&mut i, a)?),
                "--vehicle-width-m" => width = Some(parse_f64(&mut i, a)?),
                "--collision-cylinder-radius-m" => {
                    cfg.collision_cylinder_radius_m = parse_f64(&mut i, a)?;
                }
                "--collision-cylinder-offset-m" => {
                    cfg.collision_cylinder_offset_m = parse_f64(&mut i, a)?;
                }
                "--collision-clearance-below-m" => {
                    cfg.collision_clearance_below_m = parse_f64(&mut i, a)?;
                }
                "--collision-clearance-above-m" => {
                    cfg.collision_clearance_above_m = parse_f64(&mut i, a)?;
                }
                "--sensor-offset-x-m" => cfg.sensor_offset_x_m = parse_f64(&mut i, a)?,
                "--sensor-offset-y-m" => cfg.sensor_offset_y_m = parse_f64(&mut i, a)?,
                "--sensor-offset-z-m" => cfg.sensor_offset_z_m = parse_f64(&mut i, a)?,
                "--sensor-roll-rad" => cfg.sensor_roll_rad = parse_f64(&mut i, a)?,
                "--sensor-pitch-rad" => cfg.sensor_pitch_rad = parse_f64(&mut i, a)?,
                "--sensor-yaw-rad" => cfg.sensor_yaw_rad = parse_f64(&mut i, a)?,
                "--teleop-min-motion-speed-mps" => {
                    cfg.teleop_min_motion_speed_mps = parse_f64(&mut i, a)?;
                }
                "--recovery-translation-speed-mps" => {
                    cfg.recovery_translation_speed_mps = parse_f64(&mut i, a)?;
                }
                "--local-block-replan-timeout-s" => {
                    cfg.local_block_replan_timeout_s = parse_f64(&mut i, a)?;
                }
                "--max-recoveries" => {
                    cfg.max_recoveries = parse_i32(&mut i, a)?;
                }
                "--recovery-rotate-speed" => {
                    cfg.recovery_rotate_speed = parse_f64(&mut i, a)?;
                }
                "--recovery-timeout-s" => {
                    cfg.recovery_timeout_s = parse_f64(&mut i, a)?;
                }
                "--segment-max-distance-m" => cfg.segment_max_distance_m = parse_f64(&mut i, a)?,
                "--segment-max-waypoints" => {
                    cfg.segment_max_waypoints = next(&mut i)?
                        .parse()
                        .map_err(|_| "invalid --segment-max-waypoints")?;
                }
                "--segment-risk-stop" => cfg.segment_risk_stop = parse_f64(&mut i, a)?,
                "--segment-risk-resume" => cfg.segment_risk_resume = parse_f64(&mut i, a)?,
                "--segment-map-max-age-s" => cfg.segment_map_max_age_s = parse_f64(&mut i, a)?,
                "--odom-max-age-s" => cfg.odom_max_age_s = parse_f64(&mut i, a)?,
                "--cloud-max-age-s" => cfg.cloud_max_age_s = parse_f64(&mut i, a)?,
                "--tf-max-age-s" => cfg.tf_max_age_s = parse_f64(&mut i, a)?,
                "--localization-health-max-age-s" => {
                    cfg.localization_health_max_age_s = parse_f64(&mut i, a)?;
                }
                "--driver-control-max-age-s" => {
                    cfg.driver_control_max_age_s = parse_f64(&mut i, a)?;
                }
                "--require-localization-health" => {
                    cfg.require_localization_health = Some(parse_bool(&next(&mut i)?, a)?);
                }
                "--local-map-debug-points" => {
                    cfg.local_map_debug_points = parse_i32(&mut i, a)?.max(0) as usize;
                }
                "--octo-max-iterations" => {
                    cfg.octo_options.max_iterations = parse_i32(&mut i, a)?;
                }
                "--octo-search-resolution-m" => {
                    cfg.octo_options.search_resolution_m = parse_f64(&mut i, a)?;
                }
                "--octo-surface-closing-radius-m" => {
                    cfg.octo_options.surface_closing_radius_m = parse_f64(&mut i, a)?;
                }
                "--octo-ground-support" => {
                    cfg.octo_options.ground_support = u8::from(parse_bool(&next(&mut i)?, a)?);
                }
                "--octo-max-step-height-m" => {
                    cfg.octo_options.max_step_height = parse_f64(&mut i, a)?;
                }
                "--octo-max-slope" => {
                    cfg.octo_options.max_slope = parse_f64(&mut i, a)?;
                }
                "--path-follower-heading-align-enter-rad" => {
                    cfg.heading_align_enter_rad = parse_f64(&mut i, a)?;
                }
                "--path-follower-heading-align-exit-rad" => {
                    cfg.heading_align_exit_rad = parse_f64(&mut i, a)?;
                }
                "--octo-body-collision" => {
                    cfg.octo_options.body_collision = u8::from(parse_bool(&next(&mut i)?, a)?);
                }
                "--octo-direct-support-only" => {
                    cfg.octo_options.direct_support_only =
                        u8::from(parse_bool(&next(&mut i)?, a)?);
                }
                "--octo-enable-preblocked-costmap" => {
                    cfg.octo_options.enable_preblocked_costmap =
                        u8::from(parse_bool(&next(&mut i)?, a)?);
                }
                "--octo-lowest-traversable-only" => {
                    cfg.octo_options.lowest_traversable_only =
                        u8::from(parse_bool(&next(&mut i)?, a)?);
                }
                "--octo-same-floor-preference" => {
                    cfg.octo_options.same_floor_preference =
                        u8::from(parse_bool(&next(&mut i)?, a)?);
                }
                "--octo-snap-radius-cells" => {
                    cfg.octo_options.snap_search_radius_cells = parse_i32(&mut i, a)?;
                }
                "--octo-support-depth-cells" => {
                    cfg.octo_options.support_depth_cells = parse_i32(&mut i, a)?;
                }
                "--octo-support-height-m" => {
                    cfg.octo_options.support_height_m = parse_f64(&mut i, a)?;
                }
                "--octo-support-height-tolerance-m" => {
                    cfg.octo_options.support_height_tolerance_m = parse_f64(&mut i, a)?;
                }
                "--octo-support-patch-radius-cells" => {
                    cfg.octo_options.support_patch_radius_cells = parse_i32(&mut i, a)?;
                }
                "--octo-support-patch-min-samples" => {
                    cfg.octo_options.support_patch_min_samples = parse_i32(&mut i, a)?;
                }
                "--octo-preblocked-radius-cells" => {
                    cfg.octo_options.preblocked_costmap_radius_cells = parse_i32(&mut i, a)?;
                }
                "--octo-preblocked-weight" => {
                    cfg.octo_options.preblocked_costmap_weight = parse_f64(&mut i, a)?;
                }
                "--octo-floor-change-penalty" => {
                    cfg.octo_options.floor_change_penalty = parse_f64(&mut i, a)?;
                }
                "--octo-same-floor-z-tolerance-m" => {
                    cfg.octo_options.same_floor_z_tolerance = parse_f64(&mut i, a)?;
                }
                "--octo-obstacle-clearance-radius-cells" => {
                    cfg.octo_options.obstacle_clearance_radius_cells = parse_i32(&mut i, a)?;
                }
                "--octo-obstacle-clearance-weight" => {
                    cfg.octo_options.obstacle_clearance_weight = parse_f64(&mut i, a)?;
                }
                "--octo-terminal-goal-tolerance-m" => {
                    cfg.octo_options.terminal_goal_tolerance_m = parse_f64(&mut i, a)?;
                }
                "--octo-terminal-goal-xy-tolerance-m" => {
                    cfg.octo_options.terminal_goal_xy_tolerance_m = parse_f64(&mut i, a)?;
                }
                "--octo-terminal-goal-z-tolerance-m" => {
                    cfg.octo_options.terminal_goal_z_tolerance_m = parse_f64(&mut i, a)?;
                }
                // Accept additional legacy tuning flags cleanly so existing launch units work unchanged.
                "--use-traversability-cost" | "--live-obstacle-ray-clearing" => {
                    let _ = parse_bool(&next(&mut i)?, a)?;
                }
                "--control-loop-deadline-miss-ratio-limit" => {
                    cfg.control_loop_deadline_miss_ratio_limit = parse_f64(&mut i, a)?;
                }
                "--control-loop-p95-utilization-limit" => {
                    cfg.control_loop_p95_utilization_limit = parse_f64(&mut i, a)?;
                }
                "--corridor-lookahead-m"
                | "--segment-max-grid-cells"
                | "--stop-confirmation-timeout-s"
                | "--max-obstacle-points"
                | "--local-planner-threads"
                | "--live-obstacle-decay-s"
                | "--live-obstacle-ray-clearing-interval-s"
                | "--live-obstacle-max-clearing-rays"
                | "--live-obstacle-min-hits"
                | "--dynamic-min-cells"
                | "--dynamic-min-speed-mps"
                | "--dynamic-confirm-frames"
                | "--traversability-max-age-s"
                | "--terrain-map-max-age-s"
                | "--cloud-pose-max-gap-s"
                | "--input-future-tolerance-s"
                | "--traversability-hard-cost"
                | "--traversability-soft-cost"
                | "--traversability-weight"
                | "--local-planner-obstacle-height-min-m"
                | "--local-planner-obstacle-height-max-m"
                | "--teleop-traversability-soft-cost"
                | "--teleop-traversability-hard-cost"
                | "--teleop-planner-horizon-m"
                | "--teleop-planner-max-deviation-deg" => {
                    let _ = next(&mut i)?;
                }
                other => return Err(format!("unknown argument: {other}")),
            }
            i += 1;
        }

        if let (Some(l), Some(w)) = (length, width) {
            // RunPlan exports RobotConfig.collision_hard_margin under this existing name.
            let margin = env_f64("LINGTU_TELEOP_OBSTACLE_MARGIN_M")?.unwrap_or(0.0);
            if !l.is_finite()
                || l <= 0.0
                || !w.is_finite()
                || w <= 0.0
                || !margin.is_finite()
                || margin < 0.0
            {
                return Err("invalid vehicle dimensions or collision margin".into());
            }
            cfg.turn_half_extents_m = Some([0.5 * l + margin, 0.5 * w + margin]);
        }
        if !(2..=4096).contains(&cfg.segment_max_waypoints) {
            return Err("segment-max-waypoints must be in 2..=4096".into());
        }
        if !(0.25..=50.0).contains(&cfg.segment_max_distance_m) {
            return Err("segment-max-distance-m must be in 0.25..=50".into());
        }
        if !(0.02..=10.0).contains(&cfg.segment_map_max_age_s) {
            return Err("segment-map-max-age-s must be in 0.02..=10".into());
        }
        if !(0.0..=100.0).contains(&cfg.segment_risk_stop)
            || !(0.0..=cfg.segment_risk_stop).contains(&cfg.segment_risk_resume)
        {
            return Err("expected 0 <= segment-risk-resume <= segment-risk-stop <= 100".into());
        }
        cfg.tick_hz = cfg.tick_hz.clamp(2.0, 100.0);
        cfg.status_s = cfg.status_s.clamp(0.05, 10.0);
        cfg.max_speed_mps = cfg.max_speed_mps.max(0.05);
        cfg.max_accel_mps2 = cfg.max_accel_mps2.max(0.1);
        cfg.max_yaw_rate_rad_s = cfg.max_yaw_rate_rad_s.max(0.1);
        cfg.control_loop_deadline_miss_ratio_limit =
            cfg.control_loop_deadline_miss_ratio_limit.clamp(0.0, 1.0);
        cfg.control_loop_p95_utilization_limit =
            cfg.control_loop_p95_utilization_limit.clamp(0.05, 10.0);
        cfg.obstacle_voxel_size_m = cfg.obstacle_voxel_size_m.clamp(0.03, 0.25);
        cfg.depth_supplement.min_range_m = cfg.depth_supplement.min_range_m.clamp(0.10, 2.0);
        cfg.depth_supplement.max_range_m = cfg
            .depth_supplement
            .max_range_m
            .clamp(cfg.depth_supplement.min_range_m + 0.20, 5.0);
        cfg.depth_supplement.max_hz = cfg.depth_supplement.max_hz.clamp(1.0, 30.0);
        cfg.depth_supplement.pixel_stride = cfg.depth_supplement.pixel_stride.clamp(1, 16);
        cfg.depth_supplement.confirm_frames = cfg.depth_supplement.confirm_frames.clamp(1, 5);
        cfg.depth_supplement.ttl_s = cfg.depth_supplement.ttl_s.clamp(0.10, 2.0);
        cfg.octo_options.robot_radius = cfg.collision_cylinder_radius_m.max(0.10);
        cfg.octo_options.body_offset_m = cfg.collision_cylinder_offset_m.max(0.0);
        cfg.octo_options.body_clearance_below_m = cfg.collision_clearance_below_m.max(0.0);
        cfg.octo_options.body_clearance_above_m = cfg.collision_clearance_above_m.max(0.0);

        if let Some(v) = env_opt("LINGTU_TERRAIN_SEMANTICS_ENABLED") {
            cfg.terrain_semantics_enabled = parse_bool(&v, "LINGTU_TERRAIN_SEMANTICS_ENABLED")?;
        }
        if let Some(v) = env_f64("LINGTU_TERRAIN_SEMANTICS_RISK_WEIGHT")? {
            cfg.terrain_cost_params.risk_weight = v.max(0.0);
        }
        if let Some(v) = env_f64("LINGTU_TERRAIN_SEMANTICS_NON_PREF_WEIGHT")? {
            cfg.terrain_cost_params.non_pref_weight = v.max(0.0);
        }
        if let Some(v) = env_f64("LINGTU_TERRAIN_SEMANTICS_UNSTEPPABLE_BONUS")? {
            cfg.terrain_cost_params.unsteppable_bonus = v.max(0.0);
        }
        if let Some(v) = env_opt("LINGTU_TERRAIN_SEMANTICS_MIN_OBS") {
            let parsed = v
                .parse::<i64>()
                .map_err(|_| "invalid LINGTU_TERRAIN_SEMANTICS_MIN_OBS".to_owned())?;
            cfg.terrain_cost_params.min_observed = parsed.clamp(1, 255) as u8;
        } else {
            cfg.terrain_cost_params.min_observed = DEFAULT_MIN_OBSERVED;
        }
        if let Some(v) = env_f64("LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M")? {
            cfg.terrain_cost_params.support_height_m = v.max(0.0);
        } else if cfg.octo_options.support_height_m > 0.0 {
            cfg.terrain_cost_params.support_height_m = cfg.octo_options.support_height_m;
        }
        if let Some(v) = env_f64("LINGTU_TERRAIN_SEMANTICS_BSPLINE_WEIGHT")? {
            cfg.terrain_semantics_bspline_weight = v.max(0.0);
        }

        if cfg.map_id.is_empty() && !cfg.map_path.is_empty() {
            cfg.map_id = Path::new(&cfg.map_path)
                .parent()
                .and_then(|p| p.file_name())
                .or_else(|| Path::new(&cfg.map_path).file_stem())
                .and_then(|s| s.to_str())
                .unwrap_or("active_map")
                .to_owned();
        }
        Ok(Some(cfg))
    }

    pub fn smoother_config(&self) -> LtNavSmootherConfig {
        let vmax = self.max_speed_mps.max(self.teleop_max_speed_mps);
        let wmax = self.max_yaw_rate_rad_s.max(self.teleop_max_yaw_rate);
        let default_lin_decel = (self.max_accel_mps2 * 1.5).max(1.5);
        let x_decel = self.smoother_x_decel_mps2.unwrap_or(default_lin_decel).max(0.5);
        let y_decel = self.smoother_y_decel_mps2.unwrap_or(default_lin_decel).max(0.5);
        let yaw_decel = self
            .smoother_yaw_decel_rad_s2
            .unwrap_or((self.max_yaw_accel_rad_s2 * 1.5).max(2.0))
            .max(1.0);
        LtNavSmootherConfig {
            x: LtNavAxisLimits {
                minimum: -vmax,
                maximum: vmax,
                acceleration: self.max_accel_mps2,
                deceleration: x_decel,
                deadband: 0.0,
            },
            y: LtNavAxisLimits {
                minimum: -vmax,
                maximum: vmax,
                acceleration: self.max_accel_mps2,
                deceleration: y_decel,
                deadband: 0.0,
            },
            yaw: LtNavAxisLimits {
                minimum: -wmax,
                maximum: wmax,
                acceleration: self.max_yaw_accel_rad_s2,
                deceleration: yaw_decel,
                deadband: 0.0,
            },
            feedback_mode: LT_NAV_FEEDBACK_OPEN_LOOP,
            scale_velocities: 0,
            target_timeout_s: 0.5,
            feedback_timeout_s: 0.2,
            max_step_s: 0.25,
            future_tolerance_s: 0.1,
        }
    }

    pub fn base_safety_config(&self, is_teleop: bool, task_speed_limit: Option<f64>) -> LtNavCmdSafetyConfig {
        let mut max_speed = if is_teleop {
            self.teleop_max_speed_mps
        } else {
            self.max_speed_mps
        };
        if let Some(lim) = task_speed_limit {
            if lim.is_finite() && lim > 0.0 {
                max_speed = max_speed.min(lim);
            }
        }
        let max_yaw = if is_teleop {
            self.teleop_max_yaw_rate
        } else {
            self.max_yaw_rate_rad_s
        };
        LtNavCmdSafetyConfig {
            max_speed_mps: max_speed,
            max_yaw_rate: max_yaw,
            min_motion_speed_mps: self.teleop_min_motion_speed_mps,
            max_vx_mps: max_speed,
            max_vy_mps: max_speed,
        }
    }

    pub fn fsm_config(&self) -> LtNavFsmConfig {
        LtNavFsmConfig {
            backoff_s: self.recovery_backoff_s.max(0.0),
            progress_reset_m: self.recovery_progress_reset_m.max(0.1),
            max_recoveries: self.max_recoveries.max(0),
            _pad: 0,
        }
    }

    pub fn recovery_config(&self) -> LtNavRecoveryConfig {
        let mut cfg = LtNavRecoveryConfig::default();
        cfg.rotate_speed = self.recovery_rotate_speed.min(self.max_yaw_rate_rad_s).max(0.15);
        cfg.translation_speed = self.recovery_translation_speed_mps.max(0.15);
        cfg.min_translation_speed = cfg.min_translation_speed.min(cfg.translation_speed);
        cfg.min_rotate_speed = cfg.min_rotate_speed.min(cfg.rotate_speed);
        cfg.escape_distance_m = self.recovery_escape_distance_m.clamp(0.15, 0.48);
        cfg.timeout_s = self.recovery_timeout_s.max(1.0);
        cfg
    }

    pub fn effective_support_height_m(&self) -> f64 {
        if self.octo_options.support_height_m.is_finite() && self.octo_options.support_height_m > 0.05 {
            self.octo_options.support_height_m
        } else {
            self.collision_clearance_below_m + 0.18
        }
    }

    pub fn effective_lower_half_length_m(&self) -> f64 {
        let base = if self.lower_body_half_length_m.is_finite() && self.lower_body_half_length_m > 0.0 {
            self.lower_body_half_length_m
        } else {
            (self.collision_cylinder_offset_m + self.collision_cylinder_radius_m).max(0.25)
        };
        self.turn_half_extents_m.map_or(base, |e| base.max(e[0]))
    }

    pub fn effective_lower_half_width_m(&self) -> f64 {
        let base = if self.lower_body_half_width_m.is_finite() && self.lower_body_half_width_m > 0.0 {
            self.lower_body_half_width_m
        } else {
            self.collision_cylinder_radius_m.max(0.18)
        };
        self.turn_half_extents_m.map_or(base, |e| base.max(e[1]))
    }

    pub fn body_profile_3d(&self) -> BodyProfile3d {
        let base_hl = if self.lower_body_half_length_m.is_finite() && self.lower_body_half_length_m > 0.0 {
            self.lower_body_half_length_m
        } else {
            (self.collision_cylinder_offset_m + self.collision_cylinder_radius_m).max(0.25)
        };
        let base_hw = if self.lower_body_half_width_m.is_finite() && self.lower_body_half_width_m > 0.0 {
            self.lower_body_half_width_m
        } else {
            self.collision_cylinder_radius_m.max(0.18)
        };
        let lower_hl = self.effective_lower_half_length_m();
        let lower_hw = self.effective_lower_half_width_m();
        let wheelbase_half_m = if self.wheelbase_half_length_m.is_finite() && self.wheelbase_half_length_m > 0.0 {
            self.wheelbase_half_length_m
        } else {
            (base_hl * 0.80).max(0.18)
        };
        let track_half_m = if self.track_half_width_m.is_finite() && self.track_half_width_m > 0.0 {
            self.track_half_width_m
        } else {
            (base_hw * 0.72).max(0.14)
        };
        let support_h = self.effective_support_height_m();
        let upper_hl = (self.collision_cylinder_offset_m + self.collision_cylinder_radius_m).max(0.30);
        let upper_hw = self.collision_cylinder_radius_m.max(0.20);
        let (upper_half_length_m, upper_half_width_m) = self
            .turn_half_extents_m
            .map_or((upper_hl, upper_hw), |e| (upper_hl.max(e[0]), upper_hw.max(e[1])));
        BodyProfile3d {
            support_height_m: support_h,
            upper_half_length_m,
            upper_half_width_m,
            upper_clearance_below_m: self.collision_clearance_below_m.max(0.05),
            upper_clearance_above_m: self.collision_clearance_above_m.max(0.25),
            lower_half_length_m: lower_hl,
            lower_half_width_m: lower_hw,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m,
            track_half_m,
            max_step_height_m: self.max_step_height_m.clamp(0.12, 0.35),
            max_climb_pitch_rad: self.max_climb_pitch_rad.clamp(0.35, 0.90),
        }
    }

    pub fn local_surface_config(&self) -> LocalSurfaceConfig {
        let support_h = self.effective_support_height_m();
        LocalSurfaceConfig {
            support_height_m: support_h,
            headroom_m: (support_h + self.collision_clearance_above_m.max(0.25)).max(0.55),
            max_step_height_m: self.max_step_height_m.clamp(0.12, 0.35),
            min_tread_depth_m: self.min_tread_depth_m.clamp(0.12, 0.40),
            max_climb_pitch_rad: self.max_climb_pitch_rad.clamp(0.35, 0.90),
            max_occluded_bridge_m: (self.min_tread_depth_m * 2.0).clamp(0.32, 0.50),
        }
    }

    fn support_height_m(&self) -> f64 {
        self.effective_support_height_m()
    }

    pub fn mppi_config(&self, acceptance_radius_m: f64, task_speed_limit: Option<f64>) -> Mppi3dConfig {
        let max_speed = task_speed_limit
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.min(self.max_speed_mps))
            .unwrap_or(self.max_speed_mps)
            .clamp(0.10, 2.5);
        let explicit_lower = self.lower_body_half_length_m.is_finite()
            && self.lower_body_half_length_m > 0.0
            && self.lower_body_half_width_m.is_finite()
            && self.lower_body_half_width_m > 0.0;
        let rect_half_extents = if explicit_lower {
            let bp = self.body_profile_3d();
            Some([bp.lower_half_length_m, bp.lower_half_width_m])
        } else {
            self.turn_half_extents_m
        };
        Mppi3dConfig {
            max_speed_mps: max_speed,
            min_speed_mps: self.min_speed_mps.clamp(0.02, max_speed),
            max_lateral_mps: if max_speed >= 0.20 {
                (0.65 * max_speed).clamp(0.22, 0.42).min(max_speed)
            } else {
                0.0
            },
            max_accel_mps2: self.max_accel_mps2.clamp(0.25, 4.0),
            max_yaw_rate_rad_s: self.max_yaw_rate_rad_s.clamp(0.20, 2.5),
            max_yaw_accel_rad_s2: self.max_yaw_accel_rad_s2.clamp(0.5, 6.0),
            heading_align_enter_rad: self.heading_align_enter_rad,
            heading_align_exit_rad: self.heading_align_exit_rad,
            acceptance_radius_m: acceptance_radius_m.max(0.05),
            height_tolerance_m: self.goal_height_tolerance_m.max(0.10),
            rect_half_extents,
            support_height_m: self.support_height_m(),
            ..Mppi3dConfig::default()
        }
    }
}

// ============================================================================
// Operator Motion Control Authority
// ============================================================================

/// Returns operator authority tier: physical RC (`yunzhuo:*`) unconditionally
/// outranks software teleop clients (`web:*`, API, etc.).
pub fn operator_source_priority(source_id: &str) -> u8 {
    let lower = source_id.trim().to_ascii_lowercase();
    if lower.starts_with("yunzhuo:") || lower == "yunzhuo" {
        2
    } else {
        1
    }
}

#[derive(Default)]
pub struct OperatorAuthority {
    pub active_source_id: String,
    pub active_source_epoch: u64,
    pub has_authority: bool,
    pub holding: bool,
    pub lease_deadline_s: f64,
    pub last_sample_seq: u64,
    pub admitted_seq: u64,
    pub last_sample_at_s: f64,
    pub sample_budget_s: f64,
    pub has_sample: bool,
    pub sample_deadman: bool,
    pub sample_manual_mode: bool,
    pub sample_twist: LtNavTwist,
    pub authority_reason: String,
    pub input_gate_reason: String,
}

impl OperatorAuthority {
    pub fn handle_control(
        &mut self,
        req: &msg::OperatorMotionControl,
        now_s: f64,
        control_mode: i32,
        allow_autonomy_takeover: bool,
        estop: bool,
        final_output_seq: u64,
    ) -> msg::OperatorMotionAck {
        let mut accepted = false;
        let reason;

        if self.has_authority && now_s > self.lease_deadline_s {
            self.clear("lease_expired");
        }

        if req.source_id.trim().is_empty() {
            reason = "empty_source_id".to_owned();
        } else {
            match req.action {
                enums::OperatorMotionAction::CLAIM => {
                    if estop {
                        reason = "estop_active".to_owned();
                    } else if control_mode == enums::NavigationControlMode::AUTONOMY
                        && !allow_autonomy_takeover
                    {
                        reason = "autonomy_takeover_disabled".to_owned();
                    } else {
                        let active_lease = self.has_authority && now_s < self.lease_deadline_s;
                        let same_source = self.active_source_id == req.source_id;
                        let req_prio = operator_source_priority(&req.source_id);
                        let active_prio = operator_source_priority(&self.active_source_id);
                        // Allow same-tier software handoff when current owner is stationary or
                        // explicitly taken over; physical RC (priority 2) is never preemptable.
                        let explicit_takeover =
                            req.reason == "takeover" || req.request_id.contains(":takeover:");
                        let peer_handoff = !same_source
                            && req_prio == active_prio
                            && (self.is_stationary(now_s) || explicit_takeover);
                        let higher_prio = !same_source && req_prio > active_prio;
                        let blocked = active_lease
                            && ((same_source && req.source_epoch < self.active_source_epoch)
                                || (!same_source && !higher_prio && !peer_handoff));
                        if blocked {
                            reason = format!("authority_held_by:{}", self.active_source_id);
                        } else {
                            let preempted = active_lease && higher_prio;
                            let ttl_ms = if req.lease_ttl_ms == 0 {
                                1500
                            } else {
                                req.lease_ttl_ms.clamp(100, 60_000)
                            };
                            let session_changed = !self.has_authority
                                || !same_source
                                || self.active_source_epoch != req.source_epoch;
                            if session_changed {
                                self.has_sample = false;
                                self.last_sample_seq = 0;
                                self.last_sample_at_s = 0.0;
                                self.sample_deadman = false;
                                self.sample_manual_mode = false;
                                self.sample_twist = LtNavTwist::default();
                            }
                            self.active_source_id = req.source_id.clone();
                            self.active_source_epoch = req.source_epoch;
                            self.has_authority = true;
                            self.holding = false;
                            self.lease_deadline_s = now_s + (ttl_ms as f64) * 1e-3;
                            self.admitted_seq = req.source_sequence;
                            let claim_reason = if preempted {
                                "preempted_by_higher_priority"
                            } else {
                                "claimed"
                            };
                            self.authority_reason = claim_reason.to_owned();
                            accepted = true;
                            reason = claim_reason.to_owned();
                        }
                    }
                }
                enums::OperatorMotionAction::HOLD => {
                    if self.matches_active(&req.source_id, req.source_epoch) {
                        self.holding = true;
                        self.sample_twist = LtNavTwist::default();
                        if req.lease_ttl_ms > 0 {
                            self.lease_deadline_s =
                                now_s + (req.lease_ttl_ms.clamp(100, 60_000) as f64) * 1e-3;
                        }
                        self.admitted_seq = req.source_sequence;
                        self.authority_reason = "holding".to_owned();
                        accepted = true;
                        reason = "holding".to_owned();
                    } else if !self.has_authority && req.lease_ttl_ms == 0 {
                        // Lease already expired and output is zero; acknowledge idempotent stop.
                        self.admitted_seq = req.source_sequence;
                        accepted = true;
                        reason = "hold_no_motion".to_owned();
                    } else if !self.has_authority {
                        reason = "lease_expired".to_owned();
                    } else {
                        reason = "not_authority_owner".to_owned();
                    }
                }
                enums::OperatorMotionAction::RELEASE => {
                    if !self.has_authority
                        || self.matches_active(&req.source_id, req.source_epoch)
                    {
                        self.clear("released");
                        self.admitted_seq = req.source_sequence;
                        accepted = true;
                        reason = "released".to_owned();
                    } else {
                        reason = "not_authority_owner".to_owned();
                    }
                }
                _ => {
                    reason = "unknown_operator_action".to_owned();
                }
            }
        }

        msg::OperatorMotionAck {
            header: now_header("map"),
            source_id: req.source_id.clone(),
            source_epoch: req.source_epoch,
            source_sequence: req.source_sequence,
            request_id: req.request_id.clone(),
            action: req.action,
            accepted,
            reason,
            accepted_sequence: self.admitted_seq,
            final_output_sequence: final_output_seq,
        }
    }

    pub fn handle_sample(
        &mut self,
        sample: &msg::OperatorMotionSample,
        now_s: f64,
        default_budget_s: f64,
        estop: bool,
    ) {
        if estop || !self.has_authority || !self.matches_active(&sample.source_id, sample.source_epoch) {
            return;
        }
        if sample.source_sequence < self.last_sample_seq && self.has_sample {
            return;
        }
        let vx = sample.velocity.linear.x;
        let vy = sample.velocity.linear.y;
        let wz = sample.velocity.angular.z;
        if !vx.is_finite() || !vy.is_finite() || !wz.is_finite() {
            return;
        }
        self.last_sample_seq = sample.source_sequence;
        self.last_sample_at_s = now_s;
        self.sample_budget_s = if sample.freshness_budget_ms > 0 {
            (sample.freshness_budget_ms as f64 * 1e-3).clamp(0.05, 5.0)
        } else {
            default_budget_s.max(0.1)
        };
        self.has_sample = true;
        self.sample_deadman = sample.deadman;
        self.sample_manual_mode = sample.manual_mode;
        self.sample_twist = LtNavTwist { vx, vy, wz };
        // Refresh lease gently while deadman samples flow within existing lease window.
        if now_s < self.lease_deadline_s {
            self.lease_deadline_s = self.lease_deadline_s.max(now_s + self.sample_budget_s + 0.5);
        }
    }

    pub fn clear(&mut self, reason: &str) {
        self.has_authority = false;
        self.holding = false;
        self.has_sample = false;
        self.last_sample_seq = 0;
        self.last_sample_at_s = 0.0;
        self.sample_deadman = false;
        self.sample_manual_mode = false;
        self.sample_twist = LtNavTwist::default();
        self.authority_reason = reason.to_owned();
        self.input_gate_reason = reason.to_owned();
    }

    pub fn evaluate(&mut self, now_s: f64) -> Option<(LtNavTwist, bool)> {
        if !self.has_authority {
            self.input_gate_reason = "no_authority".to_owned();
            return None;
        }
        if now_s > self.lease_deadline_s {
            self.clear("lease_expired");
            return None;
        }
        if self.holding {
            self.input_gate_reason = "holding".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        if !self.has_sample {
            self.input_gate_reason = "waiting_sample".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        if now_s - self.last_sample_at_s > self.sample_budget_s {
            self.input_gate_reason = "sample_stale".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        if !self.sample_deadman {
            self.input_gate_reason = "deadman_released".to_owned();
            return Some((LtNavTwist::default(), false));
        }
        self.input_gate_reason = "active".to_owned();
        Some((self.sample_twist, self.sample_manual_mode))
    }

    pub fn status_msg(
        &self,
        teleop_out: LtNavTwist,
        final_out: LtNavTwist,
        final_output_seq: u64,
    ) -> msg::OperatorMotionStatus {
        msg::OperatorMotionStatus {
            header: now_header("map"),
            active_source_id: self.active_source_id.clone(),
            active_source_epoch: self.active_source_epoch,
            has_active_authority: self.has_authority,
            holding: self.holding,
            has_active_sample: self.has_sample,
            last_sample_sequence: self.last_sample_seq,
            admitted_sequence: self.admitted_seq,
            final_output_sequence: final_output_seq,
            authority_reason: self.authority_reason.clone(),
            input_gate_reason: self.input_gate_reason.clone(),
            teleop_output: twist_to_msg(teleop_out),
            final_cmd_vel: twist_to_msg(final_out),
        }
    }

    fn is_stationary(&self, now_s: f64) -> bool {
        self.holding
            || !self.has_sample
            || !self.sample_deadman
            || (now_s - self.last_sample_at_s > self.sample_budget_s)
            || (self.sample_twist.vx.abs() <= 1e-6
                && self.sample_twist.vy.abs() <= 1e-6
                && self.sample_twist.wz.abs() <= 1e-6)
    }

    fn matches_active(&self, source_id: &str, source_epoch: u64) -> bool {
        self.has_authority
            && self.active_source_id == source_id
            && self.active_source_epoch == source_epoch
    }
}

// ============================================================================
// Live Rolling Segment A* Planner (over ExplorationExecutionGrid)
// ============================================================================

#[derive(Copy, Clone, Eq, PartialEq)]
struct GridNode {
    f_bits: u64,
    idx: usize,
}

impl Ord for GridNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f_bits.cmp(&self.f_bits).then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for GridNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Both thresholds and terrain costs use the RunPlan's 0..=100 cost scale.
pub struct ExecutionGrid<'a> {
    grid: &'a msg::ExplorationExecutionGrid,
    limit: f64,
}

impl<'a> ExecutionGrid<'a> {
    pub fn new(grid: &'a msg::ExplorationExecutionGrid, limit: f64) -> Result<Self, &'static str> {
        if !grid.live || grid.header.frame_id != "map" {
            return Err("binding_mismatch");
        }
        let info = &grid.info;
        let cells = info.width as usize * info.height as usize;
        if cells == 0
            || grid.occupancy.len() != cells
            || !info.resolution.is_finite()
            || info.resolution <= 0.0
            || !info.origin.position.x.is_finite()
            || !info.origin.position.y.is_finite()
        {
            return Err("invalid_execution_grid");
        }
        if !grid.terrain_risk_ready {
            return Err("terrain_risk_not_ready");
        }
        if grid.terrain_cost.len() != cells {
            return Err("terrain_cost_grid_invalid");
        }
        Ok(Self { grid, limit })
    }

    pub fn is_free(&self, idx: usize) -> bool {
        self.grid.occupancy[idx] == 0 && f64::from(self.grid.terrain_cost[idx]) <= self.limit
    }

    pub fn contains(&self, x: f64, y: f64) -> bool {
        self.cell(x, y).is_some()
    }

    /// Return `pos` if its cell is free, otherwise snap to the nearest free cell center
    /// within `max_cells` Euclidean distance while preserving `pos[2]`.
    pub fn snap_free_near(&self, pos: [f64; 3], max_cells: isize) -> Option<[f64; 3]> {
        let (cx, cy) = self.cell(pos[0], pos[1])?;
        if !self.grid.surfaces.is_empty() {
            return self.snap_free_near_3d(pos, cx, cy, max_cells);
        }
        let w = self.grid.info.width as usize;
        let h = self.grid.info.height as usize;
        if self.is_free(cy * w + cx) {
            return Some(pos);
        }
        let max_d2 = max_cells * max_cells;
        let mut best: Option<(isize, usize, usize)> = None;
        for dy in -max_cells..=max_cells {
            for dx in -max_cells..=max_cells {
                let d2 = dx * dx + dy * dy;
                if d2 == 0 || d2 > max_d2 {
                    continue;
                }
                let nx = cx as isize + dx;
                let ny = cy as isize + dy;
                if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                    continue;
                }
                let (ux, uy) = (nx as usize, ny as usize);
                if self.is_free(uy * w + ux) && best.is_none_or(|b| d2 < b.0) {
                    best = Some((d2, ux, uy));
                }
            }
        }
        let (_, bx, by) = best?;
        let res = f64::from(self.grid.info.resolution);
        let ox = self.grid.info.origin.position.x;
        let oy = self.grid.info.origin.position.y;
        Some([
            ox + (bx as f64 + 0.5) * res,
            oy + (by as f64 + 0.5) * res,
            pos[2],
        ])
    }

    fn surface_free_at(&self, col: usize, row: usize, z: f64) -> bool {
        let (ci, ri) = (col as i32, row as i32);
        self.grid.surfaces.iter().any(|s| {
            s.col == ci
                && s.row == ri
                && s.z_m.is_finite()
                && f64::from(s.terrain_cost) <= self.limit
                && f64::from(s.z_m) <= z + 0.35
                && z - f64::from(s.z_m) <= 0.75
        })
    }

    fn snap_free_near_3d(
        &self,
        pos: [f64; 3],
        cx: usize,
        cy: usize,
        max_cells: isize,
    ) -> Option<[f64; 3]> {
        if self.surface_free_at(cx, cy, pos[2]) {
            return Some(pos);
        }
        let max_d2 = max_cells * max_cells;
        let mut best: Option<(isize, f64, usize, usize)> = None;
        for s in &self.grid.surfaces {
            if !s.z_m.is_finite() || f64::from(s.terrain_cost) > self.limit {
                continue;
            }
            let sz = f64::from(s.z_m);
            if sz > pos[2] + 0.35 || pos[2] - sz > 0.75 {
                continue;
            }
            let dx = s.col as isize - cx as isize;
            let dy = s.row as isize - cy as isize;
            let d2 = dx * dx + dy * dy;
            if d2 > max_d2 {
                continue;
            }
            let dz = (pos[2] - sz).abs();
            if best.is_none_or(|b| d2 < b.0 || (d2 == b.0 && dz < b.1)) {
                best = Some((d2, dz, s.col as usize, s.row as usize));
            }
        }
        let (_, _, bx, by) = best?;
        let res = f64::from(self.grid.info.resolution);
        let ox = self.grid.info.origin.position.x;
        let oy = self.grid.info.origin.position.y;
        Some([
            ox + (bx as f64 + 0.5) * res,
            oy + (by as f64 + 0.5) * res,
            pos[2],
        ])
    }

    fn cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let info = &self.grid.info;
        let col = ((x - info.origin.position.x) / f64::from(info.resolution)).floor();
        let row = ((y - info.origin.position.y) / f64::from(info.resolution)).floor();
        (col >= 0.0 && col < f64::from(info.width) && row >= 0.0 && row < f64::from(info.height))
            .then_some((col as usize, row as usize))
    }

    /// Check the remaining polyline against a new, possibly shifted, rolling grid.
    pub fn path_clear(&self, start: [f64; 3], path: &[[f64; 3]]) -> bool {
        if !self.grid.surfaces.is_empty() {
            return self.path_clear_3d(start, path);
        }
        self.path_clear_2d(start, path)
    }

    fn path_clear_2d(&self, start: [f64; 3], path: &[[f64; 3]]) -> bool {
        let w = self.grid.info.width as usize;
        let free = |(x, y)| self.is_free(y * w + x);
        let Some(mut prev) = self.cell(start[0], start[1]).filter(|&c| free(c)) else {
            return false;
        };
        let mut from = start;
        let res = f64::from(self.grid.info.resolution);
        for &to in path {
            if self.cell(to[0], to[1]).is_none() {
                return false;
            }
            let dx = to[0] - from[0];
            let dy = to[1] - from[1];
            // At most half a cell per axis. A diagonal must clear both side cells.
            let steps = (2.0 * dx.abs().max(dy.abs()) / res).ceil() as usize;
            for k in 1..=steps {
                let t = k as f64 / steps as f64;
                let Some(next) = self.cell(from[0] + t * dx, from[1] + t * dy) else {
                    return false;
                };
                if !free(next)
                    || (prev.0 != next.0
                        && prev.1 != next.1
                        && (!free((prev.0, next.1)) || !free((next.0, prev.1))))
                {
                    return false;
                }
                prev = next;
            }
            from = to;
        }
        true
    }

    fn path_clear_3d(&self, start: [f64; 3], path: &[[f64; 3]]) -> bool {
        let w = self.grid.info.width as usize;
        let h = self.grid.info.height as usize;
        let mut cols: Vec<Vec<usize>> = vec![Vec::new(); w * h];
        for (idx, s) in self.grid.surfaces.iter().enumerate() {
            if s.col >= 0
                && (s.col as usize) < w
                && s.row >= 0
                && (s.row as usize) < h
                && s.z_m.is_finite()
                && f64::from(s.terrain_cost) <= self.limit
            {
                cols[(s.row as usize) * w + (s.col as usize)].push(idx);
            }
        }
        // Track continuous supporting sheet elevation using the path's body-to-ground offset
        // `z_lift`, so overlapping stairs follow the ascending sheet while a newly observed
        // raised platform/cliff (>0.35 m step or >0.35 m off expected sheet) triggers replanning.
        let Some(mut prev) = self.cell(start[0], start[1]) else {
            return false;
        };
        let mut best_start: Option<(f64, f64)> = None;
        for &idx in &cols[prev.1 * w + prev.0] {
            let sz = f64::from(self.grid.surfaces[idx].z_m);
            if sz > start[2] + 0.35 || start[2] - sz > 0.75 {
                continue;
            }
            let d = if sz <= start[2] + 0.15 {
                (start[2] - sz).max(0.0)
            } else {
                2.0 + (sz - start[2])
            };
            if best_start.is_none_or(|b| d < b.0) {
                best_start = Some((d, sz));
            }
        }
        let Some((_, mut cur_sz)) = best_start else {
            return false;
        };
        let z_lift = (start[2] - cur_sz).clamp(0.0, 0.55);
        let find_sheet = |c: (usize, usize), z: f64, prev_sz: f64| -> Option<f64> {
            let expected_sz = z - z_lift;
            let mut best: Option<(f64, f64)> = None;
            for &idx in &cols[c.1 * w + c.0] {
                let sz = f64::from(self.grid.surfaces[idx].z_m);
                if (sz - expected_sz).abs() > 0.35 || (sz - prev_sz).abs() > 0.35 {
                    continue;
                }
                let d = (sz - expected_sz).abs();
                if best.is_none_or(|b| d < b.0) {
                    best = Some((d, sz));
                }
            }
            best.map(|(_, sz)| sz)
        };
        let mut from = start;
        let res = f64::from(self.grid.info.resolution);
        for &to in path {
            if self.cell(to[0], to[1]).is_none() {
                return false;
            }
            let dx = to[0] - from[0];
            let dy = to[1] - from[1];
            let dz = to[2] - from[2];
            let steps = (2.0 * dx.abs().max(dy.abs()) / res).ceil().max(1.0) as usize;
            for k in 1..=steps {
                let t = k as f64 / steps as f64;
                let z = from[2] + t * dz;
                let Some(next) = self.cell(from[0] + t * dx, from[1] + t * dy) else {
                    return false;
                };
                let Some(next_sz) = find_sheet(next, z, cur_sz) else {
                    return false;
                };
                if prev.0 != next.0 && prev.1 != next.1 {
                    let mid_sz = 0.5 * (cur_sz + next_sz);
                    if find_sheet((prev.0, next.1), z, mid_sz).is_none()
                        || find_sheet((next.0, prev.1), z, mid_sz).is_none()
                    {
                        return false;
                    }
                }
                prev = next;
                cur_sz = next_sz;
            }
            from = to;
        }
        true
    }
}

pub fn plan_execution_segment(
    grid: &msg::ExplorationExecutionGrid,
    start_xyz: [f64; 3],
    target_xy: [f64; 2],
    risk_limit: f64,
    max_distance_m: f64,
) -> Result<Vec<[f64; 3]>, String> {
    let view = ExecutionGrid::new(grid, risk_limit)?;
    let w = grid.info.width as usize;
    let h = grid.info.height as usize;
    let res = grid.info.resolution as f64;
    let dist_direct = (target_xy[0] - start_xyz[0]).hypot(target_xy[1] - start_xyz[1]);
    if dist_direct > max_distance_m {
        return Err("segment_exceeds_max_distance".to_owned());
    }
    let ox = grid.info.origin.position.x;
    let oy = grid.info.origin.position.y;
    let cell_to_world = |cx: usize, cy: usize| -> [f64; 3] {
        [
            ox + (cx as f64 + 0.5) * res,
            oy + (cy as f64 + 0.5) * res,
            start_xyz[2],
        ]
    };
    let is_traversable = |cx: usize, cy: usize| view.is_free(cy * w + cx);
    let start_c = view
        .cell(start_xyz[0], start_xyz[1])
        .filter(|&(x, y)| is_traversable(x, y))
        .ok_or_else(|| "segment_start_not_traversable".to_owned())?;
    let goal_c = view
        .cell(target_xy[0], target_xy[1])
        .filter(|&(x, y)| is_traversable(x, y))
        .ok_or_else(|| "segment_target_not_traversable".to_owned())?;

    if start_c == goal_c {
        return Ok(vec![start_xyz, [target_xy[0], target_xy[1], start_xyz[2]]]);
    }

    let n = w * h;
    let start_idx = start_c.1 * w + start_c.0;
    let goal_idx = goal_c.1 * w + goal_c.0;
    let mut g_score = vec![f64::INFINITY; n];
    let mut came_from = vec![usize::MAX; n];
    let mut closed = vec![false; n];
    let mut open = BinaryHeap::new();

    g_score[start_idx] = 0.0;
    open.push(GridNode {
        f_bits: 0,
        idx: start_idx,
    });

    const DIRS: [(isize, isize, f64); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (-1, -1, std::f64::consts::SQRT_2),
    ];

    let mut found = false;
    while let Some(GridNode { idx, .. }) = open.pop() {
        if idx == goal_idx {
            found = true;
            break;
        }
        if closed[idx] {
            continue;
        }
        closed[idx] = true;
        let cx = (idx % w) as isize;
        let cy = (idx / w) as isize;
        let g_cur = g_score[idx];

        for &(dx, dy, step_cost) in &DIRS {
            let nx = cx + dx;
            let ny = cy + dy;
            if nx < 0 || ny < 0 || (nx as usize) >= w || (ny as usize) >= h {
                continue;
            }
            let nux = nx as usize;
            let nuy = ny as usize;
            if !is_traversable(nux, nuy) {
                continue;
            }
            // Prevent diagonal corner-cutting across blocked orthogonal neighbors.
            if dx != 0 && dy != 0
                && (!is_traversable(cx as usize, nuy) || !is_traversable(nux, cy as usize))
            {
                continue;
            }
            let nidx = nuy * w + nux;
            if closed[nidx] {
                continue;
            }
            let risk_pen = f64::from(grid.terrain_cost[nidx]) / 100.0 * 1.5;
            let cand = g_cur + step_cost * (1.0 + risk_pen);
            if cand < g_score[nidx] {
                g_score[nidx] = cand;
                came_from[nidx] = idx;
                let h_est =
                    (nux as f64 - goal_c.0 as f64).hypot(nuy as f64 - goal_c.1 as f64);
                open.push(GridNode {
                    f_bits: ((cand + h_est) * 1000.0) as u64,
                    idx: nidx,
                });
            }
        }
    }

    if !found {
        return Err("segment_no_path".to_owned());
    }

    let mut rev = Vec::new();
    let mut cur = goal_idx;
    while cur != usize::MAX {
        rev.push(cur);
        if cur == start_idx {
            break;
        }
        cur = came_from[cur];
    }
    rev.reverse();
    // Thin only straight runs. Dropping a turn can cut through a blocked corner.
    let mut out = Vec::with_capacity(rev.len().min(64));
    out.push(start_xyz);
    let mut last = start_xyz;
    for cells in rev.windows(3) {
        let mid = cells[1];
        let pt = cell_to_world(mid % w, mid / w);
        if cells[0] + cells[2] != 2 * mid
            || (pt[0] - last[0]).hypot(pt[1] - last[1]) >= 0.25
        {
            out.push(pt);
            last = pt;
        }
    }
    out.push([target_xy[0], target_xy[1], start_xyz[2]]);
    let distance: f64 = out
        .windows(2)
        .map(|p| (p[1][0] - p[0][0]).hypot(p[1][1] - p[0][1]))
        .sum();
    if distance > max_distance_m + 1e-6 {
        return Err("segment_exceeds_max_distance".into());
    }
    if !view.path_clear_2d(start_xyz, &out[1..]) {
        return Err("segment_path_safety_validation_failed".into());
    }
    Ok(out)
}

/// Multi-level 3D surface A* over `grid.surfaces` when populated, falling back cleanly
/// to 2D `plan_execution_segment` when `surfaces` is empty.
pub fn plan_execution_segment_3d(
    grid: &msg::ExplorationExecutionGrid,
    start_xyz: [f64; 3],
    target_xyz: [f64; 3],
    risk_limit: f64,
    max_distance_m: f64,
) -> Result<Vec<[f64; 3]>, String> {
    if grid.surfaces.is_empty() {
        return plan_execution_segment(
            grid,
            start_xyz,
            [target_xyz[0], target_xyz[1]],
            risk_limit,
            max_distance_m,
        );
    }
    let view = ExecutionGrid::new(grid, risk_limit)?;
    let w = grid.info.width as usize;
    let h = grid.info.height as usize;
    let res = grid.info.resolution as f64;
    let dist_direct = (target_xyz[0] - start_xyz[0])
        .hypot(target_xyz[1] - start_xyz[1])
        .hypot(target_xyz[2] - start_xyz[2]);
    if dist_direct > max_distance_m {
        return Err("segment_exceeds_max_distance".to_owned());
    }
    let ox = grid.info.origin.position.x;
    let oy = grid.info.origin.position.y;
    let n = grid.surfaces.len();
    let mut cols: Vec<Vec<usize>> = vec![Vec::new(); w * h];
    for (idx, s) in grid.surfaces.iter().enumerate() {
        if s.col >= 0
            && (s.col as usize) < w
            && s.row >= 0
            && (s.row as usize) < h
            && s.z_m.is_finite()
            && f64::from(s.terrain_cost) <= risk_limit
        {
            cols[(s.row as usize) * w + (s.col as usize)].push(idx);
        }
    }

    let find_node = |pos: [f64; 3], z_ref_lift: f64, max_r: isize| -> Option<usize> {
        let (cx, cy) = view.cell(pos[0], pos[1])?;
        let mut best: Option<(isize, f64, usize)> = None;
        for dr in -max_r..=max_r {
            let nr = cy as isize + dr;
            if nr < 0 || (nr as usize) >= h {
                continue;
            }
            for dc in -max_r..=max_r {
                let nc = cx as isize + dc;
                if nc < 0 || (nc as usize) >= w {
                    continue;
                }
                let d2 = dr * dr + dc * dc;
                if d2 > max_r * max_r {
                    continue;
                }
                for &idx in &cols[(nr as usize) * w + (nc as usize)] {
                    let sz = f64::from(grid.surfaces[idx].z_m);
                    if sz <= pos[2] + 0.35 && pos[2] - sz <= 0.75 {
                        let d = (pos[2] - (sz + z_ref_lift)).abs().min((pos[2] - sz).abs());
                        if best.is_none_or(|b| d2 < b.0 || (d2 == b.0 && d < b.1)) {
                            best = Some((d2, d, idx));
                        }
                    }
                }
            }
        }
        best.map(|(_, _, i)| i)
    };

    let start_idx =
        find_node(start_xyz, 0.0, 0).ok_or_else(|| "segment_start_not_traversable".to_owned())?;
    let start_surface_z = f64::from(grid.surfaces[start_idx].z_m);
    let z_lift = (start_xyz[2] - start_surface_z).clamp(0.0, 0.55);
    let goal_idx =
        find_node(target_xyz, z_lift, 1).ok_or_else(|| "segment_target_not_traversable".to_owned())?;
    let goal_surface_z = f64::from(grid.surfaces[goal_idx].z_m);
    let goal_out_z = goal_surface_z + z_lift;

    if start_idx == goal_idx {
        let s = &grid.surfaces[goal_idx];
        let gx = ox + (s.col as f64 + 0.5) * res;
        let gy = oy + (s.row as f64 + 0.5) * res;
        return Ok(vec![start_xyz, [gx, gy, goal_out_z]]);
    }

    let mut g_score = vec![f64::INFINITY; n];
    let mut came_from = vec![usize::MAX; n];
    let mut closed = vec![false; n];
    let mut open = BinaryHeap::new();
    g_score[start_idx] = 0.0;
    open.push(GridNode {
        f_bits: 0,
        idx: start_idx,
    });

    const DIRS: [(isize, isize, f64); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (-1, -1, std::f64::consts::SQRT_2),
    ];
    const MAX_STEP_M: f64 = 0.28;

    let goal_s = &grid.surfaces[goal_idx];
    let mut found = false;
    while let Some(GridNode { idx, .. }) = open.pop() {
        if idx == goal_idx {
            found = true;
            break;
        }
        if closed[idx] {
            continue;
        }
        closed[idx] = true;
        let cur = &grid.surfaces[idx];
        let cur_z = f64::from(cur.z_m);
        let g_cur = g_score[idx];

        for &(dx, dy, xy_cells) in &DIRS {
            let nx = cur.col as isize + dx;
            let ny = cur.row as isize + dy;
            if nx < 0 || ny < 0 || (nx as usize) >= w || (ny as usize) >= h {
                continue;
            }
            let (nux, nuy) = (nx as usize, ny as usize);
            let mut best_next: Option<(usize, f64)> = None;
            for &nidx in &cols[nuy * w + nux] {
                if closed[nidx] {
                    continue;
                }
                let dz = (f64::from(grid.surfaces[nidx].z_m) - cur_z).abs();
                if dz <= MAX_STEP_M && best_next.is_none_or(|b| dz < b.1) {
                    best_next = Some((nidx, dz));
                }
            }
            let Some((nidx, dz)) = best_next else {
                continue;
            };
            if dx != 0 && dy != 0 {
                let mid_z = 0.5 * (cur_z + f64::from(grid.surfaces[nidx].z_m));
                let has_sheet = |c: usize, r: usize| {
                    cols[r * w + c]
                        .iter()
                        .any(|&i| (f64::from(grid.surfaces[i].z_m) - mid_z).abs() <= MAX_STEP_M)
                };
                if !has_sheet(cur.col as usize, nuy) || !has_sheet(nux, cur.row as usize) {
                    continue;
                }
            }
            let step_m = (xy_cells * res).hypot(dz);
            let risk_pen = f64::from(grid.surfaces[nidx].terrain_cost) / 100.0 * 1.5;
            let cand = g_cur + step_m * (1.0 + risk_pen);
            if cand < g_score[nidx] {
                g_score[nidx] = cand;
                came_from[nidx] = idx;
                let ns = &grid.surfaces[nidx];
                let h_est = ((ns.col - goal_s.col) as f64 * res)
                    .hypot((ns.row - goal_s.row) as f64 * res)
                    .hypot(f64::from(ns.z_m - goal_s.z_m));
                open.push(GridNode {
                    f_bits: ((cand + h_est) * 1000.0) as u64,
                    idx: nidx,
                });
            }
        }
    }

    if !found {
        return Err("segment_no_path".to_owned());
    }

    let mut rev = Vec::new();
    let mut cur = goal_idx;
    while cur != usize::MAX {
        rev.push(cur);
        if cur == start_idx {
            break;
        }
        cur = came_from[cur];
    }
    rev.reverse();

    let node_to_world = |idx: usize| -> [f64; 3] {
        let s = &grid.surfaces[idx];
        [
            ox + (s.col as f64 + 0.5) * res,
            oy + (s.row as f64 + 0.5) * res,
            f64::from(s.z_m) + z_lift,
        ]
    };
    let mut out = Vec::with_capacity(rev.len().min(64) + 2);
    out.push(start_xyz);
    let start_center = node_to_world(start_idx);
    if (start_center[0] - start_xyz[0]).hypot(start_center[1] - start_xyz[1]) > 1e-3 {
        out.push(start_center);
    }
    let mut last = *out.last().unwrap();
    for w3 in rev.windows(3) {
        let s0 = &grid.surfaces[w3[0]];
        let s1 = &grid.surfaces[w3[1]];
        let s2 = &grid.surfaces[w3[2]];
        let pt = node_to_world(w3[1]);
        let straight_xy = s0.col + s2.col == 2 * s1.col && s0.row + s2.row == 2 * s1.row;
        let straight_z = (s0.z_m + s2.z_m - 2.0 * s1.z_m).abs() < 0.04;
        let step_d = (pt[0] - last[0]).hypot(pt[1] - last[1]).hypot(pt[2] - last[2]);
        if !straight_xy || !straight_z || step_d >= 0.25 {
            out.push(pt);
            last = pt;
        }
    }
    let goal_center = node_to_world(goal_idx);
    if (goal_center[0] - last[0]).hypot(goal_center[1] - last[1]) > 1e-3 {
        out.push(goal_center);
    }
    if view.cell(target_xyz[0], target_xyz[1])
        == Some((grid.surfaces[goal_idx].col as usize, grid.surfaces[goal_idx].row as usize))
        && (target_xyz[0] - goal_center[0]).hypot(target_xyz[1] - goal_center[1]) > 1e-3
    {
        out.push([target_xyz[0], target_xyz[1], goal_out_z]);
    }

    let distance: f64 = out
        .windows(2)
        .map(|p| (p[1][0] - p[0][0]).hypot(p[1][1] - p[0][1]).hypot(p[1][2] - p[0][2]))
        .sum();
    if distance > max_distance_m + 1e-6 {
        return Err("segment_exceeds_max_distance".into());
    }
    if !view.path_clear_3d(start_xyz, &out[1..]) {
        return Err("segment_path_safety_validation_failed".into());
    }
    Ok(out)
}

// ============================================================================
// Pure-Pursuit + Heading-Align Path Tracker
// ============================================================================

#[derive(Clone, Debug)]
pub enum TrackOutcome {
    Follow { twist: LtNavTwist, progress: f32 },
    Reached,
}

#[derive(Clone, Debug, Default)]
pub struct PathTracker {
    pub waypoints: Vec<[f64; 3]>,
    pub cursor: usize,
    pub acceptance_radius_m: f64,
    pub height_tolerance_m: f64,
    pub goal_yaw: Option<f64>,
    pub align_terminal_yaw: bool,
    pub yaw_tolerance_rad: f64,
    pub aligning_heading: bool,
    pub last_heading_error_rad: f64,
    pub total_length_m: f64,
}

impl PathTracker {
    pub fn set_path(
        &mut self,
        waypoints: Vec<[f64; 3]>,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
    ) {
        self.set_path_with_yaw(waypoints, acceptance_radius_m, height_tolerance_m, None, false);
    }

    pub fn set_path_with_yaw(
        &mut self,
        waypoints: Vec<[f64; 3]>,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
    ) {
        let mut total = 0.0;
        for w in waypoints.windows(2) {
            total += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        }
        self.waypoints = waypoints;
        self.cursor = 0;
        self.acceptance_radius_m = acceptance_radius_m.max(0.05);
        self.height_tolerance_m = height_tolerance_m.max(0.2);
        self.goal_yaw = goal_yaw.filter(|y| y.is_finite());
        self.align_terminal_yaw = align_terminal_yaw && self.goal_yaw.is_some();
        self.yaw_tolerance_rad = 0.15;
        self.aligning_heading = false;
        self.last_heading_error_rad = 0.0;
        self.total_length_m = total;
    }

    pub fn clear(&mut self) {
        self.waypoints.clear();
        self.cursor = 0;
        self.goal_yaw = None;
        self.align_terminal_yaw = false;
        self.aligning_heading = false;
        self.last_heading_error_rad = 0.0;
        self.total_length_m = 0.0;
    }

    pub fn has_path(&self) -> bool {
        !self.waypoints.is_empty()
    }

    pub fn waypoints_flat_xyz(&self) -> Vec<f64> {
        let mut flat = Vec::with_capacity(self.waypoints.len() * 3);
        for p in &self.waypoints {
            flat.push(p[0]);
            flat.push(p[1]);
            flat.push(p[2]);
        }
        flat
    }

    /// Monotonically advance `cursor` to the closest upcoming polyline segment in 3D.
    pub fn project_cursor(&mut self, pose_pos: [f64; 3], waypoint_reached_m: f64) -> [f64; 3] {
        if self.waypoints.len() <= 1 {
            return pose_pos;
        }
        let start_seg = self.cursor.saturating_sub(1);
        let mut best_seg = start_seg.min(self.waypoints.len() - 2);
        let mut best_proj = pose_pos;
        let mut best_d_sq = f64::INFINITY;
        for i in start_seg..(self.waypoints.len() - 1) {
            let a = self.waypoints[i];
            let b = self.waypoints[i + 1];
            let abx = b[0] - a[0];
            let aby = b[1] - a[1];
            let abz = b[2] - a[2];
            let len_sq = abx * abx + aby * aby + abz * abz;
            let t = if len_sq > 1e-12 {
                (((pose_pos[0] - a[0]) * abx
                    + (pose_pos[1] - a[1]) * aby
                    + (pose_pos[2] - a[2]) * abz)
                    / len_sq)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let cand = [a[0] + t * abx, a[1] + t * aby, a[2] + t * abz];
            let dz = cand[2] - pose_pos[2];
            let d_sq =
                (cand[0] - pose_pos[0]).powi(2) + (cand[1] - pose_pos[1]).powi(2) + 4.0 * dz * dz;
            if d_sq < best_d_sq - 1e-9 {
                best_d_sq = d_sq;
                best_seg = i;
                best_proj = cand;
            }
        }
        self.cursor = self.cursor.max((best_seg + 1).min(self.waypoints.len() - 1));
        while self.cursor + 1 < self.waypoints.len() {
            let wp = self.waypoints[self.cursor];
            let d = (wp[0] - pose_pos[0]).hypot(wp[1] - pose_pos[1]);
            let dz = (wp[2] - pose_pos[2]).abs();
            if d <= waypoint_reached_m.max(0.2) && dz <= 0.45 {
                self.cursor += 1;
            } else {
                break;
            }
        }
        best_proj
    }

    pub fn step(
        &mut self,
        pose_pos: [f64; 3],
        pose_yaw: f64,
        cfg: &NavdConfig,
        speed_limit: Option<f64>,
    ) -> TrackOutcome {
        let Some(&goal) = self.waypoints.last() else {
            return TrackOutcome::Reached;
        };
        let d_goal_xy = (goal[0] - pose_pos[0]).hypot(goal[1] - pose_pos[1]);
        let d_goal_z = (goal[2] - pose_pos[2]).abs();
        let wmax = cfg.max_yaw_rate_rad_s;
        if d_goal_xy <= self.acceptance_radius_m && d_goal_z <= self.height_tolerance_m {
            if self.align_terminal_yaw {
                if let Some(target_yaw) = self.goal_yaw {
                    let err = normalize_angle(target_yaw - pose_yaw);
                    self.last_heading_error_rad = err;
                    if err.abs() > self.yaw_tolerance_rad {
                        self.aligning_heading = true;
                        let floor = 0.25_f64.min(wmax);
                        let mag = (1.8 * err.abs()).clamp(floor, wmax);
                        let wz = mag.copysign(err);
                        return TrackOutcome::Follow {
                            twist: LtNavTwist {
                                vx: 0.0,
                                vy: 0.0,
                                wz,
                            },
                            progress: 0.99,
                        };
                    }
                }
            }
            self.aligning_heading = false;
            self.last_heading_error_rad = 0.0;
            return TrackOutcome::Reached;
        }

        let proj = self.project_cursor(pose_pos, cfg.waypoint_reached_m);

        // Select lookahead target along remaining polyline.
        let mut target = goal;
        let mut accum = 0.0;
        let mut prev = proj;
        for &wp in &self.waypoints[self.cursor..] {
            let seg = (wp[0] - prev[0]).hypot(wp[1] - prev[1]);
            if accum + seg >= cfg.lookahead_m && seg > 1e-6 {
                let frac = ((cfg.lookahead_m - accum) / seg).clamp(0.0, 1.0);
                target = [
                    prev[0] + frac * (wp[0] - prev[0]),
                    prev[1] + frac * (wp[1] - prev[1]),
                    prev[2] + frac * (wp[2] - prev[2]),
                ];
                break;
            }
            accum += seg;
            prev = wp;
            target = wp;
        }

        let dx = target[0] - pose_pos[0];
        let dy = target[1] - pose_pos[1];
        let desired_yaw = dy.atan2(dx);
        let err = normalize_angle(desired_yaw - pose_yaw);
        self.last_heading_error_rad = err;

        if err.abs() > cfg.heading_align_enter_rad {
            self.aligning_heading = true;
        } else if err.abs() < cfg.heading_align_exit_rad {
            self.aligning_heading = false;
        }

        let vmax = speed_limit
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.min(cfg.max_speed_mps))
            .unwrap_or(cfg.max_speed_mps);

        let twist = if self.aligning_heading {
            LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz: (2.0 * err).clamp(-wmax, wmax),
            }
        } else {
            let decel_speed = (2.0 * cfg.max_accel_mps2 * d_goal_xy).sqrt();
            let heading_scale = err.cos().clamp(0.15, 1.0);
            let mut vx = (vmax * heading_scale).min(decel_speed);
            if d_goal_xy > self.acceptance_radius_m {
                vx = vx.max(cfg.min_speed_mps.min(vmax));
            }
            let wz = (1.8 * err).clamp(-wmax, wmax);
            LtNavTwist { vx, vy: 0.0, wz }
        };

        let progress = if self.total_length_m > 1e-3 {
            (1.0 - d_goal_xy / self.total_length_m).clamp(0.0, 1.0) as f32
        } else {
            0.0
        };
        TrackOutcome::Follow { twist, progress }
    }
}

// ============================================================================
// Shared Geometry & Latch Helpers
// ============================================================================

#[inline]
pub fn normalize_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

pub use lingtu_nav_client::client::{
    now_boottime_ns, optional_yaw_from_quat, read_host_boot_id, yaw_from_quat,
};

#[inline]
pub fn twist_to_msg(t: LtNavTwist) -> msg::Twist {
    msg::Twist {
        linear: msg::Vector3 {
            x: t.vx,
            y: t.vy,
            z: 0.0,
        },
        angular: msg::Vector3 {
            x: 0.0,
            y: 0.0,
            z: t.wz,
        },
    }
}

pub fn build_path_msg(points: &[[f64; 3]], frame_id: &str) -> msg::Path {
    let header = now_header(frame_id);
    let poses = points
        .iter()
        .map(|p| msg::PoseStamped {
            header: header.clone(),
            pose: msg::Pose {
                position: msg::Point {
                    x: p[0],
                    y: p[1],
                    z: p[2],
                },
                orientation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
        })
        .collect();
    msg::Path { header, poses }
}

pub fn load_estop_latch(path: Option<&Path>) -> bool {
    let Some(p) = path else {
        return false;
    };
    p.exists()
}

fn sync_parent_dir(path: &Path) {
    #[cfg(unix)]
    if let Some(parent) = path.parent() {
        if let Ok(dir) = fs::File::open(parent) {
            let _ = dir.sync_all();
        }
    }
    #[cfg(not(unix))]
    let _ = path;
}

pub fn save_estop_latch(path: Option<&Path>, active: bool) {
    let Some(p) = path else {
        return;
    };
    if active {
        if let Some(parent) = p.parent() {
            if let Err(err) = fs::create_dir_all(parent) {
                eprintln!("navd: failed to create estop latch dir {}: {err}", parent.display());
                return;
            }
        }
        let tmp = p.with_extension("tmp");
        let write_res = (|| -> std::io::Result<()> {
            use std::io::Write;
            let mut f = fs::File::create(&tmp)?;
            f.write_all(b"estop=1\n")?;
            f.sync_data()?;
            fs::rename(&tmp, p)?;
            Ok(())
        })();
        if let Err(err) = write_res {
            eprintln!("navd: failed to persist estop latch {}: {err}", p.display());
            let _ = fs::remove_file(&tmp);
            return;
        }
        sync_parent_dir(p);
    } else if p.exists() {
        if let Err(err) = fs::remove_file(p) {
            eprintln!("navd: failed to clear estop latch {}: {err}", p.display());
            return;
        }
        sync_parent_dir(p);
    }
}

pub fn build_final_eval_input(
    cfg: &NavdConfig,
    control_mode: i32,
    has_route: bool,
    operator_takeover: bool,
    manual_mode: bool,
    has_no_go: bool,
    cmd: LtNavTwist,
    measured: LtNavTwist,
    measured_valid: bool,
    pose: Option<([f64; 3], f64)>,
    task_speed_limit: Option<f64>,
    recovery_escaping: bool,
) -> LtNavFinalEvalInput {
    let is_autonomy = control_mode == enums::NavigationControlMode::AUTONOMY;
    let is_teleop = !is_autonomy || operator_takeover;
    let base_safety = cfg.base_safety_config(is_teleop, task_speed_limit);
    let sm = cfg.smoother_config();
    let (pose_pos, pose_yaw, has_pose) = match pose {
        Some((p, y)) => (p, y, 1),
        None => ([0.0; 3], 0.0, 0),
    };
    LtNavFinalEvalInput {
        params: LtNavFinalSafetyParams {
            active_max_speed_mps: base_safety.max_speed_mps,
            teleop_cmd_max_age_s: cfg.teleop_cmd_max_age_s,
            tick_hz: cfg.tick_hz,
            smoother_x_decel: sm.x.deceleration,
            smoother_y_decel: sm.y.deceleration,
            is_autonomy: u8::from(is_autonomy),
            has_route: u8::from(has_route),
            operator_takeover: u8::from(operator_takeover),
            is_scan_backend: 1,
            check_obstacle: u8::from(cfg.check_obstacle),
            has_no_go_regions: u8::from(has_no_go),
            manual_mode: u8::from(manual_mode),
            teleop_local_planner: u8::from(cfg.teleop_local_planner),
        },
        base_safety,
        command: cmd,
        measured,
        pose_pos,
        pose_yaw,
        yaw_decel: sm.yaw.deceleration,
        recovery_translation_speed_mps: cfg.recovery_translation_speed_mps,
        has_pose,
        measured_velocity_valid: u8::from(measured_valid),
        recovery_escaping: u8::from(recovery_escaping),
        _pad: [0; 5],
    }
}

pub fn fsm_overlay_to_mls(ov: &NavOverlay) -> TemporaryOverlay {
    TemporaryOverlay {
        revision: ov.revision,
        frame_epoch: ov.frame_epoch,
        obstacle_generation: ov.obstacle_generation,
        blocked_regions: ov
            .blocked_regions
            .iter()
            .map(|r| LtMlsExternalBlockedRegion {
                center: LtMlsPoint {
                    x: r.center_x,
                    y: r.center_y,
                    z: r.center_z,
                },
                radius_xy_m: r.radius_xy_m,
                min_z: r.min_z,
                max_z: r.max_z,
            })
            .collect(),
    }
}

pub fn mls_pose(pos: [f64; 3], yaw: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint {
            x: pos[0],
            y: pos[1],
            z: pos[2],
        },
        yaw,
        has_yaw: 1,
    }
}

// ============================================================================
// Host Boot Identity, Monotonic Boottime, Stop Evidence, Localization Gate
// ============================================================================

/// Return true when a `map -> odom` transform update represents a relocalization
/// or rebase jump discontinuity large enough to invalidate cached local voxels/buffers.
pub fn is_tf_jump(prev: &RigidTransform, next: &RigidTransform) -> bool {
    is_tf_jump_at_body(prev, next, None)
}

/// Same jump check evaluated at the robot body pose (`odom -> body`) when known,
/// eliminating false lever-arm triggers (`R * d_yaw`) far from the `odom` origin.
pub fn is_tf_jump_at_body(
    prev: &RigidTransform,
    next: &RigidTransform,
    odom_body: Option<&RigidTransform>,
) -> bool {
    let (dx, dy, dz) = if let Some(ob) = odom_body {
        let p0 = prev.compose(ob);
        let p1 = next.compose(ob);
        (p1.tx - p0.tx, p1.ty - p0.ty, p1.tz - p0.tz)
    } else {
        (next.tx - prev.tx, next.ty - prev.ty, next.tz - prev.tz)
    };
    let trans = (dx * dx + dy * dy + dz * dz).sqrt();
    let dot = (prev.qx * next.qx + prev.qy * next.qy + prev.qz * next.qz + prev.qw * next.qw)
        .abs()
        .clamp(0.0, 1.0);
    let rot = 2.0 * dot.acos();
    !trans.is_finite() || !rot.is_finite() || trans >= 0.25 || rot >= 0.15
}

