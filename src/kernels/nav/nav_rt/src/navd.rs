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

use crate::client::{now_header, now_unix_ns};

use lingtu_mls_core::planner::{LtMlsExternalBlockedRegion, LtMlsPlannerConfig};
use lingtu_mls_core::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use lingtu_mls_core::session::{
    default_planner_config, MapIdentity as MlsMapIdentity, ObservedClearColumn,
    PlanRequest as MlsPlanRequest, PlanResult as MlsPlanResult, PlannerSession, TemporaryOverlay,
    MAX_TEMPORARY_BLOCKED_REGIONS,
};
use lingtu_nav_core::control::{
    apply_braking_scale, evaluate_final_safety_with_grid_pitched, linear_speed, LtNavAxisLimits,
    LtNavCmdSafetyConfig, LtNavCmdSafetyDecision, LtNavFinalEvalInput, LtNavFinalSafetyParams,
    LtNavSmootherConfig, LtNavTwist, LT_NAV_FEEDBACK_OPEN_LOOP, LT_SAFETY_REASON_CMD_LIMITED,
};
use lingtu_nav_core::dyn_astar::{DynAStar, LT_SCAN_ASTAR_SUCCESS};
use lingtu_nav_core::local_map::{LocalMapConfig, LocalMapMeta, LocalObstacleMap};
use lingtu_nav_core::motion_layer::{
    LtMotionLayerConfig, LtSensorOrigin, MotionLayer, DYNAMIC_PREDICTION_HORIZON_S,
};
use lingtu_nav_core::mppi_3d::Mppi3dConfig;
use lingtu_nav_core::nav_fsm::{LtNavFsmConfig, NavOverlay};
use lingtu_nav_core::plan_manage::search_pool_size;
use lingtu_nav_core::recovery::LtNavRecoveryConfig;
use lingtu_nav_core::scan_grid::{
    LtScanGridConfig, LtScanNoGoBox, LtScanPrediction, ScanBitmaps, ScanGrid, ScanGridView,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use crate::geofence::GeofenceStore;
use crate::scan_local::{ScanLocalPlanner, ScanPlanOutcome};
use crate::traversability::RigidTransform;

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
    pub scan_local_enabled: bool,
    pub mppi_local_enabled: bool,
    pub scan_collision_distance_m: f64,
    pub velocity_smoother_enabled: bool,
    pub obstacle_voxel_size_m: f64,
    pub live_obstacle_inflation_radius_m: f64,
    pub live_obstacle_ray_clear_max_range_m: f64,
    pub collision_cylinder_radius_m: f64,
    pub collision_cylinder_offset_m: f64,
    pub collision_clearance_below_m: f64,
    pub collision_clearance_above_m: f64,
    pub sensor_offset_x_m: f64,
    pub sensor_offset_y_m: f64,
    pub sensor_offset_z_m: f64,
    pub sensor_roll_rad: f64,
    pub sensor_pitch_rad: f64,
    pub sensor_yaw_rad: f64,
    pub segment_max_distance_m: f64,
    pub segment_risk_stop: f64,
    pub segment_map_max_age_s: f64,
    pub odom_max_age_s: f64,
    pub cloud_max_age_s: f64,
    pub tf_max_age_s: f64,
    pub localization_health_max_age_s: f64,
    pub driver_control_max_age_s: f64,
    pub require_localization_health: Option<bool>,
    pub local_map_debug_points: usize,
    pub octo_options: LtMlsPlannerConfig,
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
            recovery_translation_speed_mps: 0.30,
            local_block_replan_timeout_s: 1.5,
            max_recoveries: 3,
            recovery_backoff_s: 0.5,
            recovery_progress_reset_m: 0.5,
            recovery_rotate_speed: 0.6,
            recovery_escape_distance_m: 0.35,
            recovery_timeout_s: 10.0,
            scan_local_enabled: true,
            mppi_local_enabled: true,
            scan_collision_distance_m: 0.12,
            velocity_smoother_enabled: true,
            obstacle_voxel_size_m: 0.05,
            live_obstacle_inflation_radius_m: 0.0,
            live_obstacle_ray_clear_max_range_m: 5.0,
            collision_cylinder_radius_m: 0.28,
            collision_cylinder_offset_m: 0.15,
            collision_clearance_below_m: 0.20,
            collision_clearance_above_m: 0.80,
            sensor_offset_x_m: 0.0,
            sensor_offset_y_m: 0.0,
            sensor_offset_z_m: 0.35,
            sensor_roll_rad: 0.0,
            sensor_pitch_rad: 0.0,
            sensor_yaw_rad: 0.0,
            segment_max_distance_m: 12.0,
            segment_risk_stop: 0.85,
            segment_map_max_age_s: 5.0,
            odom_max_age_s: 1.5,
            cloud_max_age_s: 2.0,
            tf_max_age_s: 1.0,
            localization_health_max_age_s: 2.0,
            driver_control_max_age_s: 1.0,
            require_localization_health: None,
            local_map_debug_points: 0,
            octo_options: default_planner_config(),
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
        if let Some(v) = env_opt("LINGTU_NAV_SCAN_LOCAL_ENABLED") {
            cfg.scan_local_enabled = parse_bool(&v, "LINGTU_NAV_SCAN_LOCAL_ENABLED")?;
        }
        if let Some(v) = env_opt("LINGTU_NAV_MPPI_LOCAL_ENABLED") {
            cfg.mppi_local_enabled = parse_bool(&v, "LINGTU_NAV_MPPI_LOCAL_ENABLED")?;
        }
        if let Some(v) = env_f64("LINGTU_NAV_SCAN_COLLISION_DISTANCE_M")? {
            if v.is_finite() && v > 0.0 {
                cfg.scan_collision_distance_m = v.clamp(0.05, 0.50);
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
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M")? {
            cfg.collision_cylinder_radius_m = v;
        } else if let Some(w) = env_f64("LINGTU_NAV_VEHICLE_WIDTH_M")? {
            if w > 0.0 {
                cfg.collision_cylinder_radius_m = (0.5 * w).max(0.15);
            }
        }
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M")? {
            cfg.collision_cylinder_offset_m = v;
        } else if let Some(l) = env_f64("LINGTU_NAV_VEHICLE_LENGTH_M")? {
            if l > 0.0 {
                cfg.collision_cylinder_offset_m = (0.25 * l).clamp(0.0, 0.5);
            }
        }
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M")? {
            cfg.collision_clearance_below_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M")? {
            cfg.collision_clearance_above_m = v;
        }
        if let Some(v) = env_f64("LINGTU_NAV_OBSTACLE_VOXEL_SIZE_M")? {
            cfg.obstacle_voxel_size_m = v;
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
                "--mppi-local" => {
                    cfg.mppi_local_enabled = parse_bool(&next(&mut i)?, a)?;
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
                "--segment-risk-stop" => cfg.segment_risk_stop = parse_f64(&mut i, a)?,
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
                "--corridor-lookahead-m"
                | "--segment-max-waypoints"
                | "--segment-max-grid-cells"
                | "--segment-risk-resume"
                | "--control-loop-deadline-miss-ratio-limit"
                | "--control-loop-p95-utilization-limit"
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
                | "--vehicle-length-m"
                | "--vehicle-width-m"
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

        cfg.tick_hz = cfg.tick_hz.clamp(2.0, 100.0);
        cfg.status_s = cfg.status_s.clamp(0.05, 10.0);
        cfg.max_speed_mps = cfg.max_speed_mps.max(0.05);
        cfg.max_accel_mps2 = cfg.max_accel_mps2.max(0.1);
        cfg.max_yaw_rate_rad_s = cfg.max_yaw_rate_rad_s.max(0.1);
        cfg.obstacle_voxel_size_m = cfg.obstacle_voxel_size_m.clamp(0.03, 0.25);
        cfg.octo_options.robot_radius = cfg.collision_cylinder_radius_m.max(0.10);
        cfg.octo_options.body_offset_m = cfg.collision_cylinder_offset_m.max(0.0);
        cfg.octo_options.body_clearance_below_m = cfg.collision_clearance_below_m.max(0.0);
        cfg.octo_options.body_clearance_above_m = cfg.collision_clearance_above_m.max(0.0);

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

    pub fn mppi_config(&self, acceptance_radius_m: f64, task_speed_limit: Option<f64>) -> Mppi3dConfig {
        let max_speed = task_speed_limit
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.min(self.max_speed_mps))
            .unwrap_or(self.max_speed_mps)
            .clamp(0.10, 2.5);
        Mppi3dConfig {
            max_speed_mps: max_speed,
            min_speed_mps: self.min_speed_mps.clamp(0.02, max_speed),
            max_lateral_mps: (0.35 * max_speed).clamp(0.12, 0.35),
            max_accel_mps2: self.max_accel_mps2.clamp(0.25, 4.0),
            max_yaw_rate_rad_s: self.max_yaw_rate_rad_s.clamp(0.20, 2.5),
            max_yaw_accel_rad_s2: self.max_yaw_accel_rad_s2.clamp(0.5, 6.0),
            heading_align_enter_rad: self.heading_align_enter_rad,
            heading_align_exit_rad: self.heading_align_exit_rad,
            acceptance_radius_m: acceptance_radius_m.max(0.05),
            height_tolerance_m: self.goal_height_tolerance_m.max(0.10),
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
                    } else if self.has_authority
                        && now_s < self.lease_deadline_s
                        && ((self.active_source_id == req.source_id
                            && req.source_epoch < self.active_source_epoch)
                            || (self.active_source_id != req.source_id
                                && operator_source_priority(&req.source_id)
                                    <= operator_source_priority(&self.active_source_id)))
                    {
                        reason = format!("authority_held_by:{}", self.active_source_id);
                    } else {
                        let preempted = self.has_authority
                            && now_s < self.lease_deadline_s
                            && self.active_source_id != req.source_id
                            && operator_source_priority(&req.source_id)
                                > operator_source_priority(&self.active_source_id);
                        let ttl_ms = if req.lease_ttl_ms == 0 {
                            1500
                        } else {
                            req.lease_ttl_ms.clamp(100, 60_000)
                        };
                        let session_changed = !self.has_authority
                            || self.active_source_id != req.source_id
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
                enums::OperatorMotionAction::HOLD => {
                    if self.matches_active(&req.source_id, req.source_epoch) {
                        self.holding = true;
                        self.sample_twist = LtNavTwist::default();
                        self.admitted_seq = req.source_sequence;
                        self.authority_reason = "holding".to_owned();
                        accepted = true;
                        reason = "holding".to_owned();
                    } else if !self.has_authority {
                        // Lease already expired and output is zero; acknowledge idempotently.
                        self.admitted_seq = req.source_sequence;
                        accepted = true;
                        reason = "hold_no_motion".to_owned();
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

    fn matches_active(&self, source_id: &str, source_epoch: u64) -> bool {
        self.has_authority
            && self.active_source_id == source_id
            && self.active_source_epoch == source_epoch
    }
}

// ============================================================================
// 3D Local Obstacle Scene & SCAN Safety Gate
// ============================================================================

#[derive(Clone)]
pub struct ScanGridSnapshot {
    pub check_obstacle: bool,
    pub resolution_m: f64,
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    pub min_xyz: [f64; 3],
    pub max_xyz: [f64; 3],
    pub cylinder_offset_m: f64,
    pub cylinder_radius_m: f64,
    pub clearance_below_m: f64,
    pub clearance_above_m: f64,
    pub heading_align_rad: f64,
    pub max_yaw_rate_rad_s: f64,
    pub robot_pos: [f64; 3],
    pub robot_yaw: f64,
    pub no_go_boxes: Vec<LtScanNoGoBox>,
    pub inflated_bits: Arc<Vec<u8>>,
    pub measured_bits: Arc<Vec<u8>>,
}

impl ScanGridSnapshot {
    #[allow(clippy::too_many_arguments)]
    fn make_grid_cfg(
        check_obstacle: bool,
        allow_boundary_departure: bool,
        resolution_m: f64,
        cylinder_offset_m: f64,
        cylinder_radius_m: f64,
        clearance_below_m: f64,
        clearance_above_m: f64,
        heading_align_rad: f64,
        max_yaw_rate_rad_s: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        pred_age: f64,
        pred_horizon: f64,
        size_x: usize,
        size_y: usize,
        size_z: usize,
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
    ) -> LtScanGridConfig {
        LtScanGridConfig {
            valid: 1,
            check_obstacle: u8::from(check_obstacle),
            collision_valid: 1,
            allow_boundary_departure: u8::from(allow_boundary_departure),
            configured_resolution: resolution_m,
            cylinder_offset: cylinder_offset_m,
            cylinder_radius: cylinder_radius_m,
            clearance_below: clearance_below_m,
            clearance_above: clearance_above_m,
            heading_align_threshold_rad: heading_align_rad,
            max_departure_yaw_rate_rad_s: max_yaw_rate_rad_s,
            heading_sweep_padding: 0.0,
            robot_yaw,
            robot_pos,
            prediction_age_s: pred_age,
            prediction_horizon_s: pred_horizon,
            size_x: size_x as i32,
            size_y: size_y as i32,
            size_z: size_z as i32,
            resolution: resolution_m,
            aabb_min: min_xyz,
            aabb_max: max_xyz,
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        }
    }

    pub fn build_grid(&self) -> ScanGrid {
        let scan_cfg = Self::make_grid_cfg(
            self.check_obstacle,
            true,
            self.resolution_m,
            self.cylinder_offset_m,
            self.cylinder_radius_m,
            self.clearance_below_m,
            self.clearance_above_m,
            self.heading_align_rad,
            self.max_yaw_rate_rad_s,
            self.robot_pos,
            self.robot_yaw,
            0.0,
            0.0,
            self.size_x,
            self.size_y,
            self.size_z,
            self.min_xyz,
            self.max_xyz,
        );
        ScanGrid::from_parts(
            &scan_cfg,
            Vec::new(),
            self.no_go_boxes.clone(),
            Vec::new(),
            None,
            None,
        )
    }

    pub fn bitmaps(&self) -> ScanBitmaps<'_> {
        ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        }
    }
}

pub struct ObstacleScene3D {
    local_map: LocalObstacleMap,
    motion_layer: MotionLayer,
    dynamic_cluster_count: usize,
    grid: SceneGridCache,
    initialized: bool,
    pub last_cloud_at_s: f64,
    pub last_cloud_mono_s: Option<f64>,
    pub cloud_count: u64,
    scratch_xyzh: Vec<f32>,
    scratch_static_xyzh: Vec<f32>,
    sensor_offset_x_m: f64,
    sensor_offset_y_m: f64,
    sensor_offset_z_m: f64,
    body_from_lidar: Option<RigidTransform>,
    last_sensor_origin: [f64; 3],
    support_height_m: f64,
    max_ray_range_m: f64,
    prev_dynamic_boxes: Vec<Box3>,
    prev_dynamic_until_s: f64,
    last_ground_z: f64,
    last_robot_xy: [f64; 2],
}

type Box3 = ([f64; 3], [f64; 3]);

// Build AABBs for currently observed confirmed dynamic clusters so moving actors are kept
// in MotionLayer predictions instead of leaving static ghost voxels in LocalObstacleMap.
// Never pass unmatched TTL-coasted tracks or predicted volumes here so stopped actors and
// adjacent static walls cannot be carved out of the static map.
fn collect_dynamic_boxes(motion_layer: &MotionLayer, ground_z: f64) -> (Vec<Box3>, Vec<Box3>) {
    let mut filter_boxes = Vec::new();
    let mut clear_boxes = Vec::new();
    let floor_z = ground_z + 0.10;
    const PAD_M: f64 = 0.18;

    for c in motion_layer.observed_dynamic_clusters() {
        let r = c.radius_xy.max(0.15) + PAD_M;
        let z_lo = (c.min_z - PAD_M).max(floor_z);
        let z_hi = c.max_z + PAD_M;
        if !(c.x.is_finite()
            && c.y.is_finite()
            && r.is_finite()
            && z_lo.is_finite()
            && z_hi.is_finite())
            || z_lo > z_hi
        {
            continue;
        }
        let b = ([c.x - r, c.y - r, z_lo], [c.x + r, c.y + r, z_hi]);
        filter_boxes.push(b);
        clear_boxes.push(b);

        if c.vx.is_finite() && c.vy.is_finite() {
            let speed = c.vx.hypot(c.vy);
            if speed > 0.10 {
                let dt_back = c.age_s.clamp(0.15, 0.60);
                let step = (speed * dt_back).min(0.80);
                let prev_x = c.x - c.vx * (step / speed);
                let prev_y = c.y - c.vy * (step / speed);
                clear_boxes.push((
                    [c.x.min(prev_x) - r, c.y.min(prev_y) - r, z_lo],
                    [c.x.max(prev_x) + r, c.y.max(prev_y) + r, z_hi],
                ));
            }
        }
    }

    (filter_boxes, clear_boxes)
}

fn filter_static_points(xyzh: &[f32], boxes: &[Box3], ground_z: f64, out: &mut Vec<f32>) {
    let floor_z = ground_z + 0.10;
    out.clear();
    out.reserve(xyzh.len());
    for pt in xyzh.chunks_exact(4) {
        let (x, y, z) = (pt[0] as f64, pt[1] as f64, pt[2] as f64);
        let inside = z >= floor_z
            && boxes.iter().any(|(mn, mx)| {
                x >= mn[0] && x <= mx[0] && y >= mn[1] && y <= mx[1] && z >= mn[2] && z <= mx[2]
            });
        if !inside {
            out.extend_from_slice(pt);
        }
    }
}

impl ObstacleScene3D {
    pub fn new(cfg: &NavdConfig) -> Self {
        let res = cfg.obstacle_voxel_size_m.clamp(0.04, 0.20);
        let span_xy = ((11.0 / res).round() as usize).clamp(64, 220);
        let span_z = ((3.0 / res).round() as usize).clamp(32, 60);
        let max_ray_range_m = cfg.live_obstacle_ray_clear_max_range_m.clamp(1.0, 10.0);
        let inflation_radius_m = if cfg.live_obstacle_inflation_radius_m > 0.0 {
            cfg.live_obstacle_inflation_radius_m
                .max(cfg.collision_cylinder_radius_m)
        } else {
            cfg.collision_cylinder_radius_m
        }
        .clamp(0.05, 1.5);
        let lm_cfg = LocalMapConfig {
            resolution_m: res,
            size_x: span_xy,
            size_y: span_xy,
            size_z: span_z,
            max_ray_range_m,
            min_range_m: 0.20,
            inflation_radius_m,
            inflate_z_min_m: -cfg.collision_clearance_above_m.max(0.25),
            inflate_z_max_m: cfg.collision_clearance_below_m.max(0.05),
            roll_slide_m: (res * 2.0).max(0.15),
        };
        let local_map = LocalObstacleMap::new(lm_cfg)
            .unwrap_or_else(|| LocalObstacleMap::new(LocalMapConfig::default()).unwrap());
        let mut motion_cfg = LtMotionLayerConfig::default();
        // Use >= 0.08 m voxels so 5x5x5 BFS (+/-16 cm reach) avoids fragmenting distant sparse
        // pedestrian torsos/legs, and triple ray-clearing budget for dense 20k-pt Mid-360 scans.
        motion_cfg.voxel_size_m = res.clamp(0.08, 0.15);
        motion_cfg.ray_clear_max_range_m = cfg.live_obstacle_ray_clear_max_range_m.clamp(1.0, 6.0);
        motion_cfg.max_clearing_rays = 1536;
        let motion_layer = MotionLayer::new(motion_cfg);
        let grid = SceneGridCache::new(cfg, local_map.meta().bitmap_bytes);
        Self {
            local_map,
            motion_layer,
            dynamic_cluster_count: 0,
            grid,
            initialized: false,
            last_cloud_at_s: 0.0,
            last_cloud_mono_s: None,
            cloud_count: 0,
            scratch_xyzh: Vec::new(),
            scratch_static_xyzh: Vec::new(),
            sensor_offset_x_m: cfg.sensor_offset_x_m,
            sensor_offset_y_m: cfg.sensor_offset_y_m,
            sensor_offset_z_m: cfg.sensor_offset_z_m,
            body_from_lidar: {
                let (sr, cr) = (0.5 * cfg.sensor_roll_rad).sin_cos();
                let (sp, cp) = (0.5 * cfg.sensor_pitch_rad).sin_cos();
                let (sy, cy) = (0.5 * cfg.sensor_yaw_rad).sin_cos();
                let has_rot = cfg.sensor_roll_rad.abs() > 1e-6
                    || cfg.sensor_pitch_rad.abs() > 1e-6
                    || cfg.sensor_yaw_rad.abs() > 1e-6;
                has_rot.then_some(RigidTransform {
                    tx: cfg.sensor_offset_x_m,
                    ty: cfg.sensor_offset_y_m,
                    tz: cfg.sensor_offset_z_m,
                    qx: sr * cp * cy - cr * sp * sy,
                    qy: cr * sp * cy + sr * cp * sy,
                    qz: cr * cp * sy - sr * sp * cy,
                    qw: cr * cp * cy + sr * sp * sy,
                    stamp_s: 0.0,
                })
            },
            last_sensor_origin: [0.0, 0.0, cfg.sensor_offset_z_m],
            support_height_m: cfg
                .octo_options
                .support_height_m
                .max(cfg.collision_clearance_below_m + 0.18),
            max_ray_range_m,
            prev_dynamic_boxes: Vec::new(),
            prev_dynamic_until_s: -10.0,
            last_ground_z: 0.0,
            last_robot_xy: [0.0, 0.0],
        }
    }

    pub fn ensure_initialized(&mut self, robot_pos: [f64; 3]) {
        if !self.initialized {
            self.local_map.update(robot_pos, &[]);
            self.initialized = true;
            self.grid.last_map_gen = u64::MAX;
        }
    }

    pub fn clear(&mut self) {
        self.local_map.clear();
        self.motion_layer.clear();
        self.dynamic_cluster_count = 0;
        self.grid.last_motion_stamp_s = -1.0;
        self.grid.clear_buffers(self.local_map.meta().bitmap_bytes);
        self.last_cloud_at_s = 0.0;
        self.last_cloud_mono_s = None;
        self.cloud_count = 0;
        self.initialized = false;
        self.prev_dynamic_boxes.clear();
        self.prev_dynamic_until_s = -10.0;
        self.last_ground_z = 0.0;
        self.last_robot_xy = [0.0, 0.0];
    }

    pub fn ingest_cloud(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: &msg::PointCloud2,
        now_s: f64,
        mono_s: f64,
    ) {
        self.ingest_cloud_transformed(sensor_origin, cloud, None, None, now_s, mono_s);
    }

    pub fn ingest_cloud_transformed(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: &msg::PointCloud2,
        map_body: Option<&RigidTransform>,
        map_odom: Option<&RigidTransform>,
        now_s: f64,
        mono_s: f64,
    ) {
        let Some((ox, oy, oz)) = cloud_xyz_offsets(cloud) else {
            return;
        };
        let step = cloud.point_step as usize;
        if step < 12 || cloud.data.is_empty() {
            return;
        }
        let (tf, add_sensor_offset): (Option<&RigidTransform>, bool) =
            match cloud.header.frame_id.as_str() {
                "map" | "" => (None, false),
                "odom" => match map_odom {
                    Some(t) => (Some(t), false),
                    None => return,
                },
                "body" | "base_link" | "base" => match map_body {
                    Some(t) => (Some(t), false),
                    None => return,
                },
                "lidar_link" => match map_body {
                    Some(t) => (Some(t), true),
                    None => return,
                },
                _ => return,
            };
        let n_pts = cloud.data.len() / step;
        // Derive floor elevation from base Z minus support height when body pose is known;
        // fallback preserves unit tests passing sensor_origin directly above z = 0.
        let ground_z = map_body
            .map(|t| t.tz - self.support_height_m)
            .unwrap_or(sensor_origin[2] - self.sensor_offset_z_m) as f32;
        let body_from_map = map_body.map(RigidTransform::inverse);
        self.scratch_xyzh.clear();
        self.scratch_xyzh.reserve(n_pts * 4);
        for i in 0..n_pts {
            let base = i * step;
            let x = read_f32_le(&cloud.data, base + ox);
            let y = read_f32_le(&cloud.data, base + oy);
            let z = read_f32_le(&cloud.data, base + oz);
            if x.is_finite() && y.is_finite() && z.is_finite() {
                let (wx, wy, wz) = if let Some(t) = tf {
                    let pt = if add_sensor_offset {
                        if let Some(ref bfl) = self.body_from_lidar {
                            bfl.transform_point([x as f64, y as f64, z as f64])
                        } else {
                            [
                                x as f64 + self.sensor_offset_x_m,
                                y as f64 + self.sensor_offset_y_m,
                                z as f64 + self.sensor_offset_z_m,
                            ]
                        }
                    } else {
                        [x as f64, y as f64, z as f64]
                    };
                    let mp = t.transform_point(pt);
                    (mp[0] as f32, mp[1] as f32, mp[2] as f32)
                } else {
                    (x, y, z)
                };
                if let (Some(t), Some(inv)) = (map_body, body_from_map.as_ref()) {
                    let dx = (wx as f64) - t.tx;
                    let dy = (wy as f64) - t.ty;
                    if dx.abs() <= 0.40 && dy.abs() <= 0.40 {
                        let bp = inv.transform_point([wx as f64, wy as f64, wz as f64]);
                        // Nose-mounted LiDAR rays can graze swinging legs/wheels under the chassis core
                        // beyond min_range_m; keep bounds strictly inside external wall contact (>= 0.42 m).
                        if bp[0].abs() <= 0.28
                            && bp[1].abs() <= 0.20
                            && bp[2] >= -0.40
                            && bp[2] <= 0.12
                        {
                            continue;
                        }
                    }
                }
                self.scratch_xyzh.push(wx);
                self.scratch_xyzh.push(wy);
                self.scratch_xyzh.push(wz);
                self.scratch_xyzh.push((wz - ground_z).max(0.0));
            }
        }
        if self.scratch_xyzh.is_empty() {
            return;
        }
        // Feed the full unfiltered 3D scan into MotionLayer first so confirmed moving
        // obstacles are separated into dynamic predictions before updating the static map
        // (matching the upstream SCAN separation contract in UPSTREAM.md).
        let hdr_stamp = (cloud.header.stamp.sec as f64) + (cloud.header.stamp.nanosec as f64) * 1e-9;
        let mut motion_stamp = if hdr_stamp.is_finite() && hdr_stamp > 0.0 {
            hdr_stamp
        } else {
            mono_s
        };
        if self.grid.last_motion_stamp_s >= 0.0 && motion_stamp <= self.grid.last_motion_stamp_s {
            motion_stamp = self.grid.last_motion_stamp_s + 1e-3;
        }
        self.grid.last_motion_stamp_s = motion_stamp;
        self.last_sensor_origin = sensor_origin;
        let origin = LtSensorOrigin {
            x: sensor_origin[0],
            y: sensor_origin[1],
            z: sensor_origin[2],
            valid: 1,
        };
        self.motion_layer
            .update_from_scan(origin, &self.scratch_xyzh, motion_stamp, None);
        let vol_count = self.motion_layer.prepare_predicted_volumes(motion_stamp);
        self.dynamic_cluster_count = self.motion_layer.dynamic_clusters().len();
        self.grid.predictions.clear();
        if vol_count > 0 {
            self.grid.predictions.reserve(vol_count);
            for v in self.motion_layer.predicted_volumes() {
                self.grid.predictions.push(LtScanPrediction {
                    start_x: v.start[0],
                    start_y: v.start[1],
                    end_x: v.end[0],
                    end_y: v.end[1],
                    radius: v.radius + self.grid.cylinder_radius_m,
                    min_z: v.min_z - self.grid.clearance_above_m,
                    max_z: v.max_z + self.grid.clearance_below_m,
                });
            }
        }
        // Account for LIO/Zenoh pipeline latency between scan acquisition stamp and navd receipt.
        let pipeline_age = if hdr_stamp.is_finite()
            && hdr_stamp > 0.0
            && now_s.is_finite()
            && now_s > hdr_stamp
        {
            (now_s - hdr_stamp).clamp(0.0, 0.35)
        } else {
            0.0
        };
        self.grid.last_prediction_mono_s = mono_s - pipeline_age;

        // Clear vacated and current dynamic footprints before updating static occupancy;
        // retain prior dynamic boxes briefly so stopping/exiting actors do not freeze
        // into static ghost trails (any live stationary points immediately re-occupy).
        self.last_ground_z = ground_z as f64;
        self.last_robot_xy = map_body
            .map(|t| [t.tx, t.ty])
            .unwrap_or([sensor_origin[0], sensor_origin[1]]);
        let (filter_boxes, clear_boxes) = collect_dynamic_boxes(&self.motion_layer, ground_z as f64);
        if mono_s <= self.prev_dynamic_until_s {
            for &(bmin, bmax) in &self.prev_dynamic_boxes {
                let _ = self.local_map.clear_occupied_box(bmin, bmax);
            }
        } else if !self.prev_dynamic_boxes.is_empty() {
            self.prev_dynamic_boxes.clear();
        }
        if clear_boxes.is_empty() {
            self.local_map.update(sensor_origin, &self.scratch_xyzh);
        } else {
            for &(bmin, bmax) in &clear_boxes {
                let _ = self.local_map.clear_occupied_box(bmin, bmax);
            }
            self.prev_dynamic_boxes = clear_boxes;
            self.prev_dynamic_until_s = mono_s + 0.60;
            filter_static_points(
                &self.scratch_xyzh,
                &filter_boxes,
                ground_z as f64,
                &mut self.scratch_static_xyzh,
            );
            self.local_map.update(sensor_origin, &self.scratch_static_xyzh);
        }
        if self.cloud_count % 2 == 0 {
            let _ = self.local_map.prune_ray_adjacent_ghosts(
                10,
                ground_z as f64 + 0.14,
                self.max_ray_range_m,
                sensor_origin,
            );
        }

        self.initialized = true;
        self.last_cloud_at_s = now_s;
        self.last_cloud_mono_s = Some(mono_s);
        self.cloud_count += 1;
    }

    pub fn extract_observed_clear_columns(
        &self,
        sensor_origin: [f64; 3],
        ground_z: f64,
    ) -> Vec<ObservedClearColumn> {
        let body_height = (self.support_height_m + self.grid.clearance_above_m).max(0.55);
        self.local_map
            .extract_observed_clear_columns(
                0.20,
                sensor_origin,
                self.max_ray_range_m.min(5.0),
                ground_z,
                body_height,
            )
            .into_iter()
            .map(|c| ObservedClearColumn {
                x: c[0],
                y: c[1],
                floor_z: c[2],
                clear_min_z: c[3],
                clear_max_z: c[4],
            })
            .collect()
    }

    pub fn live_obstacle_columns(&self) -> Vec<[f64; 4]> {
        if !self.initialized || self.cloud_count == 0 {
            return Vec::new();
        }
        let body_height = (self.support_height_m + self.grid.clearance_above_m).max(0.55);
        self.local_map.extract_live_obstacle_columns(
            0.20,
            self.last_sensor_origin,
            self.max_ray_range_m.min(5.0),
            self.last_ground_z,
            body_height,
        )
    }

    pub fn dynamic_cluster_count(&self) -> usize {
        self.dynamic_cluster_count
    }

    pub fn predicted_volume_count(&self) -> usize {
        self.grid.predictions.len()
    }

    #[allow(clippy::too_many_arguments)]
    pub fn plan_scan_spline(
        &mut self,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        max_vel: f64,
        max_acc: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> ScanPlanOutcome {
        self.ensure_initialized(pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.plan_scan_spline(
            meta,
            Some(pack),
            planner,
            pos,
            yaw,
            measured_body_vel,
            reference_path,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acceptance_radius_m,
            height_tolerance_m,
            max_vel,
            max_acc,
            now_s,
            geofence,
        )
    }

    pub fn snapshot_scan_grid(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        now_s: f64,
    ) -> ScanGridSnapshot {
        self.ensure_initialized(pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid
            .snapshot_scan_grid(meta, Some(pack), pos, yaw, geofence, now_s)
    }

    pub fn check_scan_spline_collision(
        &mut self,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> Option<f64> {
        self.ensure_initialized(pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid
            .check_scan_spline_collision(meta, Some(pack), planner, pos, yaw, now_s, geofence)
    }

    pub fn occupied_cells(&self) -> usize {
        self.local_map.meta().occupied_cells
    }

    /// Sample up to `max_points` occupied 3D voxel centers nearest `sensor_origin` for status/video debug.
    pub fn sample_debug_obstacle_points(
        &self,
        sensor_origin: [f64; 3],
        max_points: usize,
    ) -> Vec<[f32; 4]> {
        if max_points == 0 {
            return Vec::new();
        }
        let ground_z = (sensor_origin[2] - self.sensor_offset_z_m) as f32;
        let ox = sensor_origin[0] as f32;
        let oy = sensor_origin[1] as f32;
        let mut pts: Vec<([f32; 4], f32)> = Vec::with_capacity(self.local_map.hit_bounds_count());
        self.local_map.for_each_hit_bounds(|b| {
            let cx = 0.5 * (b[0] + b[3]);
            let cy = 0.5 * (b[1] + b[4]);
            let cz = 0.5 * (b[2] + b[5]);
            if cx.is_finite() && cy.is_finite() && cz.is_finite() {
                let dx = cx - ox;
                let dy = cy - oy;
                pts.push(([cx, cy, cz, (cz - ground_z).max(0.0)], dx * dx + dy * dy));
            }
        });
        if pts.len() > max_points {
            pts.select_nth_unstable_by(max_points, |a, b| a.1.total_cmp(&b.1));
            pts.truncate(max_points);
        }
        pts.into_iter().map(|(p, _)| p).collect()
    }

    pub fn generation(&self) -> u64 {
        self.local_map.meta().generation
    }

    pub fn voxel_resolution(&self) -> f64 {
        self.local_map.meta().resolution_m
    }

    pub fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.with_grid_view(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            false,
            0.0,
            f,
        )
    }

    pub fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.with_grid_view(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            true,
            mono_s,
            f,
        )
    }

    /// Return whether the upcoming polyline span (within `lookahead_m`) collides in live 3D voxels.
    pub fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.path_segment_blocked(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            false,
            0.0,
        )
    }

    pub fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.path_segment_blocked(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            true,
            mono_s,
        )
    }

    /// Compute a 3D collision-free local detour via `DynAStar` over the live `ScanGridView`.
    pub fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.plan_local_detour(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            target,
            geofence,
            false,
            0.0,
        )
    }

    pub fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.plan_local_detour(
            meta,
            Some(pack),
            robot_pos,
            robot_yaw,
            target,
            geofence,
            true,
            mono_s,
        )
    }

    pub fn evaluate_safety(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        self.ensure_initialized(input.pose_pos);
        let meta = self.local_map.meta();
        let pack = LocalMapPackSource {
            local_map: &mut self.local_map,
            cloud_count: self.cloud_count,
            ground_z: self.last_ground_z,
            robot_xy: self.last_robot_xy,
        };
        self.grid.evaluate_safety(
            meta,
            Some(pack),
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
        )
    }
}

fn cloud_xyz_offsets(cloud: &msg::PointCloud2) -> Option<(usize, usize, usize)> {
    let mut ox = None;
    let mut oy = None;
    let mut oz = None;
    for f in &cloud.fields {
        match f.name.as_str() {
            "x" => ox = Some(f.offset as usize),
            "y" => oy = Some(f.offset as usize),
            "z" => oz = Some(f.offset as usize),
            _ => {}
        }
    }
    Some((ox?, oy?, oz?))
}

#[inline]
fn read_f32_le(data: &[u8], off: usize) -> f32 {
    if off + 4 > data.len() {
        return f32::NAN;
    }
    f32::from_le_bytes([data[off], data[off + 1], data[off + 2], data[off + 3]])
}

// ============================================================================
// Async 3D MLS Global Planner Worker
// ============================================================================

pub enum PlanWorkerJob {
    Prewarm {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        options: LtMlsPlannerConfig,
    },
    ClearObserved {
        map_id: String,
        content_epoch: i64,
        columns: Vec<ObservedClearColumn>,
    },
    PlanGoal {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        goal: LtMlsPose,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        temporary_overlay: TemporaryOverlay,
        live_obstacles: Vec<[f64; 4]>,
        cancel: Arc<AtomicBool>,
    },
    PlanQuery {
        request_id: String,
        map_path: PathBuf,
        identity: MlsMapIdentity,
        start: LtMlsPose,
        goal: LtMlsPose,
        options: LtMlsPlannerConfig,
        no_go: Vec<LtMlsMetricRegion>,
        live_obstacles: Vec<[f64; 4]>,
    },
    Shutdown,
}

pub enum PlanWorkerReply {
    Prewarmed {
        request_id: String,
        ok: bool,
        reason: String,
    },
    GoalPlanned {
        goal_epoch: u64,
        task_id: String,
        request_id: String,
        result: Result<MlsPlanResult, String>,
    },
    QueryPlanned {
        request_id: String,
        start: [f64; 3],
        goal: [f64; 3],
        result: Result<MlsPlanResult, String>,
    },
}

pub struct GlobalPlanWorker {
    tx: Sender<PlanWorkerJob>,
    rx: Receiver<PlanWorkerReply>,
    join: Option<JoinHandle<()>>,
}

impl GlobalPlanWorker {
    pub fn spawn(cache_dir: Option<PathBuf>) -> Self {
        let (job_tx, job_rx) = mpsc::channel::<PlanWorkerJob>();
        let (rep_tx, rep_rx) = mpsc::channel::<PlanWorkerReply>();
        let join = thread::spawn(move || {
            let fixed_cache_dir = cache_dir.clone();
            let session = PlannerSession::new(cache_dir);
            let sync_cache_dir = |map_path: &Path| {
                if fixed_cache_dir.is_none() {
                    session.set_cache_dir(map_path.parent().map(|p| p.join(".nav")));
                }
            };
            while let Ok(job) = job_rx.recv() {
                match job {
                    PlanWorkerJob::Prewarm {
                        request_id,
                        map_path,
                        identity,
                        options,
                    } => {
                        sync_cache_dir(&map_path);
                        let res = session.prepare(&map_path, &identity, &options, || false);
                        let (ok, reason) = match res {
                            Ok(true) => (true, "prewarmed".to_owned()),
                            Ok(false) => (false, "cancelled".to_owned()),
                            Err(e) => (false, e.0),
                        };
                        let _ = rep_tx.send(PlanWorkerReply::Prewarmed {
                            request_id,
                            ok,
                            reason,
                        });
                    }
                    PlanWorkerJob::ClearObserved {
                        map_id,
                        content_epoch,
                        columns,
                    } => {
                        let _ = session.clear_observed(&map_id, content_epoch, &columns);
                    }
                    PlanWorkerJob::PlanGoal {
                        goal_epoch,
                        task_id,
                        request_id,
                        map_path,
                        identity,
                        start,
                        goal,
                        options,
                        no_go,
                        mut temporary_overlay,
                        live_obstacles,
                        cancel,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || {
                            cancel.load(AtomicOrdering::Relaxed)
                        });
                        if !live_obstacles.is_empty() {
                            let room = MAX_TEMPORARY_BLOCKED_REGIONS
                                .saturating_sub(temporary_overlay.blocked_regions.len())
                                .min(48);
                            let live_regions = session.filter_live_obstacles_to_regions(
                                &identity.map_id,
                                identity.content_epoch,
                                start.point,
                                &options,
                                &live_obstacles,
                                room,
                            );
                            if !live_regions.is_empty() {
                                temporary_overlay.blocked_regions.extend(live_regions);
                                temporary_overlay.revision = temporary_overlay.revision.max(1);
                                temporary_overlay.frame_epoch =
                                    temporary_overlay.frame_epoch.max(1);
                                temporary_overlay.obstacle_generation =
                                    temporary_overlay.obstacle_generation.max(1);
                            }
                        }
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay,
                        };
                        let result = session
                            .run(&map_path, &identity, &req, &no_go, || {
                                cancel.load(AtomicOrdering::Relaxed)
                            })
                            .map_err(|e| e.0);
                        let _ = rep_tx.send(PlanWorkerReply::GoalPlanned {
                            goal_epoch,
                            task_id,
                            request_id,
                            result,
                        });
                    }
                    PlanWorkerJob::PlanQuery {
                        request_id,
                        map_path,
                        identity,
                        start,
                        goal,
                        options,
                        no_go,
                        live_obstacles,
                    } => {
                        sync_cache_dir(&map_path);
                        let _ = session.prepare(&map_path, &identity, &options, || false);
                        let mut temporary_overlay = TemporaryOverlay::default();
                        if !live_obstacles.is_empty() {
                            let live_regions = session.filter_live_obstacles_to_regions(
                                &identity.map_id,
                                identity.content_epoch,
                                start.point,
                                &options,
                                &live_obstacles,
                                48,
                            );
                            if !live_regions.is_empty() {
                                temporary_overlay.blocked_regions = live_regions;
                                temporary_overlay.revision = 1;
                                temporary_overlay.frame_epoch = 1;
                                temporary_overlay.obstacle_generation = 1;
                            }
                        }
                        let req = MlsPlanRequest {
                            start,
                            goal,
                            options,
                            temporary_overlay,
                        };
                        let result = session
                            .run(&map_path, &identity, &req, &no_go, || false)
                            .map_err(|e| e.0);
                        let _ = rep_tx.send(PlanWorkerReply::QueryPlanned {
                            request_id,
                            start: [start.point.x, start.point.y, start.point.z],
                            goal: [goal.point.x, goal.point.y, goal.point.z],
                            result,
                        });
                    }
                    PlanWorkerJob::Shutdown => break,
                }
            }
        });
        Self {
            tx: job_tx,
            rx: rep_rx,
            join: Some(join),
        }
    }

    pub fn submit(&self, job: PlanWorkerJob) -> Result<(), String> {
        self.tx
            .send(job)
            .map_err(|_| "planner worker disconnected".to_owned())
    }

    pub fn try_recv(&self) -> Option<PlanWorkerReply> {
        self.rx.try_recv().ok()
    }
}

impl Drop for GlobalPlanWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(PlanWorkerJob::Shutdown);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

// ============================================================================
// Shared Grid Query Cache, Scene Trait & Async Live Obstacle Worker
// ============================================================================

pub trait NavScene {
    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R;

    fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R;

    fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool;

    #[allow(clippy::too_many_arguments)]
    fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool;

    fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>>;

    fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>>;
}

impl NavScene for ObstacleScene3D {
    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_grid_view(self, robot_pos, robot_yaw, geofence, allow_boundary_departure, f)
    }

    fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_predicted_grid_view(
            self,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            mono_s,
            f,
        )
    }

    fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        Self::path_segment_blocked(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
        )
    }

    fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        Self::path_segment_blocked_at(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            mono_s,
        )
    }

    fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour(self, robot_pos, robot_yaw, target, geofence)
    }

    fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour_at(self, robot_pos, robot_yaw, target, geofence, mono_s)
    }
}

pub(crate) struct LocalMapPackSource<'a> {
    pub(crate) local_map: &'a mut LocalObstacleMap,
    pub(crate) cloud_count: u64,
    pub(crate) ground_z: f64,
    pub(crate) robot_xy: [f64; 2],
}

fn pack_local_map_with_negatives(
    local_map: &mut LocalObstacleMap,
    cloud_count: u64,
    ground_z: f64,
    robot_xy: [f64; 2],
    inf: &mut [u8],
    meas: &mut [u8],
) {
    local_map.pack_inflated(inf);
    local_map.pack_measured(meas);
    if cloud_count > 0 {
        let _ = local_map.overlay_negative_obstacles_live(ground_z, robot_xy, inf, meas);
    }
}

pub(crate) struct SceneGridCache {
    pub(crate) check_obstacle: bool,
    pub(crate) cylinder_radius_m: f64,
    pub(crate) cylinder_offset_m: f64,
    pub(crate) clearance_below_m: f64,
    pub(crate) clearance_above_m: f64,
    pub(crate) heading_align_rad: f64,
    pub(crate) max_yaw_rate_rad_s: f64,
    pub(crate) inflated_bits: Arc<Vec<u8>>,
    pub(crate) measured_bits: Arc<Vec<u8>>,
    pub(crate) predictions: Vec<LtScanPrediction>,
    pub(crate) last_motion_stamp_s: f64,
    pub(crate) last_prediction_mono_s: f64,
    pub(crate) cached_grid: Option<ScanGrid>,
    pub(crate) dyn_astar: DynAStar,
    pub(crate) last_map_gen: u64,
    pub(crate) last_geofence_rev: u64,
}

impl SceneGridCache {
    pub(crate) fn new(cfg: &NavdConfig, init_bitmap_bytes: usize) -> Self {
        let res = cfg.obstacle_voxel_size_m.clamp(0.04, 0.20);
        let mut dyn_astar = DynAStar::new();
        dyn_astar.init_pool(search_pool_size(res));
        Self {
            check_obstacle: cfg.check_obstacle,
            cylinder_radius_m: cfg.collision_cylinder_radius_m,
            cylinder_offset_m: cfg.collision_cylinder_offset_m,
            clearance_below_m: cfg.collision_clearance_below_m,
            clearance_above_m: cfg.collision_clearance_above_m,
            heading_align_rad: cfg.heading_align_enter_rad,
            max_yaw_rate_rad_s: cfg.max_yaw_rate_rad_s,
            inflated_bits: Arc::new(vec![0u8; init_bitmap_bytes]),
            measured_bits: Arc::new(vec![0u8; init_bitmap_bytes]),
            predictions: Vec::new(),
            last_motion_stamp_s: -1.0,
            last_prediction_mono_s: -10.0,
            cached_grid: None,
            dyn_astar,
            last_map_gen: u64::MAX,
            last_geofence_rev: u64::MAX,
        }
    }

    pub(crate) fn clear_buffers(&mut self, bitmap_bytes: usize) {
        self.predictions.clear();
        self.last_prediction_mono_s = -10.0;
        let inf = Arc::make_mut(&mut self.inflated_bits);
        inf.clear();
        inf.resize(bitmap_bytes, 0);
        let meas = Arc::make_mut(&mut self.measured_bits);
        meas.clear();
        meas.resize(bitmap_bytes, 0);
        self.cached_grid = None;
        self.last_map_gen = u64::MAX;
        self.last_geofence_rev = u64::MAX;
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn refresh_grid(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        mono_s: f64,
    ) {
        let gf_rev = geofence.revision();
        let pred_age = if include_predictions && !self.predictions.is_empty() {
            (mono_s - self.last_prediction_mono_s).max(0.0)
        } else {
            0.0
        };
        let pred_horizon = if include_predictions
            && !self.predictions.is_empty()
            && pred_age <= DYNAMIC_PREDICTION_HORIZON_S
        {
            DYNAMIC_PREDICTION_HORIZON_S
        } else {
            0.0
        };
        let active_preds: &[LtScanPrediction] = if pred_horizon > 0.0 {
            &self.predictions
        } else {
            &[]
        };

        if self.cached_grid.is_some()
            && self.last_map_gen == meta.generation
            && self.last_geofence_rev == gf_rev
        {
            if let Some(grid) = self.cached_grid.as_mut() {
                grid.update_dynamic_state(
                    robot_pos,
                    robot_yaw,
                    allow_boundary_departure,
                    pred_age,
                    pred_horizon,
                    active_preds,
                );
            }
            return;
        }

        if let Some(src) = pack_source {
            let inf = Arc::make_mut(&mut self.inflated_bits);
            let meas = Arc::make_mut(&mut self.measured_bits);
            inf.resize(meta.bitmap_bytes, 0);
            meas.resize(meta.bitmap_bytes, 0);
            pack_local_map_with_negatives(
                src.local_map,
                src.cloud_count,
                src.ground_z,
                src.robot_xy,
                inf,
                meas,
            );
        }

        let scan_cfg = ScanGridSnapshot::make_grid_cfg(
            self.check_obstacle,
            allow_boundary_departure,
            meta.resolution_m,
            self.cylinder_offset_m,
            self.cylinder_radius_m,
            self.clearance_below_m,
            self.clearance_above_m,
            self.heading_align_rad,
            self.max_yaw_rate_rad_s,
            robot_pos,
            robot_yaw,
            pred_age,
            pred_horizon,
            meta.size_x,
            meta.size_y,
            meta.size_z,
            meta.min_xyz,
            meta.max_xyz,
        );
        let grid = ScanGrid::from_parts(
            &scan_cfg,
            Vec::new(),
            geofence.scan_no_go_boxes(),
            active_preds.to_vec(),
            None,
            None,
        );
        self.cached_grid = Some(grid);
        self.last_map_gen = meta.generation;
        self.last_geofence_rev = gf_rev;
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn with_grid_view<R>(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        include_predictions: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.refresh_grid(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            include_predictions,
            mono_s,
        );
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let view = self.cached_grid.as_ref().map(|g| g.view(bits));
        f(view)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn path_segment_blocked(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
    ) -> bool {
        if !self.check_obstacle || waypoints.is_empty() || cursor >= waypoints.len() {
            return false;
        }
        self.with_grid_view(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            false,
            include_predictions,
            mono_s,
            |view| {
                let Some(g) = view else {
                    return false;
                };
                let mut prev = robot_pos;
                let mut accum = 0.0;
                for &wp in &waypoints[cursor..] {
                    let seg = (wp[0] - prev[0]).hypot(wp[1] - prev[1]);
                    if seg > 1e-4 {
                        let yaw = (wp[1] - prev[1]).atan2(wp[0] - prev[0]);
                        let end = if accum + seg > lookahead_m {
                            let frac = ((lookahead_m - accum) / seg).clamp(0.0, 1.0);
                            [
                                prev[0] + frac * (wp[0] - prev[0]),
                                prev[1] + frac * (wp[1] - prev[1]),
                                prev[2] + frac * (wp[2] - prev[2]),
                            ]
                        } else {
                            wp
                        };
                        if g.inflate_occupancy_segment(prev, yaw, end, yaw) != 0
                            || (include_predictions
                                && g.prediction_intersects(prev, yaw, end, yaw))
                        {
                            return true;
                        }
                        accum += seg;
                        if accum >= lookahead_m {
                            break;
                        }
                    }
                    prev = wp;
                }
                false
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_local_detour(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        include_predictions: bool,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        let dist = (target[0] - robot_pos[0]).hypot(target[1] - robot_pos[1]);
        if !dist.is_finite() || dist < 0.25 {
            return None;
        }
        self.refresh_grid(
            meta,
            pack_source,
            robot_pos,
            robot_yaw,
            geofence,
            true,
            include_predictions,
            mono_s,
        );
        let step_size = (meta.resolution_m * 2.0).max(0.10);
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let grid_ref = self.cached_grid.as_ref()?;
        let view = grid_ref.view(bits);
        let status = if include_predictions {
            self.dyn_astar.search_fn(
                step_size,
                robot_pos,
                target,
                |p, yaw| {
                    let occ = view.cylinder_occupancy(p, yaw);
                    if occ != 0 {
                        occ
                    } else if view.prediction_intersects(p, yaw, p, yaw) {
                        1
                    } else {
                        0
                    }
                },
                None,
            )
        } else {
            self.dyn_astar
                .search_with_grid(step_size, robot_pos, target, view, None)
        };
        if status != LT_SCAN_ASTAR_SUCCESS {
            return None;
        }
        let raw = self.dyn_astar.path();
        if raw.len() < 2 {
            return None;
        }
        let mut out = Vec::with_capacity(raw.len().min(64));
        out.push(robot_pos);
        let mut last = robot_pos;
        for &pt in raw.iter().skip(1) {
            if (pt[0] - last[0]).hypot(pt[1] - last[1]) >= 0.25 {
                out.push(pt);
                last = pt;
            }
        }
        if out
            .last()
            .is_none_or(|p| (p[0] - target[0]).hypot(p[1] - target[1]) > 0.08)
        {
            out.push(target);
        }
        Some(out)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn plan_scan_spline(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        max_vel: f64,
        max_acc: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> ScanPlanOutcome {
        self.refresh_grid(meta, pack_source, pos, yaw, geofence, true, false, now_s);
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let Some(grid_ref) = self.cached_grid.as_ref() else {
            return ScanPlanOutcome::Blocked("grid_unavailable");
        };
        let view = grid_ref.view(bits);
        planner.plan_segment(
            pos,
            yaw,
            measured_body_vel,
            reference_path,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acceptance_radius_m,
            height_tolerance_m,
            max_vel,
            max_acc,
            now_s,
            &view,
            &mut self.dyn_astar,
        )
    }

    pub(crate) fn snapshot_scan_grid(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        now_s: f64,
    ) -> ScanGridSnapshot {
        self.refresh_grid(meta, pack_source, pos, yaw, geofence, true, false, now_s);
        ScanGridSnapshot {
            check_obstacle: self.check_obstacle,
            resolution_m: meta.resolution_m,
            size_x: meta.size_x,
            size_y: meta.size_y,
            size_z: meta.size_z,
            min_xyz: meta.min_xyz,
            max_xyz: meta.max_xyz,
            cylinder_offset_m: self.cylinder_offset_m,
            cylinder_radius_m: self.cylinder_radius_m,
            clearance_below_m: self.clearance_below_m,
            clearance_above_m: self.clearance_above_m,
            heading_align_rad: self.heading_align_rad,
            max_yaw_rate_rad_s: self.max_yaw_rate_rad_s,
            robot_pos: pos,
            robot_yaw: yaw,
            no_go_boxes: geofence.scan_no_go_boxes(),
            inflated_bits: Arc::clone(&self.inflated_bits),
            measured_bits: Arc::clone(&self.measured_bits),
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn check_scan_spline_collision(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> Option<f64> {
        if !self.check_obstacle || !planner.has_trajectory() {
            return None;
        }
        self.refresh_grid(meta, pack_source, pos, yaw, geofence, true, false, now_s);
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let grid_ref = self.cached_grid.as_ref()?;
        planner.check_active_collision(&grid_ref.view(bits), pos, yaw, now_s)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn evaluate_safety(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        self.evaluate_safety_pitched(
            meta,
            pack_source,
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
            0.0,
            0.0,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn evaluate_safety_pitched(
        &mut self,
        meta: LocalMapMeta,
        pack_source: Option<LocalMapPackSource<'_>>,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> LtNavCmdSafetyDecision {
        // Dynamic obstacle predictions belong to final braking/safety evaluation (scan/README.md).
        self.refresh_grid(
            meta,
            pack_source,
            input.pose_pos,
            input.pose_yaw,
            geofence,
            input.recovery_escaping != 0,
            true,
            mono_s,
        );
        let bits = ScanBitmaps {
            inflated: self.inflated_bits.as_slice(),
            measured: self.measured_bits.as_slice(),
        };
        let view = self.cached_grid.as_ref().map(|g| g.view(bits));
        let mut decision = evaluate_final_safety_with_grid_pitched(
            input,
            view.as_ref(),
            pose_pitch,
            support_height_m,
        );

        // In autonomy mode, also apply 3D SCAN braking against live obstacles / geofences,
        // including measured-velocity braking momentum when moving toward an obstacle.
        if enforce_autonomy_braking
            && decision.stopped == 0
            && input.has_pose != 0
            && (self.check_obstacle || geofence.has_enabled_zones())
        {
            if let Some(g) = view.as_ref() {
                let tick_dt = if input.params.tick_hz > 0.0 {
                    1.0 / input.params.tick_hz
                } else {
                    0.05
                };
                let reaction = if !self.predictions.is_empty() {
                    input.params.teleop_cmd_max_age_s.max(tick_dt)
                } else {
                    (2.0 * tick_dt).max(0.20)
                };
                let decel = input
                    .params
                    .smoother_x_decel
                    .min(input.params.smoother_y_decel)
                    .max(0.5);
                let yaw_decel = input.yaw_decel.max(1.0);
                let measured_blocked = input.measured_velocity_valid != 0
                    && (linear_speed(input.measured) > 1e-3 || input.measured.wz.abs() > 1e-3)
                    && g.braking_occupancy_pitched(
                        input.pose_pos,
                        input.pose_yaw,
                        pose_pitch,
                        support_height_m,
                        input.measured.vx,
                        input.measured.vy,
                        input.measured.wz,
                        reaction,
                        decel,
                        yaw_decel,
                    ) != 0;
                if measured_blocked {
                    apply_braking_scale(&mut decision, true, 0.0);
                } else if linear_speed(decision.cmd) > 1e-6 || decision.cmd.wz.abs() > 1e-6 {
                    let scale = g.braking_scale_pitched(
                        input.pose_pos,
                        input.pose_yaw,
                        pose_pitch,
                        support_height_m,
                        decision.cmd.vx,
                        decision.cmd.vy,
                        decision.cmd.wz,
                        reaction,
                        decel,
                        yaw_decel,
                    );
                    if scale < 1.0 {
                        let cmd_linear = linear_speed(decision.cmd);
                        if cmd_linear <= 1e-6 {
                            apply_braking_scale(&mut decision, false, scale);
                        } else {
                            let min_lin = input.base_safety.min_motion_speed_mps.max(0.03);
                            let scaled_linear = cmd_linear * scale;
                            if scale <= 0.0 || scaled_linear < min_lin {
                                if decision.cmd.wz.abs() > 0.05 {
                                    let turn_scale = g.braking_scale_pitched(
                                        input.pose_pos,
                                        input.pose_yaw,
                                        pose_pitch,
                                        support_height_m,
                                        0.0,
                                        0.0,
                                        decision.cmd.wz,
                                        reaction,
                                        decel,
                                        yaw_decel,
                                    );
                                    if turn_scale > 0.0 {
                                        decision.cmd.vx = 0.0;
                                        decision.cmd.vy = 0.0;
                                        decision.cmd.wz *= turn_scale;
                                        decision.stopped = 0;
                                        decision.slowed = 1;
                                        decision.limited = 1;
                                        decision.reason_code = LT_SAFETY_REASON_CMD_LIMITED;
                                    } else {
                                        apply_braking_scale(&mut decision, false, 0.0);
                                    }
                                } else {
                                    apply_braking_scale(&mut decision, false, 0.0);
                                }
                            } else {
                                apply_braking_scale(&mut decision, false, scale);
                            }
                        }
                    }
                }
            }
        }
        decision
    }
}

struct CloudIngestJob {
    sensor_origin: [f64; 3],
    cloud: msg::PointCloud2,
    map_body: Option<RigidTransform>,
    map_odom: Option<RigidTransform>,
    now_s: f64,
    mono_s: f64,
    skip_negative_obstacles: bool,
}

struct SyncPlanColumnsRequest {
    sensor_origin: [f64; 3],
    ground_z: f64,
    want_clear: bool,
    want_live: bool,
    reply: SyncSender<(Vec<[f64; 4]>, Vec<ObservedClearColumn>)>,
}

struct SceneWorkerInput {
    shutdown: bool,
    clear_epoch: u64,
    init_pos: Option<[f64; 3]>,
    latest_cloud: Option<CloudIngestJob>,
    want_clear_columns: bool,
    clear_sensor_origin: [f64; 3],
    clear_ground_z: f64,
    sync_plan_req: Option<SyncPlanColumnsRequest>,
}

struct LiveSceneSnapshot {
    reset_epoch: u64,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    predictions: Vec<LtScanPrediction>,
    last_prediction_mono_s: f64,
    inflated_bits: Arc<Vec<u8>>,
    measured_bits: Arc<Vec<u8>>,
    debug_points: Vec<[f32; 4]>,
}

struct SceneWorkerOutput {
    latest_snap: Option<LiveSceneSnapshot>,
    pending_clear_cols: Option<(u64, Vec<ObservedClearColumn>)>,
    recycle_bins: Vec<Vec<u8>>,
}

/// Asynchronous wrapper around `ObstacleScene3D` that keeps 3D LiDAR ingestion,
/// `MotionLayer` clustering, and bitmap packing off the 100 Hz control loop.
pub struct AsyncObstacleScene {
    input: Arc<(Mutex<SceneWorkerInput>, Condvar)>,
    output: Arc<Mutex<SceneWorkerOutput>>,
    join: Option<JoinHandle<()>>,
    reset_epoch: u64,
    snapshot_gen: u64,
    initialized: bool,
    meta: LocalMapMeta,
    cloud_count: u64,
    last_cloud_mono_s: Option<f64>,
    dynamic_cluster_count: usize,
    live_obstacle_cols: Vec<[f64; 4]>,
    pending_clear_cols: Vec<ObservedClearColumn>,
    debug_points: Vec<[f32; 4]>,
    grid: SceneGridCache,
}

impl AsyncObstacleScene {
    pub fn new(cfg: &NavdConfig) -> Self {
        let mut worker_scene = ObstacleScene3D::new(cfg);
        let init_meta = worker_scene.local_map.meta();
        let debug_points_limit = cfg.local_map_debug_points;
        let input = Arc::new((
            Mutex::new(SceneWorkerInput {
                shutdown: false,
                clear_epoch: 0,
                init_pos: None,
                latest_cloud: None,
                want_clear_columns: false,
                clear_sensor_origin: [0.0, 0.0, cfg.sensor_offset_z_m],
                clear_ground_z: 0.0,
                sync_plan_req: None,
            }),
            Condvar::new(),
        ));
        let output = Arc::new(Mutex::new(SceneWorkerOutput {
            latest_snap: None,
            pending_clear_cols: None,
            recycle_bins: Vec::with_capacity(4),
        }));
        let input_bg = Arc::clone(&input);
        let output_bg = Arc::clone(&output);

        let join = thread::spawn(move || {
            let mut worker_clear_epoch = 0u64;
            loop {
                let (clear_ep, init_pos, cloud_job, want_clear, clear_origin, clear_ground_z, sync_req) = {
                    let (lock, cvar) = &*input_bg;
                    let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
                    while !slot.shutdown
                        && slot.clear_epoch == worker_clear_epoch
                        && slot.init_pos.is_none()
                        && slot.latest_cloud.is_none()
                        && !slot.want_clear_columns
                        && slot.sync_plan_req.is_none()
                    {
                        slot = cvar.wait(slot).unwrap_or_else(|e| e.into_inner());
                    }
                    if slot.shutdown {
                        break;
                    }
                    let ce = slot.clear_epoch;
                    let ip = slot.init_pos.take();
                    let cj = slot.latest_cloud.take();
                    let wc = slot.want_clear_columns;
                    slot.want_clear_columns = false;
                    let co = slot.clear_sensor_origin;
                    let cg = slot.clear_ground_z;
                    let sr = slot.sync_plan_req.take();
                    (ce, ip, cj, wc, co, cg, sr)
                };

                if clear_ep > worker_clear_epoch {
                    worker_scene.clear();
                    worker_clear_epoch = clear_ep;
                }
                if let Some(pos) = init_pos {
                    worker_scene.ensure_initialized(pos);
                }
                let cloud_updated = cloud_job.is_some();
                let mut skip_neg = false;
                if let Some(job) = cloud_job {
                    skip_neg = job.skip_negative_obstacles;
                    worker_scene.ingest_cloud_transformed(
                        job.sensor_origin,
                        &job.cloud,
                        job.map_body.as_ref(),
                        job.map_odom.as_ref(),
                        job.now_s,
                        job.mono_s,
                    );
                }

                let snap = if cloud_updated || init_pos.is_some() {
                    let meta = worker_scene.local_map.meta();
                    let (mut inf, mut meas) = {
                        let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                        let mut take_buf = || {
                            let mut v = out.recycle_bins.pop().unwrap_or_default();
                            v.resize(meta.bitmap_bytes, 0);
                            v
                        };
                        (take_buf(), take_buf())
                    };
                    pack_local_map_with_negatives(
                        &mut worker_scene.local_map,
                        if skip_neg { 0 } else { worker_scene.cloud_count },
                        worker_scene.last_ground_z,
                        worker_scene.last_robot_xy,
                        &mut inf,
                        &mut meas,
                    );
                    let debug_points = if debug_points_limit > 0 {
                        worker_scene.sample_debug_obstacle_points(
                            worker_scene.last_sensor_origin,
                            debug_points_limit,
                        )
                    } else {
                        Vec::new()
                    };
                    Some(LiveSceneSnapshot {
                        reset_epoch: worker_clear_epoch,
                        meta,
                        cloud_count: worker_scene.cloud_count,
                        dynamic_cluster_count: worker_scene.dynamic_cluster_count,
                        predictions: worker_scene.grid.predictions.clone(),
                        last_prediction_mono_s: worker_scene.grid.last_prediction_mono_s,
                        last_cloud_mono_s: worker_scene.last_cloud_mono_s,
                        inflated_bits: Arc::new(inf),
                        measured_bits: Arc::new(meas),
                        debug_points,
                    })
                } else {
                    None
                };

                if let Some(req) = sync_req {
                    let live = if req.want_live && worker_scene.cloud_count > 0 {
                        worker_scene.live_obstacle_columns()
                    } else {
                        Vec::new()
                    };
                    let clear = if req.want_clear && worker_scene.cloud_count > 0 {
                        worker_scene.extract_observed_clear_columns(req.sensor_origin, req.ground_z)
                    } else {
                        Vec::new()
                    };
                    let _ = req.reply.try_send((live, clear));
                }

                let clear_cols = if want_clear && worker_scene.cloud_count > 0 {
                    let cols =
                        worker_scene.extract_observed_clear_columns(clear_origin, clear_ground_z);
                    (!cols.is_empty()).then_some(cols)
                } else {
                    None
                };

                if snap.is_some() || clear_cols.is_some() {
                    let latest_clear_epoch =
                        input_bg.0.lock().unwrap_or_else(|e| e.into_inner()).clear_epoch;
                    if latest_clear_epoch == worker_clear_epoch {
                        let mut out = output_bg.lock().unwrap_or_else(|e| e.into_inner());
                        if let Some(s) = snap {
                            if let Some(old) = out.latest_snap.replace(s) {
                                if let Ok(v) = Arc::try_unwrap(old.inflated_bits) {
                                    if out.recycle_bins.len() < 4 {
                                        out.recycle_bins.push(v);
                                    }
                                }
                                if let Ok(v) = Arc::try_unwrap(old.measured_bits) {
                                    if out.recycle_bins.len() < 4 {
                                        out.recycle_bins.push(v);
                                    }
                                }
                            }
                        }
                        if let Some(cols) = clear_cols {
                            out.pending_clear_cols = Some((worker_clear_epoch, cols));
                        }
                    }
                }
            }
        });

        let mut init_meta_gen = init_meta;
        init_meta_gen.generation = 1;
        Self {
            input,
            output,
            join: Some(join),
            reset_epoch: 0,
            snapshot_gen: 1,
            initialized: false,
            meta: init_meta_gen,
            cloud_count: 0,
            last_cloud_mono_s: None,
            dynamic_cluster_count: 0,
            live_obstacle_cols: Vec::new(),
            pending_clear_cols: Vec::new(),
            debug_points: Vec::new(),
            grid: SceneGridCache::new(cfg, init_meta.bitmap_bytes),
        }
    }

    pub fn ensure_initialized(&mut self, robot_pos: [f64; 3]) {
        if self.initialized {
            return;
        }
        let res = self.meta.resolution_m.max(1e-3);
        let ox = (robot_pos[0] / res).floor() as i32 - (self.meta.size_x as i32 / 2);
        let oy = (robot_pos[1] / res).floor() as i32 - (self.meta.size_y as i32 / 2);
        let oz = (robot_pos[2] / res).floor() as i32 - (self.meta.size_z as i32 / 2);
        self.meta.min_xyz = [ox as f64 * res, oy as f64 * res, oz as f64 * res];
        self.meta.max_xyz = [
            (ox + self.meta.size_x as i32) as f64 * res,
            (oy + self.meta.size_y as i32) as f64 * res,
            (oz + self.meta.size_z as i32) as f64 * res,
        ];
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.grid.last_map_gen = u64::MAX;
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.init_pos = Some(robot_pos);
        cvar.notify_one();
    }

    pub fn clear(&mut self) {
        self.reset_epoch = self.reset_epoch.wrapping_add(1).max(1);
        self.initialized = false;
        self.cloud_count = 0;
        self.last_cloud_mono_s = None;
        self.dynamic_cluster_count = 0;
        self.meta.occupied_cells = 0;
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.meta.generation = self.snapshot_gen;
        self.live_obstacle_cols.clear();
        self.pending_clear_cols.clear();
        self.debug_points.clear();
        self.grid.clear_buffers(self.meta.bitmap_bytes);
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.clear_epoch = self.reset_epoch;
            slot.init_pos = None;
            slot.latest_cloud = None;
            slot.want_clear_columns = false;
            cvar.notify_one();
        }
        let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
        out.latest_snap = None;
        out.pending_clear_cols = None;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_cloud_transformed(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: msg::PointCloud2,
        map_body: Option<RigidTransform>,
        map_odom: Option<RigidTransform>,
        now_s: f64,
        mono_s: f64,
    ) {
        self.submit_cloud_transformed_opts(
            sensor_origin,
            cloud,
            map_body,
            map_odom,
            now_s,
            mono_s,
            false,
        );
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_cloud_transformed_opts(
        &mut self,
        sensor_origin: [f64; 3],
        cloud: msg::PointCloud2,
        map_body: Option<RigidTransform>,
        map_odom: Option<RigidTransform>,
        now_s: f64,
        mono_s: f64,
        skip_negative_obstacles: bool,
    ) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.latest_cloud = Some(CloudIngestJob {
            sensor_origin,
            cloud,
            map_body,
            map_odom,
            now_s,
            mono_s,
            skip_negative_obstacles,
        });
        cvar.notify_one();
    }

    pub fn request_clear_columns(&mut self, sensor_origin: [f64; 3], ground_z: f64) {
        let (lock, cvar) = &*self.input;
        let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
        slot.clear_sensor_origin = sensor_origin;
        slot.clear_ground_z = ground_z;
        slot.want_clear_columns = true;
        cvar.notify_one();
    }

    /// Synchronously extract fresh live obstacle columns and/or observed clear columns from the
    /// worker before enqueuing global planning jobs (bounded wait so control loop cannot stall).
    pub fn flush_plan_columns(
        &mut self,
        sensor_origin: [f64; 3],
        ground_z: f64,
        want_live: bool,
        want_clear: bool,
    ) -> (Vec<[f64; 4]>, Vec<ObservedClearColumn>) {
        if self.cloud_count == 0 || (!want_live && !want_clear) {
            return (Vec::new(), Vec::new());
        }
        let (tx, rx) = mpsc::sync_channel(1);
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin,
                ground_z,
                want_clear,
                want_live,
                reply: tx,
            });
            cvar.notify_one();
        }
        match rx.recv_timeout(Duration::from_millis(25)) {
            Ok((live, clear)) => {
                if want_live {
                    self.live_obstacle_cols = live.clone();
                }
                (live, clear)
            }
            Err(_) => (
                if want_live {
                    self.live_obstacle_cols.clone()
                } else {
                    Vec::new()
                },
                Vec::new(),
            ),
        }
    }

    pub fn poll_snapshot(&mut self) -> bool {
        let (snap, clear_cols) = {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            let snap = out
                .latest_snap
                .take()
                .filter(|s| s.reset_epoch == self.reset_epoch);
            let cols = if out
                .pending_clear_cols
                .as_ref()
                .is_some_and(|(ep, _)| *ep == self.reset_epoch)
            {
                out.pending_clear_cols.take().map(|(_, c)| c)
            } else {
                out.pending_clear_cols = None;
                None
            };
            (snap, cols)
        };
        if let Some(cols) = clear_cols {
            self.pending_clear_cols = cols;
        }
        let Some(snap) = snap else {
            return false;
        };
        self.snapshot_gen = self.snapshot_gen.wrapping_add(1).max(1);
        self.meta = snap.meta;
        self.meta.generation = self.snapshot_gen;
        self.initialized = true;
        self.cloud_count = snap.cloud_count;
        self.last_cloud_mono_s = snap.last_cloud_mono_s;
        self.dynamic_cluster_count = snap.dynamic_cluster_count;
        let old_inf = std::mem::replace(&mut self.grid.inflated_bits, snap.inflated_bits);
        let old_meas = std::mem::replace(&mut self.grid.measured_bits, snap.measured_bits);
        let rec_inf = Arc::try_unwrap(old_inf).ok();
        let rec_meas = Arc::try_unwrap(old_meas).ok();
        if rec_inf.is_some() || rec_meas.is_some() {
            let mut out = self.output.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(v) = rec_inf {
                if out.recycle_bins.len() < 4 {
                    out.recycle_bins.push(v);
                }
            }
            if let Some(v) = rec_meas {
                if out.recycle_bins.len() < 4 {
                    out.recycle_bins.push(v);
                }
            }
        }
        self.grid.predictions = snap.predictions;
        self.grid.last_prediction_mono_s = snap.last_prediction_mono_s;
        self.live_obstacle_cols.clear();
        self.debug_points = snap.debug_points;
        self.grid.last_map_gen = u64::MAX;
        true
    }

    pub fn take_observed_clear_columns(&mut self) -> Vec<ObservedClearColumn> {
        std::mem::take(&mut self.pending_clear_cols)
    }

    pub fn live_obstacle_columns(&self) -> Vec<[f64; 4]> {
        if self.cloud_count == 0 {
            return Vec::new();
        }
        if !self.live_obstacle_cols.is_empty() {
            return self.live_obstacle_cols.clone();
        }
        let (tx, rx) = mpsc::sync_channel(1);
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.sync_plan_req = Some(SyncPlanColumnsRequest {
                sensor_origin: [0.0; 3],
                ground_z: 0.0,
                want_clear: false,
                want_live: true,
                reply: tx,
            });
            cvar.notify_one();
        }
        rx.recv_timeout(Duration::from_millis(25))
            .map(|(live, _)| live)
            .unwrap_or_default()
    }

    pub fn debug_obstacle_points(&self) -> Vec<[f32; 4]> {
        self.debug_points.clone()
    }

    pub fn cloud_count(&self) -> u64 {
        self.cloud_count
    }

    pub fn cloud_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.cloud_count > 0 && self.last_cloud_mono_s.is_some_and(|t| (mono_s - t) <= max_age_s)
    }

    pub fn occupied_cells(&self) -> usize {
        self.meta.occupied_cells
    }

    pub fn generation(&self) -> u64 {
        self.meta.generation
    }

    pub fn voxel_resolution(&self) -> f64 {
        self.meta.resolution_m
    }

    pub fn dynamic_cluster_count(&self) -> usize {
        self.dynamic_cluster_count
    }

    pub fn predicted_volume_count(&self) -> usize {
        self.grid.predictions.len()
    }

    pub fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        self.grid.with_grid_view(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            false,
            0.0,
            f,
        )
    }

    pub fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.ensure_initialized(robot_pos);
        self.grid.with_grid_view(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            true,
            mono_s,
            f,
        )
    }

    pub fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        self.grid.path_segment_blocked(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            false,
            0.0,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        self.ensure_initialized(robot_pos);
        self.grid.path_segment_blocked(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            true,
            mono_s,
        )
    }

    pub fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        self.grid.plan_local_detour(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            target,
            geofence,
            false,
            0.0,
        )
    }

    pub fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        self.ensure_initialized(robot_pos);
        self.grid.plan_local_detour(
            self.meta,
            None,
            robot_pos,
            robot_yaw,
            target,
            geofence,
            true,
            mono_s,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn plan_scan_spline(
        &mut self,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        max_vel: f64,
        max_acc: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> ScanPlanOutcome {
        self.ensure_initialized(pos);
        self.grid.plan_scan_spline(
            self.meta,
            None,
            planner,
            pos,
            yaw,
            measured_body_vel,
            reference_path,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acceptance_radius_m,
            height_tolerance_m,
            max_vel,
            max_acc,
            now_s,
            geofence,
        )
    }

    pub fn snapshot_scan_grid(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        now_s: f64,
    ) -> ScanGridSnapshot {
        self.ensure_initialized(pos);
        self.grid
            .snapshot_scan_grid(self.meta, None, pos, yaw, geofence, now_s)
    }

    pub fn check_scan_spline_collision(
        &mut self,
        planner: &mut ScanLocalPlanner,
        pos: [f64; 3],
        yaw: f64,
        now_s: f64,
        geofence: &GeofenceStore,
    ) -> Option<f64> {
        self.ensure_initialized(pos);
        self.grid
            .check_scan_spline_collision(self.meta, None, planner, pos, yaw, now_s, geofence)
    }

    pub fn evaluate_safety(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
    ) -> LtNavCmdSafetyDecision {
        self.evaluate_safety_pitched(input, geofence, enforce_autonomy_braking, mono_s, 0.0, 0.0)
    }

    pub fn evaluate_safety_pitched(
        &mut self,
        input: &LtNavFinalEvalInput,
        geofence: &GeofenceStore,
        enforce_autonomy_braking: bool,
        mono_s: f64,
        pose_pitch: f64,
        support_height_m: f64,
    ) -> LtNavCmdSafetyDecision {
        self.ensure_initialized(input.pose_pos);
        self.grid.evaluate_safety_pitched(
            self.meta,
            None,
            input,
            geofence,
            enforce_autonomy_braking,
            mono_s,
            pose_pitch,
            support_height_m,
        )
    }
}

impl NavScene for AsyncObstacleScene {
    fn with_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_grid_view(self, robot_pos, robot_yaw, geofence, allow_boundary_departure, f)
    }

    fn with_predicted_grid_view<R>(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        Self::with_predicted_grid_view(
            self,
            robot_pos,
            robot_yaw,
            geofence,
            allow_boundary_departure,
            mono_s,
            f,
        )
    }

    fn path_segment_blocked(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        Self::path_segment_blocked(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
        )
    }

    fn path_segment_blocked_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        Self::path_segment_blocked_at(
            self,
            robot_pos,
            robot_yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            mono_s,
        )
    }

    fn plan_local_detour(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour(self, robot_pos, robot_yaw, target, geofence)
    }

    fn plan_local_detour_at(
        &mut self,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        target: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        Self::plan_local_detour_at(self, robot_pos, robot_yaw, target, geofence, mono_s)
    }
}

impl Drop for AsyncObstacleScene {
    fn drop(&mut self) {
        {
            let (lock, cvar) = &*self.input;
            let mut slot = lock.lock().unwrap_or_else(|e| e.into_inner());
            slot.shutdown = true;
            cvar.notify_one();
        }
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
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

pub fn plan_execution_segment(
    grid: &msg::ExplorationExecutionGrid,
    start_xyz: [f64; 3],
    target_xy: [f64; 2],
    risk_stop: f64,
    max_distance_m: f64,
) -> Result<Vec<[f64; 3]>, String> {
    let w = grid.info.width as usize;
    let h = grid.info.height as usize;
    let res = grid.info.resolution as f64;
    if w == 0 || h == 0 || !res.is_finite() || res <= 0.0 || grid.occupancy.len() != w * h {
        return Err("invalid_execution_grid".to_owned());
    }
    let dist_direct = (target_xy[0] - start_xyz[0]).hypot(target_xy[1] - start_xyz[1]);
    if dist_direct > max_distance_m {
        return Err("segment_exceeds_max_distance".to_owned());
    }
    let ox = grid.info.origin.position.x;
    let oy = grid.info.origin.position.y;
    if !grid.terrain_risk_ready {
        return Err("terrain_risk_not_ready".to_owned());
    }
    // `terrain_cost` is encoded on the shared [0, 100] traversability risk scale.
    let risk_limit = (risk_stop.clamp(0.0, 1.0) * 100.0).round() as u8;
    let has_cost = grid.terrain_cost.len() == w * h;

    let world_to_cell = |wx: f64, wy: f64| -> Option<(usize, usize)> {
        let gx = ((wx - ox) / res).floor() as isize;
        let gy = ((wy - oy) / res).floor() as isize;
        if gx >= 0 && gy >= 0 && (gx as usize) < w && (gy as usize) < h {
            Some((gx as usize, gy as usize))
        } else {
            None
        }
    };
    let cell_to_world = |cx: usize, cy: usize| -> [f64; 3] {
        [
            ox + (cx as f64 + 0.5) * res,
            oy + (cy as f64 + 0.5) * res,
            start_xyz[2],
        ]
    };
    let is_traversable = |cx: usize, cy: usize| -> bool {
        let idx = cy * w + cx;
        let occ = grid.occupancy[idx];
        // ExplorationExecutionGrid: 0 = free, 100 = occupied, 255 = unknown.
        if occ != 0 {
            return false;
        }
        if has_cost && grid.terrain_cost[idx] >= risk_limit && risk_limit > 0 {
            return false;
        }
        true
    };
    let snap_free = |c: (usize, usize)| -> Option<(usize, usize)> {
        if is_traversable(c.0, c.1) {
            return Some(c);
        }
        for r in 1isize..=3 {
            for dy in -r..=r {
                for dx in -r..=r {
                    let nx = c.0 as isize + dx;
                    let ny = c.1 as isize + dy;
                    if nx >= 0 && ny >= 0 && (nx as usize) < w && (ny as usize) < h {
                        let nu = (nx as usize, ny as usize);
                        if is_traversable(nu.0, nu.1) {
                            return Some(nu);
                        }
                    }
                }
            }
        }
        None
    };

    let start_c = world_to_cell(start_xyz[0], start_xyz[1])
        .and_then(snap_free)
        .ok_or_else(|| "segment_start_not_traversable".to_owned())?;
    let goal_c = world_to_cell(target_xy[0], target_xy[1])
        .and_then(snap_free)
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
            let risk_pen = if has_cost {
                (grid.terrain_cost[nidx].min(100) as f64 / 100.0) * 1.5
            } else {
                0.0
            };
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
        rev.push(cell_to_world(cur % w, cur / w));
        if cur == start_idx {
            break;
        }
        cur = came_from[cur];
    }
    rev.reverse();
    // Subsample densely spaced grid points to ~0.25 m waypoints while keeping start & exact target.
    let mut out = Vec::with_capacity(rev.len().min(64));
    out.push(start_xyz);
    let mut last = start_xyz;
    for pt in rev.iter().skip(1) {
        if (pt[0] - last[0]).hypot(pt[1] - last[1]) >= 0.25 {
            out.push(*pt);
            last = *pt;
        }
    }
    let exact_goal = [target_xy[0], target_xy[1], start_xyz[2]];
    if out
        .last()
        .is_none_or(|p| (p[0] - exact_goal[0]).hypot(p[1] - exact_goal[1]) > 0.05)
    {
        out.push(exact_goal);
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

    /// Monotonically advance `cursor` to the closest upcoming polyline segment in XY.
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
            let len_sq = abx * abx + aby * aby;
            let t = if len_sq > 1e-12 {
                (((pose_pos[0] - a[0]) * abx + (pose_pos[1] - a[1]) * aby) / len_sq)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let cand = [
                a[0] + t * abx,
                a[1] + t * aby,
                a[2] + t * (b[2] - a[2]),
            ];
            let d_sq = (cand[0] - pose_pos[0]).powi(2) + (cand[1] - pose_pos[1]).powi(2);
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
            if d <= waypoint_reached_m.max(0.2) {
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

#[inline]
pub fn yaw_from_quat(q: &msg::Quaternion) -> f64 {
    let siny = 2.0 * (q.w * q.z + q.x * q.y);
    let cosy = q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z;
    siny.atan2(cosy)
}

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

pub fn save_estop_latch(path: Option<&Path>, active: bool) {
    let Some(p) = path else {
        return;
    };
    if active {
        if let Some(parent) = p.parent() {
            let _ = fs::create_dir_all(parent);
        }
        let _ = fs::write(p, "estop=1\n");
    } else if p.exists() {
        let _ = fs::remove_file(p);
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

/// Read the OS host boot id matching `lingtu-driver` (`LINGTU_HOST_BOOT_ID`
/// override, then Linux `/proc/sys/kernel/random/boot_id`, with safe fallback).
pub fn read_host_boot_id(fallback_hint: Option<&str>) -> String {
    let pid_mix = (std::process::id() as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let fallback_host = format!("{:016x}{:016x}", pid_mix, now_unix_ns());
    env::var("LINGTU_HOST_BOOT_ID")
        .ok()
        .map(|s| s.trim().to_owned())
        .filter(|s| !s.is_empty())
        .or_else(|| {
            fs::read_to_string("/proc/sys/kernel/random/boot_id")
                .ok()
                .map(|s| s.trim().to_owned())
                .filter(|s| !s.is_empty())
        })
        .or_else(|| {
            fallback_hint
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
        })
        .unwrap_or(fallback_host)
}

/// Host monotonic boot clock in nanoseconds, matching `CLOCK_BOOTTIME` (Linux)
/// and `QueryPerformanceCounter` (Windows) used by `lingtu-driver` and sim bridge.
#[cfg(windows)]
pub fn now_boottime_ns() -> u64 {
    extern "system" {
        fn QueryPerformanceCounter(lp_performance_count: *mut i64) -> i32;
        fn QueryPerformanceFrequency(lp_frequency: *mut i64) -> i32;
    }
    let mut counter: i64 = 0;
    let mut freq: i64 = 0;
    unsafe {
        if QueryPerformanceCounter(&mut counter) != 0
            && QueryPerformanceFrequency(&mut freq) != 0
            && counter > 0
            && freq > 0
        {
            let ticks = counter as u64;
            let tps = freq as u64;
            let secs = ticks / tps;
            let rem = ticks % tps;
            return secs
                .saturating_mul(1_000_000_000)
                .saturating_add(((rem as u128) * 1_000_000_000 / (tps as u128)) as u64);
        }
    }
    now_unix_ns()
}

#[cfg(target_os = "linux")]
pub fn now_boottime_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        if libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0
        {
            return (ts.tv_sec as u64)
                .saturating_mul(1_000_000_000)
                .saturating_add(ts.tv_nsec as u64);
        }
    }
    now_unix_ns()
}

#[cfg(not(any(windows, target_os = "linux")))]
pub fn now_boottime_ns() -> u64 {
    now_unix_ns()
}

/// Return true when a `map -> odom` transform update represents a relocalization
/// or rebase jump discontinuity large enough to invalidate cached local voxels/buffers.
pub fn is_tf_jump(prev: &RigidTransform, next: &RigidTransform) -> bool {
    let dx = next.tx - prev.tx;
    let dy = next.ty - prev.ty;
    let dz = next.tz - prev.tz;
    let trans = (dx * dx + dy * dy + dz * dz).sqrt();
    let dot = (prev.qx * next.qx + prev.qy * next.qy + prev.qz * next.qz + prev.qw * next.qw)
        .abs()
        .clamp(0.0, 1.0);
    let rot = 2.0 * dot.acos();
    !trans.is_finite() || !rot.is_finite() || trans >= 0.25 || rot >= 0.15
}

/// Freshness- and sequence-correlated motion stop confirmation evidence.
/// Defaults fail-closed (`driver_zero_output = false`) until a fresh driver
/// confirmation arrives after a zero-velocity command is published.
#[derive(Clone, Debug, Default)]
pub struct StopEvidence {
    pub driver_seen: bool,
    pub driver_zero_output: bool,
    pub driver_ready: bool,
    pub driver_connected: bool,
    pub driver_motors_enabled: bool,
    pub driver_state_at_s: f64,
    pub driver_accepted_seq: u64,
    pub driver_sample_count: u64,
    pub zero_cmd_published: bool,
    pub zero_cmd_driver_count: u64,
    pub last_nonzero_driver_seq: Option<u64>,
}

impl StopEvidence {
    pub fn on_driver_state(&mut self, ds: &msg::DriverControlState, mono_s: f64) {
        self.driver_seen = true;
        self.driver_state_at_s = mono_s;
        self.driver_sample_count = self.driver_sample_count.saturating_add(1);
        self.driver_zero_output = ds.zero_output;
        self.driver_ready = ds.ready;
        self.driver_connected = ds.connected;
        self.driver_motors_enabled = ds.motors_enabled;
        self.driver_accepted_seq = ds.accepted_sequence;
        if !ds.zero_output && ds.accepted_sequence > 0 {
            self.last_nonzero_driver_seq = Some(ds.accepted_sequence);
        } else if ds.zero_output
            && self.zero_cmd_published
            && self.driver_sample_count > self.zero_cmd_driver_count
            && self
                .last_nonzero_driver_seq
                .is_none_or(|nz| ds.accepted_sequence == 0 || ds.accepted_sequence > nz)
        {
            self.last_nonzero_driver_seq = None;
        }
    }

    pub fn on_stop_requested(&mut self) {
        self.zero_cmd_published = false;
        self.zero_cmd_driver_count = self.driver_sample_count;
    }

    pub fn on_cmd_published(&mut self, zero: bool) {
        if !zero {
            self.zero_cmd_published = false;
            self.zero_cmd_driver_count = self.driver_sample_count;
        } else if !self.zero_cmd_published {
            self.zero_cmd_published = true;
            self.zero_cmd_driver_count = self.driver_sample_count;
        }
    }

    pub fn driver_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.driver_seen && (mono_s - self.driver_state_at_s) <= max_age_s.max(0.05)
    }

    /// Returns `(state, reason, confirmed_driver_zero)`.
    pub fn evaluate(
        &self,
        zero_output: bool,
        publish_cmd_vel: bool,
        mono_s: f64,
        max_age_s: f64,
    ) -> (&'static str, &'static str, bool) {
        if !zero_output {
            return ("NOT_REQUESTED", "nonzero_output_published", false);
        }
        if !self.driver_seen {
            return ("PENDING", "driver_control_missing", false);
        }
        if !self.driver_fresh(mono_s, max_age_s) {
            return ("UNCONFIRMED", "driver_control_stale", false);
        }
        if !self.driver_zero_output {
            return ("PENDING", "driver_nonzero_output", false);
        }
        if publish_cmd_vel {
            if !self.zero_cmd_published {
                return ("PENDING", "awaiting_zero_output_publish", false);
            }
            if self.driver_sample_count <= self.zero_cmd_driver_count {
                return ("PENDING", "awaiting_driver_zero_confirmation", false);
            }
            if let Some(nz_seq) = self.last_nonzero_driver_seq {
                if self.driver_accepted_seq > 0 && self.driver_accepted_seq <= nz_seq {
                    return ("PENDING", "awaiting_driver_sequence_advance", false);
                }
            }
        }
        ("CONFIRMED", "stop_confirmed", true)
    }
}

/// Bounded TTL cache for idempotent `request_id` deduplication in `navd`.
pub struct RequestIdCache<T> {
    max_entries: usize,
    ttl_s: f64,
    order: VecDeque<String>,
    entries: HashMap<String, (f64, T)>,
}

impl<T> RequestIdCache<T> {
    pub fn new(max_entries: usize, ttl_s: f64) -> Self {
        Self {
            max_entries: max_entries.max(1),
            ttl_s: ttl_s.max(1.0),
            order: VecDeque::with_capacity(max_entries.max(1)),
            entries: HashMap::with_capacity(max_entries.max(1)),
        }
    }

    fn prune(&mut self, mono_s: f64) {
        while let Some(front) = self.order.front() {
            let expired = self
                .entries
                .get(front)
                .is_none_or(|(ts, _)| mono_s - *ts > self.ttl_s);
            if expired {
                if let Some(k) = self.order.pop_front() {
                    self.entries.remove(&k);
                }
            } else {
                break;
            }
        }
    }

    pub fn get(&mut self, request_id: &str, mono_s: f64) -> Option<&T> {
        if request_id.is_empty() {
            return None;
        }
        self.prune(mono_s);
        self.entries
            .get(request_id)
            .filter(|(ts, _)| mono_s - *ts <= self.ttl_s)
            .map(|(_, v)| v)
    }

    pub fn insert(&mut self, request_id: String, value: T, mono_s: f64) {
        if request_id.is_empty() {
            return;
        }
        self.prune(mono_s);
        if self.entries.contains_key(&request_id) {
            self.entries.insert(request_id, (mono_s, value));
            return;
        }
        while self.entries.len() >= self.max_entries {
            if let Some(old) = self.order.pop_front() {
                self.entries.remove(&old);
            } else {
                break;
            }
        }
        self.order.push_back(request_id.clone());
        self.entries.insert(request_id, (mono_s, value));
    }
}

/// Tracks `/slam/localization_health` state and gates autonomy/readiness on
/// fresh `map -> odom` TF and localization health.
#[derive(Clone, Debug, Default)]
pub struct LocalizationGate {
    pub seen: bool,
    pub state: String,
    pub reason: String,
    pub mode: Option<String>,
    pub map_loaded: Option<bool>,
    pub received_at_s: f64,
    pub source_epoch: u64,
    pub jump_seq: u64,
    pub quality: Option<f32>,
    pub quality_at_s: f64,
    pub map_track_age_s: Option<f64>,
    pub map_track_stale_after_s: Option<f64>,
}

impl LocalizationGate {
    /// Parse one `/slam/localization_health` JSON payload.
    /// Returns `true` when `source_epoch` or `map_frame_jump_sequence` jumps.
    pub fn on_health_json(&mut self, raw: &str, mono_s: f64) -> bool {
        let Ok(val) = serde_json::from_str::<serde_json::Value>(raw) else {
            return false;
        };
        let state = val
            .get("state")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .trim()
            .to_ascii_uppercase();
        let reason = val
            .get("reason")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .trim()
            .to_owned();
        let mode = val
            .get("mode")
            .and_then(|v| v.as_str())
            .map(|s| s.trim().to_ascii_lowercase())
            .filter(|s| !s.is_empty());
        let map_loaded = val.get("map_loaded").and_then(|v| v.as_bool());
        let epoch = val
            .get("source_epoch")
            .and_then(|v| v.as_u64())
            .unwrap_or(self.source_epoch);
        let jump_seq = val
            .get("map_frame_jump_sequence")
            .and_then(|v| v.as_u64())
            .unwrap_or(self.jump_seq);
        let track = val.get("track_against_map");
        let map_track_age_s = track
            .and_then(|t| t.get("last_success_age_s"))
            .and_then(|v| v.as_f64())
            .filter(|v| v.is_finite() && *v >= 0.0);
        let map_track_stale_after_s = track
            .and_then(|t| t.get("stale_after_s"))
            .and_then(|v| v.as_f64())
            .filter(|v| v.is_finite() && *v > 0.0);

        let jumped = self.received_at_s > 0.0
            && ((epoch != 0 && self.source_epoch != 0 && epoch != self.source_epoch)
                || jump_seq > self.jump_seq);
        self.seen = true;
        self.state = state;
        self.reason = reason;
        self.mode = mode;
        self.map_loaded = map_loaded;
        self.received_at_s = mono_s;
        self.source_epoch = epoch;
        self.jump_seq = jump_seq;
        self.map_track_age_s = map_track_age_s;
        self.map_track_stale_after_s = map_track_stale_after_s;
        jumped
    }

    pub fn on_quality(&mut self, quality: f32, mono_s: f64) {
        if quality.is_finite() {
            self.quality = Some(quality);
            self.quality_at_s = mono_s;
        }
    }

    /// Clear cached health sample on mode switch while remembering if a health
    /// producer has been seen on the bus.
    pub fn on_mode_switch(&mut self) {
        self.state.clear();
        self.reason.clear();
        self.mode = None;
        self.map_loaded = None;
        self.received_at_s = 0.0;
        self.quality = None;
        self.quality_at_s = 0.0;
        self.map_track_age_s = None;
        self.map_track_stale_after_s = None;
    }

    pub fn health_fresh(&self, mono_s: f64, max_age_s: f64) -> bool {
        self.seen && self.received_at_s > 0.0 && (mono_s - self.received_at_s) <= max_age_s.max(0.1)
    }

    /// Evaluate the input gate. Returns `(ready, reason, require_localization_health)`.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate(
        &self,
        control_mode: i32,
        check_obstacle: bool,
        has_static_map: bool,
        map_tf_required: bool,
        map_tf_present: bool,
        map_tf_fresh: bool,
        odom_fresh: bool,
        has_health_pub: bool,
        explicit_require_health: Option<bool>,
        mono_s: f64,
        health_max_age_s: f64,
    ) -> (bool, &'static str, bool) {
        if control_mode == enums::NavigationControlMode::TELEOP || !check_obstacle {
            return (true, "ready", false);
        }
        let require_health = explicit_require_health.unwrap_or(self.seen || has_health_pub);
        if map_tf_required {
            if !map_tf_present {
                return (false, "tf_missing", require_health);
            }
            if !map_tf_fresh {
                return (false, "tf_stale", require_health);
            }
        }
        if !odom_fresh {
            return (false, "waiting_for_odometry", require_health);
        }
        if require_health {
            if !self.seen || self.received_at_s <= 0.0 {
                return (false, "localization_health_missing", true);
            }
            if !self.health_fresh(mono_s, health_max_age_s) {
                return (false, "localization_health_stale", true);
            }
            if has_static_map
                && (self.mode.as_deref().is_some_and(|m| m != "localization")
                    || self.map_loaded == Some(false))
            {
                return (false, "localization_not_tracking", true);
            }
            match self.state.as_str() {
                "TRACKING" => {}
                "MAPPING" if !has_static_map => {}
                // Periodic static-map ICP lag stays operable while LIO odometry and TF are healthy,
                // up to a hard drift ceiling so prolonged map-match loss cannot wander indefinitely.
                "DEGRADED"
                    if matches!(
                        self.reason.as_str(),
                        "map_tracking_stale" | "map_tracking_repeated_failures"
                    ) =>
                {
                    let hard_stale_s = self
                        .map_track_stale_after_s
                        .map_or(60.0, |s| (s * 4.0).max(60.0));
                    if self.map_track_age_s.is_some_and(|age| age > hard_stale_s) {
                        return (false, "localization_unhealthy", true);
                    }
                }
                "DEGRADED" if self.reason == "map_tracking_initial_alignment_failed" => {
                    return (false, "localization_not_tracking", true);
                }
                "LOCALIZING" | "INITIALIZING" | "UNCONFIGURED" | "MAPPING" => {
                    return (false, "localization_not_tracking", true);
                }
                _ => return (false, "localization_unhealthy", true),
            }
        }
        (true, "ready", require_health)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn op_authority_estop_and_epoch() {
        let mut auth = OperatorAuthority::default();
        let claim1 = msg::OperatorMotionControl {
            source_id: "pad".into(),
            source_epoch: 1,
            source_sequence: 1,
            request_id: "r1".into(),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms: 2000,
            ..Default::default()
        };
        // Reject CLAIM during ESTOP.
        let ack = auth.handle_control(
            &claim1,
            10.0,
            enums::NavigationControlMode::TELEOP_AVOID,
            true,
            true,
            0,
        );
        assert!(!ack.accepted);
        assert_eq!(ack.reason, "estop_active");
        assert!(!auth.has_authority);

        // Claim succeeds once ESTOP is cleared.
        let ack = auth.handle_control(
            &claim1,
            10.0,
            enums::NavigationControlMode::TELEOP_AVOID,
            true,
            false,
            0,
        );
        assert!(ack.accepted);
        let sample = msg::OperatorMotionSample {
            source_id: "pad".into(),
            source_epoch: 1,
            source_sequence: 5,
            deadman: true,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: 0.4, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            freshness_budget_ms: 500,
            ..Default::default()
        };
        // Ignored while ESTOP active.
        auth.handle_sample(&sample, 10.1, 0.35, true);
        assert!(!auth.has_sample);

        // Accepted when not estopped.
        auth.handle_sample(&sample, 10.1, 0.35, false);
        assert!(auth.has_sample);
        assert_eq!(auth.last_sample_seq, 5);
        assert!((auth.sample_twist.vx - 0.4).abs() < 1e-6);

        // New source_epoch resets stale sample state and allows seq 1.
        let claim2 = msg::OperatorMotionControl {
            source_epoch: 2,
            source_sequence: 1,
            request_id: "r2".into(),
            ..claim1
        };
        let ack2 = auth.handle_control(
            &claim2,
            10.2,
            enums::NavigationControlMode::TELEOP_AVOID,
            true,
            false,
            1,
        );
        assert!(ack2.accepted);
        assert!(!auth.has_sample);
        assert_eq!(auth.last_sample_seq, 0);
        assert_eq!(auth.sample_twist.vx, 0.0);

        let sample_new_epoch = msg::OperatorMotionSample {
            source_epoch: 2,
            source_sequence: 1,
            ..sample
        };
        auth.handle_sample(&sample_new_epoch, 10.3, 0.35, false);
        assert!(auth.has_sample);
        assert_eq!(auth.last_sample_seq, 1);
    }

    #[test]
    fn stop_evidence_fresh_and_seq() {
        let mut ev = StopEvidence::default();
        assert!(!ev.driver_zero_output);
        let (st, reason, ok) = ev.evaluate(true, true, 1.0, 1.0);
        assert_eq!((st, reason, ok), ("PENDING", "driver_control_missing", false));

        // Moving with driver sequence 10.
        ev.on_cmd_published(false);
        ev.on_driver_state(
            &msg::DriverControlState {
                zero_output: false,
                ready: true,
                connected: true,
                motors_enabled: true,
                accepted_sequence: 10,
                ..Default::default()
            },
            1.1,
        );
        assert_eq!(
            ev.evaluate(false, true, 1.2, 1.0),
            ("NOT_REQUESTED", "nonzero_output_published", false)
        );

        // Stop requested and zero published; driver still reports nonzero output.
        ev.on_stop_requested();
        ev.on_cmd_published(true);
        assert_eq!(
            ev.evaluate(true, true, 1.3, 1.0),
            ("PENDING", "driver_nonzero_output", false)
        );
        // Old sequence 10 with zero_output=true cannot confirm stop after nonzero seq 10.
        ev.on_driver_state(
            &msg::DriverControlState {
                zero_output: true,
                accepted_sequence: 10,
                ..Default::default()
            },
            1.35,
        );
        assert_eq!(
            ev.evaluate(true, true, 1.4, 1.0),
            ("PENDING", "awaiting_driver_sequence_advance", false)
        );

        // Fresh post-zero sample with advanced sequence confirms stop.
        ev.on_driver_state(
            &msg::DriverControlState {
                zero_output: true,
                accepted_sequence: 11,
                ..Default::default()
            },
            1.45,
        );
        assert_eq!(
            ev.evaluate(true, true, 1.5, 1.0),
            ("CONFIRMED", "stop_confirmed", true)
        );

        // New stop request requires a new post-zero driver sample even if already zero.
        ev.on_stop_requested();
        ev.on_cmd_published(true);
        assert_eq!(
            ev.evaluate(true, true, 1.55, 1.0),
            ("PENDING", "awaiting_driver_zero_confirmation", false)
        );
        ev.on_driver_state(
            &msg::DriverControlState {
                zero_output: true,
                accepted_sequence: 12,
                ..Default::default()
            },
            1.6,
        );
        assert_eq!(
            ev.evaluate(true, true, 1.65, 1.0),
            ("CONFIRMED", "stop_confirmed", true)
        );

        // Stale driver telemetry revokes confirmation.
        assert_eq!(
            ev.evaluate(true, true, 3.0, 1.0),
            ("UNCONFIRMED", "driver_control_stale", false)
        );
    }

    #[test]
    fn loc_gate_tf_and_health() {
        let mut gate = LocalizationGate::default();
        // Missing map->odom TF blocks autonomy.
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                false,
                false,
                true,
                true,
                None,
                5.0,
                2.0,
            ),
            (false, "tf_missing", true)
        );
        // Stale TF blocks autonomy.
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                false,
                true,
                true,
                None,
                5.0,
                2.0,
            ),
            (false, "tf_stale", true)
        );
        // Health publisher active but no sample yet.
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                5.0,
                2.0,
            ),
            (false, "localization_health_missing", true)
        );
        // MAPPING allowed mapless, blocked with static map.
        assert!(!gate.on_health_json(
            r#"{"state":"MAPPING","reason":"ok","source_epoch":1,"map_frame_jump_sequence":0}"#,
            5.0
        ));
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                false,
                true,
                true,
                true,
                true,
                true,
                None,
                5.5,
                2.0,
            ),
            (true, "ready", true)
        );
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                5.5,
                2.0,
            ),
            (false, "localization_not_tracking", true)
        );
        // First map_frame_jump_sequence increment (0 -> 1) is detected.
        assert!(gate.on_health_json(
            r#"{"state":"TRACKING","reason":"ok","source_epoch":1,"map_frame_jump_sequence":1}"#,
            6.0
        ));
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                6.2,
                2.0,
            ),
            (true, "ready", true)
        );
        // LOST blocks autonomy; TELEOP still passes.
        assert!(!gate.on_health_json(
            r#"{"state":"LOST","reason":"low_inliers","source_epoch":1,"map_frame_jump_sequence":1}"#,
            6.5
        ));
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                6.6,
                2.0,
            ),
            (false, "localization_unhealthy", true)
        );
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::TELEOP,
                true,
                true,
                true,
                false,
                false,
                false,
                true,
                None,
                6.6,
                2.0,
            ),
            (true, "ready", false)
        );
        // Mode switch clears sample without flagging next health message as a jump.
        gate.on_mode_switch();
        assert!(!gate.on_health_json(
            r#"{"state":"TRACKING","reason":"ok","source_epoch":2,"map_frame_jump_sequence":0}"#,
            7.0
        ));
    }

    #[test]
    fn tf_jump_threshold_sub10m() {
        let a = RigidTransform {
            tx: 0.0,
            ty: 0.0,
            tz: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 0.0,
        };
        let small = RigidTransform { tx: 0.05, ..a };
        let jump_t = RigidTransform { tx: 0.5, ..a };
        let half = 0.25_f64 * 0.5;
        let jump_r = RigidTransform {
            qz: half.sin(),
            qw: half.cos(),
            ..a
        };
        assert!(!is_tf_jump(&a, &small));
        assert!(is_tf_jump(&a, &jump_t));
        assert!(is_tf_jump(&a, &jump_r));
    }

    #[test]
    fn req_cache_ttl_and_cap() {
        let mut cache = RequestIdCache::new(2, 5.0);
        cache.insert("r1".into(), (1, true), 1.0);
        cache.insert("r2".into(), (2, false), 2.0);
        cache.insert("r3".into(), (3, true), 3.0);
        assert!(cache.get("r1", 3.1).is_none());
        assert_eq!(cache.get("r2", 3.1), Some(&(2, false)));
        assert!(cache.get("r2", 8.0).is_none());
        assert_eq!(cache.get("r3", 7.5), Some(&(3, true)));
    }

    #[test]
    fn boottime_and_host_boot_id() {
        let id = read_host_boot_id(None);
        assert!(!id.trim().is_empty());
        assert!(!id.starts_with("nav-client-rs-"));
        let t1 = now_boottime_ns();
        let t2 = now_boottime_ns();
        assert!(t1 > 0 && t2 >= t1);
    }

    // Physical Yunzhuo RC unconditionally preempts Web teleop and blocks Web from stealing it back.
    #[test]
    fn physical_rc_preempts_web_and_blocks_web_steal() {
        let mut auth = OperatorAuthority::default();
        let web_claim = msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: "web:101".to_owned(),
            source_epoch: 10,
            source_sequence: 1,
            request_id: "req-web-1".to_owned(),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms: 1500,
            reason: String::new(),
        };
        let ack1 = auth.handle_control(
            &web_claim,
            10.0,
            enums::NavigationControlMode::TELEOP_AVOID,
            true,
            false,
            1,
        );
        assert!(ack1.accepted);
        assert_eq!(auth.active_source_id, "web:101");

        // Physical RC preempts active Web session immediately.
        let rc_claim = msg::OperatorMotionControl {
            source_id: "yunzhuo:rc".to_owned(),
            source_epoch: 20,
            source_sequence: 1,
            request_id: "req-rc-1".to_owned(),
            ..web_claim.clone()
        };
        let ack2 = auth.handle_control(
            &rc_claim,
            10.2,
            enums::NavigationControlMode::TELEOP_AVOID,
            true,
            false,
            2,
        );
        assert!(ack2.accepted);
        assert_eq!(ack2.reason, "preempted_by_higher_priority");
        assert_eq!(auth.active_source_id, "yunzhuo:rc");

        // Web cannot steal back while physical RC lease is active.
        let web_retry = msg::OperatorMotionControl {
            source_epoch: 30,
            source_sequence: 2,
            request_id: "req-web-2".to_owned(),
            ..web_claim
        };
        let ack3 = auth.handle_control(
            &web_retry,
            10.4,
            enums::NavigationControlMode::TELEOP_AVOID,
            true,
            false,
            3,
        );
        assert!(!ack3.accepted);
        assert_eq!(ack3.reason, "authority_held_by:yunzhuo:rc");
        assert_eq!(auth.active_source_id, "yunzhuo:rc");
    }

    // Verifies default step height and floor-change penalty alignment in NavdConfig.
    #[test]
    fn octo_defaults_align_with_global_settings() {
        let cfg = NavdConfig::default();
        assert_eq!(cfg.octo_options.max_step_height, 0.23);
        assert_eq!(cfg.octo_options.floor_change_penalty, 4.0);
    }

    // Verifies AsyncObstacleScene ingests clouds off-thread and drops stale snapshots on clear().
    #[test]
    fn async_scene_discards_stale_clear() {
        let mut scene = AsyncObstacleScene::new(&NavdConfig::default());
        scene.ensure_initialized([0.0, 0.0, 0.0]);

        let mut data = Vec::new();
        for iy in -2..=2 {
            for iz in 2..=6 {
                data.extend_from_slice(&1.5_f32.to_le_bytes());
                data.extend_from_slice(&(iy as f32 * 0.1).to_le_bytes());
                data.extend_from_slice(&(iz as f32 * 0.1).to_le_bytes());
            }
        }
        let cloud = msg::PointCloud2 {
            header: now_header("map"),
            height: 1,
            width: 25,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: 25 * 12,
            data,
            is_dense: true,
        };
        scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud.clone(), None, None, 1.0, 1.0);
        let dl = std::time::Instant::now() + std::time::Duration::from_secs(2);
        while std::time::Instant::now() < dl {
            scene.poll_snapshot();
            if scene.occupied_cells() > 0 {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(scene.occupied_cells() > 0);
        assert!(!scene.live_obstacle_columns().is_empty());

        // Submit another job right before clear() and ensure stale snapshots cannot resurrect cells.
        scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud.clone(), None, None, 2.0, 2.0);
        scene.clear();
        let gen_after_clear = scene.generation();
        scene.ensure_initialized([0.0, 0.0, 0.0]);
        let gen_after_reinit = scene.generation();
        assert!(gen_after_reinit > gen_after_clear);
        std::thread::sleep(std::time::Duration::from_millis(40));
        scene.poll_snapshot();
        assert_eq!(scene.occupied_cells(), 0);
        assert_eq!(scene.cloud_count(), 0);
        assert!(scene.live_obstacle_columns().is_empty());

        // cloud_count must stay 0 after submit until poll_snapshot() installs the snapshot.
        scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud, None, None, 3.0, 3.0);
        assert_eq!(scene.cloud_count(), 0);
        let dl2 = std::time::Instant::now() + std::time::Duration::from_secs(2);
        while std::time::Instant::now() < dl2 && !scene.poll_snapshot() {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(scene.cloud_count() >= 1);
        assert!(
            scene.generation() > gen_after_reinit,
            "fresh snapshot generation must strictly advance past clear+reinit"
        );
    }

    // Pure-yaw rotation brakes for dynamic predictions and prediction-aware grid views
    // retain FSM blockages covered only by predicted dynamic actors.
    #[test]
    fn pure_yaw_and_blockage_predictions() {
        use lingtu_nav_core::nav_fsm::{GoalReplanIdentity, LtNavFsmConfig, MapIdentity, NavFsm};

        let cfg = NavdConfig::default();
        let geofence = GeofenceStore::new(None);
        let mut scene = ObstacleScene3D::new(&cfg);
        let pos = [0.0, 0.0, 0.45];
        scene.ensure_initialized(pos);
        // Inject a dynamic pedestrian prediction beside the robot (empty static voxels).
        scene.grid.predictions.push(LtScanPrediction {
            start_x: 0.05,
            start_y: 0.52,
            end_x: 0.05,
            end_y: 0.44,
            radius: 0.45,
            min_z: 0.0,
            max_z: 1.0,
        });
        scene.grid.last_prediction_mono_s = 10.0;

        // Pure-yaw autonomy command must brake against the dynamic prediction.
        let eval_cmd = build_final_eval_input(
            &cfg,
            enums::NavigationControlMode::AUTONOMY,
            true,
            false,
            false,
            false,
            LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.8 },
            LtNavTwist::default(),
            true,
            Some((pos, 0.0)),
            None,
            false,
        );
        let dec_cmd = scene.evaluate_safety(&eval_cmd, &geofence, true, 10.05);
        assert!(
            dec_cmd.stopped != 0 || dec_cmd.cmd.wz.abs() < 0.8,
            "pure-yaw autonomy command must brake for dynamic prediction: {dec_cmd:?}"
        );

        // Measured pure-yaw spin into the dynamic prediction must also trigger measured brake.
        let eval_meas = build_final_eval_input(
            &cfg,
            enums::NavigationControlMode::AUTONOMY,
            true,
            false,
            false,
            false,
            LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.4 },
            LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.8 },
            true,
            Some((pos, 0.0)),
            None,
            false,
        );
        let dec_meas = scene.evaluate_safety(&eval_meas, &geofence, true, 10.05);
        assert_eq!(dec_meas.stopped, 1, "measured pure-yaw spin must brake");

        // Prediction-enabled grid view blocks turn_clear and keeps FSM blockages over predictions.
        let mut fsm = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        let tid = GoalReplanIdentity {
            task_id: "t-dyn".into(),
            request_id: "r-dyn".into(),
            map_identity: MapIdentity {
                map_id: "m".into(),
                content_epoch: 1,
                frame_id: "map".into(),
            },
        };
        // Record blockage at (0.05, 1.05, 0.45) and move pedestrian prediction onto it.
        scene.grid.predictions[0] = LtScanPrediction {
            start_x: 0.05,
            start_y: 1.05,
            end_x: 0.05,
            end_y: 1.05,
            radius: 0.45,
            min_z: 0.0,
            max_z: 1.0,
        };
        fsm.record_blockage(&tid, Some([0.05, 1.05, 0.45]), Some(0.35), 1, pos, 0.30, 0.15);
        assert!(fsm.has_blockages());

        // Static-only view sees empty space, while predicted view keeps the blockage intact.
        scene.with_predicted_grid_view(pos, 0.0, &geofence, true, 10.05, |view| {
            let g = view.expect("grid view");
            let removed = fsm.prune_blockages(|r| {
                let c = [r.center_x, r.center_y, r.center_z];
                !(g.pose_clear(c, 0.0) && g.pose_clear(c, std::f64::consts::FRAC_PI_2))
            });
            assert_eq!(removed, 0, "blockage covered by dynamic prediction must stay");
        });
        assert!(fsm.has_blockages());
    }

    // Restarted slamd in odometry/map_loaded=false must be rejected on a loaded static map.
    #[test]
    fn loc_gate_rejects_odometry_static_map() {
        let mut gate = LocalizationGate::default();
        assert!(!gate.on_health_json(
            r#"{"state":"TRACKING","mode":"odometry","map_loaded":false,"source_epoch":2,"map_frame_jump_sequence":0}"#,
            5.0
        ));
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                5.2,
                2.0,
            ),
            (false, "localization_not_tracking", true)
        );
        // Same odometry health remains valid when no static map is loaded.
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                false,
                true,
                true,
                true,
                true,
                true,
                None,
                5.2,
                2.0,
            ),
            (true, "ready", true)
        );
        // Proper localization mode with map_loaded=true is accepted on static map.
        assert!(gate.on_health_json(
            r#"{"state":"TRACKING","mode":"localization","map_loaded":true,"source_epoch":3,"map_frame_jump_sequence":0}"#,
            6.0
        ));
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                6.2,
                2.0,
            ),
            (true, "ready", true)
        );
        // mode="localization" with map_loaded=false must still be rejected on static map.
        assert!(!gate.on_health_json(
            r#"{"state":"TRACKING","mode":"localization","map_loaded":false,"source_epoch":3,"map_frame_jump_sequence":0}"#,
            6.5
        ));
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                6.6,
                2.0,
            ),
            (false, "localization_not_tracking", true)
        );
    }

    // Configured braking decelerations override the fallback 1.5x accel heuristic in safety eval.
    #[test]
    fn smoother_config_honors_decel_overrides() {
        let mut cfg = NavdConfig::default();
        assert!((cfg.smoother_config().x.deceleration - 1.8).abs() < 1e-9);
        assert!((cfg.smoother_config().yaw.deceleration - 3.0).abs() < 1e-9);

        cfg.smoother_x_decel_mps2 = Some(4.0);
        cfg.smoother_y_decel_mps2 = Some(3.5);
        cfg.smoother_yaw_decel_rad_s2 = Some(4.5);
        let sm = cfg.smoother_config();
        assert!((sm.x.deceleration - 4.0).abs() < 1e-9);
        assert!((sm.y.deceleration - 3.5).abs() < 1e-9);
        assert!((sm.yaw.deceleration - 4.5).abs() < 1e-9);

        let eval = build_final_eval_input(
            &cfg,
            enums::NavigationControlMode::TELEOP_AVOID,
            false,
            false,
            false,
            false,
            LtNavTwist::default(),
            LtNavTwist::default(),
            true,
            None,
            None,
            false,
        );
        assert!((eval.params.smoother_x_decel - 4.0).abs() < 1e-9);
        assert!((eval.params.smoother_y_decel - 3.5).abs() < 1e-9);
        assert!((eval.yaw_decel - 4.5).abs() < 1e-9);
    }

    // Brief periodic map-ICP lag stays operable; prolonged blackout or initial-lock failure blocks.
    #[test]
    fn loc_gate_tiers_degraded_reasons() {
        let mut gate = LocalizationGate::default();
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1,"track_against_map":{"last_success_age_s":25.0,"stale_after_s":15.0}}"#,
            10.0,
        );
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                10.2,
                2.0,
            ),
            (true, "ready", true)
        );
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1,"track_against_map":{"last_success_age_s":65.0,"stale_after_s":15.0}}"#,
            10.5,
        );
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                10.6,
                2.0,
            ),
            (false, "localization_unhealthy", true)
        );
        gate.on_health_json(
            r#"{"state":"DEGRADED","reason":"map_tracking_initial_alignment_failed","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
            11.0,
        );
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                11.1,
                2.0,
            ),
            (false, "localization_not_tracking", true)
        );
        // Recovery back to TRACKING restores readiness immediately.
        gate.on_health_json(
            r#"{"state":"TRACKING","reason":"","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
            11.5,
        );
        assert_eq!(
            gate.evaluate(
                enums::NavigationControlMode::AUTONOMY,
                true,
                true,
                true,
                true,
                true,
                true,
                true,
                None,
                11.6,
                2.0,
            ),
            (true, "ready", true)
        );
    }

    // All-NaN or self-filtered clouds must never refresh cloud_fresh or bump cloud_count.
    #[test]
    fn all_nan_cloud_does_not_refresh_freshness() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let mut nan_data = Vec::with_capacity(24);
        for _ in 0..6 {
            nan_data.extend_from_slice(&f32::NAN.to_le_bytes());
        }
        let nan_cloud = msg::PointCloud2 {
            header: msg::Header {
                frame_id: "map".into(),
                ..Default::default()
            },
            height: 1,
            width: 2,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: 24,
            data: nan_data,
            is_dense: false,
        };
        scene.ingest_cloud_transformed([0.0, 0.0, 0.5], &nan_cloud, None, None, 100.0, 10.0);
        assert_eq!(scene.cloud_count, 0);
        assert!(scene.last_cloud_mono_s.is_none());

        // Valid cloud updates freshness; a subsequent all-NaN cloud must not extend last_cloud_mono_s.
        let mut ok_data = Vec::with_capacity(12);
        for v in [1.5_f32, 0.0_f32, 0.4_f32] {
            ok_data.extend_from_slice(&v.to_le_bytes());
        }
        let ok_cloud = msg::PointCloud2 {
            width: 1,
            row_step: 12,
            data: ok_data,
            ..nan_cloud.clone()
        };
        scene.ingest_cloud_transformed([0.0, 0.0, 0.5], &ok_cloud, None, None, 101.0, 11.0);
        assert_eq!(scene.cloud_count, 1);
        assert_eq!(scene.last_cloud_mono_s, Some(11.0));
        scene.ingest_cloud_transformed([0.0, 0.0, 0.5], &nan_cloud, None, None, 110.0, 20.0);
        assert_eq!(scene.cloud_count, 1);
        assert_eq!(scene.last_cloud_mono_s, Some(11.0));
    }
}
