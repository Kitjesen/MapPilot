use std::env;
use std::path::{Path, PathBuf};

use lingtu_mls_core::planner::LtMlsPlannerConfig;
use lingtu_mls_core::session::default_planner_config;
use lingtu_nav_core::control::{
    LtNavAxisLimits, LtNavCmdSafetyConfig, LtNavSmootherConfig,
    LT_NAV_FEEDBACK_OPEN_LOOP,
};
use lingtu_nav_core::mppi_3d::Mppi3dConfig;
use lingtu_nav_core::nav_fsm::LtNavFsmConfig;
use lingtu_nav_core::recovery::LtNavRecoveryConfig;
use lingtu_zenoh_bus::generated::enums;

use crate::depth_supplement::DepthConfig;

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
    pub segment_max_distance_m: f64,
    pub segment_risk_stop: f64,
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
            recovery_translation_speed_mps: 0.42,
            local_block_replan_timeout_s: 1.5,
            max_recoveries: 3,
            recovery_backoff_s: 0.5,
            recovery_progress_reset_m: 0.5,
            recovery_rotate_speed: 0.85,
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
            segment_max_distance_m: 12.0,
            segment_risk_stop: 0.85,
            segment_map_max_age_s: 5.0,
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
                "--control-loop-deadline-miss-ratio-limit" => {
                    cfg.control_loop_deadline_miss_ratio_limit = parse_f64(&mut i, a)?;
                }
                "--control-loop-p95-utilization-limit" => {
                    cfg.control_loop_p95_utilization_limit = parse_f64(&mut i, a)?;
                }
                "--corridor-lookahead-m"
                | "--segment-max-waypoints"
                | "--segment-max-grid-cells"
                | "--segment-risk-resume"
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

