//! CLI and environment configuration (`NavdConfig`) for the pure-Rust `navd` daemon.

use std::env;
use std::path::{Path, PathBuf};

use lingtu_map_core_rs::terrain_semantics::{TerrainCostParams, DEFAULT_MIN_OBSERVED};
use lingtu_mls_core::planner::LtMlsPlannerConfig;
use lingtu_mls_core::session::default_planner_config;
use lingtu_nav_core::control::{LtNavAxisLimits, LtNavCmdSafetyConfig, LtNavSmootherConfig};
use lingtu_nav_core::mppi_3d::Mppi3dConfig;
use lingtu_nav_core::nav_fsm::LtNavFsmConfig;
use lingtu_nav_core::recovery::LtNavRecoveryConfig;
use lingtu_nav_core::scan_grid::BodyProfile3d;
use lingtu_nav_core::surface_classify::LocalSurfaceConfig;
use lingtu_nav_sensors::depth_supplement::DepthConfig;
use lingtu_nav_sensors::glass_barrier::DEFAULT_SPEC_INTENSITY_MIN;
use lingtu_zenoh_bus::generated::enums;

use super::parse_control_mode;

fn env_opt(name: &str) -> Option<String> {
    env::var(name).ok().filter(|s| !s.is_empty())
}

fn env_f64(name: &str) -> Result<Option<f64>, String> {
    match env_opt(name) {
        Some(v) => v.parse::<f64>().map(Some).map_err(|_| format!("invalid {name}")),
        None => Ok(None),
    }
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
        let v: f64 = tok.parse().map_err(|_| format!("invalid {name} component"))?;
        if !v.is_finite() {
            return Err(format!("non-finite value in {name}"));
        }
        out[idx] = v;
    }
    Ok(out)
}

fn next_arg(args: &[String], idx: &mut usize, flag: &str) -> Result<String, String> {
    *idx += 1;
    args.get(*idx)
        .cloned()
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn arg_f64(args: &[String], idx: &mut usize, flag: &str) -> Result<f64, String> {
    next_arg(args, idx, flag)?
        .trim()
        .parse::<f64>()
        .map_err(|_| format!("{flag} expects a number"))
}

fn arg_i32(args: &[String], idx: &mut usize, flag: &str) -> Result<i32, String> {
    next_arg(args, idx, flag)?
        .trim()
        .parse::<i32>()
        .map_err(|_| format!("{flag} expects an integer"))
}

#[inline]
fn pos_f64(v: f64) -> Option<f64> {
    (v.is_finite() && v > 0.0).then_some(v)
}

macro_rules! env_parse {
    (@one $cfg:ident, f64, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_f64($env)? { $cfg.$( $field ).+ = v; }
    };
    (@one $cfg:ident, f64_alias, $e1:literal | $e2:literal, $( $field:ident ).+) => {
        if let Some(v) = env_f64($e1)?.or(env_f64($e2)?) { $cfg.$( $field ).+ = v; }
    };
    (@one $cfg:ident, f64_nonneg, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_f64($env)? { $cfg.$( $field ).+ = v.max(0.0); }
    };
    (@one $cfg:ident, f64_pos, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_f64($env)? {
            if !v.is_finite() || v <= 0.0 { return Err(format!("invalid {}", $env)); }
            $cfg.$( $field ).+ = v;
        }
    };
    (@one $cfg:ident, f32_nonneg, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_f64($env)? {
            if !v.is_finite() || v < 0.0 { return Err(format!("invalid {}", $env)); }
            $cfg.$( $field ).+ = v as f32;
        }
    };
    (@one $cfg:ident, f64_pos_clamp, $env:literal, $( $field:ident ).+, $lo:expr, $hi:expr) => {
        if let Some(v) = env_f64($env)?.and_then(pos_f64) { $cfg.$( $field ).+ = v.clamp($lo, $hi); }
    };
    (@one $cfg:ident, opt_f64_pos_clamp, $env:literal, $( $field:ident ).+, $lo:expr, $hi:expr) => {
        if let Some(v) = env_f64($env)?.and_then(pos_f64) { $cfg.$( $field ).+ = Some(v.clamp($lo, $hi)); }
    };
    (@one $cfg:ident, u32_clamp, $env:literal, $( $field:ident ).+, $lo:expr, $hi:expr) => {
        if let Some(v) = env_opt($env) {
            $cfg.$( $field ).+ = v.parse::<u32>().map_err(|_| format!("invalid {}", $env))?.clamp($lo, $hi);
        }
    };
    (@one $cfg:ident, u8_i64_clamp, $env:literal, $( $field:ident ).+, $lo:expr, $hi:expr) => {
        if let Some(v) = env_opt($env) {
            $cfg.$( $field ).+ = v.parse::<i64>().map_err(|_| format!("invalid {}", $env))?.clamp($lo, $hi) as u8;
        }
    };
    (@one $cfg:ident, mode, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($env) { $cfg.$( $field ).+ = parse_control_mode(&v)?; }
    };
    (@one $cfg:ident, parse, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($env) { $cfg.$( $field ).+ = v.parse().map_err(|_| format!("invalid {}", $env))?; }
    };
    (@one $cfg:ident, bool, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($env) { $cfg.$( $field ).+ = parse_bool(&v, $env)?; }
    };
    (@one $cfg:ident, opt_bool, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($env) { $cfg.$( $field ).+ = Some(parse_bool(&v, $env)?); }
    };
    (@one $cfg:ident, u8_bool, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($env) { $cfg.$( $field ).+ = u8::from(parse_bool(&v, $env)?); }
    };
    (@one $cfg:ident, str, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($env) { $cfg.$( $field ).+ = v; }
    };
    (@one $cfg:ident, opt_str_alias, $e1:literal | $e2:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($e1).or_else(|| env_opt($e2)) { $cfg.$( $field ).+ = Some(v); }
    };
    (@one $cfg:ident, path, $env:literal, $( $field:ident ).+) => {
        if let Some(v) = env_opt($env) { $cfg.$( $field ).+ = Some(PathBuf::from(v)); }
    };
}

macro_rules! cli_parse {
    (@set f64, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = arg_f64($args, $idx, $a)?
    };
    (@set i32, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = arg_i32($args, $idx, $a)?
    };
    (@set i64, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = next_arg($args, $idx, $a)?.parse().map_err(|_| format!("{a} expects integer", a = $a))?
    };
    (@set usize, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = next_arg($args, $idx, $a)?.parse().map_err(|_| format!("invalid {}", $a))?
    };
    (@set usize_i32, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = arg_i32($args, $idx, $a)?.max(0) as usize
    };
    (@set u32_1_4, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = arg_f64($args, $idx, $a)?.round().clamp(1.0, 4.0) as u32
    };
    (@set mode, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = parse_control_mode(&next_arg($args, $idx, $a)?)?
    };
    (@set bool, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = parse_bool(&next_arg($args, $idx, $a)?, $a)?
    };
    (@set opt_bool, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = Some(parse_bool(&next_arg($args, $idx, $a)?, $a)?)
    };
    (@set u8_bool, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = u8::from(parse_bool(&next_arg($args, $idx, $a)?, $a)?)
    };
    (@set str, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = next_arg($args, $idx, $a)?
    };
    (@set path, $args:expr, $idx:expr, $a:expr, $cfg:ident, $( $f:ident ).+) => {
        $cfg.$( $f ).+ = Some(PathBuf::from(next_arg($args, $idx, $a)?))
    };
}

macro_rules! define_navd_config {
    (
        fields {
            $(
                $(#[$meta:meta])* $field:ident : $ty:ty = $default:expr
                $( =>
                    $( env($ekind:ident $e1:literal $( | $e2:literal )? $( ( $elo:expr, $ehi:expr ) )?) )?
                    $( cli($ckind:ident $( $cflag:literal )|+ ) )?
                    $( clamp($clo:expr, $chi:expr) )?
                    $( min($cmin:expr) )?
                )?
                ;
            )*
        }
        nested {
            $(
                $nparent:ident . $nfield:ident =>
                    $( env($nekind:ident $ne1:literal $( | $ne2:literal )? $( ( $nelo:expr, $nehi:expr ) )?) )?
                    $( cli($nckind:ident $( $ncflag:literal )|+ ) )?
                    $( clamp($nclo:expr, $nchi:expr) )?
                    $( min($ncmin:expr) )?
                ;
            )*
        }
        noop_cli [ $( $noop:literal ),* $(,)? ]
    ) => {
        #[derive(Clone, Debug)]
        pub struct NavdConfig {
            $( $(#[$meta])* pub $field: $ty, )*
        }

        impl Default for NavdConfig {
            fn default() -> Self {
                Self { $( $field: $default, )* }
            }
        }

        impl NavdConfig {
            fn apply_env_fields(&mut self) -> Result<(), String> {
                let cfg = self;
                $( $( $( env_parse!(@one cfg, $ekind, $e1 $( | $e2 )?, $field $(, $elo, $ehi )?); )? )? )*
                $( $( env_parse!(@one cfg, $nekind, $ne1 $( | $ne2 )?, $nparent.$nfield $(, $nelo, $nehi )?); )? )*
                Ok(())
            }

            fn apply_cli_flag(
                &mut self,
                flag: &str,
                args: &[String],
                idx: &mut usize,
            ) -> Result<bool, String> {
                let cfg = self;
                match flag {
                    $( $( $( $( $cflag )|+ => cli_parse!(@set $ckind, args, idx, flag, cfg, $field), )? )? )*
                    $( $( $( $ncflag )|+ => cli_parse!(@set $nckind, args, idx, flag, cfg, $nparent.$nfield), )? )*
                    $( $noop )|+ => { let _ = next_arg(args, idx, flag)?; }
                    _ => return Ok(false),
                }
                Ok(true)
            }

            fn apply_clamps(&mut self) {
                $( $( $( self.$field = self.$field.clamp($clo, $chi); )? $( self.$field = self.$field.max($cmin); )? )? )*
                $( $( self.$nparent.$nfield = self.$nparent.$nfield.clamp($nclo, $nchi); )? $( self.$nparent.$nfield = self.$nparent.$nfield.max($ncmin); )? )*
            }
        }
    };
}

define_navd_config! {
    fields {
        domain_id: i32 = 0 => cli(i32 "--domain-id" | "--domain");
        tick_hz: f64 = 20.0 => env(f64 "LINGTU_NAV_DDS_TICK_HZ") cli(f64 "--tick-hz") clamp(2.0, 100.0);
        status_s: f64 = 0.5 => env(f64 "LINGTU_NAV_STATUS_S") cli(f64 "--status-s") clamp(0.05, 10.0);
        control_mode: i32 = enums::NavigationControlMode::TELEOP_AVOID => env(mode "LINGTU_NAV_CONTROL_MODE") cli(mode "--control-mode");
        product: String = String::new() => env(str "LINGTU_PRODUCT") cli(str "--product");
        product_session_id: String = String::new() => env(str "LINGTU_PRODUCT_SESSION_ID");
        map_path: String = String::new() => env(str "OCTOPLANNER_MAP_PATH") cli(str "--map");
        map_id: String = String::new() => env(str "LINGTU_MAP_ID") cli(str "--map-id");
        map_content_epoch: i64 = 1 => env(parse "LINGTU_MAP_CONTENT_EPOCH") cli(i64 "--map-content-epoch");
        map_frame: String = "map".to_owned() => env(str "LINGTU_MAP_FRAME") cli(str "--map-frame");
        status_file: Option<PathBuf> = None => env(path "LINGTU_NAV_STATUS_FILE") cli(path "--status-file");
        stop_file: Option<PathBuf> = None => env(path "LINGTU_NAV_STOP_FILE") cli(path "--stop-file");
        estop_latch_file: Option<PathBuf> = None => env(path "LINGTU_NAV_ESTOP_LATCH_FILE") cli(path "--estop-latch-file");
        geofence_file: Option<PathBuf> = None => env(path "LINGTU_NAV_GEOFENCE_FILE") cli(path "--geofence-file");
        inspection_dir: Option<PathBuf> = None => env(path "LINGTU_INSPECTION_DIR") cli(path "--inspection-dir");
        publish_cmd_vel: bool = true => env(bool "LINGTU_NAV_PUBLISH_CMD_VEL") cli(bool "--publish-cmd-vel");
        check_obstacle: bool = true => env(bool "LINGTU_NAV_CHECK_OBSTACLE") cli(bool "--check-obstacle");
        allow_teleop_takeover: bool = true => env(bool "LINGTU_NAV_ALLOW_TELEOP_TAKEOVER") cli(bool "--allow-teleop-takeover");
        teleop_local_planner: bool = true => env(bool "LINGTU_TELEOP_LOCAL_PLANNER") cli(bool "--teleop-local-planner");
        teleop_cmd_max_age_s: f64 = 0.35 => env(f64_pos_clamp "LINGTU_TELEOP_CMD_MAX_AGE_S" (0.05, 2.0));
        teleop_max_speed_mps: f64 = 0.8 => env(f64 "LINGTU_TELEOP_MAX_SPEED_MPS");
        teleop_max_yaw_rate: f64 = 1.2 => env(f64 "LINGTU_TELEOP_MAX_YAW_RATE");
        teleop_min_motion_speed_mps: f64 = 0.03 => env(f64 "LINGTU_TELEOP_MIN_MOTION_SPEED_MPS") cli(f64 "--teleop-min-motion-speed-mps");
        max_speed_mps: f64 = 0.8 => env(f64_alias "LINGTU_NAV_MAX_SPEED_MPS" | "LINGTU_NAV_PATH_FOLLOWER_MAX_SPEED_MPS") cli(f64 "--max-speed-mps" | "--path-follower-max-speed-mps") min(0.05);
        min_speed_mps: f64 = 0.05 => env(f64 "LINGTU_NAV_PATH_FOLLOWER_MIN_SPEED_MPS") cli(f64 "--path-follower-min-speed-mps");
        max_accel_mps2: f64 = 1.2 => env(f64_alias "LINGTU_NAV_MAX_ACCEL_MPS2" | "LINGTU_NAV_PATH_FOLLOWER_MAX_ACCEL_MPS2") cli(f64 "--max-accel-mps2" | "--path-follower-max-accel-mps2") min(0.1);
        max_yaw_rate_rad_s: f64 = 1.2 => env(f64 "LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_RATE_RAD_S") cli(f64 "--path-follower-max-yaw-rate-rad-s") min(0.1);
        max_yaw_accel_rad_s2: f64 = 2.0 => env(f64 "LINGTU_NAV_PATH_FOLLOWER_MAX_YAW_ACCEL_RAD_S2") cli(f64 "--path-follower-max-yaw-accel-rad-s2");
        smoother_x_decel_mps2: Option<f64> = None => env(opt_f64_pos_clamp "LINGTU_NAV_SMOOTHER_X_DECEL_MPS2" (0.5, 10.0));
        smoother_y_decel_mps2: Option<f64> = None => env(opt_f64_pos_clamp "LINGTU_NAV_SMOOTHER_Y_DECEL_MPS2" (0.5, 10.0));
        smoother_yaw_decel_rad_s2: Option<f64> = None => env(opt_f64_pos_clamp "LINGTU_NAV_SMOOTHER_YAW_DECEL_RADPS2" (0.5, 15.0));
        heading_align_enter_rad: f64 = 0.9 => env(f64 "LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_ENTER_RAD") cli(f64 "--path-follower-heading-align-enter-rad");
        heading_align_exit_rad: f64 = 0.35 => env(f64 "LINGTU_NAV_PATH_FOLLOWER_HEADING_ALIGN_EXIT_RAD") cli(f64 "--path-follower-heading-align-exit-rad");
        goal_reached_m: f64 = 0.25 => env(f64 "LINGTU_NAV_GOAL_REACHED_M") cli(f64 "--goal-reached-m" | "--path-follower-goal-tolerance-m");
        goal_height_tolerance_m: f64 = 0.75 => env(f64 "LINGTU_NAV_GOAL_HEIGHT_TOLERANCE_M");
        recovery_translation_speed_mps: f64 = 0.42 => env(f64 "LINGTU_NAV_RECOVERY_TRANSLATION_SPEED_MPS") cli(f64 "--recovery-translation-speed-mps");
        local_block_replan_timeout_s: f64 = 1.5 => env(f64 "LINGTU_NAV_LOCAL_BLOCK_REPLAN_TIMEOUT_S") cli(f64 "--local-block-replan-timeout-s");
        max_recoveries: i32 = 3 => env(parse "LINGTU_NAV_MAX_RECOVERIES") cli(i32 "--max-recoveries");
        recovery_backoff_s: f64 = 0.5;
        recovery_progress_reset_m: f64 = 0.5;
        recovery_rotate_speed: f64 = 0.85 => env(f64 "LINGTU_NAV_RECOVERY_ROTATE_SPEED") cli(f64 "--recovery-rotate-speed");
        recovery_escape_distance_m: f64 = 0.35;
        recovery_timeout_s: f64 = 10.0 => env(f64 "LINGTU_NAV_RECOVERY_TIMEOUT_S") cli(f64 "--recovery-timeout-s");
        velocity_smoother_enabled: bool = false => env(bool "LINGTU_NAV_SMOOTHER_ENABLED");
        obstacle_voxel_size_m: f64 = 0.05 => env(f64 "LINGTU_NAV_OBSTACLE_VOXEL_SIZE_M") cli(f64 "--obstacle-voxel-size-m") clamp(0.03, 0.25);
        live_obstacle_inflation_radius_m: f64 = 0.0 => env(f64 "LINGTU_NAV_LIVE_OBSTACLE_INFLATION_RADIUS_M") cli(f64 "--live-obstacle-inflation-radius-m");
        live_obstacle_ray_clear_max_range_m: f64 = 5.0 => env(f64 "LINGTU_NAV_LIVE_OBSTACLE_RAY_CLEAR_MAX_RANGE_M") cli(f64 "--live-obstacle-ray-clear-max-range-m");
        live_obstacle_min_hits: u32 = 1 => env(u32_clamp "LINGTU_NAV_LIVE_OBSTACLE_MIN_HITS" (1, 4)) cli(u32_1_4 "--live-obstacle-min-hits");
        collision_cylinder_radius_m: f64 = 0.28 => cli(f64 "--collision-cylinder-radius-m");
        collision_cylinder_offset_m: f64 = 0.15 => cli(f64 "--collision-cylinder-offset-m");
        vehicle_width_m: f64 = 0.0;
        collision_hard_margin_m: f64 = 0.0;
        /// Half-length and half-width for turns and MPPI, including the platform's XY margin.
        turn_half_extents_m: Option<[f64; 2]> = None;
        collision_clearance_below_m: f64 = 0.20 => env(f64 "LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M") cli(f64 "--collision-clearance-below-m");
        collision_clearance_above_m: f64 = 0.80 => env(f64 "LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M") cli(f64 "--collision-clearance-above-m");
        max_step_height_m: f64 = 0.25;
        min_tread_depth_m: f64 = 0.20 => env(f64 "LINGTU_NAV_MIN_TREAD_DEPTH_M");
        max_climb_pitch_rad: f64 = 0.70 => env(f64 "LINGTU_NAV_MAX_CLIMB_PITCH_RAD");
        lower_body_half_length_m: f64 = 0.0 => env(f64 "LINGTU_NAV_LOWER_BODY_HALF_LENGTH_M");
        lower_body_half_width_m: f64 = 0.0 => env(f64 "LINGTU_NAV_LOWER_BODY_HALF_WIDTH_M");
        wheelbase_half_length_m: f64 = 0.0 => env(f64 "LINGTU_NAV_WHEELBASE_HALF_LENGTH_M");
        track_half_width_m: f64 = 0.0 => env(f64 "LINGTU_NAV_TRACK_HALF_WIDTH_M");
        sensor_offset_x_m: f64 = 0.0 => env(f64 "LINGTU_NAV_SENSOR_OFFSET_X_M") cli(f64 "--sensor-offset-x-m");
        sensor_offset_y_m: f64 = 0.0 => env(f64 "LINGTU_NAV_SENSOR_OFFSET_Y_M") cli(f64 "--sensor-offset-y-m");
        sensor_offset_z_m: f64 = 0.35 => env(f64 "LINGTU_NAV_SENSOR_OFFSET_Z_M") cli(f64 "--sensor-offset-z-m");
        sensor_roll_rad: f64 = 0.0 => env(f64 "LINGTU_NAV_SENSOR_ROLL_RAD") cli(f64 "--sensor-roll-rad");
        sensor_pitch_rad: f64 = 0.0 => env(f64 "LINGTU_NAV_SENSOR_PITCH_RAD") cli(f64 "--sensor-pitch-rad");
        sensor_yaw_rad: f64 = 0.0 => env(f64 "LINGTU_NAV_SENSOR_YAW_RAD") cli(f64 "--sensor-yaw-rad");
        // Match rolling exploration window diagonal (~8.5 m) and TARE local_route_radius_m (12 m).
        segment_max_distance_m: f64 = 12.0 => env(f64 "LINGTU_NAV_SEGMENT_MAX_DISTANCE_M") cli(f64 "--segment-max-distance-m");
        segment_max_waypoints: usize = 128 => env(parse "LINGTU_NAV_SEGMENT_MAX_WAYPOINTS") cli(usize "--segment-max-waypoints");
        // Align with traversability graded_risk_cost ([40, 80) slowdown, >= hard -> 100).
        segment_risk_stop: f64 = 75.0 => env(f64 "LINGTU_NAV_SEGMENT_RISK_STOP") cli(f64 "--segment-risk-stop");
        segment_risk_resume: f64 = 68.0 => env(f64 "LINGTU_NAV_SEGMENT_RISK_RESUME") cli(f64 "--segment-risk-resume");
        segment_map_max_age_s: f64 = 1.5 => env(f64 "LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S") cli(f64 "--segment-map-max-age-s");
        odom_max_age_s: f64 = 1.5 => env(f64 "LINGTU_NAV_ODOM_MAX_AGE_S") cli(f64 "--odom-max-age-s");
        cloud_max_age_s: f64 = 2.0 => env(f64 "LINGTU_NAV_CLOUD_MAX_AGE_S") cli(f64 "--cloud-max-age-s");
        tf_max_age_s: f64 = 1.0 => env(f64 "LINGTU_NAV_TF_MAX_AGE_S") cli(f64 "--tf-max-age-s");
        localization_health_max_age_s: f64 = 2.0 => env(f64 "LINGTU_NAV_LOCALIZATION_HEALTH_MAX_AGE_S") cli(f64 "--localization-health-max-age-s");
        driver_control_max_age_s: f64 = 1.0 => env(f64 "LINGTU_NAV_DRIVER_CONTROL_MAX_AGE_S") cli(f64 "--driver-control-max-age-s");
        require_localization_health: Option<bool> = None => env(opt_bool "LINGTU_NAV_REQUIRE_LOCALIZATION_HEALTH") cli(opt_bool "--require-localization-health");
        control_loop_deadline_miss_ratio_limit: f64 = 0.05 => env(f64 "LINGTU_NAV_CONTROL_LOOP_DEADLINE_MISS_RATIO_LIMIT") cli(f64 "--control-loop-deadline-miss-ratio-limit") clamp(0.0, 1.0);
        control_loop_p95_utilization_limit: f64 = 0.85 => env(f64 "LINGTU_NAV_CONTROL_LOOP_P95_UTILIZATION_LIMIT") cli(f64 "--control-loop-p95-utilization-limit") clamp(0.05, 10.0);
        local_map_debug_points: usize = 0 => env(parse "LINGTU_NAV_LOCAL_MAP_DEBUG_POINTS") cli(usize_i32 "--local-map-debug-points");
        depth_supplement: DepthConfig = DepthConfig::default();
        glass_depth_enabled: bool = true => env(bool "LINGTU_NAV_GLASS_DEPTH_ENABLED");
        glass_spec_intensity_min: f32 = DEFAULT_SPEC_INTENSITY_MIN => env(f32_nonneg "LINGTU_NAV_GLASS_SPEC_INTENSITY_MIN");
        octo_options: LtMlsPlannerConfig = default_planner_config();
        terrain_semantics_enabled: bool = true => env(bool "LINGTU_TERRAIN_SEMANTICS_ENABLED");
        terrain_cost_params: TerrainCostParams = TerrainCostParams::default();
    }
    nested {
        depth_supplement.enabled                     => env(bool "LINGTU_NAV_DEPTH_SUPPLEMENT_ENABLED") cli(bool "--depth-supplement");
        depth_supplement.min_range_m                 => env(f64 "LINGTU_NAV_DEPTH_MIN_RANGE_M") clamp(0.10, 2.0);
        depth_supplement.max_range_m                 => env(f64 "LINGTU_NAV_DEPTH_MAX_RANGE_M");
        depth_supplement.max_hz                      => env(f64 "LINGTU_NAV_DEPTH_MAX_HZ") clamp(1.0, 30.0);
        depth_supplement.pixel_stride                => env(parse "LINGTU_NAV_DEPTH_STRIDE") clamp(1, 16);
        depth_supplement.confirm_frames              => env(parse "LINGTU_NAV_DEPTH_CONFIRM_FRAMES") clamp(1, 5);
        depth_supplement.ttl_s                       => env(f64 "LINGTU_NAV_DEPTH_TTL_S") clamp(0.10, 2.0);
        depth_supplement.depth_scale                 => env(f64_pos "LINGTU_NAV_DEPTH_SCALE");
        depth_supplement.shm_name                    => env(opt_str_alias "LINGTU_NAV_DEPTH_SHM" | "LINGTU_CAMERA_DEPTH_SHM");
        octo_options.search_resolution_m             => env(f64 "LINGTU_NAV_OCTO_SEARCH_RESOLUTION_M") cli(f64 "--octo-search-resolution-m");
        octo_options.surface_closing_radius_m        => env(f64 "LINGTU_NAV_OCTO_SURFACE_CLOSING_RADIUS_M") cli(f64 "--octo-surface-closing-radius-m");
        octo_options.floor_change_penalty            => env(f64 "LINGTU_NAV_OCTO_FLOOR_CHANGE_PENALTY") cli(f64 "--octo-floor-change-penalty");
        octo_options.max_step_height                 => env(f64 "LINGTU_NAV_OCTO_MAX_STEP_HEIGHT_M") cli(f64 "--octo-max-step-height-m");
        octo_options.max_slope                       => env(f64 "LINGTU_NAV_OCTO_MAX_SLOPE") cli(f64 "--octo-max-slope");
        octo_options.max_iterations                  => env(parse "LINGTU_NAV_OCTO_MAX_ITERATIONS") cli(i32 "--octo-max-iterations");
        octo_options.ground_support                  => env(u8_bool "LINGTU_NAV_OCTO_GROUND_SUPPORT") cli(u8_bool "--octo-ground-support");
        octo_options.support_height_m                => env(f64 "LINGTU_NAV_OCTO_SUPPORT_HEIGHT_M") cli(f64 "--octo-support-height-m");
        octo_options.support_height_tolerance_m      => env(f64 "LINGTU_NAV_OCTO_SUPPORT_HEIGHT_TOLERANCE_M") cli(f64 "--octo-support-height-tolerance-m");
        octo_options.snap_search_radius_cells        => env(parse "LINGTU_NAV_OCTO_SNAP_RADIUS_CELLS") cli(i32 "--octo-snap-radius-cells");
        octo_options.terminal_goal_tolerance_m       => env(f64 "LINGTU_NAV_OCTO_TERMINAL_GOAL_TOLERANCE_M") cli(f64 "--octo-terminal-goal-tolerance-m");
        octo_options.terminal_goal_xy_tolerance_m    => env(f64 "LINGTU_NAV_OCTO_TERMINAL_GOAL_XY_TOLERANCE_M") cli(f64 "--octo-terminal-goal-xy-tolerance-m");
        octo_options.terminal_goal_z_tolerance_m     => env(f64 "LINGTU_NAV_OCTO_TERMINAL_GOAL_Z_TOLERANCE_M") cli(f64 "--octo-terminal-goal-z-tolerance-m");
        octo_options.body_collision                  => env(u8_bool "LINGTU_NAV_OCTO_BODY_COLLISION") cli(u8_bool "--octo-body-collision");
        octo_options.direct_support_only             => env(u8_bool "LINGTU_NAV_OCTO_DIRECT_SUPPORT_ONLY") cli(u8_bool "--octo-direct-support-only");
        octo_options.obstacle_clearance_radius_cells => env(parse "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_RADIUS_CELLS") cli(i32 "--octo-obstacle-clearance-radius-cells");
        octo_options.obstacle_clearance_weight       => env(f64 "LINGTU_NAV_OCTO_OBSTACLE_CLEARANCE_WEIGHT") cli(f64 "--octo-obstacle-clearance-weight");
        terrain_cost_params.risk_weight              => env(f64_nonneg "LINGTU_TERRAIN_SEMANTICS_RISK_WEIGHT");
        terrain_cost_params.non_pref_weight          => env(f64_nonneg "LINGTU_TERRAIN_SEMANTICS_NON_PREF_WEIGHT");
        terrain_cost_params.unsteppable_bonus        => env(f64_nonneg "LINGTU_TERRAIN_SEMANTICS_UNSTEPPABLE_BONUS");
        terrain_cost_params.min_observed             => env(u8_i64_clamp "LINGTU_TERRAIN_SEMANTICS_MIN_OBS" (1, 255));
    }
    // Compatibility no-ops still passed by sim/scripts/mujoco/ runners.
    noop_cli [
        "--use-traversability-cost", "--corridor-lookahead-m", "--max-obstacle-points",
        "--local-planner-obstacle-height-max-m", "--traversability-max-age-s",
        "--terrain-map-max-age-s", "--cloud-pose-max-gap-s", "--input-future-tolerance-s",
        "--waypoint-reached-m", "--path-follower-lookahead-m", "--octo-support-depth-cells",
        "--octo-support-patch-radius-cells", "--octo-support-patch-min-samples",
        "--octo-enable-preblocked-costmap", "--octo-preblocked-radius-cells",
        "--octo-preblocked-weight", "--octo-lowest-traversable-only",
        "--octo-same-floor-preference", "--octo-same-floor-z-tolerance-m",
    ]
}

impl NavdConfig {
    pub fn parse_args(args: &[String]) -> Result<Option<Self>, String> {
        let mut cfg = Self::default();
        cfg.terrain_cost_params.min_observed = DEFAULT_MIN_OBSERVED;
        cfg.apply_env_fields()?;

        if let Some(v) = env_opt("LINGTU_DDS_DOMAIN_ID")
            .or_else(|| env_opt("LINGTU_DDS_DOMAIN"))
            .or_else(|| env_opt("CYCLONEDDS_DOMAIN_ID"))
        {
            cfg.domain_id = v.parse().map_err(|_| "invalid LINGTU_DDS_DOMAIN_ID")?;
        }
        if cfg.status_file.is_none() {
            if let Some(root) = env_opt("LINGTU_SESSION_ROOT") {
                cfg.status_file = Some(PathBuf::from(root).join("nav.status.json"));
            }
        }

        let mut length = env_f64("LINGTU_NAV_VEHICLE_LENGTH_M")?;
        let mut width = env_f64("LINGTU_NAV_VEHICLE_WIDTH_M")?;
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M")? {
            cfg.collision_cylinder_radius_m = v;
        } else if let Some(w) = width.filter(|&w| w > 0.0) {
            cfg.collision_cylinder_radius_m = (0.5 * w).max(0.15);
        }
        if let Some(v) = env_f64("LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M")? {
            cfg.collision_cylinder_offset_m = v;
        } else if let Some(l) = length.filter(|&l| l > 0.0) {
            cfg.collision_cylinder_offset_m =
                (0.5 * l - cfg.collision_cylinder_radius_m).clamp(0.0, 0.5);
        }

        let max_step_height_explicit = if let Some(v) = env_f64("LINGTU_NAV_MAX_STEP_HEIGHT_M")? {
            cfg.max_step_height_m = v;
            true
        } else {
            false
        };
        if let Some(v) = env_opt("LINGTU_NAV_CAMERA_TO_BODY") {
            cfg.depth_supplement.camera_to_body = parse_csv_pose6(&v, "LINGTU_NAV_CAMERA_TO_BODY")?;
            cfg.depth_supplement.extrinsic_set = true;
        }
        let terrain_support_explicit =
            if let Some(v) = env_f64("LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M")? {
                cfg.terrain_cost_params.support_height_m = v.max(0.0);
                true
            } else {
                false
            };

        let mut i = 0usize;
        while i < args.len() {
            let a = args[i].as_str();
            if !cfg.apply_cli_flag(a, args, &mut i)? {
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
                    "--global-planner" => {
                        let low = next_arg(args, &mut i, a)?.to_ascii_lowercase();
                        if low != "octoplanner3d" && low != "octo" {
                            return Err("--global-planner expects octoplanner3d".to_owned());
                        }
                    }
                    "--local-planner" => {
                        if !next_arg(args, &mut i, a)?.eq_ignore_ascii_case("scan") {
                            return Err("--local-planner expects scan".to_owned());
                        }
                    }
                    "--vehicle-length-m" => length = Some(arg_f64(args, &mut i, a)?),
                    "--vehicle-width-m" => width = Some(arg_f64(args, &mut i, a)?),
                    other => return Err(format!("unknown argument: {other}")),
                }
            }
            i += 1;
        }

        // RunPlan exports RobotConfig.collision_hard_margin under this existing name.
        let margin = env_f64("LINGTU_TELEOP_OBSTACLE_MARGIN_M")?.unwrap_or(0.0);
        if !margin.is_finite() || margin < 0.0 {
            return Err("invalid vehicle dimensions or collision margin".into());
        }
        cfg.collision_hard_margin_m = margin;
        if let Some(w) = width {
            if !w.is_finite() || w <= 0.0 {
                return Err("invalid vehicle dimensions or collision margin".into());
            }
            cfg.vehicle_width_m = w;
        }
        if let (Some(l), Some(w)) = (length, width) {
            if !l.is_finite() || l <= 0.0 {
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
        cfg.apply_clamps();
        cfg.depth_supplement.max_range_m = cfg
            .depth_supplement
            .max_range_m
            .clamp(cfg.depth_supplement.min_range_m + 0.20, 5.0);
        cfg.octo_options.robot_radius = cfg.collision_cylinder_radius_m.max(0.10);
        cfg.octo_options.body_offset_m = cfg.collision_cylinder_offset_m.max(0.0);
        cfg.octo_options.body_clearance_below_m = cfg.collision_clearance_below_m.max(0.0);
        cfg.octo_options.body_clearance_above_m = cfg.collision_clearance_above_m.max(0.0);
        if !(cfg.octo_options.support_height_m.is_finite()
            && cfg.octo_options.support_height_m > 0.05)
        {
            cfg.octo_options.support_height_m = cfg.effective_support_height_m();
        }
        if !max_step_height_explicit && pos_f64(cfg.octo_options.max_step_height).is_some() {
            cfg.max_step_height_m = cfg.octo_options.max_step_height;
        }
        if !terrain_support_explicit && cfg.octo_options.support_height_m > 0.0 {
            cfg.terrain_cost_params.support_height_m = cfg.octo_options.support_height_m;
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
        let lin_decel = (self.max_accel_mps2 * 1.5).max(1.5);
        let axis = |lim: f64, acc, dec| LtNavAxisLimits {
            minimum: -lim,
            maximum: lim,
            acceleration: acc,
            deceleration: dec,
        };
        LtNavSmootherConfig {
            x: axis(vmax, self.max_accel_mps2, self.smoother_x_decel_mps2.unwrap_or(lin_decel).max(0.5)),
            y: axis(vmax, self.max_accel_mps2, self.smoother_y_decel_mps2.unwrap_or(lin_decel).max(0.5)),
            yaw: axis(
                wmax,
                self.max_yaw_accel_rad_s2,
                self.smoother_yaw_decel_rad_s2
                    .unwrap_or((self.max_yaw_accel_rad_s2 * 1.5).max(2.0))
                    .max(1.0),
            ),
            target_timeout_s: 0.5,
            max_step_s: 0.25,
            future_tolerance_s: 0.1,
        }
    }

    pub fn base_safety_config(
        &self,
        is_teleop: bool,
        task_speed_limit: Option<f64>,
    ) -> LtNavCmdSafetyConfig {
        let mut max_speed = if is_teleop { self.teleop_max_speed_mps } else { self.max_speed_mps };
        if let Some(lim) = task_speed_limit.and_then(pos_f64) {
            max_speed = max_speed.min(lim);
        }
        LtNavCmdSafetyConfig {
            max_speed_mps: max_speed,
            max_yaw_rate: if is_teleop { self.teleop_max_yaw_rate } else { self.max_yaw_rate_rad_s },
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
        cfg.min_rotate_speed = cfg.min_rotate_speed.min(cfg.rotate_speed);
        cfg.escape_distance_m = self.recovery_escape_distance_m.clamp(0.15, 0.48);
        cfg.timeout_s = self.recovery_timeout_s.max(1.0);
        cfg
    }

    pub fn effective_support_height_m(&self) -> f64 {
        if self.octo_options.support_height_m.is_finite()
            && self.octo_options.support_height_m > 0.05
        {
            self.octo_options.support_height_m
        } else {
            self.collision_clearance_below_m + 0.18
        }
    }

    pub fn effective_lower_half_length_m(&self) -> f64 {
        pos_f64(self.lower_body_half_length_m).unwrap_or_else(|| {
            let base = (self.collision_cylinder_offset_m + self.collision_cylinder_radius_m).max(0.25);
            self.turn_half_extents_m.map_or(base, |e| base.max(e[0]))
        })
    }

    pub fn effective_lower_half_width_m(&self) -> f64 {
        pos_f64(self.lower_body_half_width_m).unwrap_or_else(|| {
            let base = self.collision_cylinder_radius_m.max(0.18);
            self.turn_half_extents_m.map_or(base, |e| base.max(e[1]))
        })
    }

    pub fn body_profile_3d(&self) -> BodyProfile3d {
        let base_hl = pos_f64(self.lower_body_half_length_m).unwrap_or_else(|| {
            (self.collision_cylinder_offset_m + self.collision_cylinder_radius_m).max(0.25)
        });
        let base_hw = pos_f64(self.lower_body_half_width_m)
            .unwrap_or_else(|| self.collision_cylinder_radius_m.max(0.18));
        let lower_hl = self.effective_lower_half_length_m();
        let lower_hw = self.effective_lower_half_width_m();
        let clamped_margin = |hi: f64| {
            if self.collision_hard_margin_m.is_finite() {
                self.collision_hard_margin_m.clamp(0.0, hi)
            } else {
                0.0
            }
        };
        let upper_half_length_m = if pos_f64(self.lower_body_half_length_m).is_some() {
            (lower_hl + clamped_margin(0.02)).max(lower_hl)
        } else {
            let upper_hl = (self.collision_cylinder_offset_m + self.collision_cylinder_radius_m).max(0.30);
            self.turn_half_extents_m.map_or(upper_hl, |e| upper_hl.max(e[0]))
        };
        let upper_half_width_m = match (
            pos_f64(self.vehicle_width_m),
            pos_f64(self.lower_body_half_width_m),
        ) {
            (Some(vw), Some(_)) => (0.5 * vw + clamped_margin(0.04)).max(lower_hw),
            _ => {
                let upper_hw = self.collision_cylinder_radius_m.max(0.20);
                self.turn_half_extents_m.map_or(upper_hw, |e| upper_hw.max(e[1]))
            }
        };
        BodyProfile3d {
            support_height_m: self.effective_support_height_m(),
            upper_half_length_m,
            upper_half_width_m,
            upper_clearance_below_m: self.collision_clearance_below_m.max(0.05),
            upper_clearance_above_m: self.collision_clearance_above_m.max(0.18),
            lower_half_length_m: lower_hl,
            lower_half_width_m: lower_hw,
            wheel_ground_margin_m: (self.obstacle_voxel_size_m + 0.03).clamp(0.06, 0.11),
            wheelbase_half_m: pos_f64(self.wheelbase_half_length_m).unwrap_or_else(|| (base_hl * 0.80).max(0.18)),
            track_half_m: pos_f64(self.track_half_width_m).unwrap_or_else(|| (base_hw * 0.72).max(0.14)),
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
            max_occluded_bridge_m: (self.min_tread_depth_m * 2.8).clamp(0.48, 0.64),
        }
    }

    pub(super) fn support_height_m(&self) -> f64 { self.effective_support_height_m() }

    pub fn mppi_config(
        &self,
        acceptance_radius_m: f64,
        task_speed_limit: Option<f64>,
    ) -> Mppi3dConfig {
        let max_speed = task_speed_limit
            .and_then(pos_f64)
            .map_or(self.max_speed_mps, |v| v.min(self.max_speed_mps))
            .clamp(0.10, 2.5);
        let rect_half_extents = if pos_f64(self.lower_body_half_length_m).is_some()
            && pos_f64(self.lower_body_half_width_m).is_some()
        {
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
