use std::path::{Path, PathBuf};

use crate::planner::{
    self, LtMlsPlannerConfig, LT_MLS_ENDPOINT_FAIL_GOAL_SNAP,
    LT_MLS_ENDPOINT_FAIL_START_SNAP, LT_MLS_OUTCOME_CANCELLED, LT_MLS_OUTCOME_EXHAUSTED,
    LT_MLS_OUTCOME_FOUND, LT_MLS_OUTCOME_ITERATION_LIMIT, LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BELOW,
    LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY, LT_MLS_TRAV_FAIL_GROUND_SUPPORT,
    LT_MLS_TRAV_FAIL_OCCUPIED_BODY,
};

use super::*;

/// Default runtime options matching `config/system/settings/global.yaml` and
/// `lingtu::nav::plan::GlobalPlannerOptions`.
pub fn default_planner_config() -> LtMlsPlannerConfig {
    LtMlsPlannerConfig {
        surface_closing_radius_m: 0.20,
        search_resolution_m: 0.10,
        robot_radius: 0.25,
        body_offset_m: 0.0,
        body_clearance_below_m: 0.0,
        body_clearance_above_m: 0.0,
        terminal_goal_tolerance_m: 0.5,
        terminal_goal_xy_tolerance_m: 0.35,
        terminal_goal_z_tolerance_m: 0.75,
        support_height_m: 0.0,
        support_height_tolerance_m: 0.0,
        preblocked_costmap_weight: 0.0,
        floor_change_penalty: DEFAULT_FLOOR_CHANGE_PENALTY,
        max_step_height: DEFAULT_MAX_STEP_HEIGHT_M,
        max_slope: 0.0,
        same_floor_z_tolerance: DEFAULT_SAME_FLOOR_Z_TOLERANCE_M,
        obstacle_clearance_weight: DEFAULT_OBSTACLE_CLEARANCE_WEIGHT,
        max_iterations: DEFAULT_MAX_ITERATIONS,
        snap_search_radius_cells: 6,
        support_depth_cells: 2,
        support_patch_radius_cells: 0,
        support_patch_min_samples: 0,
        preblocked_costmap_radius_cells: 3,
        obstacle_clearance_radius_cells: 2,
        _reserved: 0,
        body_collision: 0,
        ground_support: 1,
        direct_support_only: 0,
        enable_preblocked_costmap: 0,
        lowest_traversable_only: 0,
        same_floor_preference: 0,
        _pad: [0; 2],
    }
}

#[inline]
pub(super) fn nonnegative_or_default(value: f64, fallback: f64) -> f64 {
    if value.is_finite() && value >= 0.0 {
        value
    } else {
        fallback
    }
}

/// Sanitize raw caller options with finite/nonnegative clamping matching
/// legacy `octoplanner3d_core.cpp:192-272`.
pub fn sanitize_planner_config(options: &LtMlsPlannerConfig) -> LtMlsPlannerConfig {
    let terminal_goal_tolerance_m = nonnegative_or_default(options.terminal_goal_tolerance_m, 0.5);
    LtMlsPlannerConfig {
        surface_closing_radius_m: nonnegative_or_default(options.surface_closing_radius_m, 0.20),
        search_resolution_m: nonnegative_or_default(options.search_resolution_m, 0.10),
        robot_radius: if options.robot_radius.is_finite() && options.robot_radius > 0.0 {
            options.robot_radius
        } else {
            DEFAULT_ROBOT_RADIUS_FALLBACK_M
        },
        body_offset_m: nonnegative_or_default(options.body_offset_m, 0.0),
        body_clearance_below_m: if options.body_clearance_below_m.is_finite()
            && options.body_clearance_below_m > 0.0
        {
            options.body_clearance_below_m
        } else {
            0.0
        },
        body_clearance_above_m: if options.body_clearance_above_m.is_finite()
            && options.body_clearance_above_m > 0.0
        {
            options.body_clearance_above_m
        } else {
            0.0
        },
        terminal_goal_tolerance_m,
        terminal_goal_xy_tolerance_m: nonnegative_or_default(
            options.terminal_goal_xy_tolerance_m,
            terminal_goal_tolerance_m,
        ),
        terminal_goal_z_tolerance_m: nonnegative_or_default(
            options.terminal_goal_z_tolerance_m,
            0.75,
        ),
        support_height_m: if options.support_height_m.is_finite() && options.support_height_m > 0.0
        {
            options.support_height_m
        } else {
            0.0
        },
        support_height_tolerance_m: nonnegative_or_default(options.support_height_tolerance_m, 0.0),
        preblocked_costmap_weight: nonnegative_or_default(options.preblocked_costmap_weight, 0.0),
        floor_change_penalty: nonnegative_or_default(
            options.floor_change_penalty,
            DEFAULT_FLOOR_CHANGE_PENALTY,
        ),
        max_step_height: nonnegative_or_default(options.max_step_height, DEFAULT_MAX_STEP_HEIGHT_M),
        max_slope: nonnegative_or_default(options.max_slope, 0.0),
        same_floor_z_tolerance: nonnegative_or_default(
            options.same_floor_z_tolerance,
            DEFAULT_SAME_FLOOR_Z_TOLERANCE_M,
        ),
        obstacle_clearance_weight: nonnegative_or_default(
            options.obstacle_clearance_weight,
            DEFAULT_OBSTACLE_CLEARANCE_WEIGHT,
        ),
        max_iterations: if options.max_iterations > 0 {
            options.max_iterations
        } else {
            DEFAULT_MAX_ITERATIONS
        },
        snap_search_radius_cells: options.snap_search_radius_cells.max(0),
        support_depth_cells: options.support_depth_cells.max(1),
        support_patch_radius_cells: options.support_patch_radius_cells.max(0),
        support_patch_min_samples: options.support_patch_min_samples.clamp(0, 5),
        preblocked_costmap_radius_cells: options.preblocked_costmap_radius_cells.max(0),
        obstacle_clearance_radius_cells: options.obstacle_clearance_radius_cells.max(0),
        _reserved: 0,
        body_collision: u8::from(options.body_collision != 0),
        ground_support: u8::from(options.ground_support != 0),
        direct_support_only: u8::from(options.direct_support_only != 0),
        enable_preblocked_costmap: u8::from(options.enable_preblocked_costmap != 0),
        lowest_traversable_only: u8::from(options.lowest_traversable_only != 0),
        same_floor_preference: u8::from(options.same_floor_preference != 0),
        _pad: [0; 2],
    }
}

/// Effective-only 13-element preparation profile key covering every parameter
/// that affects surface extraction, sparse graph build, or voxelization.
/// Inert legacy fields are excluded so changing them never invalidates cache.
pub fn preparation_profile(cfg: &LtMlsPlannerConfig) -> [f64; PREPARATION_PROFILE_LEN] {
    let norm = |v: f64| if v == 0.0 { 0.0 } else { v };
    [
        norm(cfg.surface_closing_radius_m),
        norm(cfg.search_resolution_m),
        norm(cfg.robot_radius),
        norm(cfg.body_offset_m),
        norm(cfg.body_clearance_below_m),
        norm(cfg.body_clearance_above_m),
        f64::from(u8::from(cfg.direct_support_only != 0)),
        norm(cfg.support_height_m),
        norm(cfg.floor_change_penalty),
        norm(cfg.max_step_height),
        norm(cfg.max_slope),
        f64::from(cfg.obstacle_clearance_radius_cells),
        norm(cfg.obstacle_clearance_weight),
    ]
}

/// Deterministic FNV-1a `.nav/profile-<16hex>.bin` slot path so distinct
/// effective profiles coexist while map/epoch updates atomically replace one slot.
pub fn profile_slot_path(
    cache_dir: &Path,
    identity: &MapIdentity,
    profile: &[f64; PREPARATION_PROFILE_LEN],
) -> PathBuf {
    let mut h: u64 = 14_695_981_039_346_656_037;
    let mut mix_bytes = |bytes: &[u8]| {
        for &b in bytes {
            h ^= u64::from(b);
            h = h.wrapping_mul(1_099_511_628_211);
        }
    };
    let mut mix_str = |s: &str| {
        mix_bytes(&(s.len() as u64).to_le_bytes());
        mix_bytes(s.as_bytes());
    };
    mix_str(&identity.map_id);
    mix_str(&identity.frame_id);
    for &v in profile {
        let normalized = if v == 0.0 { 0.0 } else { v };
        mix_bytes(&normalized.to_bits().to_le_bytes());
    }
    cache_dir.join(format!("profile-{h:016x}.bin"))
}

pub fn pcd_voxel_resolution(cfg: &LtMlsPlannerConfig) -> f64 {
    if cfg.search_resolution_m.is_finite() && cfg.search_resolution_m >= 0.20 {
        cfg.search_resolution_m
    } else {
        0.20
    }
}

pub fn is_pcd_map_path(path: &Path) -> bool {
    matches!(
        path.extension().and_then(|e| e.to_str()),
        Some("pcd") | Some("PCD")
    )
}

pub fn require_pcd_map_path(path: &Path) -> Result<(), SessionError> {
    if path.as_os_str().is_empty() {
        return Err(SessionError("map_path must not be empty".to_string()));
    }
    if !path.exists() {
        return Err(SessionError(format!(
            "map_path does not exist: {}",
            path.display()
        )));
    }
    if !is_pcd_map_path(path) {
        return Err(SessionError(format!(
            "OctoPlanner3D requires a .pcd point-cloud map (OctoMap .ot/.bt is no longer supported): {}",
            path.display()
        )));
    }
    Ok(())
}

pub fn validate_temporary_overlay(overlay: &TemporaryOverlay) -> Option<&'static str> {
    if overlay.is_empty() {
        return None;
    }
    if overlay.revision == 0 {
        return Some("temporary_overlay_revision_missing");
    }
    if overlay.frame_epoch == 0 {
        return Some("temporary_overlay_frame_epoch_missing");
    }
    if overlay.obstacle_generation == 0 {
        return Some("temporary_overlay_obstacle_generation_missing");
    }
    if overlay.blocked_regions.len() > MAX_TEMPORARY_BLOCKED_REGIONS {
        return Some("temporary_overlay_region_limit_exceeded");
    }
    for region in &overlay.blocked_regions {
        let min_x = region.center.x - region.radius_xy_m;
        let max_x = region.center.x + region.radius_xy_m;
        let min_y = region.center.y - region.radius_xy_m;
        let max_y = region.center.y + region.radius_xy_m;
        if !region.center.finite()
            || !region.radius_xy_m.is_finite()
            || !region.min_z.is_finite()
            || !region.max_z.is_finite()
            || !min_x.is_finite()
            || !max_x.is_finite()
            || !min_y.is_finite()
            || !max_y.is_finite()
            || region.radius_xy_m <= 0.0
            || region.min_z > region.max_z
        {
            return Some("temporary_overlay_region_invalid");
        }
    }
    None
}

pub fn validate_temporary_overlay_for_bounds(
    resolution: f64,
    bounds: LtMlsMetricRegion,
    overlay: &TemporaryOverlay,
) -> Option<&'static str> {
    if overlay.is_empty() {
        return None;
    }
    if !resolution.is_finite() || resolution <= 0.0 {
        return Some("temporary_overlay_map_resolution_invalid");
    }
    let mut total_cells = 0.0_f64;
    for region in &overlay.blocked_regions {
        let min_x = bounds.min.x.max(region.center.x - region.radius_xy_m);
        let max_x = bounds.max.x.min(region.center.x + region.radius_xy_m);
        let min_y = bounds.min.y.max(region.center.y - region.radius_xy_m);
        let max_y = bounds.max.y.min(region.center.y + region.radius_xy_m);
        let min_z = bounds.min.z.max(region.min_z);
        let max_z = bounds.max.z.min(region.max_z);
        if min_x > max_x || min_y > max_y || min_z > max_z {
            continue;
        }
        let x_cells = ((max_x - min_x) / resolution).ceil() + 1.0;
        let y_cells = ((max_y - min_y) / resolution).ceil() + 1.0;
        let z_cells = ((max_z - min_z) / resolution).ceil() + 1.0;
        let region_cells = x_cells * y_cells * z_cells;
        if !region_cells.is_finite()
            || region_cells <= 0.0
            || region_cells > MAX_TEMPORARY_OVERLAY_RASTER_CELLS - total_cells
        {
            return Some("temporary_overlay_raster_budget_exceeded");
        }
        total_cells += region_cells;
    }
    None
}

pub fn query_stage_name(stage: u32) -> &'static str {
    match stage {
        LT_MLS_QUERY_GOAL_ATTACH => "goal_attach",
        LT_MLS_QUERY_START_ATTACH => "start_attach",
        LT_MLS_QUERY_ENDPOINT_ATTACH => "endpoint_attach",
        LT_MLS_QUERY_EDGE_SEARCH => "edge_search",
        LT_MLS_QUERY_ROUTE_GEOMETRY => "route_geometry",
        LT_MLS_QUERY_BUDGET => "budget",
        LT_MLS_QUERY_CANCELLED => "cancelled",
        _ => "none",
    }
}

pub(super) fn validate_pose(pose: LtMlsPose) -> Result<(), SessionError> {
    if !pose.point.finite() || (pose.has_yaw != 0 && !pose.yaw.is_finite()) {
        return Err(SessionError("point contains non-finite value".to_string()));
    }
    Ok(())
}

pub(super) fn elapsed_ms_since(started: Instant) -> f64 {
    started.elapsed().as_secs_f64() * 1000.0
}

pub(super) fn empty_plan_result(req: &PlanRequest) -> PlanResult {
    PlanResult {
        ok: false,
        reached_goal: false,
        cancelled: false,
        failure_reason: String::new(),
        path: Vec::new(),
        goal_error_m: -1.0,
        goal_xy_error_m: -1.0,
        goal_z_error_m: -1.0,
        elapsed_ms: 0.0,
        options: req.options,
        meta: LtMlsPlanMeta {
            failure_segment: -1,
            ..LtMlsPlanMeta::default()
        },
        rust_fallback: false,
        rust_failure_kind: "none",
        rust_failure: String::new(),
        rust_failure_stage: "none",
        rust_query_failures: 0,
        rust_geometry_rejections: 0,
        rust_other_failures: 0,
        overlay_revision: req.temporary_overlay.revision,
        overlay_frame_epoch: req.temporary_overlay.frame_epoch,
        overlay_obstacle_generation: req.temporary_overlay.obstacle_generation,
    }
}

pub(super) fn cancelled_result(req: &PlanRequest, started: Instant) -> PlanResult {
    let mut res = empty_plan_result(req);
    res.cancelled = true;
    res.failure_reason = "cancelled".to_string();
    res.elapsed_ms = elapsed_ms_since(started);
    res
}

pub(super) fn invalid_overlay_result(req: &PlanRequest, reason: &str, started: Instant) -> PlanResult {
    let mut res = empty_plan_result(req);
    res.failure_reason = reason.to_string();
    res.elapsed_ms = elapsed_ms_since(started);
    res
}

pub(super) fn endpoint_failure_reason(meta: &LtMlsPlanMeta) -> &'static str {
    match meta.endpoint_failure {
        LT_MLS_ENDPOINT_FAIL_START_SNAP => {
            if meta.start_raw_outside_bounds != 0 {
                return "start_outside_static_map";
            }
            match meta.start_failure {
                LT_MLS_TRAV_FAIL_OCCUPIED_BODY => "start_occupied",
                LT_MLS_TRAV_FAIL_GROUND_SUPPORT => "start_unsupported",
                LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BELOW
                | LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY => "start_temporary_obstacle",
                _ => "start_snap_exhausted",
            }
        }
        LT_MLS_ENDPOINT_FAIL_GOAL_SNAP => {
            if meta.goal_raw_outside_bounds != 0 {
                "goal_outside_static_map"
            } else {
                "goal_snap_exhausted"
            }
        }
        _ => "",
    }
}

pub(super) fn file_cache_stamp(map_path: &Path) -> Option<(u64, i64)> {
    let meta = std::fs::metadata(map_path).ok()?;
    let size = meta.len();
    let modified = meta.modified().ok()?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(d) => i64::try_from(d.as_nanos()).unwrap_or(i64::MAX),
        Err(e) => -(i64::try_from(e.duration().as_nanos()).unwrap_or(i64::MAX)),
    };
    Some((size, mtime_ns))
}

pub(crate) fn build_state_from_pcd(
    map_path: &Path,
    sanitized_cfg: &LtMlsPlannerConfig,
    resolution: f64,
) -> Result<PlannerState, SessionError> {
    let (sc, gc) = planner::derive_surface_and_graph_config(sanitized_cfg, resolution)
        .map_err(|code| SessionError(format!("invalid MLS surface/graph config: {code}")))?;
    PlannerState::from_pcd_path(
        map_path,
        resolution,
        SurfaceConfig {
            clearance_cells: sc.clearance_cells,
            closing_passes: sc.closing_passes,
            closing_radius_cells: sc.closing_radius_cells,
        },
        GraphConfig {
            node_spacing_cells: gc.node_spacing_cells,
            max_link_cells: gc.max_link_cells,
            wall_clearance_cells: gc.wall_clearance_cells,
            wall_buffer_cells: gc.wall_buffer_cells,
            wall_buffer_weight: gc.wall_buffer_weight,
            step_penalty_weight: gc.step_penalty_weight,
            max_slope: gc.max_slope,
            max_step_cells: gc.max_step_cells,
            horizontal_hop_cells: gc.horizontal_hop_cells,
        },
    )
    .map_err(|e| SessionError(e.0))
}

pub(super) fn execute_prepared_plan(
    state: &PlannerState,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    sanitized_cfg: &LtMlsPlannerConfig,
    req: &PlanRequest,
    no_go: &[LtMlsMetricRegion],
    mut cancel: impl FnMut() -> bool,
    started: Instant,
) -> Result<PlanResult, SessionError> {
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    validate_pose(req.start)?;
    validate_pose(req.goal)?;

    let mut result = empty_plan_result(req);
    let plan_outcome = planner::plan_route(
        state,
        sanitized_cfg,
        resolution,
        bounds,
        req.start,
        req.goal,
        no_go,
        &req.temporary_overlay.blocked_regions,
        &mut cancel,
    );

    match plan_outcome {
        Err(code) => {
            if cancel() {
                return Ok(cancelled_result(req, started));
            }
            result.rust_failure_kind = "query";
            result.rust_failure = if code == -5 {
                "Rust ground route has no poses".to_string()
            } else {
                format!("Rust ground query failed: {code}")
            };
            result.rust_query_failures = 1;
            result.failure_reason = "empty_path".to_string();
            result.elapsed_ms = elapsed_ms_since(started);
            Ok(result)
        }
        Ok((poses, meta)) => {
            result.meta = meta;
            result.rust_failure_stage = query_stage_name(meta.failure_stage);
            if meta.outcome == LT_MLS_OUTCOME_CANCELLED || cancel() {
                return Ok(cancelled_result(req, started));
            }
            match meta.outcome {
                LT_MLS_OUTCOME_ITERATION_LIMIT => {
                    result.rust_failure_kind = "query";
                    result.rust_failure = "Rust ground route budget exhausted".to_string();
                    result.failure_reason = "search_iteration_limit".to_string();
                }
                LT_MLS_OUTCOME_EXHAUSTED => {
                    result.rust_failure_kind = "query";
                    result.rust_query_failures = 1;
                    result.rust_failure = match meta.endpoint_failure {
                        LT_MLS_ENDPOINT_FAIL_GOAL_SNAP => {
                            "Rust goal has no admissible surface".to_string()
                        }
                        LT_MLS_ENDPOINT_FAIL_START_SNAP => {
                            "Rust start has no admissible surface".to_string()
                        }
                        _ => format!(
                            "Rust ground route exhausted at {}",
                            result.rust_failure_stage
                        ),
                    };
                    let ep = endpoint_failure_reason(&meta);
                    result.failure_reason = if ep.is_empty() {
                        "empty_path".to_string()
                    } else {
                        ep.to_string()
                    };
                }
                LT_MLS_OUTCOME_FOUND if !poses.is_empty() => {
                    let last = poses.last().unwrap().point;
                    let dx = last.x - req.goal.point.x;
                    let dy = last.y - req.goal.point.y;
                    let dz = last.z - req.goal.point.z;
                    result.goal_error_m = (dx * dx + dy * dy + dz * dz).sqrt();
                    result.goal_xy_error_m = dx.hypot(dy);
                    result.goal_z_error_m = dz.abs();
                    let terminal_xy_tol = nonnegative_or_default(
                        req.options.terminal_goal_xy_tolerance_m,
                        nonnegative_or_default(req.options.terminal_goal_tolerance_m, 0.5),
                    );
                    result.reached_goal =
                        result.goal_xy_error_m <= terminal_xy_tol + METRIC_TOLERANCE_EPSILON_M;
                    result.path = poses;
                    result.ok = true;
                }
                _ => {
                    let ep = endpoint_failure_reason(&meta);
                    result.failure_reason = if ep.is_empty() {
                        "empty_path".to_string()
                    } else {
                        ep.to_string()
                    };
                }
            }
            result.elapsed_ms = elapsed_ms_since(started);
            Ok(result)
        }
    }
}

