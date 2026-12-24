//! Single-source-of-truth OctoPlanner3D planning session, `.nav/` disk cache,
//! temporary-overlay validation, live obstacle clearing, and slice projection.

use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{Instant, UNIX_EPOCH};

use crate::cache::{self, CacheMeta};
use crate::planner::{
    self, LtMlsExternalBlockedRegion, LtMlsPlanMeta, LtMlsPlannerConfig,
    LT_MLS_ENDPOINT_FAIL_GOAL_SNAP, LT_MLS_ENDPOINT_FAIL_START_SNAP, LT_MLS_OUTCOME_CANCELLED,
    LT_MLS_OUTCOME_EXHAUSTED, LT_MLS_OUTCOME_FOUND, LT_MLS_OUTCOME_ITERATION_LIMIT,
    LT_MLS_SLICE_CANCELLED, LT_MLS_SLICE_GRID_LIMIT, LT_MLS_SLICE_OK,
    LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BELOW, LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY,
    LT_MLS_TRAV_FAIL_GROUND_SUPPORT, LT_MLS_TRAV_FAIL_OCCUPIED_BODY,
};
use crate::route_check::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{
    GraphConfig, PlannerState, SurfaceConfig, LT_MLS_QUERY_BUDGET, LT_MLS_QUERY_CANCELLED,
    LT_MLS_QUERY_EDGE_SEARCH, LT_MLS_QUERY_ENDPOINT_ATTACH, LT_MLS_QUERY_GOAL_ATTACH,
    LT_MLS_QUERY_ROUTE_GEOMETRY, LT_MLS_QUERY_START_ATTACH,
};

pub const MAX_TEMPORARY_BLOCKED_REGIONS: usize = 64;
pub const MAX_TEMPORARY_OVERLAY_RASTER_CELLS: f64 = 500_000.0;
pub const DEFAULT_SLICE_MAX_CELLS: u64 = 250_000;
pub const PREPARATION_PROFILE_LEN: usize = 13;

const METRIC_TOLERANCE_EPSILON_M: f64 = 1e-6;
const DEFAULT_MAX_ITERATIONS: i32 = 500_000;
const DEFAULT_ROBOT_RADIUS_FALLBACK_M: f64 = 0.20;
const DEFAULT_FLOOR_CHANGE_PENALTY: f64 = 4.0;
const DEFAULT_MAX_STEP_HEIGHT_M: f64 = 0.25;
const DEFAULT_SAME_FLOOR_Z_TOLERANCE_M: f64 = 0.75;
const DEFAULT_OBSTACLE_CLEARANCE_WEIGHT: f64 = 0.5;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SessionError(pub String);

impl fmt::Display for SessionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for SessionError {}

/// Stable identity of a saved map asset.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MapIdentity {
    pub map_id: String,
    pub content_epoch: i64,
    pub frame_id: String,
}

impl MapIdentity {
    pub fn new(
        map_id: impl Into<String>,
        content_epoch: i64,
        frame_id: impl Into<String>,
    ) -> Self {
        Self {
            map_id: map_id.into(),
            content_epoch,
            frame_id: frame_id.into(),
        }
    }

    pub fn is_valid(&self) -> bool {
        !self.map_id.is_empty() && self.content_epoch > 0 && !self.frame_id.is_empty()
    }

    /// A map is identified by `map_id` and `content_epoch`; `frame_id` is a label.
    pub fn same_map(&self, other: &Self) -> bool {
        self.map_id == other.map_id && self.content_epoch == other.content_epoch
    }
}

/// Request-scoped temporary blockage cylinders overlaying an immutable map.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TemporaryOverlay {
    pub revision: u64,
    pub frame_epoch: u64,
    pub obstacle_generation: u64,
    pub blocked_regions: Vec<LtMlsExternalBlockedRegion>,
}

impl TemporaryOverlay {
    pub fn is_empty(&self) -> bool {
        self.blocked_regions.is_empty()
    }
}

/// Global planning request consumed by [`PlannerSession::run`] and [`run_plan_once`].
#[derive(Clone, Debug)]
pub struct PlanRequest {
    pub start: LtMlsPose,
    pub goal: LtMlsPose,
    pub options: LtMlsPlannerConfig,
    pub temporary_overlay: TemporaryOverlay,
}

impl Default for PlanRequest {
    fn default() -> Self {
        Self {
            start: LtMlsPose::default(),
            goal: LtMlsPose::default(),
            options: default_planner_config(),
            temporary_overlay: TemporaryOverlay::default(),
        }
    }
}

/// Result of a global route query.
#[derive(Clone, Debug)]
pub struct PlanResult {
    pub ok: bool,
    pub reached_goal: bool,
    pub cancelled: bool,
    pub failure_reason: String,
    pub path: Vec<LtMlsPose>,
    pub goal_error_m: f64,
    pub goal_xy_error_m: f64,
    pub goal_z_error_m: f64,
    pub elapsed_ms: f64,
    pub options: LtMlsPlannerConfig,
    pub meta: LtMlsPlanMeta,
    pub rust_fallback: bool,
    pub rust_failure_kind: &'static str,
    pub rust_failure: String,
    pub rust_failure_stage: &'static str,
    pub rust_query_failures: u32,
    pub rust_geometry_rejections: u32,
    pub rust_other_failures: u32,
    pub overlay_revision: u64,
    pub overlay_frame_epoch: u64,
    pub overlay_obstacle_generation: u64,
}

/// Result of a 2D height-slice traversability projection.
#[derive(Clone, Debug)]
pub struct ProjectionResult {
    pub available: bool,
    pub reason: String,
    pub resolution: f64,
    pub rows: i32,
    pub cols: i32,
    pub origin: LtMlsPoint,
    pub reference_z: f64,
    pub cells: Vec<u8>,
}

/// World-frame cleared column passed to [`PlannerSession::clear_observed`].
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMlsObservedClearColumn {
    pub x: f64,
    pub y: f64,
    pub floor_z: f64,
    pub clear_min_z: f64,
    pub clear_max_z: f64,
}

pub type ObservedClearColumn = LtMlsObservedClearColumn;

/// Result of non-blocking in-memory obstacle clearing.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMlsLiveClearResult {
    pub cleared_cells: u64,
    pub resolution_m: f64,
    pub applied: u8,
    pub _pad: [u8; 7],
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LiveClearResult {
    pub applied: bool,
    pub cleared_cells: u64,
    pub resolution_m: f64,
}

/// Session lifecycle counters exposed for observability and benchmarks.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtMlsSessionStats {
    pub map_load_count: u64,
    pub prepare_count: u64,
    pub cache_load_count: u64,
}

pub type SessionStats = LtMlsSessionStats;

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
fn nonnegative_or_default(value: f64, fallback: f64) -> f64 {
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

pub fn pcd_voxel_resolution(_cfg: &LtMlsPlannerConfig) -> f64 {
    // Keep PCD voxelization fixed at 0.20 m so stairs and narrow doorways stay crisp;
    // `search_resolution_m` controls sparse Voronoi node spacing (`stride`), matching DimOS.
    0.20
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

fn validate_pose(pose: LtMlsPose) -> Result<(), SessionError> {
    if !pose.point.finite() || (pose.has_yaw != 0 && !pose.yaw.is_finite()) {
        return Err(SessionError("point contains non-finite value".to_string()));
    }
    Ok(())
}

fn elapsed_ms_since(started: Instant) -> f64 {
    started.elapsed().as_secs_f64() * 1000.0
}

fn empty_plan_result(req: &PlanRequest) -> PlanResult {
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

fn cancelled_result(req: &PlanRequest, started: Instant) -> PlanResult {
    let mut res = empty_plan_result(req);
    res.cancelled = true;
    res.failure_reason = "cancelled".to_string();
    res.elapsed_ms = elapsed_ms_since(started);
    res
}

fn invalid_overlay_result(req: &PlanRequest, reason: &str, started: Instant) -> PlanResult {
    let mut res = empty_plan_result(req);
    res.failure_reason = reason.to_string();
    res.elapsed_ms = elapsed_ms_since(started);
    res
}

fn endpoint_failure_reason(meta: &LtMlsPlanMeta) -> &'static str {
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

fn file_cache_stamp(map_path: &Path) -> Option<(u64, i64)> {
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
    let (sc, gc, step_limit_m) =
        planner::derive_pcd_surface_and_graph_config(sanitized_cfg, resolution)
            .map_err(|code| SessionError(format!("invalid MLS surface/graph config: {code}")))?;
    PlannerState::from_pcd_path_with_step_limit(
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
        step_limit_m,
    )
    .map_err(|e| SessionError(e.0))
}

#[allow(clippy::too_many_arguments)]
fn execute_prepared_plan(
    state: &PlannerState,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    sanitized_cfg: &LtMlsPlannerConfig,
    req: &PlanRequest,
    no_go: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    mut cancel: impl FnMut() -> bool,
    started: Instant,
) -> Result<PlanResult, SessionError> {
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    validate_pose(req.start)?;
    validate_pose(req.goal)?;

    let mut result = empty_plan_result(req);
    let plan_outcome = planner::plan_route_with_cost(
        state,
        sanitized_cfg,
        resolution,
        bounds,
        req.start,
        req.goal,
        no_go,
        &req.temporary_overlay.blocked_regions,
        cost_scale,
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
                    let terminal_z_tol =
                        nonnegative_or_default(req.options.terminal_goal_z_tolerance_m, 0.75);
                    result.reached_goal =
                        result.goal_xy_error_m <= terminal_xy_tol + METRIC_TOLERANCE_EPSILON_M
                            && result.goal_z_error_m <= terminal_z_tol + METRIC_TOLERANCE_EPSILON_M;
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

struct PreparedState {
    state: PlannerState,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    profile: [f64; PREPARATION_PROFILE_LEN],
}

struct SessionInner {
    cache_dir: Option<PathBuf>,
    map_loaded: bool,
    map_identity: MapIdentity,
    map_path: PathBuf,
    map_file_stamp: Option<(u64, i64)>,
    prepared: Option<PreparedState>,
    map_load_count: u64,
    prepare_count: u64,
    cache_load_count: u64,
}

fn read_file_stamp(path: &Path) -> Option<(u64, i64)> {
    let meta = std::fs::metadata(path).ok()?;
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
        .map(|d| d.as_nanos().min(i64::MAX as u128) as i64)
        .unwrap_or(0);
    Some((meta.len(), mtime_ns))
}

impl SessionInner {
    fn load_map(&mut self, map_path: &Path, identity: &MapIdentity) -> Result<(), SessionError> {
        let file_stamp = read_file_stamp(map_path);
        if self.map_loaded
            && self.map_identity.same_map(identity)
            && self.map_path == map_path
            && self.map_file_stamp == file_stamp
        {
            return Ok(());
        }
        require_pcd_map_path(map_path)?;
        self.map_loaded = true;
        self.map_identity = identity.clone();
        self.map_path = map_path.to_path_buf();
        self.map_file_stamp = file_stamp;
        self.prepared = None;
        Ok(())
    }

    fn prepare_state(
        &mut self,
        sanitized_cfg: &LtMlsPlannerConfig,
        mut cancel: impl FnMut() -> bool,
    ) -> Result<bool, SessionError> {
        let profile = preparation_profile(sanitized_cfg);
        if let Some(ref prep) = self.prepared {
            if prep.profile == profile {
                return Ok(true);
            }
        }
        if cancel() {
            return Ok(false);
        }

        let resolution = pcd_voxel_resolution(sanitized_cfg);
        let cache_stamp = self
            .cache_dir
            .as_ref()
            .and_then(|_| file_cache_stamp(&self.map_path));
        let cache_slot = self
            .cache_dir
            .as_ref()
            .map(|dir| profile_slot_path(dir, &self.map_identity, &profile));

        let mut loaded_state: Option<PlannerState> = None;
        if let (Some(slot), Some((source_file_size, source_mtime_ns))) =
            (cache_slot.as_ref(), cache_stamp)
        {
            let meta = CacheMeta {
                map_id: &self.map_identity.map_id,
                content_epoch: self.map_identity.content_epoch,
                frame_id: &self.map_identity.frame_id,
                source_file_size,
                source_mtime_ns,
                profile: &profile,
            };
            if let Ok((state, _rev)) = cache::load_from_file(slot, &meta) {
                self.cache_load_count += 1;
                loaded_state = Some(state);
            }
        }

        let state = match loaded_state {
            Some(s) => s,
            None => {
                if cancel() {
                    return Ok(false);
                }
                let built = build_state_from_pcd(&self.map_path, sanitized_cfg, resolution)?;
                if cancel() {
                    return Ok(false);
                }
                self.map_load_count += 1;
                if let (Some(slot), Some((source_file_size, source_mtime_ns))) =
                    (cache_slot.as_ref(), cache_stamp)
                {
                    let meta = CacheMeta {
                        map_id: &self.map_identity.map_id,
                        content_epoch: self.map_identity.content_epoch,
                        frame_id: &self.map_identity.frame_id,
                        source_file_size,
                        source_mtime_ns,
                        profile: &profile,
                    };
                    let _ = cache::save_to_file(&built, 1, slot, &meta);
                }
                built
            }
        };

        let bounds = planner::compute_metric_bounds(&state, sanitized_cfg, resolution);
        self.prepared = Some(PreparedState {
            state,
            resolution,
            bounds,
            profile,
        });
        self.prepare_count += 1;
        Ok(true)
    }
}

/// Thread-safe planning session that reuses the prepared MLS state while the
/// map identity and effective preparation profile remain unchanged.
///
/// Cancellation callbacks are strictly per-call and never stored on the session.
pub struct PlannerSession {
    inner: Mutex<SessionInner>,
}

fn collect_live_cells(
    prep: &PreparedState,
    live_cols: &[[f64; 4]],
    mut accept_xy: impl FnMut(f64, f64) -> bool,
) -> std::collections::HashMap<(i32, i32), (f64, f64, f64, f64)> {
    let res = prep.resolution;
    let index = prep
        .state
        .geometry_index
        .get_or_init(|| crate::route_check::Index::new(&prep.state));
    let clearance_cells = prep.state.surface_config.clearance_cells.max(1);

    let mut filtered: std::collections::HashMap<(i32, i32), (f64, f64, f64, f64)> =
        std::collections::HashMap::new();
    for &[wx, wy, min_z, max_z] in live_cols {
        if !wx.is_finite()
            || !wy.is_finite()
            || !min_z.is_finite()
            || !max_z.is_finite()
            || min_z > max_z
            || !accept_xy(wx, wy)
        {
            continue;
        }
        let cx = (wx / res).floor() as i32;
        let cy = (wy / res).floor() as i32;
        // Match pcd.rs voxelization `floor(z/res - 0.5)`: for 0.20 m voxels and live
        // obstacles >= ground_z + 0.22 m, z_lo_cell stays strictly above the static floor.
        let z_lo_cell = (min_z / res - 0.5).floor() as i32;
        let z_hi_cell = ((max_z / res - 0.5).floor() as i32).max(z_lo_cell + clearance_cells);
        let mut in_static_map = false;
        'static_nb: for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(levels) = index.occupied_levels(cx + dx, cy + dy) {
                    if levels.iter().any(|&oz| oz >= z_lo_cell && oz <= z_hi_cell) {
                        in_static_map = true;
                        break 'static_nb;
                    }
                }
            }
        }
        if in_static_map {
            continue;
        }
        filtered
            .entry((cx, cy))
            .and_modify(|e| {
                e.2 = e.2.min(min_z);
                e.3 = e.3.max(max_z);
            })
            .or_insert((wx, wy, min_z, max_z));
    }
    filtered
}

// Merge contiguous live obstacle cells into compact axis-aligned strips (X-runs, then matching
// Y-adjacent runs) so long unmapped walls compress into a handful of exact AABBs.
fn merge_live_cells_to_aabbs(
    filtered: &std::collections::HashMap<(i32, i32), (f64, f64, f64, f64)>,
    res: f64,
) -> Vec<LtMlsMetricRegion> {
    let mut cells: Vec<(i32, i32, f64, f64)> = filtered
        .iter()
        .map(|(&(cx, cy), &(_, _, min_z, max_z))| (cy, cx, min_z, max_z))
        .collect();
    cells.sort_unstable_by_key(|&(cy, cx, _, _)| (cy, cx));

    let mut runs: Vec<(i32, i32, i32, f64, f64)> = Vec::new();
    for (cy, cx, min_z, max_z) in cells {
        if let Some(last) = runs.last_mut() {
            if last.2 == cy && cx == last.1 + 1 && last.3 <= max_z + res && min_z <= last.4 + res {
                last.1 = cx;
                last.3 = last.3.min(min_z);
                last.4 = last.4.max(max_z);
                continue;
            }
        }
        runs.push((cx, cx, cy, min_z, max_z));
    }
    runs.sort_unstable_by_key(|&(x0, x1, cy, _, _)| (x0, x1, cy));

    let mut rects: Vec<(i32, i32, i32, i32, f64, f64)> = Vec::new();
    for (x0, x1, cy, min_z, max_z) in runs {
        if let Some(last) = rects.last_mut() {
            if last.0 == x0
                && last.1 == x1
                && cy == last.3 + 1
                && last.4 <= max_z + res
                && min_z <= last.5 + res
            {
                last.3 = cy;
                last.4 = last.4.min(min_z);
                last.5 = last.5.max(max_z);
                continue;
            }
        }
        rects.push((x0, x1, cy, cy, min_z, max_z));
    }

    rects
        .into_iter()
        .map(|(x0, x1, y0, y1, min_z, max_z)| LtMlsMetricRegion {
            min: LtMlsPoint {
                x: x0 as f64 * res,
                y: y0 as f64 * res,
                z: min_z - 0.05,
            },
            max: LtMlsPoint {
                x: (x1 + 1) as f64 * res,
                y: (y1 + 1) as f64 * res,
                z: max_z + 0.05,
            },
        })
        .collect()
}

// Keep `start` clear of an AABB inflated by `reach` without punching a hole through adjacent
// narrow-corridor side walls: split long strips around `start`, then push only the near face.
fn trim_aabb_clear_of_start(
    reg: LtMlsMetricRegion,
    start: LtMlsPoint,
    reach: f64,
    body_below: f64,
    body_above: f64,
    res: f64,
    out: &mut Vec<LtMlsMetricRegion>,
) {
    if start.z - body_below > reg.max.z || start.z + body_above < reg.min.z {
        out.push(reg);
        return;
    }
    let pad = reach + 0.02;
    let overlaps = |r: LtMlsMetricRegion| {
        start.x >= r.min.x - pad
            && start.x <= r.max.x + pad
            && start.y >= r.min.y - pad
            && start.y <= r.max.y + pad
    };
    if !overlaps(reg) {
        out.push(reg);
        return;
    }

    let split_pad = pad + res;
    let mut mid = reg;
    if (reg.max.x - reg.min.x) >= (reg.max.y - reg.min.y) {
        let sx0 = start.x - split_pad;
        let sx1 = start.x + split_pad;
        if reg.min.x < sx0 {
            let mut left = reg;
            left.max.x = sx0.min(reg.max.x);
            out.push(left);
            mid.min.x = sx0;
        }
        if reg.max.x > sx1 {
            let mut right = reg;
            right.min.x = sx1.max(reg.min.x);
            out.push(right);
            mid.max.x = sx1;
        }
    } else {
        let sy0 = start.y - split_pad;
        let sy1 = start.y + split_pad;
        if reg.min.y < sy0 {
            let mut south = reg;
            south.max.y = sy0.min(reg.max.y);
            out.push(south);
            mid.min.y = sy0;
        }
        if reg.max.y > sy1 {
            let mut north = reg;
            north.min.y = sy1.max(reg.min.y);
            out.push(north);
            mid.max.y = sy1;
        }
    }
    if mid.min.x > mid.max.x || mid.min.y > mid.max.y {
        return;
    }
    if !overlaps(mid) {
        out.push(mid);
        return;
    }

    let cx = 0.5 * (mid.min.x + mid.max.x);
    let cy = 0.5 * (mid.min.y + mid.max.y);
    let (push_x, cand_x) = if cx >= start.x {
        let nx = start.x + pad;
        let mut c = mid;
        c.min.x = nx;
        c.max.x = mid.max.x.max(nx);
        ((nx - mid.min.x).max(0.0), c)
    } else {
        let nx = start.x - pad;
        let mut c = mid;
        c.max.x = nx;
        c.min.x = mid.min.x.min(nx);
        ((mid.max.x - nx).max(0.0), c)
    };
    let (push_y, cand_y) = if cy >= start.y {
        let ny = start.y + pad;
        let mut c = mid;
        c.min.y = ny;
        c.max.y = mid.max.y.max(ny);
        ((ny - mid.min.y).max(0.0), c)
    } else {
        let ny = start.y - pad;
        let mut c = mid;
        c.max.y = ny;
        c.min.y = mid.min.y.min(ny);
        ((mid.max.y - ny).max(0.0), c)
    };

    let (best_push, best_cand) = if push_x <= push_y {
        (push_x, cand_x)
    } else {
        (push_y, cand_y)
    };
    // Drop only true self-overlap centered on the robot; walls beside start trim cleanly.
    if best_push <= reach + 0.25 {
        out.push(best_cand);
    }
}

fn aabb_dist_sq_xy(reg: LtMlsMetricRegion, p: LtMlsPoint) -> f64 {
    let dx = if p.x < reg.min.x {
        reg.min.x - p.x
    } else if p.x > reg.max.x {
        p.x - reg.max.x
    } else {
        0.0
    };
    let dy = if p.y < reg.min.y {
        reg.min.y - p.y
    } else if p.y > reg.max.y {
        p.y - reg.max.y
    } else {
        0.0
    };
    dx * dx + dy * dy
}

impl PlannerSession {
    pub fn new(cache_dir: Option<PathBuf>) -> Self {
        let cache_dir = cache_dir.filter(|p| !p.as_os_str().is_empty());
        Self {
            inner: Mutex::new(SessionInner {
                cache_dir,
                map_loaded: false,
                map_identity: MapIdentity::default(),
                map_path: PathBuf::new(),
                map_file_stamp: None,
                prepared: None,
                map_load_count: 0,
                prepare_count: 0,
                cache_load_count: 0,
            }),
        }
    }

    /// Update the persistent `.nav/` cache directory used for subsequent preparations.
    pub fn set_cache_dir(&self, cache_dir: Option<PathBuf>) {
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.cache_dir = cache_dir.filter(|p| !p.as_os_str().is_empty());
    }

    /// Prepare map-derived state at activation without running a route query.
    /// Returns `Ok(true)` if prepared or `Ok(false)` if cancelled.
    pub fn prepare(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        options: &LtMlsPlannerConfig,
        cancel: impl FnMut() -> bool,
    ) -> Result<bool, SessionError> {
        let map_path = map_path.as_ref();
        if map_path.as_os_str().is_empty() || !identity.is_valid() {
            return Err(SessionError(
                "planner preparation requires an active map identity".to_string(),
            ));
        }
        let sanitized = sanitize_planner_config(options);
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.load_map(map_path, identity)?;
        inner.prepare_state(&sanitized, cancel)
    }

    /// Execute a global route query, reusing the prepared artifact when the map
    /// identity and effective preparation profile match.
    pub fn run(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        req: &PlanRequest,
        no_go: &[LtMlsMetricRegion],
        cancel: impl FnMut() -> bool,
    ) -> Result<PlanResult, SessionError> {
        self.run_with_cost_scale(map_path, identity, req, no_go, None, cancel)
    }

    pub fn run_with_cost_scale(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        req: &PlanRequest,
        no_go: &[LtMlsMetricRegion],
        cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
        mut cancel: impl FnMut() -> bool,
    ) -> Result<PlanResult, SessionError> {
        let map_path = map_path.as_ref();
        if map_path.as_os_str().is_empty() {
            return Err(SessionError("map_path must not be empty".to_string()));
        }
        if !identity.is_valid() {
            return Err(SessionError("map_identity must be complete".to_string()));
        }
        let started = Instant::now();
        if cancel() {
            return Ok(cancelled_result(req, started));
        }
        if let Some(reason) = validate_temporary_overlay(&req.temporary_overlay) {
            return Ok(invalid_overlay_result(req, reason, started));
        }

        let sanitized = sanitize_planner_config(&req.options);
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.load_map(map_path, identity)?;
        if !inner.prepare_state(&sanitized, &mut cancel)? {
            return Ok(cancelled_result(req, started));
        }
        let prep = inner
            .prepared
            .as_ref()
            .expect("prepare_state succeeded without populating prepared state");
        if let Some(bounds) = prep.bounds {
            if let Some(reason) = validate_temporary_overlay_for_bounds(
                prep.resolution,
                bounds,
                &req.temporary_overlay,
            ) {
                return Ok(invalid_overlay_result(req, reason, started));
            }
        }
        execute_prepared_plan(
            &prep.state,
            prep.resolution,
            prep.bounds,
            &sanitized,
            req,
            no_go,
            cost_scale,
            cancel,
            started,
        )
    }

    /// Project a 2D height slice at `reference_z` over the prepared map.
    #[allow(clippy::too_many_arguments)]
    pub fn project(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        options: &LtMlsPlannerConfig,
        reference_z: f64,
        max_cells: u64,
        no_go: &[LtMlsMetricRegion],
        mut cancel: impl FnMut() -> bool,
    ) -> Result<ProjectionResult, SessionError> {
        let map_path = map_path.as_ref();
        if map_path.as_os_str().is_empty() || !identity.is_valid() {
            return Err(SessionError(
                "planning projection requires an active map identity".to_string(),
            ));
        }
        let sanitized = sanitize_planner_config(options);
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        inner.load_map(map_path, identity)?;
        if !inner.prepare_state(&sanitized, &mut cancel)? {
            return Ok(ProjectionResult {
                available: false,
                reason: "cancelled".to_string(),
                resolution: 0.0,
                rows: 0,
                cols: 0,
                origin: LtMlsPoint::default(),
                reference_z,
                cells: Vec::new(),
            });
        }
        let prep = inner
            .prepared
            .as_ref()
            .expect("prepare_state succeeded without populating prepared state");
        let cell_limit = if max_cells == 0 {
            DEFAULT_SLICE_MAX_CELLS
        } else {
            max_cells
        };
        let slice = planner::project_planning_slice(
            &prep.state,
            &sanitized,
            prep.resolution,
            prep.bounds,
            reference_z,
            cell_limit,
            no_go,
            &[],
            cancel,
        );
        match slice {
            Err(_) => Ok(ProjectionResult {
                available: false,
                reason: "planning_map_not_ready".to_string(),
                resolution: 0.0,
                rows: 0,
                cols: 0,
                origin: LtMlsPoint::default(),
                reference_z,
                cells: Vec::new(),
            }),
            Ok((cells, origin, rows, cols, status)) => match status {
                LT_MLS_SLICE_OK => Ok(ProjectionResult {
                    available: true,
                    reason: String::new(),
                    resolution: prep.resolution,
                    rows,
                    cols,
                    origin,
                    reference_z,
                    cells,
                }),
                LT_MLS_SLICE_GRID_LIMIT => Ok(ProjectionResult {
                    available: false,
                    reason: "planning_map_grid_limit".to_string(),
                    resolution: prep.resolution,
                    rows: 0,
                    cols: 0,
                    origin: LtMlsPoint::default(),
                    reference_z,
                    cells: Vec::new(),
                }),
                LT_MLS_SLICE_CANCELLED => Ok(ProjectionResult {
                    available: false,
                    reason: "planning_map_cancelled".to_string(),
                    resolution: prep.resolution,
                    rows: 0,
                    cols: 0,
                    origin: LtMlsPoint::default(),
                    reference_z,
                    cells: Vec::new(),
                }),
                _ => Ok(ProjectionResult {
                    available: false,
                    reason: "planning_map_not_ready".to_string(),
                    resolution: 0.0,
                    rows: 0,
                    cols: 0,
                    origin: LtMlsPoint::default(),
                    reference_z,
                    cells: Vec::new(),
                }),
            },
        }
    }

    /// Non-blocking in-memory clearing of static obstacles confirmed absent by
    /// live LiDAR rays. Never modifies disk `map.pcd` or `.nav/` cache files.
    pub fn clear_observed(
        &self,
        map_id: &str,
        content_epoch: i64,
        columns: &[ObservedClearColumn],
    ) -> LiveClearResult {
        if map_id.is_empty() || content_epoch <= 0 || columns.is_empty() {
            return LiveClearResult::default();
        }
        let Ok(mut inner) = self.inner.try_lock() else {
            return LiveClearResult::default();
        };
        if !inner.map_loaded
            || inner.map_identity.map_id != map_id
            || inner.map_identity.content_epoch != content_epoch
        {
            return LiveClearResult::default();
        }
        let Some(ref mut prep) = inner.prepared else {
            return LiveClearResult::default();
        };
        let r = prep.resolution;
        if !r.is_finite() || r <= 0.0 {
            return LiveClearResult::default();
        }
        let mut cells = Vec::with_capacity(columns.len());
        for c in columns {
            if !c.x.is_finite()
                || !c.y.is_finite()
                || !c.clear_min_z.is_finite()
                || !c.clear_max_z.is_finite()
                || c.clear_min_z > c.clear_max_z
            {
                continue;
            }
            // Match pcd.rs voxelization: floor(x/r), floor(y/r), floor(z/r - 0.5).
            let gx = (c.x / r).floor() as i32;
            let gy = (c.y / r).floor() as i32;
            let has_live_floor = c.floor_z.is_finite();
            let floor_gz = if has_live_floor {
                (c.floor_z / r - 0.5).floor() as i32
            } else {
                i32::MIN
            };
            let raw_min_gz = (c.clear_min_z / r - 0.5).floor() as i32;
            let min_gz = if has_live_floor {
                (floor_gz + 1).max(raw_min_gz)
            } else {
                raw_min_gz
            };
            let max_gz = (c.clear_max_z / r - 0.5).floor() as i32;
            if min_gz > max_gz {
                continue;
            }
            let floor_z_m = if has_live_floor {
                c.floor_z as f32
            } else {
                f32::NAN
            };
            cells.push((gx, gy, floor_gz, floor_z_m, min_gz, max_gz));
        }
        let cleared_cells = if cells.is_empty() {
            0
        } else {
            prep.state
                .clear_observed_columns_with_z(&cells)
                .map(|(cleared, _)| cleared as u64)
                .unwrap_or(0)
        };
        LiveClearResult {
            applied: cleared_cells > 0,
            cleared_cells,
            resolution_m: r,
        }
    }

    pub fn filter_live_obstacles_to_regions(
        &self,
        map_id: &str,
        content_epoch: i64,
        start: LtMlsPoint,
        options: &LtMlsPlannerConfig,
        live_cols: &[[f64; 4]],
        max_regions: usize,
    ) -> Vec<LtMlsExternalBlockedRegion> {
        if map_id.is_empty()
            || content_epoch <= 0
            || live_cols.is_empty()
            || max_regions == 0
            || !start.finite()
        {
            return Vec::new();
        }
        let inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if !inner.map_loaded
            || inner.map_identity.map_id != map_id
            || inner.map_identity.content_epoch != content_epoch
        {
            return Vec::new();
        }
        let Some(ref prep) = inner.prepared else {
            return Vec::new();
        };
        let res = prep.resolution;
        if !res.is_finite() || res <= 0.0 {
            return Vec::new();
        }
        let sanitized = sanitize_planner_config(options);
        let reach = sanitized.robot_radius;
        // Include half-voxel snap offset so cell_ground_point(start) stays clear of AABBs.
        let start_margin = 0.5 * res + 0.05;
        let filtered = collect_live_cells(prep, live_cols, |wx, wy| {
            let cheb = (wx - start.x).abs().max((wy - start.y).abs());
            let box_clearance = cheb - reach - start_margin;
            box_clearance.is_finite() && box_clearance >= 0.08
        });

        if filtered.is_empty() {
            return Vec::new();
        }

        let mut unvisited: Vec<(i32, i32)> = filtered.keys().copied().collect();
        unvisited.sort_unstable();
        let mut seen = std::collections::HashSet::with_capacity(filtered.len());
        let mut queue = std::collections::VecDeque::new();
        let mut clusters: Vec<(f64, LtMlsExternalBlockedRegion)> = Vec::new();
        // Cap clusters at <= 2x2 cells (0.40 m) so thin live edges do not bloat into large squares.
        const MAX_CLUSTER_RADIUS_M: f64 = 0.29;

        for seed in unvisited {
            if !seen.insert(seed) {
                continue;
            }
            let (_, _, s_min_z, s_max_z) = filtered[&seed];
            let (mut min_cx, mut max_cx) = (seed.0, seed.0);
            let (mut min_cy, mut max_cy) = (seed.1, seed.1);
            let (mut min_z, mut max_z) = (s_min_z, s_max_z);
            queue.clear();
            queue.push_back(seed);
            while let Some((cx, cy)) = queue.pop_front() {
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nb = (cx + dx, cy + dy);
                        let Some(&(_, _, nb_min_z, nb_max_z)) = filtered.get(&nb) else {
                            continue;
                        };
                        if seen.contains(&nb) {
                            continue;
                        }
                        let cand_dx = (max_cx.max(nb.0) - min_cx.min(nb.0) + 1) as f64 * res * 0.5;
                        let cand_dy = (max_cy.max(nb.1) - min_cy.min(nb.1) + 1) as f64 * res * 0.5;
                        if cand_dx.hypot(cand_dy) > MAX_CLUSTER_RADIUS_M {
                            continue;
                        }
                        seen.insert(nb);
                        min_cx = min_cx.min(nb.0);
                        max_cx = max_cx.max(nb.0);
                        min_cy = min_cy.min(nb.1);
                        max_cy = max_cy.max(nb.1);
                        min_z = min_z.min(nb_min_z);
                        max_z = max_z.max(nb_max_z);
                        queue.push_back(nb);
                    }
                }
            }
            let min_x = min_cx as f64 * res;
            let max_x = (max_cx + 1) as f64 * res;
            let min_y = min_cy as f64 * res;
            let max_y = (max_cy + 1) as f64 * res;
            let center_x = 0.5 * (min_x + max_x);
            let center_y = 0.5 * (min_y + max_y);
            let half_span = (0.5 * (max_x - min_x)).max(0.5 * (max_y - min_y));
            let cheb = (center_x - start.x).abs().max((center_y - start.y).abs());
            let box_clearance = cheb - reach - start_margin;
            let radius = half_span.max(0.5 * res).min(box_clearance);
            if !radius.is_finite() || radius < 0.08 {
                continue;
            }
            let dist_sq = (center_x - start.x).powi(2) + (center_y - start.y).powi(2);
            clusters.push((
                dist_sq,
                LtMlsExternalBlockedRegion {
                    center: LtMlsPoint {
                        x: center_x,
                        y: center_y,
                        z: 0.5 * (min_z + max_z),
                    },
                    radius_xy_m: radius,
                    min_z: min_z - 0.05,
                    max_z: max_z + 0.05,
                },
            ));
        }

        clusters.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        clusters
            .into_iter()
            .take(max_regions)
            .map(|(_, r)| r)
            .collect()
    }

    /// Filter live obstacle columns against the static map and merge them into compact
    /// non-puncturing AABBs (`LtMlsMetricRegion`) that preserve adjacent narrow-corridor walls.
    pub fn filter_live_obstacles_to_aabbs(
        &self,
        map_id: &str,
        content_epoch: i64,
        start: LtMlsPoint,
        options: &LtMlsPlannerConfig,
        live_cols: &[[f64; 4]],
        max_regions: usize,
    ) -> Vec<LtMlsMetricRegion> {
        if map_id.is_empty()
            || content_epoch <= 0
            || live_cols.is_empty()
            || max_regions == 0
            || !start.finite()
        {
            return Vec::new();
        }
        let inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if !inner.map_loaded
            || inner.map_identity.map_id != map_id
            || inner.map_identity.content_epoch != content_epoch
        {
            return Vec::new();
        }
        let Some(ref prep) = inner.prepared else {
            return Vec::new();
        };
        let res = prep.resolution;
        if !res.is_finite() || res <= 0.0 {
            return Vec::new();
        }
        let sanitized = sanitize_planner_config(options);
        let reach = sanitized.robot_radius;
        // Drop only self-hull overlap noise; walls outside the core body are face-trimmed below.
        let self_r = (0.25_f64).min(reach * 0.75);
        let filtered = collect_live_cells(prep, live_cols, |wx, wy| {
            (wx - start.x).abs() > self_r || (wy - start.y).abs() > self_r
        });
        if filtered.is_empty() {
            return Vec::new();
        }

        let merged = merge_live_cells_to_aabbs(&filtered, res);
        let (body_below, body_above) = planner::body_vertical_extent(&sanitized, res);
        let z_below = if sanitized.support_height_m > 0.0 {
            sanitized.support_height_m.max(body_below)
        } else {
            body_below
        };
        let mut trimmed = Vec::with_capacity(merged.len() + 4);
        for reg in merged {
            trim_aabb_clear_of_start(reg, start, reach, z_below, body_above, res, &mut trimmed);
        }
        trimmed.sort_unstable_by(|a, b| {
            aabb_dist_sq_xy(*a, start).total_cmp(&aabb_dist_sq_xy(*b, start))
        });
        trimmed.truncate(max_regions);
        trimmed
    }

    pub fn stats(&self) -> SessionStats {
        let inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        SessionStats {
            map_load_count: inner.map_load_count,
            prepare_count: inner.prepare_count,
            cache_load_count: inner.cache_load_count,
        }
    }
}

/// Stateless one-shot global route query for a `.pcd` map.
pub fn run_plan_once(
    map_path: impl AsRef<Path>,
    req: &PlanRequest,
    no_go: &[LtMlsMetricRegion],
    mut cancel: impl FnMut() -> bool,
) -> Result<PlanResult, SessionError> {
    let map_path = map_path.as_ref();
    if map_path.as_os_str().is_empty() {
        return Err(SessionError("map_path must not be empty".to_string()));
    }
    let started = Instant::now();
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    if let Some(reason) = validate_temporary_overlay(&req.temporary_overlay) {
        return Ok(invalid_overlay_result(req, reason, started));
    }
    require_pcd_map_path(map_path)?;
    let sanitized = sanitize_planner_config(&req.options);
    let resolution = pcd_voxel_resolution(&sanitized);
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    let state = build_state_from_pcd(map_path, &sanitized, resolution)?;
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    let bounds = planner::compute_metric_bounds(&state, &sanitized, resolution);
    if let Some(b) = bounds {
        if let Some(reason) =
            validate_temporary_overlay_for_bounds(resolution, b, &req.temporary_overlay)
        {
            return Ok(invalid_overlay_result(req, reason, started));
        }
    }
    execute_prepared_plan(
        &state,
        resolution,
        bounds,
        &sanitized,
        req,
        no_go,
        None,
        cancel,
        started,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TEMP_SEQ: AtomicU64 = AtomicU64::new(0);

    fn temp_dir(label: &str) -> PathBuf {
        let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "lingtu_mls_session_{label}_{}_{seq}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp dir");
        dir
    }

    fn write_ascii_pcd(path: &Path, points: &[[f64; 3]]) {
        let mut out = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nPOINTS {}\nDATA ascii\n",
            points.len(),
            points.len()
        );
        for p in points {
            out.push_str(&format!("{} {} {}\n", p[0], p[1], p[2]));
        }
        std::fs::write(path, out).expect("write pcd");
    }

    fn floor_points(x_half: i32, y_half: i32, wall_x: Option<i32>) -> Vec<[f64; 3]> {
        let mut pts = Vec::new();
        for x in -x_half..=x_half {
            for y in -y_half..=y_half {
                pts.push([(x as f64 + 0.5) * 0.2, (y as f64 + 0.5) * 0.2, 0.0]);
                if wall_x == Some(x) {
                    for z in 1..=5 {
                        pts.push([(x as f64 + 0.5) * 0.2, (y as f64 + 0.5) * 0.2, z as f64 * 0.2]);
                    }
                }
            }
        }
        pts
    }

    fn pose(x: f64, y: f64, z: f64) -> LtMlsPose {
        LtMlsPose {
            point: LtMlsPoint { x, y, z },
            yaw: 0.0,
            has_yaw: 0,
        }
    }

    fn test_cfg() -> LtMlsPlannerConfig {
        let mut cfg = default_planner_config();
        cfg.robot_radius = 0.15;
        cfg.body_clearance_below_m = 0.10;
        cfg.body_clearance_above_m = 0.25;
        cfg.support_height_m = 0.35;
        cfg.support_height_tolerance_m = 0.05;
        cfg.direct_support_only = 1;
        cfg.surface_closing_radius_m = 0.0;
        cfg.max_step_height = 0.45;
        cfg.max_slope = 0.0;
        cfg.max_iterations = 20_000;
        cfg.snap_search_radius_cells = 4;
        cfg.terminal_goal_tolerance_m = 0.20;
        cfg.terminal_goal_xy_tolerance_m = 0.20;
        cfg.terminal_goal_z_tolerance_m = 0.10;
        cfg.obstacle_clearance_radius_cells = 0;
        cfg
    }

    // Verifies finite/nonnegative clamping and fallback defaults in sanitize_planner_config.
    #[test]
    fn sanitize_config_clamps_invalid() {
        let raw = LtMlsPlannerConfig {
            surface_closing_radius_m: f64::NAN,
            search_resolution_m: -1.0,
            robot_radius: 0.0,
            body_offset_m: f64::INFINITY,
            body_clearance_below_m: -0.5,
            body_clearance_above_m: f64::NEG_INFINITY,
            terminal_goal_tolerance_m: -2.0,
            terminal_goal_xy_tolerance_m: f64::NAN,
            terminal_goal_z_tolerance_m: -0.1,
            support_height_m: -0.2,
            support_height_tolerance_m: -0.1,
            preblocked_costmap_weight: -1.0,
            floor_change_penalty: f64::NAN,
            max_step_height: -0.5,
            max_slope: f64::NAN,
            same_floor_z_tolerance: -1.0,
            obstacle_clearance_weight: -0.5,
            max_iterations: 0,
            snap_search_radius_cells: -4,
            support_depth_cells: 0,
            support_patch_radius_cells: -2,
            support_patch_min_samples: 99,
            preblocked_costmap_radius_cells: -3,
            obstacle_clearance_radius_cells: -1,
            _reserved: 7,
            body_collision: 3,
            ground_support: 2,
            direct_support_only: 0,
            enable_preblocked_costmap: 9,
            lowest_traversable_only: 0,
            same_floor_preference: 4,
            _pad: [1, 2],
        };
        let s = sanitize_planner_config(&raw);
        assert_eq!(s.surface_closing_radius_m, 0.20);
        assert_eq!(s.search_resolution_m, 0.10);
        assert_eq!(s.robot_radius, 0.20);
        assert_eq!(s.body_offset_m, 0.0);
        assert_eq!(s.body_clearance_below_m, 0.0);
        assert_eq!(s.body_clearance_above_m, 0.0);
        assert_eq!(s.terminal_goal_tolerance_m, 0.5);
        assert_eq!(s.terminal_goal_xy_tolerance_m, 0.5);
        assert_eq!(s.terminal_goal_z_tolerance_m, 0.75);
        assert_eq!(s.support_height_m, 0.0);
        assert_eq!(s.support_height_tolerance_m, 0.0);
        assert_eq!(s.floor_change_penalty, 4.0);
        assert_eq!(s.max_step_height, 0.25);
        assert_eq!(s.same_floor_z_tolerance, 0.75);
        assert_eq!(s.obstacle_clearance_weight, 0.5);
        assert_eq!(s.max_iterations, 500_000);
        assert_eq!(s.snap_search_radius_cells, 0);
        assert_eq!(s.support_depth_cells, 1);
        assert_eq!(s.support_patch_radius_cells, 0);
        assert_eq!(s.support_patch_min_samples, 5);
        assert_eq!(s.preblocked_costmap_radius_cells, 0);
        assert_eq!(s.obstacle_clearance_radius_cells, 0);
        assert_eq!(s.body_collision, 1);
        assert_eq!(s.ground_support, 1);
        assert_eq!(s.enable_preblocked_costmap, 1);
        assert_eq!(s.same_floor_preference, 1);
    }

    // Cache hits reuse .nav slots, ignore inert legacy fields, separate effective profiles,
    // invalidate on epoch/PCD change, and self-heal on corruption.
    #[test]
    fn session_cache_and_inert_fields() {
        let dir = temp_dir("cache");
        let pcd = dir.join("map.pcd");
        let cache_dir = dir.join(".nav");
        let pts = floor_points(10, 5, None);
        write_ascii_pcd(&pcd, &pts);

        let id = MapIdentity::new("office", 1, "map");
        let cfg = test_cfg();
        let req = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(1.5, 0.1, 0.35),
            options: cfg,
            temporary_overlay: TemporaryOverlay::default(),
        };

        let cold = PlannerSession::new(Some(cache_dir.clone()));
        assert!(cold.prepare(&pcd, &id, &cfg, || false).unwrap());
        let first = cold.run(&pcd, &id, &req, &[], || false).unwrap();
        assert!(first.ok && first.reached_goal);
        assert_eq!(cold.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });

        // Changing inert fields must NOT trigger in-memory rebuild OR disk cache miss.
        let mut inert_cfg = cfg;
        inert_cfg.body_collision = 1;
        inert_cfg.ground_support = 0;
        inert_cfg.support_depth_cells = 9;
        inert_cfg.support_height_tolerance_m = 0.25;
        inert_cfg.support_patch_radius_cells = 3;
        inert_cfg.support_patch_min_samples = 4;
        inert_cfg.enable_preblocked_costmap = 1;
        inert_cfg.preblocked_costmap_radius_cells = 8;
        inert_cfg.preblocked_costmap_weight = 4.0;
        inert_cfg.lowest_traversable_only = 1;
        inert_cfg.max_iterations = 9999;
        inert_cfg.snap_search_radius_cells = 12;
        inert_cfg.same_floor_preference = 1;
        inert_cfg.same_floor_z_tolerance = 1.25;
        assert_eq!(
            preparation_profile(&sanitize_planner_config(&cfg)),
            preparation_profile(&sanitize_planner_config(&inert_cfg))
        );
        assert!(cold.prepare(&pcd, &id, &inert_cfg, || false).unwrap());
        assert_eq!(cold.stats().prepare_count, 1);

        let warm = PlannerSession::new(Some(cache_dir.clone()));
        assert!(warm.prepare(&pcd, &id, &inert_cfg, || false).unwrap());
        assert_eq!(warm.stats(), SessionStats { map_load_count: 0, prepare_count: 1, cache_load_count: 1 });

        // Changing an effective field creates a second slot without clobbering the first.
        let mut alt_cfg = cfg;
        alt_cfg.robot_radius = 0.30;
        let alt = PlannerSession::new(Some(cache_dir.clone()));
        assert!(alt.prepare(&pcd, &id, &alt_cfg, || false).unwrap());
        assert_eq!(alt.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });
        let warm_orig = PlannerSession::new(Some(cache_dir.clone()));
        assert!(warm_orig.prepare(&pcd, &id, &cfg, || false).unwrap());
        assert_eq!(warm_orig.stats().cache_load_count, 1);

        // Epoch bump invalidates cached slot; truncating slot self-heals on rebuild.
        let id2 = MapIdentity::new("office", 2, "map");
        let bumped = PlannerSession::new(Some(cache_dir.clone()));
        assert!(bumped.prepare(&pcd, &id2, &cfg, || false).unwrap());
        assert_eq!(bumped.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });

        let slot = profile_slot_path(&cache_dir, &id2, &preparation_profile(&sanitize_planner_config(&cfg)));
        std::fs::write(&slot, b"LTMLS").expect("corrupt slot");
        let healed = PlannerSession::new(Some(cache_dir.clone()));
        assert!(healed.prepare(&pcd, &id2, &cfg, || false).unwrap());
        assert_eq!(healed.stats(), SessionStats { map_load_count: 1, prepare_count: 1, cache_load_count: 0 });
        let post_heal = PlannerSession::new(Some(cache_dir.clone()));
        assert!(post_heal.prepare(&pcd, &id2, &cfg, || false).unwrap());
        assert_eq!(post_heal.stats().cache_load_count, 1);

        // Mutating map.pcd invalidates via source_file_size/mtime.
        let mut pts2 = pts;
        pts2.push([0.1, 0.1, 0.0]);
        write_ascii_pcd(&pcd, &pts2);
        let after_edit = PlannerSession::new(Some(cache_dir));
        assert!(after_edit.prepare(&pcd, &id2, &cfg, || false).unwrap());
        assert_eq!(after_edit.stats().map_load_count, 1);
        assert_eq!(after_edit.stats().cache_load_count, 0);

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Verifies all temporary overlay validation reasons and endpoint/budget failure reasons.
    #[test]
    fn session_overlay_and_failures() {
        let dir = temp_dir("errors");
        let pcd = dir.join("map.pcd");
        write_ascii_pcd(&pcd, &floor_points(10, 5, None));
        let id = MapIdentity::new("errs", 1, "map");
        let session = PlannerSession::new(None);
        let cfg = test_cfg();
        let base_reg = LtMlsExternalBlockedRegion {
            center: LtMlsPoint { x: 0.0, y: 0.1, z: 0.35 },
            radius_xy_m: 0.3,
            min_z: -0.2,
            max_z: 1.0,
        };

        // Missing revision / epoch / generation / region limit / invalid region.
        let cases: &[(&str, TemporaryOverlay)] = &[
            ("temporary_overlay_revision_missing", TemporaryOverlay { revision: 0, frame_epoch: 1, obstacle_generation: 1, blocked_regions: vec![base_reg] }),
            ("temporary_overlay_frame_epoch_missing", TemporaryOverlay { revision: 1, frame_epoch: 0, obstacle_generation: 1, blocked_regions: vec![base_reg] }),
            ("temporary_overlay_obstacle_generation_missing", TemporaryOverlay { revision: 1, frame_epoch: 1, obstacle_generation: 0, blocked_regions: vec![base_reg] }),
            ("temporary_overlay_region_limit_exceeded", TemporaryOverlay { revision: 1, frame_epoch: 1, obstacle_generation: 1, blocked_regions: vec![base_reg; MAX_TEMPORARY_BLOCKED_REGIONS + 1] }),
            ("temporary_overlay_region_invalid", TemporaryOverlay { revision: 1, frame_epoch: 1, obstacle_generation: 1, blocked_regions: vec![LtMlsExternalBlockedRegion { radius_xy_m: 0.0, ..base_reg }] }),
        ];
        for (expected, overlay) in cases {
            let req = PlanRequest {
                start: pose(-1.5, 0.1, 0.35),
                goal: pose(1.5, 0.1, 0.35),
                options: cfg,
                temporary_overlay: overlay.clone(),
            };
            let res = session.run(&pcd, &id, &req, &[], || false).unwrap();
            assert!(!res.ok);
            assert_eq!(res.failure_reason, *expected);
        }

        // Raster budget exceeded against huge bounds.
        let huge_bounds = LtMlsMetricRegion {
            min: LtMlsPoint { x: -100.0, y: -100.0, z: -100.0 },
            max: LtMlsPoint { x: 100.0, y: 100.0, z: 100.0 },
        };
        let big_overlay = TemporaryOverlay {
            revision: 1,
            frame_epoch: 1,
            obstacle_generation: 1,
            blocked_regions: vec![LtMlsExternalBlockedRegion {
                center: LtMlsPoint { x: 0.0, y: 0.0, z: 0.0 },
                radius_xy_m: 50.0,
                min_z: -50.0,
                max_z: 50.0,
            }],
        };
        assert_eq!(
            validate_temporary_overlay_for_bounds(0.20, huge_bounds, &big_overlay),
            Some("temporary_overlay_raster_budget_exceeded")
        );

        // Start outside static map.
        let out_start = PlanRequest {
            start: pose(-20.0, 0.1, 0.35),
            goal: pose(1.5, 0.1, 0.35),
            options: cfg,
            temporary_overlay: TemporaryOverlay::default(),
        };
        assert_eq!(
            session.run(&pcd, &id, &out_start, &[], || false).unwrap().failure_reason,
            "start_outside_static_map"
        );

        // Goal outside static map.
        let out_goal = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(20.0, 0.1, 0.35),
            options: cfg,
            temporary_overlay: TemporaryOverlay::default(),
        };
        assert_eq!(
            session.run(&pcd, &id, &out_goal, &[], || false).unwrap().failure_reason,
            "goal_outside_static_map"
        );

        // Start inside temporary obstacle.
        let start_blocked = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(1.5, 0.1, 0.35),
            options: cfg,
            temporary_overlay: TemporaryOverlay {
                revision: 2,
                frame_epoch: 1,
                obstacle_generation: 1,
                blocked_regions: vec![LtMlsExternalBlockedRegion {
                    center: LtMlsPoint { x: -1.5, y: 0.1, z: 0.35 },
                    radius_xy_m: 0.3,
                    min_z: -0.2,
                    max_z: 1.0,
                }],
            },
        };
        assert_eq!(
            session.run(&pcd, &id, &start_blocked, &[], || false).unwrap().failure_reason,
            "start_temporary_obstacle"
        );

        // Iteration limit & cancellation.
        let mut budget_cfg = cfg;
        budget_cfg.max_iterations = 1;
        let budget_req = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(1.5, 0.1, 0.35),
            options: budget_cfg,
            temporary_overlay: TemporaryOverlay::default(),
        };
        assert_eq!(
            session.run(&pcd, &id, &budget_req, &[], || false).unwrap().failure_reason,
            "search_iteration_limit"
        );
        let cancel_req = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(1.5, 0.1, 0.35),
            options: cfg,
            temporary_overlay: TemporaryOverlay::default(),
        };
        let cancelled = session.run(&pcd, &id, &cancel_req, &[], || true).unwrap();
        assert!(cancelled.cancelled && cancelled.failure_reason == "cancelled");
        // Subsequent call on same session is unaffected (no stored cancel callback).
        let ok = session.run(&pcd, &id, &cancel_req, &[], || false).unwrap();
        assert!(ok.ok && ok.reached_goal);

        // Non-.pcd extension rejected cleanly.
        let ot = dir.join("legacy.ot");
        std::fs::write(&ot, b"# legacy").unwrap();
        assert!(run_plan_once(&ot, &cancel_req, &[], || false).is_err());

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Live observed clearing unlocks a sealed wall in-memory and leaves disk map untouched.
    #[test]
    fn session_live_clear_and_project() {
        let dir = temp_dir("clear");
        let pcd = dir.join("map.pcd");
        write_ascii_pcd(&pcd, &floor_points(10, 5, Some(0)));
        let raw_before = std::fs::read(&pcd).unwrap();

        let id = MapIdentity::new("door", 1, "map");
        let cfg = test_cfg();
        let req = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(1.5, 0.1, 0.35),
            options: cfg,
            temporary_overlay: TemporaryOverlay::default(),
        };
        let session = PlannerSession::new(None);
        assert!(!session.run(&pcd, &id, &req, &[], || false).unwrap().ok);

        // Wrong map_id is ignored.
        let cols: Vec<ObservedClearColumn> = (-2..=2)
            .map(|y| ObservedClearColumn {
                x: 0.1,
                y: (y as f64 + 0.5) * 0.2,
                floor_z: f64::NAN,
                clear_min_z: 0.2,
                clear_max_z: 1.0,
            })
            .collect();
        assert!(!session.clear_observed("other", 1, &cols).applied);

        let cleared = session.clear_observed("door", 1, &cols);
        assert!(cleared.applied && cleared.cleared_cells >= 20);
        assert!((cleared.resolution_m - 0.20).abs() < 1e-9);

        let replanned = session.run(&pcd, &id, &req, &[], || false).unwrap();
        assert!(replanned.ok && replanned.reached_goal);
        assert_eq!(std::fs::read(&pcd).unwrap(), raw_before);

        // Slice projection + grid limit + cancellation.
        let slice = session.project(&pcd, &id, &cfg, 0.35, 0, &[], || false).unwrap();
        assert!(slice.available && slice.rows > 0 && slice.cols > 0);
        assert_eq!(slice.cells.len(), (slice.rows * slice.cols) as usize);
        let limited = session.project(&pcd, &id, &cfg, 0.35, 4, &[], || false).unwrap();
        assert!(!limited.available && limited.reason == "planning_map_grid_limit");
        let cancelled = session.project(&pcd, &id, &cfg, 0.35, 0, &[], || true).unwrap();
        assert!(!cancelled.available && cancelled.reason == "planning_map_cancelled");

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Verifies static-wall 3x3 exclusion, start Chebyshev margin, and new obstacle detouring.
    #[test]
    fn live_overlay_skips_static_walls() {
        let dir = temp_dir("live_overlay");
        let pcd = dir.join("room.pcd");
        // Floor x in [-2.0, 2.2), y in [-1.0, 1.2) with a static wall pillar at gx=5 (x=1.10).
        let mut pts = floor_points(10, 5, None);
        for z in 1..=5 {
            pts.push([1.10, 0.70, z as f64 * 0.2]);
        }
        write_ascii_pcd(&pcd, &pts);

        let session = PlannerSession::new(Some(dir.join(".nav")));
        let id = MapIdentity::new("overlay_room", 1, "map");
        let cfg = test_cfg();
        session.prepare(&pcd, &id, &cfg, || false).unwrap();

        let start_pt = LtMlsPoint { x: -1.5, y: 0.1, z: 0.35 };
        // Live hit within 3x3 (1 cell) of static wall (1.10, 0.70) and hit on start must be skipped.
        let filtered_skip = session.filter_live_obstacles_to_regions(
            "overlay_room",
            1,
            start_pt,
            &cfg,
            &[
                [1.25, 0.72, 0.25, 0.85],
                [-1.45, 0.10, 0.25, 0.85],
            ],
            32,
        );
        assert!(
            filtered_skip.is_empty(),
            "3x3 static neighbors and start overlap must be excluded, got {filtered_skip:?}"
        );

        // New live obstacle in the middle of the corridor at (-0.30, 0.10) emits a region & detours.
        let regions = session.filter_live_obstacles_to_regions(
            "overlay_room",
            1,
            start_pt,
            &cfg,
            &[
                [-0.30, 0.10, 0.25, 0.85],
                [-0.30, 0.30, 0.25, 0.85],
            ],
            32,
        );
        assert!(!regions.is_empty(), "new corridor obstacle must produce temporary region");

        let req = PlanRequest {
            start: pose(-1.5, 0.1, 0.35),
            goal: pose(0.7, 0.1, 0.35),
            options: cfg,
            temporary_overlay: TemporaryOverlay {
                revision: 1,
                frame_epoch: 1,
                obstacle_generation: 1,
                blocked_regions: regions,
            },
        };
        let planned = session.run(&pcd, &id, &req, &[], || false).unwrap();
        assert!(planned.ok && planned.reached_goal, "expected detour route around new live obstacle");
        let min_clear_y = planned
            .path
            .iter()
            .filter(|p| (p.point.x - (-0.30)).abs() <= 0.25)
            .map(|p| (p.point.y - 0.10).abs())
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_clear_y >= 0.25,
            "route must detour around new corridor obstacle (min |dy|={min_clear_y})"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    // Floor near the upper edge of a 0.20 m voxel (e.g. Thunder V4 at -0.39 m in cz=-2)
    // must not mask live obstacles at ground_z + 0.22 m (-0.17 m) as static walls.
    #[test]
    fn live_overlay_keeps_obstacle_on_high_floor() {
        let dir = temp_dir("high_floor_overlay");
        let pcd = dir.join("room.pcd");
        let mut pts = Vec::new();
        for ix in -10..=10 {
            for iy in -5..=5 {
                pts.push([ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, -0.39]);
            }
        }
        write_ascii_pcd(&pcd, &pts);

        let session = PlannerSession::new(Some(dir.join(".nav")));
        let id = MapIdentity::new("thunder_room", 1, "map");
        let cfg = test_cfg();
        session.prepare(&pcd, &id, &cfg, || false).unwrap();

        let regions = session.filter_live_obstacles_to_regions(
            "thunder_room",
            1,
            LtMlsPoint { x: -1.5, y: 0.1, z: 0.0 },
            &cfg,
            &[[0.30, 0.10, -0.17, 0.35]],
            32,
        );
        assert!(
            !regions.is_empty(),
            "live obstacle at z=-0.17 over floor z=-0.39 must not be masked by static floor"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    // Low static walls in cz=-2 over a -0.39 m floor must match static voxels (not leak as live
    // obstacles), and elongated live obstacle strips must split into compact <= 0.25 m half-span boxes.
    #[test]
    fn live_overlay_skips_low_static_wall() {
        let dir = temp_dir("low_static_wall_overlay");
        let pcd = dir.join("room.pcd");
        let mut pts = Vec::new();
        for ix in -10..=10 {
            for iy in -5..=5 {
                pts.push([ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, -0.39]);
            }
        }
        // Low static baseboard/curb at x=0.50, y=0.10, z=-0.15 -> voxel cz = floor(-0.15/0.2 - 0.5) = -2.
        pts.push([0.50, 0.10, -0.15]);
        write_ascii_pcd(&pcd, &pts);

        let session = PlannerSession::new(Some(dir.join(".nav")));
        let id = MapIdentity::new("curb_room", 1, "map");
        let cfg = test_cfg();
        session.prepare(&pcd, &id, &cfg, || false).unwrap();

        let start = LtMlsPoint { x: -1.5, y: 0.1, z: 0.0 };
        let skipped = session.filter_live_obstacles_to_regions(
            "curb_room",
            1,
            start,
            &cfg,
            &[[0.50, 0.10, -0.15, -0.12]],
            32,
        );
        assert!(
            skipped.is_empty(),
            "static obstacle in cz=-2 must match static map and not leak: {skipped:?}"
        );

        // 1x4 elongated live obstacle strip (0.80 m long) must split into compact regions (<= 0.21 m).
        let strip = session.filter_live_obstacles_to_regions(
            "curb_room",
            1,
            start,
            &cfg,
            &[
                [0.10, -0.70, -0.15, 0.30],
                [0.30, -0.70, -0.15, 0.30],
                [0.50, -0.70, -0.15, 0.30],
                [0.70, -0.70, -0.15, 0.30],
            ],
            32,
        );
        assert!(strip.len() >= 2, "0.80 m strip must split instead of bloating into one square");
        assert!(
            strip.iter().all(|r| r.radius_xy_m <= 0.21),
            "compact live regions must cap half-span <= 0.21 m, got {strip:?}"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    // Unmapped 1.6 m wide x 3.5 m deep U-trap around start (including wall-grazing offset)
    // must compress into compact AABBs and force escape out the mouth without wall piercing.
    #[test]
    fn live_aabbs_seal_narrow_utrap() {
        let dir = temp_dir("narrow_utrap_aabbs");
        let pcd = dir.join("room.pcd");
        let mut pts = Vec::new();
        for ix in 20..=70 {
            for iy in -15..=15 {
                pts.push([ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, 0.0]);
            }
        }
        write_ascii_pcd(&pcd, &pts);

        let session = PlannerSession::new(Some(dir.join(".nav")));
        let id = MapIdentity::new("utrap_room", 1, "map");
        let mut cfg = test_cfg();
        cfg.robot_radius = 0.40;
        session.prepare(&pcd, &id, &cfg, || false).unwrap();

        let mut live_cols = Vec::new();
        // South & north inner faces at y = -0.70, +0.70 for x in [6.50, 9.90]; back at x = 9.90.
        for ix in 32..=49 {
            let wx = (ix as f64 + 0.5) * 0.20;
            live_cols.push([wx, -0.70, 0.25, 1.35]);
            live_cols.push([wx, 0.70, 0.25, 1.35]);
        }
        for iy in -4..=3 {
            let wy = (iy as f64 + 0.5) * 0.20;
            live_cols.push([9.90, wy, 0.25, 1.35]);
        }

        for start_pt in [
            LtMlsPoint { x: 8.26, y: 0.11, z: 0.35 },
            LtMlsPoint { x: 8.26, y: 0.25, z: 0.35 },
        ] {
            let aabbs = session.filter_live_obstacles_to_aabbs(
                "utrap_room",
                1,
                start_pt,
                &cfg,
                &live_cols,
                128,
            );
            assert!(
                aabbs.len() <= 8,
                "8.6 m U-trap should merge into <=8 AABBs, got {}",
                aabbs.len()
            );
            let req = PlanRequest {
                start: pose(start_pt.x, start_pt.y, start_pt.z),
                goal: pose(12.5, 0.0, 0.35),
                options: cfg,
                temporary_overlay: TemporaryOverlay::default(),
            };
            let planned = session.run(&pcd, &id, &req, &aabbs, || false).unwrap();
            assert!(
                planned.ok && planned.reached_goal,
                "start {start_pt:?} must escape U-trap cleanly, got {planned:?}"
            );
            let min_x = planned
                .path
                .iter()
                .map(|p| p.point.x)
                .fold(f64::INFINITY, f64::min);
            assert!(
                min_x < 6.40,
                "route from {start_pt:?} must back out past U-trap mouth x=6.40 (min_x={min_x:.2}, path={:?})",
                planned
                    .path
                    .iter()
                    .map(|p| (p.point.x, p.point.y))
                    .collect::<Vec<_>>()
            );
            // Every segment crossing |y| >= 0.70 must do so strictly outside x in [6.40, 10.00].
            for w in planned.path.windows(2) {
                let (a, b) = (w[0].point, w[1].point);
                if (a.y.abs() < 0.70) != (b.y.abs() < 0.70) {
                    let cross_x = 0.5 * (a.x + b.x);
                    assert!(
                        cross_x < 6.35 || cross_x > 10.05,
                        "segment ({:.2},{:.2})->({:.2},{:.2}) pierced U-trap side wall",
                        a.x,
                        a.y,
                        b.x,
                        b.y
                    );
                }
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}
