//! Single-source-of-truth OctoPlanner3D planning session, `.nav/` disk cache,
//! temporary-overlay validation, and live obstacle clearing.

use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::Instant;

use crate::cache::{self, CacheMeta};
use crate::offline::{build_state_from_pcd, file_cache_stamp, profile_slot_path_for_map};
use crate::planner::{
    self, LtMlsExternalBlockedRegion, LtMlsPlanMeta, LtMlsPlannerConfig,
    LT_MLS_ENDPOINT_FAIL_GOAL_SNAP, LT_MLS_ENDPOINT_FAIL_START_SNAP, LT_MLS_OUTCOME_CANCELLED,
    LT_MLS_OUTCOME_EXHAUSTED, LT_MLS_OUTCOME_FOUND, LT_MLS_OUTCOME_ITERATION_LIMIT,
    LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY,
};
use crate::route_check::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{
    PlannerState, LT_MLS_QUERY_BUDGET, LT_MLS_QUERY_CANCELLED, LT_MLS_QUERY_EDGE_SEARCH,
    LT_MLS_QUERY_ENDPOINT_ATTACH, LT_MLS_QUERY_GOAL_ATTACH, LT_MLS_QUERY_START_ATTACH,
};

pub const MAX_TEMPORARY_BLOCKED_REGIONS: usize = 64;
pub const PREPARATION_PROFILE_LEN: usize = 13;

const METRIC_TOLERANCE_EPSILON_M: f64 = 1e-6;
const DEFAULT_MAX_ITERATIONS: i32 = 500_000;
const DEFAULT_ROBOT_RADIUS_FALLBACK_M: f64 = 0.20;
const DEFAULT_FLOOR_CHANGE_PENALTY: f64 = 1.5;
const DEFAULT_MAX_STEP_HEIGHT_M: f64 = 0.25;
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
        surface_closing_radius_m: 0.60,
        search_resolution_m: 0.40,
        robot_radius: 0.25,
        body_offset_m: 0.0,
        body_clearance_below_m: 0.0,
        body_clearance_above_m: 0.0,
        terminal_goal_tolerance_m: 0.5,
        terminal_goal_xy_tolerance_m: 0.35,
        terminal_goal_z_tolerance_m: 0.75,
        support_height_m: 0.0,
        support_height_tolerance_m: 0.0,
        floor_change_penalty: DEFAULT_FLOOR_CHANGE_PENALTY,
        max_step_height: DEFAULT_MAX_STEP_HEIGHT_M,
        max_slope: 0.0,
        obstacle_clearance_weight: DEFAULT_OBSTACLE_CLEARANCE_WEIGHT,
        max_iterations: DEFAULT_MAX_ITERATIONS,
        snap_search_radius_cells: 6,
        obstacle_clearance_radius_cells: 2,
        _reserved: 0,
        body_collision: 0,
        ground_support: 1,
        direct_support_only: 0,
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
        surface_closing_radius_m: nonnegative_or_default(options.surface_closing_radius_m, 0.60),
        search_resolution_m: nonnegative_or_default(options.search_resolution_m, 0.40),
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
        floor_change_penalty: nonnegative_or_default(
            options.floor_change_penalty,
            DEFAULT_FLOOR_CHANGE_PENALTY,
        ),
        max_step_height: nonnegative_or_default(options.max_step_height, DEFAULT_MAX_STEP_HEIGHT_M),
        max_slope: nonnegative_or_default(options.max_slope, 0.0),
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
        obstacle_clearance_radius_cells: options.obstacle_clearance_radius_cells.max(0),
        _reserved: 0,
        body_collision: u8::from(options.body_collision != 0),
        ground_support: u8::from(options.ground_support != 0),
        direct_support_only: u8::from(options.direct_support_only != 0),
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
    profile_slot_path_for_map(cache_dir, identity, profile, 0, 0, 0, true, 0.0)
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

pub fn query_stage_name(stage: u32) -> &'static str {
    match stage {
        LT_MLS_QUERY_GOAL_ATTACH => "goal_attach",
        LT_MLS_QUERY_START_ATTACH => "start_attach",
        LT_MLS_QUERY_ENDPOINT_ATTACH => "endpoint_attach",
        LT_MLS_QUERY_EDGE_SEARCH => "edge_search",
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
            if meta.start_failure == LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY {
                "start_temporary_obstacle"
            } else {
                "start_snap_exhausted"
            }
        }
        LT_MLS_ENDPOINT_FAIL_GOAL_SNAP => {
            if meta.goal_raw_outside_bounds != 0 {
                "goal_outside_static_map"
            } else {
                "goal_snap_exhausted"
            }
        }
        _ => match meta.failure_stage {
            LT_MLS_QUERY_START_ATTACH => "start_snap_exhausted",
            LT_MLS_QUERY_GOAL_ATTACH => "goal_snap_exhausted",
            _ => "",
        },
    }
}

#[allow(clippy::too_many_arguments)]
fn execute_prepared_plan(
    state: &PlannerState,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    sanitized_cfg: &LtMlsPlannerConfig,
    req: &PlanRequest,
    no_go: &[LtMlsMetricRegion],
    live_aabbs: &[LtMlsMetricRegion],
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
    let plan_outcome = planner::plan_route_with_live_and_cost(
        state,
        sanitized_cfg,
        resolution,
        bounds,
        req.start,
        req.goal,
        no_go,
        live_aabbs,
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
                    result.reached_goal = result.goal_xy_error_m
                        <= sanitized_cfg.terminal_goal_xy_tolerance_m + METRIC_TOLERANCE_EPSILON_M
                        && result.goal_z_error_m
                            <= sanitized_cfg.terminal_goal_z_tolerance_m
                                + METRIC_TOLERANCE_EPSILON_M;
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
    traj_stamp: (u8, u64, i64, bool),
    res_override_m: f64,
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

impl SessionInner {
    fn load_map(&mut self, map_path: &Path, identity: &MapIdentity) -> Result<(), SessionError> {
        let file_stamp = file_cache_stamp(map_path);
        if self.map_loaded
            && self.map_identity.map_id == identity.map_id
            && self.map_identity.frame_id == identity.frame_id
            && self.map_path == map_path
            && file_stamp.is_some()
            && self.map_file_stamp == file_stamp
        {
            // No-go / POI metadata edits bump `content_epoch` without changing `map.pcd`.
            // Keep the prepared geometry/graph/ALT hot and update the session identity.
            self.map_identity = identity.clone();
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
        let traj_stamp = crate::pcd::sibling_trajectory_stamp(&self.map_path);
        let res_override_m = crate::pcd::env_voxel_resolution_override().unwrap_or(0.0);
        if let Some(ref prep) = self.prepared {
            if prep.profile == profile
                && prep.traj_stamp == traj_stamp
                && prep.res_override_m.to_bits() == res_override_m.to_bits()
            {
                return Ok(true);
            }
        }
        if cancel() {
            return Ok(false);
        }

        let (traj_present_tag, traj_file_size, traj_mtime_ns, traj_prior_enabled) = traj_stamp;
        let cache_stamp = self
            .cache_dir
            .as_ref()
            .and_then(|_| file_cache_stamp(&self.map_path));
        let cache_slot = self.cache_dir.as_ref().map(|dir| {
            profile_slot_path_for_map(
                dir,
                &self.map_identity,
                &profile,
                traj_present_tag,
                traj_file_size,
                traj_mtime_ns,
                traj_prior_enabled,
                res_override_m,
            )
        });

        let mut loaded_state: Option<PlannerState> = None;
        if let (Some(slot), Some((source_file_size, source_mtime_ns))) =
            (cache_slot.as_ref(), cache_stamp)
        {
            // Geometry cache is keyed by `(map_id, frame_id, pcd_size, pcd_mtime_ns, traj_stamp,
            // res_override, profile)`; no-go/POI edits bump `content_epoch` without changing geometry.
            let meta = CacheMeta {
                map_id: &self.map_identity.map_id,
                content_epoch: 0,
                frame_id: &self.map_identity.frame_id,
                source_file_size,
                source_mtime_ns,
                profile: &profile,
                traj_present_tag,
                traj_file_size,
                traj_mtime_ns,
                traj_prior_enabled,
                voxel_resolution_override_m: res_override_m,
            };
            if let Ok((state, _rev)) = cache::load_from_file(slot, &meta) {
                self.cache_load_count += 1;
                loaded_state = Some(state);
            }
        }

        let (state, resolution) = match loaded_state {
            Some(s) => {
                let res = s.resolution().unwrap_or(0.20);
                (s, res)
            }
            None => {
                if cancel() {
                    return Ok(false);
                }
                let (built, res) = build_state_from_pcd(&self.map_path, sanitized_cfg)?;
                if cancel() {
                    return Ok(false);
                }
                self.map_load_count += 1;
                if let (Some(slot), Some((source_file_size, source_mtime_ns))) =
                    (cache_slot.as_ref(), cache_stamp)
                {
                    let meta = CacheMeta {
                        map_id: &self.map_identity.map_id,
                        content_epoch: 0,
                        frame_id: &self.map_identity.frame_id,
                        source_file_size,
                        source_mtime_ns,
                        profile: &profile,
                        traj_present_tag,
                        traj_file_size,
                        traj_mtime_ns,
                        traj_prior_enabled,
                        voxel_resolution_override_m: res_override_m,
                    };
                    let _ = cache::save_to_file(&built, 1, slot, &meta);
                }
                (built, res)
            }
        };

        let bounds = planner::compute_metric_bounds(&state, sanitized_cfg, resolution);
        self.prepared = Some(PreparedState {
            state,
            resolution,
            bounds,
            profile,
            traj_stamp,
            res_override_m,
        });
        self.prepare_count += 1;
        Ok(true)
    }

    // Return true if `(map_id, content_epoch)` matches the loaded map, refreshing
    // `content_epoch` in-place on metadata-only bumps whose `map.pcd` stamp is unchanged.
    fn matches_or_refresh_epoch(&mut self, map_id: &str, content_epoch: i64) -> bool {
        if !self.map_loaded || self.map_identity.map_id != map_id {
            return false;
        }
        if self.map_identity.content_epoch == content_epoch {
            return true;
        }
        let same_file = content_epoch > self.map_identity.content_epoch
            && self.map_file_stamp.is_some()
            && file_cache_stamp(&self.map_path) == self.map_file_stamp;
        if !same_file {
            return false;
        }
        self.map_identity.content_epoch = content_epoch;
        true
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
) -> std::collections::HashMap<(i32, i32), (f64, f64)> {
    let res = prep.resolution;
    let surface = prep.state.query_surface();
    let index = prep
        .state
        .geometry_index
        .get_or_init(|| crate::route_check::Index::new(&prep.state));

    let mut filtered: std::collections::HashMap<(i32, i32), (f64, f64)> =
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
        // Match pcd.rs voxelization `floor(z/res - 0.5)`. Keep `z_hi_cell` bounded to the
        // live box (never overhead clearance) and ignore walkable surface voxels below
        // `max_z - 0.16` so floor-standing obstacles are never hidden by static floors.
        let z_lo_cell = (min_z / res - 0.5).floor() as i32;
        let z_hi_cell = (max_z / res - 0.5).floor() as i32;
        let mut in_static_map = false;
        'static_nb: for dx in -1..=1 {
            for dy in -1..=1 {
                let entries = index.surface_entries(cx + dx, cy + dy);
                if let Some(levels) = index.occupied_levels(cx + dx, cy + dy) {
                    if levels.iter().any(|&oz| {
                        oz >= z_lo_cell
                            && oz <= z_hi_cell
                            && !entries.is_some_and(|es| {
                                es.iter().any(|&(sz, sidx)| {
                                    sz == oz && surface.cell_z_m(sidx as usize, res) + 0.16 < max_z
                                })
                            })
                    }) {
                        in_static_map = true;
                        break 'static_nb;
                    }
                }
                // Suppress live returns that lie within the static map's walkable surface
                // envelope (observed or closed stair treads/risers) while preserving new
                // boxes/people rising > 0.16 m above that surface.
                if let Some(entries) = entries {
                    if entries.iter().any(|&(_, idx)| {
                        let z_surf = surface.cell_z_m(idx as usize, res);
                        max_z <= z_surf + 0.16 && min_z >= z_surf - 0.24
                    }) {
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
                e.0 = e.0.min(min_z);
                e.1 = e.1.max(max_z);
            })
            .or_insert((min_z, max_z));
    }
    filtered
}

// Merge contiguous live obstacle cells into compact axis-aligned strips (X-runs, then matching
// Y-adjacent runs) so long unmapped walls compress into a handful of exact AABBs.
fn merge_live_cells_to_aabbs(
    filtered: &std::collections::HashMap<(i32, i32), (f64, f64)>,
    res: f64,
) -> Vec<LtMlsMetricRegion> {
    let mut cells: Vec<(i32, i32, f64, f64)> = filtered
        .iter()
        .map(|(&(cx, cy), &(min_z, max_z))| (cy, cx, min_z, max_z))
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
        self.run_with_live_and_cost_scale(map_path, identity, req, no_go, &[], None, cancel)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn run_with_live_and_cost_scale(
        &self,
        map_path: impl AsRef<Path>,
        identity: &MapIdentity,
        req: &PlanRequest,
        no_go: &[LtMlsMetricRegion],
        live_aabbs: &[LtMlsMetricRegion],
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
        execute_prepared_plan(
            &prep.state,
            prep.resolution,
            prep.bounds,
            &sanitized,
            req,
            no_go,
            live_aabbs,
            cost_scale,
            cancel,
            started,
        )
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
        if !inner.matches_or_refresh_epoch(map_id, content_epoch) {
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
            // Clear down to `floor_gz + 1` when live floor is confirmed so 0.10 m maps do not
            // retain 10-20 cm stubs; `state.rs` still protects real static steps <= max_step_cells.
            let min_gz = if has_live_floor {
                if c.clear_min_z <= c.floor_z + 0.25 + 1e-6 {
                    floor_gz + 1
                } else {
                    (floor_gz + 1).max(raw_min_gz)
                }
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
        let mut inner = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if !inner.matches_or_refresh_epoch(map_id, content_epoch) {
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
        let z_below = sanitized.support_height_m.max(0.0);
        let z_above = (planner::body_height(&sanitized, res) - z_below).max(0.0);
        let mut trimmed = Vec::with_capacity(merged.len() + 4);
        for reg in merged {
            trim_aabb_clear_of_start(reg, start, reach, z_below, z_above, res, &mut trimmed);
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
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    let (state, resolution) = build_state_from_pcd(map_path, &sanitized)?;
    if cancel() {
        return Ok(cancelled_result(req, started));
    }
    let bounds = planner::compute_metric_bounds(&state, &sanitized, resolution);
    execute_prepared_plan(
        &state,
        resolution,
        bounds,
        &sanitized,
        req,
        no_go,
        &[],
        None,
        cancel,
        started,
    )
}
