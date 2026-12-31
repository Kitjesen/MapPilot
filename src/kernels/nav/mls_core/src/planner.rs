//! Upper-layer OctoPlanner3D planning, surface-support geometry, and no-go /
//! external-preblocked policy filtering.
//!
//! Consolidates the remaining C++ orchestration logic from `octoplanner/`
//! (`planner.cpp`, `planner_geometry.cpp`, and `rustGraphConfig`) behind a
//! non-unwinding C ABI while preserving exact metric/policy semantics.

use crate::ground_query::{self, LtMlsGroundConfig};
use crate::query::{QueryError, QueryStage};
use crate::route_check::{self, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{
    LtMlsCell, LtMlsConfig, LtMlsGraphConfig, PlannerState, LT_MLS_QUERY_BUDGET,
    LT_MLS_QUERY_CANCELLED, LT_MLS_QUERY_EDGE_SEARCH, LT_MLS_QUERY_ENDPOINT_ATTACH,
    LT_MLS_QUERY_GOAL_ATTACH, LT_MLS_QUERY_NONE, LT_MLS_QUERY_START_ATTACH,
};

fn surface_height_at(
    index: &route_check::Index,
    surface: &crate::query::Surface,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
) -> Option<f64> {
    let entries = index.surface_entries(x, y)?;
    let mut best = None;
    let use_metric = surface.surface_z().is_some();
    for &(cz, idx) in entries {
        let value = if use_metric {
            surface.cell_z_m(idx as usize, resolution)
        } else {
            f64::from(cz + 1) * resolution
        };
        let distance = if use_metric {
            (expected_z - value).abs()
        } else {
            let bottom = f64::from(cz) * resolution;
            (bottom - expected_z).max(0.0).max(expected_z - value)
        };
        if distance > tolerance + 1e-7 {
            continue;
        }
        if distance <= 1e-7 {
            return Some(value);
        }
        if best.is_none_or(|(current, _)| distance < current) {
            best = Some((distance, value));
        }
    }
    best.map(|(_, value)| value)
}

const METRIC_EPS: f64 = 1e-6;

pub const LT_MLS_ENDPOINT_FAIL_NONE: u32 = 0;
pub const LT_MLS_ENDPOINT_FAIL_START_SNAP: u32 = 1;
pub const LT_MLS_ENDPOINT_FAIL_GOAL_SNAP: u32 = 2;

pub const LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY: u32 = 5;

pub const LT_MLS_OUTCOME_FOUND: u32 = 1;
pub const LT_MLS_OUTCOME_EXHAUSTED: u32 = 2;
pub const LT_MLS_OUTCOME_ITERATION_LIMIT: u32 = 3;
pub const LT_MLS_OUTCOME_CANCELLED: u32 = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMlsExternalBlockedRegion {
    pub center: LtMlsPoint,
    pub radius_xy_m: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsPlannerConfig {
    pub surface_closing_radius_m: f64,
    pub search_resolution_m: f64,
    pub robot_radius: f64,
    pub body_offset_m: f64,
    pub body_clearance_below_m: f64,
    pub body_clearance_above_m: f64,
    pub terminal_goal_tolerance_m: f64,
    pub terminal_goal_xy_tolerance_m: f64,
    pub terminal_goal_z_tolerance_m: f64,
    pub support_height_m: f64,
    pub support_height_tolerance_m: f64,
    pub floor_change_penalty: f64,
    pub max_step_height: f64,
    pub max_slope: f64,
    pub obstacle_clearance_weight: f64,
    pub max_iterations: i32,
    pub snap_search_radius_cells: i32,
    pub obstacle_clearance_radius_cells: i32,
    pub _reserved: i32,
    pub body_collision: u8,
    pub ground_support: u8,
    pub direct_support_only: u8,
    pub _pad: [u8; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsPlanMeta {
    pub outcome: u32,
    pub endpoint_failure: u32,
    pub start_failure: u32,
    pub failure_stage: u32,
    pub failure_segment: i32,
    pub failure_cell: LtMlsCell,
    pub start_raw_outside_bounds: u8,
    pub goal_raw_outside_bounds: u8,
    pub used_surface_graph: u8,
    pub used_rust_graph: u8,
}

pub(crate) fn body_height(cfg: &LtMlsPlannerConfig, resolution: f64) -> f64 {
    if cfg.support_height_m > 0.0 {
        cfg.support_height_m + resolution.max(cfg.body_clearance_above_m)
    } else if cfg.body_clearance_below_m > 0.0 || cfg.body_clearance_above_m > 0.0 {
        resolution.max(cfg.body_clearance_below_m + cfg.body_clearance_above_m)
    } else {
        0.6
    }
}

fn surface_query_window(cfg: &LtMlsPlannerConfig, resolution: f64) -> (f64, f64) {
    let stand_height = if cfg.support_height_m > 0.0 {
        cfg.support_height_m
    } else {
        0.0
    };
    let window = cfg
        .support_height_tolerance_m
        .max(resolution)
        .max(0.5 * stand_height);
    (stand_height, window)
}

pub(crate) fn is_inside_metric_bounds(bounds: LtMlsMetricRegion, p: LtMlsPoint) -> bool {
    p.x >= bounds.min.x - METRIC_EPS
        && p.x <= bounds.max.x + METRIC_EPS
        && p.y >= bounds.min.y - METRIC_EPS
        && p.y <= bounds.max.y + METRIC_EPS
        && p.z >= bounds.min.z - METRIC_EPS
        && p.z <= bounds.max.z + METRIC_EPS
}

/// Metric step height tolerance. For PCD-backed surfaces carrying per-voxel
/// top elevations (`has_metric_z == true`), absorb up to 3 cm (capped at 0.15 * res)
/// of LiDAR vertical noise while strictly rejecting >= 0.30-0.40 m curbs/boxes.
#[inline]
pub(crate) fn metric_step_limit(max_step: f64, resolution: f64, has_metric_z: bool) -> f64 {
    if !max_step.is_finite() || max_step <= 0.0 {
        return 0.0;
    }
    if has_metric_z && resolution.is_finite() && resolution > 0.0 {
        max_step + (0.03_f64).min(0.15 * resolution)
    } else {
        max_step
    }
}

/// Integer vertical cell span needed so a step of height `max_step` cannot be
/// severed by `resolution` voxel quantization. With per-voxel metric Z, two voxels
/// differing by `dz` cells can have metric gap as small as `(dz - 1) * resolution`,
/// so `dz <= floor(limit / resolution) + 1` is exact and gated by `metric_step_limit`.
#[inline]
pub(crate) fn step_cells_for_surface(max_step: f64, resolution: f64, has_metric_z: bool) -> i32 {
    if !max_step.is_finite() || max_step <= 0.0 || !resolution.is_finite() || resolution <= 0.0 {
        return 0;
    }
    if has_metric_z {
        let limit = metric_step_limit(max_step, resolution, true);
        ((limit / resolution + 1e-9).floor() as i32 + 1).max(1)
    } else {
        ((max_step / resolution + 1e-9).floor() as i32).max(1)
    }
}

#[cfg(test)]
pub(crate) fn derive_surface_and_graph_config(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
) -> Result<(LtMlsConfig, LtMlsGraphConfig), i32> {
    derive_surface_and_graph_config_inner(cfg, resolution, false).map(|(s, g, _, _, _)| (s, g))
}

pub(crate) fn derive_pcd_surface_and_graph_config(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
) -> Result<(LtMlsConfig, LtMlsGraphConfig, f32, f32, f32), i32> {
    derive_surface_and_graph_config_inner(cfg, resolution, true)
}

fn derive_surface_and_graph_config_inner(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    has_metric_z: bool,
) -> Result<(LtMlsConfig, LtMlsGraphConfig, f32, f32, f32), i32> {
    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(-2);
    }
    let bh = body_height(cfg, resolution);
    let clearance = ((bh / resolution - 1e-9).ceil() as i32).max(0);
    let closing = if cfg.direct_support_only == 0 {
        cfg.surface_closing_radius_m.max(0.0)
    } else {
        0.0
    };
    let surface = LtMlsConfig {
        clearance_cells: clearance,
        closing_passes: ((closing / resolution - 1e-9).ceil().max(0.0)) as u32,
        closing_radius_cells: (closing / resolution) as f32,
    };
    let stride = ((cfg.search_resolution_m / resolution - 1e-9).ceil() as i32).max(1);
    let height_stride = if cfg.max_slope > 0.0 {
        stride.max((1.0 / cfg.max_slope - 1e-9).ceil() as i32)
    } else {
        stride
    };
    let step_cells = step_cells_for_surface(cfg.max_step_height, resolution, has_metric_z);
    let step_limit_m = metric_step_limit(cfg.max_step_height, resolution, has_metric_z) as f32;
    let wall_clearance_cells = if resolution > 0.0 && cfg.robot_radius > 0.0 {
        ((cfg.robot_radius / resolution + 1e-9).floor() as i32).max(0)
    } else {
        0
    };
    // Continuous cell clearance using voxel-center wall distance with 0.25-cell voxel-snap
    // tolerance (`(w + 1.25) * res >= robot_radius`), clamped >= 0.25 whenever `r >= res` so
    // `w = 0.0` and diagonal `0.207` stay blocked while real 0.75-0.95 m doorways (`w = 2.0`
    // at 0.10 m, `w = 1.0` at 0.20 m) are never sealed by 1 cm of global grid quantization.
    let metric_wall_clearance_cells = if has_metric_z && resolution > 0.0 && cfg.robot_radius > 0.0
    {
        let raw = (cfg.robot_radius / resolution - 1.25).max(0.0);
        if cfg.robot_radius >= resolution {
            raw.max(0.25) as f32
        } else {
            raw as f32
        }
    } else {
        0.0
    };
    let cell_scale = if resolution < 0.20 {
        ((0.20 / resolution).round() as i32).max(1)
    } else {
        1
    };
    let graph = LtMlsGraphConfig {
        node_spacing_cells: stride,
        max_link_cells: height_stride.max(step_cells),
        wall_clearance_cells,
        wall_buffer_cells: cfg
            .obstacle_clearance_radius_cells
            .saturating_mul(cell_scale)
            .max(1),
        wall_buffer_weight: cfg.obstacle_clearance_weight.max(0.0) as f32,
        step_penalty_weight: cfg.floor_change_penalty.max(0.0) as f32,
        max_slope: cfg.max_slope.max(0.0) as f32,
        max_step_cells: step_cells,
        horizontal_hop_cells: height_stride,
    };
    Ok((
        surface,
        graph,
        step_limit_m,
        bh as f32,
        metric_wall_clearance_cells,
    ))
}

pub(crate) fn compute_metric_bounds(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
) -> Option<LtMlsMetricRegion> {
    if !resolution.is_finite() || resolution <= 0.0 {
        return None;
    }
    let bh = body_height(cfg, resolution);
    if let Some(bounds) = state.bounds() {
        // Match pcd.rs voxelization: floor(x/r), floor(y/r), floor(z/r - 0.5).
        let snap_min = |v: f64| (v / resolution).floor() * resolution;
        let snap_max = |v: f64| ((v / resolution).floor() + 1.0) * resolution;
        let min_z = (bounds.min.z / resolution - 0.5).floor() * resolution;
        let max_z = ((bounds.max.z / resolution - 0.5).floor() + 1.5) * resolution + bh;
        return Some(LtMlsMetricRegion {
            min: LtMlsPoint {
                x: snap_min(bounds.min.x),
                y: snap_min(bounds.min.y),
                z: min_z,
            },
            max: LtMlsPoint {
                x: snap_max(bounds.max.x),
                y: snap_max(bounds.max.y),
                z: max_z,
            },
        });
    }
    let occupied = state.occupied();
    if occupied.is_empty() {
        return None;
    }
    let (mut min_x, mut min_y, mut min_z) = (i32::MAX, i32::MAX, i32::MAX);
    let (mut max_x, mut max_y, mut max_z) = (i32::MIN, i32::MIN, i32::MIN);
    for cell in occupied {
        min_x = min_x.min(cell.x);
        max_x = max_x.max(cell.x);
        min_y = min_y.min(cell.y);
        max_y = max_y.max(cell.y);
        min_z = min_z.min(cell.z);
        max_z = max_z.max(cell.z);
    }
    Some(LtMlsMetricRegion {
        min: LtMlsPoint {
            x: f64::from(min_x) * resolution,
            y: f64::from(min_y) * resolution,
            z: f64::from(min_z) * resolution,
        },
        max: LtMlsPoint {
            x: f64::from(max_x + 1) * resolution,
            y: f64::from(max_y + 1) * resolution,
            z: f64::from(max_z + 1) * resolution + bh,
        },
    })
}

pub(crate) fn query_column_surface(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    point: LtMlsPoint,
    resolution: f64,
) -> Option<f64> {
    if !point.finite() || !resolution.is_finite() || resolution <= 0.0 {
        return None;
    }
    let (stand_height, window) = surface_query_window(cfg, resolution);
    let expected_z = point.z - stand_height;
    if !expected_z.is_finite() || !window.is_finite() || window < 0.0 {
        return None;
    }
    let cell_x = (point.x / resolution).floor() as i32;
    let cell_y = (point.y / resolution).floor() as i32;
    let surface = state.query_surface();
    let index = state
        .geometry_index
        .get_or_init(|| route_check::Index::new(state));
    let ground = surface_height_at(index, surface, cell_x, cell_y, expected_z, window, resolution)?;
    if cfg.support_height_m > 0.0 {
        if ground >= point.z - METRIC_EPS {
            return None;
        }
    } else if ground - resolution >= point.z - METRIC_EPS {
        return None;
    }
    Some(ground)
}

pub(crate) fn has_surface_support(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    point: LtMlsPoint,
) -> bool {
    if !point.finite() || !resolution.is_finite() || resolution <= 0.0 {
        return false;
    }
    let Some(bounds) = bounds else {
        return false;
    };
    if !is_inside_metric_bounds(bounds, point) {
        return false;
    }
    if cfg.ground_support == 0 {
        return true;
    }
    query_column_surface(state, cfg, point, resolution).is_some()
}

pub(crate) fn metric_connection_within_limits(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    from: LtMlsPoint,
    to: LtMlsPoint,
) -> bool {
    let (dx, dy, dz) = (to.x - from.x, to.y - from.y, to.z - from.z);
    let rise = dz.abs();
    let horizontal = dx.hypot(dy);
    let surface = state.query_surface();
    let has_surface_z = surface.surface_z().is_some();
    let step_limit = metric_step_limit(cfg.max_step_height, resolution, surface.has_metric_z());
    if cfg.max_step_height > 0.0 && rise > step_limit + METRIC_EPS {
        return false;
    }
    if rise <= METRIC_EPS {
        return true;
    }
    if horizontal <= METRIC_EPS {
        return false;
    }
    if ground_query::slope_ok_for_segment(
        horizontal,
        rise,
        resolution,
        cfg.max_slope,
        has_surface_z,
    ) {
        return true;
    }
    if cfg.ground_support == 0 {
        return false;
    }
    match (
        query_column_surface(state, cfg, from, resolution),
        query_column_surface(state, cfg, to, resolution),
    ) {
        (Some(a), Some(b)) => (a - b).abs() <= METRIC_EPS,
        _ => false,
    }
}

/// Complete `OctoPlanner3D::startPlan` route query over `state`: bounds check,
/// unified no-go + external-preblocked region filtering, ground-hugging sparse
/// A* search with smoothing, standing-height lift, and terminal endpoint Z clamp.
#[allow(clippy::too_many_arguments)]
pub fn plan_route(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    start: LtMlsPose,
    goal: LtMlsPose,
    no_go_regions: &[LtMlsMetricRegion],
    ext_regions: &[LtMlsExternalBlockedRegion],
    cancel: impl FnMut() -> bool,
) -> Result<(Vec<LtMlsPose>, LtMlsPlanMeta), i32> {
    plan_route_with_live_and_cost(
        state,
        cfg,
        resolution,
        bounds,
        start,
        goal,
        no_go_regions,
        &[],
        ext_regions,
        None,
        cancel,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn plan_route_with_live_and_cost(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    start: LtMlsPose,
    goal: LtMlsPose,
    no_go_regions: &[LtMlsMetricRegion],
    live_regions: &[LtMlsMetricRegion],
    ext_regions: &[LtMlsExternalBlockedRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    mut cancel: impl FnMut() -> bool,
) -> Result<(Vec<LtMlsPose>, LtMlsPlanMeta), i32> {
    if !resolution.is_finite()
        || resolution <= 0.0
        || !start.point.finite()
        || !goal.point.finite()
        || (start.has_yaw != 0 && !start.yaw.is_finite())
        || (goal.has_yaw != 0 && !goal.yaw.is_finite())
    {
        return Err(-2);
    }
    let mut meta = LtMlsPlanMeta {
        failure_segment: -1,
        ..LtMlsPlanMeta::default()
    };
    meta.start_raw_outside_bounds =
        u8::from(!bounds.is_some_and(|b| is_inside_metric_bounds(b, start.point)));
    meta.goal_raw_outside_bounds =
        u8::from(!bounds.is_some_and(|b| is_inside_metric_bounds(b, goal.point)));
    if cancel() {
        meta.outcome = LT_MLS_OUTCOME_CANCELLED;
        meta.failure_stage = LT_MLS_QUERY_CANCELLED;
        return Ok((Vec::new(), meta));
    }

    let lift_z = if cfg.support_height_m > 0.0 {
        cfg.support_height_m
    } else {
        0.0
    };
    let mut query_start = start;
    let mut query_goal = goal;
    query_start.point.z -= lift_z;
    query_goal.point.z -= lift_z;

    let snap_scale = if resolution < 0.20 {
        ((0.20 / resolution).round() as i32).max(1)
    } else {
        1
    };
    let ground_cfg = LtMlsGroundConfig {
        resolution,
        robot_radius: cfg.robot_radius,
        body_height: body_height(cfg, resolution),
        max_step: cfg.max_step_height,
        max_slope: cfg.max_slope,
        z_tolerance: cfg
            .support_height_tolerance_m
            .max(cfg.max_step_height)
            .max(lift_z + resolution),
        max_snap_cells: cfg.snap_search_radius_cells.saturating_mul(snap_scale),
        max_iterations: cfg.max_iterations.max(1),
        smooth: 1,
    };

    let body_pad = if cfg.body_offset_m.is_finite() && cfg.body_offset_m > 0.0 {
        cfg.body_offset_m
    } else {
        0.0
    };
    let mut blocked_regions =
        Vec::with_capacity(no_go_regions.len() + live_regions.len() + ext_regions.len());
    // Expand only no-go zones by `body_offset_m` so global planning matches `verify.rs` and
    // `ScanGrid::no_go_pose` (`robot_radius + body_offset_m`) without narrowing physical doorways
    // or axial live blockages (`live_regions` / `ext_regions`).
    for &reg in no_go_regions {
        if !reg.min.finite()
            || !reg.max.finite()
            || reg.min.x > reg.max.x
            || reg.min.y > reg.max.y
            || reg.min.z > reg.max.z
        {
            return Err(-2);
        }
        blocked_regions.push(LtMlsMetricRegion {
            min: LtMlsPoint {
                x: reg.min.x - body_pad,
                y: reg.min.y - body_pad,
                z: reg.min.z,
            },
            max: LtMlsPoint {
                x: reg.max.x + body_pad,
                y: reg.max.y + body_pad,
                z: reg.max.z,
            },
        });
    }
    for &reg in live_regions {
        if !reg.min.finite()
            || !reg.max.finite()
            || reg.min.x > reg.max.x
            || reg.min.y > reg.max.y
            || reg.min.z > reg.max.z
        {
            continue;
        }
        blocked_regions.push(reg);
    }
    for reg in ext_regions {
        if !reg.center.x.is_finite()
            || !reg.center.y.is_finite()
            || !reg.radius_xy_m.is_finite()
            || !reg.min_z.is_finite()
            || !reg.max_z.is_finite()
            || reg.radius_xy_m <= 0.0
            || reg.min_z > reg.max_z
        {
            continue;
        }
        blocked_regions.push(LtMlsMetricRegion {
            min: LtMlsPoint {
                x: reg.center.x - reg.radius_xy_m,
                y: reg.center.y - reg.radius_xy_m,
                z: reg.min_z,
            },
            max: LtMlsPoint {
                x: reg.center.x + reg.radius_xy_m,
                y: reg.center.y + reg.radius_xy_m,
                z: reg.max_z,
            },
        });
    }
    if !ground_query::validate_config(&ground_cfg, &blocked_regions) {
        return Err(-2);
    }

    match state.query_ground_with_cost(
        query_start,
        query_goal,
        ground_cfg,
        &blocked_regions,
        cost_scale,
        cancel,
    ) {
        Err(fail) => {
            meta.failure_stage = match fail.stage {
                QueryStage::StartAttach => LT_MLS_QUERY_START_ATTACH,
                QueryStage::GoalAttach => LT_MLS_QUERY_GOAL_ATTACH,
                QueryStage::EndpointAttach => LT_MLS_QUERY_ENDPOINT_ATTACH,
                QueryStage::EdgeSearch => LT_MLS_QUERY_EDGE_SEARCH,
                QueryStage::None => LT_MLS_QUERY_NONE,
            };
            meta.failure_cell = LtMlsCell {
                x: fail.cell.x,
                y: fail.cell.y,
                z: fail.cell.z,
            };
            match fail.error {
                QueryError::Cancelled => {
                    meta.outcome = LT_MLS_OUTCOME_CANCELLED;
                    meta.failure_stage = LT_MLS_QUERY_CANCELLED;
                }
                QueryError::Budget => {
                    meta.outcome = LT_MLS_OUTCOME_ITERATION_LIMIT;
                    meta.failure_stage = LT_MLS_QUERY_BUDGET;
                }
                QueryError::StartUnreachable
                | QueryError::GoalUnreachable
                | QueryError::Exhausted => {
                    let no_start = fail.error == QueryError::StartUnreachable;
                    let no_goal = fail.error == QueryError::GoalUnreachable;
                    meta.outcome = LT_MLS_OUTCOME_EXHAUSTED;
                    if no_start {
                        meta.failure_stage = LT_MLS_QUERY_START_ATTACH;
                    }
                    if no_goal {
                        meta.failure_stage = LT_MLS_QUERY_GOAL_ATTACH;
                    }
                    if no_start || meta.failure_stage == LT_MLS_QUERY_START_ATTACH {
                        meta.endpoint_failure = LT_MLS_ENDPOINT_FAIL_START_SNAP;
                        if meta.start_raw_outside_bounds == 0
                            && ground_query::point_blocked_by_regions(
                                state,
                                query_start.point,
                                &ground_cfg,
                                &blocked_regions,
                            )
                        {
                            meta.start_failure = LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY;
                        }
                    } else if no_goal || meta.failure_stage == LT_MLS_QUERY_GOAL_ATTACH {
                        meta.endpoint_failure = LT_MLS_ENDPOINT_FAIL_GOAL_SNAP;
                    }
                }
            }
            Ok((Vec::new(), meta))
        }
        Ok(mut poses) => {
            if poses.is_empty() {
                return Err(-5);
            }
            if poses.len() == 1 {
                poses.push(poses[0]);
            }
            if lift_z > 0.0 {
                for pose in &mut poses {
                    pose.point.z += lift_z;
                }
                let keep_endpoint_z =
                    |end_pose: &mut LtMlsPose,
                     requested: LtMlsPose,
                     neighbor: LtMlsPose,
                     allow_terminal_clamp: bool| {
                        let ground_z = end_pose.point.z - lift_z;
                        let dz = (end_pose.point.z - requested.point.z).abs();
                        let within_standing_band =
                            dz <= cfg.support_height_tolerance_m + METRIC_EPS;
                        let needed_for_terminal_z = allow_terminal_clamp
                            && cfg.terminal_goal_z_tolerance_m.is_finite()
                            && dz > cfg.terminal_goal_z_tolerance_m + METRIC_EPS
                            && requested.point.z - cfg.body_clearance_below_m.max(0.0)
                                >= ground_z - METRIC_EPS;
                        if (within_standing_band || needed_for_terminal_z)
                            && (end_pose.point.x - requested.point.x)
                                .hypot(end_pose.point.y - requested.point.y)
                                <= 1e-4
                            && has_surface_support(state, cfg, resolution, bounds, requested.point)
                            && metric_connection_within_limits(
                                state,
                                cfg,
                                resolution,
                                requested.point,
                                neighbor.point,
                            )
                        {
                            end_pose.point.z = requested.point.z;
                        }
                    };
                let second = poses[1];
                keep_endpoint_z(&mut poses[0], start, second, false);
                let last_idx = poses.len() - 1;
                let penult = poses[last_idx - 1];
                keep_endpoint_z(&mut poses[last_idx], goal, penult, true);
            }
            meta.outcome = LT_MLS_OUTCOME_FOUND;
            meta.used_surface_graph = 1;
            meta.used_rust_graph = 1;
            Ok((poses, meta))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GraphConfig, SurfaceCell, SurfaceConfig};

    fn default_planner_cfg() -> LtMlsPlannerConfig {
        LtMlsPlannerConfig {
            surface_closing_radius_m: 0.0,
            search_resolution_m: 0.20,
            robot_radius: 0.20,
            body_offset_m: 0.0,
            body_clearance_below_m: 0.10,
            body_clearance_above_m: 0.25,
            terminal_goal_tolerance_m: 0.5,
            terminal_goal_xy_tolerance_m: 0.5,
            terminal_goal_z_tolerance_m: 0.10,
            support_height_m: 0.35,
            support_height_tolerance_m: 0.05,
            floor_change_penalty: 0.0,
            max_step_height: 0.45,
            max_slope: 0.0,
            obstacle_clearance_weight: 0.0,
            max_iterations: 20_000,
            snap_search_radius_cells: 4,
            obstacle_clearance_radius_cells: 0,
            _reserved: 0,
            body_collision: 0,
            ground_support: 1,
            direct_support_only: 1,
            _pad: [0; 2],
        }
    }

    #[test]
    fn planner_config_derivation_exact_multiples() {
        let mut cfg = default_planner_cfg();
        cfg.robot_radius = 0.30;
        let (_, g) = derive_surface_and_graph_config(&cfg, 0.10).unwrap();
        assert_eq!(g.wall_clearance_cells, 3);
        cfg.robot_radius = 0.35;
        cfg.search_resolution_m = 0.55;
        cfg.max_step_height = 0.55;
        cfg.max_slope = 1.0 / 7.0;
        let (_, g) = derive_surface_and_graph_config(&cfg, 0.05).unwrap();
        assert_eq!(g.wall_clearance_cells, 7);
        assert_eq!(g.node_spacing_cells, 11);
        assert_eq!(g.max_step_cells, 11);
        cfg.search_resolution_m = 0.05;
        let (_, g) = derive_surface_and_graph_config(&cfg, 0.05).unwrap();
        assert_eq!(g.horizontal_hop_cells, 7);
    }

    #[test]
    fn plan_route_lift_nogo_and_start_preblocked_failure() {
        let mut occupied = Vec::new();
        for x in -10..=10 {
            for y in -6..=6 {
                occupied.push(SurfaceCell::new(x, y, -1));
            }
        }
        let cfg = default_planner_cfg();
        let (sc, gc) = derive_surface_and_graph_config(&cfg, 0.20).unwrap();
        let state = PlannerState::new(
            occupied,
            Vec::new(),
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
        );
        let bounds = compute_metric_bounds(&state, &cfg, 0.20).unwrap();
        let start = LtMlsPose {
            point: LtMlsPoint { x: -1.5, y: 0.1, z: 0.35 },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal = LtMlsPose {
            point: LtMlsPoint { x: 1.5, y: 0.1, z: 0.35 },
            yaw: 0.5,
            has_yaw: 1,
        };
        let (poses, meta) =
            plan_route(&state, &cfg, 0.20, Some(bounds), start, goal, &[], &[], || false).unwrap();
        assert_eq!(meta.outcome, LT_MLS_OUTCOME_FOUND);
        assert!(poses.len() >= 2);
        assert!((poses[0].point.z - 0.35).abs() < 1e-6);
        assert!((poses.last().unwrap().point.z - 0.35).abs() < 1e-6);

        // Start inside external preblocked box classifies as ExternalPreblockedBody.
        let ext = [LtMlsExternalBlockedRegion {
            center: LtMlsPoint { x: -1.5, y: 0.1, z: 0.35 },
            radius_xy_m: 0.30,
            min_z: -0.2,
            max_z: 1.0,
        }];
        let (blocked_poses, blocked_meta) =
            plan_route(&state, &cfg, 0.20, Some(bounds), start, goal, &[], &ext, || false).unwrap();
        assert!(blocked_poses.is_empty());
        assert_eq!(blocked_meta.outcome, LT_MLS_OUTCOME_EXHAUSTED);
        assert_eq!(blocked_meta.endpoint_failure, LT_MLS_ENDPOINT_FAIL_START_SNAP);
        assert_eq!(blocked_meta.start_failure, LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY);

        // Square corner of a no-go zone and low floor-band obstacle both classify identically
        // to ground_query::region_blocks_segment (no start_snap_exhausted misclassification).
        let corner_nogo = [LtMlsMetricRegion {
            min: LtMlsPoint { x: -1.32, y: 0.28, z: 0.0 },
            max: LtMlsPoint { x: -0.90, y: 0.70, z: 1.0 },
        }];
        let (_, corner_meta) =
            plan_route(&state, &cfg, 0.20, Some(bounds), start, goal, &corner_nogo, &[], || false)
                .unwrap();
        assert_eq!(corner_meta.start_failure, LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY);

        let low_band = [LtMlsExternalBlockedRegion {
            center: LtMlsPoint { x: -1.5, y: 0.1, z: 0.05 },
            radius_xy_m: 0.30,
            min_z: 0.0,
            max_z: 0.15,
        }];
        let (_, low_meta) =
            plan_route(&state, &cfg, 0.20, Some(bounds), start, goal, &[], &low_band, || false)
                .unwrap();
        assert_eq!(low_meta.start_failure, LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY);
    }

    // Raw metric points strictly inside bounds.max.z + bh must not be rejected by Z quantization
    // at either 0.10 m or 0.20 m.
    #[test]
    fn metric_bounds_no_z_round_reject() {
        let mut cfg = default_planner_cfg();
        cfg.support_height_m = 0.35;
        cfg.body_clearance_above_m = 0.23; // bh = 0.58 m

        for (res, top_z) in [(0.10_f64, 0.04_f64), (0.20_f64, 0.09_f64)] {
            let pcd = format!(
                "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nPOINTS 4\nDATA ascii\n\
                0.0 0.0 0.0\n1.0 0.0 0.0\n0.0 1.0 0.0\n1.0 1.0 {top_z:.3}\n"
            );
            let (sc, gc) = derive_surface_and_graph_config(&cfg, res).unwrap();
            let state = PlannerState::from_pcd_bytes(
                pcd.as_bytes(),
                res,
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
            .unwrap();
            let raw_max_z = state.bounds().unwrap().max.z;
            let bh = body_height(&cfg, res);
            let bounds = compute_metric_bounds(&state, &cfg, res).unwrap();
            assert!(
                bounds.max.z >= raw_max_z + bh - METRIC_EPS,
                "res={res}: max_z {} < raw_max_z + bh {}",
                bounds.max.z,
                raw_max_z + bh
            );
            let inside = LtMlsPoint {
                x: 0.5,
                y: 0.5,
                z: raw_max_z + bh - 0.01,
            };
            assert!(
                is_inside_metric_bounds(bounds, inside),
                "res={res}: point {:?} inside bounds.max.z+bh must be accepted (bounds={:?})",
                inside,
                bounds
            );
            let outside = LtMlsPoint {
                x: 0.5,
                y: 0.5,
                z: bounds.max.z + 0.05,
            };
            assert!(!is_inside_metric_bounds(bounds, outside));
        }
    }
}
