//! Upper-layer OctoPlanner3D planning, surface-support geometry, no-go /
//! external-preblocked policy filtering, and planning-slice projection.
//!
//! Consolidates the remaining C++ orchestration logic from `octoplanner/`
//! (`planner.cpp`, `planner_geometry.cpp`, and `rustGraphConfig`) behind a
//! non-unwinding C ABI while preserving exact metric/policy semantics.

use crate::ground_query::{self, LtMlsGroundConfig};
use crate::query::{QueryError, QueryStage};
use crate::route_check::{self, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{
    LtMlsCell, LtMlsConfig, LtMlsGraphConfig, LtMlsSliceConfig, PlannerState, SurfaceCell,
    LT_MLS_QUERY_BUDGET, LT_MLS_QUERY_CANCELLED, LT_MLS_QUERY_EDGE_SEARCH,
    LT_MLS_QUERY_ENDPOINT_ATTACH, LT_MLS_QUERY_GOAL_ATTACH, LT_MLS_QUERY_NONE,
    LT_MLS_QUERY_START_ATTACH,
};

fn surface_height_at(
    index: &route_check::Index,
    surface: Option<&crate::query::Surface>,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
) -> Option<f64> {
    let entries = index.surface_entries(x, y)?;
    let mut best = None;
    let use_metric = surface.is_some_and(|s| s.surface_z().is_some());
    for &(cz, idx) in entries {
        let value = if use_metric {
            surface.unwrap().cell_z_m(idx as usize, resolution)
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

#[inline]
fn occupied_in_z_range(levels: &[i32], low_z: i32, high_z: i32) -> bool {
    if levels.len() <= 8 {
        levels.iter().any(|&z| z >= low_z && z <= high_z)
    } else {
        let pos = levels.partition_point(|&z| z < low_z);
        pos < levels.len() && levels[pos] <= high_z
    }
}

#[inline]
fn column_has_surface_height(
    index: &route_check::Index,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
) -> bool {
    let Some(entries) = index.surface_entries(x, y) else {
        return false;
    };
    for &(cz, _) in entries {
        let bottom = f64::from(cz) * resolution;
        let value = f64::from(cz + 1) * resolution;
        let distance = (bottom - expected_z).max(0.0).max(expected_z - value);
        if distance <= tolerance + 1e-7 {
            return true;
        }
    }
    false
}

fn project_slice_cells(
    state: &PlannerState,
    cfg: LtMlsSliceConfig,
    mut cancel: impl FnMut() -> bool,
    out: &mut [u8],
) -> Result<i32, i32> {
    if state.surface_source
        || cfg.rows <= 0
        || cfg.cols <= 0
        || !cfg.resolution.is_finite()
        || cfg.resolution <= 0.0
        || !cfg.robot_radius.is_finite()
        || cfg.robot_radius < 0.0
        || !cfg.expected_ground.is_finite()
        || !cfg.support_tolerance.is_finite()
        || cfg.support_tolerance < 0.0
    {
        return Err(-2);
    }
    let rows = cfg.rows as usize;
    let cols = cfg.cols as usize;
    let total = rows.checked_mul(cols).ok_or(-3)?;
    if out.len() < total {
        return Err(-2);
    }
    let out = &mut out[..total];
    out.fill(0);
    if cancel() {
        return Ok(3);
    }

    let index = state
        .geometry_index
        .get_or_init(|| route_check::Index::new(state));
    let occupied = index.occupied_grid();
    let r = cfg.resolution;

    if cfg.body_collision != 0 && cfg.low_z <= cfg.high_z {
        let radius_cells = ((cfg.robot_radius / r - 1e-9).ceil() as i32).max(0);
        let radius_sq = cfg.robot_radius * cfg.robot_radius;
        let mut disk_offsets = Vec::new();
        for dx in -radius_cells..=radius_cells {
            let fx = dx as f64 * r;
            for dy in -radius_cells..=radius_cells {
                let fy = dy as f64 * r;
                if fx * fx + fy * fy <= radius_sq + 1e-9 {
                    disk_offsets.push((dx, dy));
                }
            }
        }
        let mut gx_lo = cfg.min_x.saturating_sub(radius_cells);
        let mut gx_hi = cfg
            .min_x
            .saturating_add(cfg.cols - 1)
            .saturating_add(radius_cells);
        let mut gy_lo = cfg.min_y.saturating_sub(radius_cells);
        let mut gy_hi = cfg
            .min_y
            .saturating_add(cfg.rows - 1)
            .saturating_add(radius_cells);
        if let Some((bx0, bx1, by0, by1)) = occupied.dense_bounds() {
            gx_lo = gx_lo.max(bx0);
            gx_hi = gx_hi.min(bx1);
            gy_lo = gy_lo.max(by0);
            gy_hi = gy_hi.min(by1);
        }
        for gy in gy_lo..=gy_hi {
            if cancel() {
                return Ok(3);
            }
            for gx in gx_lo..=gx_hi {
                let Some(levels) = occupied.get(gx, gy) else {
                    continue;
                };
                if !occupied_in_z_range(levels, cfg.low_z, cfg.high_z) {
                    continue;
                }
                for &(dx, dy) in &disk_offsets {
                    let col = gx - dx - cfg.min_x;
                    let row = gy - dy - cfg.min_y;
                    if col >= 0 && col < cfg.cols && row >= 0 && row < cfg.rows {
                        out[row as usize * cols + col as usize] = 2;
                    }
                }
            }
        }
    }

    let check_ref_z =
        cfg.body_collision == 0 || cfg.ref_z_cell < cfg.low_z || cfg.ref_z_cell > cfg.high_z;
    for row in 0..rows {
        if cancel() {
            return Ok(3);
        }
        let y = cfg.min_y + row as i32;
        let row_off = row * cols;
        for col in 0..cols {
            let idx = row_off + col;
            if out[idx] == 2 {
                continue;
            }
            let x = cfg.min_x + col as i32;
            if check_ref_z && index.is_occupied(SurfaceCell::new(x, y, cfg.ref_z_cell)) {
                out[idx] = 2;
                continue;
            }
            if cfg.ground_support == 0
                || column_has_surface_height(
                    index,
                    x,
                    y,
                    cfg.expected_ground,
                    cfg.support_tolerance,
                    r,
                )
            {
                out[idx] = 1;
            }
        }
    }
    Ok(0)
}

const METRIC_EPS: f64 = 1e-6;

pub const LT_MLS_ENDPOINT_FAIL_NONE: u32 = 0;
pub const LT_MLS_ENDPOINT_FAIL_START_SNAP: u32 = 1;
pub const LT_MLS_ENDPOINT_FAIL_GOAL_SNAP: u32 = 2;

pub const LT_MLS_TRAV_FAIL_NONE: u32 = 0;
pub const LT_MLS_TRAV_FAIL_OUTSIDE_BOUNDS: u32 = 1;
pub const LT_MLS_TRAV_FAIL_UNKNOWN_SPACE: u32 = 2;
pub const LT_MLS_TRAV_FAIL_GROUND_SUPPORT: u32 = 3;
pub const LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BELOW: u32 = 4;
pub const LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY: u32 = 5;
pub const LT_MLS_TRAV_FAIL_OCCUPIED_BODY: u32 = 6;

pub const LT_MLS_OUTCOME_NOT_STARTED: u32 = 0;
pub const LT_MLS_OUTCOME_FOUND: u32 = 1;
pub const LT_MLS_OUTCOME_EXHAUSTED: u32 = 2;
pub const LT_MLS_OUTCOME_ITERATION_LIMIT: u32 = 3;
pub const LT_MLS_OUTCOME_CANCELLED: u32 = 4;

pub const LT_MLS_SLICE_OK: u32 = 0;
pub const LT_MLS_SLICE_NOT_READY: u32 = 1;
pub const LT_MLS_SLICE_GRID_LIMIT: u32 = 2;
pub const LT_MLS_SLICE_CANCELLED: u32 = 3;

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
    pub preblocked_costmap_weight: f64,
    pub floor_change_penalty: f64,
    pub max_step_height: f64,
    pub max_slope: f64,
    pub same_floor_z_tolerance: f64,
    pub obstacle_clearance_weight: f64,
    pub max_iterations: i32,
    pub snap_search_radius_cells: i32,
    pub support_depth_cells: i32,
    pub support_patch_radius_cells: i32,
    pub support_patch_min_samples: i32,
    pub preblocked_costmap_radius_cells: i32,
    pub obstacle_clearance_radius_cells: i32,
    pub _reserved: i32,
    pub body_collision: u8,
    pub ground_support: u8,
    pub direct_support_only: u8,
    pub enable_preblocked_costmap: u8,
    pub lowest_traversable_only: u8,
    pub same_floor_preference: u8,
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
    pub start_snapped: u8,
    pub goal_snapped: u8,
    pub used_surface_graph: u8,
    pub used_rust_graph: u8,
    pub _pad: [u8; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsSliceOutput {
    pub ptr: *mut u8,
    pub len: u64,
    pub cap: u64,
    pub origin: LtMlsPoint,
    pub resolution: f64,
    pub rows: i32,
    pub cols: i32,
    pub status: u32,
    pub _pad: u32,
}

impl Default for LtMlsSliceOutput {
    fn default() -> Self {
        Self {
            ptr: std::ptr::null_mut(),
            len: 0,
            cap: 0,
            origin: LtMlsPoint::default(),
            resolution: 0.0,
            rows: 0,
            cols: 0,
            status: LT_MLS_SLICE_NOT_READY,
            _pad: 0,
        }
    }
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

pub(crate) fn body_vertical_extent(cfg: &LtMlsPlannerConfig, resolution: f64) -> (f64, f64) {
    if cfg.support_height_m <= 0.0 {
        let above = if cfg.body_clearance_below_m > 0.0 || cfg.body_clearance_above_m > 0.0 {
            resolution.max(cfg.body_clearance_below_m + cfg.body_clearance_above_m)
        } else {
            0.6
        };
        return (0.0, above);
    }
    let explicit_body = cfg.body_clearance_below_m > 0.0 || cfg.body_clearance_above_m > 0.0;
    (
        if explicit_body {
            cfg.body_clearance_below_m.max(0.0)
        } else {
            resolution
        },
        if explicit_body {
            cfg.body_clearance_above_m.max(0.0)
        } else {
            resolution
        },
    )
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

#[inline]
pub(crate) fn world_to_grid(p: LtMlsPoint, resolution: f64) -> SurfaceCell {
    SurfaceCell::new(
        (p.x / resolution).floor() as i32,
        (p.y / resolution).floor() as i32,
        (p.z / resolution).floor() as i32,
    )
}

#[inline]
pub(crate) fn grid_to_world(cell: SurfaceCell, resolution: f64) -> LtMlsPoint {
    LtMlsPoint {
        x: (cell.x as f64 + 0.5) * resolution,
        y: (cell.y as f64 + 0.5) * resolution,
        z: (cell.z as f64 + 0.5) * resolution,
    }
}

pub(crate) fn is_inside_metric_bounds(
    bounds: LtMlsMetricRegion,
    cell: SurfaceCell,
    resolution: f64,
) -> bool {
    let p = grid_to_world(cell, resolution);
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

pub(crate) fn derive_surface_and_graph_config(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
) -> Result<(LtMlsConfig, LtMlsGraphConfig), i32> {
    derive_surface_and_graph_config_inner(cfg, resolution, false).map(|(s, g, _)| (s, g))
}

pub(crate) fn derive_pcd_surface_and_graph_config(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
) -> Result<(LtMlsConfig, LtMlsGraphConfig, f32), i32> {
    derive_surface_and_graph_config_inner(cfg, resolution, true)
}

fn derive_surface_and_graph_config_inner(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    has_metric_z: bool,
) -> Result<(LtMlsConfig, LtMlsGraphConfig, f32), i32> {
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
    let graph = LtMlsGraphConfig {
        node_spacing_cells: stride,
        max_link_cells: height_stride.max(step_cells),
        wall_clearance_cells,
        wall_buffer_cells: cfg.obstacle_clearance_radius_cells.max(1),
        wall_buffer_weight: cfg.obstacle_clearance_weight.max(0.0) as f32,
        step_penalty_weight: cfg.floor_change_penalty.max(0.0) as f32,
        max_slope: cfg.max_slope.max(0.0) as f32,
        max_step_cells: step_cells,
        horizontal_hop_cells: height_stride,
    };
    Ok((surface, graph, step_limit_m))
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
        let max_z = ((bounds.max.z / resolution - 0.5).floor() + 1.0) * resolution + bh;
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
    let surface = state.query_surface.get();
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
    if !is_inside_metric_bounds(bounds, world_to_grid(point, resolution), resolution) {
        return false;
    }
    if cfg.ground_support == 0 {
        return true;
    }
    query_column_surface(state, cfg, point, resolution).is_some()
}

pub(crate) fn is_step_within_limits(
    cfg: &LtMlsPlannerConfig,
    dx: f64,
    dy: f64,
    dz: f64,
) -> bool {
    let rise = dz.abs();
    let horizontal = dx.hypot(dy);
    if cfg.max_step_height > 0.0 && rise > cfg.max_step_height + METRIC_EPS {
        return false;
    }
    if rise <= METRIC_EPS {
        return true;
    }
    if horizontal <= METRIC_EPS {
        return false;
    }
    cfg.max_slope <= 0.0 || rise <= cfg.max_slope * horizontal + METRIC_EPS
}

pub(crate) fn metric_connection_within_limits(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    from: LtMlsPoint,
    to: LtMlsPoint,
) -> bool {
    let (dx, dy, dz) = (to.x - from.x, to.y - from.y, to.z - from.z);
    if is_step_within_limits(cfg, dx, dy, dz) {
        return true;
    }
    if cfg.ground_support == 0
        || dx.hypot(dy) <= METRIC_EPS
        || (cfg.max_step_height > 0.0 && dz.abs() > cfg.max_step_height + METRIC_EPS)
    {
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

pub(crate) fn no_go_intersects(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    regions: &[LtMlsMetricRegion],
    from: LtMlsPoint,
    to: LtMlsPoint,
    radius: f64,
) -> bool {
    if regions.is_empty() || !resolution.is_finite() || resolution <= 0.0 {
        return false;
    }
    let (below, above) = body_vertical_extent(cfg, resolution);
    regions
        .iter()
        .any(|&reg| route_check::no_go(reg, from, to, radius, below, above))
}

pub(crate) fn is_external_preblocked_at(
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    regions: &[LtMlsExternalBlockedRegion],
    point: LtMlsPoint,
) -> bool {
    if regions.is_empty() || !resolution.is_finite() || resolution <= 0.0 {
        return false;
    }
    let (below, above) = body_vertical_extent(cfg, resolution);
    let reach = cfg.robot_radius;
    for reg in regions {
        if !reg.center.finite()
            || !reg.radius_xy_m.is_finite()
            || !reg.min_z.is_finite()
            || !reg.max_z.is_finite()
            || reg.radius_xy_m <= 0.0
            || reg.min_z > reg.max_z
        {
            continue;
        }
        if point.z + above < reg.min_z || point.z - below > reg.max_z {
            continue;
        }
        let limit = reg.radius_xy_m + reach;
        if (point.x - reg.center.x).abs() <= limit && (point.y - reg.center.y).abs() <= limit {
            return true;
        }
    }
    false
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
    plan_route_with_cost(
        state,
        cfg,
        resolution,
        bounds,
        start,
        goal,
        no_go_regions,
        ext_regions,
        None,
        cancel,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn plan_route_with_cost(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    start: LtMlsPose,
    goal: LtMlsPose,
    no_go_regions: &[LtMlsMetricRegion],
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
    meta.start_raw_outside_bounds = u8::from(
        !bounds.is_some_and(|b| {
            is_inside_metric_bounds(b, world_to_grid(start.point, resolution), resolution)
        }),
    );
    meta.goal_raw_outside_bounds = u8::from(
        !bounds.is_some_and(|b| {
            is_inside_metric_bounds(b, world_to_grid(goal.point, resolution), resolution)
        }),
    );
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
        max_snap_cells: cfg.snap_search_radius_cells,
        max_iterations: cfg.max_iterations.max(1),
        smooth: 1,
    };

    let body_pad = if cfg.body_offset_m.is_finite() && cfg.body_offset_m > 0.0 {
        cfg.body_offset_m
    } else {
        0.0
    };
    let mut blocked_regions = Vec::with_capacity(no_go_regions.len() + ext_regions.len());
    // Expand only no-go zones by `body_offset_m` so global planning matches `verify.rs` and
    // `ScanGrid::no_go_pose` (`robot_radius + body_offset_m`) without narrowing physical doorways
    // or axial live blockages (`ext_regions`).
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
                        meta.endpoint_failure = LT_MLS_ENDPOINT_FAIL_START_SNAP;
                    }
                    if no_goal {
                        meta.failure_stage = LT_MLS_QUERY_GOAL_ATTACH;
                        meta.endpoint_failure = LT_MLS_ENDPOINT_FAIL_GOAL_SNAP;
                    }
                    if (no_start || meta.failure_stage == LT_MLS_QUERY_START_ATTACH)
                        && meta.start_raw_outside_bounds == 0
                    {
                        meta.endpoint_failure = LT_MLS_ENDPOINT_FAIL_START_SNAP;
                        let no_go_reach = cfg.robot_radius + body_pad;
                        if no_go_intersects(
                            cfg,
                            resolution,
                            no_go_regions,
                            start.point,
                            start.point,
                            no_go_reach,
                        ) || is_external_preblocked_at(cfg, resolution, ext_regions, start.point)
                        {
                            meta.start_failure = LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY;
                        }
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

fn clamp_range(lo: f64, hi: f64, r: f64, origin_cell: i32, count: i32) -> (i32, i32) {
    if !lo.is_finite() || !hi.is_finite() || lo > hi || count <= 0 {
        return (1, 0);
    }
    let c0 = (lo / r).floor() - 1.0 - f64::from(origin_cell);
    let c1 = (hi / r).ceil() + 1.0 - f64::from(origin_cell);
    let max_idx = f64::from(count - 1);
    if c1 < 0.0 || c0 > max_idx {
        return (1, 0);
    }
    (
        (c0.max(0.0) as i32).max(0),
        (c1.min(max_idx) as i32).min(count - 1),
    )
}

#[allow(clippy::too_many_arguments)]
pub fn project_planning_slice(
    state: &PlannerState,
    cfg: &LtMlsPlannerConfig,
    resolution: f64,
    bounds: Option<LtMlsMetricRegion>,
    reference_z: f64,
    max_cells: u64,
    no_go_regions: &[LtMlsMetricRegion],
    ext_regions: &[LtMlsExternalBlockedRegion],
    mut cancel: impl FnMut() -> bool,
) -> Result<(Vec<u8>, LtMlsPoint, i32, i32, u32), i32> {
    let Some(bounds) = bounds else {
        return Ok((Vec::new(), LtMlsPoint::default(), 0, 0, LT_MLS_SLICE_NOT_READY));
    };
    if !reference_z.is_finite() || !resolution.is_finite() || resolution <= 0.0 {
        return Ok((Vec::new(), LtMlsPoint::default(), 0, 0, LT_MLS_SLICE_NOT_READY));
    }
    let r = resolution;
    let min_x = (bounds.min.x / r + 1e-9).floor() as i32;
    let min_y = (bounds.min.y / r + 1e-9).floor() as i32;
    let ref_z_cell = (reference_z / r).floor() as i32;
    let max_x = (bounds.max.x / r - 1e-9).ceil() as i32 - 1;
    let max_y = (bounds.max.y / r - 1e-9).ceil() as i32 - 1;
    let cols_i64 = i64::from(max_x) - i64::from(min_x) + 1;
    let rows_i64 = i64::from(max_y) - i64::from(min_y) + 1;
    if cols_i64 <= 0
        || rows_i64 <= 0
        || cols_i64 as u64 > max_cells
        || rows_i64 as u64 > max_cells / (cols_i64 as u64)
        || cols_i64 > i64::from(i32::MAX)
        || rows_i64 > i64::from(i32::MAX)
    {
        return Ok((Vec::new(), LtMlsPoint::default(), 0, 0, LT_MLS_SLICE_GRID_LIMIT));
    }
    let rows = rows_i64 as i32;
    let cols = cols_i64 as i32;
    let first = grid_to_world(SurfaceCell::new(min_x, min_y, ref_z_cell), r);
    let origin = LtMlsPoint {
        x: first.x - r * 0.5,
        y: first.y - r * 0.5,
        z: first.z,
    };

    let (below, above) = body_vertical_extent(cfg, r);
    let low_z = ((reference_z - below) / r + 1e-9).floor() as i32;
    let high_z = ((reference_z + above) / r + 1e-9).floor() as i32;
    let reach = cfg.robot_radius + cfg.body_offset_m;
    let expected_ground = if cfg.support_height_m > 0.0 {
        reference_z - cfg.support_height_m
    } else {
        reference_z
    };
    let support_tol = cfg
        .support_height_tolerance_m
        .max(cfg.max_step_height)
        .max(r);

    let slice_cfg = LtMlsSliceConfig {
        min_x,
        min_y,
        ref_z_cell,
        low_z,
        high_z,
        rows,
        cols,
        resolution: r,
        robot_radius: cfg.robot_radius,
        expected_ground,
        support_tolerance: support_tol,
        ground_support: u8::from(cfg.ground_support != 0),
        body_collision: u8::from(cfg.body_collision != 0),
    };
    let total = (rows as usize)
        .checked_mul(cols as usize)
        .ok_or(-3)?;
    let mut cells = vec![0u8; total];
    let rc = project_slice_cells(state, slice_cfg, &mut cancel, &mut cells)?;
    if rc == 3 {
        return Ok((Vec::new(), origin, 0, 0, LT_MLS_SLICE_CANCELLED));
    }

    let cols_usize = cols as usize;
    for reg in no_go_regions {
        if reference_z + above < reg.min.z || reference_z - below > reg.max.z {
            continue;
        }
        let (col0, col1) = clamp_range(reg.min.x - reach, reg.max.x + reach, r, min_x, cols);
        let (row0, row1) = clamp_range(reg.min.y - reach, reg.max.y + reach, r, min_y, rows);
        if col0 > col1 || row0 > row1 {
            continue;
        }
        for row in row0..=row1 {
            if cancel() {
                return Ok((Vec::new(), origin, 0, 0, LT_MLS_SLICE_CANCELLED));
            }
            let cy = (f64::from(min_y + row) + 0.5) * r;
            let row_off = row as usize * cols_usize;
            for col in col0..=col1 {
                let idx = row_off + col as usize;
                if cells[idx] == 2 {
                    continue;
                }
                let cx = (f64::from(min_x + col) + 0.5) * r;
                let pt = LtMlsPoint {
                    x: cx,
                    y: cy,
                    z: reference_z,
                };
                if route_check::no_go(*reg, pt, pt, reach, below, above) {
                    cells[idx] = 2;
                }
            }
        }
    }

    for reg in ext_regions {
        if !reg.center.finite()
            || !reg.radius_xy_m.is_finite()
            || !reg.min_z.is_finite()
            || !reg.max_z.is_finite()
            || reg.radius_xy_m <= 0.0
            || reg.min_z > reg.max_z
            || reference_z + above < reg.min_z
            || reference_z - below > reg.max_z
        {
            continue;
        }
        let limit = reg.radius_xy_m + reach;
        let (col0, col1) = clamp_range(
            reg.center.x - limit,
            reg.center.x + limit,
            r,
            min_x,
            cols,
        );
        let (row0, row1) = clamp_range(
            reg.center.y - limit,
            reg.center.y + limit,
            r,
            min_y,
            rows,
        );
        if col0 > col1 || row0 > row1 {
            continue;
        }
        for row in row0..=row1 {
            if cancel() {
                return Ok((Vec::new(), origin, 0, 0, LT_MLS_SLICE_CANCELLED));
            }
            let cy = (f64::from(min_y + row) + 0.5) * r;
            let row_off = row as usize * cols_usize;
            for col in col0..=col1 {
                let idx = row_off + col as usize;
                if cells[idx] == 2 {
                    continue;
                }
                let cx = (f64::from(min_x + col) + 0.5) * r;
                if (cx - reg.center.x).abs() <= limit && (cy - reg.center.y).abs() <= limit {
                    cells[idx] = 2;
                }
            }
        }
    }

    if cancel() {
        return Ok((Vec::new(), origin, 0, 0, LT_MLS_SLICE_CANCELLED));
    }
    Ok((cells, origin, rows, cols, LT_MLS_SLICE_OK))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GraphConfig, SurfaceConfig};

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
            preblocked_costmap_weight: 0.0,
            floor_change_penalty: 0.0,
            max_step_height: 0.45,
            max_slope: 0.0,
            same_floor_z_tolerance: 0.25,
            obstacle_clearance_weight: 0.0,
            max_iterations: 20_000,
            snap_search_radius_cells: 4,
            support_depth_cells: 1,
            support_patch_radius_cells: 0,
            support_patch_min_samples: 0,
            preblocked_costmap_radius_cells: 0,
            obstacle_clearance_radius_cells: 0,
            _reserved: 0,
            body_collision: 0,
            ground_support: 1,
            direct_support_only: 1,
            enable_preblocked_costmap: 0,
            lowest_traversable_only: 0,
            same_floor_preference: 1,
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
    }

    #[test]
    fn planner_slice_rasterizes_nogo_and_external_regions() {
        let mut occupied = Vec::new();
        for x in -5..=5 {
            for y in -5..=5 {
                occupied.push(SurfaceCell::new(x, y, -1));
            }
        }
        let cfg = default_planner_cfg();
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig { clearance_cells: 2, ..SurfaceConfig::default() },
            GraphConfig::default(),
        );
        let bounds = compute_metric_bounds(&state, &cfg, 0.20).unwrap();
        let nogo = [LtMlsMetricRegion {
            min: LtMlsPoint { x: -0.1, y: -0.1, z: 0.0 },
            max: LtMlsPoint { x: 0.1, y: 0.1, z: 1.0 },
        }];
        let ext = [LtMlsExternalBlockedRegion {
            center: LtMlsPoint { x: 0.7, y: 0.7, z: 0.35 },
            radius_xy_m: 0.15,
            min_z: 0.0,
            max_z: 1.0,
        }];
        let (cells, _, rows, cols, status) = project_planning_slice(
            &state,
            &cfg,
            0.20,
            Some(bounds),
            0.35,
            10_000,
            &nogo,
            &ext,
            || false,
        )
        .unwrap();
        assert_eq!(status, LT_MLS_SLICE_OK);
        assert_eq!(rows, 11);
        assert_eq!(cols, 11);
        // Center cell (x=0, y=0 -> row=5, col=5) is blocked by no-go.
        assert_eq!(cells[5 * 11 + 5], 2);
        // External region cell (x=3 -> 0.7, y=3 -> 0.7 => row=8, col=8) is blocked.
        assert_eq!(cells[8 * 11 + 8], 2);
        // Far corner (x=-4, y=-4 => row=1, col=1) stays walkable.
        assert_eq!(cells[1 * 11 + 1], 1);
    }
}
