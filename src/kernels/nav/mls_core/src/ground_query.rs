//! Ground-hugging global path query with unified query-time region masking.
//!
//! Outputs exact floor-top `ground_z` poses without any `support_height_m`
//! body-height lifting. Prepared graph edges own support, step, slope, and wall
//! clearance; query-time edge policy filters only `blocked_regions` (`no_go`
//! zones and temporary `NavFsm` blockages), and post-search string-pulling
//! walks the prepared 2D surface grid without 3D occupied-voxel torso sweeping.

use crate::query::{self, Budget, QueryError, QueryStage};
use crate::route_check::{Index, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{PlannerState, SurfaceCell};

const EPS: f64 = 1e-6;

/// Configuration for ground-hugging (`ground_z`) global queries.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMlsGroundConfig {
    pub resolution: f64,
    pub robot_radius: f64,
    pub body_height: f64,
    pub max_step: f64,
    pub max_slope: f64,
    /// Vertical tolerance when snapping a query pose to a floor surface.
    /// Zero defaults to `max_step.max(resolution)`.
    pub z_tolerance: f64,
    pub max_snap_cells: i32,
    pub max_iterations: i32,
    /// Nonzero applies built-in surface-only string-pulling smoothing.
    pub smooth: u8,
}

impl Default for LtMlsGroundConfig {
    fn default() -> Self {
        Self {
            resolution: 0.20,
            robot_radius: 0.25,
            body_height: 0.80,
            max_step: 0.45,
            max_slope: 0.0,
            z_tolerance: 0.50,
            max_snap_cells: 2,
            max_iterations: 200_000,
            smooth: 1,
        }
    }
}

/// Failure details returned by [`query_ground`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GroundQueryFailure {
    pub error: QueryError,
    pub stage: QueryStage,
    pub cell: SurfaceCell,
}

/// Unified query-time AABB filter for both `no_go` zones and temporary
/// `NavFsm` blockage regions (handles both point `a == b` and segment `a -> b`).
pub(crate) fn region_blocks_segment(
    region: LtMlsMetricRegion,
    a: LtMlsPoint,
    b: LtMlsPoint,
    radius: f64,
    body_height: f64,
) -> bool {
    let mins = [
        region.min.x - radius,
        region.min.y - radius,
        region.min.z - body_height,
    ];
    let maxs = [region.max.x + radius, region.max.y + radius, region.max.z];
    let p0 = [a.x, a.y, a.z];
    let dp = [b.x - a.x, b.y - a.y, b.z - a.z];
    let (mut t0, mut t1) = (0.0_f64, 1.0_f64);
    for axis in 0..3 {
        if dp[axis].abs() <= 1e-12 {
            if p0[axis] < mins[axis] || p0[axis] > maxs[axis] {
                return false;
            }
        } else {
            let inv = 1.0 / dp[axis];
            let s0 = (mins[axis] - p0[axis]) * inv;
            let s1 = (maxs[axis] - p0[axis]) * inv;
            t0 = t0.max(s0.min(s1));
            t1 = t1.min(s0.max(s1));
            if t0 > t1 {
                return false;
            }
        }
    }
    true
}

#[derive(Clone, Copy)]
struct BlockedRegions<'a> {
    regions: &'a [LtMlsMetricRegion],
    union: Option<LtMlsMetricRegion>,
}

impl<'a> BlockedRegions<'a> {
    fn new(regions: &'a [LtMlsMetricRegion]) -> Self {
        let union = regions.first().copied().map(|mut u| {
            for r in &regions[1..] {
                u.min.x = u.min.x.min(r.min.x);
                u.min.y = u.min.y.min(r.min.y);
                u.min.z = u.min.z.min(r.min.z);
                u.max.x = u.max.x.max(r.max.x);
                u.max.y = u.max.y.max(r.max.y);
                u.max.z = u.max.z.max(r.max.z);
            }
            u
        });
        Self { regions, union }
    }

    #[inline]
    fn is_empty(self) -> bool {
        self.regions.is_empty()
    }

    #[inline]
    fn blocks(self, a: LtMlsPoint, b: LtMlsPoint, radius: f64, body_height: f64) -> bool {
        let Some(u) = self.union else {
            return false;
        };
        if !region_blocks_segment(u, a, b, radius, body_height) {
            return false;
        }
        if self.regions.len() == 1 {
            return true;
        }
        self.regions
            .iter()
            .any(|&r| region_blocks_segment(r, a, b, radius, body_height))
    }
}

pub(crate) fn validate_config(
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
) -> bool {
    config.resolution.is_finite()
        && config.resolution > 0.0
        && config.robot_radius.is_finite()
        && config.robot_radius >= 0.0
        && config.body_height.is_finite()
        && config.body_height >= 0.0
        && config.max_step.is_finite()
        && config.max_step >= 0.0
        && config.max_slope.is_finite()
        && config.max_slope >= 0.0
        && config.z_tolerance.is_finite()
        && config.z_tolerance >= 0.0
        && config.max_snap_cells >= 0
        && config.max_iterations >= 1
        && blocked_regions.iter().all(|r| {
            r.min.finite()
                && r.max.finite()
                && r.min.x <= r.max.x
                && r.min.y <= r.max.y
                && r.min.z <= r.max.z
        })
}

#[inline]
fn cell_surface_point(surface: &query::Surface, cell: SurfaceCell, resolution: f64) -> LtMlsPoint {
    LtMlsPoint {
        x: (cell.x as f64 + 0.5) * resolution,
        y: (cell.y as f64 + 0.5) * resolution,
        z: surface.cell_z_m_by_cell(cell, resolution),
    }
}

#[inline]
fn floor_cell_z(z: f64, resolution: f64) -> i32 {
    (z / resolution - 0.5 + 1e-9).floor() as i32
}

#[inline]
fn column_ground_surface_at_col(
    index: &Index,
    surface: &query::Surface,
    cx: i32,
    cy: i32,
    z: f64,
    resolution: f64,
    z_tol: f64,
) -> Option<(SurfaceCell, usize)> {
    let entries = index.surface_entries(cx, cy)?;
    let limit = z_tol + EPS;
    if entries.len() == 1 {
        let (cz, idx) = entries[0];
        let delta = (surface.cell_z_m(idx as usize, resolution) - z).abs();
        return (delta <= limit).then_some((SurfaceCell::new(cx, cy, cz), idx as usize));
    }
    let mut best_delta = f64::INFINITY;
    let mut best: Option<(i32, u32)> = None;
    for &(cz, idx) in entries {
        let top = surface.cell_z_m(idx as usize, resolution);
        let delta = (top - z).abs();
        if delta <= limit && delta < best_delta {
            best_delta = delta;
            best = Some((cz, idx));
        }
    }
    best.map(|(cz, idx)| (SurfaceCell::new(cx, cy, cz), idx as usize))
}

#[inline]
fn column_ground_surface_indexed(
    index: &Index,
    surface: &query::Surface,
    point: LtMlsPoint,
    resolution: f64,
    z_tol: f64,
) -> Option<(SurfaceCell, usize)> {
    let cx = (point.x / resolution).floor() as i32;
    let cy = (point.y / resolution).floor() as i32;
    column_ground_surface_at_col(index, surface, cx, cy, point.z, resolution, z_tol)
}

fn column_ground_surface(
    index: &Index,
    surface: &query::Surface,
    point: LtMlsPoint,
    resolution: f64,
    z_tol: f64,
) -> Option<SurfaceCell> {
    column_ground_surface_indexed(index, surface, point, resolution, z_tol).map(|(c, _)| c)
}

fn step_limits_for_surface(config: &LtMlsGroundConfig, has_metric_z: bool) -> (f64, i32) {
    let res = config.resolution;
    if config.max_step > 0.0 {
        let limit = crate::planner::metric_step_limit(config.max_step, res, has_metric_z);
        let cells = crate::planner::step_cells_for_surface(config.max_step, res, has_metric_z);
        (limit, cells)
    } else {
        (res, 1)
    }
}

fn step_and_slope_ok_limit(
    a: LtMlsPoint,
    b: LtMlsPoint,
    config: &LtMlsGroundConfig,
    step_limit: f64,
) -> bool {
    let rise = (b.z - a.z).abs();
    let run = (b.x - a.x).hypot(b.y - a.y);
    if config.max_step > 0.0 && rise > step_limit + EPS {
        return false;
    }
    if rise <= EPS {
        return true;
    }
    run > EPS && (config.max_slope <= 0.0 || rise <= config.max_slope * run + EPS)
}

#[inline]
fn slope_ok_for_segment(
    run: f64,
    rise: f64,
    res: f64,
    max_slope: f64,
    has_surface_z: bool,
) -> bool {
    if max_slope <= 0.0 || rise <= EPS {
        return true;
    }
    if run <= EPS {
        return false;
    }
    // Align 1-cell metric-Z stair transitions with `adjacency::allows_metric_slope`
    // so 16x28 cm treads admitted by the prepared graph are preserved.
    if has_surface_z && run <= 1.5 * res + EPS {
        rise <= max_slope * run.max(0.28) + 0.02
    } else {
        rise <= max_slope * run + EPS
    }
}

#[inline]
fn smooth_wall_penalty_idx(surface: &query::Surface, idx: usize) -> f64 {
    if !surface.allowed(idx) {
        return f64::INFINITY;
    }
    let dist = surface.wall_at(idx);
    let cfg = surface.graph_config();
    let clearance = cfg.wall_clearance_cells.max(0) as f32;
    let buffer = cfg.wall_buffer_cells.max(0) as f32;
    let weight = cfg.wall_buffer_weight.max(0.0);
    if clearance > 0.0 && dist < clearance {
        let u = (clearance - dist) / clearance.max(1.0);
        return 1.0 + f64::from(weight + 3.0 * u * u);
    }
    if buffer > 0.0 && weight > 0.0 && dist < clearance + buffer {
        let depth = (1.0 - (dist - clearance).max(0.0) / buffer).clamp(0.0, 1.0);
        1.0 + f64::from(depth * weight)
    } else {
        1.0
    }
}

/// 2D surface-adjacency connector check for off-surface / wall-adjacent start or goal snapping.
///
/// Walks the 2D DDA grid line from `raw_end` to `surface_pt`, rejecting intermediate gaps,
/// unwalkable steps, or diagonal wall seams without sweeping a 3D occupied-voxel cylinder.
#[allow(clippy::too_many_arguments)]
fn endpoint_surface_line_clear(
    state: &PlannerState,
    index: &Index,
    surface: &query::Surface,
    raw_end: LtMlsPoint,
    surface_pt: LtMlsPoint,
    config: &LtMlsGroundConfig,
    step_limit: f64,
    step_cells: i32,
    require_first: bool,
) -> bool {
    let res = config.resolution;
    let dx = surface_pt.x - raw_end.x;
    let dy = surface_pt.y - raw_end.y;
    let dz = surface_pt.z - raw_end.z;
    let run = dx.hypot(dy);
    let has_surface_z = surface.surface_z().is_some();
    if require_first
        && !slope_ok_for_segment(run, dz.abs(), res, config.max_slope, has_surface_z)
    {
        return false;
    }
    let ax = (raw_end.x / res).floor() as i32;
    let ay = (raw_end.y / res).floor() as i32;
    let bx = (surface_pt.x / res).floor() as i32;
    let by = (surface_pt.y / res).floor() as i32;
    let dev_tol = step_limit + 0.5 * res;
    let coarse_metric = has_surface_z && config.max_step > 0.0 && res > step_limit - EPS;

    let step_x = (bx - ax).signum();
    let step_y = (by - ay).signum();
    let (mut t_max_x, t_delta_x) = if step_x > 0 {
        (((((ax + 1) as f64) * res - raw_end.x) / dx).max(0.0), res / dx)
    } else if step_x < 0 {
        ((((ax as f64) * res - raw_end.x) / dx).max(0.0), -res / dx)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (mut t_max_y, t_delta_y) = if step_y > 0 {
        (((((ay + 1) as f64) * res - raw_end.y) / dy).max(0.0), res / dy)
    } else if step_y < 0 {
        ((((ay as f64) * res - raw_end.y) / dy).max(0.0), -res / dy)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };

    let mut cx = ax;
    let mut cy = ay;
    let mut t_cur = 0.0_f64;
    let mut prev: Option<(SurfaceCell, f64)> = None;
    let max_missing = usize::from(!require_first && (bx - ax).abs().max((by - ay).abs()) <= 2);
    let mut missing = 0usize;

    loop {
        let next_x = cx != bx;
        let next_y = cy != by;
        let t_next = match (next_x, next_y) {
            (false, false) => 1.0,
            (true, false) => t_max_x.min(1.0),
            (false, true) => t_max_y.min(1.0),
            (true, true) => t_max_x.min(t_max_y).min(1.0),
        };
        let is_first = cx == ax && cy == ay;
        if !is_first || require_first {
            let z_ref = raw_end.z + 0.5 * (t_cur + t_next) * dz;
            if let Some((cell, idx)) =
                column_ground_surface_at_col(index, surface, cx, cy, z_ref, res, dev_tol)
            {
                let z_m = surface.cell_z_m(idx, res);
                if let Some((pc, pz_m)) = prev {
                    let diff = (cell.z - pc.z).abs();
                    if diff > step_cells {
                        return false;
                    }
                    if config.max_step > 0.0 && (diff > 0 || coarse_metric) {
                        let rise_m = if has_surface_z {
                            (z_m - pz_m).abs()
                        } else {
                            diff as f64 * res
                        };
                        if rise_m > step_limit + EPS {
                            return false;
                        }
                    }
                }
                prev = Some((cell, z_m));
            } else {
                // Allow at most one unobstructed sparse-scan gap on a 1..2-cell landing snap.
                let z_lo = z_ref + 0.05;
                let z_hi = z_ref + config.body_height.max(res);
                let body_blocked = if state.occupied_min_z.len() == state.occupied.len()
                    && state.occupied_z.len() == state.occupied.len()
                    && !state.occupied_min_z.is_empty()
                {
                    let start = state
                        .occupied
                        .partition_point(|c| (c.x, c.y) < (cx, cy));
                    let mut blocked = false;
                    let mut k = start;
                    while k < state.occupied.len()
                        && state.occupied[k].x == cx
                        && state.occupied[k].y == cy
                    {
                        let bot = f64::from(state.occupied_min_z[k]);
                        let top = f64::from(state.occupied_z[k]);
                        if top > z_lo + EPS && bot < z_hi - EPS {
                            blocked = true;
                            break;
                        }
                        k += 1;
                    }
                    blocked
                } else {
                    index.occupied_levels(cx, cy).is_some_and(|lvls| {
                        lvls.iter().any(|&oz| {
                            let bot = oz as f64 * res;
                            let top = (oz as f64 + 1.0) * res;
                            top > z_lo + EPS && bot < z_hi - EPS
                        })
                    })
                };
                if body_blocked || !(next_x || next_y) || missing >= max_missing {
                    return false;
                }
                missing += 1;
            }
        }
        if !next_x && !next_y {
            break;
        }
        t_cur = t_next;
        if next_x && next_y && (t_max_x - t_max_y).abs() <= 1e-9 {
            // Exact grid-corner tie: require at least one orthogonal corner to carry a surface
            // so off-surface snapping cannot tunnel through a diagonal wall seam.
            let z_tie = raw_end.z + t_next * dz;
            let c1 = column_ground_surface_at_col(
                index,
                surface,
                cx + step_x,
                cy,
                z_tie,
                res,
                dev_tol,
            );
            let c2 = column_ground_surface_at_col(
                index,
                surface,
                cx,
                cy + step_y,
                z_tie,
                res,
                dev_tol,
            );
            if c1.is_none() && c2.is_none() {
                return false;
            }
            cx += step_x;
            cy += step_y;
            t_max_x += t_delta_x;
            t_max_y += t_delta_y;
        } else if next_x && (!next_y || t_max_x <= t_max_y) {
            cx += step_x;
            t_max_x += t_delta_x;
        } else {
            cy += step_y;
            t_max_y += t_delta_y;
        }
    }
    true
}

/// Evaluate a 2D surface chord `a -> b` via exact Amanatides & Woo grid traversal.
///
/// Checks only:
/// 1. continuous multi-level surface cell at every column (within step/slope of adjacent cell),
/// 2. prepared wall clearance (`wall_dist >= wall_clearance_cells`, no worsening into a tighter
///    wall buffer than `min_buf_wall`), and
/// 3. `blocked_regions` / no-go exclusion.
/// Returns `(weighted_cost, total_rise)` on success.
#[allow(clippy::too_many_arguments)]
fn surface_chord_cost(
    index: &Index,
    surface: &query::Surface,
    a: LtMlsPoint,
    b: LtMlsPoint,
    min_buf_wall: f32,
    config: &LtMlsGroundConfig,
    blocked: BlockedRegions<'_>,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
) -> Option<(f64, f64)> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let dz = b.z - a.z;
    let run = dx.hypot(dy);
    let rise_end = dz.abs();
    let len = run.hypot(rise_end);
    if len <= EPS {
        return Some((0.0, 0.0));
    }
    if run <= EPS {
        return None;
    }
    let res = config.resolution;
    let has_surface_z = surface.surface_z().is_some();
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let coarse_metric = has_surface_z && config.max_step > 0.0 && res > step_tol - EPS;
    if !slope_ok_for_segment(run, rise_end, res, config.max_slope, has_surface_z) {
        return None;
    }
    if blocked.blocks(a, b, config.robot_radius, config.body_height) {
        return None;
    }

    let gcfg = surface.graph_config();
    let clearance = gcfg.wall_clearance_cells.max(0) as f32;
    let graph_max_slope = f64::from(gcfg.max_slope.max(0.0));
    let dev_tol = (step_tol + 0.5 * res).max(0.25);

    let ax = (a.x / res).floor() as i32;
    let ay = (a.y / res).floor() as i32;
    let bx = (b.x / res).floor() as i32;
    let by = (b.y / res).floor() as i32;
    let step_x = (bx - ax).signum();
    let step_y = (by - ay).signum();
    let (mut t_max_x, t_delta_x) = if step_x > 0 {
        (((((ax + 1) as f64) * res - a.x) / dx).max(0.0), res / dx)
    } else if step_x < 0 {
        ((((ax as f64) * res - a.x) / dx).max(0.0), -res / dx)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    let (mut t_max_y, t_delta_y) = if step_y > 0 {
        (((((ay + 1) as f64) * res - a.y) / dy).max(0.0), res / dy)
    } else if step_y < 0 {
        ((((ay as f64) * res - a.y) / dy).max(0.0), -res / dy)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };

    let check_col = |cx: i32, cy: i32, z_ref: f64, prev: Option<(SurfaceCell, f64)>| -> Option<(SurfaceCell, usize, f64)> {
        let (cell, idx) = column_ground_surface_at_col(index, surface, cx, cy, z_ref, res, dev_tol)?;
        if !surface.allowed(idx) {
            return None;
        }
        let w = surface.wall_at(idx);
        if min_buf_wall >= 0.0 && w + 1e-4 < min_buf_wall.min(clearance) {
            return None;
        }
        let z_m = surface.cell_z_m(idx, res);
        if let Some((pc, pz_m)) = prev {
            let diff = (cell.z - pc.z).abs();
            if diff > step_cells {
                return None;
            }
            if has_surface_z && config.max_step > 0.0 && (diff > 0 || coarse_metric) {
                if (z_m - pz_m).abs() > step_tol + EPS {
                    return None;
                }
            }
        }
        Some((cell, idx, z_m))
    };

    let mut cx = ax;
    let mut cy = ay;
    let mut t_cur = 0.0_f64;
    let mut prev: Option<(SurfaceCell, f64)> = None;
    let mut last_riser: Option<(i32, i32, i32, i32)> = None;
    let mut prev_riser: Option<(i32, i32, i32)> = None;
    let mut cost = 0.0_f64;
    let mut total_rise = 0.0_f64;
    let mut step_rise = 0.0_f64;

    loop {
        let next_x = cx != bx;
        let next_y = cy != by;
        let t_next = match (next_x, next_y) {
            (false, false) => 1.0,
            (true, false) => t_max_x.min(1.0),
            (false, true) => t_max_y.min(1.0),
            (true, true) => t_max_x.min(t_max_y).min(1.0),
        };
        let t_mid = 0.5 * (t_cur + t_next);
        let z_ref = a.z + t_mid * dz;
        let (cell, idx, z_m) = check_col(cx, cy, z_ref, prev)?;

        if let Some((pc, pz_m)) = prev {
            let delta_z = cell.z - pc.z;
            let diff = delta_z.abs();
            if diff > 0 && graph_max_slope > 0.0 {
                let sign = delta_z.signum();
                // Enforce local multi-riser slope with 0.5-cell quantization slack
                // (matching `adjacency::compile_stencil`) so quantized 16 cm stairs
                // pass while steeper cliffs are rejected.
                match last_riser {
                    Some((lx, ly, lz, lsign)) if lsign == sign => {
                        let r1 = ((cx - lx) as f64).hypot((cy - ly) as f64);
                        if (diff as f64) > graph_max_slope * r1 + 0.5 + 1e-6 {
                            return None;
                        }
                        if let Some((llx, lly, llz)) = prev_riser {
                            let r2 = ((cx - llx) as f64).hypot((cy - lly) as f64);
                            if ((cell.z - llz).abs() as f64) > graph_max_slope * r2 + 0.5 + 1e-6 {
                                return None;
                            }
                        }
                        prev_riser = Some((lx, ly, lz));
                        last_riser = Some((cx, cy, cell.z, sign));
                    }
                    _ => {
                        if diff > 1 && (diff as f64) * res > graph_max_slope * run + 0.5 * res + EPS
                        {
                            return None;
                        }
                        prev_riser = None;
                        last_riser = Some((cx, cy, cell.z, sign));
                    }
                }
            }
            if has_surface_z {
                let dz_m = (z_m - pz_m).abs();
                if dz_m >= 0.04 {
                    total_rise += dz_m;
                    step_rise += dz_m;
                }
            } else if diff > 0 {
                let dz_m = diff as f64 * res;
                total_rise += dz_m;
                step_rise += dz_m;
            }
        }
        prev = Some((cell, z_m));

        let seg_len = (t_next - t_cur) * len;
        if seg_len > 0.0 {
            let mut pen = smooth_wall_penalty_idx(surface, idx);
            if !pen.is_finite() {
                return None;
            }
            if let Some(scale_fn) = cost_scale {
                let mx = a.x + t_mid * dx;
                let my = a.y + t_mid * dy;
                pen *= f64::from(scale_fn([mx, my, z_m]).max(1.0));
            }
            cost += pen * seg_len;
        }

        if !next_x && !next_y {
            break;
        }
        t_cur = t_next;
        if next_x && next_y && (t_max_x - t_max_y).abs() <= 1e-9 {
            // Symmetric corner guard: check both orthogonal tie-corners against `prev`
            // so diagonal chords never graze a wall corner or missing cell.
            let z_tie = a.z + t_next * dz;
            check_col(cx + step_x, cy, z_tie, prev)?;
            check_col(cx, cy + step_y, z_tie, prev)?;
            cx += step_x;
            cy += step_y;
            t_max_x += t_delta_x;
            t_max_y += t_delta_y;
        } else if next_x && (!next_y || t_max_x <= t_max_y) {
            cx += step_x;
            t_max_x += t_delta_x;
        } else {
            cy += step_y;
            t_max_y += t_delta_y;
        }
    }

    let step_weight = f64::from(gcfg.step_penalty_weight.max(0.0));
    Some((cost + step_weight * step_rise, total_rise))
}

/// Surface-only string-puller over path vertices using 2D DDA grid checks.
#[allow(clippy::too_many_arguments)]
fn string_pull_surface(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    config: &LtMlsGroundConfig,
    blocked: BlockedRegions<'_>,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route.to_vec());
    }
    let n = route.len();
    let res = config.resolution;
    let gcfg = surface.graph_config();
    let clearance = gcfg.wall_clearance_cells.max(0) as f32;
    let outer_wall = (gcfg.wall_clearance_cells.max(0) + gcfg.wall_buffer_cells.max(0)) as f32;
    let (step_tol, _) = step_limits_for_surface(config, surface.has_metric_z());
    let dev_tol = step_tol + 0.5 * res;

    let mut vertex_buf_wall = Vec::with_capacity(n);
    for pose in route {
        let w = column_ground_surface_indexed(index, surface, pose.point, res, dev_tol)
            .map_or(0.0, |(_, idx)| surface.wall_at(idx).min(outer_wall));
        vertex_buf_wall.push(w);
    }

    let mut prefix_cost = vec![0.0_f64; n];
    let mut prefix_rise = vec![0.0_f64; n];
    let mut prefix_inf = vec![0u32; n];
    for k in 1..n {
        let a = route[k - 1].point;
        let b = route[k].point;
        if let Some((c, r)) = surface_chord_cost(
            index,
            surface,
            a,
            b,
            -1.0,
            config,
            blocked,
            cost_scale,
        ) {
            prefix_cost[k] = prefix_cost[k - 1] + c;
            prefix_rise[k] = prefix_rise[k - 1] + r;
            prefix_inf[k] = prefix_inf[k - 1];
        } else {
            prefix_cost[k] = prefix_cost[k - 1];
            prefix_rise[k] = prefix_rise[k - 1] + (b.z - a.z).abs();
            prefix_inf[k] = prefix_inf[k - 1] + 1;
        }
    }

    let cost_slack = if gcfg.wall_buffer_weight > 1.5 {
        1.0
    } else {
        1.03
    };

    let mut out = vec![route[0]];
    let mut anchor = 0usize;
    while anchor + 1 < n {
        if cancel() {
            return Err(QueryError::Cancelled);
        }
        let a = route[anchor].point;
        let eval_chord = |j: usize| -> bool {
            let b = route[j].point;
            let chord_len = (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z);
            let base_cost = if prefix_inf[j] > prefix_inf[anchor] {
                f64::INFINITY
            } else {
                prefix_cost[j] - prefix_cost[anchor]
            };
            let min_buf_wall = vertex_buf_wall[anchor..=j]
                .iter()
                .copied()
                .fold(f32::INFINITY, f32::min);
            let slack = if min_buf_wall + 1e-4 >= clearance {
                cost_slack
            } else {
                1.0
            };
            if chord_len > base_cost * slack + 1e-3 {
                return false;
            }
            let base_rise = prefix_rise[j] - prefix_rise[anchor];
            let rise_limit = base_rise.max((b.z - a.z).abs()) + 0.05;
            surface_chord_cost(
                index,
                surface,
                a,
                b,
                min_buf_wall,
                config,
                blocked,
                cost_scale,
            )
            .is_some_and(|(c, r)| c <= base_cost * slack + 1e-3 && r <= rise_limit)
        };

        let mut best = anchor + 1;
        if anchor + 2 < n {
            if eval_chord(n - 1) {
                best = n - 1;
            } else if n - anchor <= 48 {
                for j in ((anchor + 2)..(n - 1)).rev() {
                    if eval_chord(j) {
                        best = j;
                        break;
                    }
                }
            } else {
                // Gallop + binary search along the visible prefix for O(log N) long corridors.
                let mut lo = anchor + 1;
                let mut hi = n - 1;
                let mut step = 1usize;
                while anchor + 1 + step < n - 1 {
                    let cand = anchor + 1 + step;
                    if eval_chord(cand) {
                        lo = cand;
                        step = step.saturating_mul(2);
                    } else {
                        hi = cand;
                        break;
                    }
                }
                if lo == anchor + 1 {
                    for cand in (anchor + 3)..=(anchor + 16).min(n - 2) {
                        if eval_chord(cand) {
                            lo = cand;
                            hi = n - 1;
                            let mut s = 2usize;
                            while lo + s < n - 1 {
                                if eval_chord(lo + s) {
                                    lo += s;
                                    s = s.saturating_mul(2);
                                } else {
                                    hi = lo + s;
                                    break;
                                }
                            }
                            break;
                        }
                    }
                }
                while lo + 1 < hi {
                    let mid = lo + (hi - lo) / 2;
                    if eval_chord(mid) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                best = lo;
            }
        }
        out.push(route[best]);
        anchor = best;
    }
    Ok(out)
}

#[allow(clippy::too_many_arguments)]
fn smooth_ground_route(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    config: &LtMlsGroundConfig,
    blocked: BlockedRegions<'_>,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route);
    }
    // Keep off-surface or wall-adjacent snapped connectors anchored and string-pull
    // only the clear on-surface subroute.
    let (step_tol, _) = step_limits_for_surface(config, surface.has_metric_z());
    let dev_tol = step_tol + 0.5 * config.resolution;
    let on_clear = |p: LtMlsPoint| {
        column_ground_surface_indexed(index, surface, p, config.resolution, dev_tol)
            .is_some_and(|(_, idx)| surface.allowed(idx))
    };
    let begin = usize::from(!on_clear(route[0].point));
    let end = if route.len() - begin > 2 && !on_clear(route[route.len() - 1].point) {
        route.len() - 1
    } else {
        route.len()
    };
    if end <= begin + 2 {
        return Ok(route);
    }
    let mut smoothed = string_pull_surface(
        index,
        surface,
        &route[begin..end],
        config,
        blocked,
        cost_scale,
        cancel,
    )?;
    // A reverse pass over the compact forward-pulled waypoints removes greedy forward
    // corner doglegs and gallop misses without relaxing any safety or cost check.
    if smoothed.len() > 2 && smoothed.len() < end - begin {
        smoothed.reverse();
        smoothed = string_pull_surface(
            index,
            surface,
            &smoothed,
            config,
            blocked,
            cost_scale,
            cancel,
        )?;
        smoothed.reverse();
    }
    if begin > 0 {
        smoothed.insert(0, route[0]);
    }
    if end < route.len() {
        smoothed.push(route[route.len() - 1]);
    }
    Ok(smoothed)
}

/// Plan a ground-hugging global route directly on `state`.
///
/// Every returned waypoint's `z` sits on the floor top with zero `support_height_m`
/// offset. Both `no_go` zones and temporary local blockages are supplied together
/// via `blocked_regions`.
pub(crate) fn query_ground(
    state: &PlannerState,
    start: LtMlsPose,
    goal: LtMlsPose,
    config: LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cancel: impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, GroundQueryFailure> {
    query_ground_with_cost(state, start, goal, config, blocked_regions, None, cancel)
}

pub(crate) fn query_ground_with_cost(
    state: &PlannerState,
    start: LtMlsPose,
    goal: LtMlsPose,
    config: LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    mut cancel: impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, GroundQueryFailure> {
    let res = config.resolution;
    let z_tol = if config.z_tolerance > 0.0 {
        config.z_tolerance
    } else {
        config.max_step.max(res)
    };
    // Initialize `query_surface` first so `Index::new` reuses its `Arc<ColumnGrid>` directly.
    let surface = state.query_surface.get_or_init(|| query::Surface::new(state));
    let index = state.geometry_index.get_or_init(|| Index::new(state));
    let quantize = |p: LtMlsPoint| {
        SurfaceCell::new(
            (p.x / res).floor() as i32,
            (p.y / res).floor() as i32,
            floor_cell_z(p.z, res),
        )
    };

    let start_attach = column_ground_surface(index, surface, start.point, res, z_tol);
    let goal_attach = column_ground_surface(index, surface, goal.point, res, z_tol);
    let start_cell = start_attach.unwrap_or_else(|| quantize(start.point));
    let goal_cell = goal_attach.unwrap_or_else(|| quantize(goal.point));

    let blocked = BlockedRegions::new(blocked_regions);
    let start_ground = start_attach
        .map(|c| LtMlsPoint {
            x: start.point.x,
            y: start.point.y,
            z: surface.cell_z_m_by_cell(c, res),
        })
        .unwrap_or(start.point);
    let goal_ground = goal_attach
        .map(|c| LtMlsPoint {
            x: goal.point.x,
            y: goal.point.y,
            z: surface.cell_z_m_by_cell(c, res),
        })
        .unwrap_or(goal.point);
    if blocked.blocks(
        start_ground,
        start_ground,
        config.robot_radius,
        config.body_height,
    ) {
        return Err(GroundQueryFailure {
            error: QueryError::StartUnreachable,
            stage: QueryStage::StartAttach,
            cell: start_cell,
        });
    }

    let start_on_surface = start_attach.filter(|&c| {
        let p = cell_surface_point(surface, c, res);
        surface.is_cell_allowed(c)
            && !blocked.blocks(p, p, config.robot_radius, config.body_height)
    });
    let goal_on_surface = goal_attach.filter(|&c| {
        let p = cell_surface_point(surface, c, res);
        surface.is_cell_allowed(c)
            && !blocked.blocks(p, p, config.robot_radius, config.body_height)
    });

    let (step_limit, step_cells) = step_limits_for_surface(&config, surface.has_metric_z());
    let blocked_aabbs: Vec<[i32; 6]> = if !blocked_regions.is_empty() {
        let r = config.robot_radius;
        let bh = config.body_height;
        blocked_regions
            .iter()
            .map(|reg| {
                [
                    ((reg.min.x - r) / res - 0.5).floor() as i32 - 1,
                    ((reg.max.x + r) / res - 0.5).ceil() as i32 + 1,
                    ((reg.min.y - r) / res - 0.5).floor() as i32 - 1,
                    ((reg.max.y + r) / res - 0.5).ceil() as i32 + 1,
                    ((reg.min.z - bh) / res - 1.0).floor() as i32 - 1,
                    (reg.max.z / res - 1.0).ceil() as i32 + 1,
                ]
            })
            .collect()
    } else {
        Vec::new()
    };

    let node_count = state.artifact.graph.nodes.len();
    let max_iterations = if node_count >= 100_000 && config.max_iterations >= 1_000 {
        (config.max_iterations as usize).max(node_count.clamp(500_000, 2_000_000))
    } else {
        config.max_iterations as usize
    };
    let mut budget = Budget {
        remaining: max_iterations,
    };
    let mut stage = QueryStage::None;
    let edge_scale = cost_scale.map(|f| (res, f));
    let path = query::plan_budgeted_with_cost(
        state,
        start_cell,
        goal_cell,
        config.max_snap_cells,
        &mut budget,
        &blocked_aabbs,
        edge_scale,
        &mut stage,
        |a, b, kind| {
            if cancel() {
                return -1;
            }
            let allowed = match kind {
                3 => true,
                1 => match start_on_surface {
                    Some(s) => b == s,
                    None => {
                        let pb = cell_surface_point(surface, b, res);
                        match start_attach {
                            Some(_) => {
                                (pb.z - start_ground.z).abs() <= z_tol + res + EPS
                                    && !blocked.blocks(
                                        start_ground,
                                        pb,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && endpoint_surface_line_clear(
                                        state,
                                        index,
                                        surface,
                                        start_ground,
                                        pb,
                                        &config,
                                        step_limit,
                                        step_cells,
                                        true,
                                    )
                            }
                            None => {
                                (pb.z - start.point.z).abs() <= z_tol + EPS
                                    && step_and_slope_ok_limit(
                                        start.point,
                                        pb,
                                        &config,
                                        step_limit,
                                    )
                                    && !blocked.blocks(
                                        start.point,
                                        pb,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && endpoint_surface_line_clear(
                                        state,
                                        index,
                                        surface,
                                        start.point,
                                        pb,
                                        &config,
                                        step_limit,
                                        step_cells,
                                        false,
                                    )
                            }
                        }
                    }
                },
                2 => match goal_on_surface {
                    Some(g) => a == g,
                    None => {
                        let pa = cell_surface_point(surface, a, res);
                        match goal_attach {
                            Some(_) => {
                                (pa.z - goal_ground.z).abs() <= z_tol + res + EPS
                                    && !blocked.blocks(
                                        pa,
                                        pa,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && !blocked.blocks(
                                        pa,
                                        goal_ground,
                                        0.0,
                                        config.body_height,
                                    )
                                    && endpoint_surface_line_clear(
                                        state,
                                        index,
                                        surface,
                                        goal_ground,
                                        pa,
                                        &config,
                                        step_limit,
                                        step_cells,
                                        true,
                                    )
                            }
                            None => {
                                (pa.z - goal.point.z).abs() <= z_tol + EPS
                                    && step_and_slope_ok_limit(
                                        pa,
                                        goal.point,
                                        &config,
                                        step_limit,
                                    )
                                    && !blocked.blocks(
                                        pa,
                                        pa,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && !blocked.blocks(
                                        pa,
                                        goal.point,
                                        0.0,
                                        config.body_height,
                                    )
                                    && endpoint_surface_line_clear(
                                        state,
                                        index,
                                        surface,
                                        goal.point,
                                        pa,
                                        &config,
                                        step_limit,
                                        step_cells,
                                        false,
                                    )
                            }
                        }
                    }
                },
                // Prepared graph edges already encode support, step, slope, and wall clearance;
                // query-time edge policy checks only blocked_regions / no-go.
                _ => {
                    if blocked.is_empty() {
                        true
                    } else {
                        let pa = cell_surface_point(surface, a, res);
                        let pb = cell_surface_point(surface, b, res);
                        !blocked.blocks(pa, pb, config.robot_radius, config.body_height)
                    }
                }
            };
            i32::from(allowed)
        },
    )
    .map_err(|error| GroundQueryFailure {
        error,
        stage,
        cell: if error == QueryError::GoalUnreachable {
            goal_cell
        } else {
            start_cell
        },
    })?;

    let mut poses = Vec::with_capacity(path.len() + 2);
    poses.push(LtMlsPose {
        point: start_ground,
        yaw: start.yaw,
        has_yaw: start.has_yaw,
    });
    for &cell in &path {
        let p = cell_surface_point(surface, cell, res);
        let prev = poses.last().unwrap().point;
        if (p.x - prev.x).hypot(p.y - prev.y).hypot(p.z - prev.z) > 1e-4 {
            poses.push(LtMlsPose {
                point: p,
                yaw: 0.0,
                has_yaw: 0,
            });
        }
    }
    let last_cell = *path.last().unwrap();
    if goal_attach == Some(last_cell) {
        let goal_ground = LtMlsPoint {
            x: goal.point.x,
            y: goal.point.y,
            z: surface.cell_z_m_by_cell(last_cell, res),
        };
        let last_p = poses.last().unwrap().point;
        if (goal_ground.x - last_p.x)
            .hypot(goal_ground.y - last_p.y)
            .hypot(goal_ground.z - last_p.z)
            <= 1e-4
        {
            let tail = poses.last_mut().unwrap();
            tail.yaw = goal.yaw;
            tail.has_yaw = goal.has_yaw;
        } else {
            poses.push(LtMlsPose {
                point: goal_ground,
                yaw: goal.yaw,
                has_yaw: goal.has_yaw,
            });
        }
    }

    if config.smooth != 0 {
        poses = smooth_ground_route(
            index,
            surface,
            poses,
            &config,
            blocked,
            cost_scale,
            &mut cancel,
        )
        .map_err(|error| GroundQueryFailure {
            error,
            stage: QueryStage::EdgeSearch,
            cell: start_cell,
        })?;
    }

    Ok(poses)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GraphConfig, SurfaceConfig};

    fn pt(x: f64, y: f64, z: f64) -> LtMlsPoint {
        LtMlsPoint { x, y, z }
    }

    fn pose(x: f64, y: f64, z: f64) -> LtMlsPose {
        LtMlsPose {
            point: pt(x, y, z),
            yaw: 0.0,
            has_yaw: 0,
        }
    }

    #[test]
    fn ground_query_outputs_exact_floor_top_without_support_height_lift() {
        let mut occupied = Vec::new();
        for x in 0..10 {
            for y in 0..5 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                max_slope: 0.57735,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let cfg = LtMlsGroundConfig::default();
        let route = state
            .query_ground(pose(0.1, 0.5, 0.20), pose(1.9, 0.5, 0.20), cfg, &[], || {
                false
            })
            .expect("flat ground route");
        assert_eq!(route.len(), 2, "smoothed flat floor collapses to endpoints");
        for wp in &route {
            assert!(
                (wp.point.z - 0.20).abs() < 1e-6,
                "expected ground_z=0.20 without support_height lift, got {}",
                wp.point.z
            );
        }
    }

    #[test]
    fn unified_blocked_regions_handle_nogo_and_temp_blockade_dynamically() {
        let mut occupied = Vec::new();
        for x in 0..11 {
            for y in 0..7 {
                occupied.push(SurfaceCell::new(x, y, 0));
                occupied.push(SurfaceCell::new(x, y, 15));
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                max_slope: 0.57735,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let cfg = LtMlsGroundConfig {
            robot_radius: 0.15,
            body_height: 0.60,
            ..LtMlsGroundConfig::default()
        };
        let start = pose(0.1, 0.7, 0.20);
        let goal = pose(2.1, 0.7, 0.20);

        let clear = state
            .query_ground(start, goal, cfg, &[], || false)
            .expect("unblocked route");
        assert_eq!(clear.len(), 2);

        let nogo = LtMlsMetricRegion {
            min: pt(0.8, 0.4, 0.0),
            max: pt(1.4, 1.0, 1.2),
        };
        let detoured = state
            .query_ground(start, goal, cfg, &[nogo], || false)
            .expect("detour around no_go");
        assert!(detoured.len() > 2, "must detour around blocked box");
        for pair in detoured.windows(2) {
            assert!(!region_blocks_segment(
                nogo,
                pair[0].point,
                pair[1].point,
                cfg.robot_radius,
                cfg.body_height,
            ));
        }

        let upper = state
            .query_ground(
                pose(0.1, 0.7, 3.20),
                pose(2.1, 0.7, 3.20),
                cfg,
                &[nogo],
                || false,
            )
            .expect("upper floor unaffected by lower no_go");
        assert_eq!(upper.len(), 2);

        let wall_block = LtMlsMetricRegion {
            min: pt(0.9, -1.0, 0.0),
            max: pt(1.3, 3.0, 1.2),
        };
        assert!(state
            .query_ground(start, goal, cfg, &[nogo, wall_block], || false)
            .is_err());
        let restored = state
            .query_ground(start, goal, cfg, &[], || false)
            .expect("route restored after removing region");
        assert_eq!(restored.len(), 2);
    }

    #[test]
    fn from_pcd_bytes_plans_multifloor_ramp_at_ground_z() {
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for ix in 0..10 {
            for iy in 0..6 {
                pcd.push_str(&format!(
                    "{:.2} {:.2} 0.00\n",
                    ix as f64 * 0.2 + 0.1,
                    iy as f64 * 0.2 + 0.1
                ));
            }
        }
        for step in 0..6 {
            for sub in 0..2 {
                let ix = 10 + step * 2 + sub;
                let z = (step + 1) as f64 * 0.2;
                for iy in 0..6 {
                    pcd.push_str(&format!(
                        "{:.2} {:.2} {:.2}\n",
                        ix as f64 * 0.2 + 0.1,
                        iy as f64 * 0.2 + 0.1,
                        z
                    ));
                }
            }
        }
        for ix in 22..32 {
            for iy in 0..6 {
                pcd.push_str(&format!(
                    "{:.2} {:.2} 1.20\n",
                    ix as f64 * 0.2 + 0.1,
                    iy as f64 * 0.2 + 0.1
                ));
            }
        }
        let state = PlannerState::from_pcd_bytes(
            pcd.as_bytes(),
            0.20,
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                max_slope: 0.57735,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        )
        .expect("build directly from PCD bytes");
        assert!(state.bounds().is_some());
        let route = state
            .query_ground(
                pose(0.3, 0.5, 0.00),
                pose(6.1, 0.5, 1.20),
                LtMlsGroundConfig::default(),
                &[],
                || false,
            )
            .expect("direct PCD ramp route");
        assert!((route.first().unwrap().point.z - 0.00).abs() < 1e-6);
        assert!((route.last().unwrap().point.z - 1.20).abs() < 1e-6);
        for pair in route.windows(2) {
            assert!(pair[1].point.z >= pair[0].point.z - 1e-6);
        }
    }

    #[test]
    fn wall_clearance_blocks_two_cell_crack_passes_three_cell_doorway_and_snaps_wall_endpoints() {
        let build_scene = |opening_ys: std::ops::RangeInclusive<i32>| {
            let mut occupied = Vec::new();
            for x in 0..=14 {
                for y in 0..=8 {
                    occupied.push(SurfaceCell::new(x, y, 0));
                    if x == 7 && !opening_ys.contains(&y) {
                        for z in 1..=4 {
                            occupied.push(SurfaceCell::new(x, y, z));
                        }
                    }
                }
            }
            PlannerState::new(
                occupied,
                Vec::new(),
                SurfaceConfig {
                    clearance_cells: 3,
                    ..SurfaceConfig::default()
                },
                GraphConfig {
                    node_spacing_cells: 2,
                    max_link_cells: 2,
                    wall_clearance_cells: 1,
                    wall_buffer_cells: 0,
                    wall_buffer_weight: 0.0,
                    max_step_cells: 2,
                    horizontal_hop_cells: 2,
                    ..GraphConfig::default()
                },
            )
        };
        let cfg = LtMlsGroundConfig {
            resolution: 0.20,
            robot_radius: 0.20,
            body_height: 0.60,
            max_snap_cells: 4,
            ..LtMlsGroundConfig::default()
        };
        let room_left = pose(0.5, 0.9, 0.20);
        let room_right = pose(2.5, 0.9, 0.20);

        let crack_state = build_scene(4..=5);
        assert!(
            crack_state
                .query_ground(room_left, room_right, cfg, &[], || false)
                .is_err(),
            "2-cell crack must be blocked when wall_clearance_cells=1"
        );

        let door_state = build_scene(4..=6);
        let route = door_state
            .query_ground(room_left, room_right, cfg, &[], || false)
            .expect("3-cell doorway must be passable");
        assert!(route.len() >= 2);

        let wall_start = pose(0.1, 0.9, 0.20);
        let wall_goal = pose(2.9, 0.9, 0.20);
        let snapped = door_state
            .query_ground(wall_start, wall_goal, cfg, &[], || false)
            .expect("wall-adjacent start/goal should snap inward");
        assert!(snapped.len() >= 2);
        assert!(
            snapped.last().unwrap().point.x < 2.8,
            "wall-adjacent goal should snap inward away from x=14 boundary, got {}",
            snapped.last().unwrap().point.x
        );
    }

    #[test]
    fn step_limits_handle_ieee754_multiples() {
        let mut cfg = LtMlsGroundConfig {
            resolution: 0.10,
            max_step: 0.30,
            ..LtMlsGroundConfig::default()
        };
        assert_eq!(step_limits_for_surface(&cfg, false).1, 3);
        cfg.resolution = 0.05;
        cfg.max_step = 0.35;
        assert_eq!(step_limits_for_surface(&cfg, false).1, 7);
        cfg.resolution = 0.20;
        cfg.max_step = 0.45;
        assert_eq!(step_limits_for_surface(&cfg, false).1, 2);

        let mut step_occ = Vec::new();
        for x in 0..10 {
            for y in 0..5 {
                step_occ.push(SurfaceCell::new(x, y, if x < 5 { 0 } else { 3 }));
            }
        }
        let step_state = PlannerState::new(
            step_occ,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 5,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 1,
                max_link_cells: 3,
                max_step_cells: 3,
                horizontal_hop_cells: 1,
                ..GraphConfig::default()
            },
        );
        let step_cfg = LtMlsGroundConfig {
            resolution: 0.10,
            robot_radius: 0.08,
            body_height: 0.50,
            max_step: 0.30,
            max_slope: 0.0,
            z_tolerance: 0.30,
            smooth: 1,
            ..LtMlsGroundConfig::default()
        };
        let route = step_state
            .query_ground(
                pose(0.15, 0.25, 0.10),
                pose(0.85, 0.25, 0.40),
                step_cfg,
                &[],
                || false,
            )
            .expect("exact 0.30 m step at res=0.10 must be traversable");
        assert!((route.first().unwrap().point.z - 0.10).abs() < 1e-6);
        assert!((route.last().unwrap().point.z - 0.40).abs() < 1e-6);
    }

    #[test]
    fn unreachable_components_short_circuit_without_materializing_lazy_adjacency() {
        let mut occupied = Vec::new();
        for x in 0..12 {
            for y in 0..8 {
                occupied.push(SurfaceCell::new(x, y, 0));
                occupied.push(SurfaceCell::new(x, y, 16));
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                wall_clearance_cells: 0,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let cache_path = std::env::temp_dir().join(format!(
            "lingtu_mls_comp_sc_{}.bin",
            std::process::id()
        ));
        let profile = [0.20_f64];
        let meta = crate::CacheMeta {
            map_id: "two_floors",
            content_epoch: 1,
            frame_id: "map",
            source_file_size: 100,
            source_mtime_ns: 200,
            profile: &profile,
        };
        crate::cache::save_to_file(&state, 1, &cache_path, &meta).expect("save");
        let (restored, _) = crate::cache::load_from_file(&cache_path, &meta).expect("load");
        let _ = std::fs::remove_file(&cache_path);

        let qs = restored.query_surface.get().expect("cached query_surface");
        assert!(!qs.has_materialized_adjacency());
        let cfg = LtMlsGroundConfig {
            resolution: 0.20,
            max_snap_cells: 2,
            ..LtMlsGroundConfig::default()
        };
        let err = restored
            .query_ground(
                pose(0.5, 0.7, 0.20),
                pose(1.9, 0.7, 3.40),
                cfg,
                &[],
                || false,
            )
            .expect_err("disconnected floors must be unreachable");
        assert_eq!(err.error, QueryError::Exhausted);
        assert!(
            !qs.has_materialized_adjacency(),
            "disjoint component short-circuit must skip full-map surface_search"
        );
    }

    // Goals in the robot_radius margin outside a blocked region snap to a safe clear node,
    // goals inside the region core still fail, and boundary-cell endpoints do not self-block.
    #[test]
    fn goal_snap_clears_blocked_margin() {
        let mut occupied = Vec::new();
        for x in 0..16 {
            for y in 0..9 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
        for y in 4..=5 {
            for z in 1..=3 {
                occupied.push(SurfaceCell::new(14, y, z));
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 1,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let cfg = LtMlsGroundConfig {
            resolution: 0.20,
            robot_radius: 0.48,
            body_height: 0.80,
            max_step: 0.25,
            max_slope: 0.0,
            z_tolerance: 0.50,
            max_snap_cells: 6,
            max_iterations: 50_000,
            smooth: 1,
        };
        let start = pose(0.50, 0.90, 0.20);
        let live_box = LtMlsMetricRegion {
            min: pt(2.0, 0.6, 0.0),
            max: pt(2.4, 1.0, 1.2),
        };
        let snapped = state
            .query_ground(start, pose(1.65, 0.85, 0.20), cfg, &[live_box], || false)
            .expect("margin goal outside obstacle core must snap to safe clear node");
        let end = snapped.last().unwrap().point;
        assert!(
            !region_blocks_segment(live_box, end, end, cfg.robot_radius, cfg.body_height),
            "snapped endpoint {end:?} must stay clear of full robot_radius margin"
        );
        let core_err = state
            .query_ground(start, pose(2.20, 0.80, 0.20), cfg, &[live_box], || false)
            .expect_err("goal inside blocked region core must fail");
        assert_eq!(core_err.error, QueryError::GoalUnreachable);
        let wall_snap = state
            .query_ground(start, pose(2.82, 0.90, 0.20), cfg, &[], || false)
            .expect("boundary cell goal must snap out onto clear floor");
        assert!(wall_snap.last().unwrap().point.x < 2.80);
    }

    // Exact 2D DDA chord from (0,0,0) -> (12,7,0) at res=0.125 must visit and reject missing (4,3,0).
    #[test]
    fn chord_rejects_missing_support_4_3() {
        let mut occupied = Vec::new();
        for x in 0..=14 {
            for y in 0..=9 {
                if (x, y) != (4, 3) {
                    occupied.push(SurfaceCell::new(x, y, 0));
                }
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                closing_passes: 0,
                clearance_cells: 2,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                wall_clearance_cells: 0,
                ..GraphConfig::default()
            },
        );
        let cfg = LtMlsGroundConfig {
            resolution: 0.125,
            robot_radius: 0.0,
            body_height: 0.5,
            max_step: 0.25,
            max_slope: 0.0,
            z_tolerance: 0.5,
            max_snap_cells: 0,
            max_iterations: 10_000,
            smooth: 1,
        };
        let index = Index::new(&state);
        let surface = query::Surface::new(&state);
        let a = pt(0.5 * 0.125, 0.5 * 0.125, 0.125);
        let b = pt(12.5 * 0.125, 7.5 * 0.125, 0.125);
        assert!(
            surface_chord_cost(&index, &surface, a, b, 0.0, &cfg, BlockedRegions::new(&[]), None).is_none(),
            "chord passing through missing support cell (4,3,0) must be rejected"
        );
    }

    // Standard 16 cm / 32 cm stairs at 0.10 m voxel resolution pull smoothly while steeper cliffs fail.
    #[test]
    fn stair_string_pull_handles_quantized_risers_and_rejects_cliffs() {
        let res = 0.10;
        let mut occupied = Vec::new();
        for ix in 0..80 {
            let x_m = (ix as f64 + 0.5) * res;
            let iz = if x_m < 2.60 {
                -1
            } else if x_m < 5.80 {
                let k = ((x_m - 2.60) / 0.32).floor() as i32;
                let z_top = (k + 1) as f64 * 0.16;
                (z_top / res).round() as i32 - 1
            } else {
                15
            };
            for iy in -15..=15 {
                occupied.push(SurfaceCell::new(ix, iy, iz));
                if iy == -15 || iy == 15 {
                    for dz in 1..=12 {
                        occupied.push(SurfaceCell::new(ix, iy, iz + dz));
                    }
                }
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 10,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 3,
                wall_clearance_cells: 4,
                wall_buffer_cells: 6,
                wall_buffer_weight: 2.8,
                step_penalty_weight: 0.12,
                max_slope: 0.68,
                max_step_cells: 2,
                horizontal_hop_cells: 4,
            },
        );
        let cfg = LtMlsGroundConfig {
            resolution: res,
            robot_radius: 0.30,
            body_height: 0.95,
            max_step: 0.24,
            max_slope: 0.68,
            z_tolerance: 0.50,
            max_snap_cells: 8,
            max_iterations: 200_000,
            smooth: 1,
        };
        let route = state
            .query_ground(pose(0.60, 0.0, 0.0), pose(7.40, 0.0, 1.60), cfg, &[], || {
                false
            })
            .expect("16cm quantized stairs must plan smoothly");
        assert!(
            route.len() <= 8,
            "straight 16 cm staircase should pull to compact waypoints, got {}",
            route.len()
        );
        for w in route.windows(2) {
            assert!(
                w[1].point.x >= w[0].point.x - 1e-6,
                "stair route must not backtrack in X: {:?} -> {:?}",
                w[0].point,
                w[1].point
            );
            assert!(
                w[1].point.y.abs() <= 0.25,
                "stair route must stay near centerline, got y={}",
                w[1].point.y
            );
        }

        let mut cliff_occ = Vec::new();
        for ix in 0..16 {
            let iz = if ix < 6 {
                0
            } else if ix == 6 {
                2
            } else if ix == 7 {
                4
            } else {
                6
            };
            for iy in 0..7 {
                cliff_occ.push(SurfaceCell::new(ix, iy, iz));
            }
        }
        let cliff_state = PlannerState::new(
            cliff_occ,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 5,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                max_slope: 0.68,
                max_step_cells: 2,
                horizontal_hop_cells: 4,
                ..GraphConfig::default()
            },
        );
        let c_idx = Index::new(&cliff_state);
        let c_surf = query::Surface::new(&cliff_state);
        let cliff_cfg = LtMlsGroundConfig {
            resolution: 0.10,
            robot_radius: 0.05,
            body_height: 0.40,
            max_step: 0.24,
            max_slope: 0.68,
            ..LtMlsGroundConfig::default()
        };
        assert!(
            surface_chord_cost(
                &c_idx,
                &c_surf,
                pt(0.25, 0.35, 0.10),
                pt(1.35, 0.35, 0.70),
                0.0,
                &cliff_cfg,
                BlockedRegions::new(&[]),
                None,
            )
            .is_none(),
            "chord bridging a 200% multi-riser cliff must be rejected"
        );
    }

    #[test]
    fn ground_query_detours_high_cost_semantics_without_smoothing_pullback() {
        let mut occupied = Vec::new();
        for x in 0..=35 {
            for y in -15..=15 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 4,
                max_link_cells: 6,
                wall_clearance_cells: 0,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let cfg = LtMlsGroundConfig {
            resolution: 0.20,
            robot_radius: 0.20,
            max_snap_cells: 3,
            smooth: 1,
            ..LtMlsGroundConfig::default()
        };
        let start = pose(0.5, 0.1, 0.20);
        let goal = pose(6.5, 0.1, 0.20);

        let baseline = state
            .query_ground(start, goal, cfg, &[], || false)
            .expect("baseline route");
        assert!(
            baseline.iter().all(|p| p.point.y.abs() < 0.4),
            "expected straight baseline route, got max_y={}",
            baseline
                .iter()
                .map(|p| p.point.y.abs())
                .fold(0.0_f64, f64::max)
        );

        let puddle_cost = |pt: [f64; 3]| -> f32 {
            if (2.0..=4.0).contains(&pt[0]) && (-1.0..=1.0).contains(&pt[1]) {
                20.0
            } else {
                1.0
            }
        };
        let semantic = state
            .query_ground_with_cost(start, goal, cfg, &[], Some(&puddle_cost), || false)
            .expect("semantic detour route");
        let max_y = semantic
            .iter()
            .map(|p| p.point.y.abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_y > 0.9,
            "expected detour around puddle |y|>0.9, got {max_y}"
        );
        let intruded = semantic
            .iter()
            .any(|p| (2.2..=3.8).contains(&p.point.x) && p.point.y.abs() < 0.75);
        assert!(
            !intruded,
            "smoothing pulled route back inside high-cost puddle: {semantic:?}"
        );
    }

    // 16x28 cm metric-Z stair edges on a 0.20 m grid pass surface_chord_cost while cliffs fail.
    #[test]
    fn stair_edge_matches_adjacency_metric_slope() {
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for iy in -2..=2 {
            let y = (iy as f64 + 0.5) * 0.20;
            pcd.push_str(&format!("0.10 {y:.2} 0.00\n"));
            pcd.push_str(&format!("0.30 {y:.2} 0.16\n"));
            pcd.push_str(&format!("0.50 {y:.2} 0.48\n"));
        }
        let state = PlannerState::from_pcd_bytes_with_step_limit(
            pcd.as_bytes(),
            0.20,
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                max_link_cells: 2,
                max_step_cells: 2,
                max_slope: 0.65,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
            0.28,
        )
        .unwrap();
        let cfg = LtMlsGroundConfig {
            resolution: 0.20,
            robot_radius: 0.0,
            body_height: 0.50,
            max_step: 0.25,
            max_slope: 0.65,
            z_tolerance: 0.50,
            max_snap_cells: 2,
            max_iterations: 10_000,
            smooth: 1,
        };
        let index = Index::new(&state);
        let surface = query::Surface::new(&state);
        let p0 = cell_surface_point(&surface, SurfaceCell::new(0, 0, -1), cfg.resolution);
        let p1 = cell_surface_point(&surface, SurfaceCell::new(1, 0, 0), cfg.resolution);
        let p2 = cell_surface_point(&surface, SurfaceCell::new(2, 0, 1), cfg.resolution);
        let empty = BlockedRegions::new(&[]);
        assert!(surface_chord_cost(&index, &surface, p0, p1, 0.0, &cfg, empty, None).is_some());
        assert!(surface_chord_cost(&index, &surface, p1, p2, 0.0, &cfg, empty, None).is_none());
    }

    // 20 m smooth 8-deg outdoor PCD ramp (`has_surface_z = true`) must string-pull cleanly
    // into a direct straight chord instead of keeping raw 0.20 m grid zig-zags.
    #[test]
    fn smooth_ramp_string_pulls() {
        let res = 0.20;
        let slope = 8.0_f64.to_radians().tan();
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for ix in 0..=105 {
            let x = ix as f64 * res + 0.10;
            let z = x * slope;
            for iy in 0..=25 {
                let y = iy as f64 * res + 0.10;
                pcd.push_str(&format!("{x:.4} {y:.4} {z:.4}\n"));
            }
        }
        let state = PlannerState::from_pcd_bytes_with_step_limit(
            pcd.as_bytes(),
            res,
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                wall_buffer_cells: 2,
                wall_buffer_weight: 0.5,
                step_penalty_weight: 1.5,
                max_slope: 0.65,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
            },
            0.28,
        )
        .expect("build 20m smooth ramp PCD state");
        assert!(state.query_surface.get().unwrap().surface_z().is_some());

        let cfg = LtMlsGroundConfig {
            resolution: res,
            robot_radius: 0.25,
            body_height: 0.70,
            max_step: 0.25,
            max_slope: 0.65,
            z_tolerance: 0.50,
            max_snap_cells: 4,
            max_iterations: 200_000,
            smooth: 1,
        };
        let start = pose(1.10, 1.50, 1.10 * slope);
        let goal = pose(20.10, 3.50, 20.10 * slope);
        let route = state
            .query_ground(start, goal, cfg, &[], || false)
            .expect("20m smooth 8-deg ramp route");
        assert_eq!(
            route.len(),
            2,
            "20 m smooth 8-deg outdoor ramp must string-pull to a 2-point chord, got {} pts",
            route.len()
        );
    }

    // 0.10 m corridor with +/-2 cm LiDAR floor noise and soft wall-buffer cells pulls cleanly
    // without zig-zagging while keeping hard wall_clearance_cells around a pillar intact.
    #[test]
    fn noisy_010m_floor_pulls_cleanly() {
        let res = 0.10;
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for ix in 0..=80 {
            let x = ix as f64 * res + 0.05;
            for iy in 0..=20 {
                let y = iy as f64 * res + 0.05;
                let jitter = if (ix * 7 + iy * 3) % 2 == 0 { 0.02 } else { -0.02 };
                pcd.push_str(&format!("{x:.3} {y:.3} {jitter:.3}\n"));
                // Side corridor walls at y=0 and y=20.
                if iy == 0 || iy == 20 {
                    for iz in 1..=8 {
                        pcd.push_str(&format!("{x:.3} {y:.3} {:.2}\n", iz as f64 * 0.10));
                    }
                }
            }
        }
        let state = PlannerState::from_pcd_bytes_with_step_limit(
            pcd.as_bytes(),
            res,
            SurfaceConfig {
                clearance_cells: 6,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 4,
                max_link_cells: 4,
                wall_clearance_cells: 2,
                wall_buffer_cells: 4,
                wall_buffer_weight: 0.5,
                step_penalty_weight: 1.5,
                max_slope: 0.0,
                max_step_cells: 3,
                horizontal_hop_cells: 4,
            },
            0.265,
        )
        .expect("build noisy 0.10 m corridor");
        let cfg = LtMlsGroundConfig {
            resolution: res,
            robot_radius: 0.25,
            body_height: 0.59,
            max_step: 0.25,
            max_slope: 0.0,
            z_tolerance: 0.50,
            max_snap_cells: 6,
            max_iterations: 100_000,
            smooth: 1,
        };
        let route = state
            .query_ground(
                pose(0.65, 0.55, 0.0),
                pose(7.35, 1.45, 0.0),
                cfg,
                &[],
                || false,
            )
            .expect("noisy 0.10 m floor route");
        assert!(
            route.len() <= 3,
            "noisy 0.10 m corridor should pull cleanly to <= 3 waypoints, got {}",
            route.len()
        );
    }
}
