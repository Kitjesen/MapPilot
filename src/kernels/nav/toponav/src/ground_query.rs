//! Ground-hugging global path query with unified query-time region masking.
//!
//! Outputs exact floor-top `ground_z` poses without any `support_height_m`
//! body-height lifting. Prepared graph edges own support, step, slope, and wall
//! clearance; query-time edge policy filters only `blocked_regions` (`no_go`
//! zones and temporary `NavFsm` blockages), and post-search string-pulling
//! walks the prepared 2D surface grid without 3D occupied-voxel torso sweeping.

use crate::query::{self, Budget, QueryError, QueryStage};
use crate::route_check::{Index, LtTopoMetricRegion, LtTopoPoint, LtTopoPose};
use crate::{PlannerState, SurfaceCell};

const EPS: f64 = 1e-6;

/// Configuration for ground-hugging (`ground_z`) global queries.
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtTopoGroundConfig {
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

impl Default for LtTopoGroundConfig {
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

impl LtTopoGroundConfig {
    #[inline]
    fn effective_z_tol(&self) -> f64 {
        if self.z_tolerance > 0.0 {
            self.z_tolerance
        } else {
            self.max_step.max(self.resolution)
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
    region: LtTopoMetricRegion,
    a: LtTopoPoint,
    b: LtTopoPoint,
    radius: f64,
    body_height: f64,
) -> bool {
    let box_reg = lingtu_map_io::no_go::LtMapNoGoBox {
        min: [region.min.x, region.min.y, region.min.z - body_height],
        max: [region.max.x, region.max.y, region.max.z],
    };
    lingtu_map_io::no_go::segment_intersects(
        &box_reg,
        [a.x, a.y, a.z],
        [b.x, b.y, b.z],
        [radius, radius, 0.0],
    )
}

#[derive(Clone, Copy)]
struct BlockedRegions<'a> {
    regions: &'a [LtTopoMetricRegion],
    union: Option<LtTopoMetricRegion>,
}

impl<'a> BlockedRegions<'a> {
    fn new(regions: &'a [LtTopoMetricRegion]) -> Self {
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
    fn blocks(self, a: LtTopoPoint, b: LtTopoPoint, radius: f64, body_height: f64) -> bool {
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
    config: &LtTopoGroundConfig,
    blocked_regions: &[LtTopoMetricRegion],
) -> bool {
    config.resolution.is_finite()
        && config.resolution > 0.0
        && [config.robot_radius, config.body_height, config.max_step, config.max_slope, config.z_tolerance]
            .into_iter()
            .all(|v| v.is_finite() && v >= 0.0)
        && config.max_snap_cells >= 0
        && config.max_iterations >= 1
        && blocked_regions.iter().all(|r| r.is_valid())
}

#[inline]
fn cell_surface_point(surface: &query::Surface, cell: SurfaceCell, resolution: f64) -> LtTopoPoint {
    LtTopoPoint {
        x: (cell.x as f64 + 0.5) * resolution,
        y: (cell.y as f64 + 0.5) * resolution,
        z: surface.cell_z_m_by_cell(cell, resolution),
    }
}

#[inline]
fn floor_cell_z(z: f64, resolution: f64) -> i32 {
    (z / resolution - 0.5 + 1e-9).floor() as i32
}

/// Shared column surface lookup used by `ground_query` (point-to-top) and `planner` (voxel-band).
#[inline(always)]
pub(crate) fn find_column_surface(
    index: &Index,
    surface: &query::Surface,
    cx: i32,
    cy: i32,
    z: f64,
    resolution: f64,
    limit: f64,
    voxel_band: bool,
) -> Option<(SurfaceCell, usize, f64)> {
    let use_band = voxel_band && surface.surface_z().is_none();
    let mut best: Option<(f64, i32, u32, f64)> = None;
    index.any_surface_entry(cx, cy, |cz, idx| {
        let top = surface.cell_z_m(idx as usize, resolution);
        let dist = if use_band {
            (f64::from(cz) * resolution - z).max(0.0).max(z - top)
        } else {
            (top - z).abs()
        };
        if dist <= limit && best.is_none_or(|(bd, _, _, _)| dist < bd) {
            best = Some((dist, cz, idx, top));
            if voxel_band && dist <= 1e-7 {
                return true;
            }
        }
        false
    });
    best.map(|(_, cz, idx, top)| (SurfaceCell::new(cx, cy, cz), idx as usize, top))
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
    find_column_surface(index, surface, cx, cy, z, resolution, z_tol + EPS, false)
        .map(|(c, idx, _)| (c, idx))
}

#[inline]
fn column_ground_surface_indexed(
    index: &Index,
    surface: &query::Surface,
    point: LtTopoPoint,
    resolution: f64,
    z_tol: f64,
) -> Option<(SurfaceCell, usize)> {
    let cx = (point.x / resolution).floor() as i32;
    let cy = (point.y / resolution).floor() as i32;
    column_ground_surface_at_col(index, surface, cx, cy, point.z, resolution, z_tol)
}

#[inline]
fn ground_point_at(
    index: &Index,
    surface: &query::Surface,
    point: LtTopoPoint,
    resolution: f64,
    z_tol: f64,
) -> (Option<SurfaceCell>, LtTopoPoint) {
    match column_ground_surface_indexed(index, surface, point, resolution, z_tol) {
        Some((c, idx)) => (
            Some(c),
            LtTopoPoint { x: point.x, y: point.y, z: surface.cell_z_m(idx, resolution) },
        ),
        None => (None, point),
    }
}

fn step_limits_for_surface(config: &LtTopoGroundConfig, has_metric_z: bool) -> (f64, i32) {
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
    a: LtTopoPoint,
    b: LtTopoPoint,
    config: &LtTopoGroundConfig,
    step_limit: f64,
    has_surface_z: bool,
) -> bool {
    let rise = (b.z - a.z).abs();
    let run = (b.x - a.x).hypot(b.y - a.y);
    if config.max_step > 0.0 && rise > step_limit + EPS {
        return false;
    }
    if rise <= EPS {
        return true;
    }
    run > EPS
        && slope_ok_for_segment(
            run,
            rise,
            config.resolution,
            config.max_slope,
            has_surface_z,
        )
}

#[inline]
pub(crate) fn slope_ok_for_segment(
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
    if has_surface_z && run <= 3.0 * res + EPS {
        rise <= max_slope * run.max(0.32) + 0.02
    } else {
        rise <= max_slope * run + EPS
    }
}

#[inline]
fn dda_axis(a: f64, b: f64, res: f64) -> (i32, i32, i32, f64, f64) {
    let (ac, bc) = ((a / res).floor() as i32, (b / res).floor() as i32);
    let step = (bc - ac).signum();
    let d = b - a;
    let (t_max, t_delta) = if step > 0 {
        (((((ac + 1) as f64) * res - a) / d).max(0.0), res / d)
    } else if step < 0 {
        ((((ac as f64) * res - a) / d).max(0.0), -res / d)
    } else {
        (f64::INFINITY, f64::INFINITY)
    };
    (ac, bc, step, t_max, t_delta)
}

/// Exact Amanatides & Woo 2D grid traversal from `a` to `b` at resolution `res`.
/// Calls `on_cell(cx, cy, t_cur, t_next, is_last)` for each cell and
/// `on_tie(cx, cy, step_x, step_y, t_next)` on exact diagonal grid-corner crossings.
fn walk_dda_2d(
    a: LtTopoPoint,
    b: LtTopoPoint,
    res: f64,
    mut on_cell: impl FnMut(i32, i32, f64, f64, bool) -> bool,
    mut on_tie: impl FnMut(i32, i32, i32, i32, f64) -> bool,
) -> bool {
    let (mut cx, bx, step_x, mut t_max_x, t_delta_x) = dda_axis(a.x, b.x, res);
    let (mut cy, by, step_y, mut t_max_y, t_delta_y) = dda_axis(a.y, b.y, res);
    let mut t_cur = 0.0_f64;
    loop {
        let (next_x, next_y) = (cx != bx, cy != by);
        let t_next = match (next_x, next_y) {
            (false, false) => 1.0,
            (true, false) => t_max_x.min(1.0),
            (false, true) => t_max_y.min(1.0),
            (true, true) => t_max_x.min(t_max_y).min(1.0),
        };
        if !on_cell(cx, cy, t_cur, t_next, !next_x && !next_y) {
            return false;
        }
        if !next_x && !next_y {
            return true;
        }
        t_cur = t_next;
        if next_x && next_y && (t_max_x - t_max_y).abs() <= 1e-9 {
            if !on_tie(cx, cy, step_x, step_y, t_next) {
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
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn step_transition_ok(
    pc: SurfaceCell,
    pz_m: f64,
    cell: SurfaceCell,
    z_m: f64,
    max_step: f64,
    step_cells: i32,
    step_limit: f64,
    res: f64,
    has_surface_z: bool,
    coarse_metric: bool,
) -> bool {
    if max_step <= 0.0 {
        return true;
    }
    let diff = (cell.z - pc.z).abs();
    if diff > step_cells {
        return false;
    }
    if diff > 0 || coarse_metric {
        let rise_m = if has_surface_z { (z_m - pz_m).abs() } else { diff as f64 * res };
        if rise_m > step_limit + EPS {
            return false;
        }
    }
    true
}

/// 2D surface-adjacency connector check for off-surface / wall-adjacent start or goal snapping
/// and snap-elbow unpinning.
///
/// Walks the 2D DDA grid line from `raw_end` to `surface_pt`, rejecting intermediate gaps,
/// unwalkable steps, or diagonal wall seams. When `allowed_beyond` is `Some(r)`, every cell
/// past distance `r` must additionally satisfy `surface.allowed(idx)` with zero missing cells.
#[allow(clippy::too_many_arguments)]
fn endpoint_surface_line_clear(
    state: &PlannerState,
    index: &Index,
    surface: &query::Surface,
    raw_end: LtTopoPoint,
    surface_pt: LtTopoPoint,
    config: &LtTopoGroundConfig,
    step_limit: f64,
    step_cells: i32,
    require_first: bool,
    allowed_beyond: Option<f64>,
) -> bool {
    let res = config.resolution;
    let dz = surface_pt.z - raw_end.z;
    let run = raw_end.dist_xy(surface_pt);
    let has_surface_z = surface.surface_z().is_some();
    if !slope_ok_for_segment(run, dz.abs(), res, config.max_slope, has_surface_z) {
        return false;
    }
    let ax = (raw_end.x / res).floor() as i32;
    let ay = (raw_end.y / res).floor() as i32;
    let bx = (surface_pt.x / res).floor() as i32;
    let by = (surface_pt.y / res).floor() as i32;
    let dev_tol = step_limit + 0.5 * res;
    let coarse_metric = has_surface_z && config.max_step > 0.0 && res > step_limit - EPS;
    let mut prev: Option<(SurfaceCell, f64)> = None;
    let max_missing = if (bx - ax).abs().max((by - ay).abs()) <= 6 { 2 } else { 1 };
    let mut missing = 0usize;

    walk_dda_2d(
        raw_end,
        surface_pt,
        res,
        |cx, cy, t_cur, t_next, is_last| {
            let is_first = cx == ax && cy == ay;
            if is_first && !require_first {
                return true;
            }
            let t_mid = 0.5 * (t_cur + t_next);
            let must_be_allowed = allowed_beyond.is_some_and(|cr| t_mid * run > cr || (is_last && run > cr));
            let z_ref = raw_end.z + t_mid * dz;
            if let Some((cell, idx)) =
                column_ground_surface_at_col(index, surface, cx, cy, z_ref, res, dev_tol)
            {
                if must_be_allowed && !surface.allowed(idx) {
                    return false;
                }
                let z_m = surface.cell_z_m(idx, res);
                if let Some((pc, pz_m)) = prev {
                    if !step_transition_ok(
                        pc, pz_m, cell, z_m, config.max_step, step_cells, step_limit, res,
                        has_surface_z, coarse_metric,
                    ) {
                        return false;
                    }
                } else if !require_first
                    && config.max_step > 0.0
                    && (z_m - raw_end.z).abs() > step_limit + EPS
                {
                    return false;
                }
                prev = Some((cell, z_m));
                return true;
            }
            if must_be_allowed || is_last || missing >= max_missing {
                return false;
            }
            let z_lo = z_ref + 0.05;
            let z_hi = z_ref + config.body_height.max(res);
            let top_zs = if state.occupied_max_z.len() == state.occupied.len() {
                &state.occupied_max_z
            } else {
                &state.occupied_z
            };
            let body_blocked = if state.occupied_min_z.len() == state.occupied.len()
                && top_zs.len() == state.occupied.len()
                && !state.occupied_min_z.is_empty()
            {
                let (s, e) = state.column_range(cx, cy);
                (s..e).any(|k| {
                    f64::from(top_zs[k]) > z_lo + EPS && f64::from(state.occupied_min_z[k]) < z_hi - EPS
                })
            } else {
                index.occupied_levels(cx, cy).is_some_and(|lvls| {
                    lvls.iter().any(|&oz| {
                        (oz as f64 + 1.0) * res > z_lo + EPS && oz as f64 * res < z_hi - EPS
                    })
                })
            };
            if body_blocked {
                return false;
            }
            missing += 1;
            true
        },
        |cx, cy, step_x, step_y, t_next| {
            let z_tie = raw_end.z + t_next * dz;
            column_ground_surface_at_col(index, surface, cx + step_x, cy, z_tie, res, dev_tol)
                .is_some()
                || column_ground_surface_at_col(index, surface, cx, cy + step_y, z_tie, res, dev_tol)
                    .is_some()
        },
    )
}

/// Evaluate a 2D surface chord `a -> b` via exact Amanatides & Woo grid traversal.
///
/// Checks only:
/// 1. continuous multi-level surface cell at every column (within step/slope of adjacent cell),
/// 2. prepared wall clearance (`surface.allowed(idx)`, open floor never dipping inside
///    `clearance`, and `stair_exempt` subroutes staying `>= 1.0` when the base route did), and
/// 3. `blocked_regions` / no-go exclusion.
/// Returns `(weighted_cost, total_rise, min_wall_seen)` on success.
#[allow(clippy::too_many_arguments)]
fn surface_chord_cost(
    index: &Index,
    surface: &query::Surface,
    a: LtTopoPoint,
    b: LtTopoPoint,
    min_buf_wall: f32,
    config: &LtTopoGroundConfig,
    blocked: BlockedRegions<'_>,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
) -> Option<(f64, f64, f32)> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let dz = b.z - a.z;
    let run = dx.hypot(dy);
    let rise_end = dz.abs();
    let len = run.hypot(rise_end);
    if len <= EPS {
        return Some((0.0, 0.0, f32::INFINITY));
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
    let clearance = surface.wall_clearance();
    let wall_buf = gcfg.wall_buffer_cells.max(0) as f32;
    let wall_w = gcfg.wall_buffer_weight.max(0.0);
    let wall_slice = surface.wall_slice();
    let stair_exempt = surface.stair_exempt_slice_pub();
    let graph_max_slope = f64::from(gcfg.max_slope.max(0.0));
    let dev_tol = (step_tol + 0.5 * res).max(0.25);
    let floor_w = if min_buf_wall >= 0.0 {
        if min_buf_wall + 1e-4 >= clearance {
            (min_buf_wall.min(clearance + 1.5) - 0.35).max(clearance)
        } else if min_buf_wall + 1e-4 >= 1.0 {
            (min_buf_wall - 0.25).max(1.0)
        } else {
            min_buf_wall
        }
    } else {
        -1.0
    };

    let min_wall_seen = std::cell::Cell::<f32>::new(f32::INFINITY);

    let check_col =
        |cx: i32, cy: i32, z_ref: f64, prev: Option<(SurfaceCell, f64)>| -> Option<(SurfaceCell, usize, f64, f32)> {
            let (cell, idx, z_m) =
                find_column_surface(index, surface, cx, cy, z_ref, res, dev_tol + EPS, false)?;
            let w = wall_slice[idx];
            if w + 1e-6 < clearance && (clearance <= 0.0 || stair_exempt.get(idx).is_none_or(|&v| v == 0)) {
                return None;
            }
            if floor_w >= 0.0 && w + 1e-4 < floor_w {
                return None;
            }
            min_wall_seen.set(min_wall_seen.get().min(w));
            if let Some((pc, pz_m)) = prev {
                if !step_transition_ok(
                    pc, pz_m, cell, z_m, config.max_step, step_cells, step_tol, res,
                    has_surface_z, coarse_metric,
                ) {
                    return None;
                }
            }
            Some((cell, idx, z_m, w))
        };

    let riser_slope_ok = |dx_c: i32, dy_c: i32, abs_dz: f64| -> bool {
        let r = (dx_c as f64).hypot(dy_c as f64);
        if has_surface_z {
            abs_dz <= graph_max_slope * (r * res).max(0.28) + 0.02 + EPS
        } else {
            abs_dz <= graph_max_slope * r + 0.5 + 1e-6
        }
    };

    let prev = std::cell::Cell::<Option<(SurfaceCell, f64)>>::new(None);
    let mut last_riser: Option<(i32, i32, f64, i32)> = None;
    let mut prev_riser: Option<(i32, i32, f64)> = None;
    let (mut cost, mut total_rise) = (0.0_f64, 0.0_f64);

    let ok = walk_dda_2d(
        a,
        b,
        res,
        |cx, cy, t_cur, t_next, _| {
            let t_mid = 0.5 * (t_cur + t_next);
            let z_ref = a.z + t_mid * dz;
            let cur_prev = prev.get();
            let Some((cell, _idx, z_m, w)) = check_col(cx, cy, z_ref, cur_prev) else {
                return false;
            };
            if let Some((pc, pz_m)) = cur_prev {
                let diff = (cell.z - pc.z).abs();
                if graph_max_slope > 0.0 {
                    let (z_cur, step_dz, min_riser) = if has_surface_z {
                        (z_m, z_m - pz_m, 0.04)
                    } else {
                        (f64::from(cell.z), f64::from(cell.z - pc.z), 0.5)
                    };
                    let abs_step = step_dz.abs();
                    if has_surface_z && abs_step > 0.01 && !riser_slope_ok(cx - pc.x, cy - pc.y, abs_step) {
                        return false;
                    }
                    if abs_step >= min_riser {
                        let sign = if step_dz > 0.0 { 1 } else { -1 };
                        match last_riser {
                            Some((lx, ly, lz, lsign)) if lsign == sign => {
                                let d1 = if has_surface_z { (z_cur - lz).abs() } else { abs_step };
                                if !riser_slope_ok(cx - lx, cy - ly, d1)
                                    || prev_riser.is_some_and(|(llx, lly, llz)| {
                                        !riser_slope_ok(cx - llx, cy - lly, (z_cur - llz).abs())
                                    })
                                {
                                    return false;
                                }
                                prev_riser = Some((lx, ly, lz));
                            }
                            _ => {
                                if !has_surface_z
                                    && diff > 1
                                    && (diff as f64) * res > graph_max_slope * run + 0.5 * res + EPS
                                {
                                    return false;
                                }
                                prev_riser = None;
                            }
                        }
                        last_riser = Some((cx, cy, z_cur, sign));
                    }
                }
                let dz_m = if has_surface_z {
                    let d = (z_m - pz_m).abs();
                    if d >= f64::from(crate::edges::METRIC_STEP_NOISE_FLOOR_M) { d } else { 0.0 }
                } else {
                    diff as f64 * res
                };
                total_rise += dz_m;
            }
            prev.set(Some((cell, z_m)));

            let seg_len = (t_next - t_cur) * len;
            if seg_len > 0.0 {
                let mut pen = 1.0
                    + f64::from(crate::edges::wall_penalty_per_unit(
                        w, clearance, wall_buf, wall_w,
                    ));
                if let Some(scale_fn) = cost_scale {
                    pen *= f64::from(scale_fn([a.x + t_mid * dx, a.y + t_mid * dy, z_m]).max(1.0));
                }
                cost += pen * seg_len;
            }
            true
        },
        |cx, cy, step_x, step_y, t_next| {
            // Symmetric corner guard: check both orthogonal tie-corners against `prev`
            // so diagonal chords never graze a wall corner or missing cell.
            let z_tie = a.z + t_next * dz;
            let cur_prev = prev.get();
            check_col(cx + step_x, cy, z_tie, cur_prev).is_some()
                && check_col(cx, cy + step_y, z_tie, cur_prev).is_some()
        },
    );
    ok.then(|| (cost + f64::from(gcfg.step_penalty_weight.max(0.0)) * total_rise, total_rise, min_wall_seen.get()))
}

/// Surface-only string-puller over path vertices using 2D DDA grid checks.
#[allow(clippy::too_many_arguments)]
fn string_pull_surface(
    index: &Index,
    surface: &query::Surface,
    route: &[LtTopoPose],
    config: &LtTopoGroundConfig,
    blocked: BlockedRegions<'_>,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtTopoPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route.to_vec());
    }
    let n = route.len();
    let res = config.resolution;
    let gcfg = surface.graph_config();
    let clearance = surface.wall_clearance();
    let outer_wall = clearance + gcfg.wall_buffer_cells.max(0) as f32;
    let (step_tol, _) = step_limits_for_surface(config, surface.has_metric_z());
    let dev_tol = step_tol + 0.5 * res;

    let vertex_buf_wall: Vec<f32> = route
        .iter()
        .map(|pose| {
            column_ground_surface_indexed(index, surface, pose.point, res, dev_tol)
                .map_or(0.0, |(_, idx)| surface.wall_at(idx).min(outer_wall))
        })
        .collect();

    let (mut prefix_cost, mut prefix_rise) = (vec![0.0_f64; n], vec![0.0_f64; n]);
    let mut seg_min_w = vec![f32::INFINITY; n - 1];
    let step_w = f64::from(gcfg.step_penalty_weight.max(0.0));
    let fallback_w_pen = 1.0
        + f64::from(crate::edges::wall_penalty_per_unit(
            0.0, 1.0, 0.0, gcfg.wall_buffer_weight.max(0.0),
        ));
    for k in 1..n {
        let (a, b) = (route[k - 1].point, route[k].point);
        if let Some((c, r, mw)) = surface_chord_cost(index, surface, a, b, -1.0, config, blocked, cost_scale) {
            prefix_cost[k] = prefix_cost[k - 1] + c;
            prefix_rise[k] = prefix_rise[k - 1] + r;
            seg_min_w[k - 1] = mw;
        } else {
            // Finite segment upper bound so semantic `cost_scale` is never bypassed.
            let dz = (b.z - a.z).abs();
            let scale_est = cost_scale.map_or(1.0, |f| {
                let mid = [0.5 * (a.x + b.x), 0.5 * (a.y + b.y), 0.5 * (a.z + b.z)];
                f64::from(f([a.x, a.y, a.z]).max(f(mid)).max(f([b.x, b.y, b.z])).max(1.0))
            });
            prefix_cost[k] =
                prefix_cost[k - 1] + a.dist_3d(b) * fallback_w_pen * scale_est + dz * step_w;
            prefix_rise[k] = prefix_rise[k - 1] + dz;
            seg_min_w[k - 1] = vertex_buf_wall[k - 1].min(vertex_buf_wall[k]);
        }
    }

    let cost_slack = if cost_scale.is_some() { 1.0 } else { 1.03 };

    let mut out = vec![route[0]];
    let mut anchor = 0usize;
    while anchor + 1 < n {
        if cancel() {
            return Err(QueryError::Cancelled);
        }
        let a = route[anchor].point;
        let eval_chord = |j: usize| -> bool {
            let b = route[j].point;
            let base_cost = prefix_cost[j] - prefix_cost[anchor];
            if a.dist_3d(b) > base_cost * cost_slack + 1e-3 {
                return false;
            }
            // Derive hard wall-clearance floor from actual traversed DDA cells (not just
            // endpoints) so stair-exempt subroutes whose vertices have high `w` do not
            // falsely require flat-floor `clearance` across stair treads.
            let min_buf_wall = seg_min_w[anchor..j]
                .iter()
                .copied()
                .fold(vertex_buf_wall[anchor].min(vertex_buf_wall[j]), f32::min);
            let hard_floor_w = wall_floor_for(min_buf_wall, clearance);
            let net_dz = (b.z - a.z).abs();
            let base_wasted = (prefix_rise[j] - prefix_rise[anchor] - net_dz).max(0.0);
            surface_chord_cost(index, surface, a, b, hard_floor_w, config, blocked, cost_scale)
                .is_some_and(|(c, r, _)| {
                    (r - net_dz).max(0.0) <= base_wasted + 0.12 && c <= base_cost * cost_slack + 1e-3
                })
        };

        let mut best = anchor + 1;
        if anchor + 2 < n {
            if eval_chord(n - 1) {
                best = n - 1;
            } else {
                // Bounded reverse scan eliminates non-monotonic gallop misses around pillars/bends.
                let scan_hi = (n - 2).min(anchor + 160);
                for j in ((anchor + 2)..=scan_hi).rev() {
                    if eval_chord(j) {
                        best = j;
                        break;
                    }
                }
            }
        }
        out.push(route[best]);
        anchor = best;
    }
    Ok(out)
}

#[inline]
fn wall_floor_for(raw_min: f32, clearance: f32) -> f32 {
    if raw_min + 1e-4 >= clearance {
        clearance
    } else if raw_min + 1e-4 >= 1.0 {
        1.0
    } else {
        -1.0
    }
}

#[inline]
fn xy_turn_deg(a: LtTopoPoint, b: LtTopoPoint, c: LtTopoPoint) -> f64 {
    let (u1x, u1y) = (b.x - a.x, b.y - a.y);
    let (u2x, u2y) = (c.x - b.x, c.y - b.y);
    let (l1, l2) = (u1x.hypot(u1y), u2x.hypot(u2y));
    if l1 <= 1e-4 || l2 <= 1e-4 {
        return 0.0;
    }
    ((u1x * u2x + u1y * u2y) / (l1 * l2)).clamp(-1.0, 1.0).acos().to_degrees()
}

/// Continuous safety-verified post-pass:
/// 1. Prune micro-segments (< 0.25 m) and near-collinear bends (< 6 deg).
/// 2. Gently relax interior vertices toward neighbor midpoint + corridor-centering wall nudge
///    (also unfreezing sparse-graph hop vertices whenever a continuous DDA pair succeeds).
/// 3. Safety-verified Quadratic Bezier corner fillets for interior bends (> 10 deg).
#[allow(clippy::too_many_arguments)]
fn refine_ground_route(
    index: &Index,
    surface: &query::Surface,
    mut pts: Vec<LtTopoPose>,
    config: &LtTopoGroundConfig,
    blocked: BlockedRegions<'_>,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
) -> Vec<LtTopoPose> {
    if pts.len() <= 2 {
        return pts;
    }
    let res = config.resolution;
    let gcfg = surface.graph_config();
    let clearance = surface.wall_clearance();
    let outer_wall = clearance + gcfg.wall_buffer_cells.max(0) as f32;
    let (step_tol, _) = step_limits_for_surface(config, surface.has_metric_z());
    let dev_tol = (step_tol + 0.5 * res).max(0.25);
    let cost_slack = if cost_scale.is_some() || gcfg.wall_buffer_weight > 0.0 {
        1.01
    } else {
        1.04
    };
    let step_w = f64::from(gcfg.step_penalty_weight.max(0.0));
    let fallback_w_pen = 1.0
        + f64::from(crate::edges::wall_penalty_per_unit(
            0.0, 1.0, 0.0, gcfg.wall_buffer_weight.max(0.0),
        ));
    let allowed_surface = |p: LtTopoPoint| -> Option<(f32, f64)> {
        let (_, idx) = column_ground_surface_indexed(index, surface, p, res, dev_tol)?;
        surface
            .allowed(idx)
            .then_some((surface.wall_at(idx), surface.cell_z_m(idx, res)))
    };
    let chord = |p: LtTopoPoint, q: LtTopoPoint, min_w: f32| {
        surface_chord_cost(index, surface, p, q, min_w, config, blocked, cost_scale)
    };
    // Evaluate `(a -> b -> c)` returning `(wb, min_w, old_cost, net_dz, old_wasted)`.
    // Uses actual minimum wall distance along both existing chords (not only endpoint `w`)
    // so stair-exempt legs whose endpoints have `w >= clearance` stay relaxable and filletable.
    let eval_triplet = |a: LtTopoPoint, b: LtTopoPoint, c: LtTopoPoint| -> Option<(f32, f32, f64, f64, f64)> {
        let ((wa, _), (wb, _), (wc, _)) = (allowed_surface(a)?, allowed_surface(b)?, allowed_surface(c)?);
        let seg_eval = |u: LtTopoPoint, v: LtTopoPoint, wu: f32, wv: f32| -> Option<(f64, f64, f32)> {
            if let Some(crw) = chord(u, v, -1.0) {
                return Some(crw);
            }
            if cost_scale.is_some() {
                return None;
            }
            let dz = (v.z - u.z).abs();
            Some((u.dist_3d(v) * fallback_w_pen + dz * step_w, dz, wu.min(wv)))
        };
        let ((c1, r1, mw1), (c2, r2, mw2)) = (seg_eval(a, b, wa, wb)?, seg_eval(b, c, wb, wc)?);
        let net_dz = (c.z - a.z).abs();
        let min_w = wall_floor_for(wa.min(wb).min(wc).min(mw1).min(mw2), clearance);
        Some((wb, min_w, c1 + c2, net_dz, (r1 + r2 - net_dz).max(0.0)))
    };
    let edit_ok = |new_c: f64, new_r: f64, old_c: f64, net_dz: f64, old_w: f64, slack: f64, rise_tol: f64| {
        new_c <= old_c * slack + 1e-3 && (new_r - net_dz).max(0.0) <= old_w + rise_tol
    };

    // 1. Prune micro-segments (< 0.25 m) and near-collinear bends (< 6 deg).
    let prune_pass = |pts: &mut Vec<LtTopoPose>| {
        let mut i = 1usize;
        while i + 1 < pts.len() {
            let (a, b, c) = (pts[i - 1].point, pts[i].point, pts[i + 1].point);
            if a.dist_xy(b) >= 0.25 && b.dist_xy(c) >= 0.25 && xy_turn_deg(a, b, c) >= 6.0 {
                i += 1;
                continue;
            }
            if let Some((_, min_w, old_cost, net_dz, old_wasted)) = eval_triplet(a, b, c) {
                if chord(a, c, min_w)
                    .is_some_and(|(cn, rn, _)| edit_ok(cn, rn, old_cost, net_dz, old_wasted, cost_slack, 0.12))
                {
                    pts.remove(i);
                    i = i.saturating_sub(1).max(1);
                    continue;
                }
            }
            i += 1;
        }
    };
    prune_pass(&mut pts);
    if pts.len() <= 2 {
        return pts;
    }

    // 2. Elastic-band interior vertex relaxation (6 passes) with corridor-centering wall nudge.
    // Cache current vertex wall/z and segment (cost, rise, min_wall) across passes and skip
    // interior vertices whose local `(i-1, i, i+1)` neighborhood did not move on the prior pass.
    let relax_slack = if cost_scale.is_some() { 1.0 } else { 1.02 };
    let seg_eval_raw = |u: LtTopoPoint, v: LtTopoPoint, wu: f32, wv: f32| -> Option<(f64, f64, f32)> {
        if let Some(crw) = chord(u, v, -1.0) {
            return Some(crw);
        }
        if cost_scale.is_some() {
            return None;
        }
        let dz = (v.z - u.z).abs();
        Some((u.dist_3d(v) * fallback_w_pen + dz * step_w, dz, wu.min(wv)))
    };
    let n_pts = pts.len();
    let mut vert_cache: Vec<Option<(f32, f64)>> =
        pts.iter().map(|p| allowed_surface(p.point)).collect();
    let mut seg_cache: Vec<Option<(f64, f64, f32)>> = (0..(n_pts - 1))
        .map(|k| {
            let ((wa, _), (wb, _)) = (vert_cache[k]?, vert_cache[k + 1]?);
            seg_eval_raw(pts[k].point, pts[k + 1].point, wa, wb)
        })
        .collect();
    let mut active = vec![true; n_pts];
    let mut next_active = vec![false; n_pts];
    for _ in 0..6 {
        let mut moved_any = false;
        next_active.fill(false);
        for i in 1..(n_pts - 1) {
            if !active[i] {
                continue;
            }
            let (Some((wa, _)), Some((wb, _)), Some((wc, _))) =
                (vert_cache[i - 1], vert_cache[i], vert_cache[i + 1])
            else {
                continue;
            };
            let (Some((c1, r1, mw1)), Some((c2, r2, mw2))) = (seg_cache[i - 1], seg_cache[i])
            else {
                continue;
            };
            let (a, cur, c) = (pts[i - 1].point, pts[i].point, pts[i + 1].point);
            let old_cost = c1 + c2;
            let net_dz = (c.z - a.z).abs();
            let old_wasted = (r1 + r2 - net_dz).max(0.0);
            let min_w = wall_floor_for(wa.min(wb).min(wc).min(mw1).min(mw2), clearance);
            let old_turn = xy_turn_deg(a, cur, c);
            let old_len = a.dist_3d(cur) + cur.dist_3d(c);
            let (mut tx, mut ty) = (
                cur.x + 0.35 * (0.5 * (a.x + c.x) - cur.x),
                cur.y + 0.35 * (0.5 * (a.y + c.y) - cur.y),
            );
            if wb < outer_wall - 1e-3 {
                let probe = |ox: f64, oy: f64| -> f32 {
                    column_ground_surface_indexed(
                        index, surface, LtTopoPoint { x: tx + ox, y: ty + oy, z: cur.z }, res, dev_tol,
                    )
                    .map_or(0.0, |(_, idx)| surface.wall_at(idx).min(outer_wall))
                };
                let (gx, gy) = (
                    f64::from(probe(res, 0.0) - probe(-res, 0.0)),
                    f64::from(probe(0.0, res) - probe(0.0, -res)),
                );
                let gn = gx.hypot(gy);
                if gn > 1e-3 {
                    tx += 0.35 * res * (gx / gn);
                    ty += 0.35 * res * (gy / gn);
                }
            }
            let (acx, acy) = (c.x - a.x, c.y - a.y);
            let ac_len2 = acx * acx + acy * acy;
            for &scale in &[1.0_f64, 0.5] {
                let (cx, cy) = (cur.x + scale * (tx - cur.x), cur.y + scale * (ty - cur.y));
                if (cx - cur.x).hypot(cy - cur.y) < 0.015 {
                    continue;
                }
                let z_ref = if ac_len2 > 1e-6 {
                    let t = (((cx - a.x) * acx + (cy - a.y) * acy) / ac_len2).clamp(0.0, 1.0);
                    a.z + t * (c.z - a.z)
                } else {
                    cur.z
                };
                let Some((cw, cz)) = allowed_surface(LtTopoPoint { x: cx, y: cy, z: z_ref }) else {
                    continue;
                };
                if min_w >= 0.0 && cw + 1e-4 < min_w {
                    continue;
                }
                let cand = LtTopoPoint { x: cx, y: cy, z: cz };
                let (Some((c1_new, r1_new, mw1_new)), Some((c2_new, r2_new, mw2_new))) =
                    (chord(a, cand, min_w), chord(cand, c, min_w))
                else {
                    continue;
                };
                let new_cost = c1_new + c2_new;
                let new_turn = xy_turn_deg(a, cand, c);
                let new_len = a.dist_3d(cand) + cand.dist_3d(c);
                let eff_slack = if cost_scale.is_none()
                    && old_turn > 22.0
                    && new_turn + 5.0 < old_turn
                    && new_len <= old_len + 0.02
                {
                    1.15
                } else {
                    relax_slack
                };
                if edit_ok(new_cost, r1_new + r2_new, old_cost, net_dz, old_wasted, eff_slack, 0.04)
                    && (new_turn + 0.5 < old_turn || new_cost + 0.01 < old_cost)
                {
                    pts[i].point = cand;
                    vert_cache[i] = Some((cw, cz));
                    seg_cache[i - 1] = Some((c1_new, r1_new, mw1_new));
                    seg_cache[i] = Some((c2_new, r2_new, mw2_new));
                    // Moving `i` invalidates `i-1`, `i`, and `i+1` for next pass, AND makes
                    // `i+1` immediately active in this pass too.
                    next_active[i - 1] = true;
                    next_active[i] = true;
                    next_active[i + 1] = true;
                    active[i + 1] = true;
                    moved_any = true;
                    break;
                }
            }
        }
        if !moved_any {
            break;
        }
        std::mem::swap(&mut active, &mut next_active);
    }
    prune_pass(&mut pts);
    if pts.len() <= 2 {
        return pts;
    }

    // 3. Safety-verified Quadratic Bezier corner fillets for interior bends (> 10 deg).
    // Straight corridors and stair flights stay minimal; every curved sub-segment is verified
    // against TopoNav3D support, hard wall clearance (`min_w`), step/slope limits, blocked regions,
    // and semantic `cost_scale`.
    let mut rounded = Vec::with_capacity(pts.len() * 3);
    rounded.push(pts[0]);
    for i in 1..(pts.len() - 1) {
        let (a, cur, c) = (rounded.last().unwrap().point, pts[i].point, pts[i + 1].point);
        let (l1, l2) = (a.dist_xy(cur), cur.dist_xy(c));
        let turn = xy_turn_deg(a, cur, c);
        let d_max = (0.85 * l1)
            .min(if i + 1 < pts.len() - 1 { 0.45 * l2 } else { 0.85 * l2 })
            .min(0.95);
        let mut did_fillet = false;
        if turn > 10.0 && d_max >= 0.12 {
            if let Some((_, min_w, old_cost, net_dz, old_wasted)) = eval_triplet(a, cur, c) {
                let old_len = a.dist_3d(cur) + cur.dist_3d(c);
                let segs = ((turn / 20.0).ceil() as usize).clamp(2, 5);
                let mut arc_buf: Vec<LtTopoPoint> = Vec::with_capacity(segs + 1);
                for &frac in &[1.0_f64, 0.70, 0.45, 0.25] {
                    let d = d_max * frac;
                    if d < 0.10 {
                        continue;
                    }
                    let (f1, f2) = (d / l1, d / l2);
                    let p0 = LtTopoPoint {
                        x: cur.x + f1 * (a.x - cur.x),
                        y: cur.y + f1 * (a.y - cur.y),
                        z: cur.z + f1 * (a.z - cur.z),
                    };
                    let p2 = LtTopoPoint {
                        x: cur.x + f2 * (c.x - cur.x),
                        y: cur.y + f2 * (c.y - cur.y),
                        z: cur.z + f2 * (c.z - cur.z),
                    };
                    arc_buf.clear();
                    let mut all_ok = true;
                    for k in 0..=segs {
                        let t = (k as f64) / (segs as f64);
                        let mt = 1.0 - t;
                        let raw = LtTopoPoint {
                            x: mt * mt * p0.x + 2.0 * mt * t * cur.x + t * t * p2.x,
                            y: mt * mt * p0.y + 2.0 * mt * t * cur.y + t * t * p2.y,
                            z: mt * mt * p0.z + 2.0 * mt * t * cur.z + t * t * p2.z,
                        };
                        let Some((w_pt, z_pt)) = allowed_surface(raw) else {
                            all_ok = false;
                            break;
                        };
                        if min_w >= 0.0 && w_pt + 1e-4 < min_w {
                            all_ok = false;
                            break;
                        }
                        arc_buf.push(LtTopoPoint { x: raw.x, y: raw.y, z: z_pt });
                    }
                    if !all_ok {
                        continue;
                    }
                    let (mut new_c, mut new_r, mut new_len) = (0.0_f64, 0.0_f64, 0.0_f64);
                    let mut prev_p = a;
                    for &next_p in arc_buf.iter().chain(std::iter::once(&c)) {
                        let seg_d = prev_p.dist_3d(next_p);
                        if seg_d <= 1e-4 {
                            continue;
                        }
                        let Some((sc, sr, _)) = chord(prev_p, next_p, min_w) else {
                            all_ok = false;
                            break;
                        };
                        new_c += sc;
                        new_r += sr;
                        new_len += seg_d;
                        prev_p = next_p;
                    }
                    let accepted = if cost_scale.is_some() {
                        edit_ok(new_c, new_r, old_cost, net_dz, old_wasted, 1.0, 0.06)
                    } else {
                        new_len <= old_len + 0.02
                            && edit_ok(new_c, new_r, old_cost, net_dz, old_wasted, 1.30, 0.06)
                    };
                    if all_ok && accepted {
                        for &ap in &arc_buf {
                            if rounded.last().unwrap().point.dist_xy(ap) >= 0.03 {
                                rounded.push(LtTopoPose { point: ap, yaw: 0.0, has_yaw: 0 });
                            }
                        }
                        did_fillet = true;
                        break;
                    }
                }
            }
        }
        if !did_fillet && rounded.last().unwrap().point.dist_xy(pts[i].point) >= 0.02 {
            rounded.push(pts[i]);
        }
    }
    let goal_pose = *pts.last().unwrap();
    if rounded.last().unwrap().point.dist_xy(goal_pose.point) < 0.02 && rounded.len() > 1 {
        *rounded.last_mut().unwrap() = goal_pose;
    } else {
        rounded.push(goal_pose);
    }
    // Collapse same-voxel start/goal >90 deg overshoot hooks when direct DDA cells stay allowed.
    if cost_scale.is_none() && rounded.len() >= 3 {
        let cell_ok = |cx: i32, cy: i32, z_ref: f64| {
            column_ground_surface_at_col(index, surface, cx, cy, z_ref, res, dev_tol)
                .is_some_and(|(_, idx)| surface.allowed(idx))
        };
        let dda_allowed = |a: LtTopoPoint, b: LtTopoPoint| {
            !blocked.blocks(a, b, config.robot_radius, config.body_height)
                && walk_dda_2d(
                    a,
                    b,
                    res,
                    |cx, cy, t0, t1, _| cell_ok(cx, cy, a.z + 0.5 * (t0 + t1) * (b.z - a.z)),
                    |cx, cy, sx, sy, tn| {
                        let z = a.z + tn * (b.z - a.z);
                        cell_ok(cx + sx, cy, z) && cell_ok(cx, cy + sy, z)
                    },
                )
        };
        for at_goal in [true, false] {
            if rounded.len() < 3 {
                break;
            }
            let mid = if at_goal { rounded.len() - 2 } else { 1 };
            let (a, b, c) = (rounded[mid - 1].point, rounded[mid].point, rounded[mid + 1].point);
            let end = if at_goal { c } else { a };
            let same_cell = (b.x / res).floor() as i32 == (end.x / res).floor() as i32
                && (b.y / res).floor() as i32 == (end.y / res).floor() as i32;
            if same_cell && b.dist_xy(end) <= 0.75 * res && xy_turn_deg(a, b, c) > 90.0 && dda_allowed(a, c) {
                rounded.remove(mid);
            }
        }
    }
    rounded
}

#[allow(clippy::too_many_arguments)]
fn smooth_ground_route(
    state: &PlannerState,
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtTopoPose>,
    config: &LtTopoGroundConfig,
    blocked: BlockedRegions<'_>,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtTopoPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route);
    }
    let res = config.resolution;
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let dev_tol = step_tol + 0.5 * res;
    let start_surface = column_ground_surface_indexed(index, surface, route[0].point, res, dev_tol);
    let begin = usize::from(!start_surface.is_some_and(|(_, idx)| surface.allowed(idx)));
    let mut smoothed = if route.len() > begin + 2 {
        let mut s = string_pull_surface(
            index, surface, &route[begin..], config, blocked, cost_scale, cancel,
        )?;
        if s.len() > 2 && s.len() < route.len() - begin {
            s.reverse();
            s = string_pull_surface(index, surface, &s, config, blocked, cost_scale, cancel)?;
            s.reverse();
        }
        s
    } else {
        route[begin..].to_vec()
    };
    if begin > 0 {
        smoothed.insert(0, route[0]);
        if smoothed.len() >= 3 && cost_scale.is_none() {
            let (raw_end, target) = (route[0].point, smoothed[2].point);
            let snap_d = raw_end.dist_xy(smoothed[1].point);
            let allowed_beyond = (raw_end.dist_xy(target) > snap_d + res).then_some(snap_d + 0.5 * res);
            if !blocked.blocks(raw_end, target, config.robot_radius, config.body_height)
                && endpoint_surface_line_clear(
                    state,
                    index,
                    surface,
                    raw_end,
                    target,
                    config,
                    step_tol,
                    step_cells,
                    start_surface.is_some(),
                    allowed_beyond,
                )
            {
                smoothed.remove(1);
            }
        }
    }
    Ok(refine_ground_route(
        index, surface, smoothed, config, blocked, cost_scale,
    ))
}

/// Check whether `point` (snapped to its column floor surface when present) is
/// blocked by `blocked_regions` under the exact geometry used by `query_ground`.
pub(crate) fn point_blocked_by_regions(
    state: &PlannerState,
    point: LtTopoPoint,
    config: &LtTopoGroundConfig,
    blocked_regions: &[LtTopoMetricRegion],
) -> bool {
    if blocked_regions.is_empty() {
        return false;
    }
    let surface = state.query_surface();
    let index = state.geometry_index.get_or_init(|| Index::new(state));
    let (_, ground) = ground_point_at(index, surface, point, config.resolution, config.effective_z_tol());
    BlockedRegions::new(blocked_regions).blocks(
        ground, ground, config.robot_radius, config.body_height,
    )
}

/// Plan a ground-hugging global route directly on `state`.
///
/// Every returned waypoint's `z` sits on the floor top with zero `support_height_m`
/// offset. Both `no_go` zones and temporary local blockages are supplied together
/// via `blocked_regions`.
pub(crate) fn query_ground(
    state: &PlannerState,
    start: LtTopoPose,
    goal: LtTopoPose,
    config: LtTopoGroundConfig,
    blocked_regions: &[LtTopoMetricRegion],
    cancel: impl FnMut() -> bool,
) -> Result<Vec<LtTopoPose>, GroundQueryFailure> {
    query_ground_with_cost(state, start, goal, config, blocked_regions, None, cancel)
}

pub(crate) fn query_ground_with_cost(
    state: &PlannerState,
    start: LtTopoPose,
    goal: LtTopoPose,
    config: LtTopoGroundConfig,
    blocked_regions: &[LtTopoMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    mut cancel: impl FnMut() -> bool,
) -> Result<Vec<LtTopoPose>, GroundQueryFailure> {
    let res = config.resolution;
    let z_tol = config.effective_z_tol();
    let surface = state.query_surface();
    let index = state.geometry_index.get_or_init(|| Index::new(state));
    let has_surface_z = surface.surface_z().is_some();
    let quantize = |p: LtTopoPoint| {
        SurfaceCell::new(
            (p.x / res).floor() as i32,
            (p.y / res).floor() as i32,
            floor_cell_z(p.z, res),
        )
    };

    let (start_attach, start_ground) = ground_point_at(index, surface, start.point, res, z_tol);
    let (goal_attach, goal_ground) = ground_point_at(index, surface, goal.point, res, z_tol);
    let start_cell = start_attach.unwrap_or_else(|| quantize(start.point));
    let goal_cell = goal_attach.unwrap_or_else(|| quantize(goal.point));

    let blocked = BlockedRegions::new(blocked_regions);
    if blocked.blocks(start_ground, start_ground, config.robot_radius, config.body_height) {
        return Err(GroundQueryFailure {
            error: QueryError::StartUnreachable,
            stage: QueryStage::StartAttach,
            cell: start_cell,
        });
    }

    let on_surface = |attach: Option<SurfaceCell>, ground: LtTopoPoint, is_goal: bool| {
        attach.filter(|&c| {
            let p = cell_surface_point(surface, c, res);
            let (u, v) = if is_goal { (p, ground) } else { (ground, p) };
            surface.is_cell_allowed(c)
                && !blocked.blocks(u, v, config.robot_radius, config.body_height)
        })
    };
    let start_on_surface = on_surface(start_attach, start_ground, false);
    let goal_on_surface = on_surface(goal_attach, goal_ground, true);

    let (step_limit, step_cells) = step_limits_for_surface(&config, surface.has_metric_z());
    let blocked_aabbs: Vec<[i32; 6]> = blocked_regions
        .iter()
        .map(|reg| {
            let (r, bh) = (config.robot_radius, config.body_height);
            [
                ((reg.min.x - r) / res - 0.5).floor() as i32 - 1,
                ((reg.max.x + r) / res - 0.5).ceil() as i32 + 1,
                ((reg.min.y - r) / res - 0.5).floor() as i32 - 1,
                ((reg.max.y + r) / res - 0.5).ceil() as i32 + 1,
                ((reg.min.z - bh) / res - 1.0).floor() as i32 - 1,
                (reg.max.z / res - 1.0).ceil() as i32 + 1,
            ]
        })
        .collect();

    let node_count = state.artifact.graph.nodes.len();
    let max_iterations = if node_count >= 100_000 && config.max_iterations >= 1_000 {
        (config.max_iterations as usize).max(node_count.clamp(500_000, 2_000_000))
    } else {
        config.max_iterations as usize
    };
    let mut budget = Budget { remaining: max_iterations };
    let mut stage = QueryStage::None;
    let endpoint_snap_allowed = |cell: SurfaceCell,
                                 raw_pt: LtTopoPoint,
                                 on_surf: Option<SurfaceCell>,
                                 attached: bool,
                                 is_goal: bool|
     -> bool {
        if let Some(s) = on_surf {
            return cell == s;
        }
        let sp = cell_surface_point(surface, cell, res);
        let z_lim = if attached { z_tol + res } else { z_tol };
        if (sp.z - raw_pt.z).abs() > z_lim + EPS {
            return false;
        }
        if !attached && !step_and_slope_ok_limit(raw_pt, sp, &config, step_limit, has_surface_z) {
            return false;
        }
        let hit = if is_goal {
            blocked.blocks(sp, sp, config.robot_radius, config.body_height)
                || blocked.blocks(sp, raw_pt, 0.0, config.body_height)
        } else {
            blocked.blocks(raw_pt, sp, config.robot_radius, config.body_height)
        };
        !hit && endpoint_surface_line_clear(
            state, index, surface, raw_pt, sp, &config, step_limit, step_cells, attached, None,
        )
    };

    let path = query::plan_budgeted_with_cost(
        state,
        start_cell,
        goal_cell,
        config.max_snap_cells,
        &mut budget,
        &blocked_aabbs,
        cost_scale.map(|f| (res, f)),
        &mut stage,
        |a, b, kind| {
            if cancel() {
                return -1;
            }
            let allowed = match kind {
                3 => true,
                1 => endpoint_snap_allowed(
                    b, start_ground, start_on_surface, start_attach.is_some(), false,
                ),
                2 => endpoint_snap_allowed(
                    a, goal_ground, goal_on_surface, goal_attach.is_some(), true,
                ),
                // Prepared graph edges already encode support, step, slope, and wall clearance;
                // query-time edge policy checks only blocked_regions / no-go.
                _ => blocked.is_empty()
                    || !blocked.blocks(
                        cell_surface_point(surface, a, res),
                        cell_surface_point(surface, b, res),
                        config.robot_radius,
                        config.body_height,
                    ),
            };
            i32::from(allowed)
        },
    )
    .map_err(|error| GroundQueryFailure {
        error,
        stage,
        cell: if error == QueryError::GoalUnreachable { goal_cell } else { start_cell },
    })?;

    let mut poses = Vec::with_capacity(path.len() + 2);
    poses.push(LtTopoPose { point: start_ground, yaw: start.yaw, has_yaw: start.has_yaw });
    for &cell in &path {
        let p = cell_surface_point(surface, cell, res);
        if poses.last().unwrap().point.dist_3d(p) > 1e-4 {
            poses.push(LtTopoPose { point: p, yaw: 0.0, has_yaw: 0 });
        }
    }
    let last_cell = *path.last().unwrap();
    let last_p = poses.last().unwrap().point;
    if goal_attach == Some(last_cell)
        && !blocked.blocks(last_p, goal_ground, config.robot_radius, config.body_height)
    {
        if last_p.dist_3d(goal_ground) <= 1e-4 {
            let tail = poses.last_mut().unwrap();
            tail.yaw = goal.yaw;
            tail.has_yaw = goal.has_yaw;
        } else {
            poses.push(LtTopoPose { point: goal_ground, yaw: goal.yaw, has_yaw: goal.has_yaw });
        }
    }

    if config.smooth != 0 {
        poses = smooth_ground_route(
            state,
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

    fn pt(x: f64, y: f64, z: f64) -> LtTopoPoint {
        LtTopoPoint { x, y, z }
    }

    fn pose(x: f64, y: f64, z: f64) -> LtTopoPose {
        LtTopoPose {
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
        let state = PlannerState::from_occupied_test(
            occupied,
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
        let cfg = LtTopoGroundConfig::default();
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
        let state = PlannerState::from_occupied_test(
            occupied,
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
        let cfg = LtTopoGroundConfig {
            robot_radius: 0.15,
            body_height: 0.60,
            ..LtTopoGroundConfig::default()
        };
        let start = pose(0.1, 0.7, 0.20);
        let goal = pose(2.1, 0.7, 0.20);

        let clear = state
            .query_ground(start, goal, cfg, &[], || false)
            .expect("unblocked route");
        assert_eq!(clear.len(), 2);

        let nogo = LtTopoMetricRegion {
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

        let wall_block = LtTopoMetricRegion {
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
        let state = PlannerState::from_pcd_bytes_test(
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
                LtTopoGroundConfig::default(),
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
            PlannerState::from_occupied_test(
                occupied,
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
        let cfg = LtTopoGroundConfig {
            resolution: 0.20,
            robot_radius: 0.20,
            body_height: 0.60,
            max_snap_cells: 4,
            ..LtTopoGroundConfig::default()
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
        let mut cfg = LtTopoGroundConfig {
            resolution: 0.10,
            max_step: 0.30,
            ..LtTopoGroundConfig::default()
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
        let step_state = PlannerState::from_occupied_test(
            step_occ,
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
        let step_cfg = LtTopoGroundConfig {
            resolution: 0.10,
            robot_radius: 0.08,
            body_height: 0.50,
            max_step: 0.30,
            max_slope: 0.0,
            z_tolerance: 0.30,
            smooth: 1,
            ..LtTopoGroundConfig::default()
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
        let state = PlannerState::from_occupied_test(
            occupied,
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
            "lingtu_toponav_comp_sc_{}.bin",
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
            traj_present_tag: 0,
            traj_file_size: 0,
            traj_mtime_ns: 0,
            traj_prior_enabled: true,
            voxel_resolution_override_m: 0.0,
        };
        crate::cache::save_to_file(&state, 1, &cache_path, &meta).expect("save");
        let (restored, _) = crate::cache::load_from_file(&cache_path, &meta).expect("load");
        let _ = std::fs::remove_file(&cache_path);

        let qs = restored.query_surface.get().expect("cached query_surface");
        assert!(!qs.has_materialized_adjacency());
        let cfg = LtTopoGroundConfig {
            resolution: 0.20,
            max_snap_cells: 2,
            ..LtTopoGroundConfig::default()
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
        let state = PlannerState::from_occupied_test(
            occupied,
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
        let cfg = LtTopoGroundConfig {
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
        let live_box = LtTopoMetricRegion {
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
        let state = PlannerState::from_occupied_test(
            occupied,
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
        let cfg = LtTopoGroundConfig {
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
        let surface = state.query_surface();
        let a = pt(0.5 * 0.125, 0.5 * 0.125, 0.125);
        let b = pt(12.5 * 0.125, 7.5 * 0.125, 0.125);
        assert!(
            surface_chord_cost(&index, surface, a, b, 0.0, &cfg, BlockedRegions::new(&[]), None).is_none(),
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
        let state = PlannerState::from_occupied_test(
            occupied,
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
        let cfg = LtTopoGroundConfig {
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
        let cliff_state = PlannerState::from_occupied_test(
            cliff_occ,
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
        let c_surf = cliff_state.query_surface();
        let cliff_cfg = LtTopoGroundConfig {
            resolution: 0.10,
            robot_radius: 0.05,
            body_height: 0.40,
            max_step: 0.24,
            max_slope: 0.68,
            ..LtTopoGroundConfig::default()
        };
        assert!(
            surface_chord_cost(
                &c_idx,
                c_surf,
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
        let state = PlannerState::from_occupied_test(
            occupied,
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
        let cfg = LtTopoGroundConfig {
            resolution: 0.20,
            robot_radius: 0.20,
            max_snap_cells: 3,
            smooth: 1,
            ..LtTopoGroundConfig::default()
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
        let state = PlannerState::from_pcd_bytes_with_metric_test(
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
            0.0,
        )
        .unwrap();
        let cfg = LtTopoGroundConfig {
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
        let surface = state.query_surface();
        let p0 = cell_surface_point(surface, SurfaceCell::new(0, 0, -1), cfg.resolution);
        let p1 = cell_surface_point(surface, SurfaceCell::new(1, 0, 0), cfg.resolution);
        let p2 = cell_surface_point(surface, SurfaceCell::new(2, 0, 1), cfg.resolution);
        let empty = BlockedRegions::new(&[]);
        assert!(surface_chord_cost(&index, surface, p0, p1, 0.0, &cfg, empty, None).is_some());
        assert!(surface_chord_cost(&index, surface, p1, p2, 0.0, &cfg, empty, None).is_none());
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
        let state = PlannerState::from_pcd_bytes_with_metric_test(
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
            0.0,
        )
        .expect("build 20m smooth ramp PCD state");
        assert!(state.query_surface.get().unwrap().surface_z().is_some());

        let cfg = LtTopoGroundConfig {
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
        let state = PlannerState::from_pcd_bytes_with_metric_test(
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
            0.0,
        )
        .expect("build noisy 0.10 m corridor");
        let cfg = LtTopoGroundConfig {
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

    // A goal inside a blocked region's robot_radius margin whose cell center is clear
    // must stop at the clear cell center rather than appending a margin-violating endpoint.
    #[test]
    fn goal_in_blocked_margin_stops_clear() {
        let mut occupied = Vec::new();
        for x in 0..=15 {
            for y in 0..=6 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
        let state = PlannerState::from_occupied_test(
            occupied,
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 1,
                max_link_cells: 1,
                wall_clearance_cells: 0,
                ..GraphConfig::default()
            },
        );
        // Cell (10, 3, 0) spans x=[2.00, 2.20] with center x=2.10; inflated min.x is 2.15,
        // so the cell center is clear while goal x=2.18 sits inside robot_radius margin.
        let region = LtTopoMetricRegion {
            min: pt(2.40, 0.00, 0.00),
            max: pt(3.00, 1.40, 1.00),
        };
        let start = pose(0.50, 0.70, 0.20);
        let goal = pose(2.18, 0.70, 0.20);
        for smooth in [0u8, 1u8] {
            let cfg = LtTopoGroundConfig {
                resolution: 0.20,
                robot_radius: 0.25,
                body_height: 0.60,
                max_step: 0.25,
                max_slope: 0.0,
                z_tolerance: 0.40,
                max_snap_cells: 2,
                max_iterations: 50_000,
                smooth,
            };
            let route = state
                .query_ground(start, goal, cfg, &[region], || false)
                .unwrap_or_else(|e| panic!("smooth={smooth}: expected clear terminal route, got {e:?}"));
            let tail = route.last().unwrap().point;
            assert!(
                !region_blocks_segment(region, tail, tail, cfg.robot_radius, cfg.body_height),
                "smooth={smooth}: terminal waypoint {tail:?} violated robot_radius margin"
            );
            for w in route.windows(2) {
                assert!(
                    !region_blocks_segment(
                        region,
                        w[0].point,
                        w[1].point,
                        cfg.robot_radius,
                        cfg.body_height,
                    ),
                    "smooth={smooth}: segment {:?} -> {:?} violated robot_radius margin",
                    w[0].point,
                    w[1].point
                );
            }
            assert!(
                (tail.x - 2.10).abs() <= 1e-4,
                "smooth={smooth}: expected terminal x=2.10 cell center, got {}",
                tail.x
            );
        }
    }

    // L-shaped corridor with a 90 deg corner gets rounded by Bezier fillets without clipping
    // the inner wall or exceeding hard wall clearance.
    #[test]
    fn bezier_fillet_rounds_l_corridor_corner() {
        let mut occupied = Vec::new();
        for x in 0..=24 {
            for y in 0..=24 {
                occupied.push(SurfaceCell::new(x, y, 0));
                let in_arm1 = (2..=18).contains(&x) && (2..=10).contains(&y);
                let in_arm2 = (10..=18).contains(&x) && (2..=22).contains(&y);
                if !in_arm1 && !in_arm2 {
                    for z in 1..=5 {
                        occupied.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        let state = PlannerState::from_occupied_test(
            occupied,
            SurfaceConfig { clearance_cells: 3, ..SurfaceConfig::default() },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                wall_buffer_cells: 2,
                wall_buffer_weight: 0.5,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let cfg = LtTopoGroundConfig {
            resolution: 0.20,
            robot_radius: 0.20,
            body_height: 0.60,
            smooth: 1,
            ..LtTopoGroundConfig::default()
        };
        let route = state
            .query_ground(pose(0.7, 1.3, 0.20), pose(2.9, 4.1, 0.20), cfg, &[], || false)
            .expect("L-corridor route");
        assert!(route.len() >= 4, "expected filleted corner waypoints, got {}", route.len());
        let max_turn = route
            .windows(3)
            .map(|w| xy_turn_deg(w[0].point, w[1].point, w[2].point))
            .fold(0.0_f64, f64::max);
        assert!(
            max_turn < 35.0,
            "expected smooth Bezier corner (< 35 deg per turn), got max_turn={max_turn:.1} deg"
        );
        let surf = state.query_surface();
        let idx = state.geometry_index.get().unwrap();
        for wp in &route {
            let (_, si) = column_ground_surface_indexed(idx, surf, wp.point, 0.20, 0.40)
                .expect("fillet waypoint must stay on surface");
            assert!(surf.allowed(si), "fillet waypoint must stay in allowed clearance zone");
        }
    }

    // Sub-voxel goal sitting slightly behind its own voxel center must not emit a >90 deg
    // endpoint overshoot hook on a sloped ramp/stair approach.
    #[test]
    fn goal_same_voxel_hook_collapsed() {
        let mut occupied = Vec::new();
        for x in 0..=20 {
            for y in 0..=10 {
                let z = if x < 10 { 0 } else { (x - 10) / 2 };
                occupied.push(SurfaceCell::new(x, y, z));
            }
        }
        let state = PlannerState::from_occupied_test(
            occupied,
            SurfaceConfig { clearance_cells: 3, ..SurfaceConfig::default() },
            GraphConfig {
                node_spacing_cells: 1,
                max_link_cells: 1,
                wall_clearance_cells: 0,
                max_step_cells: 2,
                ..GraphConfig::default()
            },
        );
        let cfg = LtTopoGroundConfig {
            resolution: 0.10,
            robot_radius: 0.20,
            body_height: 0.60,
            max_step: 0.25,
            max_slope: 0.85,
            smooth: 1,
            ..LtTopoGroundConfig::default()
        };
        // Goal cell (16, 5) has center (1.65, 0.55); exact goal (1.615, 0.55) lies 3.5 cm
        // back along the approach inside the same voxel.
        let route = state
            .query_ground(pose(0.25, 0.55, 0.10), pose(1.615, 0.55, 0.40), cfg, &[], || false)
            .expect("ramp route");
        let max_turn = route
            .windows(3)
            .map(|w| xy_turn_deg(w[0].point, w[1].point, w[2].point))
            .fold(0.0_f64, f64::max);
        assert!(
            max_turn < 45.0,
            "same-voxel goal must not create an overshoot hook, got max_turn={max_turn:.1} deg, route={route:?}"
        );
    }
}
