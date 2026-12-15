//! Ground-hugging global path query with unified query-time region masking.
//!
//! Outputs exact floor-top `ground_z = (cell.z + 1) * resolution` poses without
//! any `support_height_m` body-height lifting. Both operator `no_go` zones and
//! `NavFsm` temporary blockage boxes share one query-time `blocked_regions`
//! filter so map construction and smoothing remain free of policy coupling and
//! runtime edits take effect without reloading the PCD or rebuilding the graph.

use crate::fast_grid::ColumnGrid;
use crate::query::{self, Budget, FastEdgePolicy, QueryError, QueryStage};
use crate::route_check::{Index, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{PlannerState, SurfaceCell};

const EPS: f64 = 1e-6;
const SMOOTH_SPACING_CELLS: f64 = 2.0;
const SMOOTH_ITERS: u32 = 30;
const SMOOTH_ALPHA: f64 = 0.25;
const SMOOTH_WALL_GAIN: f64 = 0.25;
const SMOOTH_MAX_STEP_CELLS: f64 = 0.5;
const CONVERGED_MOVE_M: f64 = 1e-3;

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
    /// Nonzero applies built-in ground-hugging string-pulling smoothing.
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

fn any_region_blocks(
    regions: &[LtMlsMetricRegion],
    a: LtMlsPoint,
    b: LtMlsPoint,
    radius: f64,
    body_height: f64,
) -> bool {
    regions
        .iter()
        .any(|&r| region_blocks_segment(r, a, b, radius, body_height))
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
fn cell_ground_point(cell: SurfaceCell, resolution: f64) -> LtMlsPoint {
    LtMlsPoint {
        x: (cell.x as f64 + 0.5) * resolution,
        y: (cell.y as f64 + 0.5) * resolution,
        z: (cell.z as f64 + 1.0) * resolution,
    }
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

fn cell_step_and_slope_ok(
    surface: &query::Surface,
    a: SurfaceCell,
    b: SurfaceCell,
    config: &LtMlsGroundConfig,
    step_limit: f64,
) -> bool {
    let res = config.resolution;
    if surface.surface_z().is_some() {
        let za = surface.cell_z_m_by_cell(a, res);
        let zb = surface.cell_z_m_by_cell(b, res);
        let rise_m = (zb - za).abs();
        if config.max_step > 0.0 && rise_m > step_limit + EPS {
            return false;
        }
        if a.z == b.z {
            return true;
        }
        let run_m = ((b.x - a.x) as f64).hypot((b.y - a.y) as f64) * res;
        return run_m > EPS && (config.max_slope <= 0.0 || rise_m <= config.max_slope * run_m + EPS);
    }
    if a.z == b.z {
        return true;
    }
    let ga = cell_ground_point(a, res);
    let gb = cell_ground_point(b, res);
    step_and_slope_ok_limit(ga, gb, config, step_limit)
}

fn column_torso_blocked(
    index: &Index,
    cx: i32,
    cy: i32,
    floor_top_cell: i32,
    clearance_cells: i32,
) -> bool {
    (1..=clearance_cells).any(|dz| index.is_occupied(SurfaceCell::new(cx, cy, floor_top_cell + dz)))
}

fn line_torso_clear(
    index: &Index,
    a: LtMlsPoint,
    b: LtMlsPoint,
    resolution: f64,
    body_height: f64,
) -> bool {
    let length = (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z);
    let step = 0.25 * resolution.max(1e-3);
    let samples = (length / step).ceil().max(1.0) as usize;
    let clearance_cells = ((body_height / resolution - 1e-9).ceil() as i32).max(1);
    let a_cx = (a.x / resolution).floor() as i32;
    let a_cy = (a.y / resolution).floor() as i32;
    let mut prev_cx = a_cx;
    let mut prev_cy = a_cy;
    for i in 1..=samples {
        let t = i as f64 / samples as f64;
        let x = a.x + t * (b.x - a.x);
        let y = a.y + t * (b.y - a.y);
        let z = a.z + t * (b.z - a.z);
        let cx = (x / resolution).floor() as i32;
        let cy = (y / resolution).floor() as i32;
        let floor_top_cell = floor_cell_z(z, resolution);
        if cx != prev_cx
            && cy != prev_cy
            && column_torso_blocked(index, prev_cx, cy, floor_top_cell, clearance_cells)
            && column_torso_blocked(index, cx, prev_cy, floor_top_cell, clearance_cells)
        {
            return false;
        }
        // Skip the raw endpoint's own cell so fine 0.25*res stepping does not self-block
        // snaps out of an occupied boundary cell; intermediate walls still fail.
        if i < samples
            && (cx != a_cx || cy != a_cy)
            && column_torso_blocked(index, cx, cy, floor_top_cell, clearance_cells)
        {
            return false;
        }
        prev_cx = cx;
        prev_cy = cy;
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn endpoint_connector_clear(
    index: &Index,
    surface: &query::Surface,
    raw_end: LtMlsPoint,
    surface_pt: LtMlsPoint,
    config: &LtMlsGroundConfig,
    step_cells: i32,
    step_limit: f64,
) -> bool {
    let res = config.resolution;
    if !line_torso_clear(index, raw_end, surface_pt, res, config.body_height) {
        return false;
    }
    let dx = surface_pt.x - raw_end.x;
    let dy = surface_pt.y - raw_end.y;
    let dz = surface_pt.z - raw_end.z;
    let run = dx.hypot(dy);
    let r = config.robot_radius.max(0.0);
    if run <= r + EPS {
        return true;
    }
    let step = 0.5 * res.max(1e-3);
    let samples = (run / step).ceil().max(1.0) as usize;
    for i in 1..samples {
        let t = i as f64 / samples as f64;
        if t * run <= r + EPS {
            continue;
        }
        let x = raw_end.x + t * dx;
        let y = raw_end.y + t * dy;
        let z = raw_end.z + t * dz;
        let floor_cz = floor_cell_z(z, res);
        if !torso_clear_at_surface(
            index,
            surface,
            x,
            y,
            floor_cz,
            config,
            step_cells,
            step_limit,
        ) {
            return false;
        }
    }
    true
}

#[derive(Clone, Copy)]
struct ChordMetrics {
    len: f64,
    cost: f64,
    rise: f64,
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

#[cfg(test)]
fn step_limits(config: &LtMlsGroundConfig) -> (f64, i32) {
    step_limits_for_surface(config, false)
}

#[inline]
fn smooth_wall_penalty_idx(surface: &query::Surface, idx: usize) -> f64 {
    let dist = surface.wall_at(idx);
    let cfg = surface.graph_config();
    let clearance = cfg.wall_clearance_cells.max(0) as f32;
    if dist + 1e-6 < clearance {
        return f64::INFINITY;
    }
    // Match the prepared graph's soft wall cost so a shortcut cannot silently
    // discard a configured preference for a wider opening.
    let buffer = cfg.wall_buffer_cells.max(0) as f32;
    let weight = cfg.wall_buffer_weight.max(0.0);
    if buffer > 0.0 && weight > 0.0 && dist < clearance + buffer {
        let depth = (1.0 - (dist - clearance).max(0.0) / buffer).clamp(0.0, 1.0);
        1.0 + f64::from(depth * weight)
    } else {
        1.0
    }
}

#[derive(Clone, Copy)]
struct ClearedDisk {
    x: f64,
    y: f64,
    floor_cz: i32,
    gx0: i32,
    gx1: i32,
    gy0: i32,
    gy1: i32,
}

#[derive(Clone, Copy)]
struct TorsoSpec<'a> {
    res: f64,
    inv_res: f64,
    r: f64,
    r_sq: f64,
    r_cells: i32,
    clearance_cells: i32,
    step_cells: i32,
    surface_z: Option<&'a [f32]>,
    step_limit: f32,
}

impl<'a> TorsoSpec<'a> {
    #[inline]
    fn from_config(
        config: &LtMlsGroundConfig,
        step_cells: i32,
        surface_z: Option<&'a [f32]>,
        step_limit: f32,
    ) -> Self {
        let res = config.resolution;
        let r = config.robot_radius.max(0.0);
        Self {
            res,
            inv_res: 1.0 / res,
            r,
            r_sq: r * r + EPS,
            r_cells: (r / res).ceil() as i32,
            clearance_cells: ((config.body_height / res - 1e-9).ceil() as i32).max(1),
            step_cells,
            surface_z,
            step_limit,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn torso_clear_checked_spec(
    index: &Index,
    x: f64,
    y: f64,
    cx: i32,
    cy: i32,
    floor_cz: i32,
    spec: &TorsoSpec<'_>,
    prev: Option<ClearedDisk>,
) -> Option<ClearedDisk> {
    let top_gz = floor_cz + spec.clearance_cells;

    // Exact O(1) open-floor clearance certificate BEFORE computing disk cell bounds:
    // for any `x in [cx*res, (cx+1)*res)` and `r_cells = ceil(r/res)`, every disk column lies
    // strictly inside `[cx - r_cells ..= cx + r_cells] x [cy - r_cells ..= cy + r_cells]`.
    let mut zm_band: Option<(&crate::route_check::OccZMask, u64)> = None;
    if let Some(zm) = index.occ_z_mask() {
        let band_lo = (floor_cz + 1).max(zm.min_z);
        let band_hi = top_gz.min(zm.max_z);
        if band_lo > band_hi {
            return Some(ClearedDisk {
                x,
                y,
                floor_cz,
                gx0: cx - spec.r_cells,
                gx1: cx + spec.r_cells,
                gy0: cy - spec.r_cells,
                gy1: cy + spec.r_cells,
            });
        }
        let lo_b = (band_lo - zm.min_z) as u32;
        let hi_b = (band_hi - zm.min_z) as u32;
        let band_mask = (u64::MAX >> (63 - (hi_b - lo_b))) << lo_b;
        zm_band = Some((zm, band_mask));
        let ix = cx - zm.min_x;
        let iy = cy - zm.min_y;
        if ix >= 0 && (ix as usize) < zm.width && iy >= 0 && (iy as usize) < zm.height {
            let slot = (iy as usize) * zm.width + (ix as usize);
            let clear = if spec.r_cells <= 1 {
                (zm.dilated1[slot] & band_mask) == 0
            } else if spec.r_cells <= 2 {
                (zm.dilated2[slot] & band_mask) == 0
            } else if spec.r_cells <= 3 {
                (zm.dilated3[slot] & band_mask) == 0
            } else {
                false
            };
            if clear {
                return Some(ClearedDisk {
                    x,
                    y,
                    floor_cz,
                    gx0: cx - spec.r_cells,
                    gx1: cx + spec.r_cells,
                    gy0: cy - spec.r_cells,
                    gy1: cy + spec.r_cells,
                });
            }
        }
    }

    let res = spec.res;
    let r = spec.r;
    let r_sq = spec.r_sq;
    let step_cells = spec.step_cells;
    let gx0 = ((x - r) * spec.inv_res).floor() as i32;
    let gx1 = ((x + r) * spec.inv_res).floor() as i32;
    let gy0 = ((y - r) * spec.inv_res).floor() as i32;
    let gy1 = ((y + r) * spec.inv_res).floor() as i32;
    if let Some((zm, band_mask)) = zm_band {
        // Tight exact 3x3 certificate when the actual metric disk stays inside [cx-1..=cx+1] x [cy-1..=cy+1].
        if gx0 >= cx - 1 && gx1 <= cx + 1 && gy0 >= cy - 1 && gy1 <= cy + 1 {
            let ix = cx - zm.min_x;
            let iy = cy - zm.min_y;
            if ix >= 0 && (ix as usize) < zm.width && iy >= 0 && (iy as usize) < zm.height {
                let slot = (iy as usize) * zm.width + (ix as usize);
                if (zm.dilated1[slot] & band_mask) == 0 {
                    return Some(ClearedDisk {
                        x,
                        y,
                        floor_cz,
                        gx0,
                        gx1,
                        gy0,
                        gy1,
                    });
                }
            }
        }
    }
    let surface_z = spec.surface_z;
    let step_limit = spec.step_limit;
    let floor_z_m = surface_z.filter(|_| step_limit > 0.0).and_then(|sz| {
        index.surface_entries(cx, cy).and_then(|entries| {
            entries
                .iter()
                .find_map(|&(z, idx)| (z == floor_cz).then(|| sz[idx as usize]))
        })
    });
    let reuse = prev.filter(|d| d.floor_cz == floor_cz);

    #[inline(always)]
    fn metric_hop_ok(
        cur_z_m: Option<f32>,
        nb_idx: u32,
        surface_z: Option<&[f32]>,
        step_limit: f32,
    ) -> bool {
        match (cur_z_m, surface_z) {
            (Some(za), Some(sz)) if step_limit > 0.0 => {
                (sz[nb_idx as usize] - za).abs() <= step_limit + 1e-4
            }
            _ => true,
        }
    }

    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn column_blocked(
        index: &Index,
        occ_levels: &[i32],
        gx: i32,
        gy: i32,
        cx: i32,
        cy: i32,
        floor_cz: i32,
        floor_z_m: Option<f32>,
        top_gz: i32,
        step_cells: i32,
        surface_z: Option<&[f32]>,
        step_limit: f32,
    ) -> bool {
        let mut hit_above_floor = false;
        for &gz in occ_levels {
            if gz > top_gz {
                break;
            }
            if gz > floor_cz {
                hit_above_floor = true;
                break;
            }
        }
        if !hit_above_floor {
            return false;
        }
        if gx == cx && gy == cy {
            return true;
        }
        #[allow(clippy::too_many_arguments)]
        fn stepped_surface_reachable(
            index: &Index,
            cx: i32,
            cy: i32,
            gx: i32,
            gy: i32,
            floor_cz: i32,
            floor_z_m: Option<f32>,
            target_cz: i32,
            target_idx: u32,
            hop: i32,
            step_cells: i32,
            surface_z: Option<&[f32]>,
            step_limit: f32,
        ) -> bool {
            let mut cur_z = floor_cz;
            let mut cur_z_m = floor_z_m;
            let dx = gx - cx;
            let dy = gy - cy;
            let half = hop / 2;
            for k in 1..hop {
                let ix = cx + (dx * k + if dx >= 0 { half } else { -half }) / hop;
                let iy = cy + (dy * k + if dy >= 0 { half } else { -half }) / hop;
                let Some(mid_levels) = index.surface_entries(ix, iy) else {
                    return false;
                };
                let mut next_z: Option<(i32, u32, i32)> = None;
                for &(mz, m_idx) in mid_levels {
                    if (mz - cur_z).abs() <= step_cells
                        && metric_hop_ok(cur_z_m, m_idx, surface_z, step_limit)
                    {
                        let rem = (target_cz - mz).abs();
                        if next_z.is_none_or(|(_, _, br)| rem < br) {
                            next_z = Some((mz, m_idx, rem));
                        }
                    }
                }
                let Some((mz, m_idx, _)) = next_z else {
                    return false;
                };
                cur_z = mz;
                cur_z_m = surface_z.map(|sz| sz[m_idx as usize]);
            }
            (target_cz - cur_z).abs() <= step_cells
                && metric_hop_ok(cur_z_m, target_idx, surface_z, step_limit)
        }
        let hop = (gx - cx).abs().max((gy - cy).abs()).max(1);
        let max_dz = step_cells.saturating_mul(hop);
        let local_floor = index
            .surface_entries(gx, gy)
            .and_then(|levels| {
                let mut best: Option<(i32, i32)> = None;
                for &(z, nb_idx) in levels {
                    let d = (z - floor_cz).abs();
                    if d <= max_dz
                        && best.is_none_or(|(_, bd)| d < bd)
                        && ((d <= step_cells
                            && metric_hop_ok(floor_z_m, nb_idx, surface_z, step_limit))
                            || (hop > 1
                                && stepped_surface_reachable(
                                    index,
                                    cx,
                                    cy,
                                    gx,
                                    gy,
                                    floor_cz,
                                    floor_z_m,
                                    z,
                                    nb_idx,
                                    hop,
                                    step_cells,
                                    surface_z,
                                    step_limit,
                                )))
                    {
                        best = Some((z, d));
                    }
                }
                best
            })
            .map_or(floor_cz, |(nb_cz, _)| nb_cz.max(floor_cz));
        for &gz in occ_levels {
            if gz > top_gz {
                break;
            }
            if gz > local_floor {
                return true;
            }
        }
        false
    }

    // Hoist dense ColumnGrid metadata and clamp disk bounds once outside the loops.
    if let ColumnGrid::Dense {
        min_x,
        min_y,
        width,
        height,
        starts,
        lens,
        values,
    } = index.occupied_grid()
    {
        let min_x = *min_x;
        let min_y = *min_y;
        let width = *width;
        let height = *height;
        if width == 0 || height == 0 {
            return Some(ClearedDisk {
                x,
                y,
                floor_cz,
                gx0,
                gx1,
                gy0,
                gy1,
            });
        }
        let y_lo_clamped = gy0.max(min_y);
        let y_hi_clamped = gy1.min(min_y + height as i32 - 1);
        let x_lo_clamped = gx0.max(min_x);
        let x_hi_clamped = gx1.min(min_x + width as i32 - 1);
        for gy in y_lo_clamped..=y_hi_clamped {
            let y_lo = gy as f64 * res;
            let y_hi = y_lo + res;
            let dy = (y_lo - y).max(0.0).max(y - y_hi);
            let dy_sq = dy * dy;
            if dy_sq > r_sq {
                continue;
            }
            let x_rem_sq = r_sq - dy_sq;
            let prev_dy_sq = reuse.and_then(|d| {
                (gy >= d.gy0 && gy <= d.gy1).then(|| {
                    let pdy = (y_lo - d.y).max(0.0).max(d.y - y_hi);
                    pdy * pdy
                })
            });
            let row_slot = (gy - min_y) as usize * width;
            for gx in x_lo_clamped..=x_hi_clamped {
                let slot = row_slot + (gx - min_x) as usize;
                // One-cycle O(1) bitmask skip when the column has zero occupied voxels in
                // `(floor_cz, top_gz]`, avoiding indirect `lens`/`starts`/`values` DRAM fetches.
                if let Some((zm, band_mask)) = zm_band {
                    if (zm.raw[slot] & band_mask) == 0 {
                        continue;
                    }
                }
                let len = lens[slot] as usize;
                if len == 0 {
                    continue;
                }
                let start = starts[slot] as usize;
                let occ_levels = &values[start..start + len];
                if zm_band.is_none() {
                    let has_band_hit = if len == 1 {
                        let z0 = occ_levels[0];
                        z0 > floor_cz && z0 <= top_gz
                    } else if len == 2 {
                        let z0 = occ_levels[0];
                        let z1 = occ_levels[1];
                        (z0 > floor_cz && z0 <= top_gz) || (z1 > floor_cz && z1 <= top_gz)
                    } else if occ_levels[len - 1] <= floor_cz || occ_levels[0] > top_gz {
                        false
                    } else {
                        let mut found = false;
                        for &gz in occ_levels {
                            if gz > top_gz {
                                break;
                            }
                            if gz > floor_cz {
                                found = true;
                                break;
                            }
                        }
                        found
                    };
                    if !has_band_hit {
                        continue;
                    }
                }
                let x_lo = gx as f64 * res;
                let x_hi = x_lo + res;
                let dx = (x_lo - x).max(0.0).max(x - x_hi);
                if dx * dx > x_rem_sq {
                    continue;
                }
                if let (Some(d), Some(pdy_sq)) = (reuse, prev_dy_sq) {
                    if gx >= d.gx0 && gx <= d.gx1 {
                        let pdx = (x_lo - d.x).max(0.0).max(d.x - x_hi);
                        if pdx * pdx + pdy_sq <= r_sq {
                            continue;
                        }
                    }
                }
                if column_blocked(
                    index,
                    occ_levels,
                    gx,
                    gy,
                    cx,
                    cy,
                    floor_cz,
                    floor_z_m,
                    top_gz,
                    step_cells,
                    surface_z,
                    step_limit,
                ) {
                    return None;
                }
            }
        }
    } else {
        for gy in gy0..=gy1 {
            let y_lo = gy as f64 * res;
            let y_hi = y_lo + res;
            let dy = (y_lo - y).max(0.0).max(y - y_hi);
            let dy_sq = dy * dy;
            if dy_sq > r_sq {
                continue;
            }
            let x_rem_sq = r_sq - dy_sq;
            let prev_dy_sq = reuse.and_then(|d| {
                (gy >= d.gy0 && gy <= d.gy1).then(|| {
                    let pdy = (y_lo - d.y).max(0.0).max(d.y - y_hi);
                    pdy * pdy
                })
            });
            for gx in gx0..=gx1 {
                let x_lo = gx as f64 * res;
                let x_hi = x_lo + res;
                let dx = (x_lo - x).max(0.0).max(x - x_hi);
                if dx * dx > x_rem_sq {
                    continue;
                }
                if let (Some(d), Some(pdy_sq)) = (reuse, prev_dy_sq) {
                    if gx >= d.gx0 && gx <= d.gx1 {
                        let pdx = (x_lo - d.x).max(0.0).max(d.x - x_hi);
                        if pdx * pdx + pdy_sq <= r_sq {
                            continue;
                        }
                    }
                }
                let Some(occ_levels) = index.occupied_levels(gx, gy) else {
                    continue;
                };
                if column_blocked(
                    index,
                    occ_levels,
                    gx,
                    gy,
                    cx,
                    cy,
                    floor_cz,
                    floor_z_m,
                    top_gz,
                    step_cells,
                    surface_z,
                    step_limit,
                ) {
                    return None;
                }
            }
        }
    }
    Some(ClearedDisk {
        x,
        y,
        floor_cz,
        gx0,
        gx1,
        gy0,
        gy1,
    })
}

#[cfg(test)]
fn torso_clear_at(
    index: &Index,
    x: f64,
    y: f64,
    floor_cz: i32,
    config: &LtMlsGroundConfig,
    step_cells: i32,
) -> bool {
    let spec = TorsoSpec::from_config(config, step_cells, None, 0.0);
    let cx = (x / spec.res).floor() as i32;
    let cy = (y / spec.res).floor() as i32;
    torso_clear_checked_spec(index, x, y, cx, cy, floor_cz, &spec, None).is_some()
}

#[allow(clippy::too_many_arguments)]
fn torso_clear_at_surface(
    index: &Index,
    surface: &query::Surface,
    x: f64,
    y: f64,
    floor_cz: i32,
    config: &LtMlsGroundConfig,
    step_cells: i32,
    step_limit: f64,
) -> bool {
    let lim = if config.max_step > 0.0 {
        step_limit as f32
    } else {
        0.0
    };
    let spec = TorsoSpec::from_config(config, step_cells, surface.surface_z(), lim);
    let cx = (x / spec.res).floor() as i32;
    let cy = (y / spec.res).floor() as i32;
    torso_clear_checked_spec(index, x, y, cx, cy, floor_cz, &spec, None).is_some()
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
fn chord_metrics(
    index: &Index,
    surface: &query::Surface,
    a: LtMlsPoint,
    b: LtMlsPoint,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
) -> Option<ChordMetrics> {
    chord_metrics_with_cost(index, surface, a, b, config, blocked_regions, None)
}

#[allow(clippy::too_many_arguments)]
fn chord_metrics_with_cost(
    index: &Index,
    surface: &query::Surface,
    a: LtMlsPoint,
    b: LtMlsPoint,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
) -> Option<ChordMetrics> {
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let spec = TorsoSpec::from_config(
        config,
        step_cells,
        surface.surface_z(),
        if config.max_step > 0.0 {
            step_tol as f32
        } else {
            0.0
        },
    );
    chord_metrics_spec(
        index,
        surface,
        a,
        b,
        config,
        blocked_regions,
        step_tol,
        &spec,
        cost_scale,
    )
}

#[allow(clippy::too_many_arguments)]
fn chord_metrics_spec(
    index: &Index,
    surface: &query::Surface,
    a: LtMlsPoint,
    b: LtMlsPoint,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    _step_tol: f64,
    spec: &TorsoSpec,
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
) -> Option<ChordMetrics> {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let dz = b.z - a.z;
    let run = dx.hypot(dy);
    let rise_end = dz.abs();
    let len = run.hypot(rise_end);
    if len <= EPS {
        return Some(ChordMetrics {
            len: 0.0,
            cost: 0.0,
            rise: 0.0,
        });
    }
    if run <= EPS {
        return None;
    }
    let res = config.resolution;
    let has_surface_z = surface.surface_z().is_some();
    let has_metric_z = surface.has_metric_z();
    let (step_tol, step_cells) = step_limits_for_surface(config, has_metric_z);
    let coarse_metric = has_surface_z && config.max_step > 0.0 && res > step_tol - EPS;
    if config.max_slope > 0.0 && rise_end > config.max_slope * run + EPS {
        return None;
    }
    if run <= 1.5 * res + EPS && config.max_step > 0.0 {
        let eff_rise = if has_surface_z {
            let dev_end = step_tol + 0.5 * res;
            match (
                column_ground_surface_indexed(index, surface, a, res, dev_end),
                column_ground_surface_indexed(index, surface, b, res, dev_end),
            ) {
                (Some((_, ia)), Some((_, ib))) => {
                    (surface.cell_z_m(ib, res) - surface.cell_z_m(ia, res)).abs()
                }
                _ => rise_end,
            }
        } else {
            rise_end
        };
        if eff_rise > step_tol + EPS {
            return None;
        }
    }
    if any_region_blocks(blocked_regions, a, b, config.robot_radius, config.body_height) {
        return None;
    }
    let samples = ((run / res) * 2.0).ceil().max(1.0) as usize;
    let inv_samples = 1.0 / (samples as f64);
    let dlen = len * inv_samples;
    let is_flat = rise_end <= EPS;
    // Keep every intermediate sample glued within 1 voxel (+5 cm) of observed
    // surface tops so chords never float across concave floor-to-stair corners.
    let dev_tol = (res + 0.05).min(step_tol + 0.5 * res);
    let clear_wall_thresh = {
        let cfg = surface.graph_config();
        let clearance = cfg.wall_clearance_cells.max(0) as f32;
        let buffer = cfg.wall_buffer_cells.max(0) as f32;
        clearance + buffer
    };
    let flat_tiles = if is_flat && cost_scale.is_none() {
        surface.flat_tiles()
    } else {
        None
    };
    let occ_z_mask = if flat_tiles.is_some() {
        index.occ_z_mask()
    } else {
        None
    };

    // O(1) exact single-tile certificate for short flat chords (e.g. elastic-smoothing legs)
    // whose convex segment lies entirely inside one uniform open 8x8 tile.
    if let Some(ft) = flat_tiles {
        let tx_a = ((a.x * spec.inv_res).floor() as i32).div_euclid(8);
        let ty_a = ((a.y * spec.inv_res).floor() as i32).div_euclid(8);
        let tx_b = ((b.x * spec.inv_res).floor() as i32).div_euclid(8);
        let ty_b = ((b.y * spec.inv_res).floor() as i32).div_euclid(8);
        if tx_a == tx_b && ty_a == ty_b {
            if let Some((tile_z, min_wall)) = ft.uniform_level_at(tx_a, ty_a, a.z, res, dev_tol) {
                if min_wall >= clear_wall_thresh {
                    let top_gz = tile_z + spec.clearance_cells;
                    let torso_ok = match occ_z_mask {
                        None => matches!(index.occupied_grid(), ColumnGrid::Empty),
                        Some(zm) => {
                            let band_lo = (tile_z + 1).max(zm.min_z);
                            let band_hi = top_gz.min(zm.max_z);
                            if band_lo > band_hi {
                                true
                            } else {
                                let lo_b = (band_lo - zm.min_z) as u32;
                                let hi_b = (band_hi - zm.min_z) as u32;
                                let band_mask = (u64::MAX >> (63 - (hi_b - lo_b))) << lo_b;
                                zm.tile_clear(tx_a, ty_a, band_mask, spec.r_cells)
                            }
                        }
                    };
                    if torso_ok {
                        return Some(ChordMetrics {
                            len,
                            cost: len,
                            rise: 0.0,
                        });
                    }
                }
            }
        }
    }

    // Fast exact rejection: every valid chord must have clear ground, wall clearance,
    // and torso headroom at its midpoint (and quarter points for long chords).
    if samples >= 6 {
        let probes: &[usize] = if samples >= 12 {
            &[samples / 2, samples / 4, (3 * samples) / 4]
        } else {
            &[samples / 2]
        };
        for &pk in probes {
            let t = pk as f64 / samples as f64;
            let px = a.x + t * dx;
            let py = a.y + t * dy;
            let pz = a.z + t * dz;
            let cx = (px * spec.inv_res).floor() as i32;
            let cy = (py * spec.inv_res).floor() as i32;
            let (cell, idx) =
                column_ground_surface_at_col(index, surface, cx, cy, pz, res, dev_tol)?;
            if !smooth_wall_penalty_idx(surface, idx).is_finite()
                || torso_clear_checked_spec(index, px, py, cx, cy, cell.z, spec, None).is_none()
            {
                return None;
            }
        }
    }
    let mut last_col = (i32::MIN, i32::MIN);
    let mut prev_cz: Option<i32> = None;
    let mut prev_idx: Option<usize> = None;
    let mut prev_disk: Option<ClearedDisk> = None;
    let mut last_riser: Option<(i32, i32, i32, i32)> = None;
    let mut prev_riser: Option<(i32, i32, i32)> = None;
    let mut cost = 0.0_f64;
    let mut total_rise = 0.0_f64;
    let mut pen = 1.0_f64;

    let graph_max_slope = f64::from(surface.graph_config().max_slope.max(0.0));
    let flat_tiles = if samples >= 6 && !coarse_metric { flat_tiles } else { None };
    let occ_z_mask = if flat_tiles.is_some() { occ_z_mask } else { None };

    let mut k = 0usize;
    while k <= samples {
        let t = k as f64 / samples as f64;
        let px = a.x + t * dx;
        let py = a.y + t * dy;
        let pz = a.z + t * dz;
        let cx = (px / res).floor() as i32;
        let cy = (py / res).floor() as i32;
        if (cx, cy) != last_col {
            if let Some(ft) = flat_tiles {
                let tx = cx.div_euclid(8);
                let ty = cy.div_euclid(8);
                if let Some((tile_z, min_wall)) = ft.uniform_level_at(tx, ty, pz, res, dev_tol) {
                    if min_wall >= clear_wall_thresh {
                        let top_gz = tile_z + spec.clearance_cells;
                        let torso_ok = match occ_z_mask {
                            None => matches!(index.occupied_grid(), ColumnGrid::Empty),
                            Some(zm) => {
                                let band_lo = (tile_z + 1).max(zm.min_z);
                                let band_hi = top_gz.min(zm.max_z);
                                if band_lo > band_hi {
                                    true
                                } else {
                                    let lo_b = (band_lo - zm.min_z) as u32;
                                    let hi_b = (band_hi - zm.min_z) as u32;
                                    let band_mask = (u64::MAX >> (63 - (hi_b - lo_b))) << lo_b;
                                    zm.tile_clear(tx, ty, band_mask, spec.r_cells)
                                }
                            }
                        };
                        if torso_ok && (!has_surface_z || prev_cz.is_none_or(|p| p == tile_z)) {
                            if let Some(prev) = prev_cz {
                                let diff = (tile_z - prev).abs();
                                if diff > step_cells {
                                    return None;
                                }
                                total_rise += diff as f64 * res;
                            }
                            prev_cz = Some(tile_z);
                            pen = 1.0;

                            let wx0 = (tx << 3) as f64 * res;
                            let wx1 = ((tx + 1) << 3) as f64 * res;
                            let wy0 = (ty << 3) as f64 * res;
                            let wy1 = ((ty + 1) << 3) as f64 * res;
                            let tx_exit = if dx > 1e-12 {
                                (wx1 - a.x) / dx
                            } else if dx < -1e-12 {
                                (wx0 - a.x) / dx
                            } else {
                                1.0
                            };
                            let ty_exit = if dy > 1e-12 {
                                (wy1 - a.y) / dy
                            } else if dy < -1e-12 {
                                (wy0 - a.y) / dy
                            } else {
                                1.0
                            };
                            let t_exit = tx_exit.min(ty_exit).min(1.0);
                            let mut k_end =
                                ((t_exit * samples as f64).floor() as usize).clamp(k, samples);
                            let cx_lo = tx << 3;
                            let cx_hi = cx_lo + 7;
                            let cy_lo = ty << 3;
                            let cy_hi = cy_lo + 7;
                            let mut end_col = (cx, cy);
                            while k_end > k {
                                let te = k_end as f64 / samples as f64;
                                let ex = ((a.x + te * dx) / res).floor() as i32;
                                let ey = ((a.y + te * dy) / res).floor() as i32;
                                if ex >= cx_lo && ex <= cx_hi && ey >= cy_lo && ey <= cy_hi {
                                    end_col = (ex, ey);
                                    break;
                                }
                                k_end -= 1;
                            }
                            let counted = (k_end - k) + usize::from(k > 0);
                            cost += (counted as f64) * dlen;
                            last_col = end_col;
                            prev_idx = surface
                                .columns_arc()
                                .find_index(SurfaceCell::new(end_col.0, end_col.1, tile_z));
                            prev_disk = None;
                            k = k_end + 1;
                            continue;
                        }
                    }
                }
            }
            last_col = (cx, cy);
            let (cell, idx) =
                column_ground_surface_at_col(index, surface, cx, cy, pz, res, dev_tol)?;
            if let Some(prev) = prev_cz {
                let delta_z = cell.z - prev;
                let diff = delta_z.abs();
                if diff > step_cells {
                    return None;
                }
                if diff > 0 {
                    if graph_max_slope > 0.0 {
                        let sign = delta_z.signum();
                        // Enforce local multi-riser slope with 0.5-cell quantization slack
                        // (matching `adjacency::compile_stencil`) so quantized 2-cell risers
                        // on real 16 cm stairs pass while steeper cliffs/ramps are rejected.
                        match last_riser {
                            Some((lx, ly, lz, lsign)) if lsign == sign => {
                                let r1 = ((cx - lx) as f64).hypot((cy - ly) as f64);
                                if (diff as f64) > graph_max_slope * r1 + 0.5 + 1e-6 {
                                    return None;
                                }
                                if let Some((llx, lly, llz)) = prev_riser {
                                    let r2 = ((cx - llx) as f64).hypot((cy - lly) as f64);
                                    if ((cell.z - llz).abs() as f64)
                                        > graph_max_slope * r2 + 0.5 + 1e-6
                                    {
                                        return None;
                                    }
                                }
                                prev_riser = Some((lx, ly, lz));
                                last_riser = Some((cx, cy, cell.z, sign));
                            }
                            _ => {
                                if diff > 1
                                    && (diff as f64) * res
                                        > graph_max_slope * run + 0.5 * res + EPS
                                {
                                    return None;
                                }
                                prev_riser = None;
                                last_riser = Some((cx, cy, cell.z, sign));
                            }
                        }
                    }
                }
                if has_surface_z {
                    if let Some(p_idx) = prev_idx {
                        if diff > 0 || coarse_metric {
                            let m_rise =
                                (surface.cell_z_m(idx, res) - surface.cell_z_m(p_idx, res)).abs();
                            if config.max_step > 0.0 && m_rise > step_tol + EPS {
                                return None;
                            }
                            total_rise += m_rise;
                        }
                    } else {
                        total_rise += diff as f64 * res;
                    }
                } else if diff > 0 {
                    total_rise += diff as f64 * res;
                }
            }
            prev_cz = Some(cell.z);
            prev_idx = Some(idx);
            pen = smooth_wall_penalty_idx(surface, idx);
            if !pen.is_finite() {
                return None;
            }
            if let Some(scale_fn) = cost_scale {
                let surf_pt = [px, py, surface.cell_z_m(idx, res)];
                pen *= f64::from(scale_fn(surf_pt).max(1.0));
            }
            let disk =
                torso_clear_checked_spec(index, px, py, cx, cy, cell.z, spec, prev_disk)?;
            prev_disk = Some(disk);
        }
        if k > 0 {
            cost += pen * dlen;
        }
        k += 1;
    }
    let step_weight = f64::from(surface.graph_config().step_penalty_weight.max(0.0));
    Some(ChordMetrics {
        len,
        cost: cost + step_weight * total_rise,
        rise: total_rise,
    })
}

fn wall_push(
    index: &Index,
    surface: &query::Surface,
    p: LtMlsPoint,
    res: f64,
    dev_tol: f64,
) -> Option<(f64, f64)> {
    let cfg = surface.graph_config();
    let clearance = cfg.wall_clearance_cells.max(0) as f32;
    let buffer = cfg.wall_buffer_cells.max(0) as f32;
    if buffer <= 0.0 || cfg.wall_buffer_weight <= 0.0 {
        return None;
    }
    let outer = clearance + buffer;
    if let Some(ft) = surface.flat_tiles() {
        let tx = ((p.x / res).floor() as i32).div_euclid(8);
        let ty = ((p.y / res).floor() as i32).div_euclid(8);
        if let Some((_, min_wall)) = ft.uniform_level_at(tx, ty, p.z, res, dev_tol) {
            if min_wall >= outer {
                return None;
            }
        }
    }
    let (cell, idx) = column_ground_surface_indexed(index, surface, p, res, dev_tol)?;
    let d0 = surface.wall_at(idx);
    if d0 >= outer {
        return None;
    }
    let sample = |jx: i32, jy: i32| {
        column_ground_surface_at_col(index, surface, jx, jy, p.z, res, dev_tol)
            .map(|(_, nb_idx)| surface.wall_at(nb_idx))
            .unwrap_or(0.0)
    };
    let gx = f64::from(sample(cell.x + 1, cell.y) - sample(cell.x - 1, cell.y));
    let gy = f64::from(sample(cell.x, cell.y + 1) - sample(cell.x, cell.y - 1));
    let norm = gx.hypot(gy);
    if norm < 1e-6 {
        return None;
    }
    let depth = f64::from(((outer - d0) / buffer).clamp(0.0, 1.0));
    let step = SMOOTH_WALL_GAIN * depth * res;
    Some((gx / norm * step, gy / norm * step))
}

#[cfg(test)]
fn string_pull_3d(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    Ok(string_pull_3d_with_metrics(
        index,
        surface,
        route,
        config,
        blocked_regions,
        None,
        cancel,
    )?
    .0)
}

#[allow(clippy::too_many_arguments)]
fn string_pull_3d_with_metrics(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<(Vec<LtMlsPose>, Vec<Option<ChordMetrics>>), QueryError> {
    if route.len() <= 2 {
        let metrics = route
            .windows(2)
            .map(|w| {
                chord_metrics_with_cost(
                    index,
                    surface,
                    w[0].point,
                    w[1].point,
                    config,
                    blocked_regions,
                    cost_scale,
                )
            })
            .collect();
        return Ok((route.to_vec(), metrics));
    }
    let n = route.len();
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let spec = TorsoSpec::from_config(
        config,
        step_cells,
        surface.surface_z(),
        if config.max_step > 0.0 {
            step_tol as f32
        } else {
            0.0
        },
    );
    let mut prefix_len = vec![0.0_f64; n];
    let mut prefix_cost = vec![0.0_f64; n];
    let mut prefix_rise = vec![0.0_f64; n];
    let mut prefix_inf_cost = vec![0u32; n];
    let mut edge_metrics: Vec<Option<ChordMetrics>> = Vec::with_capacity(n - 1);
    for k in 1..n {
        let a = route[k - 1].point;
        let b = route[k].point;
        if let Some(m) = chord_metrics_spec(
            index,
            surface,
            a,
            b,
            config,
            blocked_regions,
            step_tol,
            &spec,
            cost_scale,
        ) {
            prefix_len[k] = prefix_len[k - 1] + m.len;
            prefix_cost[k] = prefix_cost[k - 1] + m.cost;
            prefix_rise[k] = prefix_rise[k - 1] + m.rise;
            prefix_inf_cost[k] = prefix_inf_cost[k - 1];
            edge_metrics.push(Some(m));
        } else {
            let d = (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z);
            prefix_len[k] = prefix_len[k - 1] + d;
            prefix_cost[k] = prefix_cost[k - 1];
            prefix_rise[k] = prefix_rise[k - 1] + (b.z - a.z).abs();
            prefix_inf_cost[k] = prefix_inf_cost[k - 1] + 1;
            edge_metrics.push(None);
        }
    }

    let res = config.resolution;
    let mut out = vec![route[0]];
    let mut seg_metrics: Vec<Option<ChordMetrics>> = Vec::new();
    let mut anchor = 0usize;
    while anchor + 1 < n {
        if cancel() {
            return Err(QueryError::Cancelled);
        }
        let a = route[anchor].point;
        let eval_chord = |j: usize| -> Option<ChordMetrics> {
            let b = route[j].point;
            let run = (b.x - a.x).hypot(b.y - a.y);
            let dz = (b.z - a.z).abs();
            if config.max_slope > 0.0 && dz > config.max_slope * run + EPS {
                return None;
            }
            let base_rise = prefix_rise[j] - prefix_rise[anchor];
            if dz > base_rise + res + 1e-3 {
                return None;
            }
            let base_len = prefix_len[j] - prefix_len[anchor];
            let chord_len = run.hypot(dz);
            if chord_len > base_len + 1e-5 {
                return None;
            }
            let base_cost = if prefix_inf_cost[j] > prefix_inf_cost[anchor] {
                f64::INFINITY
            } else {
                prefix_cost[j] - prefix_cost[anchor]
            };
            // `smooth_wall_penalty >= 1.0`, so `m.cost >= m.len == chord_len` always holds.
            if chord_len > base_cost + 1e-3 {
                return None;
            }
            let m = chord_metrics_spec(
                index,
                surface,
                a,
                b,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            )?;
            (m.len <= base_len + 1e-5
                && m.cost <= base_cost + 1e-3
                && m.rise <= base_rise + 1e-3)
                .then_some(m)
        };
        let mut best = anchor + 1;
        let mut best_metric = edge_metrics[anchor];
        if anchor + 2 < n {
            if let Some(m) = eval_chord(n - 1) {
                best = n - 1;
                best_metric = Some(m);
            } else if n - anchor <= 12 {
                for j in ((anchor + 2)..(n - 1)).rev() {
                    if let Some(m) = eval_chord(j) {
                        best = j;
                        best_metric = Some(m);
                        break;
                    }
                }
            } else {
                // Exponential gallop + binary search on the visible prefix, followed by a
                // bounded reverse probe for non-monotone shortcuts around concave bends.
                let mut lo = anchor + 1;
                let mut lo_metric = best_metric;
                let mut hi = n - 1;
                let mut step = 1usize;
                loop {
                    let cand = anchor + 1 + step;
                    if cand >= n - 1 {
                        break;
                    }
                    if let Some(m) = eval_chord(cand) {
                        lo = cand;
                        lo_metric = Some(m);
                        step = step.saturating_mul(2);
                    } else {
                        hi = cand;
                        break;
                    }
                }
                if lo == anchor + 1 {
                    for cand in (anchor + 3)..=(anchor + 4).min(n - 2) {
                        if let Some(m) = eval_chord(cand) {
                            lo = cand;
                            lo_metric = Some(m);
                            hi = n - 1;
                            let mut s = 2usize;
                            while lo + s < n - 1 {
                                if let Some(ms) = eval_chord(lo + s) {
                                    lo += s;
                                    lo_metric = Some(ms);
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
                    if let Some(m) = eval_chord(mid) {
                        lo = mid;
                        lo_metric = Some(m);
                    } else {
                        hi = mid;
                    }
                }
                best = lo;
                best_metric = lo_metric;
                if hi + 2 < n - 1 {
                    let span = (n - 1) - hi;
                    let stride = (span / 6).max(4);
                    let mut probe = (n - 1).saturating_sub(stride);
                    while probe > hi {
                        if let Some(pm) = eval_chord(probe) {
                            let mut plo = probe;
                            let mut plo_metric = Some(pm);
                            let mut phi = (probe + stride).min(n - 1);
                            while plo + 1 < phi {
                                let mid = plo + (phi - plo) / 2;
                                if let Some(m) = eval_chord(mid) {
                                    plo = mid;
                                    plo_metric = Some(m);
                                } else {
                                    phi = mid;
                                }
                            }
                            best = plo;
                            best_metric = plo_metric;
                            break;
                        }
                        if probe <= hi + stride {
                            break;
                        }
                        probe -= stride;
                    }
                }
            }
        }
        out.push(route[best]);
        seg_metrics.push(best_metric);
        anchor = best;
    }
    Ok((out, seg_metrics))
}

#[cfg(test)]
#[cfg(test)]
fn densify_3d(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
) -> Vec<LtMlsPose> {
    densify_3d_with_metrics(index, surface, route, &[], config, blocked_regions, None).0
}

#[allow(clippy::too_many_arguments)]
fn densify_3d_with_metrics(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    precomputed: &[Option<ChordMetrics>],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
) -> (Vec<LtMlsPose>, Vec<f64>, Vec<f64>) {
    let res = config.resolution;
    let spacing = SMOOTH_SPACING_CELLS * res;
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let spec = TorsoSpec::from_config(
        config,
        step_cells,
        surface.surface_z(),
        if config.max_step > 0.0 {
            step_tol as f32
        } else {
            0.0
        },
    );
    let dev_tol = step_tol + 0.5 * res;
    let mut out = Vec::with_capacity(route.len() * 2);
    let mut costs = Vec::with_capacity(route.len() * 2);
    let mut lens = Vec::with_capacity(route.len() * 2);
    let fallback_len = |a: LtMlsPoint, b: LtMlsPoint| {
        (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z)
    };
    let n_segs = route.len().saturating_sub(1);
    out.push(route[0]);
    for (seg_idx, w) in route.windows(2).enumerate() {
        let (a, b) = (w[0].point, w[1].point);
        let run = (b.x - a.x).hypot(b.y - a.y);
        let pre = precomputed.get(seg_idx).copied().flatten();
        let n = (run / spacing).ceil().max(1.0) as usize;
        // On long flat, wall-free segments (`cost == len`, `rise == 0`), keep the dead-straight
        // interior unsubdivided and place corner-fillet knots only within `4 * spacing` of
        // interior bends (endpoints 0 and n_segs are anchored and cannot move).
        let is_open_flat = cost_scale.is_none()
            && pre.is_some_and(|m| {
                m.rise <= EPS && (m.cost - m.len).abs() <= 1e-6 && (a.z - b.z).abs() <= EPS
            });
        if is_open_flat && n > 2 {
            let bend_start = seg_idx > 0;
            let bend_end = seg_idx + 1 < n_segs;
            if !bend_start && !bend_end {
                let m = pre.unwrap();
                out.push(w[1]);
                costs.push(m.cost);
                lens.push(m.len);
                continue;
            }
            let flank = 4.0 * spacing;
            let mut ts: Vec<f64> = Vec::with_capacity(10);
            if bend_start {
                let k_max = ((flank.min(0.5 * run)) / spacing).floor() as usize;
                for k in 1..=k_max {
                    let t = (k as f64 * spacing) / run;
                    if t < 1.0 - 1e-3 {
                        ts.push(t);
                    }
                }
            }
            if bend_end {
                let k_max = ((flank.min(0.5 * run)) / spacing).floor() as usize;
                let min_t = ts.last().copied().unwrap_or(0.0) + (0.5 * spacing) / run;
                for k in (1..=k_max).rev() {
                    let t = 1.0 - (k as f64 * spacing) / run;
                    if t > min_t && t < 1.0 - 1e-3 {
                        ts.push(t);
                    }
                }
            }
            if ts.len() + 1 < n {
                let mut prev_pt = a;
                for t in ts {
                    let pt = LtMlsPoint {
                        x: a.x + t * (b.x - a.x),
                        y: a.y + t * (b.y - a.y),
                        z: a.z,
                    };
                    let d = fallback_len(prev_pt, pt);
                    out.push(LtMlsPose {
                        point: pt,
                        yaw: 0.0,
                        has_yaw: 0,
                    });
                    costs.push(d);
                    lens.push(d);
                    prev_pt = pt;
                }
                let d_last = fallback_len(prev_pt, b);
                out.push(w[1]);
                costs.push(d_last);
                lens.push(d_last);
                continue;
            }
        }
        if n <= 1 {
            out.push(w[1]);
            if let Some(m) = pre.or_else(|| {
                chord_metrics_spec(
                    index,
                    surface,
                    a,
                    b,
                    config,
                    blocked_regions,
                    step_tol,
                    &spec,
                    cost_scale,
                )
            }) {
                costs.push(m.cost);
                lens.push(m.len);
            } else {
                costs.push(f64::INFINITY);
                lens.push(fallback_len(a, b));
            }
            continue;
        }
        let mut sub = Vec::with_capacity(n + 1);
        let mut sub_costs = Vec::with_capacity(n);
        let mut sub_lens = Vec::with_capacity(n);
        sub.push(w[0]);
        let mut ok = true;
        for k in 1..n {
            let t = k as f64 / n as f64;
            let probe = LtMlsPoint {
                x: a.x + t * (b.x - a.x),
                y: a.y + t * (b.y - a.y),
                z: a.z + t * (b.z - a.z),
            };
            let Some((_, idx)) = column_ground_surface_indexed(index, surface, probe, res, dev_tol)
            else {
                ok = false;
                break;
            };
            let surface_z = surface.cell_z_m(idx, res);
            let pt_z = if (a.z - b.z).abs() <= EPS {
                surface_z
            } else {
                probe.z.clamp(surface_z - 0.5 * res, surface_z + 0.5 * res)
            };
            let pt = LtMlsPoint {
                x: probe.x,
                y: probe.y,
                z: pt_z,
            };
            let Some(m) = chord_metrics_spec(
                index,
                surface,
                sub.last().unwrap().point,
                pt,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) else {
                ok = false;
                break;
            };
            sub_costs.push(m.cost);
            sub_lens.push(m.len);
            sub.push(LtMlsPose {
                point: pt,
                yaw: 0.0,
                has_yaw: 0,
            });
        }
        if ok {
            if let Some(m_last) = chord_metrics_spec(
                index,
                surface,
                sub.last().unwrap().point,
                b,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) {
                out.extend_from_slice(&sub[1..]);
                out.push(w[1]);
                costs.extend_from_slice(&sub_costs);
                costs.push(m_last.cost);
                lens.extend_from_slice(&sub_lens);
                lens.push(m_last.len);
                continue;
            }
        }
        out.push(w[1]);
        if let Some(m) = pre.or_else(|| {
            chord_metrics_spec(
                index,
                surface,
                a,
                b,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            )
        }) {
            costs.push(m.cost);
            lens.push(m.len);
        } else {
            costs.push(f64::INFINITY);
            lens.push(fallback_len(a, b));
        }
    }
    (out, costs, lens)
}

#[allow(clippy::too_many_arguments)]
fn elastic_smooth_3d(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    precomputed: &[Option<ChordMetrics>],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<(Vec<LtMlsPose>, Vec<f64>), QueryError> {
    if route.len() < 3 {
        let costs = route
            .windows(2)
            .enumerate()
            .map(|(i, w)| {
                precomputed
                    .get(i)
                    .copied()
                    .flatten()
                    .or_else(|| {
                        chord_metrics_with_cost(
                            index,
                            surface,
                            w[0].point,
                            w[1].point,
                            config,
                            blocked_regions,
                            cost_scale,
                        )
                    })
                    .map_or(f64::INFINITY, |m| m.cost)
            })
            .collect();
        return Ok((route, costs));
    }
    let res = config.resolution;
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let spec = TorsoSpec::from_config(
        config,
        step_cells,
        surface.surface_z(),
        if config.max_step > 0.0 {
            step_tol as f32
        } else {
            0.0
        },
    );
    let dev_tol = step_tol + 0.5 * res;
    let chord_dev_tol = (res + 0.05).min(dev_tol);
    let (mut pts, mut costs, mut lens) = densify_3d_with_metrics(
        index,
        surface,
        &route,
        precomputed,
        config,
        blocked_regions,
        cost_scale,
    );

    let mut dirty = vec![true; pts.len()];
    for _ in 0..SMOOTH_ITERS {
        if cancel() {
            return Err(QueryError::Cancelled);
        }
        let mut moved = false;
        for i in 1..(pts.len() - 1) {
            if !dirty[i] {
                continue;
            }
            dirty[i] = false;
            if cancel() {
                return Err(QueryError::Cancelled);
            }
            let (prev, p, next) = (pts[i - 1].point, pts[i].point, pts[i + 1].point);
            let mid_x = 0.5 * (prev.x + next.x);
            let mid_y = 0.5 * (prev.y + next.y);
            let mut dx = SMOOTH_ALPHA * (mid_x - p.x);
            let mut dy = SMOOTH_ALPHA * (mid_y - p.y);
            if let Some((gx, gy)) = wall_push(index, surface, p, res, dev_tol) {
                dx += gx;
                dy += gy;
            }
            let cap = SMOOTH_MAX_STEP_CELLS * res;
            let norm = dx.hypot(dy);
            if norm < CONVERGED_MOVE_M {
                continue;
            }
            if norm > cap {
                dx *= cap / norm;
                dy *= cap / norm;
            }
            let cand_xy = LtMlsPoint {
                x: p.x + dx,
                y: p.y + dy,
                z: p.z,
            };
            let cand_cx = (cand_xy.x * spec.inv_res).floor() as i32;
            let cand_cy = (cand_xy.y * spec.inv_res).floor() as i32;
            let Some((cell, idx)) =
                column_ground_surface_at_col(index, surface, cand_cx, cand_cy, cand_xy.z, res, dev_tol)
            else {
                continue;
            };
            let surface_z = surface.cell_z_m(idx, res);
            if (surface_z - p.z).abs() > dev_tol + EPS {
                continue;
            }
            // On flat segments keep the exact discrete floor top; on continuous
            // stairs/ramps allow sub-voxel vertical smoothing within +-0.5*res
            // of the observed tread so voxel quantization never locks max_slope.
            let nz = if (prev.z - next.z).abs() <= EPS && (p.z - surface_z).abs() <= EPS {
                surface_z
            } else {
                let z_interp = (1.0 - SMOOTH_ALPHA) * p.z + SMOOTH_ALPHA * 0.5 * (prev.z + next.z);
                z_interp.clamp(surface_z - 0.5 * res, surface_z + 0.5 * res)
            };
            let cand = LtMlsPoint {
                x: cand_xy.x,
                y: cand_xy.y,
                z: nz,
            };
            // Exact geometric lower-bound reject before 3D chord sampling: `m.cost >= m.len`.
            let len_in = (cand.x - prev.x).hypot(cand.y - prev.y).hypot(cand.z - prev.z);
            let len_out = (next.x - cand.x).hypot(next.y - cand.y).hypot(next.z - cand.z);
            let budget_len = lens[i - 1] + lens[i] + 1e-5;
            let budget_cost = costs[i - 1] + costs[i] - 1e-4;
            if len_in + len_out > budget_len || len_in + len_out > budget_cost {
                continue;
            }
            // Exact fast reject: `chord_metrics(cand, next)` unconditionally tests `cand`
            // at k = 0 unless `cand` coincides with `next`. Reuse `(cell, cell_idx)` from above.
            if (next.x - cand.x).hypot(next.y - cand.y) > EPS {
                let (cand_cell, cand_idx) = if (surface_z - cand.z).abs() <= chord_dev_tol + EPS {
                    (cell, idx)
                } else {
                    let Some(found) = column_ground_surface_at_col(
                        index,
                        surface,
                        cand_cx,
                        cand_cy,
                        cand.z,
                        res,
                        chord_dev_tol,
                    ) else {
                        continue;
                    };
                    found
                };
                if !smooth_wall_penalty_idx(surface, cand_idx).is_finite()
                    || torso_clear_checked_spec(
                        index,
                        cand.x,
                        cand.y,
                        cand_cx,
                        cand_cy,
                        cand_cell.z,
                        &spec,
                        None,
                    )
                    .is_none()
                {
                    continue;
                }
            }
            let Some(m_in) = chord_metrics_spec(
                index,
                surface,
                prev,
                cand,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) else {
                continue;
            };
            if m_in.cost + len_out > budget_cost {
                continue;
            }
            let Some(m_out) = chord_metrics_spec(
                index,
                surface,
                cand,
                next,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) else {
                continue;
            };
            if m_in.cost + m_out.cost <= budget_cost && m_in.len + m_out.len <= budget_len {
                pts[i].point = cand;
                costs[i - 1] = m_in.cost;
                costs[i] = m_out.cost;
                lens[i - 1] = m_in.len;
                lens[i] = m_out.len;
                dirty[i - 1] = true;
                dirty[i] = true;
                dirty[i + 1] = true;
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    Ok((pts, costs))
}

#[allow(clippy::too_many_arguments)]
fn prune_collinear_3d(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    seg_costs: &[f64],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route);
    }
    let n = route.len();
    let mut prefix_cost = vec![0.0_f64; n];
    let mut prefix_inf = vec![0u32; n];
    if seg_costs.len() + 1 == n {
        for k in 1..n {
            let c = seg_costs[k - 1];
            if c.is_finite() {
                prefix_cost[k] = prefix_cost[k - 1] + c;
                prefix_inf[k] = prefix_inf[k - 1];
            } else {
                prefix_cost[k] = prefix_cost[k - 1];
                prefix_inf[k] = prefix_inf[k - 1] + 1;
            }
        }
    } else {
        for k in 1..n {
            if let Some(m) = chord_metrics_with_cost(
                index,
                surface,
                route[k - 1].point,
                route[k].point,
                config,
                blocked_regions,
                cost_scale,
            ) {
                prefix_cost[k] = prefix_cost[k - 1] + m.cost;
                prefix_inf[k] = prefix_inf[k - 1];
            } else {
                prefix_cost[k] = prefix_cost[k - 1];
                prefix_inf[k] = prefix_inf[k - 1] + 1;
            }
        }
    }
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let spec = TorsoSpec::from_config(
        config,
        step_cells,
        surface.surface_z(),
        if config.max_step > 0.0 {
            step_tol as f32
        } else {
            0.0
        },
    );
    let mut out = vec![route[0]];
    let mut anchor = 0usize;
    while anchor + 1 < n {
        if cancel() {
            return Err(QueryError::Cancelled);
        }
        let a = route[anchor].point;
        // Find the longest collinear span in O(L) (bit-exact with the O(L^2) segment check):
        // maintain an orthonormal reference frame `(u0, e1, e2)` anchored at `a`, accept in O(1)
        // when monotone projection + triangle inequality guarantees <= 4 cm, reject in O(1) via
        // 6 running extreme witnesses, and fall back to the exact scan only in the thin border band.
        const COLLINEAR_TOL: f64 = 0.04;
        const COLLINEAR_TOL2: f64 = COLLINEAR_TOL * COLLINEAR_TOL;
        let seg_dist2 = |p: LtMlsPoint, abx: f64, aby: f64, abz: f64, ab2: f64| -> f64 {
            let t = if ab2 > 1e-12 {
                (((p.x - a.x) * abx + (p.y - a.y) * aby + (p.z - a.z) * abz) / ab2)
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let ex = p.x - (a.x + t * abx);
            let ey = p.y - (a.y + t * aby);
            let ez = p.z - (a.z + t * abz);
            ex * ex + ey * ey + ez * ez
        };
        let mut frame: Option<([f64; 3], [f64; 3], [f64; 3])> = None;
        let mut monotone = true;
        let mut max_s_seen = 0.0_f64;
        let mut min_s_seen = f64::INFINITY;
        let mut max_r_u0 = 0.0_f64;
        let mut min_c1 = f64::INFINITY;
        let mut max_c1 = f64::NEG_INFINITY;
        let mut min_c2 = f64::INFINITY;
        let mut max_c2 = f64::NEG_INFINITY;
        let mut witnesses = [anchor + 1; 6];
        let mut max_j = anchor + 1;

        for j in (anchor + 2)..n {
            // Register the newly included intermediate vertex `j - 1` into the running summary.
            let prev_idx = j - 1;
            let pp = route[prev_idx].point;
            let dpx = pp.x - a.x;
            let dpy = pp.y - a.y;
            let dpz = pp.z - a.z;
            if frame.is_none() {
                let len = (dpx * dpx + dpy * dpy + dpz * dpz).sqrt();
                if len > 1e-6 {
                    let u0 = [dpx / len, dpy / len, dpz / len];
                    let ref_v = if u0[0].abs() < 0.9 {
                        [1.0, 0.0, 0.0]
                    } else {
                        [0.0, 1.0, 0.0]
                    };
                    let e1r = [
                        u0[1] * ref_v[2] - u0[2] * ref_v[1],
                        u0[2] * ref_v[0] - u0[0] * ref_v[2],
                        u0[0] * ref_v[1] - u0[1] * ref_v[0],
                    ];
                    let e1n = (e1r[0] * e1r[0] + e1r[1] * e1r[1] + e1r[2] * e1r[2]).sqrt();
                    let e1 = [e1r[0] / e1n, e1r[1] / e1n, e1r[2] / e1n];
                    let e2 = [
                        u0[1] * e1[2] - u0[2] * e1[1],
                        u0[2] * e1[0] - u0[0] * e1[2],
                        u0[0] * e1[1] - u0[1] * e1[0],
                    ];
                    frame = Some((u0, e1, e2));
                }
            }
            if let Some((u0, e1, e2)) = frame {
                let s = dpx * u0[0] + dpy * u0[1] + dpz * u0[2];
                let c1 = dpx * e1[0] + dpy * e1[1] + dpz * e1[2];
                let c2 = dpx * e2[0] + dpy * e2[1] + dpz * e2[2];
                if s < 0.0 || s < max_s_seen {
                    monotone = false;
                }
                if s > max_s_seen {
                    max_s_seen = s;
                    witnesses[4] = prev_idx;
                }
                if s < min_s_seen {
                    min_s_seen = s;
                    witnesses[5] = prev_idx;
                }
                let r = c1.hypot(c2);
                if r > max_r_u0 {
                    max_r_u0 = r;
                }
                if c1 < min_c1 {
                    min_c1 = c1;
                    witnesses[0] = prev_idx;
                }
                if c1 > max_c1 {
                    max_c1 = c1;
                    witnesses[1] = prev_idx;
                }
                if c2 < min_c2 {
                    min_c2 = c2;
                    witnesses[2] = prev_idx;
                }
                if c2 > max_c2 {
                    max_c2 = c2;
                    witnesses[3] = prev_idx;
                }
            }

            let b = route[j].point;
            let abx = b.x - a.x;
            let aby = b.y - a.y;
            let abz = b.z - a.z;
            let ab2 = abx * abx + aby * aby + abz * abz;

            let fast_accept = if let Some((u0, e1, e2)) = frame {
                let sb = abx * u0[0] + aby * u0[1] + abz * u0[2];
                let rb = (abx * e1[0] + aby * e1[1] + abz * e1[2])
                    .hypot(abx * e2[0] + aby * e2[1] + abz * e2[2]);
                monotone && sb >= max_s_seen && sb > 1e-6 && max_r_u0 + rb <= COLLINEAR_TOL - 1e-9
            } else {
                false
            };

            let near_linear = if fast_accept {
                true
            } else if seg_dist2(pp, abx, aby, abz, ab2) > COLLINEAR_TOL2
                || witnesses
                    .iter()
                    .any(|&w| seg_dist2(route[w].point, abx, aby, abz, ab2) > COLLINEAR_TOL2)
            {
                false
            } else {
                ((anchor + 1)..j).all(|k| seg_dist2(route[k].point, abx, aby, abz, ab2) <= COLLINEAR_TOL2)
            };
            if !near_linear {
                break;
            }
            max_j = j;
        }
        let mut best = anchor + 1;
        for j in ((anchor + 2)..=max_j).rev() {
            let acc_cost = if prefix_inf[j] > prefix_inf[anchor] {
                f64::INFINITY
            } else {
                prefix_cost[j] - prefix_cost[anchor]
            };
            if let Some(m) = chord_metrics_spec(
                index,
                surface,
                a,
                route[j].point,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) {
                if m.cost <= acc_cost + 1e-4 {
                    best = j;
                    break;
                }
            }
        }
        out.push(route[best]);
        anchor = best;
    }
    Ok(out)
}

/// Verified Chaikin / quadratic B-spline 3D corner fillet (PCT / EGO-Planner style):
/// bevels remaining sharp horizontal kinks (`turn > 28 deg`) into two gentle half-angle turns
/// strictly gated by `chord_metrics_spec` (non-increasing cost, length, rise, and 3D clearance).
fn fillet_sharp_corners_3d(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
) -> Vec<LtMlsPose> {
    if route.len() < 3 {
        return route;
    }
    let res = config.resolution;
    let (step_tol, step_cells) = step_limits_for_surface(config, surface.has_metric_z());
    let spec = TorsoSpec::from_config(
        config,
        step_cells,
        surface.surface_z(),
        if config.max_step > 0.0 {
            step_tol as f32
        } else {
            0.0
        },
    );
    let dev_tol = step_tol + 0.5 * res;
    let mut out = Vec::with_capacity(route.len() + 4);
    out.push(route[0]);
    for i in 1..(route.len() - 1) {
        let a = out.last().unwrap().point;
        let b = route[i].point;
        let c = route[i + 1].point;
        let v1x = b.x - a.x;
        let v1y = b.y - a.y;
        let v2x = c.x - b.x;
        let v2y = c.y - b.y;
        let l1 = v1x.hypot(v1y);
        let l2 = v2x.hypot(v2y);
        if l1 < 0.32 || l2 < 0.32 {
            out.push(route[i]);
            continue;
        }
        // cos(28 deg) ~= 0.8829
        let cos_turn = ((v1x * v2x + v1y * v2y) / (l1 * l2)).clamp(-1.0, 1.0);
        if cos_turn >= 0.8829 {
            out.push(route[i]);
            continue;
        }
        let Some(orig_in) = chord_metrics_spec(
            index,
            surface,
            a,
            b,
            config,
            blocked_regions,
            step_tol,
            &spec,
            cost_scale,
        ) else {
            out.push(route[i]);
            continue;
        };
        let Some(orig_out) = chord_metrics_spec(
            index,
            surface,
            b,
            c,
            config,
            blocked_regions,
            step_tol,
            &spec,
            cost_scale,
        ) else {
            out.push(route[i]);
            continue;
        };
        let orig_cost = orig_in.cost + orig_out.cost;
        let orig_len = orig_in.len + orig_out.len;
        let orig_rise = orig_in.rise + orig_out.rise;
        let base_cut = (0.35 * l1.min(l2)).clamp(0.14, 0.55);
        let mut applied = false;
        for &scale in &[1.0_f64, 0.55] {
            let cut = base_cut * scale;
            if cut < 0.12 || cut >= 0.48 * l1.min(l2) {
                continue;
            }
            let t1 = cut / l1;
            let t2 = cut / l2;
            let raw_q1 = LtMlsPoint {
                x: b.x - t1 * v1x,
                y: b.y - t1 * v1y,
                z: b.z - t1 * (b.z - a.z),
            };
            let raw_q2 = LtMlsPoint {
                x: b.x + t2 * v2x,
                y: b.y + t2 * v2y,
                z: b.z + t2 * (c.z - b.z),
            };
            let Some(c1) = column_ground_surface(index, surface, raw_q1, res, dev_tol) else {
                continue;
            };
            let Some(c2) = column_ground_surface(index, surface, raw_q2, res, dev_tol) else {
                continue;
            };
            let s1z = surface.cell_z_m_by_cell(c1, res);
            let s2z = surface.cell_z_m_by_cell(c2, res);
            let q1 = LtMlsPoint {
                x: raw_q1.x,
                y: raw_q1.y,
                z: if (a.z - b.z).abs() <= EPS {
                    s1z
                } else {
                    raw_q1.z.clamp(s1z - 0.5 * res, s1z + 0.5 * res)
                },
            };
            let q2 = LtMlsPoint {
                x: raw_q2.x,
                y: raw_q2.y,
                z: if (b.z - c.z).abs() <= EPS {
                    s2z
                } else {
                    raw_q2.z.clamp(s2z - 0.5 * res, s2z + 0.5 * res)
                },
            };
            let Some(m_mid) = chord_metrics_spec(
                index,
                surface,
                q1,
                q2,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) else {
                continue;
            };
            let Some(m_in) = chord_metrics_spec(
                index,
                surface,
                a,
                q1,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) else {
                continue;
            };
            let Some(m_out) = chord_metrics_spec(
                index,
                surface,
                q2,
                c,
                config,
                blocked_regions,
                step_tol,
                &spec,
                cost_scale,
            ) else {
                continue;
            };
            if m_in.cost + m_mid.cost + m_out.cost <= orig_cost + 1e-3
                && m_in.len + m_mid.len + m_out.len <= orig_len + 1e-5
                && m_in.rise + m_mid.rise + m_out.rise <= orig_rise + 1e-3
            {
                out.push(LtMlsPose {
                    point: q1,
                    yaw: 0.0,
                    has_yaw: 0,
                });
                out.push(LtMlsPose {
                    point: q2,
                    yaw: 0.0,
                    has_yaw: 0,
                });
                applied = true;
                break;
            }
        }
        if !applied {
            out.push(route[i]);
        }
    }
    out.push(*route.last().unwrap());
    out
}

#[allow(clippy::too_many_arguments)]
fn smooth_ground_route(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route);
    }
    // Keep off-surface snapped start/goal connectors anchored and smooth only
    // the continuous on-surface subroute.
    let (step_tol, _) = step_limits_for_surface(config, surface.has_metric_z());
    let dev_tol = step_tol + 0.5 * config.resolution;
    let begin = if column_ground_surface(
        index,
        surface,
        route[0].point,
        config.resolution,
        dev_tol,
    )
    .is_some()
    {
        0
    } else {
        1
    };
    let end = if route.len() - begin > 2
        && column_ground_surface(
            index,
            surface,
            route[route.len() - 1].point,
            config.resolution,
            dev_tol,
        )
        .is_none()
    {
        route.len() - 1
    } else {
        route.len()
    };
    if end <= begin + 2 {
        return Ok(route);
    }
    let (pulled, pulled_metrics) = string_pull_3d_with_metrics(
        index,
        surface,
        &route[begin..end],
        config,
        blocked_regions,
        cost_scale,
        cancel,
    )?;
    let (elastic, elastic_costs) = elastic_smooth_3d(
        index,
        surface,
        pulled,
        &pulled_metrics,
        config,
        blocked_regions,
        cost_scale,
        cancel,
    )?;
    let pruned = prune_collinear_3d(
        index,
        surface,
        elastic,
        &elastic_costs,
        config,
        blocked_regions,
        cost_scale,
        cancel,
    )?;
    let mut smoothed =
        fillet_sharp_corners_3d(index, surface, pruned, config, blocked_regions, cost_scale);
    if begin > 0 {
        smoothed.insert(0, route[0]);
    }
    if end < route.len() {
        smoothed.push(route[route.len() - 1]);
    }
    Ok(smoothed)
}

fn segment_hop_clears_wall(
    index: &Index,
    surface: &query::Surface,
    a: SurfaceCell,
    b: SurfaceCell,
    clearance: f32,
) -> bool {
    if clearance <= 0.0 {
        return true;
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let steps = dx.abs().max(dy.abs());
    if steps <= 1 {
        return true;
    }
    let dz = b.z - a.z;
    let z_lo = a.z.min(b.z);
    let z_hi = a.z.max(b.z);
    let samples = steps * 2;
    for k in 1..samples {
        let t = k as f32 / samples as f32;
        let mx = a.x + (dx as f32 * t).round() as i32;
        let my = a.y + (dy as f32 * t).round() as i32;
        if (mx == a.x && my == a.y) || (mx == b.x && my == b.y) {
            continue;
        }
        let z_mid = a.z + (dz as f32 * t).round() as i32;
        let band_lo = z_lo.max(z_mid - 1);
        let band_hi = z_hi.min(z_mid + 1);
        let clear = index.surface_entries(mx, my).is_some_and(|levels| {
            levels.iter().any(|&(z, idx)| {
                z >= band_lo && z <= band_hi && surface.wall_at(idx as usize) + 1e-6 >= clearance
            })
        });
        if !clear {
            return false;
        }
    }
    true
}

/// Plan a ground-hugging global route directly on `state`.
///
/// Every returned waypoint's `z` sits on the floor top `(cell.z + 1) * resolution`
/// with zero `support_height_m` offset. Both `no_go` zones and temporary local
/// blockages are supplied together via `blocked_regions`.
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
    let clearance = surface.graph_config().wall_clearance_cells.max(0) as f32;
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
    if any_region_blocks(
        blocked_regions,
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
        surface.wall_dist(c).is_some_and(|d| d + 1e-6 >= clearance)
            && !any_region_blocks(blocked_regions, p, p, config.robot_radius, config.body_height)
    });
    let goal_on_surface = goal_attach.filter(|&c| {
        let p = cell_surface_point(surface, c, res);
        surface.wall_dist(c).is_some_and(|d| d + 1e-6 >= clearance)
            && !any_region_blocks(blocked_regions, p, p, config.robot_radius, config.body_height)
    });

    let (step_limit, step_cells) = step_limits_for_surface(&config, surface.has_metric_z());
    let coarse_metric =
        surface.surface_z().is_some() && config.max_step > 0.0 && res > step_limit - EPS;
    let fast_edges_ok = surface.trusted_graph()
        && (!coarse_metric || surface.checked_flat_metric_edges())
        && (config.max_step <= 0.0 || surface.graph_max_step_m(res) <= step_limit + EPS)
        && (config.max_slope <= 0.0
            || surface.graph_max_slope_ratio() <= config.max_slope + 1e-9);
    let blocked_aabbs: Vec<[i32; 6]> = if fast_edges_ok && !blocked_regions.is_empty() {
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
    let fast_policy = if fast_edges_ok {
        FastEdgePolicy::Trusted {
            blocked_aabbs: &blocked_aabbs,
            enforces_hop_clearance: true,
        }
    } else {
        FastEdgePolicy::None
    };

    let mut budget = Budget {
        remaining: config.max_iterations as usize,
    };
    let mut stage = QueryStage::None;
    let edge_scale = cost_scale.map(|f| (res, f));
    let path = query::plan_budgeted_with_fast_policy_and_cost(
        state,
        start_cell,
        goal_cell,
        config.max_snap_cells,
        &mut budget,
        false,
        fast_policy,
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
                            Some(s) => {
                                (pb.z - start_ground.z).abs() <= z_tol + res + EPS
                                    && cell_step_and_slope_ok(
                                        surface,
                                        s,
                                        b,
                                        &config,
                                        step_limit,
                                    )
                                    && !any_region_blocks(
                                        blocked_regions,
                                        start_ground,
                                        pb,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && endpoint_connector_clear(
                                        index,
                                        surface,
                                        start_ground,
                                        pb,
                                        &config,
                                        step_cells,
                                        step_limit,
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
                                    && !any_region_blocks(
                                        blocked_regions,
                                        start.point,
                                        pb,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && endpoint_connector_clear(
                                        index,
                                        surface,
                                        start.point,
                                        pb,
                                        &config,
                                        step_cells,
                                        step_limit,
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
                            Some(g) => {
                                // Wall-adjacent / stair-edge / margin goal has a known surface `g`:
                                // anchor connector & step checks on `goal_ground` so raw-PCD Z
                                // shifted down by support_height_m attaches cleanly while elevated
                                // >=0.30-0.40 m boxes remain strictly rejected.
                                (pa.z - goal_ground.z).abs() <= z_tol + res + EPS
                                    && cell_step_and_slope_ok(
                                        surface,
                                        a,
                                        g,
                                        &config,
                                        step_limit,
                                    )
                                    && !any_region_blocks(
                                        blocked_regions,
                                        pa,
                                        pa,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && !any_region_blocks(
                                        blocked_regions,
                                        pa,
                                        goal_ground,
                                        0.0,
                                        config.body_height,
                                    )
                                    && endpoint_connector_clear(
                                        index,
                                        surface,
                                        goal_ground,
                                        pa,
                                        &config,
                                        step_cells,
                                        step_limit,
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
                                    && !any_region_blocks(
                                        blocked_regions,
                                        pa,
                                        pa,
                                        config.robot_radius,
                                        config.body_height,
                                    )
                                    && !any_region_blocks(
                                        blocked_regions,
                                        pa,
                                        goal.point,
                                        0.0,
                                        config.body_height,
                                    )
                                    && endpoint_connector_clear(
                                        index,
                                        surface,
                                        goal.point,
                                        pa,
                                        &config,
                                        step_cells,
                                        step_limit,
                                    )
                            }
                        }
                    }
                },
                _ => {
                    let pa = cell_surface_point(surface, a, res);
                    let pb = cell_surface_point(surface, b, res);
                    segment_hop_clears_wall(index, surface, a, b, clearance)
                        && !any_region_blocks(
                            blocked_regions,
                            pa,
                            pb,
                            config.robot_radius,
                            config.body_height,
                        )
                        && cell_step_and_slope_ok(surface, a, b, &config, step_limit)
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
            blocked_regions,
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
        // 10x5 flat floor at cell z=0 => floor top is z = 0.20 m.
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
        // 11x7 corridor at z=0 (floor top = 0.20 m) plus second floor at z=15 (top = 3.20 m).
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

        // 1) No blocked regions -> straight 2-waypoint route along y=0.7.
        let clear = state
            .query_ground(start, goal, cfg, &[], || false)
            .expect("unblocked route");
        assert_eq!(clear.len(), 2);

        // 2) Add a no_go region + temporary NavFsm blockade in the center band:
        //    forces a clean detour without rebuilding the graph.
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

        // 3) Same 1st-floor no_go must NOT block the 2nd floor directly above!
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

        // 4) Blocking the full corridor width exhausts the query; removing the
        //    region immediately restores the straight route with zero rebuild.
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
        // Build an ASCII PCD with two floors connected by a 26.5 deg ramp.
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        // Lower floor x in [0, 2.0), y in [0, 1.2), z = 0.00 (cell z=-1 => ground_z=0.00)
        for ix in 0..10 {
            for iy in 0..6 {
                pcd.push_str(&format!("{:.2} {:.2} 0.00\n", ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1));
            }
        }
        // Ramp x in [2.0, 4.4), rising +0.20 every 0.40 m (6 steps -> cell z = 0..=5)
        for step in 0..6 {
            for sub in 0..2 {
                let ix = 10 + step * 2 + sub;
                let z = (step + 1) as f64 * 0.2;
                for iy in 0..6 {
                    pcd.push_str(&format!("{:.2} {:.2} {:.2}\n", ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1, z));
                }
            }
        }
        // Upper floor x in [4.4, 6.4), z = 1.20 (cell z=5 => ground_z=1.20)
        for ix in 22..32 {
            for iy in 0..6 {
                pcd.push_str(&format!("{:.2} {:.2} 1.20\n", ix as f64 * 0.2 + 0.1, iy as f64 * 0.2 + 0.1));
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

        // 2-cell crack (y=4..=5): every cell in the opening is wall-adjacent -> blocked.
        let crack_state = build_scene(4..=5);
        assert!(
            crack_state
                .query_ground(room_left, room_right, cfg, &[], || false)
                .is_err(),
            "2-cell crack must be blocked when wall_clearance_cells=1"
        );

        // 3-cell doorway (y=4..=6): center cell (7, 5) has wall_dist == 1.0 -> passable.
        let door_state = build_scene(4..=6);
        let route = door_state
            .query_ground(room_left, room_right, cfg, &[], || false)
            .expect("3-cell doorway must be passable");
        assert!(route.len() >= 2);

        // Wall-adjacent start (x=0 -> wall_dist=0) and wall-adjacent goal (x=14 -> wall_dist=0)
        // must snap inward instead of failing with StartUnreachable / GoalUnreachable.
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
    fn step_limits_and_torso_clearance_handle_ieee754_multiples() {
        // Exact multiples must not under-round via floor, while non-multiples stay bounded.
        let mut cfg = LtMlsGroundConfig {
            resolution: 0.10,
            max_step: 0.30,
            ..LtMlsGroundConfig::default()
        };
        assert_eq!(step_limits(&cfg).1, 3);
        cfg.resolution = 0.05;
        cfg.max_step = 0.35;
        assert_eq!(step_limits(&cfg).1, 7);
        cfg.resolution = 0.20;
        cfg.max_step = 0.45;
        assert_eq!(step_limits(&cfg).1, 2);

        // body_height = 0.55 at res = 0.05 -> 0.55 / 0.05 = 11.000000000000002 -> 11 cells, not 12.
        let build_ceiling = |ceiling_cz: i32| {
            let mut occupied = Vec::new();
            for x in 0..8 {
                for y in 0..5 {
                    occupied.push(SurfaceCell::new(x, y, -1));
                }
            }
            occupied.push(SurfaceCell::new(3, 2, ceiling_cz));
            PlannerState::new(
                occupied,
                Vec::new(),
                SurfaceConfig {
                    clearance_cells: 11,
                    ..SurfaceConfig::default()
                },
                GraphConfig::default(),
            )
        };
        let body_cfg = LtMlsGroundConfig {
            resolution: 0.05,
            robot_radius: 0.04,
            body_height: 0.55,
            max_step: 0.20,
            ..LtMlsGroundConfig::default()
        };
        let high_state = build_ceiling(11);
        let high_idx = Index::new(&high_state);
        assert!(torso_clear_at(&high_idx, 0.175, 0.125, -1, &body_cfg, 4));
        assert!(line_torso_clear(
            &high_idx,
            pt(0.025, 0.125, 0.0),
            pt(0.325, 0.125, 0.0),
            0.05,
            0.55
        ));

        let low_state = build_ceiling(10);
        let low_idx = Index::new(&low_state);
        assert!(!torso_clear_at(&low_idx, 0.175, 0.125, -1, &body_cfg, 4));
        assert!(!line_torso_clear(
            &low_idx,
            pt(0.025, 0.125, 0.0),
            pt(0.325, 0.125, 0.0),
            0.05,
            0.55
        ));

        // End-to-end smoothed query across a 3-cell (0.30 m) step with max_step=0.30, res=0.10.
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

    fn elastic_smooth_3d_reference(
        index: &Index,
        surface: &query::Surface,
        route: Vec<LtMlsPose>,
        config: &LtMlsGroundConfig,
        blocked_regions: &[LtMlsMetricRegion],
    ) -> Vec<LtMlsPose> {
        if route.len() < 3 {
            return route;
        }
        let res = config.resolution;
        let (step_tol, _) = step_limits(config);
        let dev_tol = step_tol + 0.5 * res;
        let mut pts = densify_3d(index, surface, &route, config, blocked_regions);
        let mut costs: Vec<f64> = Vec::with_capacity(pts.len() - 1);
        let mut lens: Vec<f64> = Vec::with_capacity(pts.len() - 1);
        for w in pts.windows(2) {
            if let Some(m) =
                chord_metrics(index, surface, w[0].point, w[1].point, config, blocked_regions)
            {
                costs.push(m.cost);
                lens.push(m.len);
            } else {
                let d = (w[1].point.x - w[0].point.x)
                    .hypot(w[1].point.y - w[0].point.y)
                    .hypot(w[1].point.z - w[0].point.z);
                costs.push(f64::INFINITY);
                lens.push(d);
            }
        }
        for _ in 0..SMOOTH_ITERS {
            let mut moved = false;
            for i in 1..(pts.len() - 1) {
                let (prev, p, next) = (pts[i - 1].point, pts[i].point, pts[i + 1].point);
                let mid_x = 0.5 * (prev.x + next.x);
                let mid_y = 0.5 * (prev.y + next.y);
                let mut dx = SMOOTH_ALPHA * (mid_x - p.x);
                let mut dy = SMOOTH_ALPHA * (mid_y - p.y);
                if let Some((gx, gy)) = wall_push(index, surface, p, res, dev_tol) {
                    dx += gx;
                    dy += gy;
                }
                let cap = SMOOTH_MAX_STEP_CELLS * res;
                let norm = dx.hypot(dy);
                if norm < CONVERGED_MOVE_M {
                    continue;
                }
                if norm > cap {
                    dx *= cap / norm;
                    dy *= cap / norm;
                }
                let cand_xy = LtMlsPoint {
                    x: p.x + dx,
                    y: p.y + dy,
                    z: p.z,
                };
                let Some((_, idx)) =
                    column_ground_surface_indexed(index, surface, cand_xy, res, dev_tol)
                else {
                    continue;
                };
                let surface_z = surface.cell_z_m(idx, res);
                if (surface_z - p.z).abs() > dev_tol + EPS {
                    continue;
                }
                let nz = if (prev.z - next.z).abs() <= EPS && (p.z - surface_z).abs() <= EPS {
                    surface_z
                } else {
                    let z_interp =
                        (1.0 - SMOOTH_ALPHA) * p.z + SMOOTH_ALPHA * 0.5 * (prev.z + next.z);
                    z_interp.clamp(surface_z - 0.5 * res, surface_z + 0.5 * res)
                };
                let cand = LtMlsPoint {
                    x: cand_xy.x,
                    y: cand_xy.y,
                    z: nz,
                };
                let Some(m_in) =
                    chord_metrics(index, surface, prev, cand, config, blocked_regions)
                else {
                    continue;
                };
                let Some(m_out) =
                    chord_metrics(index, surface, cand, next, config, blocked_regions)
                else {
                    continue;
                };
                if m_in.cost + m_out.cost <= costs[i - 1] + costs[i] - 1e-4
                    && m_in.len + m_out.len <= lens[i - 1] + lens[i] + 1e-5
                {
                    pts[i].point = cand;
                    costs[i - 1] = m_in.cost;
                    costs[i] = m_out.cost;
                    lens[i - 1] = m_in.len;
                    lens[i] = m_out.len;
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        pts
    }

    #[test]
    fn elastic_smooth_dirty_mask_matches_full_sweep_bit_for_bit() {
        // L-shaped hallway with a central pillar so wall_push and corner pulling both activate.
        let mut occupied = Vec::new();
        for x in 0..20 {
            for y in 0..20 {
                let in_l = y < 8 || x >= 12;
                let pillar = (x == 6 || x == 7) && (y == 3 || y == 4);
                if in_l {
                    occupied.push(SurfaceCell::new(x, y, 0));
                    if pillar {
                        for z in 1..=4 {
                            occupied.push(SurfaceCell::new(x, y, z));
                        }
                    }
                }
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
                wall_clearance_cells: 1,
                wall_buffer_cells: 2,
                wall_buffer_weight: 0.5,
                max_step_cells: 2,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let raw_cfg = LtMlsGroundConfig {
            resolution: 0.20,
            robot_radius: 0.18,
            body_height: 0.60,
            smooth: 0,
            ..LtMlsGroundConfig::default()
        };
        let raw = state
            .query_ground(pose(0.5, 0.7, 0.20), pose(3.3, 3.5, 0.20), raw_cfg, &[], || false)
            .expect("raw L-corridor route");
        let index = state.geometry_index.get().unwrap();
        let surface = state.query_surface.get().unwrap();
        let pulled =
            string_pull_3d(index, surface, &raw, &raw_cfg, &[], &mut || false).expect("pulled");
        let (got, _) = elastic_smooth_3d(
            index,
            surface,
            pulled.clone(),
            &[],
            &raw_cfg,
            &[],
            None,
            &mut || false,
        )
            .expect("dirty elastic");
        let expected = elastic_smooth_3d_reference(index, surface, pulled, &raw_cfg, &[]);
        assert_eq!(got.len(), expected.len());
        for (a, b) in got.iter().zip(&expected) {
            assert_eq!(a.point.x.to_bits(), b.point.x.to_bits());
            assert_eq!(a.point.y.to_bits(), b.point.y.to_bits());
            assert_eq!(a.point.z.to_bits(), b.point.z.to_bits());
        }
    }

    #[test]
    fn unreachable_components_short_circuit_without_materializing_lazy_adjacency() {
        // Two disconnected floors loaded via binary cache (lazy CSR adjacency).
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
            .query_ground(pose(0.5, 0.7, 0.20), pose(1.9, 0.7, 3.40), cfg, &[], || false)
            .expect_err("disconnected floors must be unreachable");
        assert_eq!(err.error, QueryError::Exhausted);
        assert!(
            !qs.has_materialized_adjacency(),
            "disjoint component short-circuit must skip full-map surface_search"
        );
    }

    // Verifies goals in the robot_radius margin outside a blocked region snap to a safe clear
    // node, goals inside the region core still fail, and boundary-cell endpoints do not self-block.
    #[test]
    fn goal_snap_clears_blocked_margin() {
        let mut occupied = Vec::new();
        for x in 0..16 {
            for y in 0..9 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
        // Static wall edge at x = 14, y = 4..=5.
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
        // Live obstacle box at x in [2.0, 2.4], y in [0.6, 1.0].
        let live_box = LtMlsMetricRegion {
            min: pt(2.0, 0.6, 0.0),
            max: pt(2.4, 1.0, 1.2),
        };
        // Goal at x = 1.65 (outside box, inside 0.48 m margin [1.52..2.88]) snaps to a clear node <= 1.52.
        let snapped = state
            .query_ground(start, pose(1.65, 0.85, 0.20), cfg, &[live_box], || false)
            .expect("margin goal outside obstacle core must snap to safe clear node");
        let end = snapped.last().unwrap().point;
        assert!(
            !region_blocks_segment(live_box, end, end, cfg.robot_radius, cfg.body_height),
            "snapped endpoint {end:?} must stay clear of full robot_radius margin"
        );
        // Goal inside the uninflated box core itself must remain rejected.
        let core_err = state
            .query_ground(start, pose(2.20, 0.80, 0.20), cfg, &[live_box], || false)
            .expect_err("goal inside blocked region core must fail");
        assert_eq!(core_err.error, QueryError::GoalUnreachable);
        // Goal placed slightly inside static boundary cell (14, 4) (x=2.82) snaps out to clear floor.
        let wall_snap = state
            .query_ground(start, pose(2.82, 0.90, 0.20), cfg, &[], || false)
            .expect("boundary cell goal must not self-block in line_torso_clear");
        assert!(wall_snap.last().unwrap().point.x < 2.80);
    }

    // Codex witness: chord (0,0,0) -> (12,7,0) at res=0.125 must visit and reject missing (4,3,0).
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
            chord_metrics(&index, &surface, a, b, &cfg, &[]).is_none(),
            "chord passing through missing support cell (4,3,0) must be rejected"
        );
    }

    // Standard 16 cm / 32 cm stairs at 0.10 m voxel resolution produce 2-cell risers across
    // 1-cell column transitions; smoothing must straighten them without rejecting valid stairs
    // while still blocking steeper ramps/cliffs above `max_slope`.
    #[test]
    fn stair_string_pull_handles_quantized_risers_and_rejects_cliffs() {
        let res = 0.10;
        let mut occupied = Vec::new();
        // Flat entry x in [0, 2.6), 10 steps (0.16 m rise / 0.32 m tread) to z=1.60, flat 2F.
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
            .query_ground(pose(0.60, 0.0, 0.0), pose(7.40, 0.0, 1.60), cfg, &[], || false)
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

        // Cliff test: 2-cell per 1-cell cliff (slope 2.0 > max_slope 0.68) must be rejected.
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
            chord_metrics(&c_idx, &c_surf, pt(0.25, 0.35, 0.10), pt(1.35, 0.35, 0.70), &cliff_cfg, &[])
                .is_none(),
            "chord bridging a 200% multi-riser cliff must be rejected"
        );
    }

    // Verified 3D corner fillet must halve sharp 90-deg corner turn angle while keeping
    // non-increasing length and strict clearance around an inner corner wall.
    #[test]
    fn fillet_rounds_sharp_corner_without_cutting_wall() {
        let res = 0.20;
        let mut occupied = Vec::new();
        for ix in 0..=20 {
            for iy in 0..=20 {
                occupied.push(SurfaceCell::new(ix, iy, 0));
                if ix <= 9 && iy >= 11 {
                    for dz in 1..=5 {
                        occupied.push(SurfaceCell::new(ix, iy, dz));
                    }
                }
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 4,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                wall_clearance_cells: 1,
                wall_buffer_cells: 1,
                wall_buffer_weight: 0.25,
                ..GraphConfig::default()
            },
        );
        let cfg = LtMlsGroundConfig {
            resolution: res,
            robot_radius: 0.25,
            body_height: 0.80,
            max_step: 0.40,
            max_slope: 0.0,
            z_tolerance: 0.40,
            max_snap_cells: 2,
            max_iterations: 50_000,
            smooth: 1,
        };
        let index = Index::new(&state);
        let surface = query::Surface::new(&state);
        let raw_corner = vec![
            pose(0.5, 1.3, 0.2),
            pose(2.7, 1.3, 0.2),
            pose(2.7, 3.7, 0.2),
        ];
        let filleted = fillet_sharp_corners_3d(&index, &surface, raw_corner.clone(), &cfg, &[], None);
        assert!(filleted.len() == 4, "sharp 90-deg corner should bevel into 4 poses, got {}", filleted.len());
        let max_turn_deg = |r: &[LtMlsPose]| -> f64 {
            r.windows(3)
                .map(|w| {
                    let v1x = w[1].point.x - w[0].point.x;
                    let v1y = w[1].point.y - w[0].point.y;
                    let v2x = w[2].point.x - w[1].point.x;
                    let v2y = w[2].point.y - w[1].point.y;
                    let c = ((v1x * v2x + v1y * v2y) / (v1x.hypot(v1y) * v2x.hypot(v2y))).clamp(-1.0, 1.0);
                    c.acos().to_degrees()
                })
                .fold(0.0_f64, f64::max)
        };
        assert!(
            max_turn_deg(&filleted) <= 50.0,
            "fillet must halve 90-deg corner turn, got {:.1} deg",
            max_turn_deg(&filleted)
        );
        for w in filleted.windows(2) {
            assert!(
                chord_metrics(&index, &surface, w[0].point, w[1].point, &cfg, &[]).is_some(),
                "every filleted segment must remain 3D-clear"
            );
        }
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
            baseline.iter().map(|p| p.point.y.abs()).fold(0.0_f64, f64::max)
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
        assert!(max_y > 0.9, "expected detour around puddle |y|>0.9, got {max_y}");
        let intruded = semantic
            .iter()
            .any(|p| (2.2..=3.8).contains(&p.point.x) && p.point.y.abs() < 0.75);
        assert!(
            !intruded,
            "smoothing pulled route back inside high-cost puddle: {semantic:?}"
        );
    }
}
