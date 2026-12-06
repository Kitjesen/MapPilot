//! Ground-hugging global path query with unified query-time region masking.

mod smooth;
mod torso;

#[cfg(test)]
mod tests;

use crate::query::{self, Budget, FastEdgePolicy, QueryError, QueryStage};
use crate::route_check::{Index, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
use crate::{PlannerState, SurfaceCell};

use self::smooth::smooth_ground_route;
use self::torso::{step_limits, torso_clear_at};

pub(super) const EPS: f64 = 1e-6;
pub(super) const SMOOTH_SPACING_CELLS: f64 = 2.0;
pub(super) const SMOOTH_ITERS: u32 = 30;
pub(super) const SMOOTH_ALPHA: f64 = 0.25;
pub(super) const SMOOTH_WALL_GAIN: f64 = 0.25;
pub(super) const SMOOTH_MAX_STEP_CELLS: f64 = 0.5;
pub(super) const CONVERGED_MOVE_M: f64 = 1e-3;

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

pub(super) fn any_region_blocks(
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
pub(super) fn cell_ground_point(cell: SurfaceCell, resolution: f64) -> LtMlsPoint {
    LtMlsPoint {
        x: (cell.x as f64 + 0.5) * resolution,
        y: (cell.y as f64 + 0.5) * resolution,
        z: (cell.z as f64 + 1.0) * resolution,
    }
}

#[inline]
pub(super) fn column_ground_surface_at_col(
    index: &Index,
    cx: i32,
    cy: i32,
    z: f64,
    resolution: f64,
    z_tol: f64,
) -> Option<(SurfaceCell, usize)> {
    let entries = index.surface_entries(cx, cy)?;
    let limit = z_tol + EPS;
    let mut best_delta = f64::INFINITY;
    let mut best: Option<(i32, u32)> = None;
    for &(cz, idx) in entries {
        let top = (cz as f64 + 1.0) * resolution;
        let delta = (top - z).abs();
        if delta <= limit && delta < best_delta {
            best_delta = delta;
            best = Some((cz, idx));
        }
    }
    best.map(|(cz, idx)| (SurfaceCell::new(cx, cy, cz), idx as usize))
}

#[inline]
pub(super) fn column_ground_surface_indexed(
    index: &Index,
    point: LtMlsPoint,
    resolution: f64,
    z_tol: f64,
) -> Option<(SurfaceCell, usize)> {
    let cx = (point.x / resolution).floor() as i32;
    let cy = (point.y / resolution).floor() as i32;
    column_ground_surface_at_col(index, cx, cy, point.z, resolution, z_tol)
}

pub(super) fn column_ground_surface(
    index: &Index,
    point: LtMlsPoint,
    resolution: f64,
    z_tol: f64,
) -> Option<SurfaceCell> {
    column_ground_surface_indexed(index, point, resolution, z_tol).map(|(c, _)| c)
}

pub(super) fn step_and_slope_ok(a: LtMlsPoint, b: LtMlsPoint, config: &LtMlsGroundConfig) -> bool {
    let rise = (b.z - a.z).abs();
    let run = (b.x - a.x).hypot(b.y - a.y);
    if config.max_step > 0.0 && rise > config.max_step + EPS {
        return false;
    }
    if rise <= EPS {
        return true;
    }
    run > EPS && (config.max_slope <= 0.0 || rise <= config.max_slope * run + EPS)
}

pub(super) fn column_torso_blocked(
    index: &Index,
    cx: i32,
    cy: i32,
    floor_top_cell: i32,
    clearance_cells: i32,
) -> bool {
    (1..=clearance_cells).any(|dz| index.is_occupied(SurfaceCell::new(cx, cy, floor_top_cell + dz)))
}

pub(super) fn line_torso_clear(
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
        let floor_top_cell = (z / resolution).round() as i32 - 1;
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

pub(super) fn endpoint_connector_clear(
    index: &Index,
    raw_end: LtMlsPoint,
    surface_pt: LtMlsPoint,
    config: &LtMlsGroundConfig,
    step_cells: i32,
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
        let floor_cz = (z / res).round() as i32 - 1;
        if !torso_clear_at(index, x, y, floor_cz, config, step_cells) {
            return false;
        }
    }
    true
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
    mut cancel: impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, GroundQueryFailure> {
    let res = config.resolution;
    let z_tol = if config.z_tolerance > 0.0 {
        config.z_tolerance
    } else {
        config.max_step.max(res)
    };
    let index = state.geometry_index.get_or_init(|| Index::new(state));
    let surface = state.query_surface.get_or_init(|| query::Surface::new(state));
    let clearance = surface.graph_config().wall_clearance_cells.max(0) as f32;
    let quantize = |p: LtMlsPoint| {
        SurfaceCell::new(
            (p.x / res).floor() as i32,
            (p.y / res).floor() as i32,
            (p.z / res).round() as i32 - 1,
        )
    };

    let start_attach = column_ground_surface(index, start.point, res, z_tol);
    let goal_attach = column_ground_surface(index, goal.point, res, z_tol);
    let start_cell = start_attach.unwrap_or_else(|| quantize(start.point));
    let goal_cell = goal_attach.unwrap_or_else(|| quantize(goal.point));

    let start_ground = start_attach
        .map(|c| LtMlsPoint {
            x: start.point.x,
            y: start.point.y,
            z: (c.z as f64 + 1.0) * res,
        })
        .unwrap_or(start.point);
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
        let p = cell_ground_point(c, res);
        surface.wall_dist(c).is_some_and(|d| d + 1e-6 >= clearance)
            && !any_region_blocks(blocked_regions, p, p, config.robot_radius, config.body_height)
    });
    let goal_on_surface = goal_attach.filter(|&c| {
        let p = cell_ground_point(c, res);
        surface.wall_dist(c).is_some_and(|d| d + 1e-6 >= clearance)
            && !any_region_blocks(blocked_regions, p, p, config.robot_radius, config.body_height)
    });

    let fast_edges_ok = surface.trusted_graph()
        && (config.max_step <= 0.0
            || (surface.graph_max_step_cells() as f64) * res <= config.max_step + EPS)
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
    let (_, step_cells) = step_limits(&config);
    let mut stage = QueryStage::None;
    let path = query::plan_budgeted_with_fast_policy(
        state,
        start_cell,
        goal_cell,
        config.max_snap_cells,
        &mut budget,
        false,
        fast_policy,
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
                        let pb = cell_ground_point(b, res);
                        (pb.z - start.point.z).abs() <= z_tol + res + EPS
                            && step_and_slope_ok(start.point, pb, &config)
                            && !any_region_blocks(
                                blocked_regions,
                                start.point,
                                pb,
                                config.robot_radius,
                                config.body_height,
                            )
                            && endpoint_connector_clear(index, start.point, pb, &config, step_cells)
                    }
                },
                2 => match goal_on_surface {
                    Some(g) => a == g,
                    None => {
                        let pa = cell_ground_point(a, res);
                        (pa.z - goal.point.z).abs() <= z_tol + res + EPS
                            && step_and_slope_ok(pa, goal.point, &config)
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
                            && endpoint_connector_clear(index, goal.point, pa, &config, step_cells)
                    }
                },
                _ => {
                    let pa = cell_ground_point(a, res);
                    let pb = cell_ground_point(b, res);
                    segment_hop_clears_wall(index, surface, a, b, clearance)
                        && !any_region_blocks(
                            blocked_regions,
                            pa,
                            pb,
                            config.robot_radius,
                            config.body_height,
                        )
                        && step_and_slope_ok(pa, pb, &config)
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
        let p = cell_ground_point(cell, res);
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
            z: (last_cell.z as f64 + 1.0) * res,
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
