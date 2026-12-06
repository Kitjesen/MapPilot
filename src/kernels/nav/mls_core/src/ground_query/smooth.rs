//! Ground-hugging 3D string-pulling, elastic wall-clearance smoothing, and collinear pruning.

use crate::query::{self, QueryError};
use crate::route_check::{Index, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};

use super::torso::{chord_metrics, smooth_wall_penalty_idx, step_limits, torso_clear_at};
use super::{
    column_ground_surface, column_ground_surface_at_col, column_ground_surface_indexed,
    LtMlsGroundConfig, CONVERGED_MOVE_M, EPS, SMOOTH_ALPHA, SMOOTH_ITERS, SMOOTH_MAX_STEP_CELLS,
    SMOOTH_SPACING_CELLS, SMOOTH_WALL_GAIN,
};

pub(super) fn wall_push(
    index: &Index,
    surface: &query::Surface,
    p: LtMlsPoint,
    res: f64,
    dev_tol: f64,
) -> Option<(f64, f64)> {
    let cfg = surface.graph_config();
    let clearance = cfg.wall_clearance_cells.max(0) as f32;
    let buffer = cfg.wall_buffer_cells.clamp(0, 2) as f32;
    if buffer <= 0.0 || cfg.wall_buffer_weight <= 0.0 {
        return None;
    }
    let (cell, idx) = column_ground_surface_indexed(index, p, res, dev_tol)?;
    let d0 = surface.wall_at(idx);
    let outer = clearance + buffer;
    if d0 >= outer {
        return None;
    }
    let sample = |jx: i32, jy: i32| {
        column_ground_surface_at_col(index, jx, jy, p.z, res, dev_tol)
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

pub(super) fn string_pull_3d(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route.to_vec());
    }
    let n = route.len();
    let mut prefix_len = vec![0.0_f64; n];
    let mut prefix_cost = vec![0.0_f64; n];
    let mut prefix_rise = vec![0.0_f64; n];
    let mut prefix_inf_cost = vec![0u32; n];
    for k in 1..n {
        let a = route[k - 1].point;
        let b = route[k].point;
        if let Some(m) = chord_metrics(index, surface, a, b, config, blocked_regions) {
            prefix_len[k] = prefix_len[k - 1] + m.len;
            prefix_cost[k] = prefix_cost[k - 1] + m.cost;
            prefix_rise[k] = prefix_rise[k - 1] + m.rise;
            prefix_inf_cost[k] = prefix_inf_cost[k - 1];
        } else {
            let d = (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z);
            prefix_len[k] = prefix_len[k - 1] + d;
            prefix_cost[k] = prefix_cost[k - 1];
            prefix_rise[k] = prefix_rise[k - 1] + (b.z - a.z).abs();
            prefix_inf_cost[k] = prefix_inf_cost[k - 1] + 1;
        }
    }

    let res = config.resolution;
    let mut out = vec![route[0]];
    let mut anchor = 0usize;
    while anchor + 1 < n {
        if cancel() {
            return Err(QueryError::Cancelled);
        }
        let a = route[anchor].point;
        let chord_ok = |j: usize| -> bool {
            let b = route[j].point;
            let run = (b.x - a.x).hypot(b.y - a.y);
            let dz = (b.z - a.z).abs();
            if config.max_slope > 0.0 && dz > config.max_slope * run + EPS {
                return false;
            }
            let base_rise = prefix_rise[j] - prefix_rise[anchor];
            if dz > base_rise + res + 1e-3 {
                return false;
            }
            let Some(m) = chord_metrics(index, surface, a, b, config, blocked_regions) else {
                return false;
            };
            let base_len = prefix_len[j] - prefix_len[anchor];
            let base_cost = if prefix_inf_cost[j] > prefix_inf_cost[anchor] {
                f64::INFINITY
            } else {
                prefix_cost[j] - prefix_cost[anchor]
            };
            m.len <= base_len + 1e-5
                && m.cost <= base_cost + 1e-3
                && m.rise <= base_rise + 1e-3
        };
        let mut best = anchor + 1;
        if anchor + 2 < n {
            if chord_ok(n - 1) {
                best = n - 1;
            } else if n - anchor <= 12 {
                for j in ((anchor + 2)..(n - 1)).rev() {
                    if chord_ok(j) {
                        best = j;
                        break;
                    }
                }
            } else {
                // Exponential gallop + binary search on the visible prefix, followed by a
                // bounded reverse probe for non-monotone shortcuts around concave bends.
                let mut lo = anchor + 1;
                let mut hi = n - 1;
                let mut step = 1usize;
                loop {
                    let cand = anchor + 1 + step;
                    if cand >= n - 1 {
                        break;
                    }
                    if chord_ok(cand) {
                        lo = cand;
                        step = step.saturating_mul(2);
                    } else {
                        hi = cand;
                        break;
                    }
                }
                if lo == anchor + 1 {
                    for cand in (anchor + 3)..=(anchor + 4).min(n - 2) {
                        if chord_ok(cand) {
                            lo = cand;
                            hi = n - 1;
                            let mut s = 2usize;
                            while lo + s < n - 1 {
                                if chord_ok(lo + s) {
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
                    if chord_ok(mid) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                best = lo;
                if hi + 2 < n - 1 {
                    let span = (n - 1) - hi;
                    let stride = (span / 6).max(4);
                    let mut probe = (n - 1).saturating_sub(stride);
                    while probe > hi {
                        if chord_ok(probe) {
                            let mut plo = probe;
                            let mut phi = (probe + stride).min(n - 1);
                            while plo + 1 < phi {
                                let mid = plo + (phi - plo) / 2;
                                if chord_ok(mid) {
                                    plo = mid;
                                } else {
                                    phi = mid;
                                }
                            }
                            best = plo;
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
        anchor = best;
    }
    Ok(out)
}

#[cfg(test)]
pub(super) fn densify_3d(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
) -> Vec<LtMlsPose> {
    densify_3d_with_metrics(index, surface, route, config, blocked_regions).0
}

pub(super) fn densify_3d_with_metrics(
    index: &Index,
    surface: &query::Surface,
    route: &[LtMlsPose],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
) -> (Vec<LtMlsPose>, Vec<f64>, Vec<f64>) {
    let res = config.resolution;
    let spacing = SMOOTH_SPACING_CELLS * res;
    let (step_tol, _) = step_limits(config);
    let dev_tol = step_tol + 0.5 * res;
    let mut out = Vec::with_capacity(route.len() * 2);
    let mut costs = Vec::with_capacity(route.len() * 2);
    let mut lens = Vec::with_capacity(route.len() * 2);
    let fallback_len = |a: LtMlsPoint, b: LtMlsPoint| {
        (b.x - a.x).hypot(b.y - a.y).hypot(b.z - a.z)
    };
    out.push(route[0]);
    for w in route.windows(2) {
        let (a, b) = (w[0].point, w[1].point);
        let run = (b.x - a.x).hypot(b.y - a.y);
        let n = (run / spacing).ceil().max(1.0) as usize;
        if n <= 1 {
            out.push(w[1]);
            if let Some(m) = chord_metrics(index, surface, a, b, config, blocked_regions) {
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
            let Some(cell) = column_ground_surface(index, probe, res, dev_tol) else {
                ok = false;
                break;
            };
            let surface_z = (cell.z as f64 + 1.0) * res;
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
            let Some(m) =
                chord_metrics(index, surface, sub.last().unwrap().point, pt, config, blocked_regions)
            else {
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
            if let Some(m_last) = chord_metrics(
                index,
                surface,
                sub.last().unwrap().point,
                b,
                config,
                blocked_regions,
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
        if let Some(m) = chord_metrics(index, surface, a, b, config, blocked_regions) {
            costs.push(m.cost);
            lens.push(m.len);
        } else {
            costs.push(f64::INFINITY);
            lens.push(fallback_len(a, b));
        }
    }
    (out, costs, lens)
}

pub(super) fn elastic_smooth_3d(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cancel: &mut impl FnMut() -> bool,
) -> Result<(Vec<LtMlsPose>, Vec<f64>), QueryError> {
    if route.len() < 3 {
        let mut costs = Vec::with_capacity(route.len().saturating_sub(1));
        for w in route.windows(2) {
            let c = chord_metrics(index, surface, w[0].point, w[1].point, config, blocked_regions)
                .map_or(f64::INFINITY, |m| m.cost);
            costs.push(c);
        }
        return Ok((route, costs));
    }
    let res = config.resolution;
    let (step_tol, step_cells) = step_limits(config);
    let dev_tol = step_tol + 0.5 * res;
    let chord_dev_tol = (res + 0.05).min(dev_tol);
    let (mut pts, mut costs, mut lens) =
        densify_3d_with_metrics(index, surface, &route, config, blocked_regions);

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
            let Some(cell) = column_ground_surface(index, cand_xy, res, dev_tol) else {
                continue;
            };
            let surface_z = (cell.z as f64 + 1.0) * res;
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
            // Exact fast reject: `chord_metrics(cand, next)` unconditionally tests `cand`
            // at k = 0 unless `cand` coincides with `next`.
            if (next.x - cand.x).hypot(next.y - cand.y) > EPS {
                let Some((cand_cell, cand_idx)) =
                    column_ground_surface_indexed(index, cand, res, chord_dev_tol)
                else {
                    continue;
                };
                if !smooth_wall_penalty_idx(surface, cand_idx).is_finite()
                    || !torso_clear_at(index, cand.x, cand.y, cand_cell.z, config, step_cells)
                {
                    continue;
                }
            }
            let Some(m_in) = chord_metrics(index, surface, prev, cand, config, blocked_regions)
            else {
                continue;
            };
            let Some(m_out) = chord_metrics(index, surface, cand, next, config, blocked_regions)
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

pub(super) fn prune_collinear_3d(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    seg_costs: &[f64],
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route);
    }
    let n = route.len();
    let mut prefix_cost = vec![0.0_f64; n];
    let mut prefix_inf = vec![0u32; n];
    for k in 1..n {
        let seg_c = seg_costs[k - 1];
        if seg_c.is_finite() {
            prefix_cost[k] = prefix_cost[k - 1] + seg_c;
            prefix_inf[k] = prefix_inf[k - 1];
        } else {
            prefix_cost[k] = prefix_cost[k - 1];
            prefix_inf[k] = prefix_inf[k - 1] + 1;
        }
    }
    let mut out = vec![route[0]];
    let mut anchor = 0usize;
    while anchor + 1 < n {
        if cancel() {
            return Err(QueryError::Cancelled);
        }
        let a = route[anchor].point;
        // Find the longest collinear span first (pure math), then test chord_metrics
        // once from the farthest valid endpoint backwards.
        let mut max_j = anchor + 1;
        for j in (anchor + 2)..n {
            let b = route[j].point;
            // Keep smooth curve turns intact; collapse runs that stay within 4 cm of the chord.
            let abx = b.x - a.x;
            let aby = b.y - a.y;
            let abz = b.z - a.z;
            let ab2 = abx * abx + aby * aby + abz * abz;
            let near_linear = ((anchor + 1)..j).all(|k| {
                let p = route[k].point;
                let t = if ab2 > 1e-12 {
                    (((p.x - a.x) * abx + (p.y - a.y) * aby + (p.z - a.z) * abz) / ab2)
                        .clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let ex = p.x - (a.x + t * abx);
                let ey = p.y - (a.y + t * aby);
                let ez = p.z - (a.z + t * abz);
                ex * ex + ey * ey + ez * ez <= 0.04 * 0.04
            });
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
            if let Some(m) =
                chord_metrics(index, surface, a, route[j].point, config, blocked_regions)
            {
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

pub(super) fn smooth_ground_route(
    index: &Index,
    surface: &query::Surface,
    route: Vec<LtMlsPose>,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
    cancel: &mut impl FnMut() -> bool,
) -> Result<Vec<LtMlsPose>, QueryError> {
    if route.len() <= 2 {
        return Ok(route);
    }
    // Keep off-surface snapped start/goal connectors anchored and smooth only
    // the continuous on-surface subroute.
    let (step_tol, _) = step_limits(config);
    let dev_tol = step_tol + 0.5 * config.resolution;
    let begin = if column_ground_surface(index, route[0].point, config.resolution, dev_tol).is_some()
    {
        0
    } else {
        1
    };
    let end = if route.len() - begin > 2
        && column_ground_surface(
            index,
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
    let pulled = string_pull_3d(
        index,
        surface,
        &route[begin..end],
        config,
        blocked_regions,
        cancel,
    )?;
    let (elastic, seg_costs) =
        elastic_smooth_3d(index, surface, pulled, config, blocked_regions, cancel)?;
    let mut smoothed = prune_collinear_3d(
        index,
        surface,
        elastic,
        &seg_costs,
        config,
        blocked_regions,
        cancel,
    )?;
    if begin > 0 {
        smoothed.insert(0, route[0]);
    }
    if end < route.len() {
        smoothed.push(route[route.len() - 1]);
    }
    Ok(smoothed)
}
