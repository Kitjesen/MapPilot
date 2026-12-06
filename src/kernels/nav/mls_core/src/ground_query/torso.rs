//! 3D torso clearance checks, disk caching, and exact floor-following chord metric evaluation.

use crate::fast_grid::ColumnGrid;
use crate::query;
use crate::route_check::{Index, LtMlsMetricRegion, LtMlsPoint};

use super::{any_region_blocks, column_ground_surface_at_col, LtMlsGroundConfig, EPS};

pub(super) struct ChordMetrics {
    pub(super) len: f64,
    pub(super) cost: f64,
    pub(super) rise: f64,
}

pub(super) fn step_limits(config: &LtMlsGroundConfig) -> (f64, i32) {
    let res = config.resolution;
    let step_tol = if config.max_step > 0.0 {
        config.max_step
    } else {
        res
    };
    // Floor with epsilon so exact multiples (e.g. 0.30 / 0.10) do not under-round
    // while non-multiples (e.g. 0.45 / 0.20 -> 2) never permit a step above max_step.
    let step_cells = ((step_tol / res + 1e-9).floor() as i32).max(1);
    (step_tol, step_cells)
}

#[inline]
pub(super) fn smooth_wall_penalty_idx(surface: &query::Surface, idx: usize) -> f64 {
    let dist = surface.wall_at(idx);
    let cfg = surface.graph_config();
    let clearance = cfg.wall_clearance_cells.max(0) as f32;
    if dist + 1e-6 < clearance {
        return f64::INFINITY;
    }
    // Cap soft wall buffer to <= 2 cells (matching DimOS 0.40 m buffer) so
    // wide default clearance radii do not freeze narrow stair landing turns.
    let buffer = cfg.wall_buffer_cells.clamp(0, 2) as f32;
    let weight = cfg.wall_buffer_weight.clamp(0.0, 0.5);
    if buffer > 0.0 && weight > 0.0 && dist < clearance + buffer {
        let depth = (1.0 - (dist - clearance).max(0.0) / buffer).clamp(0.0, 1.0);
        1.0 + f64::from(depth * weight)
    } else {
        1.0
    }
}

#[derive(Clone, Copy)]
pub(super) struct ClearedDisk {
    x: f64,
    y: f64,
    floor_cz: i32,
    gx0: i32,
    gx1: i32,
    gy0: i32,
    gy1: i32,
}

#[derive(Clone, Copy)]
pub(super) struct TorsoSpec {
    res: f64,
    r: f64,
    r_sq: f64,
    r_cells: i32,
    clearance_cells: i32,
    step_cells: i32,
}

impl TorsoSpec {
    #[inline]
    fn from_config(config: &LtMlsGroundConfig, step_cells: i32) -> Self {
        let res = config.resolution;
        let r = config.robot_radius.max(0.0);
        Self {
            res,
            r,
            r_sq: r * r + EPS,
            r_cells: (r / res).ceil() as i32,
            clearance_cells: ((config.body_height / res - 1e-9).ceil() as i32).max(1),
            step_cells,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn torso_clear_checked_spec(
    index: &Index,
    x: f64,
    y: f64,
    cx: i32,
    cy: i32,
    floor_cz: i32,
    spec: &TorsoSpec,
    prev: Option<ClearedDisk>,
) -> Option<ClearedDisk> {
    let top_gz = floor_cz + spec.clearance_cells;

    // Exact O(1) open-floor clearance certificate BEFORE computing disk cell bounds:
    // for any `x in [cx*res, (cx+1)*res)` and `r_cells = ceil(r/res)`, every disk column lies
    // strictly inside `[cx - r_cells ..= cx + r_cells] x [cy - r_cells ..= cy + r_cells]`.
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
        let ix = cx - zm.min_x;
        let iy = cy - zm.min_y;
        if ix >= 0 && (ix as usize) < zm.width && iy >= 0 && (iy as usize) < zm.height {
            let slot = (iy as usize) * zm.width + (ix as usize);
            let lo_b = (band_lo - zm.min_z) as u32;
            let hi_b = (band_hi - zm.min_z) as u32;
            let band_mask = (u64::MAX >> (63 - (hi_b - lo_b))) << lo_b;
            let clear = if spec.r_cells <= 2 {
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
    let gx0 = ((x - r) / res).floor() as i32;
    let gx1 = ((x + r) / res).floor() as i32;
    let gy0 = ((y - r) / res).floor() as i32;
    let gy1 = ((y + r) / res).floor() as i32;
    let reuse = prev.filter(|d| d.floor_cz == floor_cz);

    #[inline(always)]
    fn column_blocked(
        index: &Index,
        occ_levels: &[i32],
        gx: i32,
        gy: i32,
        cx: i32,
        cy: i32,
        floor_cz: i32,
        top_gz: i32,
        step_cells: i32,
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
        let local_floor = index
            .surface_entries(gx, gy)
            .and_then(|levels| {
                let mut best: Option<(i32, i32)> = None;
                for &(z, _) in levels {
                    let d = (z - floor_cz).abs();
                    if d <= step_cells && best.map_or(true, |(_, bd)| d < bd) {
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
                let len = lens[slot] as usize;
                if len == 0 {
                    continue;
                }
                let start = starts[slot] as usize;
                // Occupied levels are sorted ascending; skip any column with no occupied cell
                // in `(floor_cz, top_gz]` (including upper-floor slabs above `top_gz`) before
                // paying floating-point disk and previous-disk checks.
                let occ_levels = &values[start..start + len];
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
                if column_blocked(index, occ_levels, gx, gy, cx, cy, floor_cz, top_gz, step_cells) {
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
                if column_blocked(index, occ_levels, gx, gy, cx, cy, floor_cz, top_gz, step_cells) {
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

pub(super) fn torso_clear_at(
    index: &Index,
    x: f64,
    y: f64,
    floor_cz: i32,
    config: &LtMlsGroundConfig,
    step_cells: i32,
) -> bool {
    let spec = TorsoSpec::from_config(config, step_cells);
    let cx = (x / spec.res).floor() as i32;
    let cy = (y / spec.res).floor() as i32;
    torso_clear_checked_spec(index, x, y, cx, cy, floor_cz, &spec, None).is_some()
}

pub(super) fn chord_metrics(
    index: &Index,
    surface: &query::Surface,
    a: LtMlsPoint,
    b: LtMlsPoint,
    config: &LtMlsGroundConfig,
    blocked_regions: &[LtMlsMetricRegion],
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
    let (step_tol, step_cells) = step_limits(config);
    if config.max_slope > 0.0 && rise_end > config.max_slope * run + EPS {
        return None;
    }
    if run <= 1.5 * res + EPS && config.max_step > 0.0 && rise_end > config.max_step + EPS {
        return None;
    }
    if any_region_blocks(blocked_regions, a, b, config.robot_radius, config.body_height) {
        return None;
    }

    let spec = TorsoSpec::from_config(config, step_cells);
    let samples = ((run / res) * 2.0).ceil().max(1.0) as usize;
    let inv_samples = 1.0 / (samples as f64);
    let dlen = len * inv_samples;
    // Keep every intermediate sample glued within 1 voxel (+5 cm) of observed
    // surface tops so chords never float across concave floor-to-stair corners.
    let dev_tol = (res + 0.05).min(step_tol + 0.5 * res);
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
            let cx = (px / res).floor() as i32;
            let cy = (py / res).floor() as i32;
            let (cell, idx) = column_ground_surface_at_col(index, cx, cy, pz, res, dev_tol)?;
            if !smooth_wall_penalty_idx(surface, idx).is_finite()
                || torso_clear_checked_spec(index, px, py, cx, cy, cell.z, &spec, None).is_none()
            {
                return None;
            }
        }
    }
    let mut last_col = (i32::MIN, i32::MIN);
    let mut prev_cz: Option<i32> = None;
    let mut prev_disk: Option<ClearedDisk> = None;
    let mut cost = 0.0_f64;
    let mut total_rise = 0.0_f64;
    let mut pen = 1.0_f64;

    let is_flat = rise_end <= EPS;
    let flat_tiles = if is_flat && samples >= 6 {
        surface.flat_tiles()
    } else {
        None
    };
    let occ_z_mask = if flat_tiles.is_some() {
        index.occ_z_mask()
    } else {
        None
    };
    let clear_wall_thresh = {
        let cfg = surface.graph_config();
        let clearance = cfg.wall_clearance_cells.max(0) as f32;
        let buffer = cfg.wall_buffer_cells.clamp(0, 2) as f32;
        clearance + buffer
    };

    let mut k = 0usize;
    while k <= samples {
        let t = k as f64 / samples as f64;
        let px = a.x + t * dx;
        let py = a.y + t * dy;
        let pz = a.z + t * dz;
        let cx = (px / res).floor() as i32;
        let cy = (py / res).floor() as i32;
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
                    if torso_ok {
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
                        let mut k_end = ((t_exit * samples as f64).floor() as usize).clamp(k, samples);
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
                        prev_disk = None;
                        k = k_end + 1;
                        continue;
                    }
                }
            }
        }
        if (cx, cy) != last_col {
            last_col = (cx, cy);
            let (cell, idx) = column_ground_surface_at_col(index, cx, cy, pz, res, dev_tol)?;
            if let Some(prev) = prev_cz {
                let diff = (cell.z - prev).abs();
                if diff > step_cells {
                    return None;
                }
                total_rise += diff as f64 * res;
            }
            prev_cz = Some(cell.z);
            pen = smooth_wall_penalty_idx(surface, idx);
            if !pen.is_finite() {
                return None;
            }
            let disk =
                torso_clear_checked_spec(index, px, py, cx, cy, cell.z, &spec, prev_disk)?;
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
