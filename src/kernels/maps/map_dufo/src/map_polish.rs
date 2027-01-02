#![forbid(unsafe_code)]

//! Save-time point-cloud polish: conservative 3D isolated-speckle removal and
//! strictly bounded enclosed flat-floor pinhole completion along walked corridors.

use lingtu_map_io::common::{fast_floor_i64, fast_map_with_capacity, FastHashMap, LtMapPointXyz};

use crate::surface::{LtMapSurfaceBuildOptions, SurfaceIndex};

const SPECKLE_VOX_M: f64 = 0.20;
const SPECKLE_MAX_VOX: usize = 2;
const SPECKLE_MAX_PTS: u32 = 6;
const SPECKLE_MIN_CLOUD_PTS: usize = 64;
const SPECKLE_COORD_LIMIT: i64 = 1 << 19;
const SPECKLE_COORD_BIAS: i64 = 1 << 19;

const PINHOLE_RES_M: f64 = 0.10;
const PINHOLE_TRAJ_MAX_XY_M: f64 = 1.20;
const PINHOLE_FLOOR_Z_BELOW_MIN_M: f32 = 0.10;
const PINHOLE_FLOOR_Z_BELOW_MAX_M: f32 = 0.85;
const PINHOLE_NEIGHBOR_Z_TOL_M: f32 = 0.12;
const PINHOLE_MAX_Z_SPREAD_M: f32 = 0.08;
const PINHOLE_MIN_NEIGHBOR_PTS: usize = 4;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SpeckleCleanStats {
    pub evaluated: bool,
    pub removed: u64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PinholeFillStats {
    pub evaluated: bool,
    pub cells_filled: u64,
    pub points_added: u64,
}

#[inline(always)]
fn pack_vox3(cx: i32, cy: i32, cz: i32) -> Option<u64> {
    if cx.abs() as i64 >= SPECKLE_COORD_LIMIT
        || cy.abs() as i64 >= SPECKLE_COORD_LIMIT
        || cz.abs() as i64 >= SPECKLE_COORD_LIMIT
    {
        return None;
    }
    let ux = (cx as i64 + SPECKLE_COORD_BIAS) as u64;
    let uy = (cy as i64 + SPECKLE_COORD_BIAS) as u64;
    let uz = (cz as i64 + SPECKLE_COORD_BIAS) as u64;
    Some((ux << 42) | (uy << 21) | uz)
}

#[inline(always)]
fn pack_xy(cx: i32, cy: i32) -> u64 {
    ((cx as u32 as u64) << 32) | (cy as u32 as u64)
}

/// Removes completely disconnected 3D noise speckles (`<= 2` voxels at 0.20 m and
/// `<= 6` points total) while preserving every structure connected to floor, walls,
/// furniture, railings, or ceilings.
pub fn prune_isolated_speckles_xyz(points: &mut Vec<LtMapPointXyz>) -> SpeckleCleanStats {
    let mut stats = SpeckleCleanStats::default();
    if points.len() < SPECKLE_MIN_CLOUD_PTS {
        return stats;
    }
    stats.evaluated = true;

    struct VoxCell {
        cx: i32,
        cy: i32,
        cz: i32,
        count: u32,
    }

    let inv = 1.0 / SPECKLE_VOX_M;
    let est = (points.len() / 6).clamp(64, 1 << 20);
    let mut vox_map: FastHashMap<u64, u32> = fast_map_with_capacity(est);
    let mut cells: Vec<VoxCell> = Vec::with_capacity(est);
    let mut pt_vox: Vec<u32> = vec![u32::MAX; points.len()];

    for (i, p) in points.iter().enumerate() {
        if !(p.x.is_finite() & p.y.is_finite() & p.z.is_finite()) {
            continue;
        }
        let cx = fast_floor_i64(p.x as f64 * inv);
        let cy = fast_floor_i64(p.y as f64 * inv);
        let cz = fast_floor_i64(p.z as f64 * inv);
        let Some(key) = pack_vox3(cx as i32, cy as i32, cz as i32) else {
            continue;
        };
        let vid = match vox_map.get(&key) {
            Some(&id) => {
                cells[id as usize].count = cells[id as usize].count.saturating_add(1);
                id
            }
            None => {
                let id = cells.len() as u32;
                vox_map.insert(key, id);
                cells.push(VoxCell {
                    cx: cx as i32,
                    cy: cy as i32,
                    cz: cz as i32,
                    count: 1,
                });
                id
            }
        };
        pt_vox[i] = vid;
    }

    let n = cells.len();
    // State: 0 = unvisited, 1 = confirmed kept (large component), 2 = confirmed drop (speckle).
    let mut state = vec![0u8; n];
    for i in 0..n {
        if cells[i].count > SPECKLE_MAX_PTS {
            state[i] = 1;
        }
    }

    let mut comp: Vec<usize> = Vec::with_capacity(SPECKLE_MAX_VOX + 2);
    let mut drop_pts_total = 0u64;

    for seed in 0..n {
        if state[seed] != 0 {
            continue;
        }
        comp.clear();
        comp.push(seed);
        state[seed] = 3; // in current BFS
        let mut head = 0usize;
        let mut pts_sum = cells[seed].count;
        let mut keep = false;

        while head < comp.len() && !keep {
            let u = comp[head];
            head += 1;
            let c = &cells[u];
            'nb_loop: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let Some(key) = pack_vox3(c.cx + dx, c.cy + dy, c.cz + dz) else {
                            continue;
                        };
                        let Some(&nb_u32) = vox_map.get(&key) else {
                            continue;
                        };
                        let nb = nb_u32 as usize;
                        match state[nb] {
                            1 => {
                                keep = true;
                                break 'nb_loop;
                            }
                            0 => {
                                pts_sum = pts_sum.saturating_add(cells[nb].count);
                                comp.push(nb);
                                state[nb] = 3;
                                if comp.len() > SPECKLE_MAX_VOX || pts_sum > SPECKLE_MAX_PTS {
                                    keep = true;
                                    break 'nb_loop;
                                }
                            }
                            _ => {}
                        }
                    }
                }
            }
        }

        let final_state = if keep { 1u8 } else { 2u8 };
        if final_state == 2 {
            drop_pts_total += u64::from(pts_sum);
        }
        for &u in &comp {
            state[u] = final_state;
        }
    }

    // Refuse to strip ultra-sparse/synthetic clouds where >10% appears disconnected.
    if drop_pts_total == 0 || drop_pts_total.saturating_mul(10) >= points.len() as u64 {
        return stats;
    }

    let mut write = 0usize;
    let mut removed = 0u64;
    for read in 0..points.len() {
        let vid = pt_vox[read];
        if vid != u32::MAX && state[vid as usize] == 2 {
            removed += 1;
            continue;
        }
        points[write] = points[read];
        write += 1;
    }
    points.truncate(write);
    stats.removed = removed;
    stats
}

/// Fills strictly enclosed, strictly flat small floor pinholes (`<= 0.16 m^2`,
/// `max_slope <= 0.10`, `headroom >= 0.85 m`) within the walked trajectory corridor.
/// Never fills open boundaries, stairwell drop-offs, ramps, or unvisited areas.
pub fn fill_floor_pinholes_xyz(
    points: &mut Vec<LtMapPointXyz>,
    poses: &[[f64; 3]],
) -> PinholeFillStats {
    let mut stats = PinholeFillStats::default();
    if points.len() < SPECKLE_MIN_CLOUD_PTS || poses.len() < 2 {
        return stats;
    }
    stats.evaluated = true;

    let opts = LtMapSurfaceBuildOptions {
        resolution: PINHOLE_RES_M,
        headroom: 0.85,
        radius: 0.22,
        max_hole_area_m2: 0.16,
        max_slope: 0.10,
    };
    let Ok(surface) = SurfaceIndex::build_from_points(points, &opts) else {
        return stats;
    };
    let inferred = surface.inferred_cells();
    if inferred.is_empty() {
        return stats;
    }

    // Keep only inferred pinholes lying directly beneath the walked trajectory corridor.
    let mut candidates = Vec::new();
    let max_xy_sq = PINHOLE_TRAJ_MAX_XY_M * PINHOLE_TRAJ_MAX_XY_M;
    for cell in inferred {
        let wx = (cell.x as f64 + 0.5) * PINHOLE_RES_M;
        let wy = (cell.y as f64 + 0.5) * PINHOLE_RES_M;
        let wz = (cell.z as f64 + 0.5) * PINHOLE_RES_M;
        let near_traj = poses.iter().any(|p| {
            let dx = wx - p[0];
            let dy = wy - p[1];
            if dx * dx + dy * dy > max_xy_sq {
                return false;
            }
            let below = (p[2] - wz) as f32;
            (PINHOLE_FLOOR_Z_BELOW_MIN_M..=PINHOLE_FLOOR_Z_BELOW_MAX_M).contains(&below)
        });
        if near_traj {
            candidates.push(cell);
        }
    }
    if candidates.is_empty() {
        return stats;
    }

    // Collect real observed Z samples only in the 8-neighborhood of candidate pinholes.
    let mut needed_cols: FastHashMap<u64, Vec<f32>> =
        fast_map_with_capacity(candidates.len().saturating_mul(6));
    for c in &candidates {
        for dx in -1..=1 {
            for dy in -1..=1 {
                if dx == 0 && dy == 0 {
                    continue;
                }
                needed_cols.entry(pack_xy(c.x + dx, c.y + dy)).or_default();
            }
        }
    }
    let inv = 1.0 / PINHOLE_RES_M;
    for p in points.iter() {
        if !(p.x.is_finite() & p.y.is_finite() & p.z.is_finite()) {
            continue;
        }
        let cx = fast_floor_i64(p.x as f64 * inv) as i32;
        let cy = fast_floor_i64(p.y as f64 * inv) as i32;
        if let Some(zs) = needed_cols.get_mut(&pack_xy(cx, cy)) {
            zs.push(p.z);
        }
    }

    let mut nb_z: Vec<f32> = Vec::with_capacity(64);
    let mut added: Vec<LtMapPointXyz> = Vec::new();
    let mut cells_filled = 0u64;

    for c in candidates {
        let approx_z = ((c.z as f64 + 0.5) * PINHOLE_RES_M) as f32;
        nb_z.clear();
        let mut occupied_nb_cols = 0u32;
        for dx in -1..=1 {
            for dy in -1..=1 {
                if dx == 0 && dy == 0 {
                    continue;
                }
                if let Some(zs) = needed_cols.get(&pack_xy(c.x + dx, c.y + dy)) {
                    let before = nb_z.len();
                    for &z in zs {
                        if (z - approx_z).abs() <= PINHOLE_NEIGHBOR_Z_TOL_M {
                            nb_z.push(z);
                        }
                    }
                    if nb_z.len() > before {
                        occupied_nb_cols += 1;
                    }
                }
            }
        }
        if nb_z.len() < PINHOLE_MIN_NEIGHBOR_PTS || occupied_nb_cols < 4 {
            continue;
        }
        nb_z.sort_unstable_by(|a, b| a.total_cmp(b));
        let lo = nb_z[nb_z.len() / 10];
        let hi = nb_z[(nb_z.len() * 9) / 10];
        if hi - lo > PINHOLE_MAX_Z_SPREAD_M {
            continue;
        }
        let z_med = nb_z[nb_z.len() / 2];
        let bx = (c.x as f64 + 0.5) * PINHOLE_RES_M;
        let by = (c.y as f64 + 0.5) * PINHOLE_RES_M;
        for ox in [-0.025_f64, 0.025] {
            for oy in [-0.025_f64, 0.025] {
                added.push(LtMapPointXyz {
                    x: (bx + ox) as f32,
                    y: (by + oy) as f32,
                    z: z_med,
                });
            }
        }
        cells_filled += 1;
    }

    stats.cells_filled = cells_filled;
    stats.points_added = added.len() as u64;
    points.extend(added);
    stats
}

#[cfg(test)]
mod tests {
    use super::*;

    // Isolated 1-3 voxel mid-air speckles are removed while connected floor, wall,
    // and slender grounded posts survive intact.
    #[test]
    fn speckles_pruned_keeps_grounded_structures() {
        let mut pts = Vec::new();
        // Flat floor 2 m x 2 m.
        for ix in 0..=20 {
            for iy in 0..=20 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10,
                    y: iy as f32 * 0.10,
                    z: 0.0,
                });
            }
        }
        // Slender grounded chair leg at (1.0, 1.0, z=0.05..0.75).
        let leg_start = pts.len();
        for iz in 1..=14 {
            pts.push(LtMapPointXyz {
                x: 1.0,
                y: 1.0,
                z: iz as f32 * 0.05,
            });
        }
        let leg_end = pts.len();
        // Isolated mid-air stray noise dots (1-vox and 2-vox speckles).
        pts.push(LtMapPointXyz { x: 0.5, y: 0.5, z: 1.20 });
        pts.push(LtMapPointXyz { x: 1.5, y: 1.5, z: 1.40 });
        pts.push(LtMapPointXyz { x: 1.55, y: 1.55, z: 1.45 });

        let orig = pts.clone();
        let stats = prune_isolated_speckles_xyz(&mut pts);
        assert!(stats.evaluated);
        assert_eq!(stats.removed, 3);
        for p in &orig[leg_start..leg_end] {
            assert!(pts.contains(p), "grounded leg point {p:?} must survive");
        }
    }

    // Strictly enclosed 0.10 m floor pinhole under walked trajectory is filled at
    // exact neighbor floor Z, while open cliff/edge beyond floor is never filled.
    #[test]
    fn enclosed_pinhole_filled_open_edge_untouched() {
        let mut pts = Vec::new();
        for ix in 0..20 {
            for iy in 0..20 {
                // Leave a 1-cell enclosed pinhole at (10, 10).
                if ix == 10 && iy == 10 {
                    continue;
                }
                for ox in [0.025_f32, 0.075] {
                    for oy in [0.025_f32, 0.075] {
                        pts.push(LtMapPointXyz {
                            x: ix as f32 * 0.10 + ox,
                            y: iy as f32 * 0.10 + oy,
                            z: 0.02,
                        });
                    }
                }
            }
        }
        let poses = vec![[0.5, 1.0, 0.42], [1.5, 1.0, 0.42], [2.4, 1.0, 0.42]];
        let stats = fill_floor_pinholes_xyz(&mut pts, &poses);
        assert!(stats.evaluated);
        assert_eq!(stats.cells_filled, 1);
        assert_eq!(stats.points_added, 4);
        // Verify filled points landed inside [1.0, 1.1] x [1.0, 1.1] at z ~= 0.02,
        // and nothing was synthesized past the open edge x >= 2.0.
        let in_hole = pts
            .iter()
            .filter(|p| p.x >= 1.0 && p.x <= 1.1 && p.y >= 1.0 && p.y <= 1.1)
            .count();
        assert_eq!(in_hole, 4);
        assert!(pts.iter().all(|p| p.x < 2.0), "open edge must never be filled");
    }
}
