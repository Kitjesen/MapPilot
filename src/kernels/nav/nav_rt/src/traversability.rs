//! Pure-Rust traversability geometry, 2D safety/risk grids, unified 3D rolling exploration
//! & multi-level surface extraction, and PointCloud2 packing for `lingtu_traversability_dds`.

use lingtu_map_core_rs::common::{CloudSlice, LT_MAP_CLOUD_XYZ_F32_INTERLEAVED};
use lingtu_map_core_rs::exploration_projection::LtMapExplorationProjectionConfig;
use lingtu_map_core_rs::rolling_occupancy::{
    LtMapRollingOccConfig, LtMapRollingOccFrameParams, RollingOccupancyGrid,
};
use lingtu_mls_core::{extract_surfaces_with_free, SurfaceCell, SurfaceConfig};
use lingtu_zenoh_bus::generated::messages as msg;

pub use crate::transform::{Pose6D, RigidTransform, TransformBuffer};
pub use lingtu_explore_core_rs::{SURFACE_FLAG_FRONTIER, SURFACE_FLAG_STAIR};

// ============================================================================
// 2D Safety & Risk Grids
// ============================================================================

#[derive(Clone, Debug)]
pub struct SafetyGrid2D {
    pub rows: usize,
    pub cols: usize,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub data: Vec<f32>,
}

impl SafetyGrid2D {
    pub fn new(rows: usize, cols: usize, resolution: f64, origin_x: f64, origin_y: f64, fill: f32) -> Self {
        Self {
            rows,
            cols,
            resolution,
            origin_x,
            origin_y,
            data: vec![fill; rows * cols],
        }
    }

    #[inline]
    pub fn world_to_cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let col = ((x - self.origin_x) / self.resolution).floor() as isize;
        let row = ((y - self.origin_y) / self.resolution).floor() as isize;
        if row >= 0 && (row as usize) < self.rows && col >= 0 && (col as usize) < self.cols {
            Some((row as usize, col as usize))
        } else {
            None
        }
    }

    #[inline]
    pub fn index(&self, row: usize, col: usize) -> usize {
        row * self.cols + col
    }
}

/// Convert a terrain metric into the shared `[0, 100]` traversability contract:
/// `< soft` -> `0`, `[soft, hard)` -> `[40, 80)` slowdown, `>= hard` -> `100` hard obstacle.
pub fn graded_risk_cost(value: f64, soft_thre: f64, hard_thre: f64) -> f32 {
    if !value.is_finite() || !soft_thre.is_finite() || !hard_thre.is_finite() || soft_thre < 0.0 || hard_thre <= soft_thre {
        return 100.0;
    }
    if value < soft_thre {
        return 0.0;
    }
    if value >= hard_thre {
        return 100.0;
    }
    let ratio = ((value - soft_thre) / (hard_thre - soft_thre)).clamp(0.0, 1.0);
    (40.0 + 40.0 * ratio) as f32
}

// ============================================================================
// Unified 3D Rolling Occupancy, Multi-Level Surface & 2D Projection Pipeline
// ============================================================================

pub struct ExplorationSnapshotOut {
    pub grid: SafetyGrid2D,
    pub observed: Vec<u8>,
    pub traversability: SafetyGrid2D,
    pub surfaces: Vec<msg::SurfaceNode3D>,
    pub generation: u64,
    pub stamp_ns: i64,
    pub free_cells: usize,
    pub occupied_cells: usize,
    pub unknown_cells: usize,
}

pub struct RollingExplorationMap {
    occ: RollingOccupancyGrid,
    initialized: bool,
    frame_generation: u64,
    obstacle_min_z: f32,
    obstacle_max_z: f32,
    inflation_radius_m: f32,
    soft_height_m: f64,
    hard_height_m: f64,
    soft_slope_deg: f64,
    hard_slope_deg: f64,
}

impl RollingExplorationMap {
    pub fn new(
        size_xy: i32,
        size_z: i32,
        resolution_m: f64,
        max_ray_range_m: f64,
        obstacle_min_z: f32,
        obstacle_max_z: f32,
        inflation_radius_m: f32,
    ) -> Result<Self, String> {
        let log_odds = |p: f64| (p / (1.0 - p)).ln();
        let roll_margin = |s: i32| ((s / 4).max(1)).min((s - 1) / 2);
        let occ = RollingOccupancyGrid::new(LtMapRollingOccConfig {
            size_x: size_xy,
            size_y: size_xy,
            size_z,
            roll_margin_x: roll_margin(size_xy),
            roll_margin_y: roll_margin(size_xy),
            roll_margin_z: roll_margin(size_z),
            resolution_m,
            max_ray_range_m,
            hit_log_odds: log_odds(0.70),
            miss_log_odds: -log_odds(0.46),
            min_log_odds: log_odds(0.12),
            max_log_odds: log_odds(0.97),
            occupied_probability: 0.65,
            inflation_radius_m: 0.0,
            inflation_z_up_m: 0.0,
            inflation_z_down_m: 0.0,
            ground_height_m: 0.0,
            local_update_range_x_m: 0.5 * (size_xy as f64) * resolution_m,
            local_update_range_y_m: 0.5 * (size_xy as f64) * resolution_m,
            local_update_range_z_m: 0.5 * (size_z as f64) * resolution_m,
            decay_after_ns: 0,
            decay_factor: 1.0,
            auto_roll: 1,
            reject_out_of_order: 0,
            _pad: [0; 6],
        })
        .map_err(|e| e.message)?;
        Ok(Self {
            occ,
            initialized: false,
            frame_generation: 0,
            obstacle_min_z,
            obstacle_max_z,
            inflation_radius_m,
            soft_height_m: 0.14,
            hard_height_m: 0.25,
            soft_slope_deg: 20.0,
            hard_slope_deg: 35.0,
        })
    }

    pub fn with_terrain_thresholds(
        mut self,
        soft_height_m: f64,
        hard_height_m: f64,
        soft_slope_deg: f64,
        hard_slope_deg: f64,
    ) -> Self {
        if soft_height_m.is_finite() && hard_height_m.is_finite() && soft_height_m >= 0.0 && hard_height_m > soft_height_m {
            self.soft_height_m = soft_height_m;
            self.hard_height_m = hard_height_m;
        }
        if soft_slope_deg.is_finite() && hard_slope_deg.is_finite() && soft_slope_deg >= 0.0 && hard_slope_deg > soft_slope_deg {
            self.soft_slope_deg = soft_slope_deg;
            self.hard_slope_deg = hard_slope_deg;
        }
        self
    }

    pub fn clear(&mut self) {
        self.initialized = false;
        self.frame_generation = 0;
    }

    /// Extracts 3D multi-level standable surfaces directly from the rolling 3D occupancy
    /// bitmaps via `mls_core::extract_surfaces_with_free`, computing per-layer plane-fit
    /// slope, single-step risk, per-layer 3D wall clearance, and 3D frontier/stair tags.
    fn extract_multi_level_surfaces_with_base(&self) -> (Vec<msg::SurfaceNode3D>, Vec<u8>, f64) {
        let cfg = self.occ.config();
        let sx = cfg.size_x;
        let sy = cfg.size_y;
        let res = cfg.resolution_m;
        if sx <= 0 || sy <= 0 || !(res > 0.0) {
            return (Vec::new(), Vec::new(), 0.0);
        }
        let (occ_vox, _free_vox, origin) = self.occ.extract_observed_voxels();
        if occ_vox.is_empty() {
            return (Vec::new(), Vec::new(), origin[2]);
        }
        let occ_cells: Vec<SurfaceCell> = occ_vox
            .into_iter()
            .map(|v| SurfaceCell::new(v[0], v[1], v[2]))
            .collect();
        let clearance_cells = ((0.65 / res).ceil() as i32).max(2);
        // Pass empty known-free so grazing LiDAR rays through a flat floor's own 0.20 m
        // voxel layer cannot block bounded 1-pass closing across <= 2-cell (40 cm) interior
        // shadow holes; 1-pass closing never extends off open drop lips or bridges >= 0.6 m voids.
        let smap = extract_surfaces_with_free(
            &occ_cells,
            &[],
            SurfaceConfig {
                clearance_cells,
                closing_passes: 1,
                closing_radius_cells: 1.0,
            },
        );
        let plane = (sx as usize) * (sy as usize);
        let mut columns: Vec<Vec<(i32, f64)>> = vec![Vec::new(); plane];
        let is_free = |lx: i32, ly: i32, lz: i32| -> bool {
            self.occ.is_logical_observed(lx, ly, lz) && !self.occ.is_logical_occupied(lx, ly, lz)
        };
        let free_below = |lx: i32, ly: i32, lz: i32| -> bool {
            is_free(lx, ly, lz - 1) || is_free(lx, ly, lz - 2)
        };
        let insert_col = |columns: &mut [Vec<(i32, f64)>], cell: SurfaceCell, z_m: f64| {
            let col_vec = &mut columns[(cell.y as usize) * (sx as usize) + (cell.x as usize)];
            if !col_vec.iter().any(|&(ez, _)| ez == cell.z) {
                col_vec.push((cell.z, z_m));
            }
        };
        let admit = |columns: &mut [Vec<(i32, f64)>], cell: SurfaceCell, z_m: f64| -> bool {
            if cell.x < 0 || cell.x >= sx || cell.y < 0 || cell.y >= sy {
                return false;
            }
            // Only admit surfaces whose free headroom above has actually been observed;
            // prevents Floor 1 ceiling-underside hits from registering as explored Floor 2.
            let headroom_observed = (1..=2).any(|dz| is_free(cell.x, cell.y, cell.z + dz));
            if !headroom_observed {
                return false;
            }
            insert_col(columns, cell, z_m);
            true
        };
        let mut deferred_cols: Vec<Vec<(i32, f64)>> = vec![Vec::new(); plane];
        let mut bfs: Vec<(i32, i32, i32, usize)> = Vec::new();
        for &cell in &smap.observed {
            // Sub-voxel measured top elevation eliminates 0.20 m voxel-boundary step jumps
            // when a floor or stair landing straddles a voxel plane (e.g. z = 1.800 m).
            let z_m = self
                .occ
                .logical_hit_z_bounds(cell.x, cell.y, cell.z)
                .map_or(origin[2] + (cell.z as f64 + 0.5) * res, |(_, z_max)| z_max);
            if admit(&mut columns, cell, z_m) {
                bfs.push((cell.x, cell.y, cell.z, 0));
            } else if cell.x >= 0
                && cell.x < sx
                && cell.y >= 0
                && cell.y < sy
                && !free_below(cell.x, cell.y, cell.z)
                && !(1..=clearance_cells)
                    .any(|dz| self.occ.is_logical_occupied(cell.x, cell.y, cell.z + dz))
            {
                let col_vec = &mut deferred_cols[(cell.y as usize) * (sx as usize) + (cell.x as usize)];
                if !col_vec.iter().any(|&(ez, _)| ez == cell.z) {
                    col_vec.push((cell.z, z_m));
                }
            }
        }
        // Bounded multi-hop BFS from headroom-observed seeds across grazing-ray ground sheets
        // (4-connected, |ez - cell.z| <= 1, solid below, clear headroom). Ceilings stay rejected
        // via `free_below` and vertical disconnection, while outdoor ground reaches the full window.
        let max_hops = (sx + sy) as usize;
        let mut qh = 0usize;
        while qh < bfs.len() {
            let (cx, cy, cz, hops) = bfs[qh];
            qh += 1;
            if hops >= max_hops {
                continue;
            }
            for &(dx, dy) in &[(-1, 0), (1, 0), (0, -1), (0, 1)] {
                let (nx, ny) = (cx + dx, cy + dy);
                if nx < 0 || nx >= sx || ny < 0 || ny >= sy {
                    continue;
                }
                let col = &mut deferred_cols[(ny as usize) * (sx as usize) + (nx as usize)];
                let mut i = 0;
                while i < col.len() {
                    let (nz, nz_m) = col[i];
                    if (nz - cz).abs() <= 1 {
                        col.swap_remove(i);
                        insert_col(&mut columns, SurfaceCell::new(nx, ny, nz), nz_m);
                        bfs.push((nx, ny, nz, hops + 1));
                    } else {
                        i += 1;
                    }
                }
            }
        }
        let mut inferred_admit: Vec<(SurfaceCell, f64)> = Vec::with_capacity(smap.inferred.len());
        for &cell in &smap.inferred {
            // Reject closing across confirmed solid-ground voids (e.g. 0.2-0.4 m trenches where
            // LiDAR rays carved free air below `z`), while keeping grazing-shadow closing on
            // floating stair slabs whose flanking observed solid cells also sit over free air.
            if free_below(cell.x, cell.y, cell.z) {
                let mut flank_solid = 0usize;
                let mut flank_air_below = 0usize;
                for dy in -2..=2 {
                    for dx in -2..=2 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let (nx, ny) = (cell.x + dx, cell.y + dy);
                        if nx < 0 || nx >= sx || ny < 0 || ny >= sy {
                            continue;
                        }
                        let has_obs = columns[(ny as usize) * (sx as usize) + (nx as usize)]
                            .iter()
                            .any(|&(ez, _)| ez == cell.z);
                        if has_obs {
                            flank_solid += 1;
                            if is_free(nx, ny, cell.z - 1) {
                                flank_air_below += 1;
                            }
                        }
                    }
                }
                let slab_over_air = flank_solid > 0 && flank_air_below * 2 >= flank_solid;
                if !slab_over_air {
                    continue;
                }
            }
            let mut sum = 0.0_f64;
            let mut cnt = 0usize;
            for dy in -2..=2 {
                for dx in -2..=2 {
                    let (nx, ny) = (cell.x + dx, cell.y + dy);
                    if nx < 0 || nx >= sx || ny < 0 || ny >= sy {
                        continue;
                    }
                    if let Some(&(_, nz_m)) = columns[(ny as usize) * (sx as usize) + (nx as usize)]
                        .iter()
                        .find(|&&(ez, _)| ez == cell.z)
                    {
                        sum += nz_m;
                        cnt += 1;
                    }
                }
            }
            let z_m = if cnt > 0 {
                sum / (cnt as f64)
            } else {
                origin[2] + (cell.z as f64 + 0.5) * res
            };
            inferred_admit.push((cell, z_m));
        }
        for (cell, z_m) in inferred_admit {
            admit(&mut columns, cell, z_m);
        }
        for col_vec in &mut columns {
            col_vec.sort_unstable_by_key(|&(z, _)| z);
        }

        let closest_z_in = |cx: i32, cy: i32, ref_z_m: f64, max_dz_m: f64| -> Option<(i32, f64)> {
            if cx < 0 || cx >= sx || cy < 0 || cy >= sy {
                return None;
            }
            let list = &columns[(cy as usize) * (sx as usize) + (cx as usize)];
            let mut best: Option<(f64, i32, f64)> = None;
            for &(nz, nz_m) in list {
                let diff = (nz_m - ref_z_m).abs();
                if diff <= max_dz_m + 1e-6 && best.is_none_or(|b| diff < b.0) {
                    best = Some((diff, nz, nz_m));
                }
            }
            best.map(|(_, nz, nz_m)| (nz, nz_m))
        };

        let fit_r = ((0.4 / res).round() as i32).clamp(2, 4);
        let wall_r = ((self.inflation_radius_m as f64 / res).floor() as i32).max(0);
        let wall_r_sq = (self.inflation_radius_m as f64) * (self.inflation_radius_m as f64) + 1e-9;
        let rad2deg = 180.0 / std::f64::consts::PI;
        let cap = smap.observed.len() + smap.inferred.len();
        let mut out = Vec::with_capacity(cap);
        let mut base_costs = Vec::with_capacity(cap);

        for ly in 0..sy {
            for lx in 0..sx {
                let list = &columns[(ly as usize) * (sx as usize) + (lx as usize)];
                for &(lz, z_m) in list {
                    let mut max_step_m = 0.0_f64;
                    let mut neighbor_count = 0usize;
                    for dy in -1..=1 {
                        for dx in -1..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            if let Some((_, nz_m)) = closest_z_in(lx + dx, ly + dy, z_m, 0.45) {
                                let step_m = (nz_m - z_m).abs();
                                // Downward under-stair floor jumps (>0.28 m) off floating slabs belong
                                // to a lower sheet (real drops are guarded by `confirmed_void`);
                                // solid-ground curbs and upward steps up to 0.45 m remain penalized.
                                if nz_m >= z_m || step_m <= 0.28 + 1e-6 || !free_below(lx, ly, lz) {
                                    max_step_m = max_step_m.max(step_m);
                                    neighbor_count += 1;
                                }
                            }
                        }
                    }
                    if neighbor_count == 0 {
                        continue;
                    }

                    // Body-scale 3D plane fit via connected-sheet BFS (<= 0.28 m per step) inside
                    // `[-fit_r..=fit_r]^2` so open-underside floors beneath floating stairs cannot
                    // jump across gaps and contaminate stair roughness.
                    let mut count = 0.0_f64;
                    let (mut sx_m, mut sy_m, mut sz_m) = (0.0_f64, 0.0_f64, 0.0_f64);
                    let (mut sxx, mut sxy, mut syy) = (0.0_f64, 0.0_f64, 0.0_f64);
                    let (mut sxz, mut syz, mut szz) = (0.0_f64, 0.0_f64, 0.0_f64);
                    let side = (2 * fit_r + 1) as usize;
                    let mut seen = [false; 81];
                    let mut queue = [(0i32, 0i32, 0.0_f64); 81];
                    let (mut qh, mut qt) = (0usize, 0usize);
                    seen[(fit_r as usize) * side + (fit_r as usize)] = true;
                    queue[qt] = (0, 0, z_m);
                    qt += 1;
                    while qh < qt {
                        let (dx, dy, cz_m) = queue[qh];
                        qh += 1;
                        let dxm = (dx as f64) * res;
                        let dym = (dy as f64) * res;
                        let dzm = cz_m - z_m;
                        count += 1.0;
                        sx_m += dxm;
                        sy_m += dym;
                        sz_m += dzm;
                        sxx += dxm * dxm;
                        sxy += dxm * dym;
                        syy += dym * dym;
                        sxz += dxm * dzm;
                        syz += dym * dzm;
                        szz += dzm * dzm;
                        for ndy in -1..=1 {
                            let ny = dy + ndy;
                            if ny < -fit_r || ny > fit_r {
                                continue;
                            }
                            for ndx in -1..=1 {
                                if ndx == 0 && ndy == 0 {
                                    continue;
                                }
                                let nx = dx + ndx;
                                if nx < -fit_r || nx > fit_r {
                                    continue;
                                }
                                let si = ((ny + fit_r) as usize) * side + ((nx + fit_r) as usize);
                                if seen[si] {
                                    continue;
                                }
                                // Match `step_hard` (`>= 0.30 m` on `0.20 m` voxels) so 54-56 deg ramps
                                // stay in the plane-fit sheet instead of splitting across a 0.28..0.30 m blind band.
                                if let Some((_, nz_m)) = closest_z_in(lx + nx, ly + ny, cz_m, 0.30) {
                                    seen[si] = true;
                                    queue[qt] = (nx, ny, nz_m);
                                    qt += 1;
                                }
                            }
                        }
                    }
                    let (slope_deg, roughness_m) = if count >= 3.0 {
                        let inv = 1.0 / count;
                        let (mx, my, mz) = (sx_m * inv, sy_m * inv, sz_m * inv);
                        let cxx = sxx - count * mx * mx;
                        let cxy = sxy - count * mx * my;
                        let cyy = syy - count * my * my;
                        let cxz = sxz - count * mx * mz;
                        let cyz = syz - count * my * mz;
                        let czz = szz - count * mz * mz;
                        let det = cxx * cyy - cxy * cxy;
                        let (a, b) = if det > 1e-8 {
                            ((cyy * cxz - cxy * cyz) / det, (cxx * cyz - cxy * cxz) / det)
                        } else if cxx > 1e-8 {
                            (cxz / cxx, 0.0)
                        } else if cyy > 1e-8 {
                            (0.0, cyz / cyy)
                        } else {
                            (0.0, 0.0)
                        };
                        let ssr = (czz - a * cxz - b * cyz).max(0.0);
                        (a.hypot(b).atan() * rad2deg, (ssr * inv).sqrt())
                    } else {
                        (0.0, 0.0)
                    };

                    // On coarse voxel grids (e.g. res=0.20 m), a smooth ramp must step by 1 voxel;
                    // rely on body-scale plane slope & RMS roughness for 1-voxel transitions and
                    // treat multi-voxel jumps (> max(hard_height_m, 1.5*res)) as hard cliffs.
                    let step_soft = self.soft_height_m.max(res + 0.01);
                    let step_hard = self.hard_height_m.max(1.5 * res - 1e-6);
                    let mut base_cost = graded_risk_cost(slope_deg, self.soft_slope_deg, self.hard_slope_deg)
                        .max(graded_risk_cost(max_step_m, step_soft, step_hard))
                        .max(graded_risk_cost(roughness_m, 0.07, 0.14));

                    // Confirmed negative-obstacle protection: if an adjacent column has no walkable
                    // support within 0.45 m of `z_m` and LiDAR rays observed empty free air >= 2 voxels
                    // below `lz` (loading dock / open stairwell void), block the exposed lip and never
                    // treat that drop as an exploration frontier.
                    let mut confirmed_drop = false;
                    let mut touches_unknown = false;
                    for &(dx, dy) in &[(-1, 0), (1, 0), (0, -1), (0, 1)] {
                        let (nx, ny) = (lx + dx, ly + dy);
                        if nx < 0 || nx >= sx || ny < 0 || ny >= sy {
                            continue;
                        }
                        if closest_z_in(nx, ny, z_m, 0.35).is_some() {
                            continue;
                        }
                        let wall_adj = self.occ.is_logical_occupied(nx, ny, lz + 1)
                            || self.occ.is_logical_occupied(nx, ny, lz + 2);
                        if wall_adj {
                            continue;
                        }
                        let free_at = |kz: i32| {
                            self.occ.is_logical_observed(nx, ny, kz)
                                && !self.occ.is_logical_occupied(nx, ny, kz)
                        };
                        let nx2 = lx + 2 * dx;
                        let ny2 = ly + 2 * dy;
                        let in2 = nx2 >= 0 && nx2 < sx && ny2 >= 0 && ny2 < sy;
                        let k1_deep_free = free_at(lz) && (free_at(lz - 1) || free_at(lz - 2));
                        let k2_no_support = in2
                            && closest_z_in(nx2, ny2, z_m, 0.35).is_none()
                            && !(0..=2)
                                .any(|dz| self.occ.is_logical_occupied(nx2, ny2, lz + dz));
                        let confirmed_void = k1_deep_free
                            && k2_no_support
                            && closest_z_in(nx, ny, z_m, 0.45).is_none()
                            && closest_z_in(nx2, ny2, z_m, 0.45).is_none()
                            && (self.occ.is_logical_observed(nx2, ny2, lz)
                                || self.occ.is_logical_observed(nx2, ny2, lz - 1)
                                || self.occ.is_logical_observed(nx2, ny2, lz - 2))
                            && !self.occ.is_logical_occupied(nx2, ny2, lz - 1);
                        // Ascending stairs above LiDAR eye height can have grazing free rays at
                        // `lz` and open-underside free rays below from Floor 1; at ~20 deg,
                        // 3 cells share one 0.20 m Z tier, and a 1-cell scan hole inside a
                        // floating stair tread must not fire a false drop barrier. However, a
                        // 2-cell (0.40 m) gap with confirmed deep free air at k=1 and no support
                        // in k=1..=2 at/above `lz` is a real trench/drop, not an ascending stair,
                        // so a raised opposite bank at k=3 must never override confirmed_drop.
                        let uphill_stair = !(k1_deep_free && k2_no_support)
                            && ((1..=3).any(|k| {
                                closest_z_in(lx - k * dx, ly - k * dy, z_m, 0.65)
                                    .is_some_and(|(_, pz_m)| pz_m < z_m - 0.05)
                            }) || (2..=3).any(|k| {
                                let ax = lx + k * dx;
                                let ay = ly + k * dy;
                                ax >= 0
                                    && ax < sx
                                    && ay >= 0
                                    && ay < sy
                                    && (1..=2)
                                        .any(|dz| self.occ.is_logical_occupied(ax, ay, lz + dz))
                            }));
                        if confirmed_void {
                            confirmed_drop = true;
                        } else if uphill_stair {
                            touches_unknown = true;
                        } else if !self.occ.is_logical_observed(nx, ny, lz)
                            || !self.occ.is_logical_observed(nx, ny, lz + 1)
                            || !self.occ.is_logical_observed(nx, ny, lz - 1)
                        {
                            touches_unknown = true;
                        }
                    }
                    if confirmed_drop {
                        base_cost = base_cost.max(95.0);
                    }

                    // Per-layer 3D wall inflation: inflate when a nearby column has body-height
                    // occupancy without a connected walkable surface at this floor (protects rising
                    // stair treads while still inflating 0.4-0.8 m tables/crates/walls).
                    let mut cost = base_cost;
                    if cost < 80.0 && wall_r > 0 {
                        'wall: for dy in -wall_r..=wall_r {
                            let dym = (dy as f64) * res;
                            for dx in -wall_r..=wall_r {
                                if dx == 0 && dy == 0 {
                                    continue;
                                }
                                let dxm = (dx as f64) * res;
                                if dxm * dxm + dym * dym > wall_r_sq {
                                    continue;
                                }
                                let (nx, ny) = (lx + dx, ly + dy);
                                if closest_z_in(nx, ny, z_m, 0.35).is_some() {
                                    continue;
                                }
                                for kz in (lz + 1)..=(lz + clearance_cells) {
                                    if self.occ.is_logical_occupied(nx, ny, kz) {
                                        if kz == lz + 1 {
                                            let top_z = self
                                                .occ
                                                .logical_hit_z_bounds(nx, ny, kz)
                                                .map_or(
                                                    origin[2] + (kz as f64 + 0.5) * res,
                                                    |(_, z_max)| z_max,
                                                );
                                            if top_z - z_m < self.hard_height_m - 1e-6 {
                                                continue;
                                            }
                                        }
                                        cost = 100.0;
                                        break 'wall;
                                    }
                                }
                            }
                        }
                    }

                    let mut flags = 0u8;
                    if cost <= 68.0 {
                        if touches_unknown {
                            flags |= SURFACE_FLAG_FRONTIER;
                        }
                        if slope_deg >= 12.0 || max_step_m >= 0.08 {
                            flags |= SURFACE_FLAG_STAIR;
                        }
                    }

                    out.push(msg::SurfaceNode3D {
                        row: ly,
                        col: lx,
                        z_m: z_m as f32,
                        terrain_cost: cost.clamp(0.0, 100.0).round() as u8,
                        flags,
                    });
                    base_costs.push(base_cost.clamp(0.0, 100.0).round() as u8);
                }
            }
        }
        (out, base_costs, origin[2])
    }

    /// Single-pipeline 3D update: updates rolling 3D occupancy, extracts multi-level 3D
    /// surfaces with slope/step/roughness/drop/wall-inflation costs, and derives both the
    /// uninflated `/nav/traversability` risk grid and the inflated 2D exploration grid.
    pub fn update(
        &mut self,
        xyz: &[f32],
        sensor_origin: [f64; 3],
        robot_z: f64,
        stamp_ns: i64,
    ) -> Result<ExplorationSnapshotOut, String> {
        if !self.initialized {
            self.occ
                .reset("map", sensor_origin[0], sensor_origin[1], sensor_origin[2], stamp_ns.max(0))
                .map_err(|e| e.message)?;
            self.initialized = true;
        }
        let cloud = CloudSlice {
            layout: LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
            point_count: xyz.len() / 3,
            interleaved: xyz,
            x: &[],
            y: &[],
            z: &[],
            precise_xyz: None,
        };
        let params = LtMapRollingOccFrameParams {
            stamp_ns: stamp_ns.max(0),
            decay_stamp_ns: stamp_ns.max(0),
            sensor_origin_x_m: sensor_origin[0],
            sensor_origin_y_m: sensor_origin[1],
            sensor_origin_z_m: sensor_origin[2],
        };
        let _ = self.occ.update(&cloud, "map", &params).map_err(|e| e.message)?;

        let (surfaces, base_costs, origin_z) = self.extract_multi_level_surfaces_with_base();
        let cfg = self.occ.config();
        let sx = cfg.size_x as usize;
        let sy = cfg.size_y as usize;
        let res = cfg.resolution_m;
        let plane = sx * sy;
        let mut grid_data = vec![0.0_f32; plane];
        let mut observed = vec![0u8; plane];
        // When 3D surfaces exist, per-layer 3D wall inflation handles obstacles cleanly without
        // falsely inflating walkable uphill ramps/stairs from the flat Z slice.
        let proj_inflation = if surfaces.is_empty() { self.inflation_radius_m } else { 0.0 };
        let summary = self
            .occ
            .project_exploration_2d_into(
                &LtMapExplorationProjectionConfig {
                    robot_z_m: robot_z as f32,
                    obstacle_min_z_m: self.obstacle_min_z,
                    obstacle_max_z_m: self.obstacle_max_z,
                    inflation_radius_m: proj_inflation,
                },
                &mut grid_data,
                &mut observed,
            )
            .map_err(|e| e.message)?;

        // Project the active-level 3D surface per XY column closest to robot_z, guarding
        // against upper-floor decks overwriting a lower-floor wall directly beneath them.
        let mut best: Vec<Option<(f64, u8, u8)>> = vec![None; plane];
        let z_obs_lo = robot_z + f64::from(self.obstacle_min_z);
        for (node, &base_cost) in surfaces.iter().zip(&base_costs) {
            if node.row < 0 || node.col < 0 || (node.row as usize) >= sy || (node.col as usize) >= sx {
                continue;
            }
            let sz = f64::from(node.z_m);
            if !sz.is_finite() || sz < robot_z - 1.5 || sz > robot_z + 1.8 {
                continue;
            }
            if sz > robot_z + 1.1 && res > 0.0 {
                let z0 = ((z_obs_lo - origin_z) / res).floor() as i32;
                let z1 = (((sz - 0.35) - origin_z) / res).floor() as i32;
                let lower_wall = (z0.max(0)..=z1.min(cfg.size_z - 1))
                    .any(|lz| self.occ.is_logical_occupied(node.col, node.row, lz));
                if lower_wall {
                    continue;
                }
            }
            let idx = (node.row as usize) * sx + (node.col as usize);
            let dz = (sz - robot_z).abs();
            if best[idx].is_none_or(|(prev_dz, _, _)| dz < prev_dz) {
                best[idx] = Some((dz, base_cost, node.terrain_cost));
            }
        }

        let mut trav_data = vec![100.0_f32; plane];
        let mut fallback_obs: Vec<usize> = Vec::new();
        for idx in 0..plane {
            if let Some((_, base_cost, inf_cost)) = best[idx] {
                observed[idx] = 1;
                trav_data[idx] = base_cost as f32;
                grid_data[idx] = inf_cost as f32;
            } else if observed[idx] != 0 {
                trav_data[idx] = grid_data[idx];
                if grid_data[idx] >= 80.0 {
                    fallback_obs.push(idx);
                }
            }
        }
        // Circularly inflate 2D-fallback hard obstacle cells without overwriting valid 3D
        // surfaces (which already have per-layer 3D wall inflation at their own elevation).
        if !fallback_obs.is_empty() && self.inflation_radius_m > 0.0 && res > 0.0 {
            let inf_r = f64::from(self.inflation_radius_m);
            let inf_r_sq = inf_r * inf_r + 1e-9;
            let inf_cells = ((inf_r / res).ceil() as i32).min(sx.max(sy) as i32);
            let mut offsets: Vec<(i32, i32)> = Vec::new();
            for dy in -inf_cells..=inf_cells {
                let dym = (dy as f64) * res;
                for dx in -inf_cells..=inf_cells {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let dxm = (dx as f64) * res;
                    if dxm * dxm + dym * dym <= inf_r_sq {
                        offsets.push((dx, dy));
                    }
                }
            }
            let sx_i = sx as i32;
            let sy_i = sy as i32;
            for idx in fallback_obs {
                let cy = (idx / sx) as i32;
                let cx = (idx % sx) as i32;
                for &(dx, dy) in &offsets {
                    let (nx, ny) = (cx + dx, cy + dy);
                    if nx < 0 || nx >= sx_i || ny < 0 || ny >= sy_i {
                        continue;
                    }
                    let nidx = (ny as usize) * sx + (nx as usize);
                    if best[nidx].is_none() {
                        grid_data[nidx] = 100.0;
                        observed[nidx] = 1;
                    }
                }
            }
        }
        let mut free_cells = 0usize;
        let mut occupied_cells = 0usize;
        let mut unknown_cells = 0usize;
        for idx in 0..plane {
            if observed[idx] == 0 {
                unknown_cells += 1;
            } else if !grid_data[idx].is_finite() || grid_data[idx] >= 80.0 {
                occupied_cells += 1;
            } else {
                free_cells += 1;
            }
        }
        let rows = summary.meta.rows as usize;
        let cols = summary.meta.cols as usize;
        let grid = SafetyGrid2D {
            rows,
            cols,
            resolution: summary.meta.resolution,
            origin_x: summary.meta.origin_x,
            origin_y: summary.meta.origin_y,
            data: grid_data,
        };
        let traversability = SafetyGrid2D {
            rows,
            cols,
            resolution: summary.meta.resolution,
            origin_x: summary.meta.origin_x,
            origin_y: summary.meta.origin_y,
            data: trav_data,
        };
        // Advance monotonically per accepted frame so static saturated scans do not freeze
        // generation and deadlock explore SegmentReplanBarrier.
        self.frame_generation = self.frame_generation.max(self.occ.generation()) + 1;
        Ok(ExplorationSnapshotOut {
            grid,
            observed,
            traversability,
            surfaces,
            generation: self.frame_generation,
            stamp_ns: stamp_ns.max(1),
            free_cells,
            occupied_cells,
            unknown_cells,
        })
    }
}

// ============================================================================
// PointCloud2 Decode (with TF + Self-Filter) & Message Packing
// ============================================================================

pub fn cloud_to_map_xyz(
    msg: &msg::PointCloud2,
    map_body: Option<&RigidTransform>,
    map_odom: Option<&RigidTransform>,
    max_points: usize,
    self_len: f64,
    self_wid: f64,
    self_pad: f64,
) -> Result<(Vec<f32>, usize), &'static str> {
    let layout = msg.xyz_layout(false, true).ok_or("invalid_cloud_layout")?;
    let (ox, oy, oz, step, total) = (layout.ox, layout.oy, layout.oz, layout.step, layout.count);
    let tf: Option<&RigidTransform> = match msg.header.frame_id.as_str() {
        "map" => None,
        "odom" => Some(map_odom.ok_or("map_odom_tf_missing")?),
        "body" | "base_link" | "base" => Some(map_body.ok_or("map_body_pose_missing")?),
        "" => return Err("cloud_frame_empty"),
        _ => return Err("cloud_frame_unsupported"),
    };
    let body_from_map = if self_len > 0.0 && self_wid > 0.0 {
        map_body.map(RigidTransform::inverse)
    } else {
        None
    };
    let half_x = 0.5 * self_len + self_pad;
    let half_y = 0.5 * self_wid + self_pad;
    let stride = if max_points > 0 && total > max_points {
        ((total as f64) / (max_points as f64)).ceil() as usize
    } else {
        1
    };
    let mut xyz = Vec::with_capacity((total / stride + 1) * 3);
    let mut self_filtered = 0usize;
    for i in (0..total).step_by(stride.max(1)) {
        let base = i * step;
        let x = f32::from_le_bytes(msg.data[base + ox..base + ox + 4].try_into().unwrap());
        let y = f32::from_le_bytes(msg.data[base + oy..base + oy + 4].try_into().unwrap());
        let z = f32::from_le_bytes(msg.data[base + oz..base + oz + 4].try_into().unwrap());
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            continue;
        }
        let mp = if let Some(t) = tf {
            t.transform_point([x as f64, y as f64, z as f64])
        } else {
            [x as f64, y as f64, z as f64]
        };
        if let Some(ref bfm) = body_from_map {
            let bp = bfm.transform_point(mp);
            if bp[0].abs() <= half_x && bp[1].abs() <= half_y && bp[2] >= -0.6 && bp[2] <= 0.8 {
                self_filtered += 1;
                continue;
            }
        }
        xyz.push(mp[0] as f32);
        xyz.push(mp[1] as f32);
        xyz.push(mp[2] as f32);
    }
    Ok((xyz, self_filtered))
}

pub fn make_header(stamp_s: f64, frame_id: &str) -> msg::Header {
    let sec = stamp_s.max(0.0).floor() as i32;
    let nanosec = ((stamp_s.max(0.0) - sec as f64) * 1e9).clamp(0.0, 999_999_999.0) as u32;
    msg::Header {
        stamp: msg::Time { sec, nanosec },
        frame_id: frame_id.to_owned(),
    }
}

pub fn to_map_meta(grid: &SafetyGrid2D, stamp: msg::Time) -> msg::MapMetaData {
    msg::MapMetaData {
        map_load_time: stamp,
        resolution: grid.resolution as f32,
        width: grid.cols as u32,
        height: grid.rows as u32,
        origin: msg::Pose {
            position: msg::Point { x: grid.origin_x, y: grid.origin_y, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
    }
}

pub fn to_occupancy_msg(grid: &SafetyGrid2D, stamp_s: f64, frame_id: &str) -> msg::OccupancyGrid {
    let header = make_header(stamp_s, frame_id);
    let data: Vec<u8> = grid
        .data
        .iter()
        .map(|&v| {
            let c = if v.is_finite() { v.clamp(0.0, 100.0) } else { 100.0 };
            c.round() as u8
        })
        .collect();
    msg::OccupancyGrid {
        info: to_map_meta(grid, header.stamp.clone()),
        header,
        data,
    }
}

pub fn encode_trinary_exploration(grid: &SafetyGrid2D, observed: &[u8]) -> Vec<u8> {
    grid.data
        .iter()
        .zip(observed)
        .map(|(&v, &obs)| {
            if obs == 0 {
                255u8 // unknown
            } else if !v.is_finite() || v >= 80.0 {
                100u8 // occupied (matches graded_risk_cost: [40, 80) slowdown, >= hard -> 100)
            } else {
                0u8 // free
            }
        })
        .collect()
}
