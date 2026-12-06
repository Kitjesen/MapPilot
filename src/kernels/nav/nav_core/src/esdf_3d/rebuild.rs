use crate::scan_grid::ScanGridView;

use super::{
    load_bits_u64, load_u64_exact, z_range_mask, LocalEsdf3d, INF_SQ_U16,
    REBUILD_SHIFT_XY_M, REBUILD_SHIFT_Z_M,
};

impl LocalEsdf3d {
    /// Rebuild the full 3D ESDF window only when map generation, geofence revision,
    pub fn update_if_needed(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) -> bool {
        self.update_if_needed_for_z_range(
            view,
            center_planning,
            f64::NEG_INFINITY,
            f64::INFINITY,
            map_generation,
            geofence_rev,
        )
    }

    /// Lazy Z-band 3D ESDF update: stamps and solves only the vertical slice band required by
    /// `[z_min_planning, z_max_planning]`. On flat floors this solves only 2 layers instead of 20
    /// (skipping floor voxels and inactive elevations), and incrementally expands on demand if a
    /// subsequent path climbs/descends stairs on the same map generation.
    pub fn update_if_needed_for_z_range(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        z_min_planning: f64,
        z_max_planning: f64,
        map_generation: u64,
        geofence_rev: u64,
    ) -> bool {
        let dx = center_planning[0] - self.window_center[0];
        let dy = center_planning[1] - self.window_center[1];
        let span_z = (self.nz as f64) * (self.res as f64);
        let z_in_window = if !self.valid {
            false
        } else if !z_min_planning.is_finite() || !z_max_planning.is_finite() {
            true
        } else {
            let off_z = if self.gfp_identity { 0.0 } else { self.gfp_trans[2] };
            let z_lo_g = off_z + z_min_planning.min(z_max_planning);
            let z_hi_g = off_z + z_min_planning.max(z_max_planning);
            let cg_z = off_z + center_planning[2];
            let min_origin_z = cg_z - (span_z - 0.30).max(0.20);
            let max_origin_z = cg_z - 0.30_f64.min(0.5 * span_z);
            let out_lo = z_lo_g < self.origin_grid[2] + 0.05
                && self.origin_grid[2] > min_origin_z + (self.res as f64);
            let out_hi = z_hi_g > self.origin_grid[2] + span_z - 0.05
                && self.origin_grid[2] < max_origin_z - (self.res as f64);
            !(out_lo || out_hi)
        };
        let cache_valid = self.valid
            && z_in_window
            && self.last_generation == map_generation
            && self.last_geofence_rev == geofence_rev
            && self.last_check_obstacle == view.grid.check_obstacle()
            && dx * dx + dy * dy < REBUILD_SHIFT_XY_M * REBUILD_SHIFT_XY_M
            && (center_planning[2] - self.window_center[2]).abs() < REBUILD_SHIFT_Z_M;

        if cache_valid {
            let (req_lo, req_hi) = self.z_band_for_planning_range(z_min_planning, z_max_planning);
            let new_lo = self.solved_z_lo.min(req_lo);
            let new_hi = self.solved_z_hi.max(req_hi);
            let union_mask = z_range_mask(new_lo, new_hi);
            let missing_mask = union_mask & !self.solved_mask;
            if missing_mask == 0 {
                return false;
            }
            self.stamp_and_solve_band(view, missing_mask, new_lo, new_hi, false);
            return true;
        }
        self.rebuild_z_band(
            view,
            center_planning,
            z_min_planning,
            z_max_planning,
            map_generation,
            geofence_rev,
        );
        true
    }

    /// Unconditionally rebuild all Z layers of the 3D ESDF from `view` centered at `center_planning`.
    pub fn rebuild(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) {
        self.rebuild_z_band(
            view,
            center_planning,
            f64::NEG_INFINITY,
            f64::INFINITY,
            map_generation,
            geofence_rev,
        );
    }

    /// Unconditionally rebuild only the vertical Z-band covering `[z_min_planning, z_max_planning]`.
    pub fn rebuild_z_band(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        z_min_planning: f64,
        z_max_planning: f64,
        map_generation: u64,
        geofence_rev: u64,
    ) {
        let grid = view.grid;
        self.last_generation = map_generation;
        self.last_geofence_rev = geofence_rev;
        self.last_check_obstacle = grid.check_obstacle();
        self.window_center = center_planning;

        let (gfp_t, gfp_c, gfp_s) = grid.grid_from_planning_transform();
        self.gfp_trans = gfp_t;
        self.gfp_cos = gfp_c;
        self.gfp_sin = gfp_s;
        self.gfp_identity = gfp_t == [0.0, 0.0, 0.0]
            && (gfp_c - 1.0).abs() <= 1e-12
            && gfp_s.abs() <= 1e-12;

        let center_grid = self.to_grid_point(center_planning);
        let res_f64 = self.res as f64;
        let span_z = (self.nz as f64) * res_f64;
        let mut z0 = center_grid[2] + self.z_min_offset_m as f64;
        if z_min_planning.is_finite() && z_max_planning.is_finite() {
            let off_z = if self.gfp_identity { 0.0 } else { self.gfp_trans[2] };
            let gz_lo = off_z + z_min_planning.min(z_max_planning);
            let gz_hi = off_z + z_min_planning.max(z_max_planning);
            if gz_lo < z0 + 0.10 || gz_hi > z0 + span_z - 0.10 {
                let desired_z0 = 0.5 * (gz_lo + gz_hi) - 0.5 * span_z;
                let lo_bound = center_grid[2] - (span_z - 0.30).max(0.20);
                let hi_bound = center_grid[2] - 0.30_f64.min(0.5 * span_z);
                z0 = desired_z0.clamp(lo_bound, hi_bound);
            }
        }
        // Snap window origin onto multiples of `res` so stationary walls do not shimmer
        // across ESDF cell boundaries as the robot moves.
        self.origin_grid = [
            ((center_grid[0] - 0.5 * (self.nx as f64) * res_f64) / res_f64).floor() * res_f64,
            ((center_grid[1] - 0.5 * (self.ny as f64) * res_f64) / res_f64).floor() * res_f64,
            (z0 / res_f64).floor() * res_f64,
        ];
        let half_res = 0.5 * res_f64;
        self.origin_center = [
            self.origin_grid[0] + half_res,
            self.origin_grid[1] + half_res,
            self.origin_grid[2] + half_res,
        ];

        self.col_occ.fill(0);
        self.solved_mask = 0;
        self.same_as_next_z_mask = 0;
        self.used_inflated_fallback = false;

        let (req_lo, req_hi) = self.z_band_for_planning_range(z_min_planning, z_max_planning);
        let active_mask = z_range_mask(req_lo, req_hi);
        self.stamp_and_solve_band(view, active_mask, req_lo, req_hi, true);
        self.valid = true;
        self.rebuild_count += 1;
    }

    #[inline]
    fn z_band_for_planning_range(
        &self,
        z_min_planning: f64,
        z_max_planning: f64,
    ) -> (usize, usize) {
        if !z_min_planning.is_finite() || !z_max_planning.is_finite() {
            return (0, self.nz - 1);
        }
        let z_lo_p = z_min_planning.min(z_max_planning);
        let z_hi_p = z_min_planning.max(z_max_planning);
        let gz_lo = if self.gfp_identity {
            z_lo_p
        } else {
            self.gfp_trans[2] + z_lo_p
        };
        let gz_hi = if self.gfp_identity {
            z_hi_p
        } else {
            self.gfp_trans[2] + z_hi_p
        };
        let fz_lo = ((gz_lo - self.origin_center[2]) as f32) * self.inv_res;
        let fz_hi = ((gz_hi - self.origin_center[2]) as f32) * self.inv_res;
        let lo = (fz_lo.floor() as isize).clamp(0, (self.nz - 1) as isize) as usize;
        let hi = ((fz_hi.floor() as isize) + 1).clamp(lo as isize, (self.nz - 1) as isize) as usize;
        (lo, hi)
    }

    fn stamp_and_solve_band(
        &mut self,
        view: &ScanGridView<'_>,
        active_mask: u32,
        new_lo: usize,
        new_hi: usize,
        fresh_window: bool,
    ) {
        let grid = view.grid;
        let no_go = grid.no_go_boxes();
        let check_obs = grid.valid() && grid.check_obstacle() && grid.collision_valid();
        let plane = self.nx * self.ny;
        if !check_obs && no_go.is_empty() {
            for iz in new_lo..=new_hi {
                if (active_mask & (1u32 << iz)) != 0 {
                    let base = iz * plane;
                    self.dist[base..base + plane].fill(self.max_dist_m);
                }
            }
            self.solved_mask |= active_mask;
            self.solved_z_lo = new_lo;
            self.solved_z_hi = new_hi;
            self.same_as_next_z_mask = self.solved_mask & (self.solved_mask >> 1);
            return;
        }

        let (sx_i, sy_i, sz_i) = grid.dimensions();
        let scan_res = grid.resolution();
        let mut any_band_occupied = false;

        if check_obs && sx_i > 0 && sy_i > 0 && sz_i > 0 && scan_res.is_finite() && scan_res > 0.0 {
            let sx = sx_i as usize;
            let sy = sy_i as usize;
            let sz = sz_i as usize;
            let aabb_min = grid.aabb_min();
            let clearance_below = grid.clearance_below().max(0.0);
            let clearance_above = grid.clearance_above().max(0.0);
            let half_scan = 0.5 * scan_res;
            let cell_count = grid.cell_count();
            let has_measured =
                !view.bits.measured.is_empty() && view.bits.measured.len() * 8 >= cell_count;

            let mut measured_hits = 0usize;
            if has_measured && !self.used_inflated_fallback {
                measured_hits = self.stamp_measured_voxels(
                    view.bits.measured,
                    sx,
                    sy,
                    sz,
                    aabb_min,
                    scan_res,
                    half_scan,
                    clearance_below,
                    clearance_above,
                    active_mask,
                );
                if measured_hits > 0 {
                    any_band_occupied = true;
                }
            }

            // Fallback for synthetic grids that populate only the inflated bitmap.
            let allow_inflated = self.used_inflated_fallback
                || (measured_hits == 0
                    && (fresh_window || self.col_occ.iter().all(|&c| c == 0)));
            if allow_inflated
                && !view.bits.inflated.is_empty()
                && view.bits.inflated.len() * 8 >= cell_count
            {
                let inf_hits = self.stamp_inflated_fallback(
                    view.bits.inflated,
                    sx,
                    sy,
                    sz,
                    aabb_min,
                    scan_res,
                    active_mask,
                );
                if inf_hits > 0 {
                    self.used_inflated_fallback = true;
                    any_band_occupied = true;
                }
            }
        }

        if !no_go.is_empty() {
            let clearance_below = grid.clearance_below().max(0.0);
            let clearance_above = grid.clearance_above().max(0.0);
            if self.stamp_no_go_boxes(no_go, clearance_below, clearance_above, active_mask) {
                any_band_occupied = true;
            }
        }

        if !any_band_occupied {
            for iz in new_lo..=new_hi {
                if (active_mask & (1u32 << iz)) != 0 {
                    let base = iz * plane;
                    self.dist[base..base + plane].fill(self.max_dist_m);
                }
            }
            self.solved_mask |= active_mask;
            self.solved_z_lo = new_lo;
            self.solved_z_hi = new_hi;
            let mut changed_adj_mask = 0u32;
            if !fresh_window {
                for &c in &self.col_occ {
                    changed_adj_mask |= c ^ (c >> 1);
                }
            }
            self.same_as_next_z_mask =
                (self.solved_mask & (self.solved_mask >> 1)) & !changed_adj_mask;
            return;
        }

        let surface_offset_m = if self.used_inflated_fallback {
            -(grid.cylinder_radius().max(0.0) as f32)
        } else {
            (0.5 * scan_res.clamp(0.0, self.res as f64)) as f32
        };
        self.solve_layers(active_mask, new_lo, new_hi, surface_offset_m);
    }

    #[allow(clippy::too_many_arguments)]
    fn stamp_measured_voxels(
        &mut self,
        measured: &[u8],
        sx: usize,
        sy: usize,
        sz: usize,
        aabb_min: [f64; 3],
        scan_res: f64,
        half_scan: f64,
        clearance_below: f64,
        clearance_above: f64,
        active_z_mask: u32,
    ) -> usize {
        if active_z_mask == 0 {
            return 0;
        }
        let res_f64 = self.res as f64;
        let win_min_x = self.origin_grid[0];
        let win_min_y = self.origin_grid[1];
        let xy_key = [
            win_min_x.to_bits(),
            win_min_y.to_bits(),
            aabb_min[0].to_bits(),
            aabb_min[1].to_bits(),
            scan_res.to_bits(),
            sx as u64,
            sy as u64,
        ];
        if !self.xy_cache_valid || self.xy_cache_key != xy_key {
            let win_max_x = win_min_x + (self.nx as f64) * res_f64;
            let win_max_y = win_min_y + (self.ny as f64) * res_f64;
            let inv_scan = 1.0 / scan_res;
            let gx0_i = (((win_min_x - aabb_min[0]) * inv_scan).floor() as isize).clamp(0, sx as isize);
            let gx1_i = (((win_max_x - aabb_min[0]) * inv_scan).ceil() as isize).clamp(0, sx as isize);
            let gy0_i = (((win_min_y - aabb_min[1]) * inv_scan).floor() as isize).clamp(0, sy as isize);
            let gy1_i = (((win_max_y - aabb_min[1]) * inv_scan).ceil() as isize).clamp(0, sy as isize);
            self.cached_gx0 = gx0_i as usize;
            self.cached_gx1 = gx1_i as usize;
            self.cached_gy0 = gy0_i as usize;
            self.cached_gy1 = gy1_i as usize;
            self.gx_to_ix.clear();
            self.gy_to_iy.clear();
            self.gy_runs.clear();
            self.cached_pair_2to1 = false;
            if self.cached_gx0 < self.cached_gx1 && self.cached_gy0 < self.cached_gy1 {
                let inv_esdf = 1.0 / res_f64;
                let nx_f = self.nx as f64;
                let ny_f = self.ny as f64;
                let gx0 = self.cached_gx0;
                let gx1 = self.cached_gx1;
                let gy0 = self.cached_gy0;
                let gy1 = self.cached_gy1;
                self.gx_to_ix.reserve(gx1 - gx0);
                for gx in gx0..gx1 {
                    let d = (aabb_min[0] + (gx as f64 + 0.5) * scan_res - win_min_x) * inv_esdf;
                    let mapped = if d >= 0.0 && d < nx_f { d as u16 } else { u16::MAX };
                    self.gx_to_ix.push(mapped);
                }
                self.gy_to_iy.reserve(gy1 - gy0);
                for gy in gy0..gy1 {
                    let d = (aabb_min[1] + (gy as f64 + 0.5) * scan_res - win_min_y) * inv_esdf;
                    let mapped = if d >= 0.0 && d < ny_f { d as u16 } else { u16::MAX };
                    self.gy_to_iy.push(mapped);
                }
                let mut gy = gy0;
                while gy < gy1 {
                    let iy = self.gy_to_iy[gy - gy0];
                    if iy == u16::MAX {
                        gy += 1;
                        continue;
                    }
                    let start = gy;
                    gy += 1;
                    while gy < gy1 && self.gy_to_iy[gy - gy0] == iy {
                        gy += 1;
                    }
                    self.gy_runs.push((start, gy, iy));
                }
                let width = gx1 - gx0;
                self.cached_pair_2to1 = width >= 2
                    && (width & 1) == 0
                    && (0..(width >> 1))
                        .all(|k| self.gx_to_ix[k << 1] == self.gx_to_ix[(k << 1) + 1]);
            }
            self.xy_cache_key = xy_key;
            self.xy_cache_valid = true;
        }
        let gx0 = self.cached_gx0;
        let gx1 = self.cached_gx1;
        let gy1 = self.cached_gy1;
        if gx0 >= gx1 || self.gy_runs.is_empty() {
            return 0;
        }

        // O(1) scan Z-slice bounds for `active_z_mask` (skips floor and inactive elevations).
        let iz_min = active_z_mask.trailing_zeros() as usize;
        let iz_max = (31 - active_z_mask.leading_zeros()) as usize;
        let z_band_lo = self.origin_grid[2] + (iz_min as f64 + 0.5) * res_f64 - clearance_below - half_scan;
        let z_band_hi = self.origin_grid[2] + (iz_max as f64 + 0.5) * res_f64 + clearance_above + half_scan;
        let inv_scan = 1.0 / scan_res;
        let gz_scan_lo = (((z_band_lo - aabb_min[2]) * inv_scan).floor() as isize).clamp(0, sz as isize) as usize;
        let gz_scan_hi = ((((z_band_hi - aabb_min[2]) * inv_scan).ceil() as isize) + 1).clamp(0, sz as isize) as usize;
        if gz_scan_lo >= gz_scan_hi {
            return 0;
        }

        self.z_impact_masks.clear();
        self.z_impact_masks.resize(gz_scan_hi - gz_scan_lo, 0u32);
        let mut gz_min = gz_scan_hi;
        let mut gz_max = gz_scan_lo;
        for gz in gz_scan_lo..gz_scan_hi {
            let z_obs = aabb_min[2] + (gz as f64 + 0.5) * scan_res;
            let mut mask = 0u32;
            let mut m = active_z_mask;
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let z_esdf = self.origin_grid[2] + (iz as f64 + 0.5) * res_f64;
                if z_obs + half_scan >= z_esdf - clearance_below
                    && z_obs - half_scan <= z_esdf + clearance_above
                {
                    mask |= 1u32 << iz;
                }
            }
            if mask != 0 {
                self.z_impact_masks[gz - gz_scan_lo] = mask;
                gz_min = gz_min.min(gz);
                gz_max = gz_max.max(gz + 1);
            }
        }
        if gz_min >= gz_max {
            return 0;
        }

        // Collapse consecutive Z slices sharing the same ESDF layer mask.
        self.gz_runs.clear();
        let mut gz = gz_min;
        while gz < gz_max {
            let z_mask = self.z_impact_masks[gz - gz_scan_lo];
            if z_mask == 0 {
                gz += 1;
                continue;
            }
            let start = gz;
            gz += 1;
            while gz < gz_max && self.z_impact_masks[gz - gz_scan_lo] == z_mask {
                gz += 1;
            }
            self.gz_runs.push((start, gz, z_mask));
        }
        if self.gz_runs.is_empty() {
            return 0;
        }

        let plane_scan = sx * sy;
        let width = gx1 - gx0;
        let pair_2to1 = self.cached_pair_2to1;
        let nx = self.nx;
        let mut hits = 0usize;

        // Fast path for byte-stride rows (e.g. production sx=200) whose ESDF width <= 120 bits:
        // uses two native 64-bit registers (`row_lo`, `row_hi`) with zero inner shifts and
        // single-instruction 64-bit `trailing_zeros` / `blsr` bit extraction.
        let shift = (gx0 & 7) as u32;
        let last_byte_needed =
            (((gz_max - 1) * plane_scan + (gy1 - 1) * sx + gx0) >> 3) + 16;
        if (sx & 7) == 0
            && width <= 120
            && shift + (width as u32) <= 128
            && last_byte_needed <= measured.len()
        {
            let row_stride_bytes = sx >> 3;
            let plane_stride_bytes = plane_scan >> 3;
            let x_byte_off = gx0 >> 3;
            let hi_bits = width.saturating_sub(64);
            let lo_mask: u64 = if width >= 64 {
                u64::MAX
            } else {
                (1u64 << width) - 1
            };
            let hi_mask: u64 = if hi_bits == 0 {
                0
            } else if hi_bits >= 64 {
                u64::MAX
            } else {
                (1u64 << hi_bits) - 1
            };
            let n_gy = self.gy_runs.len();
            self.row_lo.resize(n_gy, 0u64);
            self.row_hi.resize(n_gy, 0u64);
            const PAIR_MASK_64: u64 = 0x5555_5555_5555_5555;

            for r_idx in 0..self.gz_runs.len() {
                let (gz_lo, gz_hi, z_mask) = self.gz_runs[r_idx];
                self.row_lo[..n_gy].fill(0);
                self.row_hi[..n_gy].fill(0);
                for z_i in gz_lo..gz_hi {
                    let z_byte = z_i * plane_stride_bytes + x_byte_off;
                    for (ry, &(gy_lo, gy_hi, _)) in self.gy_runs.iter().enumerate() {
                        let mut acc_lo = self.row_lo[ry];
                        let mut acc_hi = self.row_hi[ry];
                        for y_i in gy_lo..gy_hi {
                            let off = z_byte + y_i * row_stride_bytes;
                            acc_lo |= load_u64_exact(measured, off);
                            acc_hi |= load_u64_exact(measured, off + 8);
                        }
                        self.row_lo[ry] = acc_lo;
                        self.row_hi[ry] = acc_hi;
                    }
                }
                for (ry, &(_, _, iy)) in self.gy_runs.iter().enumerate() {
                    let raw_lo = self.row_lo[ry];
                    let raw_hi = self.row_hi[ry];
                    if (raw_lo | raw_hi) == 0 {
                        continue;
                    }
                    let mut w0 = if shift == 0 {
                        raw_lo
                    } else {
                        (raw_lo >> shift) | (raw_hi << (64 - shift))
                    } & lo_mask;
                    let mut w1 = (raw_hi >> shift) & hi_mask;
                    if pair_2to1 {
                        w0 = (w0 | (w0 >> 1)) & PAIR_MASK_64;
                        w1 = (w1 | (w1 >> 1)) & PAIR_MASK_64;
                    }
                    let row_esdf = (iy as usize) * nx;
                    while w0 != 0 {
                        let b = w0.trailing_zeros() as usize;
                        w0 &= w0 - 1;
                        let ix = self.gx_to_ix[b];
                        if ix != u16::MAX {
                            self.col_occ[row_esdf + ix as usize] |= z_mask;
                            hits += 1;
                        }
                    }
                    while w1 != 0 {
                        let b = w1.trailing_zeros() as usize;
                        w1 &= w1 - 1;
                        let ix = self.gx_to_ix[64 + b];
                        if ix != u16::MAX {
                            self.col_occ[row_esdf + ix as usize] |= z_mask;
                            hits += 1;
                        }
                    }
                }
            }
            return hits;
        }

        let full_chunks = width >> 6;
        let tail_bits = width & 63;
        let tail_mask = if tail_bits > 0 {
            (1u64 << tail_bits) - 1
        } else {
            0
        };
        let total_chunks = full_chunks + usize::from(tail_bits > 0);

        let needed = self.gy_runs.len() * total_chunks;
        self.chunk_buf.resize(needed, 0u64);

        // General fallback: Z-outer, Y-middle, chunk-inner sequential scan.
        for r_idx in 0..self.gz_runs.len() {
            let (gz_lo, gz_hi, z_mask) = self.gz_runs[r_idx];
            self.chunk_buf[..needed].fill(0);
            for z_i in gz_lo..gz_hi {
                let z_base = z_i * plane_scan + gx0;
                for (ry, &(gy_lo, gy_hi, _)) in self.gy_runs.iter().enumerate() {
                    let dst_row = ry * total_chunks;
                    for y_i in gy_lo..gy_hi {
                        let y_base = z_base + y_i * sx;
                        for chunk in 0..total_chunks {
                            self.chunk_buf[dst_row + chunk] |=
                                load_bits_u64(measured, y_base + (chunk << 6));
                        }
                    }
                }
            }
            for (ry, &(_, _, iy)) in self.gy_runs.iter().enumerate() {
                let row_esdf = (iy as usize) * nx;
                let src_row = ry * total_chunks;
                for chunk in 0..total_chunks {
                    let mut word = self.chunk_buf[src_row + chunk];
                    if chunk == full_chunks {
                        word &= tail_mask;
                    }
                    if word == 0 {
                        continue;
                    }
                    if pair_2to1 {
                        word = (word | (word >> 1)) & 0x5555_5555_5555_5555;
                    }
                    let bit_delta = chunk << 6;
                    while word != 0 {
                        let b = word.trailing_zeros() as usize;
                        word &= word - 1;
                        let ix = self.gx_to_ix[bit_delta + b];
                        if ix != u16::MAX {
                            self.col_occ[row_esdf + ix as usize] |= z_mask;
                            hits += 1;
                        }
                    }
                }
            }
        }
        hits
    }

    #[allow(clippy::too_many_arguments)]
    fn stamp_inflated_fallback(
        &mut self,
        inflated: &[u8],
        sx: usize,
        sy: usize,
        sz: usize,
        aabb_min: [f64; 3],
        scan_res: f64,
        active_z_mask: u32,
    ) -> usize {
        let res_f64 = self.res as f64;
        let inv_scan = 1.0 / scan_res;
        let plane_scan = sx * sy;
        let sx_f = sx as f64;
        let sy_f = sy as f64;
        let sz_f = sz as f64;

        // Precompute ESDF -> scan X/Y indices once (zero floor() calls inside the inner loop).
        let mut ix_to_gx = [u16::MAX; 128];
        let mut iy_to_gy = [u16::MAX; 128];
        let mut any_x = false;
        for ix in 0..self.nx {
            let d = (self.origin_grid[0] + (ix as f64 + 0.5) * res_f64 - aabb_min[0]) * inv_scan;
            if d >= 0.0 && d < sx_f {
                ix_to_gx[ix] = d as u16;
                any_x = true;
            }
        }
        let mut any_y = false;
        for iy in 0..self.ny {
            let d = (self.origin_grid[1] + (iy as f64 + 0.5) * res_f64 - aabb_min[1]) * inv_scan;
            if d >= 0.0 && d < sy_f {
                iy_to_gy[iy] = d as u16;
                any_y = true;
            }
        }
        if !any_x || !any_y {
            return 0;
        }

        let mut hits = 0usize;
        let mut m = active_z_mask;
        while m != 0 {
            let iz = m.trailing_zeros() as usize;
            m &= m - 1;
            let dz = (self.origin_grid[2] + (iz as f64 + 0.5) * res_f64 - aabb_min[2]) * inv_scan;
            if !(dz >= 0.0 && dz < sz_f) {
                continue;
            }
            let z_base = (dz as usize) * plane_scan;
            let z_bit = 1u32 << iz;
            for iy in 0..self.ny {
                let gy = iy_to_gy[iy];
                if gy == u16::MAX {
                    continue;
                }
                let row_scan = z_base + (gy as usize) * sx;
                let row_esdf = iy * self.nx;
                for ix in 0..self.nx {
                    let gx = ix_to_gx[ix];
                    if gx == u16::MAX {
                        continue;
                    }
                    let lin = row_scan + gx as usize;
                    if (inflated[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        self.col_occ[row_esdf + ix] |= z_bit;
                        hits += 1;
                    }
                }
            }
        }
        hits
    }

    fn stamp_no_go_boxes(
        &mut self,
        boxes: &[crate::scan_grid::LtScanNoGoBox],
        clearance_below: f64,
        clearance_above: f64,
        active_z_mask: u32,
    ) -> bool {
        let res_f64 = self.res as f64;
        let inv = 1.0 / res_f64;
        let mut stamped = false;
        for b in boxes {
            let ix0 = (((b.min[0] - self.origin_grid[0]) * inv).floor() as isize)
                .clamp(0, self.nx as isize);
            let ix1 = (((b.max[0] - self.origin_grid[0]) * inv).ceil() as isize)
                .clamp(0, self.nx as isize);
            let iy0 = (((b.min[1] - self.origin_grid[1]) * inv).floor() as isize)
                .clamp(0, self.ny as isize);
            let iy1 = (((b.max[1] - self.origin_grid[1]) * inv).ceil() as isize)
                .clamp(0, self.ny as isize);
            if ix0 >= ix1 || iy0 >= iy1 {
                continue;
            }
            let mut z_mask = 0u32;
            let mut m = active_z_mask;
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let z_esdf = self.origin_grid[2] + (iz as f64 + 0.5) * res_f64;
                if z_esdf + clearance_above >= b.min[2] && z_esdf - clearance_below <= b.max[2] {
                    z_mask |= 1u32 << iz;
                }
            }
            if z_mask == 0 {
                continue;
            }
            for iy in (iy0 as usize)..(iy1 as usize) {
                let row = iy * self.nx;
                for ix in (ix0 as usize)..(ix1 as usize) {
                    self.col_occ[row + ix] |= z_mask;
                }
            }
            stamped = true;
        }
        stamped
    }

    fn ensure_sqrt_lut(&mut self, surface_offset_m: f32) {
        if (self.sqrt_lut_offset - surface_offset_m).abs() <= 1e-6 {
            return;
        }
        let res = self.res;
        let max_d = self.max_dist_m;
        for (sq, dst) in self.sqrt_lut.iter_mut().enumerate() {
            *dst = if sq == 0 {
                0.0
            } else {
                ((sq as f32).sqrt() * res - surface_offset_m).clamp(0.0, max_d)
            };
        }
        self.sqrt_lut_offset = surface_offset_m;
    }

    fn solve_layers(
        &mut self,
        active_mask: u32,
        new_lo: usize,
        new_hi: usize,
        surface_offset_m: f32,
    ) {
        self.ensure_sqrt_lut(surface_offset_m);
        let nx = self.nx;
        let ny = self.ny;
        let plane = nx * ny;
        let max_d = self.max_dist_m;
        let inf_d = (nx as u16) + 1;

        let mut any_occ_mask = 0u32;
        let mut changed_adj_mask = 0u32;
        for &c in &self.col_occ {
            any_occ_mask |= c;
            changed_adj_mask |= c ^ (c >> 1);
        }

        // Seed deduplication list with already-solved non-empty layers on incremental expansion.
        let mut solved_layers = [0usize; 32];
        let mut solved_count = 0usize;
        let mut prev_m = self.solved_mask & !active_mask & any_occ_mask;
        while prev_m != 0 {
            let iz = prev_m.trailing_zeros() as usize;
            prev_m &= prev_m - 1;
            solved_layers[solved_count] = iz;
            solved_count += 1;
        }

        let mut todo = active_mask;
        let mut available_mask = self.solved_mask;
        while todo != 0 {
            let iz = todo.trailing_zeros() as usize;
            todo &= todo - 1;
            let z_bit = 1u32 << iz;
            let out_base = iz * plane;

            if iz > 0
                && (available_mask & (1u32 << (iz - 1))) != 0
                && (changed_adj_mask & (1u32 << (iz - 1))) == 0
            {
                let prev_base = (iz - 1) * plane;
                self.dist
                    .copy_within(prev_base..prev_base + plane, out_base);
                available_mask |= z_bit;
                continue;
            }
            if (any_occ_mask & z_bit) == 0 {
                self.dist[out_base..out_base + plane].fill(max_d);
                available_mask |= z_bit;
                continue;
            }
            // Exact non-adjacent layer deduplication (e.g., identical walls above/below an overhang).
            let mut matched_prev = None;
            for &prev_iz in &solved_layers[..solved_count] {
                let mut identical = true;
                for &c in &self.col_occ {
                    if (((c >> iz) ^ (c >> prev_iz)) & 1) != 0 {
                        identical = false;
                        break;
                    }
                }
                if identical {
                    matched_prev = Some(prev_iz);
                    break;
                }
            }
            if let Some(prev_iz) = matched_prev {
                let prev_base = prev_iz * plane;
                self.dist
                    .copy_within(prev_base..prev_base + plane, out_base);
                available_mask |= z_bit;
                continue;
            }
            solved_layers[solved_count] = iz;
            solved_count += 1;
            available_mask |= z_bit;

            // Pass 1: exact 1D binary distance along X rows, stored transposed as u16 squared
            // distances in `plane_sq` (6 KB for 56x56 -> stays hot in L1 cache).
            for iy in 0..ny {
                let row = iy * nx;
                let mut d = inf_d;
                for ix in 0..nx {
                    if (self.col_occ[row + ix] & z_bit) != 0 {
                        d = 0;
                    } else if d < inf_d {
                        d += 1;
                    }
                    self.row_dist[ix] = d;
                }
                if d == inf_d {
                    for ix in 0..nx {
                        self.plane_sq[ix * ny + iy] = INF_SQ_U16;
                    }
                    continue;
                }
                let mut d_back = inf_d;
                for ix in (0..nx).rev() {
                    let rf = self.row_dist[ix];
                    if rf == 0 {
                        d_back = 0;
                    } else if d_back < inf_d {
                        d_back += 1;
                    }
                    let df = rf.min(d_back);
                    self.plane_sq[ix * ny + iy] = df * df;
                }
            }

            // Pass 2: exact 1D squared EDT along contiguous transposed Y columns,
            // writing final meters directly through `sqrt_lut` (zero division, zero sqrt),
            // skipping identical adjacent columns (common along straight walls/corridors).
            let dist_slice = &mut self.dist[out_base..out_base + plane];
            let sqrt_lut = &self.sqrt_lut;
            let inv_2d = &self.inv_2d;
            for ix in 0..nx {
                let col = ix * ny;
                if ix > 0 && self.plane_sq[col..col + ny] == self.plane_sq[(col - ny)..col] {
                    let mut dst = ix;
                    let mut src = ix - 1;
                    for _ in 0..ny {
                        dist_slice[dst] = dist_slice[src];
                        dst += nx;
                        src += nx;
                    }
                    continue;
                }
                edt_1d_u16_to_dist(
                    &self.plane_sq[col..col + ny],
                    &mut self.edt_v[..ny],
                    &mut self.edt_z[..=ny],
                    inv_2d,
                    sqrt_lut,
                    max_d,
                    dist_slice,
                    ix,
                    nx,
                );
            }
        }

        self.solved_mask |= active_mask;
        self.solved_z_lo = new_lo;
        self.solved_z_hi = new_hi;
        self.same_as_next_z_mask =
            (self.solved_mask & (self.solved_mask >> 1)) & !changed_adj_mask;
    }

}

/// Exact O(n) 1D integer-squared Euclidean distance transform (Felzenszwalb & Huttenlocher, 2012)
/// writing meters directly into a column of `dist_slice` via precomputed reciprocal & sqrt tables.
#[allow(clippy::too_many_arguments)]
#[inline]
pub(super) fn edt_1d_u16_to_dist(
    f: &[u16],
    v: &mut [u16],
    z: &mut [f32],
    inv_2d: &[f32; 129],
    sqrt_lut: &[f32],
    max_d: f32,
    dist_slice: &mut [f32],
    ix: usize,
    stride: usize,
) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let mut k = 0usize;
    let mut has_finite = f[0] < INF_SQ_U16;
    v[0] = 0;
    z[0] = f32::NEG_INFINITY;
    z[1] = f32::INFINITY;

    for q in 1..n {
        let fq = f[q];
        if fq == INF_SQ_U16 {
            continue;
        }
        if !has_finite {
            has_finite = true;
            v[0] = q as u16;
            z[0] = f32::NEG_INFINITY;
            z[1] = f32::INFINITY;
            k = 0;
            continue;
        }
        let q_num = (fq as i32) + ((q * q) as i32);
        loop {
            let vk = v[k] as usize;
            let fvk = f[vk];
            let s = ((q_num - ((fvk as i32) + ((vk * vk) as i32))) as f32) * inv_2d[q - vk];
            if s <= z[k] {
                if k == 0 {
                    v[0] = q as u16;
                    z[0] = f32::NEG_INFINITY;
                    z[1] = f32::INFINITY;
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q as u16;
                z[k] = s;
                z[k + 1] = f32::INFINITY;
                break;
            }
        }
    }

    if !has_finite {
        let mut idx = ix;
        for _ in 0..n {
            dist_slice[idx] = max_d;
            idx += stride;
        }
        return;
    }

    let max_lut = sqrt_lut.len() - 1;
    let mut idx = ix;
    if k == 0 {
        let vk = v[0] as usize;
        let fvk = f[vk] as usize;
        for q in 0..n {
            let diff = q.abs_diff(vk);
            let sq = fvk + diff * diff;
            dist_slice[idx] = sqrt_lut[sq.min(max_lut)];
            idx += stride;
        }
        return;
    }

    let mut cur = 0usize;
    for q in 0..n {
        let qf = q as f32;
        while z[cur + 1] < qf {
            cur += 1;
        }
        let vk = v[cur] as usize;
        let diff = q.abs_diff(vk);
        let sq = (f[vk] as usize) + diff * diff;
        dist_slice[idx] = sqrt_lut[sq.min(max_lut)];
        idx += stride;
    }
}

