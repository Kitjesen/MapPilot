//! Bitmap and u128 Z-column packing, depth/glass overlays, ghost pruning, and terrain export.

use super::*;

impl LocalObstacleMap {
    pub fn pack_inflated(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_inflation_locked(&mut cache);
        pack_all_rows_to_bytes(&cache.inflated_row_bits, self.sx, self.sy, self.sz, self.row_words, out);
    }

    pub fn pack_measured(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_measured_locked(&mut cache);
        pack_all_rows_to_bytes(&cache.measured_row_bits, self.sx, self.sy, self.sz, self.row_words, out);
    }

    fn pack_layer_z_cols_u128(&self, bits: &[u64], active_z: &[(usize, u128)], out: &mut Vec<u128>) {
        out.resize(self.plane_xy, 0);
        if active_z.is_empty() {
            out.fill(0);
            return;
        }
        let (sx, sy, rx, ry, rw, tail_mask) =
            (self.sx, self.sy, self.ring[0], self.ring[1], self.row_words, self.row_tail_mask);
        worker_pool::parallel_for_chunks_mut(out, sx, 4, |y_start, sub| {
            sub.fill(0);
            let rows = sub.len() / sx;
            let mut row_stack = [0u64; 16];
            let mut row_heap = if rw > 16 { vec![0u64; rw] } else { Vec::new() };
            let row_buf: &mut [u64] = if rw <= 16 { &mut row_stack[..rw] } else { &mut row_heap };
            for &(p_plane, z_bit) in active_z {
                for off in 0..rows {
                    let py = wrap_add(ry, y_start + off, sy);
                    if unpack_phys_row_words(bits, p_plane + py * sx, sx, rx, rw, tail_mask, row_buf) {
                        let col_row = &mut sub[off * sx..(off + 1) * sx];
                        for (wk, &word) in row_buf.iter().enumerate() {
                            let (mut w, base) = (word, wk << 6);
                            while w != 0 {
                                let b = w.trailing_zeros() as usize;
                                w &= w - 1;
                                col_row[base + b] |= z_bit;
                            }
                        }
                    }
                }
            }
        });
    }

    fn pack_active_z_cols(&self, bits: &[u64], active_pz: impl Fn(usize) -> bool, out: &mut Vec<u128>) {
        if self.plane_xy == 0 || self.sz == 0 || self.sz > 128 {
            out.clear();
            return;
        }
        let (mut slices, mut len) = ([(0usize, 0u128); 128], 0usize);
        for lz in 0..self.sz {
            let pz = wrap_add(self.ring[2], lz, self.sz);
            if active_pz(pz) {
                slices[len] = (pz * self.plane_xy, 1u128 << lz);
                len += 1;
            }
        }
        self.pack_layer_z_cols_u128(bits, &slices[..len], out);
    }

    pub fn pack_z_cols_u128(&self, meas_cols: &mut Vec<u128>, kf_cols: &mut Vec<u128>) {
        self.pack_active_z_cols(&self.occupied_bits, |pz| self.z_occ_counts[pz] > 0, meas_cols);
        self.pack_active_z_cols(&self.known_free_bits, |pz| self.z_has_kf[pz], kf_cols);
    }

    pub fn pack_ray_free_z_cols_u128(&self, rf_cols: &mut Vec<u128>) {
        self.pack_active_z_cols(&self.ray_free_bits, |pz| self.z_has_rf[pz], rf_cols);
    }

    pub fn pack_known_free(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let (plane, rw, tail_mask) = (self.plane_xy, self.row_words, self.row_tail_mask);
        let mut rows_tmp = vec![0u64; self.plane_words_padded];
        let (mut acc, mut acc_bits, mut out_byte) = (0u64, 0u32, 0usize);
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            if !self.z_has_kf[pz] {
                rows_tmp.fill(0);
            } else {
                unpack_phys_slice_to_rows(
                    &self.known_free_bits, pz * plane, sx, sy, rx, ry, rw, tail_mask, &mut rows_tmp,
                );
            }
            push_rows_to_stream(&rows_tmp, sx, sy, rw, &mut acc, &mut acc_bits, out, &mut out_byte);
        }
        finish_rows_stream(acc, out, out_byte);
    }

    fn overlay_measured_each(
        &self,
        points_xyz: &[[f64; 3]],
        measured_out: &mut [u8],
        mut on_cell: impl FnMut(usize, usize, usize),
    ) -> usize {
        if !self.initialized || points_xyz.is_empty() || measured_out.len() < self.bitmap_bytes {
            return 0;
        }
        let mut added = 0usize;
        for p in points_xyz {
            if !p.iter().all(|v| v.is_finite()) {
                continue;
            }
            let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                continue;
            };
            let lin = lz * self.plane_xy + ly * self.sx + lx;
            let mask = 1u8 << (lin & 7);
            if (measured_out[lin >> 3] & mask) == 0 {
                measured_out[lin >> 3] |= mask;
                added += 1;
            }
            on_cell(lx, ly, lz);
        }
        added
    }

    pub fn overlay_points_measured(
        &self,
        points_xyz: &[[f64; 3]],
        measured_out: &mut [u8],
        mut meas_cols: Option<&mut [u128]>,
    ) -> usize {
        let has_cols = self.sz <= 128 && meas_cols.as_ref().is_some_and(|c| c.len() >= self.plane_xy);
        self.overlay_measured_each(points_xyz, measured_out, |lx, ly, lz| {
            if has_cols {
                if let Some(cols) = meas_cols.as_deref_mut() {
                    cols[ly * self.sx + lx] |= 1u128 << lz;
                }
            }
        })
    }

    pub fn overlay_points(
        &self,
        points_xyz: &[[f64; 3]],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        if inflated_out.len() < self.bitmap_bytes {
            return 0;
        }
        self.overlay_measured_each(points_xyz, measured_out, |lx, ly, lz| {
            let z0 = (lz as i32 + self.dz_min).max(0);
            let z1 = (lz as i32 + self.dz_max).min(self.sz as i32 - 1);
            if z0 > z1 {
                return;
            }
            for span in &self.spans {
                let ny = ly as i32 + span.dy;
                if ny < 0 || ny >= self.sy as i32 {
                    continue;
                }
                let x0 = (lx as i32 + span.x_min).max(0);
                let x1 = (lx as i32 + span.x_max).min(self.sx as i32 - 1);
                if x0 > x1 {
                    continue;
                }
                let row_len = (x1 - x0 + 1) as usize;
                for nz in z0 as usize..=z1 as usize {
                    set_byte_bit_range(inflated_out, (nz * self.sy + ny as usize) * self.sx + x0 as usize, row_len);
                }
            }
        })
    }

    pub fn build_terrain(&self) -> Option<NavTerrain> {
        self.build_terrain_with_overlays(&[], &[])
    }

    pub fn build_terrain_with_overlays(
        &self,
        depth_points: &[[f64; 3]],
        glass_points: &[[f64; 3]],
    ) -> Option<NavTerrain> {
        if self.hit_bounds.is_empty() && depth_points.is_empty() && glass_points.is_empty() {
            return None;
        }
        let mut samples = Vec::with_capacity(
            self.hit_bounds.len() + depth_points.len() + glass_points.len(),
        );
        for shard in &self.hit_bounds.shards {
            for (&mv, b) in shard.map.meta.iter().zip(shard.map.bounds.iter()) {
                if !test_bit(&self.occupied_bits, hit_meta_phys(mv) as usize) {
                    continue;
                }
                let (min_x, min_y, min_z) = (b[0] as f64, b[1] as f64, b[2] as f64);
                let (max_x, max_y, max_z) = (b[3] as f64, b[4] as f64, b[5] as f64);
                if !min_x.is_finite() || !min_y.is_finite() || !min_z.is_finite()
                    || !max_x.is_finite() || !max_y.is_finite() || !max_z.is_finite()
                    || max_x < min_x || max_y < min_y || max_z < min_z
                {
                    continue;
                }
                samples.push(LtNavAabb {
                    center: LtNavVec3 {
                        x: (min_x + max_x) * 0.5,
                        y: (min_y + max_y) * 0.5,
                        z: (min_z + max_z) * 0.5,
                    },
                    half_size: LtNavVec3 {
                        x: (max_x - min_x) * 0.5,
                        y: (max_y - min_y) * 0.5,
                        z: (max_z - min_z) * 0.5,
                    },
                });
            }
        }
        if self.initialized && (!depth_points.is_empty() || !glass_points.is_empty()) {
            let half = 0.5 * self.cfg.resolution_m;
            for p in depth_points.iter().chain(glass_points.iter()) {
                if !p.iter().all(|v| v.is_finite()) {
                    continue;
                }
                let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                    continue;
                };
                let [cx, cy, cz] = self.logical_world_center(lx, ly, lz);
                samples.push(LtNavAabb {
                    center: LtNavVec3 { x: cx, y: cy, z: cz },
                    half_size: LtNavVec3 { x: half, y: half, z: half },
                });
            }
        }
        if samples.is_empty() {
            return None;
        }
        NavTerrain::from_owned_hit_bounds(samples, self.cfg.resolution_m)
    }

    #[allow(clippy::too_many_arguments)]
    fn is_protected_ground(
        &self,
        px: usize,
        py: usize,
        lz: usize,
        cz: f64,
        min_z_world: f64,
        dn_is_free: bool,
        min_above_cells: usize,
        below_search_cells: usize,
    ) -> bool {
        if cz >= min_z_world || dn_is_free {
            return false;
        }
        if lz >= min_above_cells {
            let col_xy = py * self.sx + px;
            for nz in (lz.saturating_sub(below_search_cells)..=(lz - min_above_cells)).rev() {
                let npz = wrap_add(self.ring[2], nz, self.sz);
                if self.z_occ_counts[npz] > 0
                    && test_bit(&self.occupied_bits, npz * self.plane_xy + col_xy)
                {
                    return false;
                }
            }
        }
        true
    }

    #[inline(always)]
    fn prune_args_valid(
        &self,
        min_age_scans: u64,
        min_z_world: f64,
        max_range_m: f64,
        sensor_origin: [f64; 3],
    ) -> bool {
        self.initialized
            && min_age_scans > 0
            && min_z_world.is_finite()
            && max_range_m.is_finite()
            && max_range_m > 0.0
            && sensor_origin.iter().all(|v| v.is_finite())
    }

    #[inline(always)]
    fn logical_world_center(&self, lx: usize, ly: usize, lz: usize) -> [f64; 3] {
        let res = self.cfg.resolution_m;
        [
            ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res,
            ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res,
            ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res,
        ]
    }

    #[inline(always)]
    fn count_plane_occ_nb8(&self, lx: usize, ly: usize, pz: usize) -> u8 {
        let (sx, sy, rx, ry) = (self.sx, self.sy, self.ring[0], self.ring[1]);
        let z_off = pz * self.plane_xy;
        let mut cnt = 0u8;
        for ny in ly.saturating_sub(1)..=(ly + 1).min(sy - 1) {
            let row = z_off + wrap_add(ry, ny, sy) * sx;
            for nx in lx.saturating_sub(1)..=(lx + 1).min(sx - 1) {
                if (nx != lx || ny != ly) && test_bit(&self.occupied_bits, row + wrap_add(rx, nx, sx)) {
                    cnt += 1;
                }
            }
        }
        cnt
    }

    #[inline(always)]
    fn vertical_neighbors(&self, p: usize, pz: usize, lz: usize) -> (usize, usize, bool, bool, bool) {
        let z_wrap = (self.sz - 1) * self.plane_xy;
        let p_z_dn = if pz == 0 { p + z_wrap } else { p - self.plane_xy };
        let p_z_up = if pz + 1 == self.sz { p - z_wrap } else { p + self.plane_xy };
        let dn_is_occ = lz > 0 && test_bit(&self.occupied_bits, p_z_dn);
        let up_is_occ = lz + 1 < self.sz && test_bit(&self.occupied_bits, p_z_up);
        let dn_is_free = lz > 0 && test_bit(&self.ray_free_bits, p_z_dn);
        (p_z_dn, p_z_up, up_is_occ, dn_is_occ, dn_is_free)
    }

    #[inline(always)]
    fn extract_col_args_valid(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
    ) -> bool {
        self.initialized
            && col_res_m.is_finite() && col_res_m > 0.0
            && max_range_m.is_finite() && max_range_m > 0.0
            && ground_z.is_finite()
            && body_height_m.is_finite() && body_height_m > 0.0
            && sensor_origin.iter().all(|v| v.is_finite())
    }

    pub fn prune_ray_adjacent_ghosts(
        &mut self,
        min_age_scans: u64,
        min_z_world: f64,
        max_range_m: f64,
        sensor_origin: [f64; 3],
    ) -> usize {
        if !self.prune_args_valid(min_age_scans, min_z_world, max_range_m, sensor_origin) {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let max_r_sq = max_range_m * max_range_m;
        let (sx, sy, sz, plane) = (self.sx, self.sy, self.sz, self.plane_xy);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let (y_wrap, x_wrap) = (plane - sx, sx - 1);
        let min_above_cells = ((0.14 / res).ceil() as usize).max(1);
        let below_search_cells = ((1.50 / res).ceil() as usize).max(min_above_cells);
        let mut to_clear: Vec<(usize, usize)> = Vec::new();

        for shard in &self.hit_bounds.shards {
            for &mv in &shard.map.meta {
                let m = hit_meta_free_mask(mv);
                let last_scan = self.scan_epoch_base + (hit_meta_scan_off(mv) as u64);
                if m.count_ones() < 2 || self.scan_seq.saturating_sub(last_scan) < min_age_scans {
                    continue;
                }
                let p = hit_meta_phys(mv) as usize;
                if !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let (px, py, pz) = self.phys_to_coords(p);
                let (lx, ly, lz) = (unwrap_sub(px, rx, sx), unwrap_sub(py, ry, sy), unwrap_sub(pz, rz, sz));
                let [cx, cy, cz] = self.logical_world_center(lx, ly, lz);
                let (dx, dy) = (cx - sensor_origin[0], cy - sensor_origin[1]);
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let (p_z_dn, p_z_up, up_is_occ, dn_is_occ, dn_is_free) = self.vertical_neighbors(p, pz, lz);
                if self.is_protected_ground(px, py, lz, cz, min_z_world, dn_is_free, min_above_cells, below_search_cells) {
                    continue;
                }
                let coplanar_nb = self.count_plane_occ_nb8(lx, ly, pz);
                let mut horiz_surf_nb = coplanar_nb;
                if !dn_is_free && horiz_surf_nb < 2 {
                    let (nz0, nz1) = (lz.saturating_sub(1), (lz + 1).min(sz - 1));
                    for ny in ly.saturating_sub(1)..=(ly + 1).min(sy - 1) {
                        let npy = wrap_add(ry, ny, sy) * sx;
                        for nx in lx.saturating_sub(1)..=(lx + 1).min(sx - 1) {
                            if nx == lx && ny == ly {
                                continue;
                            }
                            let col_nb = npy + wrap_add(rx, nx, sx);
                            if !test_bit(&self.occupied_bits, pz * plane + col_nb)
                                && (nz0..=nz1).any(|nz| {
                                    nz != lz && test_bit(&self.occupied_bits, wrap_add(rz, nz, sz) * plane + col_nb)
                                })
                            {
                                horiz_surf_nb += 1;
                            }
                        }
                    }
                }
                if (horiz_surf_nb >= 2 && !dn_is_free) || (coplanar_nb >= 3 && !up_is_occ) {
                    continue;
                }
                if self.log_odds[p] > L_HIT {
                    let pz_dn = if pz == 0 { sz - 1 } else { pz - 1 };
                    if up_is_occ || (dn_is_occ && self.count_plane_occ_nb8(lx, ly, pz_dn) < 2) {
                        continue;
                    }
                }
                let free_neighbors = [
                    (1u8, lx > 0, if px == 0 { p + x_wrap } else { p - 1 }),
                    (2, lx + 1 < sx, if px + 1 == sx { p - x_wrap } else { p + 1 }),
                    (4, ly > 0, if py == 0 { p + y_wrap } else { p - sx }),
                    (8, ly + 1 < sy, if py + 1 == sy { p - y_wrap } else { p + sx }),
                    (16, lz > 0, p_z_dn),
                    (32, lz + 1 < sz, p_z_up),
                ]
                .into_iter()
                .filter(|&(bit, cond, np)| {
                    (m & bit) != 0 && cond && test_bit(&self.ray_free_bits, np) && !test_bit(&self.occupied_bits, np)
                })
                .count();
                if free_neighbors >= 2 {
                    to_clear.push((lz, p));
                }
            }
        }

        if to_clear.is_empty() {
            return 0;
        }
        for &(lz, p) in &to_clear {
            self.clear_occupied_cell(p, lz);
            self.log_odds[p] = 0;
        }
        self.mark_render_dirty();
        self.generation = self.generation.wrapping_add(1);
        to_clear.len()
    }

    pub fn record_fov_scan(&mut self, sensor_origin: [f64; 3], points_xyzh: &[f32]) {
        self.fov_min_range.fill(f32::INFINITY);
        self.fov_az_hits = 0;
        if !sensor_origin.iter().all(|v| v.is_finite()) {
            return;
        }
        let (ox, oy, oz) = (sensor_origin[0], sensor_origin[1], sensor_origin[2]);
        let min_r = self.cfg.min_range_m.max(0.15);
        let min_r_sq = min_r * min_r;
        let (inv_az, inv_el) = (1.0 / FOV_AZ_STEP_RAD, 1.0 / FOV_EL_STEP_RAD);
        for chunk in points_xyzh.chunks_exact(4) {
            let (dx, dy, dz) = (chunk[0] as f64 - ox, chunk[1] as f64 - oy, chunk[2] as f64 - oz);
            let r_xy_sq = dx * dx + dy * dy;
            let dist_sq = r_xy_sq + dz * dz;
            if !dist_sq.is_finite() || dist_sq < min_r_sq || r_xy_sq < 0.0225 {
                continue;
            }
            let az_bin = (((dy.atan2(dx) + std::f64::consts::PI) * inv_az).floor() as isize)
                .rem_euclid(FOV_AZ_BINS as isize) as usize;
            self.fov_az_hits |= 1u128 << az_bin;
            let el_f = (dz.atan2(r_xy_sq.sqrt()) - FOV_EL_MIN_RAD) * inv_el;
            if el_f >= 0.0 && el_f < FOV_EL_BINS as f64 {
                let idx = (el_f as usize) * FOV_AZ_BINS + az_bin;
                let dist = dist_sq.sqrt() as f32;
                if dist < self.fov_min_range[idx] {
                    self.fov_min_range[idx] = dist;
                }
            }
        }
    }

    pub fn prune_fov_open_sky_ghosts(
        &mut self,
        min_age_scans: u64,
        min_z_world: f64,
        max_range_m: f64,
        sensor_origin: [f64; 3],
    ) -> usize {
        if self.fov_az_hits == 0
            || !self.prune_args_valid(min_age_scans, min_z_world, max_range_m, sensor_origin)
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let max_r_sq = max_range_m * max_range_m;
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let min_above_cells = ((0.16 / res).ceil() as usize).max(1);
        let below_search_cells = ((1.50 / res).ceil() as usize).max(min_above_cells);
        let (inv_az, inv_el) = (1.0 / FOV_AZ_STEP_RAD, 1.0 / FOV_EL_STEP_RAD);
        let ever_free_min_age = min_age_scans.min(8);
        let mut to_decay: Vec<(usize, usize)> = Vec::new();

        for shard in &self.hit_bounds.shards {
            for &mv in &shard.map.meta {
                let p = hit_meta_phys(mv) as usize;
                if !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let last_scan = self.scan_epoch_base + (hit_meta_scan_off(mv) as u64);
                let req_age = if test_bit(&self.ever_free_bits, p) { ever_free_min_age } else { min_age_scans };
                if self.scan_seq.saturating_sub(last_scan) < req_age {
                    continue;
                }
                let (px, py, pz) = self.phys_to_coords(p);
                let (lx, ly, lz) = (unwrap_sub(px, rx, sx), unwrap_sub(py, ry, sy), unwrap_sub(pz, rz, sz));
                let [cx, cy, cz] = self.logical_world_center(lx, ly, lz);
                let (dx, dy, dz) = (cx - sensor_origin[0], cy - sensor_origin[1], cz - sensor_origin[2]);
                let r_xy_sq = dx * dx + dy * dy;
                let dist_sq = r_xy_sq + dz * dz;
                if dist_sq < 0.25 || dist_sq > max_r_sq || r_xy_sq < 0.09 {
                    continue;
                }
                let el_f = (dz.atan2(r_xy_sq.sqrt()) - FOV_EL_MIN_RAD) * inv_el;
                if !(el_f >= 1.0 && el_f < (FOV_EL_BINS - 1) as f64) {
                    continue;
                }
                let el_bin = el_f as usize;
                let az_bin = (((dy.atan2(dx) + std::f64::consts::PI) * inv_az).floor() as isize)
                    .rem_euclid(FOV_AZ_BINS as isize) as usize;
                let az_prev = if az_bin == 0 { FOV_AZ_BINS - 1 } else { az_bin - 1 };
                let az_next = if az_bin + 1 == FOV_AZ_BINS { 0 } else { az_bin + 1 };
                if (self.fov_az_hits & ((1u128 << az_prev) | (1u128 << az_bin) | (1u128 << az_next))) == 0 {
                    continue;
                }
                let clear_thresh = dist_sq.sqrt() as f32 + FOV_CLEAR_MARGIN_M;
                let occluded = ((el_bin - 1)..=(el_bin + 1)).any(|eb| {
                    let row = eb * FOV_AZ_BINS;
                    [az_prev, az_bin, az_next].iter().any(|&ab| self.fov_min_range[row + ab] <= clear_thresh)
                });
                if occluded {
                    continue;
                }
                let (_, _, up_is_occ, dn_is_occ, dn_is_free) = self.vertical_neighbors(p, pz, lz);
                if self.is_protected_ground(px, py, lz, cz, min_z_world, dn_is_free, min_above_cells, below_search_cells)
                    || (!up_is_occ && !dn_is_occ && self.count_plane_occ_nb8(lx, ly, pz) >= 3)
                {
                    continue;
                }
                to_decay.push((lz, p));
            }
        }

        if to_decay.is_empty() {
            return 0;
        }
        let mut cleared = 0usize;
        for &(lz, p) in &to_decay {
            let next = self.log_odds[p].saturating_add(L_MISS).max(0);
            self.log_odds[p] = next;
            if next < L_OCC_EXIT && self.clear_occupied_cell(p, lz) {
                cleared += 1;
            }
        }
        if cleared > 0 {
            self.mark_render_dirty();
            self.generation = self.generation.wrapping_add(1);
        }
        cleared
    }

    pub fn is_ever_free_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .is_some_and(|(lx, ly, lz)| test_bit(&self.ever_free_bits, self.phys_index(lx, ly, lz)))
    }

    /// Extract coarse columns confirmed free of live obstacles across the body band
    /// by live LiDAR rays, returning `[wx, wy, floor_z_or_nan, clear_min_z, clear_max_z]`.
    pub fn extract_observed_clear_columns(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
    ) -> Vec<[f64; 5]> {
        if !self.extract_col_args_valid(col_res_m, sensor_origin, max_range_m, ground_z, body_height_m) {
            return Vec::new();
        }
        let res = self.cfg.resolution_m;
        let (clear_min_z, clear_max_z) = (ground_z + 0.22, ground_z + body_height_m + 0.25);
        let (floor_min_z, floor_max_z) = (ground_z - 0.16, ground_z + 0.12);
        let z_clear_lo = ((clear_min_z / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z_clear_hi = ((clear_max_z / res).floor() as i32 - self.origin_cell[2]).min(self.sz as i32 - 1);
        if z_clear_lo > z_clear_hi {
            return Vec::new();
        }
        let z_floor_lo = ((floor_min_z / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z_floor_hi = ((floor_max_z / res).floor() as i32 - self.origin_cell[2]).min(self.sz as i32 - 1);

        let min_wx = (sensor_origin[0] - max_range_m).max(self.origin_cell[0] as f64 * res);
        let max_wx = (sensor_origin[0] + max_range_m).min((self.origin_cell[0] + self.sx as i32) as f64 * res);
        let min_wy = (sensor_origin[1] - max_range_m).max(self.origin_cell[1] as f64 * res);
        let max_wy = (sensor_origin[1] + max_range_m).min((self.origin_cell[1] + self.sy as i32) as f64 * res);
        let (gx0, gx1) = ((min_wx / col_res_m).floor() as i32, (max_wx / col_res_m).floor() as i32);
        let (gy0, gy1) = ((min_wy / col_res_m).floor() as i32, (max_wy / col_res_m).floor() as i32);
        if gx0 > gx1 || gy0 > gy1 {
            return Vec::new();
        }

        let (sx, sy, sz, plane) = (self.sx, self.sy, self.sz, self.plane_xy);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let max_r_sq = max_range_m * max_range_m;
        let z_base = z_clear_lo as usize;
        let n_z_slices = ((z_clear_hi - z_clear_lo + 1) as usize).min(64);
        let axis_range = |g: i32, w: f64, orig: i32, dim: usize| -> Option<(usize, usize)> {
            let mut lo = (((g as f64 * col_res_m) / res).floor() as i32 - orig).max(0);
            let mut hi = ((((g + 1) as f64 * col_res_m) / res).floor() as i32 - 1 - orig).min(dim as i32 - 1);
            if lo > hi {
                let lc = (w / res).floor() as i32 - orig;
                if (0..dim as i32).contains(&lc) {
                    (lo, hi) = (lc, lc);
                }
            }
            (lo <= hi).then_some((lo as usize, hi as usize))
        };

        let mut out = Vec::new();
        for gy in gy0..=gy1 {
            let wy = (gy as f64 + 0.5) * col_res_m;
            let dy = wy - sensor_origin[1];
            if dy * dy > max_r_sq {
                continue;
            }
            let Some((ly0, ly1)) = axis_range(gy, wy, self.origin_cell[1], sy) else {
                continue;
            };
            for gx in gx0..=gx1 {
                let wx = (gx as f64 + 0.5) * col_res_m;
                let dx = wx - sensor_origin[0];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let Some((lx0, lx1)) = axis_range(gx, wx, self.origin_cell[0], sx) else {
                    continue;
                };
                let col_xy = (lx1 - lx0 + 1) * (ly1 - ly0 + 1);
                let min_free = (col_xy * n_z_slices / 3).clamp(3, 12);
                let (mut free_hits, mut free_z_mask, mut blocked) = (0usize, 0u64, false);
                'z_sweep: for lz in z_base..=z_clear_hi as usize {
                    let pz = wrap_add(rz, lz, sz);
                    let (has_occ, has_rf) = (self.z_occ_counts[pz] > 0, self.z_has_rf[pz]);
                    if !has_occ && !has_rf {
                        continue;
                    }
                    let z_off = pz * plane;
                    let z_rel = lz - z_base;
                    let z_bit = if z_rel < 64 { 1u64 << z_rel } else { 0 };
                    for ly in ly0..=ly1 {
                        let row = z_off + wrap_add(ry, ly, sy) * sx;
                        for lx in lx0..=lx1 {
                            let p = row + wrap_add(rx, lx, sx);
                            if has_occ && test_bit(&self.occupied_bits, p) {
                                blocked = true;
                                break 'z_sweep;
                            }
                            if has_rf && test_bit(&self.ray_free_bits, p) {
                                free_hits += 1;
                                free_z_mask |= z_bit;
                            }
                        }
                    }
                }
                if blocked || free_hits < min_free || free_z_mask == 0 {
                    continue;
                }
                let (mut best_lo, mut best_len, mut cur_lo, mut cur_len) = (0usize, 0usize, 0usize, 0usize);
                for b in 0..n_z_slices {
                    if (free_z_mask & (1u64 << b)) != 0 {
                        if cur_len == 0 {
                            cur_lo = b;
                        }
                        cur_len += 1;
                        if cur_len > best_len {
                            (best_lo, best_len) = (cur_lo, cur_len);
                        }
                    } else {
                        cur_len = 0;
                    }
                }
                let obs_min_z = ((self.origin_cell[2] + z_clear_lo + best_lo as i32) as f64 * res).max(clear_min_z);
                let obs_max_z = ((self.origin_cell[2] + z_clear_lo + (best_lo + best_len) as i32) as f64 * res).min(clear_max_z);
                if best_len == 0 || obs_max_z <= obs_min_z {
                    continue;
                }
                let (mut floor_sum, mut floor_cnt) = (0.0_f64, 0u32);
                if z_floor_lo <= z_floor_hi {
                    for lz in z_floor_lo as usize..=z_floor_hi as usize {
                        let pz = wrap_add(rz, lz, sz);
                        if self.z_occ_counts[pz] == 0 {
                            continue;
                        }
                        let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                        let z_off = pz * plane;
                        for ly in ly0..=ly1 {
                            let row = z_off + wrap_add(ry, ly, sy) * sx;
                            for lx in lx0..=lx1 {
                                if test_bit(&self.occupied_bits, row + wrap_add(rx, lx, sx)) {
                                    floor_sum += cz;
                                    floor_cnt += 1;
                                }
                            }
                        }
                    }
                }
                let floor_z = if floor_cnt >= if col_xy <= 1 { 1 } else { 2 } {
                    floor_sum / (floor_cnt as f64)
                } else {
                    f64::NAN
                };
                out.push([wx, wy, floor_z, obs_min_z, obs_max_z]);
            }
        }
        out
    }

    pub fn extract_live_obstacle_columns_masked(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
        obstacle_bits: Option<&[u8]>,
    ) -> Vec<[f64; 4]> {
        let obs_mask = obstacle_bits.filter(|b| b.len() >= self.bitmap_bytes);
        let plane = self.sx * self.sy;
        let obs_has = |obs: &[u8], lx: usize, ly: usize, lz: usize| -> bool {
            let lin = lz * plane + ly * self.sx + lx;
            (obs[lin >> 3] & (1u8 << (lin & 7))) != 0
        };
        if !self.extract_col_args_valid(col_res_m, sensor_origin, max_range_m, ground_z, body_height_m) {
            return Vec::new();
        }
        let res = self.cfg.resolution_m;
        let inv_col_res = 1.0 / col_res_m;
        let max_r_sq = max_range_m * max_range_m;
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let (orig_x, orig_y, orig_z) = (self.origin_cell[0], self.origin_cell[1], self.origin_cell[2]);
        let grid_z_min = (orig_z as f64) * res;
        let grid_z_max = ((orig_z + sz as i32) as f64) * res;
        let (z_lo, z_hi, surf_z_lo) = if obs_mask.is_some() {
            let lo = (ground_z - 1.8).max(grid_z_min);
            let hi = (ground_z + 1.8).min(grid_z_max);
            (lo, hi, lo)
        } else {
            (ground_z + 0.22, ground_z + body_height_m, ground_z - 0.15)
        };
        if z_lo > z_hi {
            return Vec::new();
        }
        let lz_lo = (((surf_z_lo / res - 0.5).floor() as i32) - orig_z - 1).max(0) as usize;
        let lz_hi = (((z_hi / res - 0.5).ceil() as i32) - orig_z + 1).min(sz as i32 - 1);
        if lz_hi < lz_lo as i32 {
            return Vec::new();
        }
        let lz_hi = lz_hi as usize;

        #[derive(Clone, Copy)]
        struct LiveCol {
            obs_cnt: u32,
            obs_min_z: f64,
            obs_max_z: f64,
            surf_min_z: f64,
            surf_max_z: f64,
            present: bool,
            walkable: bool,
        }
        const EMPTY_COL: LiveCol = LiveCol {
            obs_cnt: 0,
            obs_min_z: f64::INFINITY,
            obs_max_z: f64::NEG_INFINITY,
            surf_min_z: f64::INFINITY,
            surf_max_z: f64::NEG_INFINITY,
            present: false,
            walkable: false,
        };

        let min_x = (sensor_origin[0] - max_range_m).max((orig_x as f64) * res);
        let max_x = (sensor_origin[0] + max_range_m).min(((orig_x + sx as i32) as f64) * res);
        let min_y = (sensor_origin[1] - max_range_m).max((orig_y as f64) * res);
        let max_y = (sensor_origin[1] + max_range_m).min(((orig_y + sy as i32) as f64) * res);
        if min_x > max_x || min_y > max_y {
            return Vec::new();
        }
        let (gx0, gx1) = ((min_x * inv_col_res).floor() as i32 - 1, (max_x * inv_col_res).floor() as i32 + 1);
        let (gy0, gy1) = ((min_y * inv_col_res).floor() as i32 - 1, (max_y * inv_col_res).floor() as i32 + 1);
        let n_gx = (gx1 as i64 - gx0 as i64 + 1).max(0) as usize;
        let n_gy = (gy1 as i64 - gy0 as i64 + 1).max(0) as usize;
        if n_gx == 0 || n_gy == 0 || n_gx.saturating_mul(n_gy) > 65_536 {
            return Vec::new();
        }

        const MAX_LIVE_OBS_AGE_SCANS: u64 = 30;
        const MAX_STATIC_LIVE_OBS_AGE_SCANS: u64 = 180;
        const MAX_STAIR_STEP_M: f64 = 0.23;

        let mut grid = vec![EMPTY_COL; n_gx * n_gy];
        let mut touched: Vec<u32> = Vec::new();
        let mut has_obs_col = false;
        for shard in &self.hit_bounds.shards {
            for &mv in &shard.map.meta {
                let p = hit_meta_phys(mv) as usize;
                let last_scan = self.scan_epoch_base + (hit_meta_scan_off(mv) as u64);
                let age = self.scan_seq.saturating_sub(last_scan);
                if age > MAX_LIVE_OBS_AGE_SCANS
                    && (age > MAX_STATIC_LIVE_OBS_AGE_SCANS || self.log_odds[p] < L_MAX)
                {
                    continue;
                }
                let (px, py, pz) = self.phys_to_coords(p);
                let lz = unwrap_sub(pz, rz, sz);
                if lz < lz_lo || lz > lz_hi {
                    continue;
                }
                let cz = ((orig_z + lz as i32) as f64 + 0.5) * res;
                if cz < surf_z_lo || cz > z_hi || !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let (lx, ly) = (unwrap_sub(px, rx, sx), unwrap_sub(py, ry, sy));
                let [cx, cy, _] = self.logical_world_center(lx, ly, lz);
                let (dx, dy) = (cx - sensor_origin[0], cy - sensor_origin[1]);
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let ix = ((cx * inv_col_res).floor() as i32 - gx0) as usize;
                let iy = ((cy * inv_col_res).floor() as i32 - gy0) as usize;
                if ix >= n_gx || iy >= n_gy {
                    continue;
                }
                let idx = iy * n_gx + ix;
                let entry = &mut grid[idx];
                if !entry.present {
                    entry.present = true;
                    entry.surf_min_z = cz;
                    entry.surf_max_z = cz;
                    touched.push(idx as u32);
                } else {
                    entry.surf_min_z = entry.surf_min_z.min(cz);
                    entry.surf_max_z = entry.surf_max_z.max(cz);
                }
                if cz >= z_lo && obs_mask.is_none_or(|obs| obs_has(obs, lx, ly, lz)) {
                    entry.obs_cnt += 1;
                    entry.obs_min_z = entry.obs_min_z.min(cz);
                    entry.obs_max_z = entry.obs_max_z.max(cz);
                    if entry.obs_cnt >= 2 {
                        has_obs_col = true;
                    }
                }
            }
        }
        if !has_obs_col {
            return Vec::new();
        }

        if obs_mask.is_none() {
            let mut queue: Vec<(usize, usize, f64)> = Vec::new();
            for &idx_u32 in &touched {
                let idx = idx_u32 as usize;
                let c = &mut grid[idx];
                if c.surf_max_z <= z_lo && (c.surf_max_z - c.surf_min_z) <= MAX_STAIR_STEP_M {
                    c.walkable = true;
                    queue.push((idx % n_gx, idx / n_gx, c.surf_max_z));
                }
            }
            let mut head = 0usize;
            while head < queue.len() {
                let (ix, iy, uz) = queue[head];
                head += 1;
                for ny in iy.saturating_sub(1)..=(iy + 1).min(n_gy - 1) {
                    let row = ny * n_gx;
                    for nx in ix.saturating_sub(1)..=(ix + 1).min(n_gx - 1) {
                        if nx == ix && ny == iy {
                            continue;
                        }
                        let nc = &mut grid[row + nx];
                        if nc.present
                            && !nc.walkable
                            && (nc.surf_max_z - nc.surf_min_z) <= MAX_STAIR_STEP_M
                            && (nc.surf_max_z - uz).abs() <= MAX_STAIR_STEP_M
                        {
                            nc.walkable = true;
                            queue.push((nx, ny, nc.surf_max_z));
                        }
                    }
                }
            }
        }

        let mut out = Vec::with_capacity(touched.len());
        for idx_u32 in touched {
            let idx = idx_u32 as usize;
            let c = grid[idx];
            if c.obs_cnt >= 2 && !c.walkable {
                let gx = gx0 + (idx % n_gx) as i32;
                let gy = gy0 + (idx / n_gx) as i32;
                out.push([((gx as f64) + 0.5) * col_res_m, ((gy as f64) + 0.5) * col_res_m, c.obs_min_z, c.obs_max_z]);
            }
        }
        out
    }

    #[inline(always)]
    pub(super) fn logical_inflated_bit(&self, lx: usize, ly: usize, lz: usize) -> bool {
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_inflation_locked(&mut cache);
        let off = lz * self.plane_words_padded + ly * self.row_words + (lx >> 6);
        (cache.inflated_row_bits[off] & (1u64 << (lx & 63))) != 0
    }

    pub fn is_inflated_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .is_some_and(|(lx, ly, lz)| self.logical_inflated_bit(lx, ly, lz))
    }

    pub fn is_measured_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .is_some_and(|(lx, ly, lz)| test_bit(&self.occupied_bits, self.phys_index(lx, ly, lz)))
    }

    pub fn is_saturated_static_near(&self, x: f64, y: f64, z: f64) -> bool {
        if !self.initialized {
            return false;
        }
        let Some((lx, ly, lz)) = self.world_to_logical(x, y, z) else {
            return false;
        };
        for nz in lz..=(lz + 1).min(self.sz - 1) {
            let pz = wrap_add(self.ring[2], nz, self.sz);
            if self.z_occ_counts[pz] == 0 {
                continue;
            }
            let z_base = pz * self.plane_xy;
            for ny in ly.saturating_sub(1)..=(ly + 1).min(self.sy - 1) {
                let row = z_base + wrap_add(self.ring[1], ny, self.sy) * self.sx;
                for nx in lx.saturating_sub(1)..=(lx + 1).min(self.sx - 1) {
                    if self.log_odds[row + wrap_add(self.ring[0], nx, self.sx)] >= L_MAX {
                        return true;
                    }
                }
            }
        }
        false
    }
}
