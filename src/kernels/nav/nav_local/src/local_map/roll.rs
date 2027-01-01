//! Ring-buffer rolling, slice eviction, and lazy measured/inflated cache flushing.

use super::*;

impl LocalObstacleMap {
    #[inline]
    pub(super) fn mark_render_dirty(&mut self) {
        let cache = self.render_cache.get_mut().unwrap_or_else(|e| e.into_inner());
        if self.all_slices_dirty {
            cache.meas_all_dirty = true;
            cache.inf_dirty = true;
            cache.meas_z_dirty.fill(0);
            self.all_slices_dirty = false;
            self.occ_z_dirty.fill(0);
        } else {
            for wi in 0..self.occ_z_dirty.len() {
                let w = self.occ_z_dirty[wi];
                if w != 0 {
                    cache.meas_z_dirty[wi] |= w;
                    cache.inf_dirty = true;
                    self.occ_z_dirty[wi] = 0;
                }
            }
        }
    }

    pub(super) fn flush_measured_locked(&self, cache: &mut RenderCache) {
        if !cache.meas_all_dirty && cache.meas_z_dirty.iter().all(|&w| w == 0) {
            return;
        }
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let (plane, rw, tail_mask, pwp) = (self.plane_xy, self.row_words, self.row_tail_mask, self.plane_words_padded);
        let full_rebuild = cache.meas_all_dirty;

        for lz in 0..sz {
            if !full_rebuild && !test_bit(&cache.meas_z_dirty, lz) {
                continue;
            }
            let pz = wrap_add(rz, lz, sz);
            let dst = &mut cache.measured_row_bits[lz * pwp..(lz + 1) * pwp];
            let nonempty = &mut cache.measured_slice_nonempty[lz];
            if self.z_occ_counts[pz] == 0 {
                if *nonempty {
                    dst.fill(0);
                    *nonempty = false;
                }
            } else {
                unpack_phys_slice_to_rows(
                    &self.occupied_bits, pz * plane, sx, sy, rx, ry, rw, tail_mask, dst,
                );
                *nonempty = true;
            }
        }
        cache.meas_all_dirty = false;
        cache.meas_z_dirty.fill(0);
    }

    // Direct on-demand 2D/3D inflation pass (allocated lazily only when legacy inflation is queried).
    pub(super) fn flush_inflation_locked(&self, cache: &mut RenderCache) {
        self.flush_measured_locked(cache);
        if !cache.inf_dirty && !cache.inflated_row_bits.is_empty() {
            return;
        }
        let (sx, sy, sz, rw, pwp) = (self.sx, self.sy, self.sz, self.row_words, self.plane_words_padded);
        cache.inflated_row_bits.resize(sz * pwp, 0);
        cache.inflated_row_bits.fill(0);
        let mut plane_buf = vec![0u64; pwp];
        for lz in 0..sz {
            if !cache.measured_slice_nonempty[lz] {
                continue;
            }
            let z0 = (lz as i32 + self.dz_min).max(0);
            let z1 = (lz as i32 + self.dz_max).min(sz as i32 - 1);
            if z0 > z1 {
                continue;
            }
            plane_buf.fill(0);
            let src = &cache.measured_row_bits[lz * pwp..(lz + 1) * pwp];
            for ly in 0..sy {
                let row = &src[ly * rw..(ly + 1) * rw];
                for (wk, &word) in row.iter().enumerate() {
                    let mut w = word;
                    while w != 0 {
                        let lx = (wk << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        for span in &self.spans {
                            let ny = ly as i32 + span.dy;
                            if ny < 0 || ny >= sy as i32 {
                                continue;
                            }
                            let x0 = (lx as i32 + span.x_min).max(0) as usize;
                            let x1 = (lx as i32 + span.x_max).min(sx as i32 - 1) as usize;
                            if x0 <= x1 {
                                set_word_bit_range(&mut plane_buf[ny as usize * rw..], x0, x1 - x0 + 1);
                            }
                        }
                    }
                }
            }
            for nz in z0 as usize..=z1 as usize {
                let dst = &mut cache.inflated_row_bits[nz * pwp..(nz + 1) * pwp];
                for (d, &s) in dst.iter_mut().zip(plane_buf.iter()) {
                    *d |= s;
                }
            }
        }
        cache.z_inf_counts.resize(sz, 0);
        let mut total = 0usize;
        for nz in 0..sz {
            let cnt: u32 = cache.inflated_row_bits[nz * pwp..(nz + 1) * pwp]
                .iter()
                .map(|w| w.count_ones())
                .sum();
            cache.z_inf_counts[nz] = cnt;
            total += cnt as usize;
        }
        cache.inflated_count = total;
        cache.inf_dirty = false;
    }

    #[inline(always)]
    pub(super) fn phys_to_coords(&self, p: usize) -> (usize, usize, usize) {
        let pz = p / self.plane_xy;
        let rem = p - pz * self.plane_xy;
        let py = rem / self.sx;
        (rem - py * self.sx, py, pz)
    }

    #[inline(always)]
    pub(super) fn clear_occupied_cell(&mut self, p: usize, lz: usize) -> bool {
        if !test_bit(&self.occupied_bits, p) {
            return false;
        }
        clear_bit(&mut self.occupied_bits, p);
        self.occupied_count -= 1;
        let pz = wrap_add(self.ring[2], lz, self.sz);
        self.z_occ_counts[pz] -= 1;
        self.hit_bounds.remove(p as u32);
        set_bit(&mut self.occ_z_dirty, lz);
        true
    }

    // A measured endpoint blocks immediately even when prior free-space log-odds
    // dominate; only a subsequent ray passing through the cell resolves it.
    #[inline(always)]
    pub(super) fn apply_hit_phys_deferred(&mut self, p: usize, lz: usize) {
        let cur = self.log_odds[p];
        if cur == L_MAX {
            return;
        }
        let cap = if test_bit(&self.ever_free_bits, p) { L_EVER_FREE_MAX } else { L_MAX };
        if cur == L_MIN {
            clear_bit(&mut self.saturated_free_bits, p);
        }
        self.log_odds[p] = cur.saturating_add(L_HIT).min(cap);
        if !test_bit(&self.occupied_bits, p) {
            set_bit(&mut self.occupied_bits, p);
            self.occupied_count += 1;
            let pz = wrap_add(self.ring[2], lz, self.sz);
            self.z_occ_counts[pz] += 1;
            set_bit(&mut self.occ_z_dirty, lz);
        }
        clear_bit(&mut self.ray_free_bits, p);
        if test_bit(&self.known_free_bits, p) {
            clear_bit(&mut self.known_free_bits, p);
            clear_bit(&mut self.drop_fresh_bits, p);
            self.known_free_count -= 1;
        }
    }

    #[inline(always)]
    pub(super) fn apply_miss_phys_deferred(&mut self, p: usize) {
        let next = self.log_odds[p].saturating_add(L_MISS).max(L_MIN);
        self.log_odds[p] = next;
        if next >= L_OCC_EXIT {
            return;
        }
        if next == L_MIN {
            set_bit(&mut self.saturated_free_bits, p);
            set_bit(&mut self.ever_free_bits, p);
        }
        let pz = p / self.plane_xy;
        if test_bit(&self.occupied_bits, p) {
            let lz = unwrap_sub(pz, self.ring[2], self.sz);
            self.clear_occupied_cell(p, lz);
        }
        if !test_bit(&self.ray_free_bits, p) {
            set_bit(&mut self.ray_free_bits, p);
            self.z_has_rf[pz] = true;
        }
    }

    pub(super) fn decay_drop_free_bits(&mut self) -> bool {
        let mut removed = 0usize;
        for wi in 0..self.ray_seen_words {
            let active = self.known_free_bits[wi];
            if active == 0 {
                self.drop_fresh_bits[wi] = 0;
                continue;
            }
            let next_active = active & self.drop_fresh_bits[wi];
            let expired = active & !next_active;
            if expired != 0 {
                self.known_free_bits[wi] = next_active;
                removed += expired.count_ones() as usize;
            }
            self.drop_fresh_bits[wi] = 0;
        }
        self.known_free_count -= removed;
        if self.known_free_count == 0 {
            self.z_has_kf.fill(false);
        }
        removed > 0
    }

    #[inline(always)]
    pub(super) fn evict_row_range(&mut self, run_start: usize, run_len: usize, pz: usize) {
        let mut occ_dec = 0u32;
        let mut rf_dec = 0usize;
        evict_word_range(
            &mut self.log_odds,
            &mut self.occupied_bits,
            &mut self.ray_free_bits,
            &mut self.saturated_free_bits,
            run_start,
            run_len,
            0,
            self.z_occ_counts[pz] > 0,
            self.z_has_rf[pz],
            self.min_hits >= 2,
            &mut occ_dec,
            &mut rf_dec,
            |p| self.hit_bounds.remove(p),
        );
        self.occupied_count -= occ_dec as usize;
        self.z_occ_counts[pz] -= occ_dec;
        if self.z_has_rf[pz] {
            clear_bit_range(&mut self.ever_free_bits, run_start, run_len);
        }
        if self.z_has_kf[pz] {
            self.known_free_count -= clear_bit_range_pair(
                &mut self.known_free_bits,
                &mut self.drop_fresh_bits,
                run_start,
                run_len,
            );
        }
    }

    pub(super) fn roll_to_origin(&mut self, target_origin: [i32; 3]) {
        if !self.initialized {
            self.origin_cell = target_origin;
            self.initialized = true;
            return;
        }
        let dx = target_origin[0] - self.origin_cell[0];
        let dy = target_origin[1] - self.origin_cell[1];
        let dz = target_origin[2] - self.origin_cell[2];
        let thresh = self.roll_threshold_cells;
        if dx.abs() < thresh && dy.abs() < thresh && dz.abs() < thresh {
            return;
        }
        if dx.unsigned_abs() as usize >= self.sx
            || dy.unsigned_abs() as usize >= self.sy
            || dz.unsigned_abs() as usize >= self.sz
        {
            self.clear();
            self.origin_cell = target_origin;
            self.initialized = true;
            return;
        }
        if dx != 0 {
            self.roll_axis_x(dx);
        }
        if dy != 0 {
            self.roll_axis_y(dy);
        }
        if dz != 0 {
            self.roll_axis_z(dz);
        }
        self.all_slices_dirty = true;
    }

    #[inline(always)]
    fn slice_is_empty(&self, pz: usize) -> bool {
        self.min_hits < 2 && self.z_occ_counts[pz] == 0 && !self.z_has_rf[pz] && !self.z_has_kf[pz]
    }

    #[inline(always)]
    fn advance_ring_axis(&mut self, axis: usize, delta: i32, dim: usize) {
        self.origin_cell[axis] += delta;
        self.ring[axis] = ((self.ring[axis] as isize + delta as isize).rem_euclid(dim as isize)) as usize;
    }

    pub(super) fn roll_axis_x(&mut self, dx: i32) {
        let count = dx.unsigned_abs() as usize;
        let (sx, sy, sz, plane) = (self.sx, self.sy, self.sz, self.plane_xy);
        let px_start = wrap_add(self.ring[0], if dx > 0 { 0 } else { sx - count }, sx);
        let first = count.min(sx - px_start);
        let second = count - first;
        for pz in 0..sz {
            if self.slice_is_empty(pz) {
                continue;
            }
            let z_base = pz * plane;
            for py in 0..sy {
                let row = z_base + py * sx;
                self.evict_row_range(row + px_start, first, pz);
                if second > 0 {
                    self.evict_row_range(row, second, pz);
                }
            }
        }
        self.advance_ring_axis(0, dx, sx);
    }

    pub(super) fn roll_axis_y(&mut self, dy: i32) {
        let count = dy.unsigned_abs() as usize;
        let (sx, sy, sz, plane, ry_old) = (self.sx, self.sy, self.sz, self.plane_xy, self.ring[1]);
        let (evict_start, evict_end) = if dy > 0 { (0, count) } else { (sy - count, sy) };
        for pz in 0..sz {
            if self.slice_is_empty(pz) {
                continue;
            }
            let z_base = pz * plane;
            for ly in evict_start..evict_end {
                let py = wrap_add(ry_old, ly, sy);
                self.evict_row_range(z_base + py * sx, sx, pz);
            }
        }
        self.advance_ring_axis(1, dy, sy);
    }

    pub(super) fn roll_axis_z(&mut self, dz: i32) {
        let count = dz.unsigned_abs() as usize;
        let (sz, plane, rz_old) = (self.sz, self.plane_xy, self.ring[2]);
        let (evict_start, evict_end) = if dz > 0 { (0, count) } else { (sz - count, sz) };
        for lz in evict_start..evict_end {
            let pz = wrap_add(rz_old, lz, sz);
            if self.slice_is_empty(pz) {
                continue;
            }
            self.evict_row_range(pz * plane, plane, pz);
            self.z_occ_counts[pz] = 0;
            self.z_has_rf[pz] = false;
            self.z_has_kf[pz] = false;
        }
        self.advance_ring_axis(2, dz, sz);
    }

    #[cfg(test)]
    pub(super) fn evict_slices_parallel<F>(&mut self, clear_deferred_lo: bool, evict_slice: F)
    where
        F: Fn(
                &mut [i8],
                &mut [u64],
                &mut [u64],
                &mut [u64],
                usize,
                bool,
                bool,
                &mut [Vec<u32>; HIT_BOUNDS_SHARDS],
                &mut u32,
                &mut usize,
            ) + Sync,
    {
        let (sz, plane, sw) = (self.sz, self.plane_xy, self.plane_xy >> 6);
        let mut shards: [Vec<u32>; HIT_BOUNDS_SHARDS] = std::array::from_fn(|_| Vec::new());
        let mut rf_dec = 0usize;
        for pz in 0..sz {
            let (has_occ, has_rf) = (self.z_occ_counts[pz] > 0, self.z_has_rf[pz]);
            if !clear_deferred_lo && !has_occ && !has_rf {
                continue;
            }
            let mut occ_dec = 0u32;
            evict_slice(
                &mut self.log_odds[pz * plane..(pz + 1) * plane],
                &mut self.occupied_bits[pz * sw..(pz + 1) * sw],
                &mut self.ray_free_bits[pz * sw..(pz + 1) * sw],
                &mut self.saturated_free_bits[pz * sw..(pz + 1) * sw],
                pz * plane, has_occ, has_rf, &mut shards, &mut occ_dec, &mut rf_dec,
            );
            self.occupied_count -= occ_dec as usize;
            self.z_occ_counts[pz] -= occ_dec;
        }
        for (sh, shard) in self.hit_bounds.shards.iter_mut().enumerate() {
            for &p in &shards[sh] {
                shard.map.remove(p);
            }
        }
    }
}
