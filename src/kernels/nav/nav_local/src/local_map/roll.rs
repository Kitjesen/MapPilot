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

    // Direct on-demand 2D/3D inflation pass using SWAR word-level horizontal dilation pyramid.
    pub(super) fn flush_inflation_locked(&self, cache: &mut RenderCache) {
        self.flush_measured_locked(cache);
        if !cache.inf_dirty && !cache.inflated_row_bits.is_empty() {
            return;
        }
        let (sy, sz, rw, tail_mask, pwp) =
            (self.sy, self.sz, self.row_words, self.row_tail_mask, self.plane_words_padded);
        cache.inflated_row_bits.resize(sz * pwp, 0);
        cache.inflated_row_bits.fill(0);
        let mut plane_buf = vec![0u64; pwp];
        let max_h = self.max_span_x;
        let need_dil = (max_h + 1) * rw;
        let mut dil_stack = [0u64; 17 * 8];
        let mut dil_heap = if need_dil > dil_stack.len() { vec![0u64; need_dil] } else { Vec::new() };
        let dil: &mut [u64] = if need_dil <= dil_stack.len() {
            &mut dil_stack[..need_dil]
        } else {
            &mut dil_heap[..need_dil]
        };

        let (mut prev_y0, mut prev_y1) = (0usize, 0usize);
        for lz in 0..sz {
            if !cache.measured_slice_nonempty[lz] {
                continue;
            }
            let z0 = (lz as i32 + self.dz_min).max(0);
            let z1 = (lz as i32 + self.dz_max).min(sz as i32 - 1);
            if z0 > z1 {
                continue;
            }
            if prev_y0 < prev_y1 {
                plane_buf[prev_y0 * rw..prev_y1 * rw].fill(0);
            }
            let (mut ny_min, mut ny_max) = (sy, 0usize);
            let src = &cache.measured_row_bits[lz * pwp..(lz + 1) * pwp];
            for ly in 0..sy {
                let row = &src[ly * rw..(ly + 1) * rw];
                if row.iter().fold(0u64, |acc, &w| acc | w) == 0 {
                    continue;
                }
                dil[..rw].copy_from_slice(row);
                for h in 1..=max_h {
                    let prev_off = (h - 1) * rw;
                    let cur_off = h * rw;
                    if rw == 1 {
                        let a = dil[prev_off];
                        dil[cur_off] = (a | (a << 1) | (a >> 1)) & tail_mask;
                    } else {
                        let a0 = dil[prev_off];
                        dil[cur_off] = a0 | (a0 << 1) | (a0 >> 1) | (dil[prev_off + 1] << 63);
                        for k in 1..rw - 1 {
                            let a = dil[prev_off + k];
                            dil[cur_off + k] = a
                                | (a << 1)
                                | (a >> 1)
                                | (dil[prev_off + k - 1] >> 63)
                                | (dil[prev_off + k + 1] << 63);
                        }
                        let al = dil[prev_off + rw - 1];
                        dil[cur_off + rw - 1] =
                            (al | (al << 1) | (al >> 1) | (dil[prev_off + rw - 2] >> 63))
                                & tail_mask;
                    }
                }
                for span in &self.spans {
                    let ny = ly as i32 + span.dy;
                    if (ny as u32) >= (sy as u32) {
                        continue;
                    }
                    let nyu = ny as usize;
                    ny_min = ny_min.min(nyu);
                    ny_max = ny_max.max(nyu);
                    let d_off = (span.x_max as usize) * rw;
                    let dst = &mut plane_buf[nyu * rw..(nyu + 1) * rw];
                    let d_row = &dil[d_off..d_off + rw];
                    for k in 0..rw {
                        dst[k] |= d_row[k];
                    }
                }
            }
            if ny_min > ny_max {
                (prev_y0, prev_y1) = (0, 0);
                continue;
            }
            let (w0, w1) = (ny_min * rw, (ny_max + 1) * rw);
            let active_plane = &plane_buf[w0..w1];
            for nz in z0 as usize..=z1 as usize {
                let dst = &mut cache.inflated_row_bits[nz * pwp + w0..nz * pwp + w1];
                for (d, &s) in dst.iter_mut().zip(active_plane.iter()) {
                    *d |= s;
                }
            }
            (prev_y0, prev_y1) = (ny_min, ny_max + 1);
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
        let pz = self.div_plane.div(p);
        let rem = p - pz * self.plane_xy;
        let py = self.div_sx.div(rem);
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
        let pz = self.div_plane.div(p);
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
