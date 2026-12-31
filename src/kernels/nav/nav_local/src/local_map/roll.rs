//! Ring-buffer rolling, slice eviction, and lazy measured/inflated cache flushing.

use super::*;

impl LocalObstacleMap {
    #[inline]
    pub(super) fn mark_render_dirty(&mut self) {
        let cache = self.render_cache.get_mut().unwrap_or_else(|e| e.into_inner());
        if self.all_slices_dirty {
            cache.meas_all_dirty = true;
            cache.inf_all_dirty = true;
            cache.meas_z_dirty.fill(0);
            cache.inf_src_z_dirty.fill(0);
            self.all_slices_dirty = false;
            self.occ_z_dirty.fill(0);
        } else {
            for wi in 0..self.occ_z_dirty.len() {
                let w = self.occ_z_dirty[wi];
                if w != 0 {
                    cache.meas_z_dirty[wi] |= w;
                    cache.inf_src_z_dirty[wi] |= w;
                    self.occ_z_dirty[wi] = 0;
                }
            }
        }
    }

    // Rebuild logical measured row cache ONLY for dirty Z-slices (skips 2D disk dilation).
    pub(super) fn flush_measured_locked(&self, cache: &mut RenderCache) {
        if !cache.meas_all_dirty && cache.meas_z_dirty.iter().all(|&w| w == 0) {
            return;
        }
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let plane = self.plane_xy;
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let pwp = self.plane_words_padded;
        let pack_cached = self.pack_cached;
        let slice_bytes = plane >> 3;
        let full_rebuild = cache.meas_all_dirty;
        let meas_pack_unit = if pack_cached { slice_bytes } else { 0 };
        let occ_bits = &self.occupied_bits;
        let z_occ = &self.z_occ_counts;

        let refresh_slice = |pz: usize, dst: &mut [u64], packed: &mut [u8], nonempty: &mut bool| {
            if z_occ[pz] == 0 {
                if *nonempty {
                    dst.fill(0);
                    if pack_cached {
                        packed.fill(0);
                    }
                    *nonempty = false;
                }
            } else {
                unpack_phys_slice_to_rows(
                    occ_bits, pz * plane, sx, sy, rx, ry, row_words, tail_mask, dst,
                );
                if pack_cached {
                    pack_rows_slice_to_bytes(dst, sx, sy, row_words, packed);
                }
                *nonempty = true;
            }
        };

        let dirty_meas_cnt: usize = if full_rebuild {
            sz
        } else {
            cache.meas_z_dirty.iter().map(|w| w.count_ones() as usize).sum()
        };

        if dirty_meas_cnt >= 6 && worker_pool::worker_threads() > 1 {
            let (lz0, lz1) = if full_rebuild {
                (0, sz)
            } else {
                active_bit_span(&cache.meas_z_dirty, sz).unwrap_or((0, 0))
            };
            let meas_z_dirty = &cache.meas_z_dirty;
            let pack_slice = if pack_cached {
                &mut cache.measured_packed[lz0 * slice_bytes..lz1 * slice_bytes]
            } else {
                &mut []
            };
            worker_pool::parallel_for_chunks_mut3(
                lz1 - lz0,
                &mut cache.measured_row_bits[lz0 * pwp..lz1 * pwp],
                pwp,
                pack_slice,
                meas_pack_unit,
                &mut cache.measured_slice_nonempty[lz0..lz1],
                1,
                1,
                |rel_start, rel_end, meas_rows_sub, meas_pack_sub, nonempty_sub| {
                    for off in 0..(rel_end - rel_start) {
                        let lz = lz0 + rel_start + off;
                        if !full_rebuild && !test_bit(meas_z_dirty, lz) {
                            continue;
                        }
                        let packed = if pack_cached {
                            &mut meas_pack_sub[off * slice_bytes..(off + 1) * slice_bytes]
                        } else {
                            &mut []
                        };
                        refresh_slice(
                            wrap_add(rz, lz, sz),
                            &mut meas_rows_sub[off * pwp..(off + 1) * pwp],
                            packed,
                            &mut nonempty_sub[off],
                        );
                    }
                },
            );
        } else {
            for lz in 0..sz {
                if !full_rebuild && !test_bit(&cache.meas_z_dirty, lz) {
                    continue;
                }
                let packed = if pack_cached {
                    &mut cache.measured_packed[lz * slice_bytes..(lz + 1) * slice_bytes]
                } else {
                    &mut []
                };
                refresh_slice(
                    wrap_add(rz, lz, sz),
                    &mut cache.measured_row_bits[lz * pwp..(lz + 1) * pwp],
                    packed,
                    &mut cache.measured_slice_nonempty[lz],
                );
            }
        }
        cache.meas_all_dirty = false;
        cache.meas_z_dirty.fill(0);
    }

    // Rebuild logical inflated caches ONLY for dirty Z-slices via SWAR 2D dilation.
    pub(super) fn flush_inflation_locked(&self, cache: &mut RenderCache) {
        self.flush_measured_locked(cache);
        if cache.inflated_row_bits.is_empty() {
            cache
                .inflated_row_bits
                .resize(self.sz * self.plane_words_padded, 0);
            if self.pack_cached {
                cache.inflated_packed.resize(self.bitmap_bytes, 0);
            }
            cache.inf_all_dirty = true;
        }
        if !cache.inf_all_dirty && cache.inf_src_z_dirty.iter().all(|&w| w == 0) {
            return;
        }
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let plane = self.plane_xy;
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let pwp = self.plane_words_padded;
        let pack_cached = self.pack_cached;
        let slice_bytes = plane >> 3;
        let full_rebuild = cache.inf_all_dirty;
        let meas_pack_unit = if pack_cached { slice_bytes } else { 0 };
        let (dz_min, dz_max) = (self.dz_min, self.dz_max);

        if !full_rebuild {
            cache.inf_z_dirty.fill(0);
            for wi in 0..cache.inf_src_z_dirty.len() {
                let mut w = cache.inf_src_z_dirty[wi];
                while w != 0 {
                    let lz = (wi << 6) + w.trailing_zeros() as usize;
                    w &= w - 1;
                    let nz0 = (lz as i32 + dz_min).max(0);
                    let nz1 = (lz as i32 + dz_max).min(sz as i32 - 1);
                    if nz0 <= nz1 {
                        for nz in nz0 as usize..=nz1 as usize {
                            set_bit(&mut cache.inf_z_dirty, nz);
                        }
                    }
                }
            }
        }
        cache.inf_all_dirty = false;
        cache.inf_src_z_dirty.fill(0);

        let dirty_inf_cnt: usize = if full_rebuild {
            sz
        } else {
            cache.inf_z_dirty.iter().map(|w| w.count_ones() as usize).sum()
        };
        let meas_rows = &cache.measured_row_bits;
        let meas_nonempty = &cache.measured_slice_nonempty;
        let dilate_plan = &self.dilate_plan;
        let span_slots = &self.span_slots;
        let dilate_slots = self.dilate_slots;

        let inflate_slice = |nz: usize,
                             dst_slice: &mut [u64],
                             packed: &mut [u8],
                             z_cnt: &mut u32,
                             tmp_plane: &mut Vec<u64>,
                             scratch: &mut Vec<u64>| {
            let lo_i = (nz as i32 - dz_max).max(0);
            let hi_i = (nz as i32 - dz_min).min(sz as i32 - 1);
            let (mut active_cnt, mut first_lz) = (0usize, 0usize);
            if lo_i <= hi_i {
                for lz in lo_i as usize..=hi_i as usize {
                    if meas_nonempty[lz] {
                        if active_cnt == 0 {
                            first_lz = lz;
                        }
                        active_cnt += 1;
                    }
                }
            }
            if active_cnt == 0 {
                if *z_cnt > 0 {
                    *z_cnt = 0;
                    dst_slice.fill(0);
                    if pack_cached {
                        packed.fill(0);
                    }
                }
                return;
            }
            let src_2d: &[u64] = if active_cnt == 1 {
                &meas_rows[first_lz * pwp..(first_lz + 1) * pwp]
            } else {
                if tmp_plane.len() != pwp {
                    tmp_plane.resize(pwp, 0);
                }
                tmp_plane.copy_from_slice(&meas_rows[first_lz * pwp..(first_lz + 1) * pwp]);
                for lz in (first_lz + 1)..=(hi_i as usize) {
                    if !meas_nonempty[lz] {
                        continue;
                    }
                    let slice = &meas_rows[lz * pwp..(lz + 1) * pwp];
                    for (dst, &s) in tmp_plane.iter_mut().zip(slice.iter()) {
                        *dst |= s;
                    }
                }
                tmp_plane
            };
            let new_cnt = dilate_plane_2d(
                src_2d, dst_slice, sy, row_words, tail_mask, dilate_plan, span_slots, dilate_slots,
                scratch,
            );
            *z_cnt = new_cnt as u32;
            if pack_cached {
                pack_rows_slice_to_bytes(dst_slice, sx, sy, row_words, packed);
            }
        };

        if dirty_inf_cnt >= 6 && worker_pool::worker_threads() > 1 {
            let (nz0, nz1) = if full_rebuild {
                (0, sz)
            } else {
                active_bit_span(&cache.inf_z_dirty, sz).unwrap_or((0, 0))
            };
            let inf_z_dirty = &cache.inf_z_dirty;
            let pack_slice = if pack_cached {
                &mut cache.inflated_packed[nz0 * slice_bytes..nz1 * slice_bytes]
            } else {
                &mut []
            };
            worker_pool::parallel_for_chunks_mut3(
                nz1 - nz0,
                &mut cache.inflated_row_bits[nz0 * pwp..nz1 * pwp],
                pwp,
                pack_slice,
                meas_pack_unit,
                &mut cache.z_inf_counts[nz0..nz1],
                1,
                1,
                |rel_start, rel_end, inf_rows_sub, inf_pack_sub, counts_sub| {
                    let mut tmp_plane = Vec::new();
                    let mut scratch = Vec::new();
                    for off in 0..(rel_end - rel_start) {
                        let nz = nz0 + rel_start + off;
                        if !full_rebuild && !test_bit(inf_z_dirty, nz) {
                            continue;
                        }
                        let packed = if pack_cached {
                            &mut inf_pack_sub[off * slice_bytes..(off + 1) * slice_bytes]
                        } else {
                            &mut []
                        };
                        inflate_slice(
                            nz,
                            &mut inf_rows_sub[off * pwp..(off + 1) * pwp],
                            packed,
                            &mut counts_sub[off],
                            &mut tmp_plane,
                            &mut scratch,
                        );
                    }
                },
            );
            cache.inflated_count = cache.z_inf_counts.iter().map(|&c| c as usize).sum();
            return;
        }

        for nz in 0..sz {
            if !full_rebuild && !test_bit(&cache.inf_z_dirty, nz) {
                continue;
            }
            let prev = cache.z_inf_counts[nz] as usize;
            let packed = if pack_cached {
                &mut cache.inflated_packed[nz * slice_bytes..(nz + 1) * slice_bytes]
            } else {
                &mut []
            };
            inflate_slice(
                nz,
                &mut cache.inflated_row_bits[nz * pwp..(nz + 1) * pwp],
                packed,
                &mut cache.z_inf_counts[nz],
                &mut cache.tmp_z_plane,
                &mut cache.dilate_scratch,
            );
            cache.inflated_count = cache.inflated_count - prev + cache.z_inf_counts[nz] as usize;
        }
    }

    #[inline(always)]
    pub(super) fn phys_to_coords(&self, p: usize) -> (usize, usize, usize) {
        let (pz, rem) = self.div_plane.div_rem(p);
        let (py, px) = self.div_sx.div_rem(rem);
        (px, py, pz)
    }

    // A measured endpoint blocks immediately even when prior free-space log-odds
    // dominate; only a subsequent ray passing through the cell resolves it.
    #[inline(always)]
    pub(super) fn apply_hit_phys_deferred(&mut self, p: usize, lz: usize) {
        let cur = self.log_odds[p];
        let cap = if test_bit(&self.ever_free_bits, p) {
            L_EVER_FREE_MAX
        } else {
            L_MAX
        };
        // Saturated L_MAX cells are guaranteed occupied, non-free, and non-saturated-free.
        if cur == L_MAX {
            return;
        }
        if cur == L_MIN {
            clear_bit(&mut self.saturated_free_bits, p);
        }
        let next = cur.saturating_add(L_HIT).min(cap);
        self.log_odds[p] = next;
        if !test_bit(&self.occupied_bits, p) {
            set_bit(&mut self.occupied_bits, p);
            self.occupied_count += 1;
            let pz = wrap_add(self.ring[2], lz, self.sz);
            self.z_occ_counts[pz] += 1;
            set_bit(&mut self.occ_z_dirty, lz);
        }
        if test_bit(&self.ray_free_bits, p) {
            clear_bit(&mut self.ray_free_bits, p);
        }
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
        let (pz, _) = self.div_plane.div_rem(p);
        if test_bit(&self.occupied_bits, p) {
            clear_bit(&mut self.occupied_bits, p);
            self.occupied_count -= 1;
            self.z_occ_counts[pz] -= 1;
            self.hit_bounds.remove(p as u32);
            let lz = unwrap_sub(pz, self.ring[2], self.sz);
            set_bit(&mut self.occ_z_dirty, lz);
        }
        if !test_bit(&self.ray_free_bits, p) {
            set_bit(&mut self.ray_free_bits, p);
            self.z_has_rf[pz] = true;
        }
    }

    pub(super) fn decay_drop_free_bits(&mut self) -> bool {
        let sz = self.sz;
        let plane = self.plane_xy;
        let n_words = self.ray_seen_words;
        let mut removed = 0usize;
        if (plane & 63) == 0 {
            let slice_words = plane >> 6;
            for pz in 0..sz {
                if !self.z_has_kf[pz] {
                    continue;
                }
                let wi0 = pz * slice_words;
                let wi1 = wi0 + slice_words;
                let mut any_left = false;
                for wi in wi0..wi1 {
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
                    if next_active != 0 {
                        any_left = true;
                    }
                }
                if !any_left {
                    self.z_has_kf[pz] = false;
                }
            }
        } else {
            for wi in 0..n_words {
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
            if self.known_free_count == removed {
                self.z_has_kf.fill(false);
            }
        }
        self.known_free_count -= removed;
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
        let sz = self.sz;
        let plane = self.plane_xy;
        let slice_words = plane >> 6;
        let z_occ_counts = &self.z_occ_counts;
        let z_has_rf = &self.z_has_rf;
        let occ_removed = AtomicUsize::new(0);
        let z_occ_dec: [AtomicU32; 256] = std::array::from_fn(|_| AtomicU32::new(0));
        let shard_evicts: [Mutex<Vec<u32>>; HIT_BOUNDS_SHARDS] =
            std::array::from_fn(|_| Mutex::new(Vec::new()));

        worker_pool::parallel_for_chunks_mut4(
            sz,
            &mut self.log_odds[..sz * plane],
            plane,
            &mut self.occupied_bits[..sz * slice_words],
            slice_words,
            &mut self.ray_free_bits[..sz * slice_words],
            slice_words,
            &mut self.saturated_free_bits[..sz * slice_words],
            slice_words,
            2,
            |pz_start, pz_end, lo_sub, occ_sub, rf_sub, sat_sub| {
                let mut local_occ = 0usize;
                let mut local_rf = 0usize;
                let mut local_shards: [Vec<u32>; HIT_BOUNDS_SHARDS] =
                    std::array::from_fn(|_| Vec::new());
                for off in 0..(pz_end - pz_start) {
                    let pz = pz_start + off;
                    let has_occ = z_occ_counts[pz] > 0;
                    let has_rf = z_has_rf[pz];
                    if !clear_deferred_lo && !has_occ && !has_rf {
                        continue;
                    }
                    let lo_s = &mut lo_sub[off * plane..(off + 1) * plane];
                    let occ_s = &mut occ_sub[off * slice_words..(off + 1) * slice_words];
                    let rf_s = &mut rf_sub[off * slice_words..(off + 1) * slice_words];
                    let sat_s = &mut sat_sub[off * slice_words..(off + 1) * slice_words];
                    let mut slice_occ_dec = 0u32;
                    evict_slice(
                        lo_s,
                        occ_s,
                        rf_s,
                        sat_s,
                        pz * plane,
                        has_occ,
                        has_rf,
                        &mut local_shards,
                        &mut slice_occ_dec,
                        &mut local_rf,
                    );
                    if slice_occ_dec > 0 {
                        z_occ_dec[pz].store(slice_occ_dec, Ordering::Relaxed);
                        local_occ += slice_occ_dec as usize;
                    }
                }
                if local_occ > 0 {
                    occ_removed.fetch_add(local_occ, Ordering::Relaxed);
                    for sh in 0..HIT_BOUNDS_SHARDS {
                        if !local_shards[sh].is_empty() {
                            shard_evicts[sh]
                                .lock()
                                .unwrap_or_else(|e| e.into_inner())
                                .extend_from_slice(&local_shards[sh]);
                        }
                    }
                }
            },
        );

        let total_occ = occ_removed.load(Ordering::Relaxed);
        self.occupied_count -= total_occ;
        if total_occ > 0 {
            for pz in 0..sz {
                let d = z_occ_dec[pz].load(Ordering::Relaxed);
                if d != 0 {
                    self.z_occ_counts[pz] -= d;
                }
            }
            let evicts: [Vec<u32>; HIT_BOUNDS_SHARDS] =
                shard_evicts.map(|m| m.into_inner().unwrap_or_else(|e| e.into_inner()));
            if total_occ >= 256 {
                worker_pool::parallel_for_lanes(&mut self.hit_bounds.shards, |sh, _, shard| {
                    for &p in &evicts[sh] {
                        shard.map.remove(p);
                    }
                });
            } else {
                for (sh, shard) in self.hit_bounds.shards.iter_mut().enumerate() {
                    for &p in &evicts[sh] {
                        shard.map.remove(p);
                    }
                }
            }
        }
    }

    pub(super) fn roll_axis_x(&mut self, dx: i32) {
        let count = dx.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let evict_start = if dx > 0 { 0 } else { sx - count };
        let px_start = wrap_add(self.ring[0], evict_start, sx);
        let first = count.min(sx - px_start);
        let second = count - first;

        let clear_deferred_lo = self.min_hits >= 2;
        if (plane & 63) == 0
            && (16..=256).contains(&sz)
            && worker_pool::worker_threads() > 1
            && worker_pool::is_uncontended()
        {
            self.evict_slices_parallel(
                clear_deferred_lo,
                |lo_s, occ_s, rf_s, sat_s, z_base, has_occ, has_rf, shards, occ_dec, rf_dec| {
                    for py in 0..sy {
                        let row = py * sx;
                        evict_slice_range(
                            lo_s,
                            occ_s,
                            rf_s,
                            sat_s,
                            row + px_start,
                            first,
                            z_base,
                            has_occ,
                            has_rf,
                            clear_deferred_lo,
                            shards,
                            occ_dec,
                            rf_dec,
                        );
                        if second > 0 {
                            evict_slice_range(
                                lo_s, occ_s, rf_s, sat_s, row, second, z_base, has_occ, has_rf,
                                clear_deferred_lo, shards, occ_dec, rf_dec,
                            );
                        }
                    }
                },
            );
            for pz in 0..sz {
                let has_ef = self.z_has_rf[pz];
                let has_kf = self.z_has_kf[pz];
                if !has_ef && !has_kf {
                    continue;
                }
                let z_base = pz * plane;
                for py in 0..sy {
                    let row = z_base + py * sx;
                    if has_ef {
                        clear_bit_range(&mut self.ever_free_bits, row + px_start, first);
                        if second > 0 {
                            clear_bit_range(&mut self.ever_free_bits, row, second);
                        }
                    }
                    if has_kf {
                        self.known_free_count -= clear_bit_range_pair(
                            &mut self.known_free_bits,
                            &mut self.drop_fresh_bits,
                            row + px_start,
                            first,
                        );
                        if second > 0 {
                            self.known_free_count -= clear_bit_range_pair(
                                &mut self.known_free_bits,
                                &mut self.drop_fresh_bits,
                                row,
                                second,
                            );
                        }
                    }
                }
            }
        } else {
            for pz in 0..sz {
                if !clear_deferred_lo
                    && self.z_occ_counts[pz] == 0
                    && !self.z_has_rf[pz]
                    && !self.z_has_kf[pz]
                {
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
        }
        self.origin_cell[0] += dx;
        self.ring[0] = ((self.ring[0] as isize + dx as isize).rem_euclid(sx as isize)) as usize;
    }

    pub(super) fn roll_axis_y(&mut self, dy: i32) {
        let count = dy.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let ry_old = self.ring[1];
        let (evict_start, evict_end) = if dy > 0 { (0, count) } else { (sy - count, sy) };

        let clear_deferred_lo = self.min_hits >= 2;
        if (plane & 63) == 0
            && (16..=256).contains(&sz)
            && worker_pool::worker_threads() > 1
            && worker_pool::is_uncontended()
        {
            self.evict_slices_parallel(
                clear_deferred_lo,
                |lo_s, occ_s, rf_s, sat_s, z_base, has_occ, has_rf, shards, occ_dec, rf_dec| {
                    for ly in evict_start..evict_end {
                        let py = wrap_add(ry_old, ly, sy);
                        evict_slice_range(
                            lo_s,
                            occ_s,
                            rf_s,
                            sat_s,
                            py * sx,
                            sx,
                            z_base,
                            has_occ,
                            has_rf,
                            clear_deferred_lo,
                            shards,
                            occ_dec,
                            rf_dec,
                        );
                    }
                },
            );
            for pz in 0..sz {
                let has_ef = self.z_has_rf[pz];
                let has_kf = self.z_has_kf[pz];
                if !has_ef && !has_kf {
                    continue;
                }
                let z_base = pz * plane;
                for ly in evict_start..evict_end {
                    let py = wrap_add(ry_old, ly, sy);
                    if has_ef {
                        clear_bit_range(&mut self.ever_free_bits, z_base + py * sx, sx);
                    }
                    if has_kf {
                        self.known_free_count -= clear_bit_range_pair(
                            &mut self.known_free_bits,
                            &mut self.drop_fresh_bits,
                            z_base + py * sx,
                            sx,
                        );
                    }
                }
            }
        } else {
            for pz in 0..sz {
                if !clear_deferred_lo
                    && self.z_occ_counts[pz] == 0
                    && !self.z_has_rf[pz]
                    && !self.z_has_kf[pz]
                {
                    continue;
                }
                let z_base = pz * plane;
                for ly in evict_start..evict_end {
                    let py = wrap_add(ry_old, ly, sy);
                    let row = z_base + py * sx;
                    self.evict_row_range(row, sx, pz);
                }
            }
        }
        self.origin_cell[1] += dy;
        self.ring[1] = ((ry_old as isize + dy as isize).rem_euclid(sy as isize)) as usize;
    }

    pub(super) fn roll_axis_z(&mut self, dz: i32) {
        let count = dz.unsigned_abs() as usize;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rz_old = self.ring[2];
        let (evict_start, evict_end) = if dz > 0 { (0, count) } else { (sz - count, sz) };

        for lz in evict_start..evict_end {
            let pz = wrap_add(rz_old, lz, sz);
            if self.min_hits < 2
                && self.z_occ_counts[pz] == 0
                && !self.z_has_rf[pz]
                && !self.z_has_kf[pz]
            {
                continue;
            }
            let slice_start = pz * plane;
            self.evict_row_range(slice_start, plane, pz);
            self.z_occ_counts[pz] = 0;
            self.z_has_rf[pz] = false;
            self.z_has_kf[pz] = false;
        }
        self.origin_cell[2] += dz;
        self.ring[2] = ((rz_old as isize + dz as isize).rem_euclid(sz as isize)) as usize;
    }
}
