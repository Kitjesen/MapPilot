//! Bitmap and u128 Z-column packing, depth/glass overlays, ghost pruning, and terrain export.

use super::*;

impl LocalObstacleMap {
    pub fn pack_inflated(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_inflation_locked(&mut cache);
        if self.pack_cached {
            out.copy_from_slice(&cache.inflated_packed);
        } else {
            pack_all_rows_to_bytes(
                &cache.inflated_row_bits,
                self.sx,
                self.sy,
                self.sz,
                self.row_words,
                out,
            );
        }
    }

    pub fn pack_measured(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let mut cache = self.render_cache.lock().unwrap_or_else(|e| e.into_inner());
        self.flush_measured_locked(&mut cache);
        if self.pack_cached {
            out.copy_from_slice(&cache.measured_packed);
        } else {
            pack_all_rows_to_bytes(
                &cache.measured_row_bits,
                self.sx,
                self.sy,
                self.sz,
                self.row_words,
                out,
            );
        }
    }

    /// Pack `measured` (`occupied_bits`) and `known_free` (`known_free_bits`) directly into
    /// per-column `u128` Z-bitmasks (`col = ly * sx + lx`, bit `lz`), bypassing intermediate
    /// Z-major byte bitmaps, per-thread scratch heap allocations, and lazy 2D inflation.
    pub fn pack_z_cols_u128(&self, meas_cols: &mut Vec<u128>, kf_cols: &mut Vec<u128>) {
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let plane = self.plane_xy;
        if plane == 0 || sz == 0 || sz > 128 {
            meas_cols.clear();
            kf_cols.clear();
            return;
        }
        meas_cols.resize(plane, 0);
        kf_cols.resize(plane, 0);

        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let occ_bits = &self.occupied_bits;
        let kf_bits = &self.known_free_bits;
        let z_occ = &self.z_occ_counts;
        let z_kf = &self.z_has_kf;

        let mut occ_z_list = [(0usize, 0u128); 128];
        let mut occ_z_len = 0usize;
        let mut kf_z_list = [(0usize, 0u128); 128];
        let mut kf_z_len = 0usize;
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            let z_bit = 1u128 << lz;
            if z_occ[pz] > 0 {
                occ_z_list[occ_z_len] = (pz * plane, z_bit);
                occ_z_len += 1;
            }
            if z_kf[pz] {
                kf_z_list[kf_z_len] = (pz * plane, z_bit);
                kf_z_len += 1;
            }
        }
        let occ_active = &occ_z_list[..occ_z_len];
        let kf_active = &kf_z_list[..kf_z_len];

        let mut empty_b: [u8; 0] = [];
        worker_pool::parallel_for_chunks_mut3(
            sy,
            meas_cols,
            sx,
            &mut empty_b,
            0,
            kf_cols,
            sx,
            4,
            |y_start, y_end, meas_sub, _, kf_sub| {
                meas_sub.fill(0);
                kf_sub.fill(0);
                let mut row_stack = [0u64; 16];
                let mut row_heap = if row_words > 16 {
                    vec![0u64; row_words]
                } else {
                    Vec::new()
                };
                let row_buf: &mut [u64] = if row_words <= 16 {
                    &mut row_stack[..row_words]
                } else {
                    &mut row_heap
                };

                for &(p_plane, z_bit) in occ_active {
                    for off in 0..(y_end - y_start) {
                        let py = wrap_add(ry, y_start + off, sy);
                        if unpack_phys_row_words(
                            occ_bits,
                            p_plane + py * sx,
                            sx,
                            rx,
                            row_words,
                            tail_mask,
                            row_buf,
                        ) {
                            let col_row = &mut meas_sub[off * sx..(off + 1) * sx];
                            for (wk, &word) in row_buf.iter().enumerate() {
                                let mut w = word;
                                let base = wk << 6;
                                while w != 0 {
                                    let b = w.trailing_zeros() as usize;
                                    w &= w - 1;
                                    col_row[base + b] |= z_bit;
                                }
                            }
                        }
                    }
                }

                for &(p_plane, z_bit) in kf_active {
                    for off in 0..(y_end - y_start) {
                        let py = wrap_add(ry, y_start + off, sy);
                        if unpack_phys_row_words(
                            kf_bits,
                            p_plane + py * sx,
                            sx,
                            rx,
                            row_words,
                            tail_mask,
                            row_buf,
                        ) {
                            let col_row = &mut kf_sub[off * sx..(off + 1) * sx];
                            for (wk, &word) in row_buf.iter().enumerate() {
                                let mut w = word;
                                let base = wk << 6;
                                while w != 0 {
                                    let b = w.trailing_zeros() as usize;
                                    w &= w - 1;
                                    col_row[base + b] |= z_bit;
                                }
                            }
                        }
                    }
                }
            },
        );
    }

    /// Pack true 3D ray-cleared air (`ray_free_bits`) into per-column `u128` Z-bitmasks
    /// (`col = ly * sx + lx`, bit `lz`) for mid-air speckle and overhead gap filtering
    /// without altering downward cliff evidence in `known_free_bits`.
    pub fn pack_ray_free_z_cols_u128(&self, rf_cols: &mut Vec<u128>) {
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let plane = self.plane_xy;
        if plane == 0 || sz == 0 || sz > 128 {
            rf_cols.clear();
            return;
        }
        rf_cols.resize(plane, 0);

        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let rf_bits = &self.ray_free_bits;
        let z_rf = &self.z_has_rf;

        let mut rf_z_list = [(0usize, 0u128); 128];
        let mut rf_z_len = 0usize;
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            if z_rf[pz] {
                rf_z_list[rf_z_len] = (pz * plane, 1u128 << lz);
                rf_z_len += 1;
            }
        }
        if rf_z_len == 0 {
            rf_cols.fill(0);
            return;
        }
        let rf_active = &rf_z_list[..rf_z_len];

        let mut empty_a: [u8; 0] = [];
        let mut empty_b: [u8; 0] = [];
        worker_pool::parallel_for_chunks_mut3(
            sy,
            rf_cols,
            sx,
            &mut empty_a,
            0,
            &mut empty_b,
            0,
            4,
            |y_start, y_end, rf_sub, _, _| {
                rf_sub.fill(0);
                let mut row_stack = [0u64; 16];
                let mut row_heap = if row_words > 16 {
                    vec![0u64; row_words]
                } else {
                    Vec::new()
                };
                let row_buf: &mut [u64] = if row_words <= 16 {
                    &mut row_stack[..row_words]
                } else {
                    &mut row_heap
                };
                for &(p_plane, z_bit) in rf_active {
                    for off in 0..(y_end - y_start) {
                        let py = wrap_add(ry, y_start + off, sy);
                        if unpack_phys_row_words(
                            rf_bits,
                            p_plane + py * sx,
                            sx,
                            rx,
                            row_words,
                            tail_mask,
                            row_buf,
                        ) {
                            let col_row = &mut rf_sub[off * sx..(off + 1) * sx];
                            for (wk, &word) in row_buf.iter().enumerate() {
                                let mut w = word;
                                let base = wk << 6;
                                while w != 0 {
                                    let b = w.trailing_zeros() as usize;
                                    w &= w - 1;
                                    col_row[base + b] |= z_bit;
                                }
                            }
                        }
                    }
                }
            },
        );
    }

    // Overwrites every byte in out[..self.bitmap_bytes] (zeroing unused tail bits when
    // total_cells % 8 != 0) so callers can pass uninitialized or recycled buffers safely.
    pub fn pack_known_free(&self, out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let (sx, sy, sz) = (self.sx, self.sy, self.sz);
        let (rx, ry, rz) = (self.ring[0], self.ring[1], self.ring[2]);
        let plane = self.plane_xy;
        let row_words = self.row_words;
        let tail_mask = self.row_tail_mask;
        let pwp = self.plane_words_padded;
        let bits = &self.known_free_bits;
        let z_has_kf = &self.z_has_kf;

        if self.pack_cached {
            let plane_bytes = plane >> 3;
            let pack_slice = |lz: usize, rows_tmp: &mut [u64], dst: &mut [u8]| {
                let pz = wrap_add(rz, lz, sz);
                if !z_has_kf[pz] {
                    dst.fill(0);
                    return;
                }
                unpack_phys_slice_to_rows(
                    bits, pz * plane, sx, sy, rx, ry, row_words, tail_mask, rows_tmp,
                );
                pack_rows_slice_to_bytes(rows_tmp, sx, sy, row_words, dst);
            };
            if sz >= 16 && worker_pool::worker_threads() > 1 {
                worker_pool::parallel_for_chunks_mut(out, plane_bytes, 2, |lz_start, out_sub| {
                    let mut rows_tmp = vec![0u64; pwp];
                    let n_slices = out_sub.len() / plane_bytes;
                    for off in 0..n_slices {
                        let dst = &mut out_sub[off * plane_bytes..(off + 1) * plane_bytes];
                        pack_slice(lz_start + off, &mut rows_tmp, dst);
                    }
                });
            } else {
                let mut rows_tmp = vec![0u64; pwp];
                for lz in 0..sz {
                    pack_slice(
                        lz,
                        &mut rows_tmp,
                        &mut out[lz * plane_bytes..(lz + 1) * plane_bytes],
                    );
                }
            }
            return;
        }

        let mut rows_tmp = vec![0u64; pwp];
        let (mut acc, mut acc_bits, mut out_byte) = (0u64, 0u32, 0usize);
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            if !z_has_kf[pz] {
                rows_tmp.fill(0);
            } else {
                unpack_phys_slice_to_rows(
                    bits, pz * plane, sx, sy, rx, ry, row_words, tail_mask, &mut rows_tmp,
                );
            }
            push_rows_to_stream(
                &rows_tmp, sx, sy, row_words, &mut acc, &mut acc_bits, out, &mut out_byte,
            );
        }
        finish_rows_stream(acc, out, out_byte);
    }

    /// Stamp external 3D points (depth / glass overlays) directly into `measured_out`
    /// and optional per-column `u128` bitmasks in O(N_points) without 3D inflation
    /// or full-grid Z-transpose.
    pub fn overlay_points_measured(
        &self,
        points_xyz: &[[f64; 3]],
        measured_out: &mut [u8],
        mut meas_cols: Option<&mut [u128]>,
    ) -> usize {
        if !self.initialized || points_xyz.is_empty() || measured_out.len() < self.bitmap_bytes {
            return 0;
        }
        let plane = self.plane_xy;
        let has_cols = self.sz <= 128 && meas_cols.as_ref().is_some_and(|c| c.len() >= plane);
        let mut added = 0usize;
        for p in points_xyz {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                continue;
            }
            let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                continue;
            };
            let col = ly * self.sx + lx;
            let lin = lz * plane + col;
            let byte = lin >> 3;
            let mask = 1u8 << (lin & 7);
            if (measured_out[byte] & mask) == 0 {
                measured_out[byte] |= mask;
                added += 1;
            }
            if has_cols {
                if let Some(cols) = meas_cols.as_deref_mut() {
                    cols[col] |= 1u128 << lz;
                }
            }
        }
        added
    }

    /// Overlay extra 3D points (e.g. near-field depth supplement) onto freshly packed
    /// `inflated_out` and `measured_out` bitmaps without mutating internal log-odds or
    /// known-free state. Uses the exact same XY `spans` and `[dz_min, dz_max]` inflation
    /// geometry as `flush_inflation_locked`. Returns newly marked measured cell count.
    pub fn overlay_points(
        &self,
        points_xyz: &[[f64; 3]],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        if !self.initialized
            || points_xyz.is_empty()
            || inflated_out.len() < self.bitmap_bytes
            || measured_out.len() < self.bitmap_bytes
        {
            return 0;
        }
        // Batched dirty-slice SWAR 2D dilation for 4-bit-aligned rows (`sx % 4 == 0`, `(sx*sy) % 8 == 0`):
        // dilates each unique Z-slice once via 64-bit word shifts and ORs non-zero words into `inflated_out`.
        if points_xyz.len() >= 8
            && (self.sx & 3) == 0
            && (self.plane_xy & 7) == 0
            && self.row_words <= 4
            && self.dilate_slots <= 16
        {
            let mut pts: Vec<(u16, u16, u16)> = Vec::with_capacity(points_xyz.len());
            let mut added = 0usize;
            for p in points_xyz {
                if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                    continue;
                }
                let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                    continue;
                };
                let lin = (lz * self.sy + ly) * self.sx + lx;
                let byte = lin >> 3;
                let mask = 1u8 << (lin & 7);
                if (measured_out[byte] & mask) == 0 {
                    measured_out[byte] |= mask;
                    added += 1;
                }
                pts.push((lz as u16, ly as u16, lx as u16));
            }
            if pts.is_empty() {
                return added;
            }
            pts.sort_unstable_by_key(|p| p.0);

            let rw = self.row_words;
            let sx = self.sx;
            let sy = self.sy;
            let plane_bytes = self.plane_xy >> 3;
            let full_w = sx >> 6;
            let tail_bits = sx & 63;
            let rem_b_even = (tail_bits + 7) >> 3;
            let rem_b_odd = (tail_bits + 4 + 7) >> 3;
            let row_aligned_8 = (sx & 7) == 0;
            let tail_mask = self.row_tail_mask;
            let max_dy = self
                .span_slots
                .iter()
                .map(|&(dy, _)| dy.unsigned_abs() as usize)
                .max()
                .unwrap_or(0);
            let mut src_plane = vec![0u64; sy * rw];
            let mut dst_plane = vec![0u64; sy * rw];

            let mut idx = 0usize;
            while idx < pts.len() {
                let lz = pts[idx].0 as usize;
                let mut ly_min = sy;
                let mut ly_max = 0usize;
                while idx < pts.len() && pts[idx].0 as usize == lz {
                    let ly = pts[idx].1 as usize;
                    let lx = pts[idx].2 as usize;
                    src_plane[ly * rw + (lx >> 6)] |= 1u64 << (lx & 63);
                    if ly < ly_min {
                        ly_min = ly;
                    }
                    if ly > ly_max {
                        ly_max = ly;
                    }
                    idx += 1;
                }

                let z0 = (lz as i32 + self.dz_min).max(0);
                let z1 = (lz as i32 + self.dz_max).min(self.sz as i32 - 1);
                if z0 <= z1 {
                    let y_lo = ly_min.saturating_sub(max_dy);
                    let y_hi = (ly_max + max_dy).min(sy - 1);
                    dst_plane[y_lo * rw..(y_hi + 1) * rw].fill(0);
                    match rw {
                        1 => dilate_rows_fixed::<1>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        2 => dilate_rows_fixed::<2>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        3 => dilate_rows_fixed::<3>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        4 => dilate_rows_fixed::<4>(
                            &src_plane, &mut dst_plane, sy, ly_min, ly_max, tail_mask,
                            &self.dilate_plan, &self.span_slots,
                        ),
                        _ => unreachable!(),
                    }

                    for nz in z0 as usize..=z1 as usize {
                        let slice_off = nz * plane_bytes;
                        for ly in y_lo..=y_hi {
                            let r = ly * rw;
                            let bit_off = ly * sx;
                            let o = slice_off + (bit_off >> 3);
                            if row_aligned_8 || (bit_off & 7) == 0 {
                                for k in 0..full_w {
                                    let w = dst_plane[r + k];
                                    if w != 0 {
                                        let dst_b = &mut inflated_out[o + k * 8..o + k * 8 + 8];
                                        let cur = u64::from_le_bytes(dst_b.try_into().unwrap());
                                        dst_b.copy_from_slice(&(cur | w).to_le_bytes());
                                    }
                                }
                                if rem_b_even > 0 {
                                    let w = dst_plane[r + full_w];
                                    if w != 0 {
                                        let wb = w.to_le_bytes();
                                        let dst_tail =
                                            &mut inflated_out[o + full_w * 8..o + full_w * 8 + rem_b_even];
                                        for bi in 0..rem_b_even {
                                            dst_tail[bi] |= wb[bi];
                                        }
                                    }
                                }
                            } else {
                                // Half-byte aligned row (`bit_off & 7 == 4`, e.g. odd rows of sx=220):
                                // shift left by 4 bits so low nibble of byte 0 stays untouched.
                                let mut carry = 0u64;
                                for k in 0..full_w {
                                    let w = dst_plane[r + k];
                                    let shifted = carry | (w << 4);
                                    carry = w >> 60;
                                    if shifted != 0 {
                                        let dst_b = &mut inflated_out[o + k * 8..o + k * 8 + 8];
                                        let cur = u64::from_le_bytes(dst_b.try_into().unwrap());
                                        dst_b.copy_from_slice(&(cur | shifted).to_le_bytes());
                                    }
                                }
                                let tail_w = if tail_bits > 0 { dst_plane[r + full_w] } else { 0 };
                                let shifted_tail = carry | (tail_w << 4);
                                if shifted_tail != 0 {
                                    let wb = shifted_tail.to_le_bytes();
                                    let dst_tail =
                                        &mut inflated_out[o + full_w * 8..o + full_w * 8 + rem_b_odd];
                                    for bi in 0..rem_b_odd {
                                        dst_tail[bi] |= wb[bi];
                                    }
                                }
                            }
                        }
                    }
                }
                src_plane[ly_min * rw..(ly_max + 1) * rw].fill(0);
            }
            return added;
        }
        let mut added = 0usize;
        for p in points_xyz {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                continue;
            }
            let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                continue;
            };
            let lin = (lz * self.sy + ly) * self.sx + lx;
            let byte = lin >> 3;
            let mask = 1u8 << (lin & 7);
            if (measured_out[byte] & mask) == 0 {
                measured_out[byte] |= mask;
                added += 1;
            }
            let z0 = (lz as i32 + self.dz_min).max(0);
            let z1 = (lz as i32 + self.dz_max).min(self.sz as i32 - 1);
            if z0 > z1 {
                continue;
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
                let ny_u = ny as usize;
                let x0_u = x0 as usize;
                for nz in z0 as usize..=z1 as usize {
                    let start = (nz * self.sy + ny_u) * self.sx + x0_u;
                    set_byte_bit_range(inflated_out, start, row_len);
                }
            }
        }
        added
    }

    /// Build a `NavTerrain` spatial index directly from retained per-cell hit
    /// bounds without copying through C++ intermediate buffers.
    pub fn build_terrain(&self) -> Option<NavTerrain> {
        self.build_terrain_with_overlays(&[], &[])
    }

    /// Build a `NavTerrain` spatial index combining per-cell LiDAR hit bounds with
    /// conservative full-voxel boxes for any virtual overlay points (depth/glass) so
    /// distant LiDAR hits sharing a cell never weaken virtual obstacles while all other
    /// cells retain sub-voxel precision.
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
                let min_x = b[0] as f64;
                let min_y = b[1] as f64;
                let min_z = b[2] as f64;
                let max_x = b[3] as f64;
                let max_y = b[4] as f64;
                let max_z = b[5] as f64;
                if !min_x.is_finite()
                    || !min_y.is_finite()
                    || !min_z.is_finite()
                    || !max_x.is_finite()
                    || !max_y.is_finite()
                    || !max_z.is_finite()
                    || max_x < min_x
                    || max_y < min_y
                    || max_z < min_z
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
            let res = self.cfg.resolution_m;
            let half = 0.5 * res;
            for pts in [depth_points, glass_points] {
                for p in pts {
                    if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                        continue;
                    }
                    let Some((lx, ly, lz)) = self.world_to_logical(p[0], p[1], p[2]) else {
                        continue;
                    };
                    samples.push(LtNavAabb {
                        center: LtNavVec3 {
                            x: ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res,
                            y: ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res,
                            z: ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res,
                        },
                        half_size: LtNavVec3 { x: half, y: half, z: half },
                    });
                }
            }
        }
        if samples.is_empty() {
            return None;
        }
        NavTerrain::from_owned_hit_bounds(samples, self.cfg.resolution_m)
    }

    /// Clear stale above-ground speckle ghosts (e.g. dynamic actor wakes missed by
    /// sparse non-repetitive LiDAR rays) that have gone unhit for `min_age_scans`
    /// while sitting directly adjacent to at least two orthogonal known-free rays.
    /// Real obstacles in unseen blind spots have no adjacent known-free rays and remain.
    pub fn prune_ray_adjacent_ghosts(
        &mut self,
        min_age_scans: u64,
        min_z_world: f64,
        max_range_m: f64,
        sensor_origin: [f64; 3],
    ) -> usize {
        if !self.initialized
            || min_age_scans == 0
            || !min_z_world.is_finite()
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let max_r_sq = max_range_m * max_range_m;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let z_wrap = (sz - 1) * plane;
        let y_wrap = plane - sx;
        let x_wrap = sx - 1;
        let min_above_cells = ((0.14 / res).ceil() as usize).max(1);
        let below_search_cells = ((1.50 / res).ceil() as usize).max(min_above_cells);
        let mut to_clear: Vec<(usize, usize, usize, usize)> = Vec::new();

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
                let lx = unwrap_sub(px, rx, sx);
                let ly = unwrap_sub(py, ry, sy);
                let lz = unwrap_sub(pz, rz, sz);
                let cx = ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res;
                let cy = ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res;
                let dx = cx - sensor_origin[0];
                let dy = cy - sensor_origin[1];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let p_z_dn = if pz == 0 { p + z_wrap } else { p - plane };
                let p_z_up = if pz + 1 == sz { p - z_wrap } else { p + plane };
                let dn_is_occ = lz > 0 && test_bit(&self.occupied_bits, p_z_dn);
                let up_is_occ = lz + 1 < sz && test_bit(&self.occupied_bits, p_z_up);
                let dn_is_free = lz > 0 && test_bit(&self.ray_free_bits, p_z_dn);
                // Use local column surface elevation instead of a single flat `ground_z` guard:
                // downhill ghosts floating above a lower surface still prune, while flat ground
                // below `min_z_world` with no lower surface or free air underneath stays protected.
                let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                if cz < min_z_world && !dn_is_free {
                    let mut has_lower_surface = false;
                    if lz >= min_above_cells {
                        let z_lo = lz.saturating_sub(below_search_cells);
                        let z_hi = lz - min_above_cells;
                        let col_xy = py * sx + px;
                        for nz in (z_lo..=z_hi).rev() {
                            let npz = wrap_add(rz, nz, sz);
                            if self.z_occ_counts[npz] > 0
                                && test_bit(&self.occupied_bits, npz * plane + col_xy)
                            {
                                has_lower_surface = true;
                                break;
                            }
                        }
                    }
                    if !has_lower_surface {
                        continue;
                    }
                }
                // Protect real ascending/level/descending stair treads, ramps, and landings via
                // horizontal surface continuity so upper stair treads are never pruned as ghosts.
                let mut horiz_surf_nb = 0u8;
                let mut coplanar_nb = 0u8;
                let nx0 = lx.saturating_sub(1);
                let nx1 = (lx + 1).min(sx - 1);
                let ny0 = ly.saturating_sub(1);
                let ny1 = (ly + 1).min(sy - 1);
                let nz0 = lz.saturating_sub(1);
                let nz1 = (lz + 1).min(sz - 1);
                for ny in ny0..=ny1 {
                    let npy = wrap_add(ry, ny, sy) * sx;
                    for nx in nx0..=nx1 {
                        if nx == lx && ny == ly {
                            continue;
                        }
                        let col_nb = npy + wrap_add(rx, nx, sx);
                        if test_bit(&self.occupied_bits, pz * plane + col_nb) {
                            coplanar_nb += 1;
                            horiz_surf_nb += 1;
                            continue;
                        }
                        for nz in nz0..=nz1 {
                            if nz == lz {
                                continue;
                            }
                            let npz = wrap_add(rz, nz, sz);
                            if test_bit(&self.occupied_bits, npz * plane + col_nb) {
                                horiz_surf_nb += 1;
                                break;
                            }
                        }
                    }
                }
                if (horiz_surf_nb >= 2 && !dn_is_free) || (coplanar_nb >= 3 && !up_is_occ) {
                    continue;
                }
                // Protect real thin vertical poles / table legs / doorway jambs with >=2-hit
                // occupancy evidence (> L_HIT) and vertical support; do not let flat floor
                // directly underneath (`dn_is_occ` with >=2 coplanar floor neighbors and no
                // `up_is_occ`) freeze a 1-voxel floor-skirt noise pimple surrounded by free rays.
                if self.log_odds[p] > L_HIT {
                    if up_is_occ {
                        continue;
                    }
                    if dn_is_occ {
                        let pz_dn = if pz == 0 { sz - 1 } else { pz - 1 };
                        let mut dn_floor_nb = 0u8;
                        for ny in ny0..=ny1 {
                            let npy = wrap_add(ry, ny, sy) * sx;
                            for nx in nx0..=nx1 {
                                if nx == lx && ny == ly {
                                    continue;
                                }
                                if test_bit(
                                    &self.occupied_bits,
                                    pz_dn * plane + npy + wrap_add(rx, nx, sx),
                                ) {
                                    dn_floor_nb += 1;
                                }
                            }
                        }
                        if dn_floor_nb < 2 {
                            continue;
                        }
                    }
                }
                let mut free_neighbors = 0u8;
                let mut check_nb = |bit: u8, cond: bool, np: usize| {
                    if (m & bit) != 0
                        && cond
                        && test_bit(&self.ray_free_bits, np)
                        && !test_bit(&self.occupied_bits, np)
                    {
                        free_neighbors += 1;
                    }
                };
                check_nb(1, lx > 0, if px == 0 { p + x_wrap } else { p - 1 });
                check_nb(2, lx + 1 < sx, if px + 1 == sx { p - x_wrap } else { p + 1 });
                check_nb(4, ly > 0, if py == 0 { p + y_wrap } else { p - sx });
                check_nb(8, ly + 1 < sy, if py + 1 == sy { p - y_wrap } else { p + sx });
                check_nb(16, lz > 0, p_z_dn);
                check_nb(32, lz + 1 < sz, p_z_up);
                if free_neighbors >= 2 {
                    to_clear.push((lx, ly, lz, p));
                }
            }
        }

        if to_clear.is_empty() {
            return 0;
        }
        for &(_lx, _ly, lz, p) in &to_clear {
            if test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.occupied_count -= 1;
                let pz = wrap_add(self.ring[2], lz, self.sz);
                self.z_occ_counts[pz] -= 1;
                self.hit_bounds.remove(p as u32);
                set_bit(&mut self.occ_z_dirty, lz);
            }
            // Return pruned cells to unknown instead of known-free so pruning cannot cascade.
            self.log_odds[p] = 0;
        }
        self.mark_render_dirty();
        self.generation = self.generation.wrapping_add(1);
        to_clear.len()
    }

    /// Refresh the per-scan spherical min-range depth buffer used by `prune_fov_open_sky_ghosts`.
    /// Call with the unfiltered raw scan when dynamic points were stripped before `update()` so
    /// moving actors still register as foreground occluders protecting static walls behind them.
    pub fn record_fov_scan(&mut self, sensor_origin: [f64; 3], points_xyzh: &[f32]) {
        self.fov_min_range.fill(f32::INFINITY);
        self.fov_az_hits = 0;
        if !sensor_origin.iter().all(|v| v.is_finite()) {
            return;
        }
        let ox = sensor_origin[0];
        let oy = sensor_origin[1];
        let oz = sensor_origin[2];
        let min_r = self.cfg.min_range_m.max(0.15);
        let min_r_sq = min_r * min_r;
        let inv_az = 1.0 / FOV_AZ_STEP_RAD;
        let inv_el = 1.0 / FOV_EL_STEP_RAD;
        for chunk in points_xyzh.chunks_exact(4) {
            let dx = chunk[0] as f64 - ox;
            let dy = chunk[1] as f64 - oy;
            let dz = chunk[2] as f64 - oz;
            let r_xy_sq = dx * dx + dy * dy;
            let dist_sq = r_xy_sq + dz * dz;
            if !dist_sq.is_finite() || dist_sq < min_r_sq || r_xy_sq < 0.0225 {
                continue;
            }
            let r_xy = r_xy_sq.sqrt();
            let dist = dist_sq.sqrt() as f32;
            let az = dy.atan2(dx) + std::f64::consts::PI;
            let az_bin = ((az * inv_az).floor() as isize).rem_euclid(FOV_AZ_BINS as isize) as usize;
            self.fov_az_hits |= 1u128 << az_bin;
            let el = dz.atan2(r_xy);
            let el_f = (el - FOV_EL_MIN_RAD) * inv_el;
            if el_f >= 0.0 && el_f < FOV_EL_BINS as f64 {
                let idx = (el_f as usize) * FOV_AZ_BINS + az_bin;
                if dist < self.fov_min_range[idx] {
                    self.fov_min_range[idx] = dist;
                }
            }
        }
    }

    /// Decay unrefreshed above-ground voxels staring into confirmed-empty open sky within the
    /// sensor's active angular FoV (STVL/M-detector depth-map occlusion guard).
    /// - Protects unseen/blind azimuth sectors (`fov_az_hits == 0` in 3-bin band).
    /// - Protects walls/poles/occluded objects whenever any 3x3 angular neighbor has a return
    ///   at or closer than `dist + 0.35 m`.
    /// - Protects floor and continuous stair treads/ramps.
    /// - Decays toward Unknown (`0`), never fabricating `ray_free` evidence on open sky.
    pub fn prune_fov_open_sky_ghosts(
        &mut self,
        min_age_scans: u64,
        min_z_world: f64,
        max_range_m: f64,
        sensor_origin: [f64; 3],
    ) -> usize {
        if !self.initialized
            || self.fov_az_hits == 0
            || min_age_scans == 0
            || !min_z_world.is_finite()
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let max_r_sq = max_range_m * max_range_m;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let z_wrap = (sz - 1) * plane;
        let min_above_cells = ((0.16 / res).ceil() as usize).max(1);
        let below_search_cells = ((1.50 / res).ceil() as usize).max(min_above_cells);
        let inv_az = 1.0 / FOV_AZ_STEP_RAD;
        let inv_el = 1.0 / FOV_EL_STEP_RAD;
        let ever_free_min_age = min_age_scans.min(8);
        let mut to_decay: Vec<(usize, usize)> = Vec::new();

        for shard in &self.hit_bounds.shards {
            for &mv in &shard.map.meta {
                let p = hit_meta_phys(mv) as usize;
                if !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let last_scan = self.scan_epoch_base + (hit_meta_scan_off(mv) as u64);
                let age = self.scan_seq.saturating_sub(last_scan);
                let req_age = if test_bit(&self.ever_free_bits, p) {
                    ever_free_min_age
                } else {
                    min_age_scans
                };
                if age < req_age {
                    continue;
                }
                let (px, py, pz) = self.phys_to_coords(p);
                let lx = unwrap_sub(px, rx, sx);
                let ly = unwrap_sub(py, ry, sy);
                let lz = unwrap_sub(pz, rz, sz);
                let cx = ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res;
                let cy = ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res;
                let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                let dx = cx - sensor_origin[0];
                let dy = cy - sensor_origin[1];
                let dz = cz - sensor_origin[2];
                let r_xy_sq = dx * dx + dy * dy;
                let dist_sq = r_xy_sq + dz * dz;
                if dist_sq < 0.25 || dist_sq > max_r_sq || r_xy_sq < 0.09 {
                    continue;
                }
                let r_xy = r_xy_sq.sqrt();
                let el = dz.atan2(r_xy);
                let el_f = (el - FOV_EL_MIN_RAD) * inv_el;
                // Strictly interior elevation bins [1, FOV_EL_BINS - 2] ensure a complete 3x3
                // angular neighborhood and never clip at lower/upper sensor FoV limits.
                if !(el_f >= 1.0 && el_f < (FOV_EL_BINS - 1) as f64) {
                    continue;
                }
                let el_bin = el_f as usize;
                let az = dy.atan2(dx) + std::f64::consts::PI;
                let az_bin =
                    ((az * inv_az).floor() as isize).rem_euclid(FOV_AZ_BINS as isize) as usize;
                let az_prev = if az_bin == 0 { FOV_AZ_BINS - 1 } else { az_bin - 1 };
                let az_next = if az_bin + 1 == FOV_AZ_BINS { 0 } else { az_bin + 1 };
                let az_mask = (1u128 << az_prev) | (1u128 << az_bin) | (1u128 << az_next);
                if (self.fov_az_hits & az_mask) == 0 {
                    continue;
                }
                let clear_thresh = dist_sq.sqrt() as f32 + FOV_CLEAR_MARGIN_M;
                let mut occluded_or_present = false;
                'ang: for eb in (el_bin - 1)..=(el_bin + 1) {
                    let row_off = eb * FOV_AZ_BINS;
                    for ab in [az_prev, az_bin, az_next] {
                        if self.fov_min_range[row_off + ab] <= clear_thresh {
                            occluded_or_present = true;
                            break 'ang;
                        }
                    }
                }
                if occluded_or_present {
                    continue;
                }

                let p_z_dn = if pz == 0 { p + z_wrap } else { p - plane };
                let p_z_up = if pz + 1 == sz { p - z_wrap } else { p + plane };
                let up_is_occ = lz + 1 < sz && test_bit(&self.occupied_bits, p_z_up);
                let dn_is_occ = lz > 0 && test_bit(&self.occupied_bits, p_z_dn);
                let dn_is_free = lz > 0 && test_bit(&self.ray_free_bits, p_z_dn);
                if cz < min_z_world && !dn_is_free {
                    let mut has_lower_surface = false;
                    if lz >= min_above_cells {
                        let z_lo = lz.saturating_sub(below_search_cells);
                        let z_hi = lz - min_above_cells;
                        let col_xy = py * sx + px;
                        for nz in (z_lo..=z_hi).rev() {
                            let npz = wrap_add(rz, nz, sz);
                            if self.z_occ_counts[npz] > 0
                                && test_bit(&self.occupied_bits, npz * plane + col_xy)
                            {
                                has_lower_surface = true;
                                break;
                            }
                        }
                    }
                    if !has_lower_surface {
                        continue;
                    }
                }
                // Preserve flat floors, landings, and wide stair treads (coplanar horizontal
                // slabs with nothing stacked above), while allowing multi-voxel vertical
                // pedestrian/vehicle torsos in open sky to dissolve back to Unknown.
                let mut coplanar_nb = 0u8;
                let nx0 = lx.saturating_sub(1);
                let nx1 = (lx + 1).min(sx - 1);
                let ny0 = ly.saturating_sub(1);
                let ny1 = (ly + 1).min(sy - 1);
                for ny in ny0..=ny1 {
                    let npy = wrap_add(ry, ny, sy) * sx;
                    for nx in nx0..=nx1 {
                        if nx == lx && ny == ly {
                            continue;
                        }
                        let col_nb = npy + wrap_add(rx, nx, sx);
                        if test_bit(&self.occupied_bits, pz * plane + col_nb) {
                            coplanar_nb += 1;
                        }
                    }
                }
                // Preserve thin horizontal slabs (floors, landings, open stair treads:
                // coplanar >= 3 with nothing stacked above or directly below), while allowing
                // full multi-voxel vertical pedestrian/vehicle bodies in open sky to dissolve.
                if coplanar_nb >= 3 && !up_is_occ && !dn_is_occ {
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
            if next < L_OCC_EXIT && test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.occupied_count -= 1;
                let pz = wrap_add(self.ring[2], lz, self.sz);
                self.z_occ_counts[pz] -= 1;
                self.hit_bounds.remove(p as u32);
                set_bit(&mut self.occ_z_dirty, lz);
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
    /// by live LiDAR rays, for in-memory static-map ghost clearing (`mls_core`).
    /// Returns `[wx, wy, floor_z_or_nan, clear_min_z, clear_max_z]`.
    pub fn extract_observed_clear_columns(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
    ) -> Vec<[f64; 5]> {
        if !self.initialized
            || !col_res_m.is_finite()
            || col_res_m <= 0.0
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !ground_z.is_finite()
            || !body_height_m.is_finite()
            || body_height_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return Vec::new();
        }
        let res = self.cfg.resolution_m;
        let clear_min_z = ground_z + 0.22;
        let clear_max_z = ground_z + body_height_m + 0.25;
        let floor_min_z = ground_z - 0.16;
        let floor_max_z = ground_z + 0.12;

        let z_clear_lo = ((clear_min_z / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z_clear_hi =
            ((clear_max_z / res).floor() as i32 - self.origin_cell[2]).min(self.sz as i32 - 1);
        if z_clear_lo > z_clear_hi {
            return Vec::new();
        }
        let z_floor_lo = ((floor_min_z / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z_floor_hi =
            ((floor_max_z / res).floor() as i32 - self.origin_cell[2]).min(self.sz as i32 - 1);

        let min_wx = (sensor_origin[0] - max_range_m).max(self.origin_cell[0] as f64 * res);
        let max_wx =
            (sensor_origin[0] + max_range_m).min((self.origin_cell[0] + self.sx as i32) as f64 * res);
        let min_wy = (sensor_origin[1] - max_range_m).max(self.origin_cell[1] as f64 * res);
        let max_wy =
            (sensor_origin[1] + max_range_m).min((self.origin_cell[1] + self.sy as i32) as f64 * res);

        let gx0 = (min_wx / col_res_m).floor() as i32;
        let gx1 = (max_wx / col_res_m).floor() as i32;
        let gy0 = (min_wy / col_res_m).floor() as i32;
        let gy1 = (max_wy / col_res_m).floor() as i32;
        if gx0 > gx1 || gy0 > gy1 {
            return Vec::new();
        }
        let max_r_sq = max_range_m * max_range_m;

        #[inline(always)]
        fn bit_span_mask(bo: usize, take: usize) -> u64 {
            if take == 64 {
                u64::MAX
            } else {
                ((1u64 << take) - 1) << bo
            }
        }

        #[cold]
        fn span_any_set_multi(bits: &[u64], mut s: usize, mut rem: usize) -> bool {
            while rem > 0 {
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                if (bits[s >> 6] & bit_span_mask(bo, take)) != 0 {
                    return true;
                }
                s += take;
                rem -= take;
            }
            false
        }

        #[inline(always)]
        fn span_any_set(bits: &[u64], start: usize, len: usize) -> bool {
            let bo = start & 63;
            if bo + len <= 64 {
                return (bits[start >> 6] & bit_span_mask(bo, len)) != 0;
            }
            span_any_set_multi(bits, start, len)
        }

        #[cold]
        fn span_count_ones_multi(bits: &[u64], mut s: usize, mut rem: usize) -> usize {
            let mut acc = 0usize;
            while rem > 0 {
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                acc += (bits[s >> 6] & bit_span_mask(bo, take)).count_ones() as usize;
                s += take;
                rem -= take;
            }
            acc
        }

        #[inline(always)]
        fn span_count_ones(bits: &[u64], start: usize, len: usize) -> usize {
            let bo = start & 63;
            if bo + len <= 64 {
                return (bits[start >> 6] & bit_span_mask(bo, len)).count_ones() as usize;
            }
            span_count_ones_multi(bits, start, len)
        }

        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let n_gx = (gx1 - gx0 + 1) as usize;
        let n_gy = (gy1 - gy0 + 1) as usize;

        #[derive(Clone, Copy)]
        struct XSpan {
            wx: f64,
            px_start: usize,
            x_first: usize,
            x_second: usize,
        }
        #[inline(always)]
        fn xspan_any(bits: &[u64], py_row: usize, xs: XSpan) -> bool {
            span_any_set(bits, py_row + xs.px_start, xs.x_first)
                || (xs.x_second > 0 && span_any_set(bits, py_row, xs.x_second))
        }
        #[inline(always)]
        fn xspan_count(bits: &[u64], py_row: usize, xs: XSpan) -> usize {
            let mut c = span_count_ones(bits, py_row + xs.px_start, xs.x_first);
            if xs.x_second > 0 {
                c += span_count_ones(bits, py_row, xs.x_second);
            }
            c
        }

        let mut x_spans = Vec::with_capacity(n_gx);
        for gx in gx0..=gx1 {
            let wx = (gx as f64 + 0.5) * col_res_m;
            let mut lx0 =
                (((gx as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[0]).max(0);
            let mut lx1 = ((((gx + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[0])
                .min(sx as i32 - 1);
            if lx0 > lx1 {
                let lc = (wx / res).floor() as i32 - self.origin_cell[0];
                if (0..sx as i32).contains(&lc) {
                    lx0 = lc;
                    lx1 = lc;
                }
            }
            if lx0 > lx1 {
                x_spans.push(XSpan { wx, px_start: 0, x_first: 0, x_second: 0 });
            } else {
                let nx = (lx1 - lx0 + 1) as usize;
                let px_start = wrap_add(rx, lx0 as usize, sx);
                let x_first = nx.min(sx - px_start);
                x_spans.push(XSpan { wx, px_start, x_first, x_second: nx - x_first });
            }
        }

        #[derive(Clone, Copy)]
        struct YRow {
            wy: f64,
            py_start: usize,
            y_first: usize,
            y_second: usize,
            ix_lo: usize,
            ix_hi: usize,
        }
        #[inline(always)]
        fn for_each_yrow(yr: YRow, pz_base: usize, sx: usize, mut f: impl FnMut(usize)) {
            let mut py_row = pz_base + yr.py_start * sx;
            for _ in 0..yr.y_first {
                f(py_row);
                py_row += sx;
            }
            if yr.y_second > 0 {
                py_row = pz_base;
                for _ in 0..yr.y_second {
                    f(py_row);
                    py_row += sx;
                }
            }
        }

        const BLOCKED_OR_SKIP: u8 = u8::MAX;
        const MAX_MIN_FREE: u8 = 12;
        let mut free_hits = vec![BLOCKED_OR_SKIP; n_gx * n_gy];
        let mut free_z_mask = vec![0u64; n_gx * n_gy];
        let mut y_rows = Vec::with_capacity(n_gy);
        for (iy, gy) in (gy0..=gy1).enumerate() {
            let wy = (gy as f64 + 0.5) * col_res_m;
            let dy = wy - sensor_origin[1];
            let dy2 = dy * dy;
            let mut ly0 =
                (((gy as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[1]).max(0);
            let mut ly1 = ((((gy + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[1])
                .min(sy as i32 - 1);
            if ly0 > ly1 {
                let lc = (wy / res).floor() as i32 - self.origin_cell[1];
                if (0..sy as i32).contains(&lc) {
                    ly0 = lc;
                    ly1 = lc;
                }
            }
            if dy2 > max_r_sq || ly0 > ly1 {
                y_rows.push(YRow { wy, py_start: 0, y_first: 0, y_second: 0, ix_lo: 1, ix_hi: 0 });
                continue;
            }
            let ny = (ly1 - ly0 + 1) as usize;
            let py_start = wrap_add(ry, ly0 as usize, sy);
            let y_first = ny.min(sy - py_start);
            let y_second = ny - y_first;
            let mut ix_lo = n_gx;
            let mut ix_hi = 0usize;
            let row_base = iy * n_gx;
            for (ix, xs) in x_spans.iter().enumerate() {
                if xs.x_first == 0 {
                    continue;
                }
                let dx = xs.wx - sensor_origin[0];
                if dx * dx + dy2 <= max_r_sq {
                    free_hits[row_base + ix] = 0;
                    if ix < ix_lo {
                        ix_lo = ix;
                    }
                    ix_hi = ix;
                }
            }
            y_rows.push(YRow { wy, py_start, y_first, y_second, ix_lo, ix_hi });
        }

        let occ_bits = &self.occupied_bits;
        let free_bits = &self.ray_free_bits;
        let z_clear_base = z_clear_lo as usize;
        let mark_occ_plane = |bits: &[u64], pz_base: usize, hits: &mut [u8]| {
            for (iy, &yr) in y_rows.iter().enumerate() {
                if yr.ix_lo > yr.ix_hi {
                    continue;
                }
                let col_row = &mut hits[iy * n_gx..iy * n_gx + n_gx];
                for_each_yrow(yr, pz_base, sx, |py_row| {
                    for ix in yr.ix_lo..=yr.ix_hi {
                        if col_row[ix] != BLOCKED_OR_SKIP && xspan_any(bits, py_row, x_spans[ix]) {
                            col_row[ix] = BLOCKED_OR_SKIP;
                        }
                    }
                });
            }
        };
        if (plane & 63) == 0 {
            let plane_words = plane >> 6;
            let mut occ_2d = vec![0u64; plane_words];
            for lz in z_clear_base..=z_clear_hi as usize {
                let src_w = (wrap_add(rz, lz, sz) * plane) >> 6;
                for w in 0..plane_words {
                    occ_2d[w] |= occ_bits[src_w + w];
                }
            }
            mark_occ_plane(&occ_2d, 0, &mut free_hits);
        } else {
            for lz in z_clear_base..=z_clear_hi as usize {
                mark_occ_plane(occ_bits, wrap_add(rz, lz, sz) * plane, &mut free_hits);
            }
        }

        let mut active_ix_flat: Vec<u16> = Vec::with_capacity(n_gx * n_gy);
        let mut row_active_span: Vec<(usize, usize)> = Vec::with_capacity(n_gy);
        for (iy, yr) in y_rows.iter().enumerate() {
            let start = active_ix_flat.len();
            if yr.ix_lo <= yr.ix_hi {
                let col_row = &free_hits[iy * n_gx..iy * n_gx + n_gx];
                for ix in yr.ix_lo..=yr.ix_hi {
                    if col_row[ix] != BLOCKED_OR_SKIP {
                        active_ix_flat.push(ix as u16);
                    }
                }
            }
            row_active_span.push((start, active_ix_flat.len()));
        }

        let active_z: Vec<(usize, u64)> = (z_clear_base..=z_clear_hi as usize)
            .filter_map(|lz| {
                let pz = wrap_add(rz, lz, sz);
                if !self.z_has_rf[pz] {
                    return None;
                }
                let z_rel = lz - z_clear_base;
                let z_bit = if z_rel < 64 { 1u64 << z_rel } else { 0u64 };
                Some((pz * plane, z_bit))
            })
            .collect();

        if !active_z.is_empty() {
            let sweep_row = |iy: usize, col_row: &mut [u8], mask_row: &mut [u64]| {
                let (a0, a1) = row_active_span[iy];
                if a0 == a1 {
                    return;
                }
                let yr = y_rows[iy];
                let active_cols = &active_ix_flat[a0..a1];
                for &(pz_base, z_bit) in &active_z {
                    for_each_yrow(yr, pz_base, sx, |py_row| {
                        if !span_any_set(free_bits, py_row, sx) {
                            return;
                        }
                        for &ix_u16 in active_cols {
                            let ix = ix_u16 as usize;
                            let fh = col_row[ix];
                            let xs = x_spans[ix];
                            if fh < MAX_MIN_FREE {
                                let c = xspan_count(free_bits, py_row, xs);
                                if c > 0 {
                                    col_row[ix] = fh
                                        .saturating_add(c.min(MAX_MIN_FREE as usize) as u8)
                                        .min(MAX_MIN_FREE);
                                    mask_row[ix] |= z_bit;
                                }
                            } else if (mask_row[ix] & z_bit) == 0 && xspan_any(free_bits, py_row, xs)
                            {
                                mask_row[ix] |= z_bit;
                            }
                        }
                    });
                }
            };
            if n_gy >= 16 && worker_pool::worker_threads() > 1 {
                let mut empty: [u8; 0] = [];
                worker_pool::parallel_for_chunks_mut3(
                    n_gy,
                    &mut free_hits,
                    n_gx,
                    &mut empty,
                    0,
                    &mut free_z_mask,
                    n_gx,
                    2,
                    |iy_start, iy_end, fh_sub, _, fm_sub| {
                        for off in 0..(iy_end - iy_start) {
                            let iy = iy_start + off;
                            sweep_row(
                                iy,
                                &mut fh_sub[off * n_gx..(off + 1) * n_gx],
                                &mut fm_sub[off * n_gx..(off + 1) * n_gx],
                            );
                        }
                    },
                );
            } else {
                for iy in 0..n_gy {
                    sweep_row(
                        iy,
                        &mut free_hits[iy * n_gx..(iy + 1) * n_gx],
                        &mut free_z_mask[iy * n_gx..(iy + 1) * n_gx],
                    );
                }
            }
        }

        let n_z_slices = ((z_clear_hi - z_clear_lo + 1) as usize).min(64);
        let mut survivors: Vec<(usize, usize)> = Vec::new();
        for (iy, yr) in y_rows.iter().enumerate() {
            if yr.ix_lo > yr.ix_hi {
                continue;
            }
            let row_base = iy * n_gx;
            let ny = yr.y_first + yr.y_second;
            for ix in yr.ix_lo..=yr.ix_hi {
                let fh = free_hits[row_base + ix];
                if fh == BLOCKED_OR_SKIP {
                    continue;
                }
                let xs = x_spans[ix];
                let col_xy = (xs.x_first + xs.x_second) * ny;
                let col_voxels = col_xy * n_z_slices;
                // Scale threshold to actual column voxel count so 1x1 columns at 0.08 m / 0.10 m
                // are not impossible to clear under the legacy 4x4 threshold of 12.
                let min_free = (col_voxels / 3).clamp(3, MAX_MIN_FREE as usize) as u8;
                if fh >= min_free {
                    survivors.push((iy, ix));
                }
            }
        }
        if survivors.is_empty() {
            return Vec::new();
        }

        let mut floor_sum = vec![0.0_f64; survivors.len()];
        let mut floor_cnt = vec![0u32; survivors.len()];
        if z_floor_lo <= z_floor_hi {
            for lz in z_floor_lo as usize..=z_floor_hi as usize {
                let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                let pz_base = wrap_add(rz, lz, sz) * plane;
                for (si, &(iy, ix)) in survivors.iter().enumerate() {
                    let mut slice_cnt = 0usize;
                    for_each_yrow(y_rows[iy], pz_base, sx, |py_row| {
                        slice_cnt += xspan_count(occ_bits, py_row, x_spans[ix]);
                    });
                    if slice_cnt > 0 {
                        floor_sum[si] += cz * (slice_cnt as f64);
                        floor_cnt[si] += slice_cnt as u32;
                    }
                }
            }
        }

        let mut out = Vec::with_capacity(survivors.len());
        for (si, &(iy, ix)) in survivors.iter().enumerate() {
            let mask = free_z_mask[iy * n_gx + ix];
            // Report only the longest contiguous ray-observed free Z span so rays
            // passing under an overhang never clear unobserved static voxels above it.
            let (mut best_lo, mut best_len) = (0usize, 0usize);
            let mut cur_lo = 0usize;
            let mut cur_len = 0usize;
            for b in 0..n_z_slices {
                if (mask & (1u64 << b)) != 0 {
                    if cur_len == 0 {
                        cur_lo = b;
                    }
                    cur_len += 1;
                    if cur_len > best_len {
                        best_lo = cur_lo;
                        best_len = cur_len;
                    }
                } else {
                    cur_len = 0;
                }
            }
            if best_len == 0 {
                continue;
            }
            let obs_min_z =
                ((self.origin_cell[2] + z_clear_lo + best_lo as i32) as f64 * res).max(clear_min_z);
            let obs_max_z = ((self.origin_cell[2] + z_clear_lo + (best_lo + best_len) as i32)
                as f64
                * res)
                .min(clear_max_z);
            if obs_max_z <= obs_min_z {
                continue;
            }
            let xs = x_spans[ix];
            let yr = y_rows[iy];
            let col_xy = (xs.x_first + xs.x_second) * (yr.y_first + yr.y_second);
            // A flat floor inside a 1x1 XY column spans a single voxel; keep >= 2 for wider columns.
            let floor_z = if floor_cnt[si] >= if col_xy <= 1 { 1 } else { 2 } {
                floor_sum[si] / (floor_cnt[si] as f64)
            } else {
                f64::NAN
            };
            out.push([xs.wx, yr.wy, floor_z, obs_min_z, obs_max_z]);
        }
        out
    }

    /// Aggregate confirmed live obstacle voxels above `ground_z + 0.22` into
    /// coarse XY columns `[wx, wy, min_z, max_z]`, optionally restricting counts to
    /// `obstacle_bits` so stair treads/risers are not injected as global blocked AABBs.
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
        if !self.initialized
            || !col_res_m.is_finite()
            || col_res_m <= 0.0
            || !max_range_m.is_finite()
            || max_range_m <= 0.0
            || !ground_z.is_finite()
            || !body_height_m.is_finite()
            || body_height_m <= 0.0
            || !sensor_origin.iter().all(|v| v.is_finite())
        {
            return Vec::new();
        }
        let res = self.cfg.resolution_m;
        let inv_col_res = 1.0 / col_res_m;
        let max_r_sq = max_range_m * max_range_m;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let orig_x = self.origin_cell[0];
        let orig_y = self.origin_cell[1];
        let orig_z = self.origin_cell[2];
        // When `LocalSurfaceClassifier` already separated walkable ground/ramps/stairs from
        // `obstacle_bits`, widen the Z band so live obstacles on >= 10 deg ramps and stairs
        // are never dropped by a flat `ground_z + body_height` ceiling.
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

        // Precompute conservative integer logical-Z bounds to reject floor/ceiling voxels
        // before computing XY coordinates or probing occupied_bits.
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

        // Intersect query circle AABB with local map bounds so dense grid stays bounded.
        let min_x = (sensor_origin[0] - max_range_m).max((orig_x as f64) * res);
        let max_x = (sensor_origin[0] + max_range_m).min(((orig_x + sx as i32) as f64) * res);
        let min_y = (sensor_origin[1] - max_range_m).max((orig_y as f64) * res);
        let max_y = (sensor_origin[1] + max_range_m).min(((orig_y + sy as i32) as f64) * res);
        if min_x > max_x || min_y > max_y {
            return Vec::new();
        }
        let gx0 = (min_x * inv_col_res).floor() as i32 - 1;
        let gx1 = (max_x * inv_col_res).floor() as i32 + 1;
        let gy0 = (min_y * inv_col_res).floor() as i32 - 1;
        let gy1 = (max_y * inv_col_res).floor() as i32 + 1;
        let n_gx = (gx1 as i64 - gx0 as i64 + 1).max(0) as usize;
        let n_gy = (gy1 as i64 - gy0 as i64 + 1).max(0) as usize;
        if n_gx == 0 || n_gy == 0 || n_gx.saturating_mul(n_gy) > 65_536 {
            return Vec::new();
        }

        // Exclude unrefreshed transient trails from global pre-blocking while keeping
        // saturated static walls (`L_MAX`) visible behind a forward LiDAR FoV during U-trap escapes.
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
                let (pz, rem) = self.div_plane.div_rem(p);
                let lz = unwrap_sub(pz, rz, sz);
                if lz < lz_lo || lz > lz_hi {
                    continue;
                }
                let cz = ((orig_z + lz as i32) as f64 + 0.5) * res;
                if cz < surf_z_lo || cz > z_hi {
                    continue;
                }
                if !test_bit(&self.occupied_bits, p) {
                    continue;
                }
                let (py, px) = self.div_sx.div_rem(rem);
                let lx = unwrap_sub(px, rx, sx);
                let ly = unwrap_sub(py, ry, sy);
                let cx = ((orig_x + lx as i32) as f64 + 0.5) * res;
                let cy = ((orig_y + ly as i32) as f64 + 0.5) * res;
                let dx = cx - sensor_origin[0];
                let dy = cy - sensor_origin[1];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let gx = (cx * inv_col_res).floor() as i32;
                let gy = (cy * inv_col_res).floor() as i32;
                let ix = (gx - gx0) as usize;
                let iy = (gy - gy0) as usize;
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
                    if cz < entry.surf_min_z {
                        entry.surf_min_z = cz;
                    }
                    if cz > entry.surf_max_z {
                        entry.surf_max_z = cz;
                    }
                }
                if cz >= z_lo && obs_mask.is_none_or(|obs| obs_has(obs, lx, ly, lz)) {
                    entry.obs_cnt += 1;
                    if cz < entry.obs_min_z {
                        entry.obs_min_z = cz;
                    }
                    if cz > entry.obs_max_z {
                        entry.obs_max_z = cz;
                    }
                    if entry.obs_cnt >= 2 {
                        has_obs_col = true;
                    }
                }
            }
        }
        if !has_obs_col {
            return Vec::new();
        }

        // Suppress walkable ascending stair treads / ramps connected smoothly to ground_z
        // when no surface-classifier obstacle mask is supplied.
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
                let x_lo = ix.saturating_sub(1);
                let x_hi = (ix + 1).min(n_gx - 1);
                let y_lo = iy.saturating_sub(1);
                let y_hi = (iy + 1).min(n_gy - 1);
                for ny in y_lo..=y_hi {
                    let row = ny * n_gx;
                    for nx in x_lo..=x_hi {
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
                out.push([
                    ((gx as f64) + 0.5) * col_res_m,
                    ((gy as f64) + 0.5) * col_res_m,
                    c.obs_min_z,
                    c.obs_max_z,
                ]);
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
            .map(|(lx, ly, lz)| self.logical_inflated_bit(lx, ly, lz))
            .unwrap_or(false)
    }

    pub fn is_measured_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| test_bit(&self.occupied_bits, self.phys_index(lx, ly, lz)))
            .unwrap_or(false)
    }

    /// True if `(x, y, z)` or an adjacent cell at the same Z or +1 Z holds saturated
    /// static occupancy (`log_odds >= L_MAX`). Never checks `dz = -1` so ground under
    /// a low moving actor cannot falsely register as static occupancy.
    pub fn is_saturated_static_near(&self, x: f64, y: f64, z: f64) -> bool {
        if !self.initialized {
            return false;
        }
        let Some((lx, ly, lz)) = self.world_to_logical(x, y, z) else {
            return false;
        };
        let x0 = lx.saturating_sub(1);
        let x1 = (lx + 1).min(self.sx - 1);
        let y0 = ly.saturating_sub(1);
        let y1 = (ly + 1).min(self.sy - 1);
        let z1 = (lz + 1).min(self.sz - 1);
        for nz in lz..=z1 {
            let pz = wrap_add(self.ring[2], nz, self.sz);
            if self.z_occ_counts[pz] == 0 {
                continue;
            }
            let z_base = pz * self.plane_xy;
            for ny in y0..=y1 {
                let row = z_base + wrap_add(self.ring[1], ny, self.sy) * self.sx;
                for nx in x0..=x1 {
                    let p = row + wrap_add(self.ring[0], nx, self.sx);
                    if self.log_odds[p] >= L_MAX {
                        return true;
                    }
                }
            }
        }
        false
    }
}
