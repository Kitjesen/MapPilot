//! Separable 3D circular obstacle inflation, packed bitmap export, overlays, and terrain export.

use lingtu_nav_geom::body::{LtNavAabb, LtNavVec3, NavTerrain};

use super::*;

impl LocalObstacleMap {
    // 64-bit word-parallel bitwise separable 3D circular inflation directly into logical
    // `inflated_bits`:
    //   1. Dirty-Z tracking only re-dilates 2D XY on Z slices whose `occupied_bits` changed.
    //   2. Van Herk / Gil-Werman prefix-suffix 1D Z-dilation computes arbitrary vertical
    //      window ORs in O(1) (at most 1 plane OR per output slice instead of O(dz_span)).
    pub(super) fn rebuild_inflated(&mut self) {
        self.inflation_dirty = false;
        if self.occupied_count == 0 {
            if self.inflated_count > 0 {
                self.inflated_bits.fill(0);
                self.inflated_count = 0;
                self.inf_lz_counts.fill(0);
            }
            self.inf_occ_z_nonempty.fill(false);
            self.inf_occ_z_dirty.fill(false);
            self.inf_all_dirty = false;
            return;
        }
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let row_words = sx.div_ceil(64);
        let plane_rw = sy * row_words;
        let r_max = self.inflate_xy_cells.max(0) as usize;
        let last_word_mask = if sx & 63 == 0 {
            u64::MAX
        } else {
            (1u64 << (sx & 63)) - 1
        };

        let xy_planes_len = sz * plane_rw;
        if self.inf_occ_planes.len() < xy_planes_len {
            self.inf_occ_planes.resize(xy_planes_len, 0);
            self.inf_all_dirty = true;
        }
        if self.inf_occ_z_nonempty.len() < sz {
            self.inf_occ_z_nonempty.resize(sz, false);
            self.inf_all_dirty = true;
        }
        if self.inf_occ_z_dirty.len() < sz {
            self.inf_occ_z_dirty.resize(sz, true);
            self.inf_all_dirty = true;
        }
        if self.inf_lz_counts.len() < sz {
            self.inf_lz_counts.resize(sz, 0);
            self.inf_all_dirty = true;
        }
        if self.inf_out_plane.len() < plane_rw {
            self.inf_out_plane.resize(plane_rw, 0);
        }
        if self.inf_z_prefix.len() < plane_rw {
            self.inf_z_prefix.resize(plane_rw, 0);
        }
        let hx_len = (r_max + 1) * row_words;
        if self.inf_hx.len() < hx_len {
            self.inf_hx.resize(hx_len, 0);
        }

        let all_dirty = self.inf_all_dirty;
        let mut dirty_oz_min = usize::MAX;
        let mut dirty_oz_max = 0usize;
        let mut dirty_oz = Vec::with_capacity(sz);
        for oz in 0..sz {
            if !all_dirty && !self.inf_occ_z_dirty[oz] {
                continue;
            }
            self.inf_occ_z_dirty[oz] = false;
            if oz < dirty_oz_min {
                dirty_oz_min = oz;
            }
            if oz > dirty_oz_max {
                dirty_oz_max = oz;
            }
            dirty_oz.push(oz);
        }

        // Pass A: unwrap and apply exact 2D circular XY dilation ONLY for dirty Z slices
        // (parallelized over the persistent worker pool when >= 12 slices are dirty).
        let n_threads = if dirty_oz.len() >= 12 {
            let cores = std::thread::available_parallelism()
                .map(|n| n.get())
                .unwrap_or(1);
            (cores / 2).clamp(1, 8).min(dirty_oz.len() / 4).max(1)
        } else {
            1
        };
        if n_threads <= 1 {
            for &oz in &dirty_oz {
                let xy_plane = &mut self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
                self.inf_occ_z_nonempty[oz] = dilate_z_slice(
                    &self.occupied_bits,
                    &self.spans,
                    oz,
                    sx, sy, sz, plane, rx, ry, rz,
                    row_words, r_max, last_word_mask,
                    xy_plane,
                    &mut self.inf_hx,
                );
            }
        } else {
            let extra = n_threads - 1;
            let pool = self.ray_pool.get_or_insert_with(|| {
                let cores = std::thread::available_parallelism()
                    .map(|n| n.get())
                    .unwrap_or(1);
                let max_extra = (cores / 2).clamp(1, 8).saturating_sub(1).max(1);
                LocalRayPool::new(max_extra)
            });
            let active_extra = extra.min(pool.num_workers);
            let active_total = active_extra + 1;
            let chunk_size = dirty_oz.len().div_ceil(active_total);
            let taken_occ = std::mem::take(&mut self.occupied_bits);
            let taken_spans = std::mem::take(&mut self.spans);
            let batch = LocalInflateBatch {
                occupied_bits: taken_occ,
                spans: taken_spans,
                dirty_oz,
                chunk_size,
                sx, sy, sz, plane, rx, ry, rz,
                row_words, plane_rw, r_max, last_word_mask,
            };
            let (occ_back, spans_back) = pool.run_inflate(
                batch,
                active_extra,
                &mut self.inf_occ_planes,
                &mut self.inf_occ_z_nonempty,
                &mut self.inf_hx,
            );
            self.occupied_bits = occ_back;
            self.spans = spans_back;
        }
        self.inf_all_dirty = false;
        if dirty_oz_min > dirty_oz_max {
            return;
        }

        let dz_min = self.dz_min;
        let dz_max = self.dz_max;
        let lz_start = if all_dirty {
            0usize
        } else {
            (dirty_oz_min as i32 + dz_min).clamp(0, sz as i32) as usize
        };
        let lz_end_excl = if all_dirty {
            sz
        } else {
            (dirty_oz_max as i32 + dz_max + 1).clamp(0, sz as i32) as usize
        };
        if lz_start >= lz_end_excl {
            return;
        }

        if all_dirty {
            self.inflated_bits.fill(0);
            self.inf_lz_counts.fill(0);
            self.inflated_count = 0;
        }

        // Pass B: Van Herk / Gil-Werman O(1)-per-slice 1D sliding-window Z-OR using one
        // L2-hot suffix block of width W and one L1-hot running prefix plane.
        let win_w = (dz_max - dz_min + 1).max(1) as usize;
        if self.inf_z_suffix.len() < win_w * plane_rw {
            self.inf_z_suffix.resize(win_w * plane_rw, 0);
        }
        if self.inf_z_suffix_nonempty.len() < win_w {
            self.inf_z_suffix_nonempty.resize(win_w, false);
        }

        let mut loaded_suffix_block = usize::MAX;
        let mut loaded_prefix_oz = usize::MAX;
        let mut prefix_nonempty = false;

        for lz in lz_start..lz_end_excl {
            let oz_lo_i = (lz as i32 - dz_max).max(0);
            let oz_hi_i = (lz as i32 - dz_min).min(sz as i32 - 1);
            if oz_lo_i > oz_hi_i {
                if !all_dirty && self.inf_lz_counts[lz] > 0 {
                    clear_bit_range(&mut self.inflated_bits, lz * plane, plane);
                    self.inflated_count -= self.inf_lz_counts[lz] as usize;
                    self.inf_lz_counts[lz] = 0;
                }
                continue;
            }
            let oz_lo = oz_lo_i as usize;
            let oz_hi = oz_hi_i as usize;
            let b_lo = oz_lo / win_w;
            let b_hi = oz_hi / win_w;
            let lo_block_start = b_lo * win_w;
            let hi_block_start = b_hi * win_w;

            // Update L1-hot running prefix for `oz_hi` inside block `b_hi`.
            let need_prefix = b_lo != b_hi || oz_lo == lo_block_start;
            if need_prefix && loaded_prefix_oz != oz_hi {
                let prefix = &mut self.inf_z_prefix[..plane_rw];
                if oz_hi == hi_block_start {
                    if self.inf_occ_z_nonempty[oz_hi] {
                        let src = &self.inf_occ_planes[oz_hi * plane_rw..(oz_hi + 1) * plane_rw];
                        prefix.copy_from_slice(src);
                        prefix_nonempty = true;
                    } else {
                        prefix_nonempty = false;
                    }
                } else if loaded_prefix_oz != usize::MAX
                    && loaded_prefix_oz + 1 == oz_hi
                    && loaded_prefix_oz >= hi_block_start
                {
                    if self.inf_occ_z_nonempty[oz_hi] {
                        let src = &self.inf_occ_planes[oz_hi * plane_rw..(oz_hi + 1) * plane_rw];
                        if !prefix_nonempty {
                            prefix.copy_from_slice(src);
                            prefix_nonempty = true;
                        } else {
                            for w in 0..plane_rw {
                                prefix[w] |= src[w];
                            }
                        }
                    }
                } else {
                    prefix_nonempty = false;
                    for oz in hi_block_start..=oz_hi {
                        if self.inf_occ_z_nonempty[oz] {
                            let src = &self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
                            if !prefix_nonempty {
                                prefix.copy_from_slice(src);
                                prefix_nonempty = true;
                            } else {
                                for w in 0..plane_rw {
                                    prefix[w] |= src[w];
                                }
                            }
                        }
                    }
                }
                loaded_prefix_oz = oz_hi;
            }

            // Build L2-hot suffix block for `b_lo` once per block transition.
            let need_suffix = b_lo != b_hi || oz_lo != lo_block_start;
            if need_suffix && loaded_suffix_block != b_lo {
                let lo_block_end = (lo_block_start + win_w - 1).min(sz - 1);
                let blk_len = lo_block_end - lo_block_start + 1;
                let mut acc_nonempty = false;
                for k in (0..blk_len).rev() {
                    let oz = lo_block_start + k;
                    let dst_off = k * plane_rw;
                    if !acc_nonempty {
                        if self.inf_occ_z_nonempty[oz] {
                            let src = &self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
                            self.inf_z_suffix[dst_off..dst_off + plane_rw].copy_from_slice(src);
                            acc_nonempty = true;
                        }
                    } else if self.inf_occ_z_nonempty[oz] {
                        let src = &self.inf_occ_planes[oz * plane_rw..(oz + 1) * plane_rw];
                        let prev_off = (k + 1) * plane_rw;
                        for w in 0..plane_rw {
                            self.inf_z_suffix[dst_off + w] =
                                self.inf_z_suffix[prev_off + w] | src[w];
                        }
                    } else {
                        let prev_off = (k + 1) * plane_rw;
                        self.inf_z_suffix
                            .copy_within(prev_off..prev_off + plane_rw, dst_off);
                    }
                    self.inf_z_suffix_nonempty[k] = acc_nonempty;
                }
                loaded_suffix_block = b_lo;
            }

            let suf_k = oz_lo - lo_block_start;
            let use_suf = need_suffix && self.inf_z_suffix_nonempty[suf_k];
            let use_pre = need_prefix && prefix_nonempty;

            if !use_suf && !use_pre {
                if !all_dirty && self.inf_lz_counts[lz] > 0 {
                    clear_bit_range(&mut self.inflated_bits, lz * plane, plane);
                    self.inflated_count -= self.inf_lz_counts[lz] as usize;
                    self.inf_lz_counts[lz] = 0;
                }
                continue;
            }

            let out_slice: &[u64] = if use_suf && use_pre {
                let suf = &self.inf_z_suffix[suf_k * plane_rw..(suf_k + 1) * plane_rw];
                let pre = &self.inf_z_prefix[..plane_rw];
                let out = &mut self.inf_out_plane[..plane_rw];
                for w in 0..plane_rw {
                    out[w] = suf[w] | pre[w];
                }
                out
            } else if use_suf {
                &self.inf_z_suffix[suf_k * plane_rw..(suf_k + 1) * plane_rw]
            } else {
                &self.inf_z_prefix[..plane_rw]
            };

            let mut slice_ones = 0usize;
            for &w in out_slice.iter() {
                slice_ones += w.count_ones() as usize;
            }
            if !all_dirty {
                self.inflated_count -= self.inf_lz_counts[lz] as usize;
            }
            self.inflated_count += slice_ones;
            self.inf_lz_counts[lz] = slice_ones as u32;

            overwrite_plane_from_rows(
                &mut self.inflated_bits,
                lz * plane,
                sx,
                sy,
                out_slice,
                row_words,
                all_dirty,
            );
        }
    }

    // Overwrites every byte in out[..self.bitmap_bytes] (zeroing unused tail bits when
    // total_cells % 8 != 0) so callers can pass uninitialized or recycled buffers safely.
    pub(super) fn pack_bitset(&self, bits: &[u64], out: &mut [u8]) {
        let out = &mut out[..self.bitmap_bytes];
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let plane = self.plane_xy;

        if sx & 7 == 0 {
            let row_bytes = sx >> 3;
            let plane_bytes = plane >> 3;
            if rx == 0 {
                if ry == 0 {
                    let first_bytes = (sz - rz) * plane_bytes;
                    copy_bytes_from_u64(bits, rz * plane_bytes, &mut out[..first_bytes]);
                    if rz > 0 {
                        copy_bytes_from_u64(bits, 0, &mut out[first_bytes..]);
                    }
                } else {
                    let first_y_bytes = (sy - ry) * row_bytes;
                    let second_y_bytes = ry * row_bytes;
                    for lz in 0..sz {
                        let p_plane_byte = wrap_add(rz, lz, sz) * plane_bytes;
                        let l_plane_byte = lz * plane_bytes;
                        copy_bytes_from_u64(
                            bits,
                            p_plane_byte + second_y_bytes,
                            &mut out[l_plane_byte..l_plane_byte + first_y_bytes],
                        );
                        copy_bytes_from_u64(
                            bits,
                            p_plane_byte,
                            &mut out[l_plane_byte + first_y_bytes..l_plane_byte + plane_bytes],
                        );
                    }
                }
                return;
            }
            if rx & 7 == 0 {
                let rx_bytes = rx >> 3;
                let first_bytes = row_bytes - rx_bytes;
                let y_split = sy - ry;
                for lz in 0..sz {
                    let p_plane_byte = wrap_add(rz, lz, sz) * plane_bytes;
                    let l_plane_byte = lz * plane_bytes;
                    for ly in 0..y_split {
                        let p_row_byte = p_plane_byte + (ry + ly) * row_bytes;
                        let l_row_byte = l_plane_byte + ly * row_bytes;
                        copy_bytes_from_u64(
                            bits,
                            p_row_byte + rx_bytes,
                            &mut out[l_row_byte..l_row_byte + first_bytes],
                        );
                        copy_bytes_from_u64(
                            bits,
                            p_row_byte,
                            &mut out[l_row_byte + first_bytes..l_row_byte + row_bytes],
                        );
                    }
                    for py in 0..ry {
                        let p_row_byte = p_plane_byte + py * row_bytes;
                        let l_row_byte = l_plane_byte + (y_split + py) * row_bytes;
                        copy_bytes_from_u64(
                            bits,
                            p_row_byte + rx_bytes,
                            &mut out[l_row_byte..l_row_byte + first_bytes],
                        );
                        copy_bytes_from_u64(
                            bits,
                            p_row_byte,
                            &mut out[l_row_byte + first_bytes..l_row_byte + row_bytes],
                        );
                    }
                }
                return;
            }
            let first_x = sx - rx;
            for lz in 0..sz {
                let p_plane = wrap_add(rz, lz, sz) * plane;
                let l_plane_byte = lz * plane_bytes;
                for ly in 0..sy {
                    let p_row = p_plane + wrap_add(ry, ly, sy) * sx;
                    let l_row_byte = l_plane_byte + ly * row_bytes;
                    let out_row = &mut out[l_row_byte..l_row_byte + row_bytes];
                    let mut b = 0usize;
                    let mut byte_off = 0usize;
                    while b < sx {
                        let chunk_bits = (sx - b).min(64);
                        let val = if b + chunk_bits <= first_x {
                            read_u64_at_bit(bits, p_row + rx + b)
                        } else if b >= first_x {
                            read_u64_at_bit(bits, p_row + (b - first_x))
                        } else {
                            let n1 = first_x - b;
                            let mask1 = (1u64 << n1) - 1;
                            (read_u64_at_bit(bits, p_row + rx + b) & mask1)
                                | (read_u64_at_bit(bits, p_row) << n1)
                        };
                        if chunk_bits == 64 {
                            out_row[byte_off..byte_off + 8].copy_from_slice(&val.to_le_bytes());
                        } else {
                            let bytes = val.to_le_bytes();
                            out_row[byte_off..row_bytes]
                                .copy_from_slice(&bytes[..row_bytes - byte_off]);
                        }
                        b += 64;
                        byte_off += 8;
                    }
                }
            }
            return;
        }

        // General non-byte-aligned sx fallback (also zeroes unused tail bits).
        out.fill(0);
        let first_x = sx - rx;
        for lz in 0..sz {
            let pz = wrap_add(rz, lz, sz);
            let p_plane = pz * plane;
            let l_plane = lz * plane;
            for ly in 0..sy {
                let py = wrap_add(ry, ly, sy);
                let p_row = p_plane + py * sx;
                let l_row = l_plane + ly * sx;
                copy_bit_span(bits, p_row + rx, out, l_row, first_x);
                if rx > 0 {
                    copy_bit_span(bits, p_row, out, l_row + first_x, rx);
                }
            }
        }
    }

    pub fn pack_inflated(&self, out: &mut [u8]) {
        assert!(out.len() >= self.bitmap_bytes);
        copy_bytes_from_u64(&self.inflated_bits, 0, &mut out[..self.bitmap_bytes]);
    }

    pub fn pack_measured(&self, out: &mut [u8]) {
        self.pack_bitset(&self.occupied_bits, out);
    }

    pub fn pack_known_free(&self, out: &mut [u8]) {
        self.pack_bitset(&self.known_free_bits, out);
    }

    /// Overlay extra 3D points (e.g. near-field depth supplement) onto freshly packed
    /// `inflated_out` and `measured_out` bitmaps without mutating internal log-odds or
    /// known-free state. Uses the exact same XY `spans` and `[dz_min, dz_max]` inflation
    /// geometry as `rebuild_inflated`. Returns newly marked measured cell count.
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
        if self.hit_bounds.is_empty() {
            return None;
        }
        let mut samples = Vec::with_capacity(self.hit_bounds.len());
        for (&phys, cell) in &self.hit_bounds {
            if !test_bit(&self.occupied_bits, phys as usize) {
                continue;
            }
            let b = &cell.bounds;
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
        if samples.is_empty() {
            return None;
        }
        NavTerrain::from_owned_hit_bounds(samples, self.cfg.resolution_m)
    }

    pub fn is_inflated_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| test_bit(&self.inflated_bits, (lz * self.sy + ly) * self.sx + lx))
            .unwrap_or(false)
    }

    pub fn is_measured_at(&self, x: f64, y: f64, z: f64) -> bool {
        self.world_to_logical(x, y, z)
            .map(|(lx, ly, lz)| test_bit(&self.occupied_bits, self.phys_index(lx, ly, lz)))
            .unwrap_or(false)
    }
}
