//! Negative-obstacle (cliff/trench/drop-off) overlay, ghost pruning, and
//! live obstacle / clear column extraction for `LocalObstacleMap`.

use super::*;

impl LocalObstacleMap {
    /// Overlay confirmed negative-obstacle barriers (pits/cliffs) onto freshly
    /// packed `inflated_out` and `measured_out` bitmaps without mutating
    /// internal log-odds or hit bounds. Unknown/occluded flat ground is never
    /// flagged because only columns with sub-ground ray evidence and zero
    /// ground support qualify.
    pub fn overlay_negative_obstacles(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
        known_free: &[u8],
    ) -> usize {
        self.overlay_negative_obstacles_with_path(
            ground_z,
            robot_xy,
            &[],
            0.0,
            inflated_out,
            measured_out,
            known_free,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn overlay_negative_obstacles_with_path(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        mapped_path: &[[f64; 3]],
        support_height_m: f64,
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
        known_free: &[u8],
    ) -> usize {
        if known_free.len() < self.bitmap_bytes {
            return 0;
        }
        self.overlay_negative_obstacles_impl(
            ground_z,
            robot_xy,
            mapped_path,
            support_height_m,
            inflated_out,
            measured_out,
            Some(known_free),
        )
    }

    /// Zero-copy variant for in-process callers: reads `self.known_free_bits`
    /// directly in the 3 m local horizon without unpacking a full 500 KB bitmap.
    #[allow(clippy::too_many_arguments)]
    pub fn overlay_negative_obstacles_with_path_internal(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        mapped_path: &[[f64; 3]],
        support_height_m: f64,
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
    ) -> usize {
        self.overlay_negative_obstacles_impl(
            ground_z,
            robot_xy,
            mapped_path,
            support_height_m,
            inflated_out,
            measured_out,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn overlay_negative_obstacles_impl(
        &mut self,
        ground_z: f64,
        robot_xy: [f64; 2],
        mapped_path: &[[f64; 3]],
        support_height_m: f64,
        inflated_out: &mut [u8],
        measured_out: &mut [u8],
        known_free: Option<&[u8]>,
    ) -> usize {
        if !self.initialized
            || !ground_z.is_finite()
            || !robot_xy[0].is_finite()
            || !robot_xy[1].is_finite()
            || inflated_out.len() < self.bitmap_bytes
            || measured_out.len() < self.bitmap_bytes
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let min_x = self.origin_cell[0] as f64 * res;
        let min_y = self.origin_cell[1] as f64 * res;
        let min_z = self.origin_cell[2] as f64 * res;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        if sz > (i16::MAX as usize) {
            return 0;
        }

        let z_idx = |z: f64| -> i32 { ((z - min_z) / res).floor() as i32 };
        let sup_z1 = z_idx(ground_z + 0.18).clamp(0, sz as i32 - 1) as usize;
        let drop_z0 = z_idx(ground_z - 2.00).clamp(0, sz as i32 - 1) as usize;
        let drop_z1 = z_idx(ground_z - 0.30).clamp(0, sz as i32 - 1) as usize;
        let bar_z = z_idx(ground_z + 0.35);
        if drop_z0 > drop_z1 || bar_z < 0 || bar_z >= sz as i32 {
            return 0;
        }

        // Restrict scan and 3x3 floor dilation to the 3.0 m braking/local horizon
        // around robot_xy (+1 cell halo for 3x3 dilation).
        const MAX_NEG_RANGE_M: f64 = 3.0;
        const MIN_NEG_RANGE_SQ: f64 = 0.30 * 0.30;
        const MAX_NEG_RANGE_SQ: f64 = MAX_NEG_RANGE_M * MAX_NEG_RANGE_M;
        let pad_r = MAX_NEG_RANGE_M + res;
        let bx0 = (((robot_xy[0] - pad_r - min_x) / res).floor() as isize)
            .clamp(0, sx as isize - 1) as usize;
        let bx1 = (((robot_xy[0] + pad_r - min_x) / res).ceil() as isize)
            .clamp(0, sx as isize - 1) as usize;
        let by0 = (((robot_xy[1] - pad_r - min_y) / res).floor() as isize)
            .clamp(0, sy as isize - 1) as usize;
        let by1 = (((robot_xy[1] + pad_r - min_y) / res).ceil() as isize)
            .clamp(0, sy as isize - 1) as usize;
        if bx0 > bx1 || by0 > by1 {
            return 0;
        }
        let bw = bx1 - bx0 + 1;
        let bh = by1 - by0 + 1;
        let bplane = bw * bh;

        if self.neg_floor_z.len() < bplane {
            self.neg_floor_z.resize(bplane, i16::MIN);
            self.neg_horiz_z.resize(bplane, i16::MIN);
            self.neg_dilated_z.resize(bplane, i16::MIN);
            self.neg_raw.resize(bplane, 0);
            self.neg_confirmed.resize(bplane, 0);
            self.neg_support.resize(bplane, 0);
            self.neg_bridge_z.resize(bplane, i16::MIN);
            self.neg_mapped_z.resize(bplane, i16::MIN);
            self.neg_mapped_dist2.resize(bplane, f32::MAX);
        }
        let floor_z = &mut self.neg_floor_z[..bplane];
        floor_z.fill(i16::MIN);

        // Pass 1: 64-bit word-skipping scan of highest measured ground-band Z per column.
        let meas_len = measured_out.len();
        for lz in drop_z0..=sup_z1 {
            let z_val = lz as i16;
            let z_off = lz * plane;
            for ly in by0..=by1 {
                let row_lin = z_off + ly * sx;
                let sub_row = (ly - by0) * bw;
                let first_bit = row_lin + bx0;
                let last_bit = row_lin + bx1;
                let first_byte = first_bit >> 3;
                let last_byte = last_bit >> 3;
                let mut byte_i = first_byte;
                while byte_i <= last_byte {
                    let rem_bytes = last_byte - byte_i + 1;
                    if rem_bytes >= 8 && byte_i + 8 <= meas_len {
                        let mut w = u64::from_le_bytes(
                            measured_out[byte_i..byte_i + 8].try_into().unwrap(),
                        );
                        if byte_i == first_byte {
                            w &= u64::MAX << (first_bit & 7);
                        }
                        if byte_i + 7 == last_byte {
                            let end_off = last_bit & 7;
                            if end_off < 7 {
                                w &= (1u64 << (56 + end_off + 1)) - 1;
                            }
                        }
                        while w != 0 {
                            let tz = w.trailing_zeros() as usize;
                            w &= w - 1;
                            let lx = (byte_i << 3) + tz - row_lin;
                            floor_z[sub_row + (lx - bx0)] = z_val;
                        }
                        byte_i += 8;
                    } else {
                        let mut b = measured_out[byte_i];
                        if b != 0 {
                            if byte_i == first_byte {
                                b &= 0xFFu8 << (first_bit & 7);
                            }
                            if byte_i == last_byte {
                                let end_off = last_bit & 7;
                                if end_off < 7 {
                                    b &= (1u8 << (end_off + 1)) - 1;
                                }
                            }
                            while b != 0 {
                                let tz = b.trailing_zeros() as usize;
                                b &= b - 1;
                                let lx = (byte_i << 3) + tz - row_lin;
                                floor_z[sub_row + (lx - bx0)] = z_val;
                            }
                        }
                        byte_i += 1;
                    }
                }
            }
        }

        // Pass 2: separable 3x3 (1-cell) max dilation so sparse LiDAR floor rings
        // on bridges/elevated decks suppress under-slab rays without hiding pits.
        let horiz_z = &mut self.neg_horiz_z[..bplane];
        for r in 0..bh {
            let row = r * bw;
            for c in 0..bw {
                let mut v = floor_z[row + c];
                if c > 0 {
                    v = v.max(floor_z[row + c - 1]);
                }
                if c + 1 < bw {
                    v = v.max(floor_z[row + c + 1]);
                }
                horiz_z[row + c] = v;
            }
        }
        let dilated_z = &mut self.neg_dilated_z[..bplane];
        for r in 0..bh {
            let row = r * bw;
            for c in 0..bw {
                let mut v = horiz_z[row + c];
                if r > 0 {
                    v = v.max(horiz_z[row - bw + c]);
                }
                if r + 1 < bh {
                    v = v.max(horiz_z[row + bw + c]);
                }
                dilated_z[row + c] = v;
            }
        }

        // Pass 2.5: Step-connected traversable support BFS (exempts steep stairs up to ~38.7 deg
        // including occluded riser shadows, while preserving barriers at side edges and cliffs).
        const MAX_STEP_CONNECT_BASE_M: f64 = 0.225;
        const MIN_RISER_DROP_M: f64 = 0.04;
        const MAX_STAIR_SLOPE: f64 = 0.80;
        let max_step_connect = MAX_STEP_CONNECT_BASE_M + 0.5 * res;
        let bridge_radius = ((0.20 / res).ceil() as isize).clamp(2, 4);
        let support_mask = &mut self.neg_support[..bplane];
        support_mask.fill(0);
        let bridge_z = &mut self.neg_bridge_z[..bplane];
        bridge_z.fill(i16::MIN);
        let ground_bin = z_idx(ground_z).clamp(0, sz as i32 - 1) as i16;
        self.neg_queue.clear();
        for r in 0..bh {
            let cy = min_y + ((by0 + r) as f64 + 0.5) * res;
            let dy = cy - robot_xy[1];
            let row = r * bw;
            for c in 0..bw {
                let cx = min_x + ((bx0 + c) as f64 + 0.5) * res;
                let dx = cx - robot_xy[0];
                let d2 = dx * dx + dy * dy;
                if d2 > 0.65 * 0.65 {
                    continue;
                }
                let idx = row + c;
                let dz_i = dilated_z[idx];
                if dz_i != i16::MIN {
                    let z_c = min_z + (dz_i as f64 + 0.5) * res;
                    if (z_c - ground_z).abs() <= max_step_connect {
                        support_mask[idx] = 1;
                        self.neg_queue.push(idx as u32);
                    }
                } else if d2 <= 0.35 * 0.35 {
                    support_mask[idx] = 2;
                    bridge_z[idx] = ground_bin;
                }
            }
        }
        let z_min_flat = ground_z - 0.25;
        let z_max_step = ground_z + max_step_connect;
        let mut head = 0usize;
        while head < self.neg_queue.len() {
            let idx = self.neg_queue[head] as usize;
            head += 1;
            let c = (idx % bw) as isize;
            let r = (idx / bw) as isize;
            let z_cur = min_z + (dilated_z[idx] as f64 + 0.5) * res;
            for dy in -1isize..=1 {
                let nr = r + dy;
                if nr < 0 || nr >= bh as isize {
                    continue;
                }
                let nr_row = (nr as usize) * bw;
                for dx in -1isize..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let nc = c + dx;
                    if nc < 0 || nc >= bw as isize {
                        continue;
                    }
                    let nidx = nr_row + (nc as usize);
                    let ndz = dilated_z[nidx];
                    if ndz != i16::MIN {
                        if support_mask[nidx] == 0 {
                            let z_next = min_z + (ndz as f64 + 0.5) * res;
                            if (z_next - z_cur).abs() <= max_step_connect && z_next <= z_max_step {
                                let stair_ok = if z_next >= z_min_flat {
                                    true
                                } else {
                                    let rdx = min_x + ((bx0 + nc as usize) as f64 + 0.5) * res
                                        - robot_xy[0];
                                    let rdy = min_y + ((by0 + nr as usize) as f64 + 0.5) * res
                                        - robot_xy[1];
                                    let ndist = (rdx * rdx + rdy * rdy).sqrt();
                                    z_next >= z_min_flat - MAX_STAIR_SLOPE * (ndist - 0.40).max(0.0)
                                };
                                if stair_ok {
                                    support_mask[nidx] = 1;
                                    self.neg_queue.push(nidx as u32);
                                }
                            }
                        }
                        continue;
                    }
                    // Empty column adjacent to a tread edge: bridge ONLY a strict downhill
                    // single-step riser shadow, never flat trenches or deep cliffs.
                    for step in 2..=bridge_radius {
                        let tc = c + dx * step;
                        let tr = r + dy * step;
                        if tc < 0 || tr < 0 || tc >= bw as isize || tr >= bh as isize {
                            break;
                        }
                        let tidx = (tr as usize) * bw + (tc as usize);
                        let tdz = dilated_z[tidx];
                        if tdz != i16::MIN {
                            let z_t = min_z + (tdz as f64 + 0.5) * res;
                            let dz_drop = z_cur - z_t;
                            if dz_drop >= MIN_RISER_DROP_M
                                && dz_drop <= max_step_connect
                                && z_t <= z_max_step
                            {
                                let stair_ok = if z_t >= z_min_flat {
                                    true
                                } else {
                                    let rdx = min_x + ((bx0 + tc as usize) as f64 + 0.5) * res
                                        - robot_xy[0];
                                    let rdy = min_y + ((by0 + tr as usize) as f64 + 0.5) * res
                                        - robot_xy[1];
                                    let tdist = (rdx * rdx + rdy * rdy).sqrt();
                                    z_t >= z_min_flat - MAX_STAIR_SLOPE * (tdist - 0.40).max(0.0)
                                };
                                if stair_ok {
                                    for s_i in 1..step {
                                        let sc = (c + dx * s_i) as usize;
                                        let sr = (r + dy * s_i) as usize;
                                        let sidx = sr * bw + sc;
                                        if support_mask[sidx] == 0 {
                                            support_mask[sidx] = 2;
                                            bridge_z[sidx] = tdz;
                                        } else if support_mask[sidx] == 2 && tdz > bridge_z[sidx] {
                                            bridge_z[sidx] = tdz;
                                        }
                                    }
                                    if support_mask[tidx] == 0 {
                                        support_mask[tidx] = 1;
                                        self.neg_queue.push(tidx as u32);
                                    }
                                }
                            }
                            break;
                        }
                    }
                }
            }
        }

        // Rasterize mapped global-path floor elevation (inside verified robot width only)
        // so sensor blind-zone rays beneath steep stairs do not create phantom barriers,
        // while keeping unmapped side cliffs and real deep pits protected.
        let mapped_z = &mut self.neg_mapped_z[..bplane];
        mapped_z.fill(i16::MIN);
        let mapped_d2 = &mut self.neg_mapped_dist2[..bplane];
        mapped_d2.fill(f32::MAX);
        if !mapped_path.is_empty() && support_height_m > 0.0 && support_height_m.is_finite() {
            let r_map = (self.cfg.inflation_radius_m + 0.08).clamp(0.35, 0.42);
            let r_sq = r_map * r_map;
            let sample_bound_sq = (MAX_NEG_RANGE_M + 0.35) * (MAX_NEG_RANGE_M + 0.35);
            let mut stamp_mapped = |sx_w: f64, sy_w: f64, sz_w: f64| {
                if !sx_w.is_finite() || !sy_w.is_finite() || !sz_w.is_finite() {
                    return;
                }
                let rdx = sx_w - robot_xy[0];
                let rdy = sy_w - robot_xy[1];
                if rdx * rdx + rdy * rdy > sample_bound_sq {
                    return;
                }
                let z_floor = sz_w - support_height_m;
                if z_floor > ground_z + max_step_connect || z_floor < ground_z - 2.00 {
                    return;
                }
                let z_cell = z_idx(z_floor).clamp(0, sz as i32 - 1) as i16;
                let cx0 = (((sx_w - r_map - min_x) / res).floor() as isize).max(bx0 as isize);
                let cx1 = (((sx_w + r_map - min_x) / res).ceil() as isize).min(bx1 as isize);
                let cy0 = (((sy_w - r_map - min_y) / res).floor() as isize).max(by0 as isize);
                let cy1 = (((sy_w + r_map - min_y) / res).ceil() as isize).min(by1 as isize);
                if cx0 > cx1 || cy0 > cy1 {
                    return;
                }
                for ly in (cy0 as usize)..=(cy1 as usize) {
                    let cy_w = min_y + (ly as f64 + 0.5) * res;
                    let dy = cy_w - sy_w;
                    let dy2 = dy * dy;
                    let sub_row = (ly - by0) * bw;
                    for lx in (cx0 as usize)..=(cx1 as usize) {
                        let cx_w = min_x + (lx as f64 + 0.5) * res;
                        let dx = cx_w - sx_w;
                        let d2 = (dx * dx + dy2) as f32;
                        if d2 <= r_sq as f32 {
                            let sub_xy = sub_row + (lx - bx0);
                            if d2 < mapped_d2[sub_xy] {
                                mapped_d2[sub_xy] = d2;
                                mapped_z[sub_xy] = z_cell;
                            }
                        }
                    }
                }
            };
            if mapped_path.len() == 1 {
                stamp_mapped(mapped_path[0][0], mapped_path[0][1], mapped_path[0][2]);
            } else {
                for seg in mapped_path.windows(2) {
                    let a = seg[0];
                    let b = seg[1];
                    let len_xy = (b[0] - a[0]).hypot(b[1] - a[1]);
                    let n_sub = (len_xy / 0.05).ceil().max(1.0) as usize;
                    for k in 0..=n_sub {
                        let t = (k as f64) / (n_sub as f64);
                        stamp_mapped(
                            a[0] + (b[0] - a[0]) * t,
                            a[1] + (b[1] - a[1]) * t,
                            a[2] + (b[2] - a[2]) * t,
                        );
                    }
                }
            }
        }

        // Pass 3: precompute per-column integer Z thresholds & active-row bitmask once,
        // then run a 64-bit word-skipping scan over sub-ground drop-off evidence.
        let raw_drop = &mut self.neg_raw[..bplane];
        raw_drop.fill(0);
        let row_words = bw.div_ceil(64);
        if self.neg_max_free_z.len() < bplane {
            self.neg_max_free_z.resize(bplane, i16::MIN);
            self.neg_max_occ_z.resize(bplane, i16::MIN);
        }
        let act_len = bh * row_words;
        if self.neg_active_row_words.len() < act_len {
            self.neg_active_row_words.resize(act_len, 0);
        }
        let max_free_z = &mut self.neg_max_free_z[..bplane];
        let max_occ_z = &mut self.neg_max_occ_z[..bplane];
        let active_words = &mut self.neg_active_row_words[..act_len];
        active_words.fill(0);

        let ground_drop_z = ground_z - 0.30;
        let max_z_for_strict = |limit: f64| -> i16 {
            if !limit.is_finite() {
                return drop_z1 as i16;
            }
            let mut z = (((limit - min_z) / res - 0.5).floor() as i32)
                .clamp(drop_z0 as i32 - 1, drop_z1 as i32);
            while z < drop_z1 as i32 && (min_z + ((z + 1) as f64 + 0.5) * res) < limit {
                z += 1;
            }
            while z >= drop_z0 as i32 && (min_z + (z as f64 + 0.5) * res) >= limit {
                z -= 1;
            }
            if z < drop_z0 as i32 {
                i16::MIN
            } else {
                z as i16
            }
        };
        let max_free_base = {
            let mut z = (((ground_drop_z - min_z) / res - 0.5).floor() as i32)
                .clamp(drop_z0 as i32 - 1, drop_z1 as i32);
            while z < drop_z1 as i32 && (min_z + ((z + 1) as f64 + 0.5) * res) <= ground_drop_z {
                z += 1;
            }
            while z >= drop_z0 as i32 && (min_z + (z as f64 + 0.5) * res) > ground_drop_z {
                z -= 1;
            }
            if z < drop_z0 as i32 {
                i16::MIN
            } else {
                z as i16
            }
        };
        let max_occ_base = max_z_for_strict(z_min_flat);

        let mut any_active_col = false;
        for r in 0..bh {
            let cy = min_y + ((by0 + r) as f64 + 0.5) * res;
            let dy = cy - robot_xy[1];
            if dy.abs() > MAX_NEG_RANGE_M {
                continue;
            }
            let dy_sq = dy * dy;
            let sub_row = r * bw;
            let aw_row = r * row_words;
            for c in 0..bw {
                let sub_xy = sub_row + c;
                if support_mask[sub_xy] == 1 {
                    continue;
                }
                let cx = min_x + ((bx0 + c) as f64 + 0.5) * res;
                let dx = cx - robot_xy[0];
                let dist_sq = dx * dx + dy_sq;
                if !(MIN_NEG_RANGE_SQ..=MAX_NEG_RANGE_SQ).contains(&dist_sq) {
                    continue;
                }
                let dz_i = dilated_z[sub_xy];
                if dz_i != i16::MIN && (min_z + (dz_i as f64 + 0.5) * res) >= z_min_flat {
                    continue;
                }
                let mut upper_strict = f64::INFINITY;
                if support_mask[sub_xy] == 2 {
                    let bz = bridge_z[sub_xy];
                    if bz != i16::MIN {
                        upper_strict = upper_strict.min(min_z + (bz as f64 + 0.5) * res - 0.22);
                    }
                }
                let mz = mapped_z[sub_xy];
                if mz != i16::MIN {
                    upper_strict = upper_strict.min(min_z + (mz as f64 + 0.5) * res - 0.22);
                }
                let lim_strict = max_z_for_strict(upper_strict);
                let mf = max_free_base.min(lim_strict);
                let mo = max_occ_base.min(lim_strict);
                if mf == i16::MIN && mo == i16::MIN {
                    continue;
                }
                max_free_z[sub_xy] = mf;
                max_occ_z[sub_xy] = mo;
                active_words[aw_row + (c >> 6)] |= 1u64 << (c & 63);
                any_active_col = true;
            }
        }

        let mut raw_count = 0usize;
        if any_active_col {
            let kf_ring = &self.known_free_bits;
            let rx = self.ring[0];
            let ry = self.ring[1];
            let rz = self.ring[2];
            let first_x = sx - rx;
            for lz in drop_z0..=drop_z1 {
                let lz_i16 = lz as i16;
                let free_ok = lz_i16 <= max_free_base;
                let z_off = lz * plane;
                let p_plane = wrap_add(rz, lz, sz) * plane;
                for r in 0..bh {
                    let aw_row = r * row_words;
                    if active_words[aw_row..aw_row + row_words]
                        .iter()
                        .all(|&w| w == 0)
                    {
                        continue;
                    }
                    let ly = by0 + r;
                    let row_lin = z_off + ly * sx;
                    let p_row = p_plane + wrap_add(ry, ly, sy) * sx;
                    let sub_row = r * bw;
                    for rw in 0..row_words {
                        let act = active_words[aw_row + rw];
                        if act == 0 {
                            continue;
                        }
                        let c0 = rw << 6;
                        let count = (bw - c0).min(64);
                        let lx = bx0 + c0;
                        let bit_start = row_lin + lx;
                        let byte_start = bit_start >> 3;
                        let bit_off = (bit_start & 7) as u32;
                        let read_aligned_u64 = |buf: &[u8]| -> u64 {
                            if byte_start + 9 <= buf.len() {
                                let lo = u64::from_le_bytes(
                                    buf[byte_start..byte_start + 8].try_into().unwrap(),
                                );
                                if bit_off == 0 {
                                    lo
                                } else {
                                    (lo >> bit_off) | ((buf[byte_start + 8] as u64) << (64 - bit_off))
                                }
                            } else {
                                let mut acc = 0u64;
                                let need_bytes = ((bit_off as usize) + count).div_ceil(8);
                                for bi in 0..need_bytes.min(buf.len().saturating_sub(byte_start)) {
                                    let b = buf[byte_start + bi] as u64;
                                    let sh = (bi as i32) * 8 - (bit_off as i32);
                                    if (0..64).contains(&sh) {
                                        acc |= b << sh;
                                    } else if sh < 0 {
                                        acc |= b >> (-sh);
                                    }
                                }
                                acc
                            }
                        };
                        let fw = if !free_ok {
                            0
                        } else if let Some(kf) = known_free {
                            if byte_start < kf.len() {
                                read_aligned_u64(kf)
                            } else {
                                0
                            }
                        } else if lx + count <= first_x {
                            read_u64_bits(kf_ring, p_row + rx + lx, count)
                        } else if lx >= first_x {
                            read_u64_bits(kf_ring, p_row + (lx - first_x), count)
                        } else {
                            let n1 = first_x - lx;
                            let n2 = count - n1;
                            read_u64_bits(kf_ring, p_row + rx + lx, n1)
                                | (read_u64_bits(kf_ring, p_row, n2) << n1)
                        };
                        let ow = if byte_start < meas_len {
                            read_aligned_u64(measured_out)
                        } else {
                            0
                        };
                        let mut m = (fw | ow) & act;
                        while m != 0 {
                            let tz = m.trailing_zeros() as usize;
                            m &= m - 1;
                            let c = c0 + tz;
                            let sub_xy = sub_row + c;
                            let bit = 1u64 << tz;
                            let hit_free = (fw & bit) != 0 && lz_i16 <= max_free_z[sub_xy];
                            let hit_occ = (ow & bit) != 0 && lz_i16 <= max_occ_z[sub_xy];
                            if hit_free || hit_occ {
                                raw_drop[sub_xy] = 1;
                                raw_count += 1;
                                active_words[aw_row + rw] &= !bit;
                            }
                        }
                    }
                }
            }
        }
        if raw_count < 3 {
            return 0;
        }

        // Pass 4: 3x3 neighborhood consensus rejects single-ray multipath outliers.
        let confirmed_mask = &mut self.neg_confirmed[..bplane];
        confirmed_mask.fill(0);
        self.neg_list.clear();
        for r in 0..bh {
            let y_lo = r.saturating_sub(1);
            let y_hi = (r + 1).min(bh - 1);
            let row = r * bw;
            for c in 0..bw {
                let sub_xy = row + c;
                if raw_drop[sub_xy] == 0 {
                    continue;
                }
                let x_lo = c.saturating_sub(1);
                let x_hi = (c + 1).min(bw - 1);
                let mut nb = 0u8;
                for ny in y_lo..=y_hi {
                    let nrow = ny * bw;
                    for nx in x_lo..=x_hi {
                        nb += raw_drop[nrow + nx];
                    }
                }
                if nb >= 3 {
                    confirmed_mask[sub_xy] = 1;
                    self.neg_list.push((bx0 + c, by0 + r));
                }
            }
        }
        if self.neg_list.is_empty() {
            return 0;
        }

        // Pass 5: back-trace across lip-shadow triangle toward robot until floor support.
        // Side cliffs outside `mapped_z` stop at the mapped stair corridor, while deep holes
        // confirmed inside `mapped_z` (e.g. a missing tread) back-trace to real observed floor.
        self.neg_shadow.clear();
        for &(lx, ly) in &self.neg_list {
            let src_in_mapped = mapped_z[(ly - by0) * bw + (lx - bx0)] != i16::MIN;
            let cx = min_x + (lx as f64 + 0.5) * res;
            let cy = min_y + (ly as f64 + 0.5) * res;
            let dx = robot_xy[0] - cx;
            let dy = robot_xy[1] - cy;
            let dist = dx.hypot(dy);
            if dist <= 0.35 {
                continue;
            }
            let ux = dx / dist;
            let uy = dy / dist;
            let max_steps = ((dist * 0.65 / res).ceil() as usize).min(16);
            for step in 1..=max_steps {
                let s = step as f64 * res;
                if dist - s < 0.30 {
                    break;
                }
                let tx = cx + ux * s;
                let ty = cy + uy * s;
                let nlx = ((tx - min_x) / res).floor() as isize;
                let nly = ((ty - min_y) / res).floor() as isize;
                if nlx < bx0 as isize
                    || nly < by0 as isize
                    || nlx > bx1 as isize
                    || nly > by1 as isize
                {
                    break;
                }
                let ulx = nlx as usize;
                let uly = nly as usize;
                let sub_nxy = (uly - by0) * bw + (ulx - bx0);
                if support_mask[sub_nxy] == 1
                    || (!src_in_mapped
                        && (support_mask[sub_nxy] != 0 || mapped_z[sub_nxy] != i16::MIN))
                {
                    break;
                }
                let dz_i = dilated_z[sub_nxy];
                if dz_i != i16::MIN && (min_z + (dz_i as f64 + 0.5) * res) >= z_min_flat {
                    break;
                }
                if confirmed_mask[sub_nxy] == 0 {
                    confirmed_mask[sub_nxy] = 1;
                    self.neg_shadow.push((ulx, uly));
                }
            }
        }
        self.neg_list.extend_from_slice(&self.neg_shadow);

        // Pass 6: stamp measured barrier and inflate ONCE in 2D before word-wise
        // OR into all vertical inflation slices (replaces O(N*spans*nz) bit loops).
        let bar_z_u = bar_z as usize;
        let meas_z0 = bar_z_u.saturating_sub(1);
        let meas_z1 = (bar_z_u + 1).min(sz - 1);
        let inf_z0 = (bar_z + self.dz_min).max(0) as usize;
        let inf_z1 = (bar_z + self.dz_max).min(sz as i32 - 1) as usize;
        let confirmed = self.neg_list.len();

        for &(lx, ly) in &self.neg_list {
            let xy = ly * sx + lx;
            for mz in meas_z0..=meas_z1 {
                let lin = mz * plane + xy;
                measured_out[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
        if inf_z0 <= inf_z1 {
            let row_words = sx.div_ceil(64);
            let plane_rw = sy * row_words;
            let r_max = self.inflate_xy_cells.max(0) as usize;
            let last_word_mask = if sx & 63 == 0 {
                u64::MAX
            } else {
                (1u64 << (sx & 63)) - 1
            };
            let plane_words = plane.div_ceil(64);
            if self.neg_inflated_2d.len() < plane_words {
                self.neg_inflated_2d.resize(plane_words, 0);
            }
            if row_words <= 4 && r_max <= 16 && (sx & 7) == 0 {
                // Word-parallel 2D circular disk dilation (O(sy) register ops instead of O(N*spans)).
                if self.inf_out_plane.len() < plane_rw {
                    self.inf_out_plane.resize(plane_rw, 0);
                }
                if self.inf_z_prefix.len() < plane_rw {
                    self.inf_z_prefix.resize(plane_rw, 0);
                }
                let src_rows = &mut self.inf_z_prefix[..plane_rw];
                src_rows.fill(0);
                for &(lx, ly) in &self.neg_list {
                    src_rows[ly * row_words + (lx >> 6)] |= 1u64 << (lx & 63);
                }
                let dst_rows = &mut self.inf_out_plane[..plane_rw];
                dst_rows.fill(0);
                let mut hx_reg = [[0u64; 4]; 17];
                for ly in 0..sy {
                    let row_off = ly * row_words;
                    let mut r0 = [0u64; 4];
                    let mut any = 0u64;
                    for w in 0..row_words {
                        let v = src_rows[row_off + w];
                        r0[w] = v;
                        any |= v;
                    }
                    if any == 0 {
                        continue;
                    }
                    hx_reg[0] = r0;
                    for r in 1..=r_max {
                        let prev = hx_reg[r - 1];
                        let mut cur = [0u64; 4];
                        cur[0] = prev[0] | (prev[0] << 1) | (prev[0] >> 1);
                        if row_words > 1 {
                            cur[0] |= prev[1] << 63;
                            cur[1] = prev[1] | (prev[1] << 1) | (prev[1] >> 1) | (prev[0] >> 63);
                            if row_words > 2 {
                                cur[1] |= prev[2] << 63;
                                cur[2] =
                                    prev[2] | (prev[2] << 1) | (prev[2] >> 1) | (prev[1] >> 63);
                                if row_words > 3 {
                                    cur[2] |= prev[3] << 63;
                                    cur[3] = prev[3]
                                        | (prev[3] << 1)
                                        | (prev[3] >> 1)
                                        | (prev[2] >> 63);
                                }
                            }
                        }
                        cur[row_words - 1] &= last_word_mask;
                        hx_reg[r] = cur;
                    }
                    for span in &self.spans {
                        let ny = ly as i32 + span.dy;
                        if ny < 0 || ny >= sy as i32 {
                            continue;
                        }
                        let src = hx_reg[span.x_max as usize];
                        let dst_off = (ny as usize) * row_words;
                        for w in 0..row_words {
                            dst_rows[dst_off + w] |= src[w];
                        }
                    }
                }
                let inf_2d = &mut self.neg_inflated_2d[..plane_words];
                inf_2d.fill(0);
                let mut wi = 0usize;
                let mut acc = 0u64;
                let mut bits = 0u32;
                for ly in 0..sy {
                    let src_row = &dst_rows[ly * row_words..(ly + 1) * row_words];
                    let mut rem = sx;
                    for &val in src_row {
                        let take = rem.min(64) as u32;
                        let v = if take == 64 {
                            val
                        } else {
                            val & ((1u64 << take) - 1)
                        };
                        if bits == 0 {
                            if take == 64 {
                                inf_2d[wi] = v;
                                wi += 1;
                            } else {
                                acc = v;
                                bits = take;
                            }
                        } else {
                            acc |= v << bits;
                            if bits + take >= 64 {
                                inf_2d[wi] = acc;
                                wi += 1;
                                let overflow = bits + take - 64;
                                acc = if overflow == 0 {
                                    0
                                } else {
                                    v >> (64 - bits)
                                };
                                bits = overflow;
                            } else {
                                bits += take;
                            }
                        }
                        rem -= take as usize;
                    }
                }
                if bits > 0 {
                    inf_2d[wi] = acc;
                }
            } else {
                let inf_2d = &mut self.neg_inflated_2d[..plane_words];
                inf_2d.fill(0);
                for &(lx, ly) in &self.neg_list {
                    for span in &self.spans {
                        let ty = ly as i32 + span.dy;
                        if ty < 0 || ty >= sy as i32 {
                            continue;
                        }
                        let tx0 = (lx as i32 + span.x_min).max(0) as usize;
                        let tx1 = (lx as i32 + span.x_max).min(sx as i32 - 1) as usize;
                        if tx0 > tx1 {
                            continue;
                        }
                        let row = (ty as usize) * sx;
                        let start = row + tx0;
                        let end = row + tx1;
                        let wi0 = start >> 6;
                        let wi1 = end >> 6;
                        let m0 = u64::MAX << (start & 63);
                        let end_off = end & 63;
                        let m1 = if end_off == 63 {
                            u64::MAX
                        } else {
                            (1u64 << (end_off + 1)) - 1
                        };
                        if wi0 == wi1 {
                            inf_2d[wi0] |= m0 & m1;
                        } else {
                            inf_2d[wi0] |= m0;
                            for w in &mut inf_2d[wi0 + 1..wi1] {
                                *w = u64::MAX;
                            }
                            inf_2d[wi1] |= m1;
                        }
                    }
                }
            }
            let inf_2d = &self.neg_inflated_2d[..plane_words];

            #[cfg(target_endian = "little")]
            let byte_aligned = (plane & 7) == 0;
            #[cfg(not(target_endian = "little"))]
            let byte_aligned = false;

            if byte_aligned {
                let slice_bytes = plane >> 3;
                let chunks = slice_bytes >> 3;
                let tail_start = chunks << 3;
                let tail_bytes = if tail_start < slice_bytes {
                    inf_2d[chunks].to_le_bytes()
                } else {
                    [0u8; 8]
                };
                for nz in inf_z0..=inf_z1 {
                    let dst = &mut inflated_out[nz * slice_bytes..(nz + 1) * slice_bytes];
                    for c in 0..chunks {
                        let s = inf_2d[c];
                        if s != 0 {
                            let off = c << 3;
                            let d = u64::from_le_bytes(dst[off..off + 8].try_into().unwrap());
                            dst[off..off + 8].copy_from_slice(&(d | s).to_le_bytes());
                        }
                    }
                    for i in tail_start..slice_bytes {
                        dst[i] |= tail_bytes[i - tail_start];
                    }
                }
            } else {
                for nz in inf_z0..=inf_z1 {
                    let z_off = nz * plane;
                    for_each_set_bit(inf_2d, 0, plane, |xy| {
                        let lin = z_off + xy;
                        inflated_out[lin >> 3] |= 1u8 << (lin & 7);
                    });
                }
            }
        }
        confirmed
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
        let mut to_clear: Vec<(usize, usize, usize, usize)> = Vec::new();

        for (&phys_u32, cell) in &self.hit_bounds {
            let p = phys_u32 as usize;
            if !test_bit(&self.occupied_bits, p) {
                continue;
            }
            if self.scan_seq.saturating_sub(u64::from(cell.last_scan)) < min_age_scans {
                continue;
            }
            let pz = p / plane;
            let rem = p - pz * plane;
            let py = rem / sx;
            let px = rem - py * sx;
            let lx = (px + sx - self.ring[0]) % sx;
            let ly = (py + sy - self.ring[1]) % sy;
            let lz = (pz + sz - self.ring[2]) % sz;
            let cx = ((self.origin_cell[0] + lx as i32) as f64 + 0.5) * res;
            let cy = ((self.origin_cell[1] + ly as i32) as f64 + 0.5) * res;
            let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
            if cz < min_z_world {
                continue;
            }
            let dx = cx - sensor_origin[0];
            let dy = cy - sensor_origin[1];
            if dx * dx + dy * dy > max_r_sq {
                continue;
            }
            let mut free_neighbors = 0u8;
            let mut has_occ_neighbor = false;
            let dirs: [(isize, isize, isize); 6] = [
                (-1, 0, 0),
                (1, 0, 0),
                (0, -1, 0),
                (0, 1, 0),
                (0, 0, -1),
                (0, 0, 1),
            ];
            for (dir_i, (ddx, ddy, ddz)) in dirs.iter().enumerate() {
                let nx = lx as isize + ddx;
                let ny = ly as isize + ddy;
                let nz = lz as isize + ddz;
                if nx < 0
                    || ny < 0
                    || nz < 0
                    || nx >= sx as isize
                    || ny >= sy as isize
                    || nz >= sz as isize
                {
                    continue;
                }
                let np = self.phys_index(nx as usize, ny as usize, nz as usize);
                if test_bit(&self.occupied_bits, np) {
                    // Connected structure (e.g. thin vertical pole, chair leg, wall edge)
                    // must not be eroded by passing rays.
                    has_occ_neighbor = true;
                    break;
                }
                if test_bit(&self.adj_free_bits[dir_i], p)
                    && test_bit(&self.known_free_bits, np)
                {
                    free_neighbors += 1;
                }
            }
            if !has_occ_neighbor && free_neighbors >= 2 {
                to_clear.push((lx, ly, lz, p));
            }
        }

        if to_clear.is_empty() {
            return 0;
        }
        for &(_lx, _ly, lz, p) in &to_clear {
            if test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.occupied_count -= 1;
                self.dec_occ_block(p);
                self.hit_bounds.remove(&(p as u32));
                self.inflation_dirty = true;
                if !self.inf_all_dirty {
                    self.inf_occ_z_dirty[lz] = true;
                }
            }
            // Return pruned cells to unknown instead of known-free so pruning cannot cascade.
            self.log_odds[p] = 0;
            clear_bit(&mut self.saturated_free_bits, p);
        }
        if self.inflation_dirty {
            self.rebuild_inflated();
        }
        self.generation = self.generation.wrapping_add(1);
        to_clear.len()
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

        #[cold]
        fn span_any_set_multi(bits: &[u64], mut s: usize, mut rem: usize) -> bool {
            while rem > 0 {
                let wi = s >> 6;
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                let mask = if take == 64 {
                    u64::MAX
                } else {
                    ((1u64 << take) - 1) << bo
                };
                if (bits[wi] & mask) != 0 {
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
                let mask = if len == 64 {
                    u64::MAX
                } else {
                    ((1u64 << len) - 1) << bo
                };
                return (bits[start >> 6] & mask) != 0;
            }
            span_any_set_multi(bits, start, len)
        }

        #[cold]
        fn span_count_ones_multi(bits: &[u64], mut s: usize, mut rem: usize) -> usize {
            let mut acc = 0usize;
            while rem > 0 {
                let wi = s >> 6;
                let bo = s & 63;
                let take = (64 - bo).min(rem);
                let mask = if take == 64 {
                    u64::MAX
                } else {
                    ((1u64 << take) - 1) << bo
                };
                acc += (bits[wi] & mask).count_ones() as usize;
                s += take;
                rem -= take;
            }
            acc
        }

        #[inline(always)]
        fn span_count_ones(bits: &[u64], start: usize, len: usize) -> usize {
            let bo = start & 63;
            if bo + len <= 64 {
                let mask = if len == 64 {
                    u64::MAX
                } else {
                    ((1u64 << len) - 1) << bo
                };
                return (bits[start >> 6] & mask).count_ones() as usize;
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
        let mut x_spans = Vec::with_capacity(n_gx);
        for gx in gx0..=gx1 {
            let wx = (gx as f64 + 0.5) * col_res_m;
            let lx0 =
                (((gx as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[0]).max(0);
            let lx1 = ((((gx + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[0])
                .min(sx as i32 - 1);
            if lx0 > lx1 {
                x_spans.push(XSpan {
                    wx,
                    px_start: 0,
                    x_first: 0,
                    x_second: 0,
                });
            } else {
                let nx = (lx1 - lx0 + 1) as usize;
                let px_start = wrap_add(rx, lx0 as usize, sx);
                let x_first = nx.min(sx - px_start);
                x_spans.push(XSpan {
                    wx,
                    px_start,
                    x_first,
                    x_second: nx - x_first,
                });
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
        const BLOCKED_OR_SKIP: u8 = u8::MAX;
        let mut free_hits = vec![BLOCKED_OR_SKIP; n_gx * n_gy];
        let mut free_z_mask = vec![0u64; n_gx * n_gy];
        let mut y_rows = Vec::with_capacity(n_gy);
        for (iy, gy) in (gy0..=gy1).enumerate() {
            let wy = (gy as f64 + 0.5) * col_res_m;
            let dy = wy - sensor_origin[1];
            let dy2 = dy * dy;
            if dy2 > max_r_sq {
                y_rows.push(YRow {
                    wy,
                    py_start: 0,
                    y_first: 0,
                    y_second: 0,
                    ix_lo: 1,
                    ix_hi: 0,
                });
                continue;
            }
            let ly0 =
                (((gy as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[1]).max(0);
            let ly1 = ((((gy + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[1])
                .min(sy as i32 - 1);
            if ly0 > ly1 {
                y_rows.push(YRow {
                    wy,
                    py_start: 0,
                    y_first: 0,
                    y_second: 0,
                    ix_lo: 1,
                    ix_hi: 0,
                });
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
            y_rows.push(YRow {
                wy,
                py_start,
                y_first,
                y_second,
                ix_lo,
                ix_hi,
            });
        }

        // Step 1: collapse `occupied_bits` across the clear Z band into a single L1-resident
        // 2D plane bitset (5 KB for 200x200) and prune all occupied coarse columns upfront.
        let occ_bits = &self.occupied_bits;
        let free_bits = &self.known_free_bits;
        let z_clear_base = z_clear_lo as usize;
        if (plane & 63) == 0 {
            let plane_words = plane >> 6;
            let mut occ_2d = vec![0u64; plane_words];
            for lz in z_clear_base..=z_clear_hi as usize {
                let src_w = (wrap_add(rz, lz, sz) * plane) >> 6;
                for w in 0..plane_words {
                    occ_2d[w] |= occ_bits[src_w + w];
                }
            }
            for (iy, yr) in y_rows.iter().enumerate() {
                if yr.ix_lo > yr.ix_hi {
                    continue;
                }
                let col_row = &mut free_hits[iy * n_gx..iy * n_gx + n_gx];
                let mut check_occ_row = |py_row: usize| {
                    for ix in yr.ix_lo..=yr.ix_hi {
                        if col_row[ix] == BLOCKED_OR_SKIP {
                            continue;
                        }
                        let xs = x_spans[ix];
                        if span_any_set(&occ_2d, py_row + xs.px_start, xs.x_first)
                            || (xs.x_second > 0 && span_any_set(&occ_2d, py_row, xs.x_second))
                        {
                            col_row[ix] = BLOCKED_OR_SKIP;
                        }
                    }
                };
                let mut py_row = yr.py_start * sx;
                for _ in 0..yr.y_first {
                    check_occ_row(py_row);
                    py_row += sx;
                }
                if yr.y_second > 0 {
                    py_row = 0;
                    for _ in 0..yr.y_second {
                        check_occ_row(py_row);
                        py_row += sx;
                    }
                }
            }
        } else {
            for lz in z_clear_base..=z_clear_hi as usize {
                let pz_base = wrap_add(rz, lz, sz) * plane;
                for (iy, yr) in y_rows.iter().enumerate() {
                    if yr.ix_lo > yr.ix_hi {
                        continue;
                    }
                    let col_row = &mut free_hits[iy * n_gx..iy * n_gx + n_gx];
                    let mut check_occ_row = |py_row: usize| {
                        for ix in yr.ix_lo..=yr.ix_hi {
                            if col_row[ix] == BLOCKED_OR_SKIP {
                                continue;
                            }
                            let xs = x_spans[ix];
                            if span_any_set(occ_bits, py_row + xs.px_start, xs.x_first)
                                || (xs.x_second > 0
                                    && span_any_set(occ_bits, py_row, xs.x_second))
                            {
                                col_row[ix] = BLOCKED_OR_SKIP;
                            }
                        }
                    };
                    let mut py_row = pz_base + yr.py_start * sx;
                    for _ in 0..yr.y_first {
                        check_occ_row(py_row);
                        py_row += sx;
                    }
                    if yr.y_second > 0 {
                        py_row = pz_base;
                        for _ in 0..yr.y_second {
                            check_occ_row(py_row);
                            py_row += sx;
                        }
                    }
                }
            }
        }

        // Compact per-row surviving (unblocked) column indices once so the Z sweep skips
        // all walls, out-of-range cells, and empty rows without re-testing `occ_bits`.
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

        // Step 2: Z-outer sequential sweep over `known_free_bits` for surviving columns only.
        for lz in z_clear_base..=z_clear_hi as usize {
            let pz_base = wrap_add(rz, lz, sz) * plane;
            if !any_bit_in_range(free_bits, pz_base, plane) {
                continue;
            }
            let z_rel = lz - z_clear_base;
            let z_bit = if z_rel < 64 { 1u64 << z_rel } else { 0u64 };
            for (iy, yr) in y_rows.iter().enumerate() {
                let (a0, a1) = row_active_span[iy];
                if a0 == a1 {
                    continue;
                }
                let active_cols = &active_ix_flat[a0..a1];
                let col_row = &mut free_hits[iy * n_gx..iy * n_gx + n_gx];
                let mask_row = &mut free_z_mask[iy * n_gx..iy * n_gx + n_gx];
                let mut scan_free_row = |py_row: usize| {
                    if !any_bit_in_range(free_bits, py_row, sx) {
                        return;
                    }
                    for &ix_u16 in active_cols {
                        let ix = ix_u16 as usize;
                        let fh = col_row[ix];
                        let xs = x_spans[ix];
                        if fh < 12 {
                            let mut c =
                                span_count_ones(free_bits, py_row + xs.px_start, xs.x_first);
                            if xs.x_second > 0 {
                                c += span_count_ones(free_bits, py_row, xs.x_second);
                            }
                            if c > 0 {
                                col_row[ix] = fh.saturating_add(c.min(12) as u8).min(12);
                                mask_row[ix] |= z_bit;
                            }
                        } else if (mask_row[ix] & z_bit) == 0
                            && (span_any_set(free_bits, py_row + xs.px_start, xs.x_first)
                                || (xs.x_second > 0
                                    && span_any_set(free_bits, py_row, xs.x_second)))
                        {
                            mask_row[ix] |= z_bit;
                        }
                    }
                };
                let mut py_row = pz_base + yr.py_start * sx;
                for _ in 0..yr.y_first {
                    scan_free_row(py_row);
                    py_row += sx;
                }
                if yr.y_second > 0 {
                    py_row = pz_base;
                    for _ in 0..yr.y_second {
                        scan_free_row(py_row);
                        py_row += sx;
                    }
                }
            }
        }

        // Collect surviving columns in exact (gy, gx) order and accumulate live floor heights
        // with the same Z-outer sequential scan.
        let mut survivors: Vec<(usize, usize)> = Vec::new();
        for (iy, yr) in y_rows.iter().enumerate() {
            if yr.ix_lo > yr.ix_hi {
                continue;
            }
            let row_base = iy * n_gx;
            for ix in yr.ix_lo..=yr.ix_hi {
                let fh = free_hits[row_base + ix];
                if fh != BLOCKED_OR_SKIP && fh >= 12 {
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
                    let yr = y_rows[iy];
                    let xs = x_spans[ix];
                    let mut slice_cnt = 0usize;
                    let mut py_row = pz_base + yr.py_start * sx;
                    for _ in 0..yr.y_first {
                        slice_cnt += span_count_ones(occ_bits, py_row + xs.px_start, xs.x_first);
                        if xs.x_second > 0 {
                            slice_cnt += span_count_ones(occ_bits, py_row, xs.x_second);
                        }
                        py_row += sx;
                    }
                    if yr.y_second > 0 {
                        py_row = pz_base;
                        for _ in 0..yr.y_second {
                            slice_cnt +=
                                span_count_ones(occ_bits, py_row + xs.px_start, xs.x_first);
                            if xs.x_second > 0 {
                                slice_cnt += span_count_ones(occ_bits, py_row, xs.x_second);
                            }
                            py_row += sx;
                        }
                    }
                    if slice_cnt > 0 {
                        floor_sum[si] += cz * (slice_cnt as f64);
                        floor_cnt[si] += slice_cnt as u32;
                    }
                }
            }
        }

        let mut out = Vec::with_capacity(survivors.len());
        let n_z_slices = ((z_clear_hi - z_clear_lo + 1) as usize).min(64);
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
            let floor_z = if floor_cnt[si] >= 2 {
                floor_sum[si] / (floor_cnt[si] as f64)
            } else {
                f64::NAN
            };
            out.push([x_spans[ix].wx, y_rows[iy].wy, floor_z, obs_min_z, obs_max_z]);
        }
        out
    }

    /// Aggregate confirmed live obstacle voxels above `ground_z + 0.22` into
    /// coarse XY columns `[wx, wy, min_z, max_z]` for initial static-map overlay filtering.
    pub fn extract_live_obstacle_columns(
        &self,
        col_res_m: f64,
        sensor_origin: [f64; 3],
        max_range_m: f64,
        ground_z: f64,
        body_height_m: f64,
    ) -> Vec<[f64; 4]> {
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
        let z_lo = ground_z + 0.22;
        let z_hi = ground_z + body_height_m;
        if z_lo > z_hi {
            return Vec::new();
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
        let oz = self.origin_cell[2];
        let ox_cell = self.origin_cell[0];
        let oy_cell = self.origin_cell[1];

        // Precompute exact physical-index Z ranges for [z_lo, z_hi] so ~75% of hit_bounds
        // (floor + ceiling) reject with two integer comparisons and zero divisions.
        let mut lz_lo = sz;
        let mut lz_hi = 0usize;
        for lz in 0..sz {
            let cz = ((oz + lz as i32) as f64 + 0.5) * res;
            if cz >= z_lo && cz <= z_hi {
                if lz_lo == sz {
                    lz_lo = lz;
                }
                lz_hi = lz;
            }
        }
        if lz_lo == sz {
            return Vec::new();
        }
        let z_cnt = lz_hi - lz_lo + 1;
        let pz_start = wrap_add(rz, lz_lo, sz);
        let z_first = z_cnt.min(sz - pz_start);
        let z_second = z_cnt - z_first;
        let p_lo1 = (pz_start * plane) as u32;
        let p_hi1 = ((pz_start + z_first) * plane) as u32;
        let p_hi2 = (z_second * plane) as u32;
        let plane_u32 = plane as u32;
        let sx_u32 = sx as u32;
        let mut cols: FxHashMap<(i32, i32), (u32, f64, f64)> = FxHashMap::default();

        // Exclude unrefreshed transient trails from global pre-blocking while keeping them in
        // LocalObstacleMap for local collision avoidance.
        const MAX_LIVE_OBS_AGE_SCANS: u64 = 30;
        for (&phys_u32, cell) in &self.hit_bounds {
            if !((phys_u32 >= p_lo1 && phys_u32 < p_hi1) || (z_second > 0 && phys_u32 < p_hi2)) {
                continue;
            }
            if self.scan_seq.saturating_sub(u64::from(cell.last_scan)) > MAX_LIVE_OBS_AGE_SCANS {
                continue;
            }
            let p = phys_u32 as usize;
            if !test_bit(&self.occupied_bits, p) {
                continue;
            }
            let pz = (phys_u32 / plane_u32) as usize;
            let rem = phys_u32 - (pz as u32) * plane_u32;
            let py = (rem / sx_u32) as usize;
            let px = (rem - (py as u32) * sx_u32) as usize;
            let lx = unwrap_sub(px, rx, sx);
            let ly = unwrap_sub(py, ry, sy);
            let lz = unwrap_sub(pz, rz, sz);
            let cx = ((ox_cell + lx as i32) as f64 + 0.5) * res;
            let cy = ((oy_cell + ly as i32) as f64 + 0.5) * res;
            let dx = cx - sensor_origin[0];
            let dy = cy - sensor_origin[1];
            if dx * dx + dy * dy > max_r_sq {
                continue;
            }
            let cz = ((oz + lz as i32) as f64 + 0.5) * res;
            let gx = (cx / col_res_m).floor() as i32;
            let gy = (cy / col_res_m).floor() as i32;
            cols.entry((gx, gy))
                .and_modify(|e| {
                    e.0 += 1;
                    e.1 = e.1.min(cz);
                    e.2 = e.2.max(cz);
                })
                .or_insert((1, cz, cz));
        }

        cols.into_iter()
            .filter_map(|((gx, gy), (cnt, min_z, max_z))| {
                (cnt >= 2).then_some([
                    ((gx as f64) + 0.5) * col_res_m,
                    ((gy as f64) + 0.5) * col_res_m,
                    min_z,
                    max_z,
                ])
            })
            .collect()
    }

}
