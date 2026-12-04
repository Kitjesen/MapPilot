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
        if !self.initialized
            || !ground_z.is_finite()
            || !robot_xy[0].is_finite()
            || !robot_xy[1].is_finite()
            || inflated_out.len() < self.bitmap_bytes
            || measured_out.len() < self.bitmap_bytes
            || known_free.len() < self.bitmap_bytes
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
            self.neg_mapped_z.resize(bplane, i16::MIN);
            self.neg_mapped_dist2.resize(bplane, f32::MAX);
        }
        let floor_z = &mut self.neg_floor_z[..bplane];
        floor_z.fill(i16::MIN);

        // Pass 1: sparse byte-skipping scan of highest measured ground-band Z per column.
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
                for byte_i in first_byte..=last_byte {
                    let mut b = measured_out[byte_i];
                    if b == 0 {
                        continue;
                    }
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

        // Pass 3: sparse byte-skipping scan for sub-ground drop-off evidence.
        let raw_drop = &mut self.neg_raw[..bplane];
        raw_drop.fill(0);
        let mut raw_count = 0usize;
        let ground_drop_z = ground_z - 0.30;
        for lz in drop_z0..=drop_z1 {
            let z_center = min_z + (lz as f64 + 0.5) * res;
            let free_ok = z_center <= ground_drop_z;
            let z_off = lz * plane;
            for ly in by0..=by1 {
                let cy = min_y + (ly as f64 + 0.5) * res;
                let dy = cy - robot_xy[1];
                if dy.abs() > MAX_NEG_RANGE_M {
                    continue;
                }
                let dy_sq = dy * dy;
                let row_lin = z_off + ly * sx;
                let sub_row = (ly - by0) * bw;
                let first_bit = row_lin + bx0;
                let last_bit = row_lin + bx1;
                let first_byte = first_bit >> 3;
                let last_byte = last_bit >> 3;
                for byte_i in first_byte..=last_byte {
                    let fb = known_free[byte_i];
                    let ob = measured_out[byte_i];
                    let mut m = if free_ok { fb | ob } else { ob };
                    if m == 0 {
                        continue;
                    }
                    if byte_i == first_byte {
                        m &= 0xFFu8 << (first_bit & 7);
                    }
                    if byte_i == last_byte {
                        let end_off = last_bit & 7;
                        if end_off < 7 {
                            m &= (1u8 << (end_off + 1)) - 1;
                        }
                    }
                    while m != 0 {
                        let tz = m.trailing_zeros() as usize;
                        m &= m - 1;
                        let lx = (byte_i << 3) + tz - row_lin;
                        let sub_xy = sub_row + (lx - bx0);
                        if raw_drop[sub_xy] != 0 || support_mask[sub_xy] != 0 {
                            continue;
                        }
                        let mz = mapped_z[sub_xy];
                        if mz != i16::MIN {
                            let z_map = min_z + (mz as f64 + 0.5) * res;
                            if z_center >= z_map - 0.28 {
                                continue;
                            }
                        }
                        let cx = min_x + (lx as f64 + 0.5) * res;
                        let dx = cx - robot_xy[0];
                        let dist_sq = dx * dx + dy_sq;
                        if !(MIN_NEG_RANGE_SQ..=MAX_NEG_RANGE_SQ).contains(&dist_sq) {
                            continue;
                        }
                        let dist = dist_sq.sqrt();
                        // Any measured surface above the ~15 deg ramp envelope counts as ground support.
                        let ramp_min_z = ground_z - 0.25 - 0.28 * (dist - 0.5).max(0.0);
                        let dz_i = dilated_z[sub_xy];
                        if dz_i != i16::MIN && (min_z + (dz_i as f64 + 0.5) * res) >= ramp_min_z {
                            continue;
                        }
                        let bit = 1u8 << tz;
                        let is_free = (fb & bit) != 0;
                        let is_occ = (ob & bit) != 0;
                        if (is_free && free_ok) || (is_occ && z_center < ramp_min_z) {
                            raw_drop[sub_xy] = 1;
                            raw_count += 1;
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
        self.neg_shadow.clear();
        for &(lx, ly) in &self.neg_list {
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
                if support_mask[sub_nxy] != 0 || mapped_z[sub_nxy] != i16::MIN {
                    break;
                }
                let ndist = (tx - robot_xy[0]).hypot(ty - robot_xy[1]);
                let ramp_min_z = ground_z - 0.25 - 0.28 * (ndist - 0.5).max(0.0);
                let dz_i = dilated_z[sub_nxy];
                if dz_i != i16::MIN && (min_z + (dz_i as f64 + 0.5) * res) >= ramp_min_z {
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
            let plane_words = plane.div_ceil(64);
            if self.neg_inflated_2d.len() < plane_words {
                self.neg_inflated_2d.resize(plane_words, 0);
            }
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

            #[cfg(target_endian = "little")]
            let byte_aligned = (plane & 7) == 0;
            #[cfg(not(target_endian = "little"))]
            let byte_aligned = false;

            if byte_aligned {
                #[cfg(target_endian = "little")]
                {
                    let slice_bytes = plane >> 3;
                    let src = &words_as_le_bytes(inf_2d)[..slice_bytes];
                    let chunks = slice_bytes >> 3;
                    let tail_start = chunks << 3;
                    for nz in inf_z0..=inf_z1 {
                        let dst = &mut inflated_out[nz * slice_bytes..(nz + 1) * slice_bytes];
                        for c in 0..chunks {
                            let off = c << 3;
                            let s = u64::from_le_bytes(src[off..off + 8].try_into().unwrap());
                            if s != 0 {
                                let d = u64::from_le_bytes(dst[off..off + 8].try_into().unwrap());
                                dst[off..off + 8].copy_from_slice(&(d | s).to_le_bytes());
                            }
                        }
                        for i in tail_start..slice_bytes {
                            dst[i] |= src[i];
                        }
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
            if self.scan_seq.saturating_sub(cell.last_scan) < min_age_scans {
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
            let dirs: [(isize, isize, isize); 6] = [
                (-1, 0, 0),
                (1, 0, 0),
                (0, -1, 0),
                (0, 1, 0),
                (0, 0, -1),
                (0, 0, 1),
            ];
            for (ddx, ddy, ddz) in dirs {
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
                let lfs = self.last_free_scan[np];
                if lfs > 0
                    && test_bit(&self.known_free_bits, np)
                    && !test_bit(&self.occupied_bits, np)
                    && self.scan_epoch_base + (lfs as u64) > cell.last_scan
                {
                    free_neighbors += 1;
                    if free_neighbors >= 2 {
                        break;
                    }
                }
            }
            if free_neighbors >= 2 {
                to_clear.push((lx, ly, lz, p));
            }
        }

        if to_clear.is_empty() {
            return 0;
        }
        for &(lx, ly, lz, p) in &to_clear {
            if test_bit(&self.occupied_bits, p) {
                clear_bit(&mut self.occupied_bits, p);
                self.occupied_count -= 1;
                self.hit_bounds.remove(&(p as u32));
                self.update_inflation(lx, ly, lz, -1);
            }
            // Return pruned cells to unknown instead of known-free so pruning cannot cascade.
            self.log_odds[p] = 0;
            self.last_free_scan[p] = 0;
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
        let max_r_sq = max_range_m * max_range_m;

        let mut out = Vec::new();
        for gy in gy0..=gy1 {
            let wy = (gy as f64 + 0.5) * col_res_m;
            let dy = wy - sensor_origin[1];
            if dy * dy > max_r_sq {
                continue;
            }
            let ly0 = (((gy as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[1]).max(0);
            let ly1 = ((((gy + 1) as f64 * col_res_m) / res).floor() as i32
                - 1
                - self.origin_cell[1])
                .min(self.sy as i32 - 1);
            if ly0 > ly1 {
                continue;
            }
            for gx in gx0..=gx1 {
                let wx = (gx as f64 + 0.5) * col_res_m;
                let dx = wx - sensor_origin[0];
                if dx * dx + dy * dy > max_r_sq {
                    continue;
                }
                let lx0 =
                    (((gx as f64 * col_res_m) / res).floor() as i32 - self.origin_cell[0]).max(0);
                let lx1 = ((((gx + 1) as f64 * col_res_m) / res).floor() as i32
                    - 1
                    - self.origin_cell[0])
                    .min(self.sx as i32 - 1);
                if lx0 > lx1 {
                    continue;
                }

                let mut blocked = false;
                let mut free_hits = 0usize;
                'band: for lz in z_clear_lo as usize..=z_clear_hi as usize {
                    let pz = wrap_add(self.ring[2], lz, self.sz) * self.plane_xy;
                    for ly in ly0 as usize..=ly1 as usize {
                        let row = pz + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                        for lx in lx0 as usize..=lx1 as usize {
                            let p = row + wrap_add(self.ring[0], lx, self.sx);
                            if test_bit(&self.occupied_bits, p) {
                                blocked = true;
                                break 'band;
                            }
                            if test_bit(&self.known_free_bits, p) {
                                free_hits += 1;
                            }
                        }
                    }
                }
                if blocked || free_hits < 12 {
                    continue;
                }

                // Only report finite live floor_z when measured floor hits exist in this column;
                // otherwise NaN tells mls_core to keep existing floor and never fabricate over pits.
                let mut floor_sum = 0.0_f64;
                let mut floor_cnt = 0usize;
                if z_floor_lo <= z_floor_hi {
                    for lz in z_floor_lo as usize..=z_floor_hi as usize {
                        let cz = ((self.origin_cell[2] + lz as i32) as f64 + 0.5) * res;
                        let pz = wrap_add(self.ring[2], lz, self.sz) * self.plane_xy;
                        for ly in ly0 as usize..=ly1 as usize {
                            let row = pz + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                            for lx in lx0 as usize..=lx1 as usize {
                                let p = row + wrap_add(self.ring[0], lx, self.sx);
                                if test_bit(&self.occupied_bits, p) {
                                    floor_sum += cz;
                                    floor_cnt += 1;
                                }
                            }
                        }
                    }
                }
                let floor_z = if floor_cnt >= 2 {
                    floor_sum / (floor_cnt as f64)
                } else {
                    f64::NAN
                };
                out.push([wx, wy, floor_z, clear_min_z, clear_max_z]);
            }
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
        let mut cols: HashMap<(i32, i32), (u32, f64, f64)> = HashMap::new();

        // Exclude unrefreshed transient trails from global pre-blocking while keeping them in
        // LocalObstacleMap for local collision avoidance.
        const MAX_LIVE_OBS_AGE_SCANS: u64 = 30;
        for (&phys_u32, cell) in &self.hit_bounds {
            let p = phys_u32 as usize;
            if !test_bit(&self.occupied_bits, p) {
                continue;
            }
            if self.scan_seq.saturating_sub(cell.last_scan) > MAX_LIVE_OBS_AGE_SCANS {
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
            if cz < z_lo || cz > z_hi {
                continue;
            }
            let dx = cx - sensor_origin[0];
            let dy = cy - sensor_origin[1];
            if dx * dx + dy * dy > max_r_sq {
                continue;
            }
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
