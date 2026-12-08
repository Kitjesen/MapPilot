//! Measured-band clearance, clearance departure, trajectory/B-spline
//! collision checks, dynamic prediction queries, and braking arcs.

use super::*;

impl ScanGrid {
    #[inline(always)]
    fn has_measured_storage(&self, bits: ScanBitmaps<'_>) -> bool {
        !bits.measured.is_empty() && bits.measured.len() == self.cell_count.div_ceil(8)
    }

    fn with_measured_band<R>(
        &self,
        measured: &[u8],
        z0: i32,
        z1: i32,
        f: impl FnOnce(&[u64], &[u64]) -> R,
    ) -> R {
        let mut cache = self.band_cache.borrow_mut();
        if let Some(hit_idx) = cache
            .slots
            .iter()
            .position(|e| e.valid && e.z0 == z0 && e.z1 == z1)
        {
            let entry = &cache.slots[hit_idx];
            return f(&entry.bits, &entry.boundary);
        }

        let slot_idx = cache.next;
        cache.next = (cache.next + 1) & 3;
        let stride_x = self.size_x as usize;
        let stride_y = self.size_y as usize;
        let plane_bits = stride_x * stride_y;
        let plane_words = plane_bits.div_ceil(64);

        let BandCacheState {
            ref mut slots,
            ref mut scratch,
            ..
        } = *cache;
        let slot = &mut slots[slot_idx];
        slot.z0 = z0;
        slot.z1 = z1;
        slot.valid = true;
        slot.bits.clear();
        slot.bits.resize(plane_words, 0);

        if plane_words == 0 || z0 > z1 || measured.is_empty() {
            slot.boundary.clear();
            slot.boundary.resize(plane_words, 0);
            return f(&slot.bits, &slot.boundary);
        }

        let src = measured;
        let src_bytes = src.len();
        let dst = &mut slot.bits;

        for z in z0..=z1 {
            let src_bit_start = (z as usize) * plane_bits;
            let byte_offset = src_bit_start >> 3;
            let bit_shift = (src_bit_start & 7) as u32;
            if bit_shift == 0 {
                let safe_words = if src_bytes >= byte_offset + 8 {
                    plane_words.min((src_bytes - byte_offset - 8) / 8 + 1)
                } else {
                    0
                };
                for w in 0..safe_words {
                    dst[w] |= load_le_u64(src, byte_offset + 8 * w);
                }
                for w in safe_words..plane_words {
                    let bits_in_word = 64usize.min(plane_bits - 64 * w);
                    let b_pos = byte_offset + 8 * w;
                    let n_bytes = (bits_in_word + 7) >> 3;
                    let mut word = 0u64;
                    for b in 0..n_bytes {
                        word |= (src[b_pos + b] as u64) << (8 * b);
                    }
                    dst[w] |= word;
                }
            } else {
                let inv_shift = 64 - bit_shift;
                let safe_words = if src_bytes >= byte_offset + 9 {
                    plane_words.min((src_bytes - byte_offset - 9) / 8 + 1)
                } else {
                    0
                };
                for w in 0..safe_words {
                    let b_pos = byte_offset + 8 * w;
                    let lo = load_le_u64(src, b_pos);
                    let hi = src[b_pos + 8] as u64;
                    dst[w] |= (lo >> bit_shift) | (hi << inv_shift);
                }
                for w in safe_words..plane_words {
                    let bits_in_word = 64usize.min(plane_bits - 64 * w);
                    let b_pos = byte_offset + 8 * w;
                    let n_bytes = ((bit_shift as usize) + bits_in_word + 7) >> 3;
                    let mut lo = 0u64;
                    let lo_bytes = 8usize.min(n_bytes);
                    for b in 0..lo_bytes {
                        lo |= (src[b_pos + b] as u64) << (8 * b);
                    }
                    let mut word = lo >> bit_shift;
                    if n_bytes == 9 {
                        word |= (src[b_pos + 8] as u64) << inv_shift;
                    }
                    dst[w] |= word;
                }
            }
        }

        let tail_bits = (plane_bits & 63) as u32;
        if tail_bits != 0 {
            dst[plane_words - 1] &= (1u64 << tail_bits) - 1;
        }

        slot.boundary.resize(plane_words, 0);
        if stride_x < 3 || stride_y < 3 {
            slot.boundary.copy_from_slice(dst);
            return f(&slot.bits, &slot.boundary);
        }

        scratch.resize(plane_words, 0);
        for w in 0..plane_words {
            let cur = dst[w];
            let left = (cur << 1) | if w > 0 { dst[w - 1] >> 63 } else { 0 };
            let right = (cur >> 1) | if w + 1 < plane_words { dst[w + 1] << 63 } else { 0 };
            scratch[w] = cur & left & right;
        }
        for y in 0..stride_y {
            let b0 = y * stride_x;
            scratch[b0 >> 6] &= !(1u64 << (b0 & 63));
            let b1 = b0 + stride_x - 1;
            scratch[b1 >> 6] &= !(1u64 << (b1 & 63));
        }

        let min_bit = stride_x;
        let max_bit = plane_bits - stride_x;
        let signed_stride_x = stride_x as i64;
        for w in 0..plane_words {
            let base = w << 6;
            let cur = scratch[w];
            if cur == 0 || base + 64 <= min_bit || base >= max_bit {
                slot.boundary[w] = dst[w];
                continue;
            }
            let mut valid_mask = !0u64;
            if base < min_bit {
                valid_mask &= (!0u64) << ((min_bit - base) as u32);
            }
            if base + 64 > max_bit {
                valid_mask &= (1u64 << ((max_bit - base) as u32)) - 1;
            }
            let s_base = base as i64;
            let up = read_word_at_signed_bit(scratch, plane_bits, s_base - signed_stride_x);
            let down = read_word_at_signed_bit(scratch, plane_bits, s_base + signed_stride_x);
            let interior = cur & up & down & valid_mask;
            slot.boundary[w] = dst[w] & !interior;
        }

        f(&slot.bits, &slot.boundary)
    }

    pub fn measured_cylinder_clearance(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        mut yaw: f64,
    ) -> f64 {
        if !self.valid
            || !self.check_obstacle
            || self.body.is_some()
            || self.cylinder_radius <= 0.0
            || !self.has_measured_storage(bits)
            || !finite_vec3(center)
            || !yaw.is_finite()
        {
            return -1.0;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
        }

        let grid_center = self.to_grid_point(center);
        let grid_yaw = yaw + self.grid_from_planning_yaw;
        let ox = self.cylinder_offset * grid_yaw.cos();
        let oy = self.cylinder_offset * grid_yaw.sin();

        let res = self.resolution;
        let half_res = 0.5 * res;
        let search_r = self.cylinder_radius + res;
        let stride_x = self.size_x as usize;

        let mut min_dist_sq = f64::INFINITY;
        for sign in [1.0_f64, -1.0_f64] {
            let cyl = [
                grid_center[0] + sign * ox,
                grid_center[1] + sign * oy,
                grid_center[2],
            ];
            if self.occupied_grid_state(bits, cyl) < 0 {
                return -1.0;
            }

            let x0 = 0.max(self.axes[0].index(cyl[0] - search_r) as i32);
            let x1 = (self.size_x - 1).min(self.axes[0].index(cyl[0] + search_r) as i32);
            let y0 = 0.max(self.axes[1].index(cyl[1] - search_r) as i32);
            let y1 = (self.size_y - 1).min(self.axes[1].index(cyl[1] + search_r) as i32);
            let z0 = 0.max(self.axes[2].index(cyl[2] - self.clearance_below - half_res) as i32);
            let z1 = (self.size_z - 1)
                .min(self.axes[2].index(cyl[2] + self.clearance_above + half_res) as i32);

            if x0 <= x1 && y0 <= y1 && z0 <= z1 {
                let cyl_x = self.axes[0].index(cyl[0]) as i32;
                let cyl_y = self.axes[1].index(cyl[1]) as i32;
                let hit_zero = self.with_measured_band(bits.measured, z0, z1, |full_mask, bnd_mask| {
                    let cx0 = x0.max(cyl_x - 1);
                    let cx1 = x1.min(cyl_x + 1);
                    let cy0 = y0.max(cyl_y - 1);
                    let cy1 = y1.min(cyl_y + 1);
                    for y in cy0..=cy1 {
                        let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                        let dy = 0.0_f64.max((cyl[1] - vy).abs() - half_res);
                        let dy_sq = dy * dy;
                        if dy_sq >= min_dist_sq {
                            continue;
                        }
                        let row_base = (y as usize) * stride_x;
                        for x in cx0..=cx1 {
                            let bit_idx = row_base + (x as usize);
                            if (full_mask[bit_idx >> 6] & (1u64 << (bit_idx & 63))) == 0 {
                                continue;
                            }
                            let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                            let dx = 0.0_f64.max((cyl[0] - vx).abs() - half_res);
                            let dist_sq = dx * dx + dy_sq;
                            if dist_sq < min_dist_sq {
                                min_dist_sq = dist_sq;
                                if min_dist_sq <= 0.0 {
                                    return true;
                                }
                            }
                        }
                    }

                    let scan_row = |y: i32, min_sq: &mut f64| -> bool {
                        let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                        let dy = 0.0_f64.max((cyl[1] - vy).abs() - half_res);
                        let dy_sq = dy * dy;
                        if dy_sq >= *min_sq {
                            return false;
                        }
                        let row_base = (y as usize) * stride_x;
                        let bit_begin = row_base + (x0 as usize);
                        let bit_end = row_base + (x1 as usize) + 1;
                        let mut word_idx = bit_begin >> 6;
                        let last_word_idx = (bit_end - 1) >> 6;
                        while word_idx <= last_word_idx {
                            let mut word = bnd_mask[word_idx];
                            if word != 0 {
                                let word_bit_base = word_idx << 6;
                                if word_bit_base < bit_begin {
                                    word &= (!0u64) << ((bit_begin - word_bit_base) as u32);
                                }
                                if word_bit_base + 64 > bit_end {
                                    let keep = (bit_end - word_bit_base) as u32;
                                    word &= (1u64 << keep) - 1;
                                }
                                while word != 0 {
                                    let bit = word.trailing_zeros() as usize;
                                    word &= word - 1;
                                    let x = ((word_bit_base + bit) - row_base) as i32;
                                    let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                                    let dx = 0.0_f64.max((cyl[0] - vx).abs() - half_res);
                                    let dist_sq = dx * dx + dy_sq;
                                    if dist_sq < *min_sq {
                                        *min_sq = dist_sq;
                                        if *min_sq <= 0.0 {
                                            return true;
                                        }
                                    }
                                }
                            }
                            word_idx += 1;
                        }
                        true
                    };

                    let y_mid = cyl_y.clamp(y0, y1);
                    let _ = scan_row(y_mid, &mut min_dist_sq);
                    if min_dist_sq <= 0.0 {
                        return true;
                    }
                    let mut up_active = true;
                    let mut down_active = true;
                    let mut offset = 1i32;
                    while up_active || down_active {
                        if up_active {
                            let y_up = y_mid + offset;
                            if y_up > y1 || !scan_row(y_up, &mut min_dist_sq) {
                                up_active = false;
                            } else if min_dist_sq <= 0.0 {
                                return true;
                            }
                        }
                        if down_active {
                            let y_down = y_mid - offset;
                            if y_down < y0 || !scan_row(y_down, &mut min_dist_sq) {
                                down_active = false;
                            } else if min_dist_sq <= 0.0 {
                                return true;
                            }
                        }
                        offset += 1;
                    }
                    false
                });
                if hit_zero {
                    return 0.0;
                }
            }
            if self.cylinder_offset == 0.0 {
                break;
            }
        }
        min_dist_sq.sqrt()
    }

    pub fn measured_clearance_hits(
        &self,
        bits: ScanBitmaps<'_>,
        center: [f64; 3],
        mut yaw: f64,
        clearance_m: f64,
        hits: &mut [LtScanClearanceSample; 4],
    ) -> i32 {
        let has_measured = self.has_measured_storage(bits);
        let has_no_go = !self.no_go_boxes.is_empty();
        if !self.valid
            || (!self.check_obstacle && !has_no_go)
            || self.body.is_some()
            || self.cylinder_radius <= 0.0
            || !clearance_m.is_finite()
            || clearance_m <= 0.0
            || (!has_measured && !has_no_go)
            || !finite_vec3(center)
            || !yaw.is_finite()
        {
            return 0;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
        }

        let c = self.grid_from_planning_cos;
        let s = self.grid_from_planning_sin;
        let grid_center = self.to_grid_point(center);
        let grid_yaw = yaw + self.grid_from_planning_yaw;
        let ox = self.cylinder_offset * grid_yaw.cos();
        let oy = self.cylinder_offset * grid_yaw.sin();

        let res = self.resolution;
        let half_res = 0.5 * res;
        let search_r = self.cylinder_radius + clearance_m;
        let search_r_sq = search_r * search_r;
        let stride_x = self.size_x as usize;

        #[derive(Clone, Copy)]
        struct OctantHit {
            dist_sq: f64,
            rx: f64,
            ry: f64,
        }
        impl Default for OctantHit {
            fn default() -> Self {
                Self {
                    dist_sq: f64::INFINITY,
                    rx: 0.0,
                    ry: 0.0,
                }
            }
        }

        let mut count = 0usize;
        for sign in [1.0_f64, -1.0_f64] {
            let cyl = [
                grid_center[0] + sign * ox,
                grid_center[1] + sign * oy,
                grid_center[2],
            ];
            let mut octants = [OctantHit::default(); 8];
            let mut inside_occupied = false;

            if has_measured && self.check_obstacle && self.occupied_grid_state(bits, cyl) >= 0 {
                let x0 = 0.max(self.axes[0].index(cyl[0] - search_r) as i32);
                let x1 = (self.size_x - 1).min(self.axes[0].index(cyl[0] + search_r) as i32);
                let y0 = 0.max(self.axes[1].index(cyl[1] - search_r) as i32);
                let y1 = (self.size_y - 1).min(self.axes[1].index(cyl[1] + search_r) as i32);
                let z0 = 0.max(self.axes[2].index(cyl[2] - self.clearance_below - half_res) as i32);
                let z1 = (self.size_z - 1)
                    .min(self.axes[2].index(cyl[2] + self.clearance_above + half_res) as i32);

                if x0 <= x1 && y0 <= y1 && z0 <= z1 {
                    let cyl_x = self.axes[0].index(cyl[0]) as i32;
                    let cyl_y = self.axes[1].index(cyl[1]) as i32;
                    self.with_measured_band(bits.measured, z0, z1, |full_mask, bnd_mask| {
                        let cx0 = x0.max(cyl_x - 1);
                        let cx1 = x1.min(cyl_x + 1);
                        let cy0 = y0.max(cyl_y - 1);
                        let cy1 = y1.min(cyl_y + 1);
                        for y in cy0..=cy1 {
                            if inside_occupied {
                                break;
                            }
                            let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                            let cy_clamped = cyl[1].clamp(vy - half_res, vy + half_res);
                            let ry = cyl[1] - cy_clamped;
                            let ry_sq = ry * ry;
                            if ry_sq >= search_r_sq {
                                continue;
                            }
                            let row_base = (y as usize) * stride_x;
                            for x in cx0..=cx1 {
                                let bit_idx = row_base + (x as usize);
                                if (full_mask[bit_idx >> 6] & (1u64 << (bit_idx & 63))) == 0 {
                                    continue;
                                }
                                let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                                let cx_clamped = cyl[0].clamp(vx - half_res, vx + half_res);
                                let rx = cyl[0] - cx_clamped;
                                let dist_sq = rx * rx + ry_sq;
                                if dist_sq <= 1e-12 {
                                    inside_occupied = true;
                                    break;
                                }
                                if dist_sq < search_r_sq {
                                    let oct = (if ry < 0.0 { 4 } else { 0 })
                                        | (if rx < 0.0 { 2 } else { 0 })
                                        | (if ry.abs() > rx.abs() { 1 } else { 0 });
                                    if dist_sq < octants[oct].dist_sq {
                                        octants[oct] = OctantHit { dist_sq, rx, ry };
                                    }
                                }
                            }
                        }

                        for y in y0..=y1 {
                            if inside_occupied {
                                break;
                            }
                            let vy = self.aabb_min[1] + ((y as f64) + 0.5) * res;
                            let cy_clamped = cyl[1].clamp(vy - half_res, vy + half_res);
                            let ry = cyl[1] - cy_clamped;
                            let ry_sq = ry * ry;
                            if ry_sq >= search_r_sq {
                                continue;
                            }
                            let row_base = (y as usize) * stride_x;
                            let bit_begin = row_base + (x0 as usize);
                            let bit_end = row_base + (x1 as usize) + 1;
                            let mut word_idx = bit_begin >> 6;
                            let last_word_idx = (bit_end - 1) >> 6;
                            while word_idx <= last_word_idx && !inside_occupied {
                                let mut word = bnd_mask[word_idx];
                                if word != 0 {
                                    let word_bit_base = word_idx << 6;
                                    if word_bit_base < bit_begin {
                                        word &= (!0u64) << ((bit_begin - word_bit_base) as u32);
                                    }
                                    if word_bit_base + 64 > bit_end {
                                        let keep = (bit_end - word_bit_base) as u32;
                                        word &= (1u64 << keep) - 1;
                                    }
                                    while word != 0 {
                                        let bit = word.trailing_zeros() as usize;
                                        word &= word - 1;
                                        let x = ((word_bit_base + bit) - row_base) as i32;
                                        let vx = self.aabb_min[0] + ((x as f64) + 0.5) * res;
                                        let cx_clamped = cyl[0].clamp(vx - half_res, vx + half_res);
                                        let rx = cyl[0] - cx_clamped;
                                        let dist_sq = rx * rx + ry_sq;
                                        if dist_sq <= 1e-12 {
                                            inside_occupied = true;
                                            break;
                                        }
                                        if dist_sq < search_r_sq {
                                            let oct = (if ry < 0.0 { 4 } else { 0 })
                                                | (if rx < 0.0 { 2 } else { 0 })
                                                | (if ry.abs() > rx.abs() { 1 } else { 0 });
                                            if dist_sq < octants[oct].dist_sq {
                                                octants[oct] = OctantHit { dist_sq, rx, ry };
                                            }
                                        }
                                    }
                                }
                                word_idx += 1;
                            }
                        }
                    });
                }
            }

            if has_no_go && !inside_occupied {
                for region in &self.no_go_boxes {
                    if cyl[2] + self.clearance_above < region.min[2]
                        || cyl[2] - self.clearance_below > region.max[2]
                    {
                        continue;
                    }
                    let cx_clamped = cyl[0].clamp(region.min[0], region.max[0]);
                    let cy_clamped = cyl[1].clamp(region.min[1], region.max[1]);
                    let rx = cyl[0] - cx_clamped;
                    let ry = cyl[1] - cy_clamped;
                    let dist_sq = rx * rx + ry * ry;
                    if dist_sq <= 1e-12 {
                        inside_occupied = true;
                        break;
                    }
                    if dist_sq < search_r_sq {
                        let oct = (if ry < 0.0 { 4 } else { 0 })
                            | (if rx < 0.0 { 2 } else { 0 })
                            | (if ry.abs() > rx.abs() { 1 } else { 0 });
                        if dist_sq < octants[oct].dist_sq {
                            octants[oct] = OctantHit { dist_sq, rx, ry };
                        }
                    }
                }
            }

            if inside_occupied {
                if self.cylinder_offset == 0.0 {
                    break;
                }
                continue;
            }

            let mut best1: Option<usize> = None;
            let mut best1_sq = f64::INFINITY;
            for (k, oct) in octants.iter().enumerate() {
                if oct.dist_sq < best1_sq {
                    best1_sq = oct.dist_sq;
                    best1 = Some(k);
                }
            }
            if let Some(b1) = best1 {
                let h1 = octants[b1];
                let d1 = h1.dist_sq.sqrt();
                let ngx1 = h1.rx / d1;
                let ngy1 = h1.ry / d1;
                hits[count] = LtScanClearanceSample {
                    distance_m: d1 - self.cylinder_radius,
                    normal_x: c * ngx1 + s * ngy1,
                    normal_y: -s * ngx1 + c * ngy1,
                };
                count += 1;

                let mut best2: Option<usize> = None;
                let mut best2_sq = f64::INFINITY;
                for (k, hk) in octants.iter().enumerate() {
                    if k == b1 || !hk.dist_sq.is_finite() || hk.dist_sq >= best2_sq {
                        continue;
                    }
                    if hk.rx * ngx1 + hk.ry * ngy1 <= 1e-6 {
                        best2_sq = hk.dist_sq;
                        best2 = Some(k);
                    }
                }
                if let Some(b2) = best2 {
                    let h2 = octants[b2];
                    let d2 = h2.dist_sq.sqrt();
                    let ngx2 = h2.rx / d2;
                    let ngy2 = h2.ry / d2;
                    hits[count] = LtScanClearanceSample {
                        distance_m: d2 - self.cylinder_radius,
                        normal_x: c * ngx2 + s * ngy2,
                        normal_y: -s * ngx2 + c * ngy2,
                    };
                    count += 1;
                }
            }

            if self.cylinder_offset == 0.0 {
                break;
            }
        }
        count as i32
    }

    pub fn begin_clearance_departure(
        &self,
        bits: ScanBitmaps<'_>,
        position: [f64; 3],
        mut yaw: f64,
        start_ahead_s: f64,
        check_predictions: bool,
        preview_yaw: Option<f64>,
    ) -> Option<LtScanClearanceDeparture> {
        if !self.allow_boundary_departure
            || self.body.is_some()
            || !self.valid
            || !self.check_obstacle
            || self.cylinder_radius <= 0.0
        {
            return None;
        }
        if let Some(&last_yaw) = self.body_headings.last() {
            yaw = last_yaw;
        }
        if self.no_go_pose(position, yaw, 0.0) {
            return None;
        }
        if check_predictions
            && self.timed_prediction_intersects(
                position,
                yaw,
                position,
                yaw,
                start_ahead_s,
                start_ahead_s,
                true,
            )
        {
            return None;
        }
        let d0 = self.measured_cylinder_clearance(bits, position, yaw);
        if !d0.is_finite() || d0 < 0.0 || d0 > self.cylinder_radius + self.resolution {
            return None;
        }
        let floor_m = (0.5 * self.cylinder_radius).max(self.resolution);
        if d0 < floor_m {
            return None;
        }

        let mut dep = LtScanClearanceDeparture {
            origin: position,
            current_yaw: yaw,
            min_clearance_m: floor_m.max(d0 - self.resolution),
            max_distance_m: 0.5_f64.max(1.5 * self.cylinder_radius + self.cylinder_offset),
            preview_yaw: preview_yaw.unwrap_or(0.0),
            has_preview_yaw: if preview_yaw.is_some() { 1 } else { 0 },
            can_start: 0,
            started: 1,
            active: 1,
        };

        if self.body_headings.is_empty() {
            if let Some(pyaw) = preview_yaw {
                if pyaw.is_finite() {
                    let yaw_error = normalize_angle(pyaw - yaw);
                    if yaw_error.abs() > self.heading_align_threshold_rad {
                        let release_yaw = normalize_angle(
                            pyaw - self.heading_align_threshold_rad.copysign(yaw_error),
                        );
                        if !self.clearance_departure_step(
                            bits,
                            &mut dep,
                            position,
                            yaw,
                            position,
                            release_yaw,
                            start_ahead_s,
                            start_ahead_s,
                            check_predictions,
                        ) {
                            return None;
                        }
                    }
                }
            }
        }
        Some(dep)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn clearance_departure_step(
        &self,
        bits: ScanBitmaps<'_>,
        dep: &mut LtScanClearanceDeparture,
        start: [f64; 3],
        _start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
    ) -> bool {
        if dep.active == 0 || !self.valid || self.body.is_some() {
            return false;
        }
        if distance_2d(dep.origin, end) > dep.max_distance_m {
            return false;
        }
        if (end[2] - dep.origin[2]).abs() > 0.15_f64.max(self.resolution) {
            return false;
        }

        let dt = 0.0_f64.max(end_ahead_s - start_ahead_s);
        let target_yaw = self.body_headings.last().copied().unwrap_or(end_yaw);
        let yaw_from = dep.current_yaw;
        let yaw_error = normalize_angle(target_yaw - yaw_from);
        let max_turn = self.max_departure_yaw_rate_rad_s * dt;
        let yaw_delta = if dt > 0.0 && yaw_error.abs() > max_turn {
            max_turn.copysign(yaw_error)
        } else {
            yaw_error
        };
        let yaw_to = normalize_angle(yaw_from + yaw_delta);

        if self.no_go_sweep(start, yaw_from, end, yaw_to) {
            return false;
        }
        if check_predictions
            && self.timed_prediction_intersects(
                start,
                yaw_from,
                end,
                yaw_to,
                start_ahead_s,
                end_ahead_s,
                true,
            )
        {
            return false;
        }
        let step_travel =
            (end[0] - start[0]).hypot(end[1] - start[1]) + self.cylinder_offset * yaw_delta.abs();
        let samples = 1.max((step_travel / (0.5 * self.resolution)).ceil() as i32);
        let half_step_pad = 0.5 * step_travel / (samples as f64);
        let required_clearance = dep.min_clearance_m + half_step_pad;
        for i in 0..samples {
            let t = ((i as f64) + 0.5) / (samples as f64);
            let sample_pos = [
                start[0] + t * (end[0] - start[0]),
                start[1] + t * (end[1] - start[1]),
                start[2] + t * (end[2] - start[2]),
            ];
            let sample_yaw = yaw_from + t * yaw_delta;
            if self.measured_cylinder_clearance(bits, sample_pos, sample_yaw) < required_clearance {
                return false;
            }
        }
        dep.current_yaw = yaw_to;
        true
    }

    #[allow(clippy::too_many_arguments)]
    pub fn apply_clearance_departure(
        &self,
        bits: ScanBitmaps<'_>,
        state: i32,
        dep: &mut LtScanClearanceDeparture,
        start: [f64; 3],
        start_yaw: f64,
        end: [f64; 3],
        end_yaw: f64,
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
    ) -> i32 {
        let allow_start = dep.can_start != 0;
        dep.can_start = 0;
        if state == 0 {
            dep.active = 0;
            if dep.started != 0 {
                if self.cylinder_offset <= 0.0 || distance_2d(dep.origin, end) > dep.max_distance_m {
                    dep.started = 0;
                } else {
                    let dt = 0.0_f64.max(end_ahead_s - start_ahead_s);
                    let target_yaw = self.body_headings.last().copied().unwrap_or(end_yaw);
                    let yaw_error = normalize_angle(target_yaw - dep.current_yaw);
                    let max_turn = self.max_departure_yaw_rate_rad_s * dt;
                    let yaw_delta = if dt > 0.0 && yaw_error.abs() > max_turn {
                        max_turn.copysign(yaw_error)
                    } else {
                        yaw_error
                    };
                    dep.current_yaw = normalize_angle(dep.current_yaw + yaw_delta);
                }
            }
            return 0;
        }
        if state < 0 {
            return state;
        }
        if allow_start && dep.started == 0 {
            let preview = if dep.has_preview_yaw != 0 {
                Some(dep.preview_yaw)
            } else {
                None
            };
            if let Some(started) = self.begin_clearance_departure(
                bits,
                start,
                start_yaw,
                start_ahead_s,
                check_predictions,
                preview,
            ) {
                *dep = started;
            }
        } else if dep.active == 0
            && dep.started != 0
            && self.allow_boundary_departure
            && self.body.is_none()
            && self.valid
            && self.check_obstacle
            && (allow_start || self.cylinder_offset > 0.0)
        {
            dep.active = 1;
        }
        if dep.active != 0
            && self.clearance_departure_step(
                bits,
                dep,
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                check_predictions,
            )
        {
            return 0;
        }
        dep.active = 0;
        state
    }

    #[allow(clippy::too_many_arguments)]
    pub fn trajectory_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
        previous_heading: Option<&mut Option<f64>>,
        departure: Option<&mut LtScanClearanceDeparture>,
    ) -> i32 {
        let mut local_cache = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        self.trajectory_occupancy_step(
            bits,
            start,
            velocity,
            end,
            end_velocity,
            start_ahead_s,
            end_ahead_s,
            check_predictions,
            previous_heading,
            departure,
            None,
            local_cache.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
        .0
    }

    #[allow(clippy::too_many_arguments)]
    fn trajectory_occupancy_step(
        &self,
        bits: ScanBitmaps<'_>,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_ahead_s: f64,
        end_ahead_s: f64,
        check_predictions: bool,
        previous_heading: Option<&mut Option<f64>>,
        departure: Option<&mut LtScanClearanceDeparture>,
        prev_clear_end: Option<([f64; 3], f64)>,
        mut surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> (i32, Option<([f64; 3], f64)>) {
        if !self.valid
            || !start_ahead_s.is_finite()
            || !end_ahead_s.is_finite()
            || start_ahead_s < 0.0
            || end_ahead_s < start_ahead_s
        {
            return (-1, None);
        }
        let heading = |v: [f64; 3], prev_yaw: f64| -> f64 {
            if v[0].hypot(v[1]) <= 0.03 {
                prev_yaw
            } else {
                v[1].atan2(v[0])
            }
        };
        let known_yaw = match previous_heading.as_deref() {
            Some(Some(y)) => *y,
            _ => self.robot_yaw,
        };
        let mut start_yaw = if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
            self.robot_yaw
        } else {
            heading(velocity, known_yaw)
        };
        let mut end_yaw = heading(end_velocity, start_yaw);
        if let Some(&target_yaw) = self.body_headings.last() {
            if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
                let (alignment, _) = self.measured_segment_occupancy_step(
                    bits,
                    start,
                    self.robot_yaw,
                    start,
                    target_yaw,
                    true,
                    false,
                    surface_cache.as_deref_mut(),
                );
                if alignment != 0 {
                    return (alignment, None);
                }
            }
            start_yaw = target_yaw;
            end_yaw = target_yaw;
        }
        if let Some(prev) = previous_heading {
            *prev = Some(end_yaw);
        }
        if self.check_obstacle
            && check_predictions
            && self.timed_prediction_intersects(
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                true,
            )
        {
            return (1, None);
        }
        let skip_start_pose = start_ahead_s > 1e-9
            && prev_clear_end.is_some_and(|(p, y)| p == start && y == start_yaw);
        let (state, end_clean) = self.measured_segment_occupancy_step(
            bits,
            start,
            start_yaw,
            end,
            end_yaw,
            false,
            skip_start_pose,
            surface_cache,
        );
        let next_clear_end = if state == 0 && end_clean {
            Some((end, end_yaw))
        } else {
            None
        };
        let final_state = match departure {
            None => state,
            Some(dep) => self.apply_clearance_departure(
                bits,
                state,
                dep,
                start,
                start_yaw,
                end,
                end_yaw,
                start_ahead_s,
                end_ahead_s,
                check_predictions,
            ),
        };
        (
            final_state,
            if final_state == 0 {
                next_clear_end
            } else {
                None
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn check_bspline_trajectory(
        &self,
        bits: ScanBitmaps<'_>,
        pos_traj: ScanBspline3d<'_>,
        vel_traj: ScanBspline3d<'_>,
        start_time: f64,
        end_time: f64,
        dt: f64,
        two_thirds_time: f64,
        check_two_thirds_stop: bool,
        check_predictions: bool,
        dynamic_emergency_horizon_s: f64,
        mut departure: Option<&mut LtScanClearanceDeparture>,
    ) -> LtScanBsplineCheckResult {
        let invalid = LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_INVALID,
            hit_time_s: 0.0,
            hit_static_checked: 0,
        };
        if !self.valid
            || !start_time.is_finite()
            || !end_time.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
            || (check_two_thirds_stop && !two_thirds_time.is_finite())
            || (check_predictions && dynamic_emergency_horizon_s.is_nan())
        {
            return invalid;
        }
        if start_time >= end_time {
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
                hit_time_s: 0.0,
                hit_static_checked: 0,
            };
        }

        let classify_dynamic = check_predictions && dynamic_emergency_horizon_s >= 0.0;
        let has_preds = !self.predictions.is_empty();
        let mut surface_cache = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        let mut cache_slice = surface_cache.as_mut().map(PartSurfaceCache::as_mut_slice);

        let mut heading: Option<f64> = None;
        let mut prev_clear_end: Option<([f64; 3], f64)> = None;
        let mut position = pos_traj.eval_t(start_time);
        let mut velocity = vel_traj.eval_t(start_time);
        let mut time = start_time;

        while time < end_time {
            if check_two_thirds_stop
                && departure.as_deref().is_none_or(|d| d.active == 0)
                && time >= two_thirds_time
            {
                break;
            }
            let next_time = (time + dt).min(end_time);
            let next_pos = pos_traj.eval_t(next_time);
            let next_vel = vel_traj.eval_t(next_time);
            let start_ahead_s = time - start_time;
            let end_ahead_s = next_time - start_time;

            let step_check_preds = if !check_predictions || !has_preds {
                false
            } else if classify_dynamic {
                start_ahead_s < dynamic_emergency_horizon_s
            } else {
                true
            };

            let prev_heading = heading;
            let prev_departure = departure.as_deref().copied();

            let (state, next_clear) = self.trajectory_occupancy_step(
                bits,
                position,
                velocity,
                next_pos,
                next_vel,
                start_ahead_s,
                end_ahead_s,
                step_check_preds,
                Some(&mut heading),
                departure.as_deref_mut(),
                prev_clear_end,
                cache_slice.as_deref_mut(),
            );

            if state == 0 {
                prev_clear_end = next_clear;
                position = next_pos;
                velocity = next_vel;
                let stepped = time + dt;
                if stepped <= time {
                    break;
                }
                time = stepped;
                continue;
            }

            if !step_check_preds {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                    hit_time_s: time,
                    hit_static_checked: 1,
                };
            }

            if !classify_dynamic {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                    hit_time_s: time,
                    hit_static_checked: 0,
                };
            }

            let mut static_heading = prev_heading;
            let mut static_departure = prev_departure;
            let (static_state, _) = self.trajectory_occupancy_step(
                bits,
                position,
                velocity,
                next_pos,
                next_vel,
                start_ahead_s,
                end_ahead_s,
                false,
                Some(&mut static_heading),
                static_departure.as_mut(),
                prev_clear_end,
                cache_slice.as_deref_mut(),
            );
            if static_state == 0 {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_DYNAMIC,
                    hit_time_s: time,
                    hit_static_checked: 1,
                };
            }
            if let (Some(dep_out), Some(s_dep)) = (departure.as_deref_mut(), static_departure) {
                *dep_out = s_dep;
            }
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                hit_time_s: time,
                hit_static_checked: 1,
            };
        }

        LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
            hit_time_s: 0.0,
            hit_static_checked: 0,
        }
    }

    pub fn bspline_prediction_intersects(
        &self,
        pos_traj: ScanBspline3d<'_>,
        vel_traj: ScanBspline3d<'_>,
        start_time: f64,
        end_time: f64,
        dt: f64,
    ) -> bool {
        if !self.valid
            || !self.check_obstacle
            || self.predictions.is_empty()
            || !start_time.is_finite()
            || !end_time.is_finite()
            || !dt.is_finite()
            || dt <= 0.0
            || start_time >= end_time
        {
            return false;
        }
        let mut heading: Option<f64> = None;
        let mut position = pos_traj.eval_t(start_time);
        let mut velocity = vel_traj.eval_t(start_time);
        let mut time = start_time;
        while time < end_time {
            let next_time = (time + dt).min(end_time);
            let next_pos = pos_traj.eval_t(next_time);
            let next_vel = vel_traj.eval_t(next_time);
            if self.trajectory_prediction_intersects(
                position,
                velocity,
                next_pos,
                next_vel,
                time - start_time,
                next_time - start_time,
                Some(&mut heading),
            ) {
                return true;
            }
            position = next_pos;
            velocity = next_vel;
            let stepped = time + dt;
            if stepped <= time {
                break;
            }
            time = stepped;
        }
        false
    }

    #[allow(clippy::too_many_arguments)]
    pub fn trajectory_prediction_intersects(
        &self,
        start: [f64; 3],
        velocity: [f64; 3],
        end: [f64; 3],
        end_velocity: [f64; 3],
        start_ahead_s: f64,
        end_ahead_s: f64,
        previous_heading: Option<&mut Option<f64>>,
    ) -> bool {
        if !self.valid
            || !self.check_obstacle
            || self.predictions.is_empty()
            || !start_ahead_s.is_finite()
            || !end_ahead_s.is_finite()
            || start_ahead_s < 0.0
            || end_ahead_s < start_ahead_s
        {
            return false;
        }
        let heading = |v: [f64; 3], prev_yaw: f64| -> f64 {
            if v[0].hypot(v[1]) <= 0.03 {
                prev_yaw
            } else {
                v[1].atan2(v[0])
            }
        };
        let known_yaw = match previous_heading.as_deref() {
            Some(Some(y)) => *y,
            _ => self.robot_yaw,
        };
        let start_yaw = if start_ahead_s <= 1e-9 && self.at_robot_position(start) {
            self.robot_yaw
        } else {
            heading(velocity, known_yaw)
        };
        let end_yaw = heading(end_velocity, start_yaw);
        if let Some(prev) = previous_heading {
            *prev = Some(self.body_headings.last().copied().unwrap_or(end_yaw));
        }
        self.timed_prediction_intersects(
            start,
            start_yaw,
            end,
            end_yaw,
            start_ahead_s,
            end_ahead_s,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn braking_occupancy_cached(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
        mut part_surface_cache: Option<&mut [Option<LtNavTerrainSurface>]>,
    ) -> i32 {
        if !vx.is_finite()
            || !vy.is_finite()
            || !wz.is_finite()
            || !body_yaw.is_finite()
            || !reaction_s.is_finite()
            || reaction_s < 0.0
            || !linear_decel.is_finite()
            || linear_decel <= 0.0
            || !yaw_decel.is_finite()
            || yaw_decel <= 0.0
            || !self.valid
        {
            return -1;
        }
        let speed = vx.hypot(vy);
        if let Some(body) = self.body.as_ref() {
            if speed == 0.0 && wz == 0.0 && self.predictions.is_empty() {
                return self.body_pose_occupancy_impl(
                    bits,
                    body,
                    body_pos,
                    body_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    0.0,
                    &[],
                    None,
                    part_surface_cache,
                );
            }
        }
        let stop_time = (speed / linear_decel).max(wz.abs() / yaw_decel);
        let duration = reaction_s + stop_time;
        let effective_duration = reaction_s + 0.5 * stop_time;
        let swept_length = (speed + self.cylinder_offset * wz.abs()) * effective_duration;

        let res = self.effective_resolution();
        let mut braking_surface: Option<LtNavTerrainSurface> = None;
        let mut braking_origin_height = 0.0_f64;
        if let (Some(body), Some(terrain)) = (self.body.as_ref(), self.terrain.as_deref()) {
            let body_in_grid = self.to_grid_point(body_pos);
            let current = LtNavPose {
                position: LtNavVec3 {
                    x: body_in_grid[0],
                    y: body_in_grid[1],
                    z: body_in_grid[2],
                },
                yaw: body_yaw + self.grid_from_planning_yaw,
            };
            let nom_z = body::nominal_ground_height(&body.parts, &current);
            braking_surface = terrain.fit_surface(
                LtNavVec3 {
                    x: body_in_grid[0],
                    y: body_in_grid[1],
                    z: nom_z,
                },
                res + 0.03,
                2.0 * res,
                false,
            );
            if let Some(surf) = braking_surface.as_ref() {
                braking_origin_height =
                    body::terrain_surface_height_at(surf, body_in_grid[0], body_in_grid[1]);
            }
        }

        let body_point_speed = if let Some(body) = self.body.as_ref() {
            let slope = match braking_surface.as_ref() {
                Some(surf) => surf.normal.x.hypot(surf.normal.y) / surf.normal.z,
                None => 0.0,
            };
            speed * (1.0_f64).hypot(slope) + body.sweep_radius * wz.abs()
        } else {
            0.0
        };

        let spatial_sampling = self.body.is_some() && self.predictions.is_empty();
        let sampling_distance = if self.body.is_some() {
            body_point_speed * if spatial_sampling { effective_duration } else { duration }
        } else {
            swept_length
        };
        let sampling_spacing = if self.body.is_some() {
            BODY_SWEEP_SPACING_M.min(0.25 * res)
        } else {
            0.5 * res
        };
        let samples = 1.max(
            (sampling_distance / sampling_spacing)
                .max(wz.abs() * effective_duration / 0.05)
                .max(if spatial_sampling { 0.0 } else { duration / 0.01 })
                .ceil() as i32,
        );

        let body_cos = body_yaw.cos();
        let body_sin = body_yaw.sin();
        let pose_at = |time: f64| -> ([f64; 3], f64) {
            let angle = wz * time;
            let (mut x, mut y) = (vx * time, vy * time);
            if wz.abs() > 1e-6 {
                x = (vx * angle.sin() + vy * (angle.cos() - 1.0)) / wz;
                y = (vx * (1.0 - angle.cos()) + vy * angle.sin()) / wz;
            }
            let mut pred_pos = [
                body_pos[0] + body_cos * x - body_sin * y,
                body_pos[1] + body_sin * x + body_cos * y,
                body_pos[2],
            ];
            if let Some(surf) = braking_surface.as_ref() {
                let grid_x = self.grid_from_planning_translation[0]
                    + self.grid_from_planning_cos * pred_pos[0]
                    - self.grid_from_planning_sin * pred_pos[1];
                let grid_y = self.grid_from_planning_translation[1]
                    + self.grid_from_planning_sin * pred_pos[0]
                    + self.grid_from_planning_cos * pred_pos[1];
                pred_pos[2] +=
                    body::terrain_surface_height_at(surf, grid_x, grid_y) - braking_origin_height;
            }
            (pred_pos, body_yaw + angle)
        };

        if let Some(body) = self.body.as_ref() {
            let start_state = self.body_pose_occupancy_impl(
                bits,
                body,
                body_pos,
                body_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                0.0,
                &[],
                None,
                part_surface_cache.as_deref_mut(),
            );
            if start_state != 0 {
                return start_state;
            }
            let (end_pos, end_yaw) = pose_at(effective_duration);
            let end_state = self.body_pose_occupancy_impl(
                bits,
                body,
                end_pos,
                end_yaw,
                body.margin_m,
                body.horizontal_margin_m,
                0.0,
                &[],
                None,
                part_surface_cache.as_deref_mut(),
            );
            if end_state != 0 {
                return end_state;
            }
        }

        let mut prev_pos = body_pos;
        let mut prev_yaw = body_yaw;
        let mut prev_time = 0.0_f64;
        let mut prev_effective_time = 0.0_f64;
        for i in 1..=samples {
            let elapsed = duration * (i as f64) / (samples as f64);
            let braking = 0.0_f64.max(elapsed - reaction_s);
            let time = if spatial_sampling {
                effective_duration * (i as f64) / (samples as f64)
            } else if stop_time > 0.0 {
                elapsed - 0.5 * braking * braking / stop_time
            } else {
                elapsed
            };
            let (next_pos, next_yaw) = pose_at(time);
            if self.timed_prediction_intersects(
                prev_pos, prev_yaw, next_pos, next_yaw, prev_time, elapsed, false,
            ) {
                return 1;
            }
            let occupied = if let Some(body) = self.body.as_ref() {
                let padding = if spatial_sampling {
                    0.5 * sampling_distance / (samples as f64)
                } else {
                    0.5 * body_point_speed * (time - prev_effective_time)
                };
                let (mid_pos, mid_yaw) = pose_at(0.5 * (time + prev_effective_time));
                self.body_pose_occupancy_impl(
                    bits,
                    body,
                    mid_pos,
                    mid_yaw,
                    body.margin_m,
                    body.horizontal_margin_m,
                    padding,
                    &[],
                    None,
                    part_surface_cache.as_deref_mut(),
                )
            } else {
                self.measured_segment_occupancy(bits, prev_pos, prev_yaw, next_pos, next_yaw, false)
            };
            if occupied != 0 {
                return occupied;
            }
            prev_pos = next_pos;
            prev_yaw = next_yaw;
            prev_time = elapsed;
            prev_effective_time = time;
        }
        0
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_occupancy(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> i32 {
        let mut cache_storage = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        self.braking_occupancy_cached(
            bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn braking_scale(
        &self,
        bits: ScanBitmaps<'_>,
        body_pos: [f64; 3],
        body_yaw: f64,
        vx: f64,
        vy: f64,
        wz: f64,
        reaction_s: f64,
        linear_decel: f64,
        yaw_decel: f64,
    ) -> f64 {
        let mut cache_storage = match (self.body.as_ref(), self.terrain.as_ref()) {
            (Some(body), Some(_)) => Some(PartSurfaceCache::new(body.parts.len())),
            _ => None,
        };
        if self.braking_occupancy_cached(
            bits,
            body_pos,
            body_yaw,
            vx,
            vy,
            wz,
            reaction_s,
            linear_decel,
            yaw_decel,
            cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
        ) == 0
        {
            return 1.0;
        }
        if self.braking_occupancy_cached(
            bits,
            body_pos,
            body_yaw,
            0.0,
            0.0,
            0.0,
            reaction_s,
            linear_decel,
            yaw_decel,
            cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
        ) != 0
        {
            return 0.0;
        }
        let mut safe = 0.0;
        let mut blocked = 1.0;
        for _ in 0..8 {
            let scale = 0.5 * (safe + blocked);
            if self.braking_occupancy_cached(
                bits,
                body_pos,
                body_yaw,
                vx * scale,
                vy * scale,
                wz * scale,
                reaction_s,
                linear_decel,
                yaw_decel,
                cache_storage.as_mut().map(PartSurfaceCache::as_mut_slice),
            ) == 0
            {
                safe = scale;
            } else {
                blocked = scale;
            }
        }
        safe
    }
}
