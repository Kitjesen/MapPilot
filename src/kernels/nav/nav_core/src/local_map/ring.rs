//! Rolling 3D ring-buffer eviction, brick summary counters, and hit/miss log-odds updates.

use super::*;

impl LocalObstacleMap {
    #[inline(always)]
    pub(super) fn brick_id_of_phys(&self, p: usize) -> Option<usize> {
        let [bx_cnt, by_cnt, bz_cnt] = self.brick_dims;
        if bx_cnt == 0 || by_cnt == 0 || bz_cnt == 0 {
            return None;
        }
        let pz = self.div_plane.div(p);
        let rem = p - pz * self.plane_xy;
        let py = self.div_sx.div(rem);
        let px = rem - py * self.sx;
        let bx = px >> 3;
        let by = py >> 3;
        let bz = pz >> 2;
        if bx < bx_cnt && by < by_cnt && bz < bz_cnt {
            Some((bz * by_cnt + by) * bx_cnt + bx)
        } else {
            None
        }
    }

    #[inline(always)]
    pub(super) fn dec_sat_block_count(&mut self, bi: usize, delta: u16) {
        let prev = self.sat_block_count[bi];
        let next = prev - delta;
        self.sat_block_count[bi] = next;
        if prev == 256 && next < 256 {
            clear_bit(&mut self.sat_block_bits, bi);
            self.sat_block_total -= 1;
        }
    }

    #[inline(always)]
    pub(super) fn inc_occ_block(&mut self, p: usize) {
        if let Some(bi) = self.brick_id_of_phys(p) {
            let prev = self.occ_block_count[bi];
            self.occ_block_count[bi] = prev + 1;
            if prev == 0 {
                set_bit(&mut self.occ_block_bits, bi);
            }
        }
    }

    #[inline(always)]
    pub(super) fn dec_occ_block(&mut self, p: usize) {
        if let Some(bi) = self.brick_id_of_phys(p) {
            let next = self.occ_block_count[bi] - 1;
            self.occ_block_count[bi] = next;
            if next == 0 {
                clear_bit(&mut self.occ_block_bits, bi);
            }
        }
    }

    #[inline(always)]
    fn dec_occ_block_by_id(&mut self, bi: usize) {
        let next = self.occ_block_count[bi] - 1;
        self.occ_block_count[bi] = next;
        if next == 0 {
            clear_bit(&mut self.occ_block_bits, bi);
        }
    }

    // A measured endpoint blocks immediately even when prior free-space log-odds
    // dominate; only a subsequent ray passing through the cell resolves it.
    #[inline(always)]
    pub(super) fn apply_hit_phys(&mut self, p: usize) {
        let cur = self.log_odds[p];
        // Saturated L_MAX cells are guaranteed occupied, non-free, and non-saturated-free.
        if cur == L_MAX {
            return;
        }
        let next = cur.saturating_add(L_HIT).min(L_MAX);
        self.log_odds[p] = next;
        if cur == L_MIN {
            clear_bit(&mut self.saturated_free_bits, p);
            self.sat_cell_total = self.sat_cell_total.saturating_sub(1);
            if let Some(bi) = self.brick_id_of_phys(p) {
                self.dec_sat_block_count(bi, 1);
            }
        }
        if !test_bit(&self.occupied_bits, p) {
            set_bit(&mut self.occupied_bits, p);
            self.occupied_count += 1;
            self.inc_occ_block(p);
            self.inflation_dirty = true;
            if !self.inf_all_dirty {
                let oz = unwrap_sub(self.div_plane.div(p), self.ring[2], self.sz);
                self.inf_occ_z_dirty[oz] = true;
            }
        }
        if test_bit(&self.known_free_bits, p) {
            clear_bit(&mut self.known_free_bits, p);
            self.known_free_count -= 1;
        }
    }

    #[inline(always)]
    pub(super) fn apply_miss_phys(&mut self, p: usize) {
        let next = self.log_odds[p].saturating_add(L_MISS).max(L_MIN);
        self.log_odds[p] = next;
        if next == L_MIN && !test_bit(&self.saturated_free_bits, p) {
            set_bit(&mut self.saturated_free_bits, p);
            self.sat_cell_total += 1;
            if let Some(bi) = self.brick_id_of_phys(p) {
                let c = self.sat_block_count[bi] + 1;
                self.sat_block_count[bi] = c;
                if c == 256 {
                    set_bit(&mut self.sat_block_bits, bi);
                    self.sat_block_total += 1;
                }
            }
        }
        if next >= L_OCC_EXIT {
            return;
        }
        if test_bit(&self.occupied_bits, p) {
            clear_bit(&mut self.occupied_bits, p);
            self.occupied_count -= 1;
            self.dec_occ_block(p);
            self.hit_bounds.remove(&(p as u32));
            self.inflation_dirty = true;
            if !self.inf_all_dirty {
                let oz = unwrap_sub(self.div_plane.div(p), self.ring[2], self.sz);
                self.inf_occ_z_dirty[oz] = true;
            }
        }
        if !test_bit(&self.known_free_bits, p) {
            set_bit(&mut self.known_free_bits, p);
            self.known_free_count += 1;
        }
    }

    #[inline(always)]
    fn evict_row_at(&mut self, pz: usize, py: usize, px_start: usize, run_len: usize) {
        if run_len == 0 {
            return;
        }
        let row_base = pz * self.plane_xy + py * self.sx;
        let run_start = row_base + px_start;
        let end = run_start + run_len;
        let first_wi = run_start >> 6;
        let last_wi = (end - 1) >> 6;
        let start_mask = u64::MAX << (run_start & 63);
        let end_off = end & 63;
        let end_mask = if end_off == 0 {
            u64::MAX
        } else {
            (1u64 << end_off) - 1
        };

        let [bx_cnt, by_cnt, bz_cnt] = self.brick_dims;
        let bz = pz >> 2;
        let by = py >> 3;
        let in_brick_yz = bz < bz_cnt && by < by_cnt && bx_cnt > 0;
        let b_row = bz * (bx_cnt * by_cnt) + by * bx_cnt;

        // Maintain exact O(1) per-brick saturated-free counts before clearing `saturated_free_bits`.
        if self.sat_cell_total > 0 && in_brick_yz
            && any_bit_in_range(&self.saturated_free_bits, run_start, run_len)
        {
            let bx0 = px_start >> 3;
            let bx1 = ((px_start + run_len - 1) >> 3).min(bx_cnt - 1);
            for bx in bx0..=bx1 {
                let x_lo = px_start.max(bx << 3);
                let x_hi = (px_start + run_len).min((bx + 1) << 3);
                if x_lo < x_hi {
                    let c = read_u64_bits(
                        &self.saturated_free_bits,
                        row_base + x_lo,
                        x_hi - x_lo,
                    )
                    .count_ones() as u16;
                    if c > 0 {
                        self.dec_sat_block_count(b_row + bx, c);
                    }
                }
            }
        }
        if first_wi == last_wi {
            let mask = start_mask & end_mask;
            if self.occupied_count > 0 {
                let mut w = self.occupied_bits[first_wi] & mask;
                if w != 0 {
                    self.occupied_bits[first_wi] &= !w;
                    while w != 0 {
                        let p = (first_wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.occupied_count -= 1;
                        if in_brick_yz {
                            let bx = (p - row_base) >> 3;
                            if bx < bx_cnt {
                                self.dec_occ_block_by_id(b_row + bx);
                            }
                        }
                        self.hit_bounds.remove(&(p as u32));
                    }
                }
            }
            if self.known_free_count > 0 {
                let kf = self.known_free_bits[first_wi] & mask;
                if kf != 0 {
                    self.known_free_count -= kf.count_ones() as usize;
                    self.known_free_bits[first_wi] &= !mask;
                }
            }
            if self.sat_cell_total > 0 {
                let sf = self.saturated_free_bits[first_wi] & mask;
                if sf != 0 {
                    self.sat_cell_total = self.sat_cell_total.saturating_sub(sf.count_ones() as usize);
                    self.saturated_free_bits[first_wi] &= !mask;
                }
            }
            self.log_odds[run_start..end].fill(0);
            return;
        }

        if self.occupied_count > 0 {
            let mut wi = first_wi;
            loop {
                let mut mask = u64::MAX;
                if wi == first_wi {
                    mask &= start_mask;
                }
                if wi == last_wi {
                    mask &= end_mask;
                }
                let mut w = self.occupied_bits[wi] & mask;
                if w != 0 {
                    self.occupied_bits[wi] &= !w;
                    while w != 0 {
                        let p = (wi << 6) + w.trailing_zeros() as usize;
                        w &= w - 1;
                        self.occupied_count -= 1;
                        if in_brick_yz {
                            let bx = (p - row_base) >> 3;
                            if bx < bx_cnt {
                                self.dec_occ_block_by_id(b_row + bx);
                            }
                        }
                        self.hit_bounds.remove(&(p as u32));
                    }
                }
                if wi == last_wi {
                    break;
                }
                wi += 1;
            }
        }
        if self.known_free_count > 0 {
            self.known_free_count -= clear_bit_range(&mut self.known_free_bits, run_start, run_len);
        }
        if self.sat_cell_total > 0 {
            let cleared = clear_bit_range(&mut self.saturated_free_bits, run_start, run_len);
            self.sat_cell_total = self.sat_cell_total.saturating_sub(cleared);
        }
        self.log_odds[run_start..end].fill(0);
    }

    fn evict_plane_at(&mut self, pz: usize) {
        let sx = self.sx;
        for py in 0..self.sy {
            self.evict_row_at(pz, py, 0, sx);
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
        self.inflation_dirty = true;
        self.inf_all_dirty = true;
    }

    fn roll_axis_x(&mut self, dx: i32) {
        let count = dx.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let evict_start = if dx > 0 { 0 } else { sx - count };
        let px_start = wrap_add(self.ring[0], evict_start, sx);
        let first = count.min(sx - px_start);
        let second = count - first;

        for pz in 0..sz {
            for py in 0..sy {
                self.evict_row_at(pz, py, px_start, first);
                if second > 0 {
                    self.evict_row_at(pz, py, 0, second);
                }
            }
        }
        self.origin_cell[0] += dx;
        self.ring[0] = ((self.ring[0] as isize + dx as isize).rem_euclid(sx as isize)) as usize;
    }

    fn roll_axis_y(&mut self, dy: i32) {
        let count = dy.unsigned_abs() as usize;
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let ry_old = self.ring[1];
        let (evict_start, evict_end) = if dy > 0 { (0, count) } else { (sy - count, sy) };

        for pz in 0..sz {
            for ly in evict_start..evict_end {
                let py = wrap_add(ry_old, ly, sy);
                self.evict_row_at(pz, py, 0, sx);
            }
        }
        self.origin_cell[1] += dy;
        self.ring[1] = ((ry_old as isize + dy as isize).rem_euclid(sy as isize)) as usize;
    }

    fn roll_axis_z(&mut self, dz: i32) {
        let count = dz.unsigned_abs() as usize;
        let sz = self.sz;
        let rz_old = self.ring[2];
        let (evict_start, evict_end) = if dz > 0 { (0, count) } else { (sz - count, sz) };

        for lz in evict_start..evict_end {
            let pz = wrap_add(rz_old, lz, sz);
            self.evict_plane_at(pz);
        }
        self.origin_cell[2] += dz;
        self.ring[2] = ((rz_old as isize + dz as isize).rem_euclid(sz as isize)) as usize;
    }
}
