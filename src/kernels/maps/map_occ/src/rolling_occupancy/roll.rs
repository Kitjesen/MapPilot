//! Incremental 3D inflation updates, ring-buffer rolling, and log-odds temporal decay.

use lingtu_map_io::common::{MapError, MapResult};

use super::*;

impl RollingOccupancyGrid {
    fn update_inflation(&mut self, occupied: CellCoord, delta: i32) -> MapResult<()> {
        if self.inflation_spans.is_empty() {
            return Ok(());
        }
        let z_lo = (occupied.z - self.inflation_z_down).max(0);
        let z_hi = (occupied.z + self.inflation_z_up).min(self.config.size_z - 1);
        if z_lo > z_hi {
            return Ok(());
        }
        let sx = self.config.size_x;
        let sy = self.config.size_y;
        let sz = self.config.size_z;
        let sx_u = sx as usize;
        let plane = sx_u * (sy as usize);
        let wrap_x = sx - self.ring_x;

        let apply_span = |counts: &mut [u16],
                          inflated_bits: &mut [u64],
                          dirty: &mut bool,
                          row_base: usize,
                          px_begin: i32,
                          px_end: i32|
         -> MapResult<()> {
            if delta > 0 {
                for px in px_begin..=px_end {
                    let idx = row_base + px as usize;
                    let c = counts[idx];
                    if c == u16::MAX {
                        return Err(MapError::overflow(
                            "rolling occupancy inflation count overflow",
                        ));
                    }
                    counts[idx] = c + 1;
                    if c == 0 {
                        set_bit(inflated_bits, idx, true);
                        *dirty = true;
                    }
                }
            } else {
                for px in px_begin..=px_end {
                    let idx = row_base + px as usize;
                    let c = counts[idx];
                    if c > 0 {
                        let next = c - 1;
                        counts[idx] = next;
                        if next == 0 {
                            set_bit(inflated_bits, idx, false);
                            *dirty = true;
                        }
                    }
                }
            }
            Ok(())
        };

        for span in &self.inflation_spans {
            let ty = occupied.y + span.dy;
            if ty < 0 || ty >= sy {
                continue;
            }
            let tx_lo = (occupied.x + span.x_min).max(0);
            let tx_hi = (occupied.x + span.x_max).min(sx - 1);
            if tx_lo > tx_hi {
                continue;
            }
            let mut py = ty + self.ring_y;
            if py >= sy {
                py -= sy;
            }
            let py_off = (py as usize) * sx_u;
            for tz in z_lo..=z_hi {
                let mut pz = tz + self.ring_z;
                if pz >= sz {
                    pz -= sz;
                }
                let row_base = (pz as usize) * plane + py_off;
                if tx_hi < wrap_x {
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo + self.ring_x,
                        tx_hi + self.ring_x,
                    )?;
                } else if tx_lo >= wrap_x {
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo - wrap_x,
                        tx_hi - wrap_x,
                    )?;
                } else {
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo + self.ring_x,
                        sx - 1,
                    )?;
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        0,
                        tx_hi - wrap_x,
                    )?;
                }
            }
        }
        Ok(())
    }

    pub(super) fn refresh_membership(&mut self, physical: usize) -> MapResult<()> {
        let cell = self.cells[physical];
        let was_occupied = bit_set(&self.occupied_bits, physical);
        let state = self.state_for(&cell);
        let is_occupied = state == OCCUPANCY_OCCUPIED;
        set_bit(&mut self.observed_bits, physical, cell.observed);
        let measured_occupied = is_occupied;
        let known_free = state == OCCUPANCY_FREE;
        self.collision_dirty = self.collision_dirty
            || bit_set(&self.measured_occupied_bits, physical) != measured_occupied
            || bit_set(&self.known_free_bits, physical) != known_free;
        set_bit(&mut self.measured_occupied_bits, physical, measured_occupied);
        set_bit(&mut self.known_free_bits, physical, known_free);
        if !is_occupied && cell.has_hit_bounds {
            self.hit_bounds.remove(&physical);
            self.cells[physical].has_hit_bounds = false;
        }
        let has_hit_bounds = self.cells[physical].has_hit_bounds;
        let is_stable_free = cell.observed
            && !cell.unresolved_hit
            && cell.ray_free
            && !has_hit_bounds
            && cell.log_odds == self.config.min_log_odds
            && known_free
            && !is_occupied;
        set_bit(&mut self.stable_free_bits, physical, is_stable_free);
        if was_occupied != is_occupied {
            let logical = self.physical_to_logical(physical);
            self.update_inflation(logical, if is_occupied { 1 } else { -1 })?;
            set_bit(&mut self.occupied_bits, physical, is_occupied);
        }
        Ok(())
    }

    pub(super) fn chunk_from_physical_indices(
        &self,
        indices: &[usize],
        stamp_ns: i64,
        generation: u64,
    ) -> RollingOccupancyCellChunk {
        let mut chunk = RollingOccupancyCellChunk {
            frame_id: self.frame_id.clone(),
            stamp_ns,
            generation,
            resolution_m: self.config.resolution_m as f32,
            center_x_m: Vec::with_capacity(indices.len()),
            center_y_m: Vec::with_capacity(indices.len()),
            center_z_m: Vec::with_capacity(indices.len()),
            log_odds_q8: Vec::with_capacity(indices.len()),
            hit_count: Vec::with_capacity(indices.len()),
            miss_count: Vec::with_capacity(indices.len()),
            state: Vec::with_capacity(indices.len()),
        };
        let res = self.config.resolution_m;
        for &physical in indices {
            if physical >= self.cells.len() {
                continue;
            }
            let cell = &self.cells[physical];
            if !cell.observed {
                continue;
            }
            let logical = self.physical_to_logical(physical);
            chunk
                .center_x_m
                .push((self.origin_x_m + (logical.x as f64 + 0.5) * res) as f32);
            chunk
                .center_y_m
                .push((self.origin_y_m + (logical.y as f64 + 0.5) * res) as f32);
            chunk
                .center_z_m
                .push((self.origin_z_m + (logical.z as f64 + 0.5) * res) as f32);
            chunk.log_odds_q8.push(quantize_log_odds(cell.log_odds));
            chunk.hit_count.push(cell.hits);
            chunk.miss_count.push(cell.misses);
            chunk.state.push(self.state_for(cell));
        }
        chunk
    }

    fn roll_by(
        &mut self,
        shift_x: i32,
        shift_y: i32,
        shift_z: i32,
        stamp_ns: i64,
        commit_revision: bool,
    ) -> RollingOccupancyCellChunk {
        if shift_x == 0 && shift_y == 0 && shift_z == 0 {
            return RollingOccupancyCellChunk {
                frame_id: self.frame_id.clone(),
                stamp_ns,
                generation: self.generation,
                resolution_m: self.config.resolution_m as f32,
                ..Default::default()
            };
        }

        let full_reset = shift_x.unsigned_abs() >= self.config.size_x as u32
            || shift_y.unsigned_abs() >= self.config.size_y as u32
            || shift_z.unsigned_abs() >= self.config.size_z as u32;

        let mut outgoing = Vec::new();
        if full_reset {
            outgoing.reserve(count_set_bits(&self.observed_bits));
            for_each_set_bit(&self.observed_bits, self.cells.len(), |physical| {
                outgoing.push(physical);
            });
        } else {
            let sizes = [self.config.size_x, self.config.size_y, self.config.size_z];
            let shifts = [shift_x, shift_y, shift_z];
            let mut clear_bits = vec![0u64; bit_word_count(self.cells.len())];
            for dim in 0..3 {
                let shift = shifts[dim];
                let count = shift.abs();
                let dim_a = (dim + 1) % 3;
                let dim_b = (dim + 2) % 3;
                for k in 0..count {
                    let cleared = if shift > 0 { k } else { sizes[dim] - 1 - k };
                    for a in 0..sizes[dim_a] {
                        for b in 0..sizes[dim_b] {
                            let mut c = [0i32; 3];
                            c[dim] = cleared;
                            c[dim_a] = a;
                            c[dim_b] = b;
                            let physical = self.physical_index(CellCoord {
                                x: c[0],
                                y: c[1],
                                z: c[2],
                            });
                            if !bit_set(&clear_bits, physical) {
                                set_bit(&mut clear_bits, physical, true);
                                outgoing.push(physical);
                            }
                        }
                    }
                }
            }
        }

        let chunk = self.chunk_from_physical_indices(&outgoing, stamp_ns, self.generation + 1);
        let unknown = Cell::unknown(self.config.min_log_odds);

        if full_reset {
            self.cells.fill(unknown);
            if !self.last_observed_ns.is_empty() {
                self.last_observed_ns.fill(0);
            }
            self.hit_bounds.clear();
            self.ray_total_counts.fill(0);
            self.ray_hit_counts.fill(0);
            self.observed_bits.fill(0);
            self.measured_occupied_bits.fill(0);
            self.known_free_bits.fill(0);
            self.stable_free_bits.fill(0);
            self.occupied_bits.fill(0);
            self.inflation_counts.fill(0);
            self.inflated_bits.fill(0);
        } else {
            let sx = self.config.size_x;
            let sy = self.config.size_y;
            let sz = self.config.size_z;
            let keep_x_lo = shift_x.max(0);
            let keep_x_hi = (sx - 1).min(sx + shift_x - 1);
            let keep_y_lo = shift_y.max(0);
            let keep_y_hi = (sy - 1).min(sy + shift_y - 1);
            let keep_z_lo = shift_z.max(0);
            let keep_z_hi = (sz - 1).min(sz + shift_z - 1);
            let sx_u = sx as usize;
            let plane = sx_u * (sy as usize);
            let wrap_x = sx - self.ring_x;
            let track_decay = !self.last_observed_ns.is_empty();

            let decrement_span = |counts: &mut [u16],
                                  inflated_bits: &mut [u64],
                                  row_base: usize,
                                  px_begin: i32,
                                  px_end: i32| {
                for px in px_begin..=px_end {
                    let idx = row_base + px as usize;
                    let c = counts[idx];
                    if c > 0 {
                        let next = c - 1;
                        counts[idx] = next;
                        if next == 0 {
                            set_bit(inflated_bits, idx, false);
                        }
                    }
                }
            };

            for &index in &outgoing {
                if self.cells[index].has_hit_bounds {
                    self.hit_bounds.remove(&index);
                }
                if bit_set(&self.occupied_bits, index) && !self.inflation_spans.is_empty() {
                    let occupied = self.physical_to_logical(index);
                    let z_lo = keep_z_lo.max(occupied.z - self.inflation_z_down);
                    let z_hi = keep_z_hi.min(occupied.z + self.inflation_z_up);
                    if z_lo <= z_hi {
                        for span in &self.inflation_spans {
                            let ty = occupied.y + span.dy;
                            if ty < keep_y_lo || ty > keep_y_hi {
                                continue;
                            }
                            let tx_lo = keep_x_lo.max(occupied.x + span.x_min);
                            let tx_hi = keep_x_hi.min(occupied.x + span.x_max);
                            if tx_lo > tx_hi {
                                continue;
                            }
                            let mut py = ty + self.ring_y;
                            if py >= sy {
                                py -= sy;
                            }
                            let py_off = (py as usize) * sx_u;
                            for tz in z_lo..=z_hi {
                                let mut pz = tz + self.ring_z;
                                if pz >= sz {
                                    pz -= sz;
                                }
                                let row_base = (pz as usize) * plane + py_off;
                                if tx_hi < wrap_x {
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        tx_lo + self.ring_x,
                                        tx_hi + self.ring_x,
                                    );
                                } else if tx_lo >= wrap_x {
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        tx_lo - wrap_x,
                                        tx_hi - wrap_x,
                                    );
                                } else {
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        tx_lo + self.ring_x,
                                        sx - 1,
                                    );
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        0,
                                        tx_hi - wrap_x,
                                    );
                                }
                            }
                        }
                    }
                }
                self.cells[index] = unknown;
                if track_decay {
                    self.last_observed_ns[index] = 0;
                }
                set_bit(&mut self.observed_bits, index, false);
                set_bit(&mut self.measured_occupied_bits, index, false);
                set_bit(&mut self.known_free_bits, index, false);
                set_bit(&mut self.stable_free_bits, index, false);
                set_bit(&mut self.occupied_bits, index, false);
                self.inflation_counts[index] = 0;
                set_bit(&mut self.inflated_bits, index, false);
                self.ray_total_counts[index] = 0;
                self.ray_hit_counts[index] = 0;
            }
        }

        self.origin_x_m += (shift_x as f64) * self.config.resolution_m;
        self.origin_y_m += (shift_y as f64) * self.config.resolution_m;
        self.origin_z_m += (shift_z as f64) * self.config.resolution_m;
        self.ring_x = (self.ring_x + shift_x).rem_euclid(self.config.size_x);
        self.ring_y = (self.ring_y + shift_y).rem_euclid(self.config.size_y);
        self.ring_z = (self.ring_z + shift_z).rem_euclid(self.config.size_z);
        self.stamp_ns = self.stamp_ns.max(stamp_ns);
        if commit_revision {
            self.generation += 1;
            self.collision_dirty = false;
        }
        self.last_rolled_out = chunk.clone();
        chunk
    }

    pub(super) fn roll_to_center_impl(
        &mut self,
        center_x_m: f64,
        center_y_m: f64,
        center_z_m: f64,
        stamp_ns: i64,
        commit_revision: bool,
    ) -> MapResult<(RollingOccupancyCellChunk, bool)> {
        if !center_x_m.is_finite()
            || !center_y_m.is_finite()
            || !center_z_m.is_finite()
            || stamp_ns < 0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy center is invalid",
            ));
        }
        let res = self.config.resolution_m;
        let current_cell = |val: f64, origin: f64| -> i64 {
            ((val / res).floor() as i64) - ((origin / res).round() as i64)
        };
        let shift_x = current_cell(center_x_m, self.origin_x_m) - (self.config.size_x / 2) as i64;
        let shift_y = current_cell(center_y_m, self.origin_y_m) - (self.config.size_y / 2) as i64;
        let shift_z = current_cell(center_z_m, self.origin_z_m) - (self.config.size_z / 2) as i64;
        let threshold_x = (self.config.size_x / 2 - self.config.roll_margin_x) as i64;
        let threshold_y = (self.config.size_y / 2 - self.config.roll_margin_y) as i64;
        let threshold_z = (self.config.size_z / 2 - self.config.roll_margin_z) as i64;
        if shift_x.abs() < threshold_x
            && shift_y.abs() < threshold_y
            && shift_z.abs() < threshold_z
        {
            return Ok((
                RollingOccupancyCellChunk {
                    frame_id: self.frame_id.clone(),
                    stamp_ns,
                    generation: self.generation,
                    resolution_m: self.config.resolution_m as f32,
                    ..Default::default()
                },
                false,
            ));
        }

        let desired_x = (center_x_m / res).floor() as i64 - (self.config.size_x / 2) as i64;
        let desired_y = (center_y_m / res).floor() as i64 - (self.config.size_y / 2) as i64;
        let desired_z = (center_z_m / res).floor() as i64 - (self.config.size_z / 2) as i64;
        let shift_x_64 = desired_x - (self.origin_x_m / res).round() as i64;
        let shift_y_64 = desired_y - (self.origin_y_m / res).round() as i64;
        let shift_z_64 = desired_z - (self.origin_z_m / res).round() as i64;
        let checked = |v: i64| -> MapResult<i32> {
            i32::try_from(v).map_err(|_| {
                MapError::overflow("rolling occupancy window shift exceeds int32 range")
            })
        };
        let chunk = self.roll_by(
            checked(shift_x_64)?,
            checked(shift_y_64)?,
            checked(shift_z_64)?,
            stamp_ns,
            commit_revision,
        );
        Ok((chunk, true))
    }

    pub fn roll_to_center(
        &mut self,
        center_x_m: f64,
        center_y_m: f64,
        center_z_m: f64,
        stamp_ns: i64,
    ) -> MapResult<RollingOccupancyCellChunk> {
        Ok(self
            .roll_to_center_impl(center_x_m, center_y_m, center_z_m, stamp_ns, true)?
            .0)
    }

    pub(super) fn decay_internal(&mut self, now_ns: i64) -> MapResult<usize> {
        if self.config.decay_after_ns == 0 || now_ns <= 0 || self.last_observed_ns.is_empty() {
            return Ok(0);
        }
        let decay_after = self.config.decay_after_ns;
        if self.earliest_obs_ns == i64::MAX
            || now_ns.saturating_sub(self.earliest_obs_ns) < decay_after
        {
            return Ok(0);
        }
        let mut to_visit = Vec::new();
        let mut next_earliest = i64::MAX;
        let last_obs = &self.last_observed_ns;
        for_each_set_bit(&self.observed_bits, self.cells.len(), |p| {
            let last_ns = last_obs[p];
            if last_ns > 0 {
                if now_ns - last_ns >= decay_after {
                    to_visit.push(p);
                } else if last_ns < next_earliest {
                    next_earliest = last_ns;
                }
            }
        });
        let mut changed = 0usize;
        let unknown = Cell::unknown(self.config.min_log_odds);
        for physical in to_visit {
            let last_ns = self.last_observed_ns[physical];
            if !self.cells[physical].observed || last_ns <= 0 || now_ns - last_ns < decay_after {
                continue;
            }
            let previous = self.cells[physical].log_odds;
            self.cells[physical].log_odds *= self.config.decay_factor;
            if self.cells[physical].log_odds.abs() < 1.0 / LOG_ODDS_SCALE {
                let had_hit_bounds = self.cells[physical].has_hit_bounds;
                self.cells[physical] = unknown;
                self.cells[physical].has_hit_bounds = had_hit_bounds;
                self.last_observed_ns[physical] = 0;
            } else {
                self.last_observed_ns[physical] = now_ns;
                if now_ns < next_earliest {
                    next_earliest = now_ns;
                }
            }
            self.refresh_membership(physical)?;
            if self.cells[physical].log_odds != previous {
                changed += 1;
            }
        }
        self.earliest_obs_ns = next_earliest;
        Ok(changed)
    }

    pub fn decay(&mut self, now_ns: i64) -> MapResult<usize> {
        if now_ns < 0 {
            return Err(MapError::invalid_arg(
                "rolling occupancy decay timestamp is invalid",
            ));
        }
        self.collision_dirty = false;
        let changed = self.decay_internal(now_ns)?;
        if self.collision_dirty {
            self.generation += 1;
        }
        self.collision_dirty = false;
        self.last_stats = LtMapRollingOccUpdateStats {
            decayed_cells: changed,
            generation: self.generation,
            ..Default::default()
        };
        Ok(changed)
    }
}
