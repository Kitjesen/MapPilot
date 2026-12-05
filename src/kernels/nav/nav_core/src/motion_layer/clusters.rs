//! Dynamic clustering, 16-direction rigid-shift tracking, and ranked obstacle snapshots.

use super::*;

#[inline(always)]
fn expand_col_seg(mut seg: u64, col: u64) -> u64 {
    if seg != col {
        loop {
            let exp = (seg | (seg << 1) | (seg << 2) | (seg >> 1) | (seg >> 2)) & col;
            if exp == seg {
                break;
            }
            seg = exp;
        }
    }
    seg
}

fn has_rigid_shift(
    start: &SupportProfile,
    end: &SupportProfile,
    voxel_size_m: f64,
    leading_free_ratio: f64,
) -> bool {
    let dx = end.cx - start.cx;
    let dy = end.cy - start.cy;
    let disp = dx.hypot(dy);
    if !disp.is_finite() || disp <= 1e-6 {
        return false;
    }
    let raw = (dy.atan2(dx) / (PI / 8.0)).round() as i32;
    let dir = (((raw % 16) + 16) % 16) as usize;
    let opp = (dir + 8) % 16;
    let ek_disp = dx * SUPPORT_DIRECTIONS[dir][0] + dy * SUPPORT_DIRECTIONS[dir][1];
    if !ek_disp.is_finite() || ek_disp <= 1e-6 {
        return false;
    }
    let dmax = end.max_proj[dir] - start.max_proj[dir];
    let dmin = start.max_proj[opp] - end.max_proj[opp];
    let span_delta = (dmax - dmin).abs();
    const MIN_BOUNDARY_ADVANCE_RATIO: f64 = 0.45;
    const MAX_SPAN_CHANGE_RATIO: f64 = 0.75;
    if dmin.min(dmax) >= MIN_BOUNDARY_ADVANCE_RATIO * ek_disp
        && span_delta <= MAX_SPAN_CHANGE_RATIO * ek_disp + voxel_size_m
    {
        return true;
    }
    // Blind-corner emergence: trailing edge stays occluded/pinned while the leading
    // face advances cleanly into previously-observed free air.
    const BLIND_CORNER_MIN_DISP_M: f64 = 0.14;
    const BLIND_CORNER_MIN_ADVANCE_RATIO: f64 = 0.65;
    const BLIND_CORNER_MIN_FREE_RATIO: f64 = 0.25;
    ek_disp >= BLIND_CORNER_MIN_DISP_M
        && dmax >= BLIND_CORNER_MIN_ADVANCE_RATIO * ek_disp
        && dmin >= -voxel_size_m
        && leading_free_ratio >= BLIND_CORNER_MIN_FREE_RATIO
}

impl MotionLayer {
    pub fn prepare_snapshot(&mut self, max_points: usize, now_s: f64) -> usize {
        self.prune(now_s);
        self.last_points_scratch.clear();
        if self.hit_cells.is_empty() {
            return 0;
        }
        let (origin_x, origin_y, origin_z) = if self.last_sensor_origin.valid != 0 {
            (
                self.last_sensor_origin.x,
                self.last_sensor_origin.y,
                self.last_sensor_origin.z,
            )
        } else {
            (0.0, 0.0, 0.0)
        };
        let point_distance_sq = |px: f32, py: f32, pz: f32| -> f64 {
            let dx = (px as f64) - origin_x;
            let dy = (py as f64) - origin_y;
            let dz = (pz as f64) - origin_z;
            dx * dx + dy * dy + dz * dz
        };
        let min_hits = self.config.min_hits;

        if self.inflation_steps == 0 {
            self.ranked_scratch.clear();
            self.ranked_scratch.reserve(self.stats.obstacle_cells);
            for entry in &self.hit_cells.entries {
                let cell = &entry.value;
                if is_obstacle(cell.state) && cell.hits >= min_hits {
                    self.ranked_scratch.push(RankedPoint {
                        pt: OutputPoint {
                            x: cell.x,
                            y: cell.y,
                            z: cell.z,
                            height: cell.height,
                        },
                        distance_squared: 0.0,
                    });
                }
            }
            for cell in self.hit_cells.overflow.values() {
                if is_obstacle(cell.state) && cell.hits >= min_hits {
                    self.ranked_scratch.push(RankedPoint {
                        pt: OutputPoint {
                            x: cell.x,
                            y: cell.y,
                            z: cell.z,
                            height: cell.height,
                        },
                        distance_squared: 0.0,
                    });
                }
            }
            if self.ranked_scratch.is_empty() {
                return 0;
            }
            if max_points == 0 || self.ranked_scratch.len() <= max_points {
                let n = self.ranked_scratch.len();
                self.last_points_scratch.reserve(n * 4);
                for item in &self.ranked_scratch {
                    self.last_points_scratch.push(item.pt.x);
                    self.last_points_scratch.push(item.pt.y);
                    self.last_points_scratch.push(item.pt.z);
                    self.last_points_scratch.push(item.pt.height);
                }
                return n;
            }
            for item in &mut self.ranked_scratch {
                item.distance_squared = point_distance_sq(item.pt.x, item.pt.y, item.pt.z);
            }
            self.ranked_scratch
                .select_nth_unstable_by(max_points - 1, |a, b| {
                    a.distance_squared.total_cmp(&b.distance_squared)
                });
            self.ranked_scratch[..max_points]
                .sort_by(|a, b| a.distance_squared.total_cmp(&b.distance_squared));
            self.last_points_scratch.reserve(max_points * 4);
            for item in &self.ranked_scratch[..max_points] {
                self.last_points_scratch.push(item.pt.x);
                self.last_points_scratch.push(item.pt.y);
                self.last_points_scratch.push(item.pt.z);
                self.last_points_scratch.push(item.pt.height);
            }
            return max_points;
        }

        let voxel_size_m = self.config.voxel_size_m;
        let inv_voxel = self.inv_voxel_size;
        const MAX_DENSE_OUT_CELLS: usize = 1_048_576;

        // Compute obstacle bounding box directly from packed keys (zero float floor ops) to
        // use L2-hot direct array indexing instead of ~230k hash probes during 2D disk inflation.
        let mut min_kx = i32::MAX;
        let mut max_kx = i32::MIN;
        let mut min_ky = i32::MAX;
        let mut max_ky = i32::MIN;
        let mut min_kz = i32::MAX;
        let mut max_kz = i32::MIN;
        let mut obs_count = 0usize;
        if self.hit_cells.overflow.is_empty() {
            for entry in &self.hit_cells.entries {
                let cell = &entry.value;
                if is_obstacle(cell.state) && cell.hits >= min_hits {
                    let k = unpack_key(entry.packed);
                    if k.x < min_kx { min_kx = k.x; }
                    if k.x > max_kx { max_kx = k.x; }
                    if k.y < min_ky { min_ky = k.y; }
                    if k.y > max_ky { max_ky = k.y; }
                    if k.z < min_kz { min_kz = k.z; }
                    if k.z > max_kz { max_kz = k.z; }
                    obs_count += 1;
                }
            }
            if obs_count == 0 {
                return 0;
            }
        }

        let steps = self.inflation_steps;
        let dense_dims = if obs_count > 0 {
            let gx0 = min_kx.saturating_sub(steps);
            let gx1 = max_kx.saturating_add(steps);
            let gy0 = min_ky.saturating_sub(steps);
            let gy1 = max_ky.saturating_add(steps);
            let sx = (gx1 as i64 - gx0 as i64 + 1) as usize;
            let sy = (gy1 as i64 - gy0 as i64 + 1) as usize;
            let sz = (max_kz as i64 - min_kz as i64 + 1) as usize;
            sx.checked_mul(sy)
                .and_then(|xy| xy.checked_mul(sz))
                .filter(|&tot| tot <= MAX_DENSE_OUT_CELLS)
                .map(|tot| (gx0, gy0, min_kz, sx, sy, sx * sy, tot))
        } else {
            None
        };

        if let Some((gx0, gy0, gz0, stride_x, _sy, stride_z, total_grid)) = dense_dims {
            let gen = self.out_grid_scratch.prepare(total_grid);
            self.out_pts_scratch.clear();
            self.out_pts_scratch.reserve(obs_count * 2);
            let mut lin_offs: [(isize, f64, f64); 64] = [(0, 0.0, 0.0); 64];
            let lin_offs_vec: Vec<(isize, f64, f64)>;
            let offs_slice: &[(isize, f64, f64)] = if self.inflation_offsets.len() <= 64 {
                for (i, off) in self.inflation_offsets.iter().enumerate() {
                    lin_offs[i] = (
                        (off.iy as isize) * (stride_x as isize) + (off.ix as isize),
                        off.dx_m,
                        off.dy_m,
                    );
                }
                &lin_offs[..self.inflation_offsets.len()]
            } else {
                lin_offs_vec = self
                    .inflation_offsets
                    .iter()
                    .map(|off| {
                        (
                            (off.iy as isize) * (stride_x as isize) + (off.ix as isize),
                            off.dx_m,
                            off.dy_m,
                        )
                    })
                    .collect();
                &lin_offs_vec
            };

            let grid_slots = &mut self.out_grid_scratch.slots[..total_grid];
            let out_pts = &mut self.out_pts_scratch;
            for entry in &self.hit_cells.entries {
                let cell = &entry.value;
                if !is_obstacle(cell.state) || cell.hits < min_hits {
                    continue;
                }
                let k = unpack_key(entry.packed);
                let center = (((k.z - gz0) as usize) * stride_z
                    + ((k.y - gy0) as usize) * stride_x
                    + ((k.x - gx0) as usize)) as isize;
                let bx = cell.x as f64;
                let by = cell.y as f64;
                let cz = cell.z;
                let ch = cell.height;
                for &(lin_off, dx_m, dy_m) in offs_slice {
                    let gidx = (center + lin_off) as usize;
                    let slot = &mut grid_slots[gidx];
                    if slot.gen != gen {
                        slot.gen = gen;
                        slot.idx = out_pts.len() as u32;
                        slot.height = ch;
                        out_pts.push(OutputPoint {
                            x: (bx + dx_m) as f32,
                            y: (by + dy_m) as f32,
                            z: cz,
                            height: ch,
                        });
                    } else if ch > slot.height {
                        slot.height = ch;
                        out_pts[slot.idx as usize] = OutputPoint {
                            x: (bx + dx_m) as f32,
                            y: (by + dy_m) as f32,
                            z: cz,
                            height: ch,
                        };
                    }
                }
            }

            if out_pts.is_empty() {
                return 0;
            }

            if max_points > 0 && out_pts.len() > max_points {
                // Exact 3D volumetric cbrt initial step matches C++ MotionLayer coverage;
                // early-abort attempts 0..7 once unique coarse cells exceed max_points.
                let initial_ratio =
                    ((out_pts.len() as f64) / (max_points as f64)).cbrt();
                let mut coarse_size = voxel_size_m * initial_ratio.max(1.0);
                let min_x_m = (gx0 as f64 - 1.0) * voxel_size_m;
                let max_x_m = ((max_kx + steps + 2) as f64) * voxel_size_m;
                let min_y_m = (gy0 as f64 - 1.0) * voxel_size_m;
                let max_y_m = ((max_ky + steps + 2) as f64) * voxel_size_m;
                let min_z_m = (min_kz as f64 - 1.0) * voxel_size_m;
                let max_z_m = ((max_kz + 2) as f64) * voxel_size_m;
                for attempt in 0..8 {
                    let inv_cs = 1.0 / coarse_size;
                    let cx0 = (min_x_m * inv_cs).floor() as i32;
                    let cx1 = (max_x_m * inv_cs).ceil() as i32;
                    let cy0 = (min_y_m * inv_cs).floor() as i32;
                    let cy1 = (max_y_m * inv_cs).ceil() as i32;
                    let cz0 = (min_z_m * inv_cs).floor() as i32;
                    let cz1 = (max_z_m * inv_cs).ceil() as i32;
                    let csx = (cx1 as i64 - cx0 as i64 + 1).max(1) as usize;
                    let csy = (cy1 as i64 - cy0 as i64 + 1).max(1) as usize;
                    let csz = (cz1 as i64 - cz0 as i64 + 1).max(1) as usize;
                    let c_total = csx.checked_mul(csy).and_then(|xy| xy.checked_mul(csz));
                    if let Some(ctot) = c_total.filter(|&t| t <= MAX_DENSE_OUT_CELLS) {
                        let rgen = self.red_grid_scratch.prepare(ctot);
                        let rslots = &mut self.red_grid_scratch.slots[..ctot];
                        self.red_pts_scratch.clear();
                        self.red_pts_scratch.reserve(max_points.min(out_pts.len()));
                        let c_stride_z = csx * csy;
                        let mut overflowed = false;
                        let mut exceeded = false;
                        for &pt in out_pts.iter() {
                            let kx = ((pt.x as f64) * inv_cs).floor() as i32;
                            let ky = ((pt.y as f64) * inv_cs).floor() as i32;
                            let kz = ((pt.z as f64) * inv_cs).floor() as i32;
                            if kx < cx0 || kx > cx1 || ky < cy0 || ky > cy1 || kz < cz0 || kz > cz1
                            {
                                overflowed = true;
                                break;
                            }
                            let gidx = ((kz - cz0) as usize) * c_stride_z
                                + ((ky - cy0) as usize) * csx
                                + ((kx - cx0) as usize);
                            let slot = &mut rslots[gidx];
                            if slot.gen != rgen {
                                if attempt < 7 && self.red_pts_scratch.len() >= max_points {
                                    exceeded = true;
                                    break;
                                }
                                slot.gen = rgen;
                                slot.idx = self.red_pts_scratch.len() as u32;
                                self.red_pts_scratch.push(pt);
                            } else {
                                let existing = &mut self.red_pts_scratch[slot.idx as usize];
                                let cand_d = point_distance_sq(pt.x, pt.y, pt.z);
                                let ret_d = point_distance_sq(existing.x, existing.y, existing.z);
                                if cand_d < ret_d || (cand_d == ret_d && pt.height > existing.height)
                                {
                                    *existing = pt;
                                }
                            }
                        }
                        if !overflowed && !exceeded && self.red_pts_scratch.len() <= max_points {
                            std::mem::swap(out_pts, &mut self.red_pts_scratch);
                            break;
                        }
                        if !overflowed {
                            coarse_size *= 1.25;
                            continue;
                        }
                    }
                    // Fallback hash coarsening if points fell outside estimated box.
                    self.reduced_cells_scratch.clear();
                    self.reduced_cells_scratch
                        .reserve(out_pts.len().min(max_points * 2));
                    for &pt in out_pts.iter() {
                        let key = make_key_for_inv(pt.x, pt.y, pt.z, inv_cs);
                        let (slot, inserted) = self.reduced_cells_scratch.emplace(key, pt);
                        if !inserted {
                            let cand_dist = point_distance_sq(pt.x, pt.y, pt.z);
                            let ret_dist = point_distance_sq(slot.x, slot.y, slot.z);
                            if cand_dist < ret_dist
                                || (cand_dist == ret_dist && pt.height > slot.height)
                            {
                                *slot = pt;
                            }
                        }
                    }
                    if self.reduced_cells_scratch.size() <= max_points {
                        out_pts.clear();
                        out_pts.extend(self.reduced_cells_scratch.entries.iter().map(|e| e.value));
                        out_pts.extend(self.reduced_cells_scratch.overflow.values().copied());
                        break;
                    }
                    coarse_size *= 1.25;
                }
            }

            let total_out = out_pts.len();
            let keep = if max_points == 0 {
                total_out
            } else {
                max_points.min(total_out)
            };
            if max_points > 0 && total_out > max_points {
                self.ranked_scratch.clear();
                self.ranked_scratch.reserve(total_out);
                for &pt in out_pts.iter() {
                    self.ranked_scratch.push(RankedPoint {
                        pt,
                        distance_squared: point_distance_sq(pt.x, pt.y, pt.z),
                    });
                }
                self.ranked_scratch.select_nth_unstable_by(keep - 1, |a, b| {
                    a.distance_squared.total_cmp(&b.distance_squared)
                });
                self.ranked_scratch[..keep]
                    .sort_by(|a, b| a.distance_squared.total_cmp(&b.distance_squared));
                self.last_points_scratch.reserve(keep * 4);
                for item in &self.ranked_scratch[..keep] {
                    self.last_points_scratch.extend_from_slice(&[
                        item.pt.x,
                        item.pt.y,
                        item.pt.z,
                        item.pt.height,
                    ]);
                }
                return keep;
            }
            self.last_points_scratch.reserve(keep * 4);
            for &pt in out_pts.iter().take(keep) {
                self.last_points_scratch
                    .extend_from_slice(&[pt.x, pt.y, pt.z, pt.height]);
            }
            return keep;
        }

        self.output_cells_scratch.clear();
        self.output_cells_scratch
            .reserve((self.stats.obstacle_cells * 2).max(self.hit_cells.size()));
        let inflate_cell = |out_map: &mut FlatVoxelMap<OutputPoint>,
                            offsets: &[InflationOffset],
                            base_key: VoxelKey,
                            cell: &Cell| {
            if !is_obstacle(cell.state) || cell.hits < min_hits {
                return;
            }
            let base_x = cell.x as f64;
            let base_y = cell.y as f64;
            for off in offsets {
                let key = VoxelKey {
                    x: base_key.x + off.ix,
                    y: base_key.y + off.iy,
                    z: base_key.z,
                };
                let inflated = OutputPoint {
                    x: (base_x + off.dx_m) as f32,
                    y: (base_y + off.dy_m) as f32,
                    z: cell.z,
                    height: cell.height,
                };
                let (slot, inserted) = out_map.emplace(key, inflated);
                if !inserted && inflated.height > slot.height {
                    *slot = inflated;
                }
            }
        };

        for entry in &self.hit_cells.entries {
            inflate_cell(
                &mut self.output_cells_scratch,
                &self.inflation_offsets,
                unpack_key(entry.packed),
                &entry.value,
            );
        }
        for cell in self.hit_cells.overflow.values() {
            inflate_cell(
                &mut self.output_cells_scratch,
                &self.inflation_offsets,
                make_key_for_inv(cell.x, cell.y, cell.z, inv_voxel),
                cell,
            );
        }
        if self.output_cells_scratch.is_empty() {
            return 0;
        }

        if max_points > 0 && self.output_cells_scratch.size() > max_points {
            self.reduced_cells_scratch.clear();
            let initial_ratio =
                ((self.output_cells_scratch.size() as f64) / (max_points as f64)).cbrt();
            let mut coarse_size = voxel_size_m * initial_ratio.max(1.0);
            for _attempt in 0..8 {
                self.reduced_cells_scratch.clear();
                self.reduced_cells_scratch
                    .reserve(self.output_cells_scratch.size().min(max_points * 2));
                let inv_csize = 1.0 / coarse_size;
                let insert_reduced =
                    |red: &mut FlatVoxelMap<OutputPoint>, pt: OutputPoint, inv_cs: f64| {
                        let key = make_key_for_inv(pt.x, pt.y, pt.z, inv_cs);
                        let (slot, inserted) = red.emplace(key, pt);
                        if !inserted {
                            let cand_dist = point_distance_sq(pt.x, pt.y, pt.z);
                            let ret_dist = point_distance_sq(slot.x, slot.y, slot.z);
                            if cand_dist < ret_dist
                                || (cand_dist == ret_dist && pt.height > slot.height)
                            {
                                *slot = pt;
                            }
                        }
                    };
                for entry in &self.output_cells_scratch.entries {
                    insert_reduced(&mut self.reduced_cells_scratch, entry.value, inv_csize);
                }
                for &pt in self.output_cells_scratch.overflow.values() {
                    insert_reduced(&mut self.reduced_cells_scratch, pt, inv_csize);
                }
                if self.reduced_cells_scratch.size() <= max_points {
                    std::mem::swap(
                        &mut self.output_cells_scratch,
                        &mut self.reduced_cells_scratch,
                    );
                    break;
                }
                coarse_size *= 1.25;
            }
        }

        let total_out = self.output_cells_scratch.size();
        let keep = if max_points == 0 {
            total_out
        } else {
            max_points.min(total_out)
        };
        if max_points > 0 && total_out > max_points {
            self.ranked_scratch.clear();
            self.ranked_scratch.reserve(total_out);
            for entry in &self.output_cells_scratch.entries {
                let pt = entry.value;
                self.ranked_scratch.push(RankedPoint {
                    pt,
                    distance_squared: point_distance_sq(pt.x, pt.y, pt.z),
                });
            }
            for &pt in self.output_cells_scratch.overflow.values() {
                self.ranked_scratch.push(RankedPoint {
                    pt,
                    distance_squared: point_distance_sq(pt.x, pt.y, pt.z),
                });
            }
            self.ranked_scratch.select_nth_unstable_by(keep - 1, |a, b| {
                a.distance_squared.total_cmp(&b.distance_squared)
            });
            self.ranked_scratch[..keep]
                .sort_by(|a, b| a.distance_squared.total_cmp(&b.distance_squared));
            self.last_points_scratch.reserve(keep * 4);
            for item in &self.ranked_scratch[..keep] {
                self.last_points_scratch.push(item.pt.x);
                self.last_points_scratch.push(item.pt.y);
                self.last_points_scratch.push(item.pt.z);
                self.last_points_scratch.push(item.pt.height);
            }
            return keep;
        }

        self.last_points_scratch.reserve(keep * 4);
        let mut added = 0usize;
        for entry in &self.output_cells_scratch.entries {
            if max_points > 0 && added >= keep {
                return added;
            }
            let pt = entry.value;
            self.last_points_scratch.push(pt.x);
            self.last_points_scratch.push(pt.y);
            self.last_points_scratch.push(pt.z);
            self.last_points_scratch.push(pt.height);
            added += 1;
        }
        for &pt in self.output_cells_scratch.overflow.values() {
            if max_points > 0 && added >= keep {
                return added;
            }
            self.last_points_scratch.push(pt.x);
            self.last_points_scratch.push(pt.y);
            self.last_points_scratch.push(pt.z);
            self.last_points_scratch.push(pt.height);
            added += 1;
        }
        added
    }

    pub fn prepare_snapshot_dynamic(&mut self, max_points: usize, now_s: f64) -> usize {
        self.prune(now_s);
        let _ = self.prepare_dynamic_clusters(0, now_s);
        self.last_points_scratch.clear();
        if self.current_dynamic_keys.is_empty() {
            return 0;
        }
        let dyn_total = self.current_dynamic_keys.size();
        let keep = if max_points == 0 {
            dyn_total
        } else {
            max_points.min(dyn_total)
        };
        self.last_points_scratch.reserve(keep * 4);
        let mut added = 0usize;
        for &packed in &self.current_dynamic_keys.keys {
            if max_points > 0 && added >= keep {
                return added;
            }
            if let Some(cell) = self.hit_cells.find_packed(packed) {
                self.last_points_scratch.push(cell.x);
                self.last_points_scratch.push(cell.y);
                self.last_points_scratch.push(cell.z);
                self.last_points_scratch.push(cell.height);
                added += 1;
            }
        }
        for &key in &self.current_dynamic_keys.overflow {
            if max_points > 0 && added >= keep {
                return added;
            }
            if let Some(cell) = self.hit_cells.find(key) {
                self.last_points_scratch.push(cell.x);
                self.last_points_scratch.push(cell.y);
                self.last_points_scratch.push(cell.z);
                self.last_points_scratch.push(cell.height);
                added += 1;
            }
        }
        added
    }

    pub fn prepare_snapshot_predicted_dynamic(&mut self, max_points: usize, now_s: f64) -> usize {
        self.last_points_scratch.clear();
        let prediction_budget = if max_points == 0 {
            MAX_DYNAMIC_PREDICTION_POINTS
        } else {
            MAX_DYNAMIC_PREDICTION_POINTS.min(max_points)
        };
        if prediction_budget == 0 {
            self.stats.predicted_points = 0;
            self.stats.prediction_clusters = 0;
            self.stats.prediction_horizon_s = DYNAMIC_PREDICTION_HORIZON_S;
            return 0;
        }

        let cluster_count = self.prepare_dynamic_clusters(MAX_PREDICTED_CLUSTERS, now_s);
        self.last_points_scratch
            .reserve(prediction_budget.min(cluster_count * 20) * 4);
        let mut added = 0usize;
        let mut predicted_clusters = 0usize;
        let mut budget_full = false;
        let min_speed = self.config.dynamic_min_speed_mps;
        let min_h = self.config.dynamic_min_height_m;
        let max_h = self.config.dynamic_max_height_m;

        for ci in 0..cluster_count {
            let cluster = self.last_clusters_scratch[ci];
            let speed = cluster.vx.hypot(cluster.vy);
            let h_f64 = cluster.height as f64;
            if !speed.is_finite()
                || speed < min_speed
                || !cluster.radius_xy.is_finite()
                || cluster.radius_xy < 0.0
                || !cluster.height.is_finite()
                || h_f64 < min_h
                || h_f64 > max_h
            {
                continue;
            }
            let mut dt = PREDICTION_STEP_S;
            while dt <= DYNAMIC_PREDICTION_HORIZON_S + 1e-9 {
                let x = (cluster.x + cluster.vx * dt) as f32;
                let y = (cluster.y + cluster.vy * dt) as f32;
                let z = (cluster.z + cluster.vz * dt) as f32;
                let extent = cluster.radius_xy as f32;
                let points: [[f32; 2]; 5] = [
                    [x, y],
                    [x + extent, y],
                    [x - extent, y],
                    [x, y + extent],
                    [x, y - extent],
                ];
                let mut cluster_added = false;
                for pt in &points {
                    if added >= prediction_budget {
                        budget_full = true;
                        break;
                    }
                    self.last_points_scratch.push(pt[0]);
                    self.last_points_scratch.push(pt[1]);
                    self.last_points_scratch.push(z);
                    self.last_points_scratch.push(cluster.height);
                    added += 1;
                    cluster_added = true;
                }
                if cluster_added && dt == PREDICTION_STEP_S {
                    predicted_clusters += 1;
                }
                if budget_full {
                    break;
                }
                dt += PREDICTION_STEP_S;
            }
            if budget_full {
                break;
            }
        }
        self.stats.predicted_points = added;
        self.stats.prediction_clusters = predicted_clusters;
        self.stats.prediction_horizon_s = DYNAMIC_PREDICTION_HORIZON_S;
        added
    }

    pub fn prepare_predicted_volumes(&mut self, now_s: f64) -> usize {
        let cluster_count = self.prepare_dynamic_clusters(MAX_PREDICTED_CLUSTERS, now_s);
        self.last_volumes_scratch.clear();
        let min_speed = self.config.dynamic_min_speed_mps;
        let max_speed = self.config.dynamic_max_speed_mps;
        let half_voxel = self.config.voxel_size_m * 0.5;
        for ci in 0..cluster_count {
            let cluster = self.last_clusters_scratch[ci];
            let speed = cluster.vx.hypot(cluster.vy);
            if !speed.is_finite() || speed < min_speed || speed > max_speed {
                continue;
            }
            let dz = cluster.vz * DYNAMIC_PREDICTION_HORIZON_S;
            self.last_volumes_scratch.push(LtPredictedVolume {
                start: [cluster.x, cluster.y, cluster.z],
                end: [
                    cluster.x + cluster.vx * DYNAMIC_PREDICTION_HORIZON_S,
                    cluster.y + cluster.vy * DYNAMIC_PREDICTION_HORIZON_S,
                    cluster.z + dz,
                ],
                radius: cluster.radius_xy + half_voxel,
                min_z: cluster.min_z + dz.min(0.0) - half_voxel,
                max_z: cluster.max_z + dz.max(0.0) + half_voxel,
            });
        }
        self.stats.prediction_clusters = self.last_volumes_scratch.len();
        self.stats.prediction_horizon_s = DYNAMIC_PREDICTION_HORIZON_S;
        self.last_volumes_scratch.len()
    }

    fn is_fov_edge_phantom(
        &self,
        cluster: &LtDynamicCluster,
        start: Option<&SupportProfile>,
        cur_stamp: f64,
    ) -> bool {
        if self.last_sensor_origin.valid == 0 {
            return false;
        }
        let ox = self.last_sensor_origin.x;
        let oy = self.last_sensor_origin.y;
        let oz = self.last_sensor_origin.z;
        let r_xy = (cluster.x - ox).hypot(cluster.y - oy);
        if !r_xy.is_finite() || r_xy <= 0.25 {
            return false;
        }
        const LOWER_FOV_RAD: f64 = -7.0 * PI / 180.0;
        const UPPER_FOV_RAD: f64 = 52.0 * PI / 180.0;
        const FOV_EDGE_TOL_RAD: f64 = 3.0 * PI / 180.0;

        let elev_c = (cluster.z - oz).atan2(r_xy);
        let near_lower = (elev_c - LOWER_FOV_RAD).abs() <= FOV_EDGE_TOL_RAD;
        let near_upper = (elev_c - UPPER_FOV_RAD).abs() <= FOV_EDGE_TOL_RAD;
        if !near_lower && !near_upper {
            return false;
        }

        // Near sensor vertical FoV limit: require observed ray-cleared/free trailing
        // space behind the cluster; FoV-clipped static terrain/ceilings vanish outside
        // the FoV without any clearing rays passing through the vacated voxels.
        let inv_voxel = self.inv_voxel_size;
        let min_free_s = (cur_stamp - cluster.age_s)
            .max(cur_stamp - self.config.ray_clearing_interval_s.max(0.25) - 0.1)
            - 1e-6;
        let has_vacated_free_at = |wx: f64, wy: f64, wz: f64| -> bool {
            let base = make_key_for_inv(wx as f32, wy as f32, wz as f32, inv_voxel);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let k = VoxelKey {
                        x: base.x + dx,
                        y: base.y + dy,
                        z: base.z,
                    };
                    if let Some(c) = self.hit_cells.find(k) {
                        if c.free_frames > 0 && c.last_free_s > c.last_hit_s {
                            return true;
                        }
                    } else if dx == 0 && dy == 0 {
                        if let Some(fc) = self.free_cells.find(k) {
                            if fc.last_free_s >= min_free_s {
                                return true;
                            }
                        }
                    }
                }
            }
            false
        };

        if let Some(s) = start {
            if has_vacated_free_at(s.cx, s.cy, s.cz) {
                return false;
            }
        }
        let speed = cluster.vx.hypot(cluster.vy);
        if speed > 1e-6 {
            let wake_d = cluster.radius_xy + self.config.voxel_size_m;
            let wx = cluster.x - (cluster.vx / speed) * wake_d;
            let wy = cluster.y - (cluster.vy / speed) * wake_d;
            if has_vacated_free_at(wx, wy, cluster.z) {
                return false;
            }
        }
        true
    }

    pub fn prepare_dynamic_clusters(&mut self, max_clusters: usize, now_s: f64) -> usize {
        self.prune(now_s);
        self.last_clusters_scratch.clear();
        self.last_observed_scratch.clear();
        if self.current_stamp_s >= 0.0
            && now_s >= self.current_stamp_s
            && now_s - self.current_stamp_s > self.config.dynamic_track_ttl_s
        {
            self.current_dynamic_keys.clear();
            self.cluster_tracks.clear();
            self.last_dynamic_clusters.clear();
            self.last_observed_clusters.clear();
            self.stats.dynamic_cells = 0;
            return 0;
        }
        if same_frame(self.last_cluster_update_s, self.current_stamp_s) {
            let keep = if max_clusters == 0 {
                self.last_dynamic_clusters.len()
            } else {
                max_clusters.min(self.last_dynamic_clusters.len())
            };
            self.last_clusters_scratch
                .extend_from_slice(&self.last_dynamic_clusters[..keep]);
            let obs_keep = if max_clusters == 0 {
                self.last_observed_clusters.len()
            } else {
                max_clusters.min(self.last_observed_clusters.len())
            };
            self.last_observed_scratch
                .extend_from_slice(&self.last_observed_clusters[..obs_keep]);
            return keep;
        }

        self.last_cluster_update_s = self.current_stamp_s;
        self.current_dynamic_keys.clear();
        self.last_dynamic_clusters.clear();
        self.last_observed_clusters.clear();

        let cur_hit_count = self.current_hit_packed.len() + self.current_hit_overflow.len();
        self.candidate_nodes_scratch.clear();
        self.candidate_nodes_scratch.reserve(cur_hit_count / 2);
        self.cluster_members_scratch.clear();

        let cur_stamp = self.current_stamp_s;
        let dyn_min_h = self.config.dynamic_min_height_m;
        let dyn_max_h = self.config.dynamic_max_height_m;

        // Every source list is already duplicate-free within one scan frame, so gather
        // skips hash-table construction completely on the common column-bitmask BFS path.
        if !self.current_stamp_repeated
            && self.current_hit_packed.len() * 4 >= self.hit_cells.entries.len()
        {
            for entry in &self.hit_cells.entries {
                let cell = &entry.value;
                if !same_frame(cell.last_hit_s, cur_stamp) || !is_obstacle(cell.state) {
                    continue;
                }
                let dh = cell.dynamic_height as f64;
                if dh < dyn_min_h || dh > dyn_max_h {
                    continue;
                }
                self.candidate_nodes_scratch.push(CandidateNode {
                    key: unpack_key(entry.packed),
                    x: cell.x,
                    y: cell.y,
                    z: cell.z,
                    dynamic_height: cell.dynamic_height,
                    next_in_col: u32::MAX,
                    entered_free_this_frame: cell.entered_free_on_last_hit,
                    visited: false,
                    in_grid: false,
                });
            }
        } else {
            for &packed in &self.current_hit_packed {
                if let Some(cell) = self.hit_cells.find_packed(packed) {
                    let dh = cell.dynamic_height as f64;
                    if is_obstacle(cell.state)
                        && same_frame(cell.last_hit_s, cur_stamp)
                        && dh >= dyn_min_h
                        && dh <= dyn_max_h
                    {
                        self.candidate_nodes_scratch.push(CandidateNode {
                            key: unpack_key(packed),
                            x: cell.x,
                            y: cell.y,
                            z: cell.z,
                            dynamic_height: cell.dynamic_height,
                            next_in_col: u32::MAX,
                            entered_free_this_frame: cell.entered_free_on_last_hit,
                            visited: false,
                            in_grid: false,
                        });
                    }
                }
            }
        }
        for &key in &self.current_hit_overflow {
            if let Some(cell) = self.hit_cells.find(key) {
                let dh = cell.dynamic_height as f64;
                if is_obstacle(cell.state)
                    && same_frame(cell.last_hit_s, cur_stamp)
                    && dh >= dyn_min_h
                    && dh <= dyn_max_h
                {
                    self.candidate_nodes_scratch.push(CandidateNode {
                        key,
                        x: cell.x,
                        y: cell.y,
                        z: cell.z,
                        dynamic_height: cell.dynamic_height,
                        next_in_col: u32::MAX,
                        entered_free_this_frame: cell.entered_free_on_last_hit,
                        visited: false,
                        in_grid: false,
                    });
                }
            }
        }

        struct Candidate {
            cluster: LtDynamicCluster,
            member_start: usize,
            member_len: usize,
            prior_free_cells: usize,
            support: SupportProfile,
        }
        let finish_cluster = |nodes: &[CandidateNode],
                              members: &mut Vec<u32>,
                              member_start: usize,
                              sx: f64,
                              sy: f64,
                              sz: f64,
                              prior_free_cells: usize,
                              min_cells: usize,
                              candidates: &mut Vec<Candidate>| {
            let member_len = members.len() - member_start;
            if member_len < min_cells {
                members.truncate(member_start);
                return;
            }
            let inv_m = 1.0 / (member_len as f64);
            let cx = sx * inv_m;
            let cy = sy * inv_m;
            let cz = sz * inv_m;
            let mut max_p = [f64::NEG_INFINITY; 8];
            let mut min_p = [f64::INFINITY; 8];
            let mut radius_xy_sq = 0.0f64;
            let mut height = 0.0f32;
            let mut c_min_z = f64::INFINITY;
            let mut c_max_z = f64::NEG_INFINITY;
            const C22: f64 = SUPPORT_DIRECTIONS[1][0];
            const S22: f64 = SUPPORT_DIRECTIONS[1][1];
            const C45: f64 = SUPPORT_DIRECTIONS[2][0];
            for &m_idx in &members[member_start..member_start + member_len] {
                let mnode = nodes[m_idx as usize];
                let mx = mnode.x as f64;
                let my = mnode.y as f64;
                let mz = mnode.z as f64;
                // 8 half-circle projections computed with 5 muls instead of 16.
                let mx_c22 = mx * C22;
                let my_s22 = my * S22;
                let mx_s22 = mx * S22;
                let my_c22 = my * C22;
                let projs = [
                    mx,
                    mx_c22 + my_s22,
                    (mx + my) * C45,
                    mx_s22 + my_c22,
                    my,
                    my_c22 - mx_s22,
                    (my - mx) * C45,
                    my_s22 - mx_c22,
                ];
                for d in 0..8 {
                    let proj = projs[d];
                    if proj > max_p[d] {
                        max_p[d] = proj;
                    }
                    if proj < min_p[d] {
                        min_p[d] = proj;
                    }
                }
                let ddx = mx - cx;
                let ddy = my - cy;
                radius_xy_sq = radius_xy_sq.max(ddx * ddx + ddy * ddy);
                height = height.max(mnode.dynamic_height);
                c_min_z = c_min_z.min(mz);
                c_max_z = c_max_z.max(mz);
            }
            let mut max_proj = [f64::NEG_INFINITY; 16];
            for d in 0..8 {
                max_proj[d] = max_p[d];
                max_proj[d + 8] = -min_p[d];
            }
            let support = SupportProfile { max_proj, cx, cy, cz };
            candidates.push(Candidate {
                cluster: LtDynamicCluster {
                    id: 0,
                    cells: member_len,
                    x: cx,
                    y: cy,
                    z: cz,
                    vx: 0.0,
                    vy: 0.0,
                    vz: 0.0,
                    age_s: 0.0,
                    confidence: 0.0,
                    radius_xy: radius_xy_sq.sqrt(),
                    min_z: c_min_z,
                    max_z: c_max_z,
                    height,
                },
                member_start,
                member_len,
                prior_free_cells,
                support,
            });
        };

        let mut candidates: Vec<Candidate> = Vec::new();
        let min_cells = self.config.dynamic_min_cells;

        if !self.candidate_nodes_scratch.is_empty() {
            let first_key = self.candidate_nodes_scratch[0].key;
            let mut min_x = first_key.x;
            let mut max_x = first_key.x;
            let mut min_y = first_key.y;
            let mut max_y = first_key.y;
            let mut min_z = first_key.z;
            let mut max_z = first_key.z;
            for node in &self.candidate_nodes_scratch {
                min_x = min_x.min(node.key.x);
                max_x = max_x.max(node.key.x);
                min_y = min_y.min(node.key.y);
                max_y = max_y.max(node.key.y);
                min_z = min_z.min(node.key.z);
                max_z = max_z.max(node.key.z);
            }
            let span_x = (max_x as i64) - (min_x as i64) + 1;
            let span_y = (max_y as i64) - (min_y as i64) + 1;
            let span_z = (max_z as i64) - (min_z as i64) + 1;
            let coords_safe = min_x.abs() <= SAFE_WINDOW_COORD_LIMIT
                && max_x.abs() <= SAFE_WINDOW_COORD_LIMIT
                && min_y.abs() <= SAFE_WINDOW_COORD_LIMIT
                && max_y.abs() <= SAFE_WINDOW_COORD_LIMIT
                && min_z.abs() <= SAFE_WINDOW_COORD_LIMIT
                && max_z.abs() <= SAFE_WINDOW_COORD_LIMIT;

            // Fast vertical-segment BFS: when all candidates fit in a <=384x384x64 box
            // (<=160k columns), pack each (x,y) column's Z profile into one u64 bitmask.
            // Eliminates hash-table construction/probes and checks 5x5x5 neighborhoods
            // per vertical column segment instead of per voxel.
            const MAX_COL_SPAN_XY: i64 = 384;
            const MAX_COL_CELLS: i64 = 160_000;
            let use_col_fast = coords_safe
                && span_x <= MAX_COL_SPAN_XY
                && span_y <= MAX_COL_SPAN_XY
                && span_z <= 64
                && span_x * span_y <= MAX_COL_CELLS;

            let node_count = self.candidate_nodes_scratch.len();
            if use_col_fast {
                let sx_u = span_x as usize;
                let sy_u = span_y as usize;
                let cells = sx_u * sy_u;
                if self.col_z_mask.len() < cells {
                    self.col_z_mask.resize(cells, 0);
                    self.col_head.resize(cells, u32::MAX);
                }
                self.col_touched.clear();
                for i in 0..node_count {
                    let k = self.candidate_nodes_scratch[i].key;
                    let xy = ((k.y - min_y) as usize) * sx_u + ((k.x - min_x) as usize);
                    let bit = 1u64 << ((k.z - min_z) as u32);
                    let prev_m = self.col_z_mask[xy];
                    if prev_m == 0 {
                        self.col_touched.push(xy as u32);
                    }
                    if (prev_m & bit) == 0 {
                        self.col_z_mask[xy] = prev_m | bit;
                        let head = self.col_head[xy];
                        self.candidate_nodes_scratch[i].next_in_col = head;
                        self.col_head[xy] = i as u32;
                    }
                }

                let col_z = &mut self.col_z_mask[..cells];
                let col_head = &self.col_head[..cells];
                let nodes = &self.candidate_nodes_scratch;
                let gx_max = sx_u - 1;
                let gy_max = sy_u - 1;

                // Seed BFS directly from touched columns (~4x fewer checks than scanning all nodes).
                for &s_xy_u32 in &self.col_touched {
                    let s_xy = s_xy_u32 as usize;
                    while col_z[s_xy] != 0 {
                        let col0 = col_z[s_xy];
                        let seg0 = expand_col_seg(col0 & col0.wrapping_neg(), col0);
                        let all0 = seg0 == col0;
                        col_z[s_xy] = col0 & !seg0;
                        let s_ry = s_xy / sx_u;
                        let s_rx = s_xy - s_ry * sx_u;
                        self.seg_queue_scratch.clear();
                        self.seg_queue_scratch.push((s_rx as u16, s_ry as u16, seg0));
                        let mut q_head = 0usize;
                        let mut sx = 0.0f64;
                        let mut sy = 0.0f64;
                        let mut sz = 0.0f64;
                        let member_start = self.cluster_members_scratch.len();
                        let mut prior_free_cells = 0usize;

                        let mut emit_col_seg =
                            |xy: usize, seg: u64, all_in_col: bool, members: &mut Vec<u32>| {
                                let mut idx = col_head[xy];
                                if all_in_col {
                                    while idx != u32::MAX {
                                        let n = &nodes[idx as usize];
                                        sx += n.x as f64;
                                        sy += n.y as f64;
                                        sz += n.z as f64;
                                        members.push(idx);
                                        if n.entered_free_this_frame {
                                            prior_free_cells += 1;
                                        }
                                        idx = n.next_in_col;
                                    }
                                } else {
                                    while idx != u32::MAX {
                                        let n = &nodes[idx as usize];
                                        let bit = 1u64 << ((n.key.z - min_z) as u32);
                                        if (seg & bit) != 0 {
                                            sx += n.x as f64;
                                            sy += n.y as f64;
                                            sz += n.z as f64;
                                            members.push(idx);
                                            if n.entered_free_this_frame {
                                                prior_free_cells += 1;
                                            }
                                        }
                                        idx = n.next_in_col;
                                    }
                                }
                            };
                        emit_col_seg(s_xy, seg0, all0, &mut self.cluster_members_scratch);

                        while q_head < self.seg_queue_scratch.len() {
                            let (ux_u16, uy_u16, seg) = self.seg_queue_scratch[q_head];
                            q_head += 1;
                            let ux = ux_u16 as usize;
                            let uy = uy_u16 as usize;
                            let q_z = seg | (seg << 1) | (seg << 2) | (seg >> 1) | (seg >> 2);
                            let nx0 = ux.saturating_sub(2);
                            let nx1 = (ux + 2).min(gx_max);
                            let ny0 = uy.saturating_sub(2);
                            let ny1 = (uy + 2).min(gy_max);
                            for ny in ny0..=ny1 {
                                let row = ny * sx_u;
                                let mut row_or = 0u64;
                                for &c in &col_z[row + nx0..=row + nx1] {
                                    row_or |= c;
                                }
                                if (row_or & q_z) == 0 {
                                    continue;
                                }
                                for nx in nx0..=nx1 {
                                    let nxy = row + nx;
                                    let col = col_z[nxy];
                                    let hit = col & q_z;
                                    if hit == 0 {
                                        continue;
                                    }
                                    let nseg = expand_col_seg(hit, col);
                                    let all_col = nseg == col;
                                    col_z[nxy] = col & !nseg;
                                    emit_col_seg(
                                        nxy,
                                        nseg,
                                        all_col,
                                        &mut self.cluster_members_scratch,
                                    );
                                    self.seg_queue_scratch.push((nx as u16, ny as u16, nseg));
                                }
                            }
                        }

                        finish_cluster(
                            nodes,
                            &mut self.cluster_members_scratch,
                            member_start,
                            sx,
                            sy,
                            sz,
                            prior_free_cells,
                            min_cells,
                            &mut candidates,
                        );
                    }
                }

                // BFS clears every touched col_z_mask bit to 0; reset col_head in O(touched_cols).
                for &xy in &self.col_touched {
                    debug_assert_eq!(self.col_z_mask[xy as usize], 0);
                    self.col_head[xy as usize] = u32::MAX;
                }
                self.col_touched.clear();
            } else {
                // Fallback for oversized spans (>384xy or >64z) or extreme coordinates.
                self.candidate_index_scratch.clear();
                self.candidate_index_scratch.reserve(node_count.max(256));
                for i in 0..node_count {
                    let key = self.candidate_nodes_scratch[i].key;
                    let _ = self.candidate_index_scratch.emplace(key, i as u32);
                }
                let mut gx0 = min_x;
                let mut gx1 = max_x;
                let mut gy0 = min_y;
                let mut gy1 = max_y;
                let mut gz0 = min_z;
                let mut gz1 = max_z;
                let use_grid = coords_safe;
                let mut all_in_grid = coords_safe;
                const MAX_CAND_GRID_BITS: i64 = 3_200_000;
                const MAX_CAND_GRID_SPAN_XY: i64 = 384;
                let padded_span_x = (span_x + 63) & !63;
                let total_grid_bits = padded_span_x
                    .saturating_mul(span_y)
                    .saturating_mul(span_z);
                if use_grid
                    && (span_x > MAX_CAND_GRID_SPAN_XY
                        || span_y > MAX_CAND_GRID_SPAN_XY
                        || span_z > (MAX_CAND_GRID_Z as i64)
                        || total_grid_bits > MAX_CAND_GRID_BITS)
                {
                    all_in_grid = false;
                    let anchor = if self.last_sensor_origin.valid != 0 {
                        self.make_key(
                            self.last_sensor_origin.x as f32,
                            self.last_sensor_origin.y as f32,
                            self.last_sensor_origin.z as f32,
                        )
                    } else {
                        first_key
                    };
                    let cx = anchor.x.clamp(min_x, max_x);
                    let cy = anchor.y.clamp(min_y, max_y);
                    let cz = anchor.z.clamp(min_z, max_z);
                    let cap_z = MAX_CAND_GRID_Z.min(span_z as i32).max(1);
                    let cap_xy = (((MAX_CAND_GRID_BITS / (cap_z as i64)) as f64).sqrt() as i32)
                        .clamp(MAX_CAND_GRID_XY, MAX_CAND_GRID_SPAN_XY as i32);
                    gx0 = min_x.max(cx - cap_xy / 2);
                    gx1 = max_x.min(gx0 + cap_xy - 1);
                    gy0 = min_y.max(cy - cap_xy / 2);
                    gy1 = max_y.min(gy0 + cap_xy - 1);
                    gz0 = min_z.max(cz - cap_z / 2);
                    gz1 = max_z.min(gz0 + cap_z - 1);
                }
                if use_grid {
                    self.candidate_grid.reset(gx0, gx1, gy0, gy1, gz0, gz1);
                    for node in &mut self.candidate_nodes_scratch {
                        if self.candidate_grid.contains(node.key.x, node.key.y, node.key.z) {
                            let bit = self
                                .candidate_grid
                                .bit_index(node.key.x, node.key.y, node.key.z);
                            self.candidate_grid.set(bit);
                            node.in_grid = true;
                        }
                    }
                }

                for start_i in 0..node_count {
                    if self.candidate_nodes_scratch[start_i].visited {
                        continue;
                    }
                    self.candidate_nodes_scratch[start_i].visited = true;
                    if self.candidate_nodes_scratch[start_i].in_grid {
                        let sk = self.candidate_nodes_scratch[start_i].key;
                        let bit = self.candidate_grid.bit_index(sk.x, sk.y, sk.z);
                        self.candidate_grid.clear_bit(bit);
                    }
                    self.cluster_queue_scratch.clear();
                    self.cluster_queue_scratch.push(start_i as u32);
                    let mut q_head = 0usize;
                    let mut sx = 0.0f64;
                    let mut sy = 0.0f64;
                    let mut sz = 0.0f64;
                    let member_start = self.cluster_members_scratch.len();
                    let mut prior_free_cells = 0usize;

                    while q_head < self.cluster_queue_scratch.len() {
                        let u = self.cluster_queue_scratch[q_head] as usize;
                        q_head += 1;
                        let unode = self.candidate_nodes_scratch[u];
                        let key = unode.key;
                        sx += unode.x as f64;
                        sy += unode.y as f64;
                        sz += unode.z as f64;
                        self.cluster_members_scratch.push(u as u32);
                        if unode.entered_free_this_frame {
                            prior_free_cells += 1;
                        }
                        if use_grid {
                            let nx0_i = (gx0 as i64).max((key.x as i64) - 2);
                            let nx1_i = (gx1 as i64).min((key.x as i64) + 2);
                            let ny0_i = (gy0 as i64).max((key.y as i64) - 2);
                            let ny1_i = (gy1 as i64).min((key.y as i64) + 2);
                            let nz0_i = (gz0 as i64).max((key.z as i64) - 2);
                            let nz1_i = (gz1 as i64).min((key.z as i64) + 2);
                            if nx0_i <= nx1_i && ny0_i <= ny1_i && nz0_i <= nz1_i {
                                let nx0 = nx0_i as i32;
                                let x_count = (nx1_i - nx0_i + 1) as u32;
                                let rel_x0 = (nx0 - gx0) as usize;
                                let word_x = rel_x0 >> 6;
                                let shift = (rel_x0 & 63) as u32;
                                let x_mask = (1u64 << x_count) - 1;
                                let crosses = shift + x_count > 64;
                                let row_words = self.candidate_grid.row_words;
                                let plane_words = row_words * (self.candidate_grid.sy as usize);
                                let ux0 = (nx0 as i64 + PACKED_BIAS) as u64;
                                for nz in (nz0_i as i32)..=(nz1_i as i32) {
                                    let z_w = ((nz - gz0) as usize) * plane_words + word_x;
                                    let uz = (nz as i64 + PACKED_BIAS) as u64;
                                    for ny in (ny0_i as i32)..=(ny1_i as i32) {
                                        let w_idx = z_w + ((ny - gy0) as usize) * row_words;
                                        let mut raw = self.candidate_grid.words[w_idx] >> shift;
                                        if crosses {
                                            raw |= self.candidate_grid.words[w_idx + 1]
                                                << (64 - shift);
                                        }
                                        let mut mask = (raw & x_mask) as u32;
                                        if mask == 0 {
                                            continue;
                                        }
                                        self.candidate_grid.words[w_idx] &=
                                            !((mask as u64) << shift);
                                        if crosses {
                                            self.candidate_grid.words[w_idx + 1] &=
                                                !((mask as u64) >> (64 - shift));
                                        }
                                        let yz_packed =
                                            (((ny as i64 + PACKED_BIAS) as u64) << 21) | uz;
                                        while mask != 0 {
                                            let bit = mask.trailing_zeros();
                                            mask &= mask - 1;
                                            let packed = ((ux0 + bit as u64) << 42) | yz_packed;
                                            if let Some(&v_u32) =
                                                self.candidate_index_scratch.find_packed(packed)
                                            {
                                                let v = v_u32 as usize;
                                                if !self.candidate_nodes_scratch[v].visited {
                                                    self.candidate_nodes_scratch[v].visited = true;
                                                    self.cluster_queue_scratch.push(v_u32);
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        let fully_in_grid = use_grid
                            && key.x >= gx0 + 2
                            && key.x <= gx1 - 2
                            && key.y >= gy0 + 2
                            && key.y <= gy1 - 2
                            && key.z >= gz0 + 2
                            && key.z <= gz1 - 2;
                        if !all_in_grid && !fully_in_grid {
                            for dx in -2..=2 {
                                for dy in -2..=2 {
                                    for dz in -2..=2 {
                                        if dx == 0 && dy == 0 && dz == 0 {
                                            continue;
                                        }
                                        let next = VoxelKey {
                                            x: key.x + dx,
                                            y: key.y + dy,
                                            z: key.z + dz,
                                        };
                                        if use_grid
                                            && self.candidate_grid.contains(next.x, next.y, next.z)
                                        {
                                            continue;
                                        }
                                        if let Some(&v_u32) =
                                            self.candidate_index_scratch.find(next)
                                        {
                                            let v = v_u32 as usize;
                                            if !self.candidate_nodes_scratch[v].visited {
                                                self.candidate_nodes_scratch[v].visited = true;
                                                self.cluster_queue_scratch.push(v_u32);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }

                    finish_cluster(
                        &self.candidate_nodes_scratch,
                        &mut self.cluster_members_scratch,
                        member_start,
                        sx,
                        sy,
                        sz,
                        prior_free_cells,
                        min_cells,
                        &mut candidates,
                    );
                }
            }
        }

        candidates.sort_by(|a, b| b.cluster.cells.cmp(&a.cluster.cells));

        let mut matched = vec![false; self.cluster_tracks.len()];
        let mut next_tracks = Vec::with_capacity(candidates.len() + self.cluster_tracks.len());

        for mut candidate in candidates {
            let cluster = &mut candidate.cluster;
            let min_free_req = ((0.05 * (cluster.cells as f64)).ceil() as usize).max(2);
            let has_free_evidence_single = candidate.prior_free_cells >= min_free_req;
            let curr_free_ratio =
                (candidate.prior_free_cells as f64) / (cluster.cells.max(1) as f64);

            let mut best_distance = f64::INFINITY;
            let mut best_index = self.cluster_tracks.len();
            for (i, trk) in self.cluster_tracks.iter().enumerate() {
                if matched[i] {
                    continue;
                }
                let predict_dt = (cur_stamp - trk.last_seen_s).max(0.0);
                let dx = cluster.x - (trk.x + trk.vx * predict_dt);
                let dy = cluster.y - (trk.y + trk.vy * predict_dt);
                let dz = cluster.z - (trk.z + trk.vz * predict_dt);
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                if dist < best_distance {
                    best_distance = dist;
                    best_index = i;
                }
            }

            let mut track = ClusterTrack::default();
            if best_index < self.cluster_tracks.len()
                && best_distance <= self.config.dynamic_match_distance_m
            {
                let previous = &self.cluster_tracks[best_index];
                matched[best_index] = true;
                let dt = (cur_stamp - previous.last_seen_s).max(1e-3);
                let raw_vx = (cluster.x - previous.x) / dt;
                let raw_vy = (cluster.y - previous.y) / dt;
                let raw_vz = (cluster.z - previous.z) / dt;
                let raw_speed = raw_vx.hypot(raw_vy);
                let previous_speed = previous.vx.hypot(previous.vy);
                cluster.vx = if previous.observations > 1 {
                    0.5 * previous.vx + 0.5 * raw_vx
                } else {
                    raw_vx
                };
                cluster.vy = if previous.observations > 1 {
                    0.5 * previous.vy + 0.5 * raw_vy
                } else {
                    raw_vy
                };
                cluster.vz = if previous.observations > 1 {
                    0.5 * previous.vz + 0.5 * raw_vz
                } else {
                    raw_vz
                };
                let direction_cos = if previous_speed > 1e-6 && raw_speed > 1e-6 {
                    (previous.vx * raw_vx + previous.vy * raw_vy) / (previous_speed * raw_speed)
                } else {
                    1.0
                };
                // An already-confirmed actor making a sharp turn (>~72 deg juke) should keep its
                // track and snap velocity to the new heading instead of dropping out for 4 frames.
                let confirmed_turn = previous.confirmed
                    && raw_speed >= self.config.dynamic_min_speed_mps
                    && raw_speed <= self.config.dynamic_max_speed_mps
                    && raw_vz.abs() <= self.config.dynamic_max_z_speed_mps
                    && direction_cos < self.config.dynamic_min_dir_cos;
                if confirmed_turn {
                    cluster.vx = raw_vx;
                    cluster.vy = raw_vy;
                    cluster.vz = raw_vz;
                }
                // De-confirm immediately when an actor stops abruptly instead of coasting on EMA.
                let min_raw_speed = 0.45 * self.config.dynamic_min_speed_mps;
                let raw_stalled = raw_speed < min_raw_speed
                    || (previous_speed >= 0.4
                        && raw_speed
                            < self.config.dynamic_min_speed_mps.min(0.25 * previous_speed));
                if raw_stalled {
                    cluster.vx = raw_vx;
                    cluster.vy = raw_vy;
                    cluster.vz = raw_vz;
                }
                let plausible_xy = confirmed_turn
                    || (!raw_stalled
                        && cluster.vx.hypot(cluster.vy) >= self.config.dynamic_min_speed_mps
                        && raw_speed <= self.config.dynamic_max_speed_mps
                        && (previous.moving_frames == 0
                            || direction_cos >= self.config.dynamic_min_dir_cos));
                if previous.confirmed
                    && plausible_xy
                    && raw_speed >= self.config.dynamic_min_speed_mps
                    && raw_vz.abs() > self.config.dynamic_max_z_speed_mps
                {
                    matched[best_index] = false;
                    continue;
                }
                let plausible_motion =
                    plausible_xy && raw_vz.abs() <= self.config.dynamic_max_z_speed_mps;
                // 3-frame rolling free-evidence window keeps slow walkers (0.30-0.45 m/s)
                // stable across single quantized frames with <5% newly entered voxels.
                let (hist_cells, hist_total, hist_len) = if plausible_motion {
                    let prev_len = (previous.free_hist_len as usize).min(3);
                    let mut hc = [0usize; 3];
                    let mut ht = [0usize; 3];
                    if prev_len < 3 {
                        hc[..prev_len].copy_from_slice(&previous.free_hist_cells[..prev_len]);
                        ht[..prev_len].copy_from_slice(&previous.free_hist_total[..prev_len]);
                        hc[prev_len] = candidate.prior_free_cells;
                        ht[prev_len] = cluster.cells;
                        (hc, ht, (prev_len + 1) as u8)
                    } else {
                        hc[0] = previous.free_hist_cells[1];
                        hc[1] = previous.free_hist_cells[2];
                        hc[2] = candidate.prior_free_cells;
                        ht[0] = previous.free_hist_total[1];
                        ht[1] = previous.free_hist_total[2];
                        ht[2] = cluster.cells;
                        (hc, ht, 3u8)
                    }
                } else {
                    (
                        [candidate.prior_free_cells, 0, 0],
                        [cluster.cells, 0, 0],
                        1u8,
                    )
                };
                track.free_hist_cells = hist_cells;
                track.free_hist_total = hist_total;
                track.free_hist_len = hist_len;
                let win_len = hist_len as usize;
                let win_free: usize = hist_cells[..win_len].iter().sum();
                let win_total: usize = hist_total[..win_len].iter().sum();
                let avg_cells = (win_total as f64) / (win_len.max(1) as f64);
                let win_min_free_req = ((0.05 * avg_cells).ceil() as usize).max(2);
                let has_free_evidence =
                    has_free_evidence_single || (plausible_motion && win_free >= win_min_free_req);
                let leading_free_ratio = if candidate.prior_free_cells > 0 {
                    let win_ratio = (win_free as f64) / (win_total.max(1) as f64);
                    curr_free_ratio.max(win_ratio)
                } else {
                    0.0
                };
                cluster.id = previous.id;
                cluster.age_s = previous.age_s + dt;
                track.id = previous.id;
                track.age_s = cluster.age_s;
                track.observations = previous.observations + 1;
                track.moving_frames = if plausible_motion {
                    previous.moving_frames + 1
                } else {
                    0
                };
                track.free_evidence_frames = (if plausible_motion {
                    previous.free_evidence_frames
                } else {
                    0
                }) + u32::from(has_free_evidence);
                if confirmed_turn {
                    if let Some(&prev_sup) = previous.support_history.back() {
                        track.support_history.push_back(prev_sup);
                    }
                    track.support_history.push_back(candidate.support);
                } else if plausible_motion {
                    track.support_history = previous.support_history.clone();
                    track.support_history.push_back(candidate.support);
                    while track.support_history.len() > (self.config.dynamic_confirm_frames as usize)
                    {
                        track.support_history.pop_front();
                    }
                } else {
                    track.support_history.push_back(candidate.support);
                }
                let required_motion_frames = self.config.dynamic_confirm_frames - 1;
                let support_translated = if previous.confirmed
                    && plausible_motion
                    && track.support_history.len() < (self.config.dynamic_confirm_frames as usize)
                {
                    // Preserve continuity for 1-2 frames while support history refills after a turn.
                    true
                } else {
                    track.support_history.len() >= (self.config.dynamic_confirm_frames as usize)
                        && has_rigid_shift(
                            track.support_history.front().unwrap(),
                            track.support_history.back().unwrap(),
                            self.config.voxel_size_m,
                            leading_free_ratio,
                        )
                };
                let mut confirmed = track.observations >= self.config.dynamic_confirm_frames
                    && track.moving_frames >= required_motion_frames
                    && track.free_evidence_frames >= self.config.dynamic_free_min_frames
                    && support_translated;
                if confirmed
                    && self.is_fov_edge_phantom(cluster, track.support_history.front(), cur_stamp)
                {
                    confirmed = false;
                }
                track.confirmed = confirmed;
            } else {
                cluster.id = self.next_cluster_id;
                self.next_cluster_id = self.next_cluster_id.wrapping_add(1);
                cluster.age_s = 0.0;
                track.id = cluster.id;
                track.age_s = 0.0;
                track.observations = 1;
                track.moving_frames = 0;
                track.free_evidence_frames = u32::from(has_free_evidence_single);
                track.free_hist_cells = [candidate.prior_free_cells, 0, 0];
                track.free_hist_total = [cluster.cells, 0, 0];
                track.free_hist_len = 1;
                track.confirmed = false;
                track.support_history.push_back(candidate.support);
            }
            track.x = cluster.x;
            track.y = cluster.y;
            track.z = cluster.z;
            track.vx = cluster.vx;
            track.vy = cluster.vy;
            track.vz = cluster.vz;
            track.last_seen_s = cur_stamp;
            if track.confirmed {
                cluster.confidence = (0.5 * (cluster.cells as f64)
                    / (self.config.dynamic_min_cells as f64)
                    + 0.5 * (track.observations as f64)
                        / (self.config.dynamic_confirm_frames as f64))
                    .min(1.0);
                track.confidence = cluster.confidence;
                self.last_dynamic_clusters.push(*cluster);
                self.last_observed_clusters.push(*cluster);
                for &m_idx in &self.cluster_members_scratch
                    [candidate.member_start..candidate.member_start + candidate.member_len]
                {
                    self.current_dynamic_keys
                        .insert(self.candidate_nodes_scratch[m_idx as usize].key);
                }
            }
            track.cells = cluster.cells;
            track.radius_xy = cluster.radius_xy;
            track.height = cluster.height;
            track.min_z = cluster.min_z;
            track.max_z = cluster.max_z;
            next_tracks.push(track);
        }

        for (i, trk) in self.cluster_tracks.iter().enumerate() {
            if i < matched.len() && matched[i] {
                continue;
            }
            let unseen_s = (cur_stamp - trk.last_seen_s).max(0.0);
            if unseen_s <= self.config.dynamic_track_ttl_s + 1e-9 {
                next_tracks.push(trk.clone());
                if trk.confirmed {
                    let ttl = self.config.dynamic_track_ttl_s.max(1e-6);
                    let confidence_scale = (1.0 - unseen_s / ttl).clamp(0.0, 1.0);
                    self.last_dynamic_clusters.push(LtDynamicCluster {
                        id: trk.id,
                        cells: trk.cells,
                        x: trk.x + trk.vx * unseen_s,
                        y: trk.y + trk.vy * unseen_s,
                        z: trk.z + trk.vz * unseen_s,
                        vx: trk.vx,
                        vy: trk.vy,
                        vz: trk.vz,
                        age_s: trk.age_s + unseen_s,
                        confidence: trk.confidence * confidence_scale,
                        radius_xy: trk.radius_xy,
                        min_z: trk.min_z + trk.vz * unseen_s,
                        max_z: trk.max_z + trk.vz * unseen_s,
                        height: trk.height,
                    });
                }
            }
        }

        self.cluster_tracks = next_tracks;
        self.last_dynamic_clusters
            .sort_by(|a, b| b.cells.cmp(&a.cells));
        self.last_observed_clusters
            .sort_by(|a, b| b.cells.cmp(&a.cells));
        self.stats.dynamic_cells = self.current_dynamic_keys.size();

        let keep = if max_clusters == 0 {
            self.last_dynamic_clusters.len()
        } else {
            max_clusters.min(self.last_dynamic_clusters.len())
        };
        self.last_clusters_scratch
            .extend_from_slice(&self.last_dynamic_clusters[..keep]);
        let obs_keep = if max_clusters == 0 {
            self.last_observed_clusters.len()
        } else {
            max_clusters.min(self.last_observed_clusters.len())
        };
        self.last_observed_scratch
            .extend_from_slice(&self.last_observed_clusters[..obs_keep]);
        keep
    }

}
