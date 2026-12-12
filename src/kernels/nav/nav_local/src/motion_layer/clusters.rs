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
            for shard in &self.hit_cells.shards {
                for entry in &shard.map.entries {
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

        // Direct coarse-inflated fast path when inflated count will exceed `max_points`:
        // avoids inflating thousands of cells into a large fine hash table only to immediately
        // collapse them during coarse reduction. Preserves full disk coverage and nearest-to-origin
        // / max-height tie-breaking per coarse voxel.
        let mut coarse_size_used: Option<f64> = None;
        let est_inflated_for_coarse = self
            .stats
            .obstacle_cells
            .saturating_mul(self.inflation_offsets.len().clamp(1, 3));
        if max_points > 0 && est_inflated_for_coarse > max_points {
            let est_fine = est_inflated_for_coarse as f64;
            let initial_ratio = (est_fine / (max_points as f64)).cbrt();
            let coarse_size = (voxel_size_m * initial_ratio.max(1.0)).max(voxel_size_m);
            let inv_csize = 1.0 / coarse_size;
            let r_m = self.config.inflation_radius_m;

            self.output_cells_scratch.clear();
            self.output_cells_scratch
                .reserve((max_points.saturating_mul(2)).max(256));

            let offsets = &self.inflation_offsets;
            let out_map = &mut self.output_cells_scratch;
            let mut process_coarse = |cell: &Cell| {
                if !is_obstacle(cell.state) || cell.hits < min_hits {
                    return;
                }
                let base_x = cell.x as f64;
                let base_y = cell.y as f64;
                let dz = (cell.z as f64) - origin_z;
                let dz2 = dz * dz;
                let cz = fast_floor_i32((cell.z as f64) * inv_csize);
                let kx0 = fast_floor_i32((base_x - r_m) * inv_csize);
                let kx1 = fast_floor_i32((base_x + r_m) * inv_csize);
                let ky0 = fast_floor_i32((base_y - r_m) * inv_csize);
                let ky1 = fast_floor_i32((base_y + r_m) * inv_csize);

                // Common fast path: disk touches at most a 2x2 coarse footprint (1-4 cells).
                // Collapse all `offsets` into at most 4 register slots before touching the hash map.
                if kx1 - kx0 <= 1 && ky1 - ky0 <= 1 {
                    let mut best_d2 = [f64::INFINITY; 4];
                    let mut best_xy = [(0.0_f32, 0.0_f32); 4];
                    if kx0 == kx1 && ky0 == ky1 {
                        let rel_ox = origin_x - base_x;
                        let rel_oy = origin_y - base_y;
                        let mut best = offsets[0];
                        let mut best_score = rel_ox * best.dx_m + rel_oy * best.dy_m - best.half_r2;
                        for &off in &offsets[1..] {
                            let score = rel_ox * off.dx_m + rel_oy * off.dy_m - off.half_r2;
                            if score > best_score {
                                best_score = score;
                                best = off;
                            }
                        }
                        let px = (base_x + best.dx_m) as f32;
                        let py = (base_y + best.dy_m) as f32;
                        let dx = (px as f64) - origin_x;
                        let dy = (py as f64) - origin_y;
                        best_d2[0] = dx * dx + dy * dy + dz2;
                        best_xy[0] = (px, py);
                    } else {
                        for &off in offsets {
                            let px_f64 = base_x + off.dx_m;
                            let py_f64 = base_y + off.dy_m;
                            let kx = fast_floor_i32(px_f64 * inv_csize);
                            let ky = fast_floor_i32(py_f64 * inv_csize);
                            let slot_i = (((kx - kx0).clamp(0, 1) as usize) << 1)
                                | ((ky - ky0).clamp(0, 1) as usize);
                            let dx = px_f64 - origin_x;
                            let dy = py_f64 - origin_y;
                            let d2 = dx * dx + dy * dy + dz2;
                            if d2 < best_d2[slot_i] {
                                best_d2[slot_i] = d2;
                                best_xy[slot_i] = (px_f64 as f32, py_f64 as f32);
                            }
                        }
                    }
                    for slot_i in 0..4usize {
                        if !best_d2[slot_i].is_finite() {
                            continue;
                        }
                        let key = VoxelKey {
                            x: kx0 + ((slot_i >> 1) as i32),
                            y: ky0 + ((slot_i & 1) as i32),
                            z: cz,
                        };
                        let (px, py) = best_xy[slot_i];
                        let pt = OutputPoint {
                            x: px,
                            y: py,
                            z: cell.z,
                            height: cell.height,
                        };
                        let (slot, inserted) = out_map.emplace(key, pt);
                        if !inserted {
                            let ret_dist = point_distance_sq(slot.x, slot.y, slot.z);
                            if best_d2[slot_i] < ret_dist
                                || (best_d2[slot_i] == ret_dist && pt.height > slot.height)
                            {
                                *slot = pt;
                            }
                        }
                    }
                    return;
                }
                for &off in offsets {
                    let px = (base_x + off.dx_m) as f32;
                    let py = (base_y + off.dy_m) as f32;
                    let key = VoxelKey {
                        x: fast_floor_i32((px as f64) * inv_csize),
                        y: fast_floor_i32((py as f64) * inv_csize),
                        z: cz,
                    };
                    let pt = OutputPoint {
                        x: px,
                        y: py,
                        z: cell.z,
                        height: cell.height,
                    };
                    let (slot, inserted) = out_map.emplace(key, pt);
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
            };
            for shard in &self.hit_cells.shards {
                for entry in &shard.map.entries {
                    process_coarse(&entry.value);
                }
            }
            for cell in self.hit_cells.overflow.values() {
                process_coarse(cell);
            }
            coarse_size_used = Some(coarse_size);
        } else {
            let est_inflated = self
                .stats
                .obstacle_cells
                .saturating_mul(self.inflation_offsets.len().clamp(2, 6))
                .max(self.hit_cells.size());
            self.output_cells_scratch.clear();
            self.output_cells_scratch.reserve(est_inflated);
            let safe_min = PACKED_MIN + self.inflation_steps;
            let safe_max = PACKED_MAX - self.inflation_steps;
            let inflate_cell = |out_map: &mut FlatVoxelMap<OutputPoint>,
                                offsets: &[InflationOffset],
                                base_key: VoxelKey,
                                base_packed: Option<u64>,
                                cell: &Cell| {
                if !is_obstacle(cell.state) || cell.hits < min_hits {
                    return;
                }
                let base_x = cell.x as f64;
                let base_y = cell.y as f64;
                if let Some(bp) = base_packed.filter(|_| {
                    base_key.x >= safe_min
                        && base_key.x <= safe_max
                        && base_key.y >= safe_min
                        && base_key.y <= safe_max
                }) {
                    for off in offsets {
                        let pk = bp.wrapping_add(off.packed_delta);
                        let inflated = OutputPoint {
                            x: (base_x + off.dx_m) as f32,
                            y: (base_y + off.dy_m) as f32,
                            z: cell.z,
                            height: cell.height,
                        };
                        let (slot, inserted) = out_map.emplace_packed(pk, inflated);
                        if !inserted && inflated.height > slot.height {
                            *slot = inflated;
                        }
                    }
                    return;
                }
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

            for shard in &self.hit_cells.shards {
                for entry in &shard.map.entries {
                    inflate_cell(
                        &mut self.output_cells_scratch,
                        &self.inflation_offsets,
                        unpack_key(entry.packed),
                        Some(entry.packed),
                        &entry.value,
                    );
                }
            }
            for cell in self.hit_cells.overflow.values() {
                inflate_cell(
                    &mut self.output_cells_scratch,
                    &self.inflation_offsets,
                    make_key_for_inv(cell.x, cell.y, cell.z, inv_voxel),
                    None,
                    cell,
                );
            }
        }
        if self.output_cells_scratch.is_empty() {
            return 0;
        }

        if max_points > 0 && self.output_cells_scratch.size() > max_points {
            self.reduced_cells_scratch.clear();
            let mut coarse_size = if let Some(prev_cs) = coarse_size_used {
                let ratio = (self.output_cells_scratch.size() as f64) / (max_points as f64);
                prev_cs * ratio.cbrt().max(1.25)
            } else {
                let ratio = (self.output_cells_scratch.size() as f64) / (max_points as f64);
                voxel_size_m * ratio.cbrt().max(1.0)
            };
            for _attempt in 0..8 {
                self.reduced_cells_scratch.clear();
                self.reduced_cells_scratch
                    .reserve(self.output_cells_scratch.size().min(max_points * 2));
                let inv_csize = 1.0 / coarse_size;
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
                let next_ratio =
                    (self.reduced_cells_scratch.size() as f64) / (max_points as f64);
                coarse_size *= next_ratio.powf(0.45).max(1.25);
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
        // Expire stale conformal inflation once all dynamic tracks have cleared for > 8 s so a
        // past juking actor never permanently over-pads later calm corridor encounters.
        if self.cluster_tracks.is_empty()
            && self.cp_len > 0
            && self.last_cp_score_s >= 0.0
            && now_s.is_finite()
            && (now_s - self.last_cp_score_s) > 8.0
        {
            self.cp_len = 0;
            self.cp_head = 0;
            self.cp_quantile_m = 0.0;
        }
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
        const FOV_EDGE_TOL_RAD: f64 = 3.0 * PI / 180.0;

        let elev_c = (cluster.z - oz).atan2(r_xy);
        let near_lower = (elev_c - self.sensor_min_elev_rad).abs() <= FOV_EDGE_TOL_RAD;
        let near_upper = (elev_c - self.sensor_max_elev_rad).abs() <= FOV_EDGE_TOL_RAD;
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

        // Dynablox ever-free clustering: restrict dynamic candidates to voxels with prior
        // verified free-space evidence (`cell.had_free_obs`) so moving actors never bridge
        // into sloped terrain, curbs, or newly-revealed static walls during 5x5x5 BFS.
        if !self.current_stamp_repeated
            && self.current_hit_packed.len() * 4 >= self.hit_cells.packed_len()
        {
            for shard in &self.hit_cells.shards {
                for entry in &shard.map.entries {
                    let cell = &entry.value;
                    if !same_frame(cell.last_hit_s, cur_stamp)
                        || !is_obstacle(cell.state)
                        || !cell.had_free_obs
                    {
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
                        strong_free: cell.strong_free_obs,
                        entered_free_this_frame: cell.entered_free_on_last_hit,
                        visited: false,
                        in_grid: false,
                    });
                }
            }
        } else {
            for &packed in &self.current_hit_packed {
                if let Some(cell) = self.hit_cells.find_packed(packed) {
                    let dh = cell.dynamic_height as f64;
                    if is_obstacle(cell.state)
                        && cell.had_free_obs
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
                            strong_free: cell.strong_free_obs,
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
                    && cell.had_free_obs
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
                        strong_free: cell.strong_free_obs,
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
            strong_free_cells: usize,
            support: SupportProfile,
        }
        let finish_cluster = |nodes: &[CandidateNode],
                              members: &mut Vec<u32>,
                              member_start: usize,
                              sx: f64,
                              sy: f64,
                              sz: f64,
                              prior_free_cells: usize,
                              strong_free_cells: usize,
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
                strong_free_cells,
                support,
            });
        };

        let mut candidates: Vec<Candidate> = Vec::new();
        let raw_min_cells = self.config.dynamic_min_cells;
        // Allow smaller ever-free cores (>= 3 voxels) exclusively to keep already-confirmed
        // moving tracks alive when entering narrow near-sensor clearing cones; new tracks still
        // require the full `raw_min_cells` threshold.
        let has_confirmed_tracks = self.cluster_tracks.iter().any(|t| t.confirmed);
        let min_cells = if has_confirmed_tracks {
            raw_min_cells.min(3)
        } else {
            raw_min_cells
        };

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
            const MAX_COL_SPAN_XY: i64 = 512;
            const MAX_COL_CELLS: i64 = 262_144;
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
                        let mut strong_free_cells = 0usize;

                        // Always test `(seg & bit) != 0`: `col_head[xy]` retains earlier segments
                        // even after `col_z[xy]` clears them, so `seg == col_z[xy]` does NOT mean
                        // the whole column belongs to this segment.
                        let mut emit_col_seg = |xy: usize, seg: u64, members: &mut Vec<u32>| {
                            let mut idx = col_head[xy];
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
                                    if n.strong_free {
                                        strong_free_cells += 1;
                                    }
                                }
                                idx = n.next_in_col;
                            }
                        };
                        emit_col_seg(s_xy, seg0, &mut self.cluster_members_scratch);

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
                                    col_z[nxy] = col & !nseg;
                                    emit_col_seg(nxy, nseg, &mut self.cluster_members_scratch);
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
                            strong_free_cells,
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
                    let mut strong_free_cells = 0usize;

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
                        if unode.strong_free {
                            strong_free_cells += 1;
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
                        strong_free_cells,
                        min_cells,
                        &mut candidates,
                    );
                }
            }
        }

        candidates.sort_by(|a, b| {
            b.cluster
                .cells
                .cmp(&a.cluster.cells)
                .then_with(|| a.cluster.x.total_cmp(&b.cluster.x))
                .then_with(|| a.cluster.y.total_cmp(&b.cluster.y))
                .then_with(|| a.cluster.z.total_cmp(&b.cluster.z))
        });

        let mut matched = vec![false; self.cluster_tracks.len()];
        let mut next_tracks = Vec::with_capacity(candidates.len() + self.cluster_tracks.len());
        let mut new_cp_scores = [0.0_f64; 16];
        let mut new_cp_count = 0usize;

        for mut candidate in candidates {
            let below_min_cells = candidate.member_len < raw_min_cells;
            let cluster = &mut candidate.cluster;
            let min_free_req = ((0.05 * (cluster.cells as f64)).ceil() as usize).max(2);
            let has_free_evidence_single = candidate.prior_free_cells >= min_free_req;
            let curr_free_ratio =
                (candidate.prior_free_cells as f64) / (cluster.cells.max(1) as f64);

            let mut best_distance = f64::INFINITY;
            let mut best_index = self.cluster_tracks.len();
            for (i, trk) in self.cluster_tracks.iter().enumerate() {
                if matched[i] || (below_min_cells && !trk.confirmed) {
                    continue;
                }
                let predict_dt = (cur_stamp - trk.last_seen_s).max(0.0);
                let dx = cluster.x - (trk.x + trk.vx * predict_dt);
                let dy = cluster.y - (trk.y + trk.vy * predict_dt);
                let dz = cluster.z - (trk.z + trk.vz * predict_dt);
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                // Confirmed moving tracks tolerate modest curvature/occlusion drift during
                // association while unconfirmed candidates keep the strict match gate.
                let gate = if trk.confirmed {
                    let trk_speed = trk.vx.hypot(trk.vy);
                    let curve_slack = (predict_dt * trk_speed * 0.25)
                        .min(0.35 * self.config.dynamic_match_distance_m);
                    self.config.dynamic_match_distance_m + curve_slack
                } else {
                    self.config.dynamic_match_distance_m
                };
                if dist <= gate && dist < best_distance {
                    best_distance = dist;
                    best_index = i;
                }
            }

            let mut track = ClusterTrack::default();
            if best_index < self.cluster_tracks.len() {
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
                let (hist_cells, hist_strong, hist_total, hist_len) = if plausible_motion {
                    let prev_len = (previous.free_hist_len as usize).min(3);
                    let mut hc = [0usize; 3];
                    let mut hs = [0usize; 3];
                    let mut ht = [0usize; 3];
                    if prev_len < 3 {
                        hc[..prev_len].copy_from_slice(&previous.free_hist_cells[..prev_len]);
                        hs[..prev_len].copy_from_slice(&previous.free_hist_strong[..prev_len]);
                        ht[..prev_len].copy_from_slice(&previous.free_hist_total[..prev_len]);
                        hc[prev_len] = candidate.prior_free_cells;
                        hs[prev_len] = candidate.strong_free_cells;
                        ht[prev_len] = cluster.cells;
                        (hc, hs, ht, (prev_len + 1) as u8)
                    } else {
                        hc[0] = previous.free_hist_cells[1];
                        hc[1] = previous.free_hist_cells[2];
                        hc[2] = candidate.prior_free_cells;
                        hs[0] = previous.free_hist_strong[1];
                        hs[1] = previous.free_hist_strong[2];
                        hs[2] = candidate.strong_free_cells;
                        ht[0] = previous.free_hist_total[1];
                        ht[1] = previous.free_hist_total[2];
                        ht[2] = cluster.cells;
                        (hc, hs, ht, 3u8)
                    }
                } else {
                    (
                        [candidate.prior_free_cells, 0, 0],
                        [candidate.strong_free_cells, 0, 0],
                        [cluster.cells, 0, 0],
                        1u8,
                    )
                };
                track.free_hist_cells = hist_cells;
                track.free_hist_strong = hist_strong;
                track.free_hist_total = hist_total;
                track.free_hist_len = hist_len;
                let win_len = hist_len as usize;
                let win_free: usize = hist_cells[..win_len].iter().sum();
                let win_strong: usize = hist_strong[..win_len].iter().sum();
                let win_total: usize = hist_total[..win_len].iter().sum();
                let avg_cells = (win_total as f64) / (win_len.max(1) as f64);
                let win_min_free_req = ((0.05 * avg_cells).ceil() as usize).max(2);
                let has_free_evidence =
                    has_free_evidence_single || (plausible_motion && win_free >= win_min_free_req);
                // `win_strong` sums strong-free voxels across all `win_len` frames, so scale its
                // confirmation density threshold against `win_total` (not single-frame `avg_cells`).
                let win_min_strong_req = ((0.05 * (win_total as f64)).ceil() as usize).max(4);
                let strong_void_ok = self.config.free_min_frames < 2
                    || previous.confirmed
                    || win_strong >= win_min_strong_req;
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
                    && strong_void_ok
                    && support_translated;
                if confirmed
                    && self.is_fov_edge_phantom(cluster, track.support_history.front(), cur_stamp)
                {
                    confirmed = false;
                }
                // Static-wall / hedge sliding guard: once a cluster's centroid has displaced
                // completely clear of its confirmation start position (`disp > r + 2*voxel`),
                // that vacated start footprint must not still be solidly hit in the current scan.
                if confirmed {
                    if let Some(s) = track.support_history.front() {
                        let disp = (cluster.x - s.cx).hypot(cluster.y - s.cy);
                        if disp > cluster.radius_xy + 2.0 * self.config.voxel_size_m {
                            let base = make_key_for_inv(
                                s.cx as f32,
                                s.cy as f32,
                                s.cz as f32,
                                self.inv_voxel_size,
                            );
                            let mut start_hits = 0usize;
                            for dx in -1..=1 {
                                for dy in -1..=1 {
                                    if let Some(c) = self.hit_cells.find(VoxelKey {
                                        x: base.x + dx,
                                        y: base.y + dy,
                                        z: base.z,
                                    }) {
                                        if same_frame(c.last_hit_s, cur_stamp) {
                                            start_hits += 1;
                                        }
                                    }
                                }
                            }
                            if start_hits >= 2 {
                                confirmed = false;
                            }
                        } else if !previous.confirmed
                            && disp >= 2.0 * self.config.voxel_size_m
                            && candidate.strong_free_cells * 4 < cluster.cells
                        {
                            // Reject weak-void glints sliding across a static parked car or wall
                            // when the trailing surface directly behind the cluster is solidly Static.
                            let inv_d = 1.0 / disp;
                            let wake_d = cluster.radius_xy + 1.5 * self.config.voxel_size_m;
                            let wx = cluster.x - (cluster.x - s.cx) * inv_d * wake_d;
                            let wy = cluster.y - (cluster.y - s.cy) * inv_d * wake_d;
                            let base = make_key_for_inv(
                                wx as f32,
                                wy as f32,
                                cluster.z as f32,
                                self.inv_voxel_size,
                            );
                            let mut static_wake = 0usize;
                            for dx in -1..=1 {
                                for dy in -1..=1 {
                                    for dz in -1..=1 {
                                        if let Some(c) = self.hit_cells.find(VoxelKey {
                                            x: base.x + dx,
                                            y: base.y + dy,
                                            z: base.z + dz,
                                        }) {
                                            if c.state == CellState::Static
                                                && same_frame(c.last_hit_s, cur_stamp)
                                            {
                                                static_wake += 1;
                                            }
                                        }
                                    }
                                }
                            }
                            if static_wake >= 4 {
                                confirmed = false;
                            }
                        }
                    }
                }
                // Flat grazing-ground wafer guard (3D multi-beam LiDAR only): a wide, 1-voxel-tall
                // horizontal stripe below the sensor is an inter-ring road/sidewalk artifact, not
                // a volumetric moving actor.
                if confirmed
                    && self.last_sensor_origin.valid != 0
                    && (self.observed_max_elev_rad - self.observed_min_elev_rad)
                        >= 10.0 * PI / 180.0
                    && cluster.z < self.last_sensor_origin.z - 0.50
                {
                    let z_span = (cluster.max_z - cluster.min_z).max(0.0);
                    if cluster.radius_xy >= 2.5 * self.config.voxel_size_m
                        && z_span <= (1.8 * self.config.voxel_size_m).max(0.20)
                        && z_span < 0.30 * cluster.radius_xy
                    {
                        confirmed = false;
                    }
                }
                track.confirmed = confirmed;
                track.pred_hist = previous.pred_hist;
                track.pred_hist_len = previous.pred_hist_len;
                track.pred_hist_head = previous.pred_hist_head;
                track.conformal_pad_m = previous.conformal_pad_m;
                let sensor_dist = if self.last_sensor_origin.valid != 0 {
                    (cluster.x - self.last_sensor_origin.x)
                        .hypot(cluster.y - self.last_sensor_origin.y)
                } else {
                    2.0
                };
                let max_cp_range = (self.config.ray_clear_max_range_m - 0.8).max(2.5);
                if previous.confirmed
                    && previous.observations >= 6
                    && sensor_dist >= 1.2
                    && sensor_dist <= max_cp_range
                    && self.cp_max_pad_m > 0.0
                {
                    // Cross-track multi-step conformal residual over [0.22, 0.65] s lookback
                    // (arXiv:2601.02948): perpendicular error to prior velocity is immune to
                    // longitudinal single-sided LiDAR crescent shift on steady walkers while
                    // spiking immediately on lateral jukes and sudden cut-ins.
                    let hist_n = (previous.pred_hist_len as usize).min(CP_TRACK_HIST);
                    let mut best_dt_err = f64::INFINITY;
                    let mut best_pred_err = None;
                    for hi in 0..hist_n {
                        let (hs, hx, hy, hvx, hvy) = previous.pred_hist[hi];
                        let dt_h = cur_stamp - hs;
                        let h_spd = hvx.hypot(hvy);
                        if (0.22..=0.65).contains(&dt_h)
                            && h_spd >= self.config.dynamic_min_speed_mps * 0.5
                        {
                            let d_target = (dt_h - 0.45).abs();
                            if d_target < best_dt_err {
                                best_dt_err = d_target;
                                let ex = cluster.x - (hx + hvx * dt_h);
                                let ey = cluster.y - (hy + hvy * dt_h);
                                let lat_err = (ex * (-hvy) + ey * hvx).abs() / h_spd;
                                let lon_err = (ex * hvx + ey * hvy).abs() / h_spd;
                                let eff_err = lat_err.max(0.45 * lon_err);
                                best_pred_err = Some((eff_err, dt_h));
                            }
                        }
                    }
                    if let Some((err_m, dt_h)) = best_pred_err {
                        let quant_floor = (1.60 * self.config.voxel_size_m).max(0.13);
                        let norm_score = ((err_m - quant_floor).max(0.0)
                            * (0.50 / dt_h).clamp(0.65, 1.45))
                        .clamp(0.0, self.cp_max_pad_m);
                        if new_cp_count < new_cp_scores.len() {
                            new_cp_scores[new_cp_count] = norm_score;
                            new_cp_count += 1;
                        }
                        let prev_pad = previous.conformal_pad_m;
                        track.conformal_pad_m = if norm_score > prev_pad {
                            0.65 * norm_score + 0.35 * prev_pad
                        } else {
                            0.85 * prev_pad + 0.15 * norm_score
                        }
                        .clamp(0.0, self.cp_max_pad_m);
                    }
                }
            } else {
                if below_min_cells {
                    continue;
                }
                cluster.id = self.next_cluster_id;
                self.next_cluster_id = self.next_cluster_id.wrapping_add(1);
                cluster.age_s = 0.0;
                track.id = cluster.id;
                track.age_s = 0.0;
                track.observations = 1;
                track.moving_frames = 0;
                track.free_evidence_frames = u32::from(has_free_evidence_single);
                track.free_hist_cells = [candidate.prior_free_cells, 0, 0];
                track.free_hist_strong = [candidate.strong_free_cells, 0, 0];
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
            let ph_idx = (track.pred_hist_head as usize) % CP_TRACK_HIST;
            track.pred_hist[ph_idx] = (cur_stamp, cluster.x, cluster.y, cluster.vx, cluster.vy);
            track.pred_hist_head = ((ph_idx + 1) % CP_TRACK_HIST) as u8;
            if (track.pred_hist_len as usize) < CP_TRACK_HIST {
                track.pred_hist_len += 1;
            }
            let mut emitted = *cluster;
            if track.confirmed {
                emitted.confidence = (0.5 * (emitted.cells as f64)
                    / (self.config.dynamic_min_cells as f64)
                    + 0.5 * (track.observations as f64)
                        / (self.config.dynamic_confirm_frames as f64))
                    .min(1.0);
                track.confidence = emitted.confidence;

                // Post-confirmation bounded non-Static rim recovery: recover trailing/crescent
                // Occupied voxels (never Static walls, never below core min_z) so physical body
                // radius and point coverage match the true actor without ever bridging to static
                // terrain during candidate clustering.
                let mem_slice = &self.cluster_members_scratch
                    [candidate.member_start..candidate.member_start + candidate.member_len];
                let mut core_min_zk = i32::MAX;
                let mut min_fx = f64::INFINITY;
                let mut max_fx = f64::NEG_INFINITY;
                let mut min_fy = f64::INFINITY;
                let mut max_fy = f64::NEG_INFINITY;
                let mut rim_queue: Vec<(VoxelKey, u8, u8)> = Vec::with_capacity(mem_slice.len() * 2);
                for &m_idx in mem_slice {
                    let n = self.candidate_nodes_scratch[m_idx as usize];
                    core_min_zk = core_min_zk.min(n.key.z);
                    min_fx = min_fx.min(n.x as f64);
                    max_fx = max_fx.max(n.x as f64);
                    min_fy = min_fy.min(n.y as f64);
                    max_fy = max_fy.max(n.y as f64);
                    self.current_dynamic_keys.insert(n.key);
                    rim_queue.push((n.key, 0, 0));
                }
                rim_queue.sort_unstable_by(|a, b| {
                    a.0.z
                        .cmp(&b.0.z)
                        .then_with(|| a.0.y.cmp(&b.0.y))
                        .then_with(|| a.0.x.cmp(&b.0.x))
                });
                let max_rim_r = (emitted.radius_xy + 0.55).min(emitted.radius_xy * 2.5 + 0.35);
                let max_rim_r2 = max_rim_r * max_rim_r;
                // Keep horizontal rim expansion strictly bounded (<= 5 hops, <= max_rim_r) while
                // allowing vertical climb along an open-sky pedestrian's own non-Static torso.
                let max_z_hops = (2.0 * self.inv_voxel_size).ceil().clamp(6.0, 28.0) as u8;
                let max_rim_cells = (candidate.member_len * 6).max(160);
                let mut rim_added = 0usize;
                let mut rim_pts: Vec<(f64, f64)> = Vec::new();
                let mut rq_head = 0usize;
                while rq_head < rim_queue.len() && rim_added < max_rim_cells {
                    let (uk, xy_depth, z_depth) = rim_queue[rq_head];
                    rq_head += 1;
                    if xy_depth >= 5 && z_depth >= max_z_hops {
                        continue;
                    }
                    // Keep horizontal expansion tight (`-1..=1`) while using `dz in -2..=2`
                    // (matching main 5x5x5 clustering) so 1-voxel vertical LiDAR ring gaps
                    // never slice off an open-sky pedestrian's upper torso.
                    for dx in -1..=1 {
                        for dy in -1i32..=1 {
                            for dz in -2i32..=2 {
                                if dx == 0 && dy == 0 && dz == 0 {
                                    continue;
                                }
                                let next_xy = xy_depth + u8::from(dx != 0 || dy != 0);
                                let next_z = z_depth + (dz.unsigned_abs() as u8);
                                if next_xy > 5 || next_z > max_z_hops {
                                    continue;
                                }
                                let nk = VoxelKey {
                                    x: uk.x + dx,
                                    y: uk.y + dy,
                                    z: uk.z + dz,
                                };
                                if nk.z < core_min_zk {
                                    continue;
                                }
                                let Some(nc) = self.hit_cells.find(nk) else {
                                    continue;
                                };
                                if nc.state != CellState::Occupied
                                    || !same_frame(nc.last_hit_s, cur_stamp)
                                {
                                    continue;
                                }
                                let dh = nc.dynamic_height as f64;
                                if dh < dyn_min_h || dh > dyn_max_h {
                                    continue;
                                }
                                let nx = nc.x as f64;
                                let ny = nc.y as f64;
                                let nz = nc.z as f64;
                                let rx = nx - cluster.x;
                                let ry = ny - cluster.y;
                                if rx * rx + ry * ry > max_rim_r2 {
                                    continue;
                                }
                                if !self.current_dynamic_keys.insert(nk) {
                                    continue;
                                }
                                min_fx = min_fx.min(nx);
                                max_fx = max_fx.max(nx);
                                min_fy = min_fy.min(ny);
                                max_fy = max_fy.max(ny);
                                emitted.min_z = emitted.min_z.min(nz);
                                emitted.max_z = emitted.max_z.max(nz);
                                emitted.height = emitted.height.max(nc.dynamic_height);
                                rim_pts.push((nx, ny));
                                rim_added += 1;
                                if (next_xy < 5 || next_z < max_z_hops) && rim_added < max_rim_cells
                                {
                                    rim_queue.push((nk, next_xy, next_z));
                                }
                                if rim_added >= max_rim_cells {
                                    break;
                                }
                            }
                            if rim_added >= max_rim_cells {
                                break;
                            }
                        }
                        if rim_added >= max_rim_cells {
                            break;
                        }
                    }
                }
                if rim_added > 0 {
                    let mid_x = 0.5 * (min_fx + max_fx);
                    let mid_y = 0.5 * (min_fy + max_fy);
                    let mut r2 = 0.0f64;
                    for &m_idx in mem_slice {
                        let n = self.candidate_nodes_scratch[m_idx as usize];
                        let ddx = (n.x as f64) - mid_x;
                        let ddy = (n.y as f64) - mid_y;
                        r2 = r2.max(ddx * ddx + ddy * ddy);
                    }
                    for &(nx, ny) in &rim_pts {
                        let ddx = nx - mid_x;
                        let ddy = ny - mid_y;
                        r2 = r2.max(ddx * ddx + ddy * ddy);
                    }
                    emitted.x = mid_x;
                    emitted.y = mid_y;
                    emitted.radius_xy = r2.sqrt().max(cluster.radius_xy);
                    emitted.cells += rim_added;
                }
                self.last_dynamic_clusters.push(emitted);
                self.last_observed_clusters.push(emitted);
            }
            track.cells = emitted.cells;
            track.radius_xy = emitted.radius_xy;
            track.height = emitted.height;
            track.min_z = emitted.min_z;
            track.max_z = emitted.max_z;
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

        for &sc in &new_cp_scores[..new_cp_count] {
            self.push_conformal_score(sc, cur_stamp);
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
