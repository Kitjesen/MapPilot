//! Dynamic clustering, 16-direction rigid-shift tracking, and ranked obstacle snapshots.

use super::*;

#[inline(always)]
fn expand_col_seg(mut seg: u128, col: u128) -> u128 {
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
    let (dx, dy) = (end.cx - start.cx, end.cy - start.cy);
    let disp = dx.hypot(dy);
    if !disp.is_finite() || disp <= 1e-6 {
        return false;
    }
    let dir = (dy.atan2(dx) / (PI / 8.0)).round().rem_euclid(16.0) as usize & 15;
    let opp = (dir + 8) & 15;
    let ek_disp = dx * SUPPORT_DIRECTIONS[dir][0] + dy * SUPPORT_DIRECTIONS[dir][1];
    if !ek_disp.is_finite() || ek_disp <= 1e-6 {
        return false;
    }
    let dmax = end.max_proj[dir] - start.max_proj[dir];
    let dmin = start.max_proj[opp] - end.max_proj[opp];
    if dmin.min(dmax) >= 0.45 * ek_disp && (dmax - dmin).abs() <= 0.75 * ek_disp + voxel_size_m {
        return true;
    }
    // Blind-corner emergence: trailing edge stays occluded/pinned while leading face advances into free air.
    ek_disp >= 0.14 && dmax >= 0.65 * ek_disp && dmin >= -voxel_size_m && leading_free_ratio >= 0.25
}

impl MotionLayer {
    #[inline]
    fn apply_cluster_limit(&mut self, max_clusters: usize) -> usize {
        let cap = |len: usize| if max_clusters == 0 { len } else { max_clusters.min(len) };
        self.last_clusters_keep = cap(self.last_clusters_scratch.len());
        self.last_observed_keep = cap(self.last_observed_scratch.len());
        self.last_clusters_keep
    }

    pub fn prepare_predicted_volumes(&mut self, now_s: f64) -> usize {
        self.prepare_predicted_volumes_with_static(now_s, |_, _, _| false)
    }

    pub fn prepare_predicted_volumes_with_static<F>(
        &mut self,
        now_s: f64,
        is_persistent_static: F,
    ) -> usize
    where
        F: Fn(f64, f64, f64) -> bool,
    {
        let cluster_count = self.prepare_dynamic_clusters_with_static(
            MAX_PREDICTED_CLUSTERS,
            now_s,
            is_persistent_static,
        );
        self.last_volumes_scratch.clear();
        let (min_speed, max_speed) = (self.config.dynamic_min_speed_mps, self.config.dynamic_max_speed_mps);
        let half_voxel = self.config.voxel_size_m * 0.5;
        for &cluster in &self.last_clusters_scratch[..cluster_count] {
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
        let (ox, oy, oz) = (self.last_sensor_origin.x, self.last_sensor_origin.y, self.last_sensor_origin.z);
        let r_xy = (cluster.x - ox).hypot(cluster.y - oy);
        if !r_xy.is_finite() || r_xy <= 0.25 {
            return false;
        }
        const FOV_EDGE_TOL_RAD: f64 = 3.0 * PI / 180.0;
        let elev_c = (cluster.z - oz).atan2(r_xy);
        if (elev_c - self.sensor_min_elev_rad).abs() > FOV_EDGE_TOL_RAD
            && (elev_c - self.sensor_max_elev_rad).abs() > FOV_EDGE_TOL_RAD
        {
            return false;
        }

        let min_free_s = (cur_stamp - cluster.age_s)
            .max(cur_stamp - self.config.ray_clearing_interval_s.max(0.25) - 0.1)
            - 1e-6;
        let has_vacated_free_at = |wx: f64, wy: f64, wz: f64| -> bool {
            let base = make_key_for_inv(wx as f32, wy as f32, wz as f32, self.inv_voxel_size);
            self.count_hit_cells_box(base, -1..=1, -1..=1, 0..=0, 1, |c| {
                c.free_frames > 0 && c.last_free_s > c.last_hit_s
            }) > 0
                || (self.hit_cells.find(base).is_none()
                    && self.free_cells.find(base).is_some_and(|fc| fc.last_free_s >= min_free_s))
        };

        if start.is_some_and(|s| has_vacated_free_at(s.cx, s.cy, s.cz)) {
            return false;
        }
        let speed = cluster.vx.hypot(cluster.vy);
        if speed > 1e-6 {
            let wake_d = cluster.radius_xy + self.config.voxel_size_m;
            if has_vacated_free_at(
                cluster.x - (cluster.vx / speed) * wake_d,
                cluster.y - (cluster.vy / speed) * wake_d,
                cluster.z,
            ) {
                return false;
            }
        }
        true
    }

    // Reject static-structure phantoms across walls, cylinders/barrels, columns, racks, and corners.
    fn is_static_structure_phantom(
        &self,
        cluster: &LtDynamicCluster,
        support: &SupportProfile,
        member_start: usize,
        member_len: usize,
        cur_stamp: f64,
    ) -> bool {
        let speed = cluster.vx.hypot(cluster.vy);
        if !speed.is_finite() || speed <= 1e-6 || member_len == 0 {
            return false;
        }
        let voxel = self.config.voxel_size_m;
        let (mut min_width, mut min_dir) = (f64::INFINITY, 0usize);
        for d in 0..8 {
            let w = (support.max_proj[d] + support.max_proj[d + 8]).max(0.0);
            if w < min_width {
                (min_width, min_dir) = (w, d);
            }
        }
        let tan_dir = (min_dir + 4) % 8;
        let tan_opp = tan_dir + 8;
        let wall_len = (support.max_proj[tan_dir] + support.max_proj[tan_opp]).max(0.0);

        let super_min = self.config.static_min_frames.saturating_mul(2).max(6);
        let is_super = |c: &Cell| !c.had_free_obs && c.state == CellState::Static && c.hit_frames >= super_min;
        let members = &self.cluster_members_scratch[member_start..member_start + member_len];
        let (mut adj_pure_static, mut adj_static_cell, mut col_near_above, mut col_wall_above) = (0, 0, 0, 0);
        for &m_idx in members {
            let k = self.candidate_nodes_scratch[m_idx as usize].key;
            let (mut touches_multi, mut touches_static) = (false, false);
            self.count_hit_cells_box(k, -1..=1, -1..=1, 0..=0, 1, |c| {
                if !c.had_free_obs && is_obstacle(c.state) && c.hit_frames >= 2 {
                    touches_multi = true;
                    if c.state == CellState::Static {
                        touches_static = true;
                    }
                }
                touches_static
            });
            adj_pure_static += usize::from(touches_multi);
            adj_static_cell += usize::from(touches_static);
            let near_above = self.count_hit_cells_box(k, -1..=1, -1..=1, 1..=3, 1, is_super) > 0;
            let wall_above = near_above || self.count_hit_cells_box(k, -1..=1, -1..=1, 4..=5, 1, is_super) > 0;
            col_near_above += usize::from(near_above);
            col_wall_above += usize::from(wall_above);
        }
        if col_near_above * 5 >= member_len * 3
            || (min_width <= 3.5 * voxel && adj_static_cell * 3 >= member_len * 2)
        {
            return true;
        }
        if min_width > 2.5 * voxel {
            return false;
        }
        if adj_pure_static * 2 >= member_len
            || (wall_len >= (4.0 * voxel).max(2.0 * min_width) && col_wall_above * 2 >= member_len)
        {
            return true;
        }
        if min_width > 2.2 * voxel || wall_len < (4.0 * voxel).max(2.5 * min_width) {
            return false;
        }
        let [ux, uy] = SUPPORT_DIRECTIONS[tan_dir];
        let (nx, ny) = (-uy, ux);
        let c_proj = cluster.x * ux + cluster.y * uy;
        let (min_u, max_u) = (-(support.max_proj[tan_opp] + c_proj), support.max_proj[tan_dir] - c_proj);
        let count_wall_hits = |base_u: f64, sign: f64| -> usize {
            let mut hits = 0usize;
            for step in 2..=4 {
                let d = base_u + sign * (step as f64) * voxel;
                let (wx, wy) = (cluster.x + ux * d, cluster.y + uy * d);
                for off_n in -1..=1 {
                    let base = make_key_for_inv(
                        (wx + nx * (off_n as f64) * voxel) as f32,
                        (wy + ny * (off_n as f64) * voxel) as f32,
                        cluster.z as f32,
                        self.inv_voxel_size,
                    );
                    hits += self.count_hit_cells_box(base, 0..=0, 0..=0, -1..=3, usize::MAX, |c| {
                        is_obstacle(c.state)
                            && (c.state == CellState::Static || same_frame(c.last_hit_s, cur_stamp))
                    });
                }
            }
            hits
        };
        let (neg_hits, pos_hits) = (count_wall_hits(min_u, -1.0), count_wall_hits(max_u, 1.0));
        (neg_hits >= 3 && pos_hits >= 3)
            || ((neg_hits >= 3 || pos_hits >= 3) && adj_pure_static * 5 >= member_len)
    }

    // Cross-check confirmed dynamic clusters against long-horizon persistent static occupancy.
    fn is_persistent_static_phantom<F>(
        &self,
        cluster: &LtDynamicCluster,
        member_start: usize,
        member_len: usize,
        is_persistent_static: &F,
    ) -> bool
    where
        F: Fn(f64, f64, f64) -> bool,
    {
        let speed = cluster.vx.hypot(cluster.vy);
        if !speed.is_finite() || speed <= 1e-6 || member_len == 0 {
            return false;
        }
        let (ux, uy) = (cluster.vx / speed, cluster.vy / speed);
        let members = &self.cluster_members_scratch[member_start..member_start + member_len];
        let (mut sat_cells, mut lead_total, mut lead_sat, mut above_sat) = (0, 0, 0, 0);
        for &m_idx in members {
            let n = self.candidate_nodes_scratch[m_idx as usize];
            let (mx, my, mz) = (n.x as f64, n.y as f64, n.z as f64);
            let at_sat = is_persistent_static(mx, my, mz);
            sat_cells += usize::from(at_sat);
            if (mx - cluster.x) * ux + (my - cluster.y) * uy >= 0.0 {
                lead_total += 1;
                lead_sat += usize::from(at_sat);
            }
            if [0.12, 0.22, 0.32].into_iter().any(|dz| is_persistent_static(mx, my, mz + dz)) {
                above_sat += 1;
            }
        }
        (sat_cells * 2 >= member_len && lead_sat * 2 >= lead_total.max(1))
            || above_sat * 3 >= member_len * 2
    }

    pub(super) fn prepare_dynamic_clusters_with_static<F>(
        &mut self,
        max_clusters: usize,
        now_s: f64,
        is_persistent_static: F,
    ) -> usize
    where
        F: Fn(f64, f64, f64) -> bool,
    {
        self.prune(now_s);
        if self.current_stamp_s >= 0.0
            && now_s >= self.current_stamp_s
            && now_s - self.current_stamp_s > self.config.dynamic_track_ttl_s
        {
            self.current_dynamic_keys.clear();
            self.cluster_tracks.clear();
            self.last_clusters_scratch.clear();
            self.last_observed_scratch.clear();
            return self.apply_cluster_limit(max_clusters);
        }
        if same_frame(self.last_cluster_update_s, self.current_stamp_s) {
            return self.apply_cluster_limit(max_clusters);
        }

        self.last_cluster_update_s = self.current_stamp_s;
        self.current_dynamic_keys.clear();
        self.last_clusters_scratch.clear();
        self.last_observed_scratch.clear();
        self.candidate_nodes_scratch.clear();
        self.candidate_nodes_scratch.reserve(self.current_hit_packed.len() / 2);
        self.cluster_members_scratch.clear();

        let cur_stamp = self.current_stamp_s;
        let (dyn_min_h, dyn_max_h) = (self.config.dynamic_min_height_m, self.config.dynamic_max_height_m);

        // Dynablox ever-free clustering: restrict dynamic candidates to voxels with prior free evidence.
        let mut push_cand = |packed: u64, cell: &Cell| {
            let h = cell.height as f64;
            if is_obstacle(cell.state)
                && cell.had_free_obs
                && same_frame(cell.last_hit_s, cur_stamp)
                && h >= dyn_min_h
                && h <= dyn_max_h
            {
                self.candidate_nodes_scratch.push(CandidateNode {
                    key: unpack_key(packed),
                    x: cell.x,
                    y: cell.y,
                    z: cell.z,
                    height: cell.height,
                    next_in_col: u32::MAX,
                    strong_free: cell.strong_free_obs,
                    entered_free_this_frame: cell.entered_free_on_last_hit,
                });
            }
        };
        if !self.current_stamp_repeated
            && self.current_hit_packed.len() * 4 >= self.hit_cells.packed_len()
        {
            for shard in &self.hit_cells.shards {
                for entry in &shard.entries {
                    push_cand(entry.packed, &entry.value);
                }
            }
        } else {
            for &packed in &self.current_hit_packed {
                if let Some(cell) = self.hit_cells.find_packed(packed) {
                    push_cand(packed, cell);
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
        let raw_min_cells = self.config.dynamic_min_cells;
        let has_confirmed = self.cluster_tracks.iter().any(|t| t.confirmed);
        let min_cells = if has_confirmed { raw_min_cells.min(3) } else { raw_min_cells };
        let finish_cluster = |nodes: &[CandidateNode],
                              members: &mut Vec<u32>,
                              member_start: usize,
                              sx: f64,
                              sy: f64,
                              sz: f64,
                              prior_free_cells: usize,
                              strong_free_cells: usize,
                              candidates: &mut Vec<Candidate>| {
            let member_len = members.len() - member_start;
            if member_len < min_cells
                && !(has_confirmed
                    && member_len >= 2
                    && strong_free_cells * 2 >= member_len
                    && prior_free_cells >= 2)
            {
                members.truncate(member_start);
                return;
            }
            let inv_m = 1.0 / (member_len as f64);
            let (cx, cy, cz) = (sx * inv_m, sy * inv_m, sz * inv_m);
            let (mut max_p, mut min_p) = ([f64::NEG_INFINITY; 8], [f64::INFINITY; 8]);
            let (mut radius_xy_sq, mut height) = (0.0f64, 0.0f32);
            let (mut c_min_z, mut c_max_z) = (f64::INFINITY, f64::NEG_INFINITY);
            for &m_idx in &members[member_start..member_start + member_len] {
                let mnode = nodes[m_idx as usize];
                let (mx, my, mz) = (mnode.x as f64, mnode.y as f64, mnode.z as f64);
                let (mx_c22, my_s22, mx_s22, my_c22) = (mx * C22, my * S22, mx * S22, my * C22);
                let projs = [
                    mx, mx_c22 + my_s22, (mx + my) * FRAC_1_SQRT_2, mx_s22 + my_c22,
                    my, my_c22 - mx_s22, (my - mx) * FRAC_1_SQRT_2, my_s22 - mx_c22,
                ];
                for d in 0..8 {
                    max_p[d] = max_p[d].max(projs[d]);
                    min_p[d] = min_p[d].min(projs[d]);
                }
                let (ddx, ddy) = (mx - cx, my - cy);
                radius_xy_sq = radius_xy_sq.max(ddx * ddx + ddy * ddy);
                height = height.max(mnode.height);
                c_min_z = c_min_z.min(mz);
                c_max_z = c_max_z.max(mz);
            }
            let mut max_proj = [f64::NEG_INFINITY; 16];
            for d in 0..8 {
                max_proj[d] = max_p[d];
                max_proj[d + 8] = -min_p[d];
            }
            candidates.push(Candidate {
                cluster: LtDynamicCluster {
                    id: 0, cells: member_len, x: cx, y: cy, z: cz,
                    vx: 0.0, vy: 0.0, vz: 0.0, age_s: 0.0, confidence: 0.0,
                    radius_xy: radius_xy_sq.sqrt(), min_z: c_min_z, max_z: c_max_z, height,
                },
                member_start, member_len, prior_free_cells, strong_free_cells,
                support: SupportProfile { max_proj, cx, cy, cz },
            });
        };

        let mut candidates: Vec<Candidate> = Vec::new();
        if !self.candidate_nodes_scratch.is_empty() {
            let fk = self.candidate_nodes_scratch[0].key;
            let (mut min_x, mut max_x, mut min_y, mut max_y, mut min_z, mut max_z) =
                (fk.x, fk.x, fk.y, fk.y, fk.z, fk.z);
            for node in &self.candidate_nodes_scratch {
                min_x = min_x.min(node.key.x); max_x = max_x.max(node.key.x);
                min_y = min_y.min(node.key.y); max_y = max_y.max(node.key.y);
                min_z = min_z.min(node.key.z); max_z = max_z.max(node.key.z);
            }
            let (span_x, span_y, span_z) = (
                (max_x as i64) - (min_x as i64) + 1,
                (max_y as i64) - (min_y as i64) + 1,
                (max_z as i64) - (min_z as i64) + 1,
            );
            let coords_safe = [min_x, max_x, min_y, max_y, min_z, max_z]
                .into_iter()
                .all(|v| v.abs() <= SAFE_WINDOW_COORD_LIMIT);

            const MAX_COL_SPAN_XY: i64 = 512;
            const MAX_COL_CELLS: i64 = 262_144;
            if coords_safe && span_x <= MAX_COL_SPAN_XY && span_y <= MAX_COL_SPAN_XY && span_z <= 128 && span_x * span_y <= MAX_COL_CELLS {
                let (sx_u, sy_u) = (span_x as usize, span_y as usize);
                let cells = sx_u * sy_u;
                if self.col_z_mask.len() < cells {
                    self.col_z_mask.resize(cells, 0);
                    self.col_head.resize(cells, u32::MAX);
                }
                self.col_touched.clear();
                for i in 0..self.candidate_nodes_scratch.len() {
                    let k = self.candidate_nodes_scratch[i].key;
                    let xy = ((k.y - min_y) as usize) * sx_u + ((k.x - min_x) as usize);
                    let bit = 1u128 << ((k.z - min_z) as u32);
                    let prev_m = self.col_z_mask[xy];
                    if prev_m == 0 {
                        self.col_touched.push(xy as u32);
                    }
                    if (prev_m & bit) == 0 {
                        self.col_z_mask[xy] = prev_m | bit;
                        self.candidate_nodes_scratch[i].next_in_col = self.col_head[xy];
                        self.col_head[xy] = i as u32;
                    }
                }

                let col_z = &mut self.col_z_mask[..cells];
                let col_head = &self.col_head[..cells];
                let nodes = &self.candidate_nodes_scratch;
                let (gx_max, gy_max) = (sx_u - 1, sy_u - 1);

                for &s_xy_u32 in &self.col_touched {
                    let s_xy = s_xy_u32 as usize;
                    while col_z[s_xy] != 0 {
                        let col0 = col_z[s_xy];
                        let seg0 = expand_col_seg(col0 & col0.wrapping_neg(), col0);
                        col_z[s_xy] = col0 & !seg0;
                        let s_ry = s_xy / sx_u;
                        self.seg_queue_scratch.clear();
                        self.seg_queue_scratch.push(((s_xy - s_ry * sx_u) as u16, s_ry as u16, seg0));
                        let (mut q_head, mut sx, mut sy, mut sz) = (0usize, 0.0f64, 0.0f64, 0.0f64);
                        let member_start = self.cluster_members_scratch.len();
                        let (mut prior_free_cells, mut strong_free_cells) = (0usize, 0usize);

                        let mut emit_col_seg = |xy: usize, seg: u128, members: &mut Vec<u32>| {
                            let mut idx = col_head[xy];
                            while idx != u32::MAX {
                                let n = &nodes[idx as usize];
                                if (seg & (1u128 << ((n.key.z - min_z) as u32))) != 0 {
                                    sx += n.x as f64;
                                    sy += n.y as f64;
                                    sz += n.z as f64;
                                    members.push(idx);
                                    prior_free_cells += usize::from(n.entered_free_this_frame);
                                    strong_free_cells += usize::from(n.strong_free);
                                }
                                idx = n.next_in_col;
                            }
                        };
                        emit_col_seg(s_xy, seg0, &mut self.cluster_members_scratch);

                        while q_head < self.seg_queue_scratch.len() {
                            let (ux_u16, uy_u16, seg) = self.seg_queue_scratch[q_head];
                            q_head += 1;
                            let (ux, uy) = (ux_u16 as usize, uy_u16 as usize);
                            let q_z = seg | (seg << 1) | (seg << 2) | (seg >> 1) | (seg >> 2);
                            let (nx0, nx1) = (ux.saturating_sub(2), (ux + 2).min(gx_max));
                            for ny in uy.saturating_sub(2)..=(uy + 2).min(gy_max) {
                                let row = ny * sx_u;
                                let row_or = col_z[row + nx0..=row + nx1].iter().fold(0u128, |a, &c| a | c);
                                if (row_or & q_z) == 0 {
                                    continue;
                                }
                                for nx in nx0..=nx1 {
                                    let nxy = row + nx;
                                    let col = col_z[nxy];
                                    let hit = col & q_z;
                                    if hit != 0 {
                                        let nseg = expand_col_seg(hit, col);
                                        col_z[nxy] = col & !nseg;
                                        emit_col_seg(nxy, nseg, &mut self.cluster_members_scratch);
                                        self.seg_queue_scratch.push((nx as u16, ny as u16, nseg));
                                    }
                                }
                            }
                        }

                        finish_cluster(
                            nodes, &mut self.cluster_members_scratch, member_start,
                            sx, sy, sz, prior_free_cells, strong_free_cells, &mut candidates,
                        );
                    }
                }

                for &xy in &self.col_touched {
                    debug_assert_eq!(self.col_z_mask[xy as usize], 0);
                    self.col_head[xy as usize] = u32::MAX;
                }
                self.col_touched.clear();
            }
        }

        candidates.sort_by(|a, b| {
            b.cluster.cells.cmp(&a.cluster.cells)
                .then_with(|| a.cluster.x.total_cmp(&b.cluster.x))
                .then_with(|| a.cluster.y.total_cmp(&b.cluster.y))
                .then_with(|| a.cluster.z.total_cmp(&b.cluster.z))
        });

        let mut matched = vec![false; self.cluster_tracks.len()];
        let mut next_tracks = Vec::with_capacity(candidates.len() + self.cluster_tracks.len());

        for mut candidate in candidates {
            let below_min_cells = candidate.member_len < raw_min_cells;
            let cluster = &mut candidate.cluster;
            let min_free_req = ((0.05 * (cluster.cells as f64)).ceil() as usize).max(2);
            let has_free_evidence_single = candidate.prior_free_cells >= min_free_req;
            let curr_free_ratio = (candidate.prior_free_cells as f64) / (cluster.cells.max(1) as f64);

            let (mut best_distance, mut best_index) = (f64::INFINITY, self.cluster_tracks.len());
            for (i, trk) in self.cluster_tracks.iter().enumerate() {
                if matched[i] || (below_min_cells && !trk.confirmed) {
                    continue;
                }
                let predict_dt = (cur_stamp - trk.last_seen_s).max(0.0);
                let dx = cluster.x - (trk.x + trk.vx * predict_dt);
                let dy = cluster.y - (trk.y + trk.vy * predict_dt);
                let dz = cluster.z - (trk.z + trk.vz * predict_dt);
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                let gate = if trk.confirmed {
                    let slack = (predict_dt * trk.vx.hypot(trk.vy) * 0.25)
                        .min(0.35 * self.config.dynamic_match_distance_m);
                    self.config.dynamic_match_distance_m + slack
                } else {
                    self.config.dynamic_match_distance_m
                };
                if dist <= gate && dist < best_distance {
                    (best_distance, best_index) = (dist, i);
                }
            }

            let cur_hist = FreeHistSample {
                free: candidate.prior_free_cells,
                strong: candidate.strong_free_cells,
                total: cluster.cells,
            };
            let mut track = ClusterTrack::default();
            if best_index < self.cluster_tracks.len() {
                let previous = &self.cluster_tracks[best_index];
                matched[best_index] = true;
                let dt = (cur_stamp - previous.last_seen_s).max(1e-3);
                let (raw_vx, raw_vy, raw_vz) = (
                    (cluster.x - previous.x) / dt,
                    (cluster.y - previous.y) / dt,
                    (cluster.z - previous.z) / dt,
                );
                let (raw_speed, previous_speed) = (raw_vx.hypot(raw_vy), previous.vx.hypot(previous.vy));
                let ema = |prev: f64, raw: f64| if previous.observations > 1 { 0.5 * (prev + raw) } else { raw };
                (cluster.vx, cluster.vy, cluster.vz) =
                    (ema(previous.vx, raw_vx), ema(previous.vy, raw_vy), ema(previous.vz, raw_vz));
                let direction_cos = if previous_speed > 1e-6 && raw_speed > 1e-6 {
                    (previous.vx * raw_vx + previous.vy * raw_vy) / (previous_speed * raw_speed)
                } else {
                    1.0
                };
                let confirmed_turn = previous.confirmed
                    && previous.support_history.len() >= (self.config.dynamic_confirm_frames as usize)
                    && raw_speed >= self.config.dynamic_min_speed_mps
                    && raw_speed <= self.config.dynamic_max_speed_mps
                    && raw_vz.abs() <= self.config.dynamic_max_z_speed_mps
                    && direction_cos < self.config.dynamic_min_dir_cos
                    && direction_cos >= -0.50;
                let raw_stalled = raw_speed < 0.45 * self.config.dynamic_min_speed_mps
                    || (previous_speed >= 0.4
                        && raw_speed < self.config.dynamic_min_speed_mps.min(0.25 * previous_speed));
                if previous.confirmed
                    && previous_speed >= 0.4
                    && previous.cells >= 10
                    && cluster.cells * 3 < previous.cells
                    && raw_stalled
                {
                    matched[best_index] = false;
                    continue;
                }
                if confirmed_turn || raw_stalled {
                    (cluster.vx, cluster.vy, cluster.vz) = (raw_vx, raw_vy, raw_vz);
                }
                let plausible_xy = confirmed_turn
                    || (!raw_stalled
                        && cluster.vx.hypot(cluster.vy) >= self.config.dynamic_min_speed_mps
                        && raw_speed <= self.config.dynamic_max_speed_mps
                        && (previous.moving_frames == 0 || direction_cos >= self.config.dynamic_min_dir_cos));
                if previous.confirmed
                    && plausible_xy
                    && raw_speed >= self.config.dynamic_min_speed_mps
                    && raw_vz.abs() > self.config.dynamic_max_z_speed_mps
                {
                    matched[best_index] = false;
                    continue;
                }
                let plausible_motion = plausible_xy && raw_vz.abs() <= self.config.dynamic_max_z_speed_mps;
                if plausible_motion {
                    let prev_len = (previous.free_hist_len as usize).min(3);
                    if prev_len < 3 {
                        track.free_hist[..prev_len].copy_from_slice(&previous.free_hist[..prev_len]);
                        track.free_hist[prev_len] = cur_hist;
                        track.free_hist_len = (prev_len + 1) as u8;
                    } else {
                        track.free_hist = [previous.free_hist[1], previous.free_hist[2], cur_hist];
                        track.free_hist_len = 3;
                    }
                } else {
                    track.free_hist[0] = cur_hist;
                    track.free_hist_len = 1;
                }
                let win_len = track.free_hist_len as usize;
                let (win_free, win_strong, win_total) = track.free_hist[..win_len]
                    .iter()
                    .fold((0, 0, 0), |(f, s, t), h| (f + h.free, s + h.strong, t + h.total));
                let win_min_free_req = ((0.05 * (win_total as f64) / (win_len.max(1) as f64)).ceil() as usize).max(2);
                let has_free_evidence = has_free_evidence_single || (plausible_motion && win_free >= win_min_free_req);
                let win_min_strong_req = ((0.05 * (win_total as f64)).ceil() as usize).max(4);
                let strong_void_ok = self.config.free_min_frames < 2 || previous.confirmed || win_strong >= win_min_strong_req;
                let leading_free_ratio = if candidate.prior_free_cells > 0 {
                    curr_free_ratio.max((win_free as f64) / (win_total.max(1) as f64))
                } else {
                    0.0
                };
                (cluster.id, cluster.age_s) = (previous.id, previous.age_s + dt);
                (track.id, track.age_s, track.observations) = (previous.id, cluster.age_s, previous.observations + 1);
                track.moving_frames = if plausible_motion { previous.moving_frames + 1 } else { 0 };
                track.free_evidence_frames =
                    (if plausible_motion { previous.free_evidence_frames } else { 0 }) + u32::from(has_free_evidence);
                if confirmed_turn {
                    if let Some(&prev_sup) = previous.support_history.back() {
                        track.support_history.push_back(prev_sup);
                    }
                    track.support_history.push_back(candidate.support);
                } else if plausible_motion {
                    track.support_history = previous.support_history.clone();
                    track.support_history.push_back(candidate.support);
                    while track.support_history.len() > (self.config.dynamic_confirm_frames as usize) {
                        track.support_history.pop_front();
                    }
                } else {
                    track.support_history.push_back(candidate.support);
                }
                let support_translated = (previous.confirmed
                    && plausible_motion
                    && track.support_history.len() < (self.config.dynamic_confirm_frames as usize))
                    || (track.support_history.len() >= (self.config.dynamic_confirm_frames as usize)
                        && has_rigid_shift(
                            track.support_history.front().unwrap(),
                            track.support_history.back().unwrap(),
                            self.config.voxel_size_m,
                            leading_free_ratio,
                        ));
                let mut confirmed = track.observations >= self.config.dynamic_confirm_frames
                    && track.moving_frames >= self.config.dynamic_confirm_frames - 1
                    && track.free_evidence_frames >= self.config.dynamic_free_min_frames
                    && strong_void_ok
                    && support_translated
                    && !self.is_fov_edge_phantom(cluster, track.support_history.front(), cur_stamp)
                    && !self.is_static_structure_phantom(
                        cluster, &candidate.support, candidate.member_start, candidate.member_len, cur_stamp,
                    )
                    && !self.is_persistent_static_phantom(
                        cluster, candidate.member_start, candidate.member_len, &is_persistent_static,
                    );
                if confirmed {
                    if let Some(s) = track.support_history.front() {
                        let disp = (cluster.x - s.cx).hypot(cluster.y - s.cy);
                        let vacate_dist = cluster.radius_xy.max(0.25) + 2.0 * self.config.voxel_size_m;
                        if disp > vacate_dist {
                            let base = make_key_for_inv(s.cx as f32, s.cy as f32, s.cz as f32, self.inv_voxel_size);
                            if self.count_hit_cells_box(base, -1..=1, -1..=1, 0..=0, 2, |c| same_frame(c.last_hit_s, cur_stamp)) >= 2 {
                                confirmed = false;
                            }
                        } else if !previous.confirmed
                            && disp >= 2.0 * self.config.voxel_size_m
                            && candidate.strong_free_cells * 4 < cluster.cells
                        {
                            let wake_d = cluster.radius_xy + 1.5 * self.config.voxel_size_m;
                            let inv_d = 1.0 / disp;
                            let base = make_key_for_inv(
                                (cluster.x - (cluster.x - s.cx) * inv_d * wake_d) as f32,
                                (cluster.y - (cluster.y - s.cy) * inv_d * wake_d) as f32,
                                cluster.z as f32,
                                self.inv_voxel_size,
                            );
                            if self.count_hit_cells_box(base, -1..=1, -1..=1, -1..=1, 4, |c| {
                                c.state == CellState::Static && same_frame(c.last_hit_s, cur_stamp)
                            }) >= 4 {
                                confirmed = false;
                            }
                        }
                    }
                }
                if confirmed
                    && self.last_sensor_origin.valid != 0
                    && (self.observed_max_elev_rad - self.observed_min_elev_rad) >= 10.0 * PI / 180.0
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
            } else {
                if below_min_cells {
                    continue;
                }
                cluster.id = self.next_cluster_id;
                self.next_cluster_id = self.next_cluster_id.wrapping_add(1);
                cluster.age_s = 0.0;
                (track.id, track.observations) = (cluster.id, 1);
                track.free_evidence_frames = u32::from(has_free_evidence_single);
                track.free_hist[0] = cur_hist;
                track.free_hist_len = 1;
                track.support_history.push_back(candidate.support);
            }
            (track.x, track.y, track.z) = (cluster.x, cluster.y, cluster.z);
            (track.vx, track.vy, track.vz, track.last_seen_s) = (cluster.vx, cluster.vy, cluster.vz, cur_stamp);
            let mut emitted = *cluster;
            if track.confirmed {
                emitted.confidence = (0.5 * (emitted.cells as f64) / (self.config.dynamic_min_cells as f64)
                    + 0.5 * (track.observations as f64) / (self.config.dynamic_confirm_frames as f64))
                    .min(1.0);
                track.confidence = emitted.confidence;

                // Post-confirmation bounded non-Static rim recovery (reusing persistent buffers).
                let mem_slice = &self.cluster_members_scratch
                    [candidate.member_start..candidate.member_start + candidate.member_len];
                let (mut core_min_zk, mut min_fx, mut max_fx, mut min_fy, mut max_fy) =
                    (i32::MAX, f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
                self.rim_queue_scratch.clear();
                self.rim_pts_scratch.clear();
                for &m_idx in mem_slice {
                    let n = self.candidate_nodes_scratch[m_idx as usize];
                    core_min_zk = core_min_zk.min(n.key.z);
                    min_fx = min_fx.min(n.x as f64); max_fx = max_fx.max(n.x as f64);
                    min_fy = min_fy.min(n.y as f64); max_fy = max_fy.max(n.y as f64);
                    self.current_dynamic_keys.insert(n.key);
                    self.rim_queue_scratch.push((n.key, 0, 0));
                }
                self.rim_queue_scratch.sort_unstable_by(|a, b| {
                    a.0.z.cmp(&b.0.z).then_with(|| a.0.y.cmp(&b.0.y)).then_with(|| a.0.x.cmp(&b.0.x))
                });
                // Post-confirmation bounded non-Static rim recovery (reusing persistent buffers),
                // excluding persistent static walls so near-wall pedestrians do not bloat radius_xy.
                let max_rim_r = (emitted.radius_xy + 0.55).min(emitted.radius_xy * 2.5 + 0.35);
                let max_rim_r2 = max_rim_r * max_rim_r;
                let max_z_hops = (2.0 * self.inv_voxel_size).ceil().clamp(6.0, 28.0) as u8;
                let max_rim_cells = (candidate.member_len * 6).max(160);
                let (mut rim_added, mut rq_head) = (0usize, 0usize);
                while rq_head < self.rim_queue_scratch.len() && rim_added < max_rim_cells {
                    let (uk, xy_depth, z_depth) = self.rim_queue_scratch[rq_head];
                    rq_head += 1;
                    if xy_depth >= 5 && z_depth >= max_z_hops {
                        continue;
                    }
                    'rim: for dx in -1..=1 {
                        for dy in -1i32..=1 {
                            for dz in -2i32..=2 {
                                if dx == 0 && dy == 0 && dz == 0 {
                                    continue;
                                }
                                let next_xy = xy_depth + u8::from(dx != 0 || dy != 0);
                                let next_z = z_depth + (dz.unsigned_abs() as u8);
                                let nk = VoxelKey { x: uk.x + dx, y: uk.y + dy, z: uk.z + dz };
                                if next_xy > 5 || next_z > max_z_hops || nk.z < core_min_zk {
                                    continue;
                                }
                                let Some(nc) = self.hit_cells.find(nk) else {
                                    continue;
                                };
                                let dh = nc.height as f64;
                                if nc.state != CellState::Occupied
                                    || !same_frame(nc.last_hit_s, cur_stamp)
                                    || dh < dyn_min_h
                                    || dh > dyn_max_h
                                {
                                    continue;
                                }
                                let (nx, ny, nz) = (nc.x as f64, nc.y as f64, nc.z as f64);
                                if (nx - cluster.x).powi(2) + (ny - cluster.y).powi(2) > max_rim_r2
                                    || is_persistent_static(nx, ny, nz)
                                    || !self.current_dynamic_keys.insert(nk)
                                {
                                    continue;
                                }
                                min_fx = min_fx.min(nx); max_fx = max_fx.max(nx);
                                min_fy = min_fy.min(ny); max_fy = max_fy.max(ny);
                                emitted.min_z = emitted.min_z.min(nz);
                                emitted.max_z = emitted.max_z.max(nz);
                                emitted.height = emitted.height.max(nc.height);
                                self.rim_pts_scratch.push((nx, ny));
                                rim_added += 1;
                                if rim_added >= max_rim_cells {
                                    break 'rim;
                                }
                                if next_xy < 5 || next_z < max_z_hops {
                                    self.rim_queue_scratch.push((nk, next_xy, next_z));
                                }
                            }
                        }
                    }
                }
                if rim_added > 0 {
                    let (mid_x, mid_y) = (0.5 * (min_fx + max_fx), 0.5 * (min_fy + max_fy));
                    let mut r2 = 0.0f64;
                    for &m_idx in mem_slice {
                        let n = self.candidate_nodes_scratch[m_idx as usize];
                        r2 = r2.max((n.x as f64 - mid_x).powi(2) + (n.y as f64 - mid_y).powi(2));
                    }
                    for &(nx, ny) in &self.rim_pts_scratch {
                        r2 = r2.max((nx - mid_x).powi(2) + (ny - mid_y).powi(2));
                    }
                    (emitted.x, emitted.y) = (mid_x, mid_y);
                    emitted.radius_xy = r2.sqrt().max(cluster.radius_xy);
                    emitted.cells += rim_added;
                }
                self.last_clusters_scratch.push(emitted);
                self.last_observed_scratch.push(emitted);
            }
            (track.cells, track.radius_xy, track.height, track.min_z, track.max_z) =
                (emitted.cells, emitted.radius_xy, emitted.height, emitted.min_z, emitted.max_z);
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
                    let confidence_scale = (1.0 - unseen_s / self.config.dynamic_track_ttl_s.max(1e-6)).clamp(0.0, 1.0);
                    self.last_clusters_scratch.push(LtDynamicCluster {
                        id: trk.id, cells: trk.cells,
                        x: trk.x + trk.vx * unseen_s, y: trk.y + trk.vy * unseen_s, z: trk.z + trk.vz * unseen_s,
                        vx: trk.vx, vy: trk.vy, vz: trk.vz,
                        age_s: trk.age_s + unseen_s, confidence: trk.confidence * confidence_scale,
                        radius_xy: trk.radius_xy,
                        min_z: trk.min_z + trk.vz * unseen_s, max_z: trk.max_z + trk.vz * unseen_s,
                        height: trk.height,
                    });
                }
            }
        }

        self.cluster_tracks = next_tracks;
        self.last_clusters_scratch.sort_by(|a, b| b.cells.cmp(&a.cells));
        self.last_observed_scratch.sort_by(|a, b| b.cells.cmp(&a.cells));
        self.apply_cluster_limit(max_clusters)
    }
}
