//! 3D landmark matching, room clustering/voting, visited-node lookup, and stateful SceneMemoryCore kernels.

use std::collections::HashMap;

#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::PyDict;

#[cfg(feature = "extension-module")]
use crate::py_array::{
    ensure_array, make_f64_array1, make_u8_array_shape, read_f64_vec, read_i64_vec, read_u8_vec,
};
#[cfg(feature = "extension-module")]
use crate::topdown_render::{read_occ_grid_view, render_semantic_topdown_slice};

/// Find the closest matching 2D landmark index within `max_dist`.
pub fn match_landmark_core(
    node_xy: &[f64],
    node_match: &[u8],
    qx: f64,
    qy: f64,
    max_dist: f64,
) -> Option<usize> {
    let n = (node_xy.len() / 2).min(node_match.len());
    let mut best_idx: Option<usize> = None;
    let mut best_d = max_dist;
    for i in 0..n {
        if node_match[i] == 0 {
            continue;
        }
        let dx = node_xy[i * 2] - qx;
        let dy = node_xy[i * 2 + 1] - qy;
        let d = dx.hypot(dy);
        if d <= best_d {
            best_d = d;
            best_idx = Some(i);
        }
    }
    best_idx
}

/// Group non-doorway landmarks into spatial room clusters and vote room categories.
#[allow(clippy::too_many_arguments)]
pub fn cluster_and_vote_rooms_core(
    node_xy: &[f64],
    node_confs: &[f64],
    node_hits: &[i64],
    node_is_doorway: &[u8],
    node_room_weights: &[f64],
    n_rooms: usize,
    anchor_xy: [f64; 2],
    radius_m: f64,
) -> Vec<(Option<usize>, f64, f64, usize, Vec<usize>)> {
    let n = (node_xy.len() / 2)
        .min(node_confs.len())
        .min(node_hits.len())
        .min(node_is_doorway.len());
    if n == 0 {
        return Vec::new();
    }

    let mut order: Vec<(f64, usize)> = (0..n)
        .filter(|&i| node_is_doorway[i] == 0)
        .map(|i| {
            let dx = node_xy[i * 2] - anchor_xy[0];
            let dy = node_xy[i * 2 + 1] - anchor_xy[1];
            (dx.hypot(dy), i)
        })
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

    // Keep running sums so centroid update stays O(1) per node.
    struct Group {
        sum_x: f64,
        sum_y: f64,
        count: usize,
    }
    let mut groups: Vec<Group> = Vec::new();
    for (_, idx) in order {
        let nx = node_xy[idx * 2];
        let ny = node_xy[idx * 2 + 1];
        let mut placed = false;
        for g in &mut groups {
            let gx = g.sum_x / (g.count as f64);
            let gy = g.sum_y / (g.count as f64);
            if (nx - gx).hypot(ny - gy) <= radius_m {
                g.sum_x += nx;
                g.sum_y += ny;
                g.count += 1;
                placed = true;
                break;
            }
        }
        if !placed {
            groups.push(Group {
                sum_x: nx,
                sum_y: ny,
                count: 1,
            });
        }
    }

    let non_door: Vec<usize> = (0..n).filter(|&i| node_is_doorway[i] == 0).collect();
    let has_weights = n_rooms > 0 && node_room_weights.len() >= n * n_rooms;
    let mut room_scores = vec![0.0_f64; n_rooms];
    let mut out = Vec::with_capacity(groups.len());

    for g in groups {
        let gx = g.sum_x / (g.count as f64);
        let gy = g.sum_y / (g.count as f64);
        let mut nearby: Vec<usize> = non_door
            .iter()
            .copied()
            .filter(|&i| (node_xy[i * 2] - gx).hypot(node_xy[i * 2 + 1] - gy) <= radius_m)
            .collect();
        nearby.sort_by(|&a, &b| {
            node_hits[b]
                .cmp(&node_hits[a])
                .then_with(|| node_confs[b].total_cmp(&node_confs[a]))
                .then_with(|| a.cmp(&b))
        });

        let mut best_room: Option<usize> = None;
        if has_weights && !nearby.is_empty() {
            room_scores.fill(0.0);
            for &i in &nearby {
                let w_conf = node_confs[i].max(0.2);
                let row = &node_room_weights[i * n_rooms..(i + 1) * n_rooms];
                for r in 0..n_rooms {
                    room_scores[r] += row[r] * w_conf;
                }
            }
            let mut best_idx = 0usize;
            let mut best_val = f64::NEG_INFINITY;
            for (r, &val) in room_scores.iter().enumerate() {
                if val > best_val {
                    best_val = val;
                    best_idx = r;
                }
            }
            if best_val > 0.0 {
                best_room = Some(best_idx);
            }
        }
        out.push((best_room, gx, gy, g.count, nearby));
    }
    out
}

/// Find nearest same-floor visited node `(index, dist_xy)`.
pub fn nearest_visited_node_core(
    node_xyz: &[f64],
    rx: f64,
    ry: f64,
    rz: f64,
    max_floor_dz: f64,
) -> Option<(usize, f64)> {
    let n = node_xyz.len() / 3;
    let mut best_idx: Option<usize> = None;
    let mut best_d = f64::INFINITY;
    for i in 0..n {
        let nx = node_xyz[i * 3];
        let ny = node_xyz[i * 3 + 1];
        let nz = node_xyz[i * 3 + 2];
        if (rz - nz).abs() > max_floor_dz {
            continue;
        }
        let d = (rx - nx).hypot(ry - ny);
        if d < best_d {
            best_d = d;
            best_idx = Some(i);
        }
    }
    best_idx.map(|i| (i, best_d))
}

/// Compute distance, relative bearing (deg), and O(M) reverse-prefix return arc length per visited node.
pub fn visited_node_metrics_core(
    node_xyz: &[f64],
    node_path_idx: &[i64],
    traj_xy: &[f64],
    rx: f64,
    ry: f64,
    ryaw: f64,
) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let n = (node_xyz.len() / 3).min(node_path_idx.len());
    let m = traj_xy.len() / 2;

    let mut suffix_arc = vec![0.0_f64; m.max(1)];
    if m >= 2 {
        for k in (0..m - 1).rev() {
            let dx = traj_xy[(k + 1) * 2] - traj_xy[k * 2];
            let dy = traj_xy[(k + 1) * 2 + 1] - traj_xy[k * 2 + 1];
            suffix_arc[k] = suffix_arc[k + 1] + dx.hypot(dy);
        }
    }

    let mut dists = Vec::with_capacity(n);
    let mut bearings = Vec::with_capacity(n);
    let mut walked = Vec::with_capacity(n);

    for i in 0..n {
        let nx = node_xyz[i * 3];
        let ny = node_xyz[i * 3 + 1];
        let dx = nx - rx;
        let dy = ny - ry;
        dists.push(dx.hypot(dy));
        let deg = (dy.atan2(dx) - ryaw).to_degrees();
        let rel = (deg + 180.0).rem_euclid(360.0) - 180.0;
        bearings.push(rel);

        let start = (node_path_idx[i].max(0) as usize).min(m);
        let w = if m >= 2 && start < m {
            suffix_arc[start]
        } else {
            0.0
        };
        walked.push(w);
    }
    (dists, bearings, walked)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (node_xy, node_match, qx, qy, max_dist=1.2))]
pub fn match_landmark_2d(
    py: Python<'_>,
    node_xy: &Bound<'_, PyAny>,
    node_match: &Bound<'_, PyAny>,
    qx: f64,
    qy: f64,
    max_dist: f64,
) -> PyResult<Option<usize>> {
    let xy = read_f64_vec(&ensure_array(py, node_xy)?)?;
    let m = read_u8_vec(&ensure_array(py, node_match)?)?;
    Ok(match_landmark_core(&xy, &m, qx, qy, max_dist))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (node_xy, node_confs, node_hits, node_is_doorway, node_room_weights, n_rooms, anchor_x, anchor_y, radius_m=3.5))]
#[allow(clippy::too_many_arguments)]
pub fn cluster_room_nodes(
    py: Python<'_>,
    node_xy: &Bound<'_, PyAny>,
    node_confs: &Bound<'_, PyAny>,
    node_hits: &Bound<'_, PyAny>,
    node_is_doorway: &Bound<'_, PyAny>,
    node_room_weights: &Bound<'_, PyAny>,
    n_rooms: usize,
    anchor_x: f64,
    anchor_y: f64,
    radius_m: f64,
) -> PyResult<Vec<(Option<usize>, f64, f64, usize, Vec<usize>)>> {
    let xy = read_f64_vec(&ensure_array(py, node_xy)?)?;
    let confs = read_f64_vec(&ensure_array(py, node_confs)?)?;
    let hits = read_i64_vec(&ensure_array(py, node_hits)?)?;
    let doors = read_u8_vec(&ensure_array(py, node_is_doorway)?)?;
    let weights = read_f64_vec(&ensure_array(py, node_room_weights)?)?;
    Ok(cluster_and_vote_rooms_core(
        &xy,
        &confs,
        &hits,
        &doors,
        &weights,
        n_rooms,
        [anchor_x, anchor_y],
        radius_m,
    ))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (node_xyz, rx, ry, rz, max_floor_dz=0.6))]
pub fn nearest_visited_node(
    py: Python<'_>,
    node_xyz: &Bound<'_, PyAny>,
    rx: f64,
    ry: f64,
    rz: f64,
    max_floor_dz: f64,
) -> PyResult<Option<(usize, f64)>> {
    let xyz = read_f64_vec(&ensure_array(py, node_xyz)?)?;
    Ok(nearest_visited_node_core(&xyz, rx, ry, rz, max_floor_dz))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (node_xyz, node_path_idx, traj_xy, rx, ry, ryaw))]
pub fn visited_node_metrics(
    py: Python<'_>,
    node_xyz: &Bound<'_, PyAny>,
    node_path_idx: &Bound<'_, PyAny>,
    traj_xy: &Bound<'_, PyAny>,
    rx: f64,
    ry: f64,
    ryaw: f64,
) -> PyResult<(Py<PyAny>, Py<PyAny>, Py<PyAny>)> {
    let xyz = read_f64_vec(&ensure_array(py, node_xyz)?)?;
    let p_idx = read_i64_vec(&ensure_array(py, node_path_idx)?)?;
    let t_xy = read_f64_vec(&ensure_array(py, traj_xy)?)?;
    let (d, b, w) = visited_node_metrics_core(&xyz, &p_idx, &t_xy, rx, ry, ryaw);
    Ok((
        make_f64_array1(py, &d)?,
        make_f64_array1(py, &b)?,
        make_f64_array1(py, &w)?,
    ))
}

const MIN_CONFIRMED_HITS: i64 = 2;

#[derive(Debug, PartialEq)]
pub enum LandmarkUpdate {
    Ignored,
    Merged(usize),
    Inserted { evicted: Option<usize> },
}

#[cfg(feature = "extension-module")]
type MergedLandmark = (usize, f64, f64, f64, f64, i64);

fn wrap_angle_deg(rad: f64) -> f64 {
    let deg = rad.to_degrees();
    (deg + 180.0).rem_euclid(360.0) - 180.0
}

/// Persistent SoA semantic landmark graph, room priors, and O(1) prefix-arc trajectory store.
#[cfg_attr(feature = "extension-module", pyclass(name = "SceneMemoryCore", module = "lingtu_vision_core"))]
pub struct SceneMemoryCore {
    max_nodes: usize,
    revision: i64,
    traj_rev: i64,
    // Static lookup tables
    room_names: Vec<String>,
    label_room_weights: HashMap<String, Vec<f64>>,
    target_names: Vec<String>,
    target_affinities: Vec<f64>,   // n_targets * n_rooms
    target_synonyms: Vec<(String, usize)>,
    // Interned label store
    label_to_id: HashMap<String, usize>,
    id_to_label: Vec<String>,
    id_is_doorway: Vec<bool>,
    id_room_weights: Vec<f64>,     // n_labels * n_rooms
    id_target_key: Vec<Option<usize>>,
    // Landmark SoA
    lm_label_id: Vec<usize>,
    lm_xs: Vec<f64>,
    lm_ys: Vec<f64>,
    lm_zs: Vec<f64>,
    lm_confs: Vec<f64>,
    lm_hits: Vec<i64>,
    // Visited junction SoA & O(1) prefix arc
    traj_xy: Vec<[f64; 2]>,
    prefix_arc: Vec<f64>,
    traj_total_arc: f64,
    segment_arc_m: f64,
    vis_id: Vec<i64>,
    vis_xs: Vec<f64>,
    vis_ys: Vec<f64>,
    vis_zs: Vec<f64>,
    vis_yaws: Vec<f64>,
    vis_visits: Vec<i64>,
    vis_path_idx: Vec<usize>,
    vis_rooms: Vec<String>,
    vis_snap_ids: Vec<Option<String>>,
    vis_rejected: Vec<Vec<String>>,
    vis_edges: HashMap<(i64, i64), f64>,
    current_node_id: Option<i64>,
    left_path_index: usize,
    last_traj_xyz: Option<[f64; 3]>,
}

impl SceneMemoryCore {
    #[allow(clippy::too_many_arguments)]
    pub fn from_tables(
        room_names: Vec<String>,
        room_weight_entries: Vec<(String, Vec<(String, f64)>)>,
        target_affinities_in: Vec<(String, Vec<(String, f64)>)>,
        target_synonyms_in: Vec<(String, String)>,
        max_nodes: usize,
    ) -> Self {
        let n_rooms = room_names.len();
        let mut room_to_idx = HashMap::with_capacity(n_rooms);
        for (idx, r) in room_names.iter().enumerate() {
            room_to_idx.insert(r.to_ascii_lowercase(), idx);
        }

        let mut label_room_weights: HashMap<String, Vec<f64>> = HashMap::new();
        for (room, items) in room_weight_entries {
            let Some(&r_idx) = room_to_idx.get(&room.to_ascii_lowercase()) else {
                continue;
            };
            for (lbl, w) in items {
                let row = label_room_weights
                    .entry(lbl.to_ascii_lowercase())
                    .or_insert_with(|| vec![0.0_f64; n_rooms]);
                row[r_idx] = w;
            }
        }

        let mut target_names = Vec::with_capacity(target_affinities_in.len());
        let mut target_to_idx = HashMap::with_capacity(target_affinities_in.len());
        let mut target_affinities = vec![0.0_f64; target_affinities_in.len() * n_rooms.max(1)];
        for (t_idx, (key, entries)) in target_affinities_in.into_iter().enumerate() {
            let low = key.to_ascii_lowercase();
            target_to_idx.insert(low.clone(), t_idx);
            target_names.push(low);
            for (room, adj) in entries {
                if let Some(&r_idx) = room_to_idx.get(&room.to_ascii_lowercase()) {
                    target_affinities[t_idx * n_rooms + r_idx] = adj;
                }
            }
        }

        let mut target_synonyms = Vec::with_capacity(target_synonyms_in.len());
        for (alias, key) in target_synonyms_in {
            let low_key = key.to_ascii_lowercase();
            let t_idx = match target_to_idx.get(&low_key) {
                Some(&i) => i,
                None => {
                    let i = target_names.len();
                    target_names.push(low_key.clone());
                    target_to_idx.insert(low_key, i);
                    target_affinities.resize((i + 1) * n_rooms.max(1), 0.0);
                    i
                }
            };
            target_synonyms.push((alias.to_ascii_lowercase(), t_idx));
        }

        Self {
            max_nodes: max_nodes.max(16),
            revision: 0,
            traj_rev: 0,
            room_names,
            label_room_weights,
            target_names,
            target_affinities,
            target_synonyms,
            label_to_id: HashMap::new(),
            id_to_label: Vec::new(),
            id_is_doorway: Vec::new(),
            id_room_weights: Vec::new(),
            id_target_key: Vec::new(),
            lm_label_id: Vec::new(),
            lm_xs: Vec::new(),
            lm_ys: Vec::new(),
            lm_zs: Vec::new(),
            lm_confs: Vec::new(),
            lm_hits: Vec::new(),
            traj_xy: Vec::new(),
            prefix_arc: Vec::new(),
            traj_total_arc: 0.0,
            segment_arc_m: 0.0,
            vis_id: Vec::new(),
            vis_xs: Vec::new(),
            vis_ys: Vec::new(),
            vis_zs: Vec::new(),
            vis_yaws: Vec::new(),
            vis_visits: Vec::new(),
            vis_path_idx: Vec::new(),
            vis_rooms: Vec::new(),
            vis_snap_ids: Vec::new(),
            vis_rejected: Vec::new(),
            vis_edges: HashMap::new(),
            current_node_id: None,
            left_path_index: 0,
            last_traj_xyz: None,
        }
    }

    fn match_target_key_idx(&self, text_lower: &str) -> Option<usize> {
        for (alias, t_idx) in &self.target_synonyms {
            if text_lower.contains(alias.as_str()) {
                return Some(*t_idx);
            }
        }
        None
    }

    fn intern_label(&mut self, lbl_lower: &str) -> usize {
        if let Some(&id) = self.label_to_id.get(lbl_lower) {
            return id;
        }
        let id = self.id_to_label.len();
        self.label_to_id.insert(lbl_lower.to_owned(), id);
        self.id_to_label.push(lbl_lower.to_owned());
        self.id_is_doorway.push(lbl_lower == "doorway");
        let n_rooms = self.room_names.len();
        if let Some(row) = self.label_room_weights.get(lbl_lower) {
            self.id_room_weights.extend_from_slice(row);
        } else {
            self.id_room_weights.resize(self.id_room_weights.len() + n_rooms, 0.0);
        }
        let tk = self.match_target_key_idx(lbl_lower);
        self.id_target_key.push(tk);
        id
    }

    pub fn reset_state(&mut self) {
        self.lm_label_id.clear();
        self.lm_xs.clear();
        self.lm_ys.clear();
        self.lm_zs.clear();
        self.lm_confs.clear();
        self.lm_hits.clear();
        self.traj_xy.clear();
        self.prefix_arc.clear();
        self.traj_total_arc = 0.0;
        self.segment_arc_m = 0.0;
        self.vis_id.clear();
        self.vis_xs.clear();
        self.vis_ys.clear();
        self.vis_zs.clear();
        self.vis_yaws.clear();
        self.vis_visits.clear();
        self.vis_path_idx.clear();
        self.vis_rooms.clear();
        self.vis_snap_ids.clear();
        self.vis_rejected.clear();
        self.vis_edges.clear();
        self.current_node_id = None;
        self.left_path_index = 0;
        self.last_traj_xyz = None;
        self.revision += 1;
        self.traj_rev += 1;
    }

    /// Report the row changed by this observation so the Host can keep the same node order.
    pub fn observe_landmark_core(
        &mut self,
        label: &str,
        x: f64,
        y: f64,
        z: f64,
        conf: f64,
    ) -> LandmarkUpdate {
        let lbl = label.trim().to_ascii_lowercase();
        if lbl.is_empty() || !(x.is_finite() && y.is_finite() && z.is_finite()) {
            return LandmarkUpdate::Ignored;
        }
        let c = if conf.is_finite() { conf.clamp(0.1, 1.0) } else { 0.5 };
        let lid = self.intern_label(&lbl);

        let mut best_idx: Option<usize> = None;
        let mut best_d = 1.2_f64;
        for i in 0..self.lm_label_id.len() {
            if self.lm_label_id[i] != lid || (self.lm_zs[i] - z).abs() > 0.8 {
                continue;
            }
            let d = (self.lm_xs[i] - x).hypot(self.lm_ys[i] - y);
            if d <= best_d {
                best_d = d;
                best_idx = Some(i);
            }
        }
        if let Some(i) = best_idx {
            let w_old = self.lm_confs[i] * (self.lm_hits[i] as f64);
            let w_tot = w_old + c;
            self.lm_xs[i] = (self.lm_xs[i] * w_old + x * c) / w_tot;
            self.lm_ys[i] = (self.lm_ys[i] * w_old + y * c) / w_tot;
            self.lm_zs[i] = (self.lm_zs[i] * w_old + z * c) / w_tot;
            self.lm_hits[i] += 1;
            if c > self.lm_confs[i] {
                self.lm_confs[i] = c;
            }
            self.revision += 1;
            return LandmarkUpdate::Merged(i);
        }

        self.lm_label_id.push(lid);
        self.lm_xs.push(x);
        self.lm_ys.push(y);
        self.lm_zs.push(z);
        self.lm_confs.push(c);
        self.lm_hits.push(1);

        let mut evicted = None;
        if self.lm_label_id.len() > self.max_nodes {
            let n = self.lm_label_id.len();
            let mut drop_idx = 0usize;
            for i in 1..n {
                let d_a = self.id_is_doorway[self.lm_label_id[i]];
                let d_b = self.id_is_doorway[self.lm_label_id[drop_idx]];
                let c_a = self.lm_hits[i] >= MIN_CONFIRMED_HITS;
                let c_b = self.lm_hits[drop_idx] >= MIN_CONFIRMED_HITS;
                let ord = (d_a, c_a, self.lm_hits[i])
                    .cmp(&(d_b, c_b, self.lm_hits[drop_idx]))
                    .then_with(|| self.lm_confs[i].total_cmp(&self.lm_confs[drop_idx]));
                if ord.is_lt() {
                    drop_idx = i;
                }
            }
            self.remove_row(drop_idx);
            evicted = Some(drop_idx);
        }
        self.revision += 1;
        LandmarkUpdate::Inserted { evicted }
    }

    fn remove_row(&mut self, index: usize) {
        self.lm_label_id.remove(index);
        self.lm_xs.remove(index);
        self.lm_ys.remove(index);
        self.lm_zs.remove(index);
        self.lm_confs.remove(index);
        self.lm_hits.remove(index);
    }

    pub fn infer_zone_room_core(&self, x: f64, y: f64, radius_m: f64) -> (Option<usize>, Vec<String>) {
        let r_lim = radius_m.max(0.0);
        let mut nearby: Vec<usize> = Vec::with_capacity(16);
        for i in 0..self.lm_label_id.len() {
            let lid = self.lm_label_id[i];
            if self.id_is_doorway[lid] {
                continue;
            }
            if (self.lm_xs[i] - x).hypot(self.lm_ys[i] - y) <= r_lim {
                nearby.push(i);
            }
        }
        if nearby.is_empty() {
            return (None, Vec::new());
        }
        nearby.sort_by(|&a, &b| {
            (self.lm_hits[b] >= MIN_CONFIRMED_HITS, self.lm_hits[b])
                .cmp(&(self.lm_hits[a] >= MIN_CONFIRMED_HITS, self.lm_hits[a]))
                .then_with(|| self.lm_confs[b].total_cmp(&self.lm_confs[a]))
                .then_with(|| a.cmp(&b))
        });

        let mut labels: Vec<String> = Vec::with_capacity(4);
        let mut any_confirmed = false;
        let n_rooms = self.room_names.len();
        let mut scores = vec![0.0_f64; n_rooms];

        for &i in &nearby {
            let lid = self.lm_label_id[i];
            let lbl = &self.id_to_label[lid];
            if labels.len() < 4 && !labels.iter().any(|l| l == lbl) {
                labels.push(lbl.clone());
            }
            if self.lm_hits[i] >= MIN_CONFIRMED_HITS {
                any_confirmed = true;
                let w_conf = self.lm_confs[i].max(0.2);
                let row = &self.id_room_weights[lid * n_rooms..(lid + 1) * n_rooms];
                for r in 0..n_rooms {
                    scores[r] += row[r] * w_conf;
                }
            }
        }
        if !any_confirmed || n_rooms == 0 {
            return (None, labels);
        }
        let mut best_idx = 0usize;
        let mut best_score = f64::NEG_INFINITY;
        for (r, &sc) in scores.iter().enumerate() {
            if sc > best_score {
                best_score = sc;
                best_idx = r;
            }
        }
        if best_score <= 0.0 {
            (None, labels)
        } else {
            (Some(best_idx), labels)
        }
    }

    pub fn frontier_room_prior_core(&self, x: f64, y: f64, instruction: &str) -> f64 {
        let lower = instruction.to_ascii_lowercase();
        let target_idx = self.match_target_key_idx(&lower);
        self.frontier_room_prior_with_target(x, y, target_idx)
    }

    fn frontier_room_prior_with_target(&self, x: f64, y: f64, target_idx: Option<usize>) -> f64 {
        let mut adj = 0.0_f64;
        if let Some(t_idx) = target_idx {
            if let (Some(r_idx), _) = self.infer_zone_room_core(x, y, 3.0) {
                let n_rooms = self.room_names.len();
                if n_rooms > 0 {
                    adj += self.target_affinities[t_idx * n_rooms + r_idx];
                }
            }
        }
        for i in 0..self.lm_label_id.len() {
            if self.id_is_doorway[self.lm_label_id[i]]
                && (self.lm_xs[i] - x).hypot(self.lm_ys[i] - y) <= 2.4
            {
                adj += 0.10;
                break;
            }
        }
        adj.clamp(-0.25, 0.35)
    }

    fn label_matches_query(&self, lid: usize, q_lower: &str, q_key: Option<usize>) -> bool {
        if q_lower.is_empty() {
            return true;
        }
        let lbl = &self.id_to_label[lid];
        if lbl.is_empty() {
            return false;
        }
        if lbl == q_lower {
            return true;
        }
        let l_key = self.id_target_key[lid];
        if q_key.is_some() || l_key.is_some() {
            return matches!(
                (q_key, l_key),
                (Some(qk), Some(lk))
                    if qk == lk
                        || (self.target_names[qk] == "chair"
                            && self.target_names[lk] == "armchair")
            );
        }
        lbl.strip_suffix(q_lower).is_some_and(|p| p.ends_with(' '))
            || q_lower
                .strip_suffix(lbl.as_str())
                .is_some_and(|p| p.ends_with(' '))
    }

    pub fn query_landmarks_core(
        &self,
        query: &str,
        room: &str,
        limit: usize,
    ) -> Vec<(String, f64, f64, f64, String, f64, i64, bool)> {
        let q_lower = query.trim().to_ascii_lowercase();
        let q_key = if q_lower.is_empty() {
            None
        } else {
            self.match_target_key_idx(&q_lower)
        };
        let room_f = room.trim().to_ascii_lowercase();
        let cap = limit.max(1);

        let mut matching: Vec<usize> = (0..self.lm_label_id.len())
            .filter(|&i| self.label_matches_query(self.lm_label_id[i], &q_lower, q_key))
            .collect();
        matching.sort_by(|&a, &b| {
            (self.lm_hits[b] >= MIN_CONFIRMED_HITS, self.lm_hits[b])
                .cmp(&(self.lm_hits[a] >= MIN_CONFIRMED_HITS, self.lm_hits[a]))
                .then_with(|| self.lm_confs[b].total_cmp(&self.lm_confs[a]))
                .then_with(|| a.cmp(&b))
        });

        let mut out = Vec::with_capacity(cap.min(matching.len()));
        for i in matching {
            let (r_opt, _) = self.infer_zone_room_core(self.lm_xs[i], self.lm_ys[i], 3.0);
            let r_name = r_opt
                .map(|ri| self.room_names[ri].as_str())
                .unwrap_or("unknown");
            if !room_f.is_empty() && !r_name.eq_ignore_ascii_case(&room_f) {
                continue;
            }
            let lid = self.lm_label_id[i];
            let confirmed = self.lm_hits[i] >= MIN_CONFIRMED_HITS;
            out.push((
                self.id_to_label[lid].clone(),
                self.lm_xs[i],
                self.lm_ys[i],
                self.lm_zs[i],
                r_name.to_owned(),
                self.lm_confs[i],
                self.lm_hits[i],
                confirmed,
            ));
            if out.len() >= cap {
                break;
            }
        }
        out
    }

    pub fn room_clusters_core(
        &self,
        anchor_x: f64,
        anchor_y: f64,
        radius_m: f64,
    ) -> Vec<(String, f64, f64, Vec<String>, usize, usize, bool)> {
        let n = self.lm_label_id.len();
        if n == 0 || !self.lm_label_id.iter().any(|&lid| !self.id_is_doorway[lid]) {
            return Vec::new();
        }
        let n_rooms = self.room_names.len();
        let mut node_xy = Vec::with_capacity(n * 2);
        let mut doors = Vec::with_capacity(n);
        let mut weights = Vec::with_capacity(n * n_rooms);
        for i in 0..n {
            let lid = self.lm_label_id[i];
            node_xy.push(self.lm_xs[i]);
            node_xy.push(self.lm_ys[i]);
            doors.push(u8::from(self.id_is_doorway[lid]));
            if self.lm_hits[i] >= MIN_CONFIRMED_HITS {
                weights.extend_from_slice(&self.id_room_weights[lid * n_rooms..(lid + 1) * n_rooms]);
            } else {
                weights.resize(weights.len() + n_rooms, 0.0);
            }
        }
        let raw = cluster_and_vote_rooms_core(
            &node_xy,
            &self.lm_confs,
            &self.lm_hits,
            &doors,
            &weights,
            n_rooms,
            [anchor_x, anchor_y],
            radius_m,
        );
        let mut out = Vec::with_capacity(raw.len());
        for (best_r, gx, gy, count, mut nearby_idx) in raw {
            nearby_idx.sort_by(|&a, &b| {
                (self.lm_hits[b] >= MIN_CONFIRMED_HITS, self.lm_hits[b])
                    .cmp(&(self.lm_hits[a] >= MIN_CONFIRMED_HITS, self.lm_hits[a]))
                    .then_with(|| self.lm_confs[b].total_cmp(&self.lm_confs[a]))
                    .then_with(|| a.cmp(&b))
            });
            let mut labels: Vec<String> = Vec::with_capacity(4);
            let mut confirmed_cnt = 0usize;
            for i in nearby_idx {
                if self.lm_hits[i] >= MIN_CONFIRMED_HITS {
                    confirmed_cnt += 1;
                }
                let lbl = &self.id_to_label[self.lm_label_id[i]];
                if labels.len() < 4 && !labels.iter().any(|l| l == lbl) {
                    labels.push(lbl.clone());
                }
            }
            let room = best_r
                .map(|r| self.room_names[r].clone())
                .unwrap_or_else(|| "unknown".to_owned());
            out.push((room, gx, gy, labels, count, confirmed_cnt, confirmed_cnt == 0));
        }
        out
    }

    pub fn summarize_for_prompt_core(
        &self,
        rx: f64,
        ry: f64,
        cand_xy: &[f64],
        cand_labels: &[String],
    ) -> String {
        if self.lm_label_id.is_empty() {
            return String::new();
        }
        let clusters = self.room_clusters_core(rx, ry, 3.5);
        let mut room_parts: Vec<String> = Vec::with_capacity(4);
        for (room, _, _, labels, _, _, provisional) in clusters.into_iter().take(4) {
            if labels.is_empty() {
                continue;
            }
            if provisional {
                let tagged: Vec<String> = labels.iter().take(3).map(|l| format!("{l}?")).collect();
                room_parts.push(format!("area({})", tagged.join(",")));
            } else {
                let tag = if room == "unknown" { "area" } else { &room };
                let top3: Vec<&str> = labels.iter().take(3).map(String::as_str).collect();
                room_parts.push(format!("{tag}({})", top3.join(",")));
            }
        }

        let n_cands = (cand_xy.len() / 2).min(cand_labels.len()).min(6);
        let mut cue_parts: Vec<String> = Vec::with_capacity(n_cands);
        for ci in 0..n_cands {
            let lbl = cand_labels[ci].trim();
            if lbl.is_empty() {
                continue;
            }
            let cx = cand_xy[ci * 2];
            let cy = cand_xy[ci * 2 + 1];
            let mut tags: Vec<&str> = Vec::with_capacity(2);
            if (0..self.lm_label_id.len()).any(|i| {
                self.id_is_doorway[self.lm_label_id[i]]
                    && (self.lm_xs[i] - cx).hypot(self.lm_ys[i] - cy) <= 2.4
            }) {
                tags.push("doorway");
            }
            if let (Some(ri), _) = self.infer_zone_room_core(cx, cy, 3.0) {
                tags.push(&self.room_names[ri]);
            }
            if !tags.is_empty() {
                cue_parts.push(format!("{lbl}={}", tags.join("/")));
            }
        }

        let mut sections: Vec<String> = Vec::with_capacity(2);
        if !room_parts.is_empty() {
            sections.push(format!("Rooms: {}.", room_parts.join("; ")));
        }
        if !cue_parts.is_empty() {
            sections.push(format!("Cues: {}.", cue_parts.join(", ")));
        }
        sections.join(" ").chars().take(280).collect()
    }

    fn link_edge(&mut self, a: i64, b: i64, arc_len: f64) {
        let key = if a < b { (a, b) } else { (b, a) };
        let rounded = (arc_len * 1000.0).round() / 1000.0;
        match self.vis_edges.get(&key) {
            Some(&prev) if prev <= arc_len => {}
            _ => {
                self.vis_edges.insert(key, rounded);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn record_pose_core(
        &mut self,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        snapshot_id: Option<&str>,
        spacing_m: f64,
        snap_frac: f64,
        max_floor_dz: f64,
        max_visited: usize,
    ) -> Option<i64> {
        if !(x.is_finite() && y.is_finite() && z.is_finite() && yaw.is_finite()) {
            return None;
        }
        if self.traj_xy.is_empty() {
            self.traj_xy.push([x, y]);
            self.prefix_arc.push(0.0);
            self.traj_total_arc = 0.0;
            self.last_traj_xyz = Some([x, y, z]);
            let (r_opt, _) = self.infer_zone_room_core(x, y, 3.0);
            let room = r_opt
                .map(|ri| self.room_names[ri].clone())
                .unwrap_or_else(|| "unknown".to_owned());
            self.vis_id.push(0);
            self.vis_xs.push(x);
            self.vis_ys.push(y);
            self.vis_zs.push(z);
            self.vis_yaws.push(yaw);
            self.vis_visits.push(1);
            self.vis_path_idx.push(0);
            self.vis_rooms.push(room);
            self.vis_snap_ids.push(snapshot_id.map(str::to_owned));
            self.vis_rejected.push(Vec::new());
            self.current_node_id = Some(0);
            self.left_path_index = 0;
            self.segment_arc_m = 0.0;
            self.revision += 1;
            self.traj_rev += 1;
            return Some(0);
        }

        let prev = self.last_traj_xyz.unwrap_or([x, y, z]);
        let dx = x - prev[0];
        let dy = y - prev[1];
        let dz = z - prev[2];
        let step_3d = (dx * dx + dy * dy + dz * dz).sqrt();
        if step_3d > 0.05 {
            let seg_xy = dx.hypot(dy);
            self.traj_xy.push([x, y]);
            self.traj_total_arc += seg_xy;
            self.prefix_arc.push(self.traj_total_arc);
            self.last_traj_xyz = Some([x, y, z]);
            if self.traj_xy.len() > 2048 {
                let drop = self.traj_xy.len() - 2048;
                let base_arc = self.prefix_arc[drop];
                self.traj_xy.drain(..drop);
                self.prefix_arc.drain(..drop);
                for v in &mut self.prefix_arc {
                    *v -= base_arc;
                }
                self.traj_total_arc = *self.prefix_arc.last().unwrap_or(&0.0);
                self.left_path_index = self.left_path_index.saturating_sub(drop);
                for p in &mut self.vis_path_idx {
                    *p = p.saturating_sub(drop);
                }
            }
            self.segment_arc_m += seg_xy;
            self.traj_rev += 1;
        }

        let path_idx = self.traj_xy.len() - 1;
        let snap_dist = snap_frac * spacing_m;
        let mut best_pos: Option<usize> = None;
        let mut best_d = f64::INFINITY;
        for i in 0..self.vis_id.len() {
            if (z - self.vis_zs[i]).abs() > max_floor_dz {
                continue;
            }
            let d = (x - self.vis_xs[i]).hypot(y - self.vis_ys[i]);
            if d < best_d {
                best_d = d;
                best_pos = Some(i);
            }
        }

        if let Some(bi) = best_pos {
            let best_nid = self.vis_id[bi];
            if best_d <= snap_dist && Some(best_nid) != self.current_node_id {
                if let Some(cur_id) = self.current_node_id {
                    self.link_edge(cur_id, best_nid, self.segment_arc_m);
                }
                self.vis_visits[bi] += 1;
                self.vis_path_idx[bi] = path_idx;
                self.current_node_id = Some(best_nid);
                self.left_path_index = path_idx;
                self.segment_arc_m = 0.0;
                self.traj_rev += 1;
            } else if best_d > spacing_m && self.vis_id.len() < max_visited {
                self.append_visited_node(x, y, z, yaw, path_idx, snapshot_id);
            }
        } else if self.vis_id.len() < max_visited {
            self.append_visited_node(x, y, z, yaw, path_idx, snapshot_id);
        }

        if let Some(cur_id) = self.current_node_id {
            if let Some(ci) = self.vis_id.iter().position(|&id| id == cur_id) {
                if let Some(sid) = snapshot_id {
                    if self.vis_snap_ids[ci].is_none()
                        || (x - self.vis_xs[ci]).hypot(y - self.vis_ys[ci]) <= 1.0
                    {
                        self.vis_snap_ids[ci] = Some(sid.to_owned());
                    }
                }
                let (r_opt, _) = self.infer_zone_room_core(self.vis_xs[ci], self.vis_ys[ci], 3.0);
                if let Some(ri) = r_opt {
                    let r_name = &self.room_names[ri];
                    if self.vis_rooms[ci] != *r_name {
                        self.vis_rooms[ci] = r_name.clone();
                        self.revision += 1;
                    }
                }
            }
        }
        self.current_node_id
    }

    fn append_visited_node(
        &mut self,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        path_idx: usize,
        snapshot_id: Option<&str>,
    ) {
        let (r_opt, _) = self.infer_zone_room_core(x, y, 3.0);
        let room = r_opt
            .map(|ri| self.room_names[ri].clone())
            .unwrap_or_else(|| "unknown".to_owned());
        let new_id = self.vis_id.len() as i64;
        self.vis_id.push(new_id);
        self.vis_xs.push(x);
        self.vis_ys.push(y);
        self.vis_zs.push(z);
        self.vis_yaws.push(yaw);
        self.vis_visits.push(1);
        self.vis_path_idx.push(path_idx);
        self.vis_rooms.push(room);
        self.vis_snap_ids.push(snapshot_id.map(str::to_owned));
        self.vis_rejected.push(Vec::new());
        if let Some(cur_id) = self.current_node_id {
            self.link_edge(cur_id, new_id, self.segment_arc_m);
        }
        self.current_node_id = Some(new_id);
        self.left_path_index = path_idx;
        self.segment_arc_m = 0.0;
        self.revision += 1;
        self.traj_rev += 1;
    }

    pub fn mark_branch_rejected_core(&mut self, node_id: i64, branch: &str) -> bool {
        let tag: String = branch.trim().chars().take(80).collect();
        if tag.is_empty() {
            return false;
        }
        let Some(idx) = self.vis_id.iter().position(|&id| id == node_id) else {
            return false;
        };
        let list = &mut self.vis_rejected[idx];
        if !list.iter().any(|b| b == &tag) {
            list.push(tag);
            if list.len() > 8 {
                let drop = list.len() - 8;
                list.drain(..drop);
            }
            self.revision += 1;
        }
        true
    }

    #[allow(clippy::type_complexity)]
    pub fn visited_node_table_core(
        &self,
        rx: f64,
        ry: f64,
        ryaw: f64,
        limit: usize,
    ) -> Vec<(i64, f64, f64, f64, f64, f64, i64, Vec<i64>, f64, Option<String>, String, Vec<String>, bool)> {
        let k = self.vis_id.len().min(limit.max(1));
        if k == 0 {
            return Vec::new();
        }
        let m = self.prefix_arc.len();
        let total = *self.prefix_arc.last().unwrap_or(&0.0);
        let mut out = Vec::with_capacity(k);
        for i in 0..k {
            let nid = self.vis_id[i];
            let dx = self.vis_xs[i] - rx;
            let dy = self.vis_ys[i] - ry;
            let dist = dx.hypot(dy);
            let bearing = wrap_angle_deg(dy.atan2(dx) - ryaw);
            let p_idx = self.vis_path_idx[i].min(m);
            let walked = if m >= 2 && p_idx < m {
                (total - self.prefix_arc[p_idx]).max(0.0)
            } else {
                0.0
            };
            let mut neighbors: Vec<i64> = self
                .vis_edges
                .keys()
                .filter_map(|&(a, b)| {
                    if a == nid {
                        Some(b)
                    } else if b == nid {
                        Some(a)
                    } else {
                        None
                    }
                })
                .collect();
            neighbors.sort_unstable();
            out.push((
                nid,
                self.vis_xs[i],
                self.vis_ys[i],
                self.vis_zs[i],
                dist,
                bearing,
                self.vis_visits[i],
                neighbors,
                walked,
                self.vis_snap_ids[i].clone(),
                self.vis_rooms[i].clone(),
                self.vis_rejected[i].clone(),
                Some(nid) == self.current_node_id,
            ));
        }
        out
    }

    pub fn load_visited_node(
        &mut self,
        node_id: i64,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        visits: i64,
        path_index: usize,
        snapshot_id: Option<String>,
        room: String,
        rejected: Vec<String>,
    ) {
        self.vis_id.push(node_id);
        self.vis_xs.push(x);
        self.vis_ys.push(y);
        self.vis_zs.push(z);
        self.vis_yaws.push(yaw);
        self.vis_visits.push(visits.max(1));
        self.vis_path_idx.push(path_index);
        self.vis_rooms.push(room);
        self.vis_snap_ids.push(snapshot_id);
        self.vis_rejected.push(rejected);
        self.current_node_id = Some(node_id);
        self.traj_rev += 1;
    }

    #[cfg(feature = "extension-module")]
    fn export_topdown_landmarks(
        &self,
        landmark_colors: &HashMap<String, [u8; 3]>,
        default_color: [u8; 3],
    ) -> (Vec<f64>, Vec<u8>, Vec<u8>, Vec<String>) {
        let n = self.lm_label_id.len();
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by(|&a, &b| {
            let da = self.id_is_doorway[self.lm_label_id[a]];
            let db = self.id_is_doorway[self.lm_label_id[b]];
            db.cmp(&da)
                .then_with(|| self.lm_hits[b].cmp(&self.lm_hits[a]))
                .then_with(|| self.lm_confs[b].total_cmp(&self.lm_confs[a]))
                .then_with(|| a.cmp(&b))
        });
        order.truncate(32);

        let mut lm_xy = Vec::with_capacity(order.len() * 2);
        let mut lm_door = Vec::with_capacity(order.len());
        let mut lm_bgr = Vec::with_capacity(order.len() * 3);
        let mut lm_tags = Vec::with_capacity(order.len());
        for i in order {
            let lid = self.lm_label_id[i];
            let lbl = &self.id_to_label[lid];
            let col = landmark_colors.get(lbl).copied().unwrap_or(default_color);
            let x = self.lm_xs[i];
            let y = self.lm_ys[i];
            lm_xy.push(x);
            lm_xy.push(y);
            lm_door.push(u8::from(self.id_is_doorway[lid]));
            lm_bgr.extend_from_slice(&col);
            let short: String = lbl.chars().take(10).collect();
            lm_tags.push(format!("{short}({x:.1},{y:.1})"));
        }
        (lm_xy, lm_door, lm_bgr, lm_tags)
    }
}

#[cfg(feature = "extension-module")]
#[pymethods]
impl SceneMemoryCore {
    #[new]
    #[pyo3(signature = (room_names, room_weight_entries, target_affinities, target_synonyms, max_nodes=96))]
    fn py_new(
        room_names: Vec<String>,
        room_weight_entries: Vec<(String, Vec<(String, f64)>)>,
        target_affinities: Vec<(String, Vec<(String, f64)>)>,
        target_synonyms: Vec<(String, String)>,
        max_nodes: usize,
    ) -> Self {
        Self::from_tables(
            room_names,
            room_weight_entries,
            target_affinities,
            target_synonyms,
            max_nodes,
        )
    }

    fn reset(&mut self) {
        self.reset_state();
    }

    #[pyo3(signature = (label, x, y, z, conf=0.5))]
    fn observe_landmark(
        &mut self,
        label: &str,
        x: f64,
        y: f64,
        z: f64,
        conf: f64,
    ) -> Option<(Option<MergedLandmark>, Option<usize>)> {
        match self.observe_landmark_core(label, x, y, z, conf) {
            LandmarkUpdate::Ignored => None,
            LandmarkUpdate::Inserted { evicted } => Some((None, evicted)),
            LandmarkUpdate::Merged(i) => {
                let row = (i, self.lm_xs[i], self.lm_ys[i], self.lm_zs[i], self.lm_confs[i], self.lm_hits[i]);
                Some((Some(row), None))
            }
        }
    }

    /// Apply the Host's one-to-one frame associations without another nearest-neighbour merge.
    fn update_landmarks(
        &mut self,
        updates: Vec<MergedLandmark>,
        mut removed: Vec<usize>,
    ) -> PyResult<()> {
        let len = self.lm_hits.len();
        if updates.iter().any(|r| r.0 >= len) || removed.iter().any(|&i| i >= len) {
            return Err(pyo3::exceptions::PyIndexError::new_err("unknown landmark row"));
        }
        for (i, x, y, z, conf, hits) in updates {
            self.lm_xs[i] = x;
            self.lm_ys[i] = y;
            self.lm_zs[i] = z;
            self.lm_confs[i] = conf;
            self.lm_hits[i] = hits;
        }
        removed.sort_unstable();
        removed.dedup();
        for i in removed.into_iter().rev() {
            self.remove_row(i);
        }
        self.revision += 1;
        Ok(())
    }

    #[pyo3(signature = (label, x, y, z, conf=0.5, hits=1))]
    fn push_landmark(&mut self, label: &str, x: f64, y: f64, z: f64, conf: f64, hits: i64) {
        let lbl = label.trim().to_ascii_lowercase();
        if lbl.is_empty() || !(x.is_finite() && y.is_finite() && z.is_finite()) {
            return;
        }
        let lid = self.intern_label(&lbl);
        self.lm_label_id.push(lid);
        self.lm_xs.push(x);
        self.lm_ys.push(y);
        self.lm_zs.push(z);
        self.lm_confs.push(if conf.is_finite() { conf.clamp(0.1, 1.0) } else { 0.5 });
        self.lm_hits.push(hits.max(1));
        self.revision += 1;
    }

    #[pyo3(signature = (x, y, radius_m=3.0))]
    fn infer_zone_room(&self, x: f64, y: f64, radius_m: f64) -> (String, Vec<String>) {
        let (r_opt, labels) = self.infer_zone_room_core(x, y, radius_m);
        let room = r_opt
            .map(|ri| self.room_names[ri].clone())
            .unwrap_or_else(|| "unknown".to_owned());
        (room, labels)
    }

    fn frontier_room_prior(&self, x: f64, y: f64, instruction: &str) -> f64 {
        self.frontier_room_prior_core(x, y, instruction)
    }

    fn frontier_room_priors_batch(&self, cand_xy: &Bound<'_, PyAny>, instruction: &str) -> PyResult<Vec<f64>> {
        let xy = read_f64_vec(&ensure_array(cand_xy.py(), cand_xy)?)?;
        let lower = instruction.to_ascii_lowercase();
        let target_idx = self.match_target_key_idx(&lower);
        let mut out = Vec::with_capacity(xy.len() / 2);
        for chunk in xy.chunks_exact(2) {
            out.push(self.frontier_room_prior_with_target(chunk[0], chunk[1], target_idx));
        }
        Ok(out)
    }

    #[pyo3(signature = (query="", room="", limit=8))]
    fn query_landmarks(
        &self,
        query: &str,
        room: &str,
        limit: usize,
    ) -> Vec<(String, f64, f64, f64, String, f64, i64, bool)> {
        self.query_landmarks_core(query, room, limit)
    }

    #[pyo3(signature = (anchor_x=0.0, anchor_y=0.0, radius_m=3.5))]
    fn room_clusters(
        &self,
        anchor_x: f64,
        anchor_y: f64,
        radius_m: f64,
    ) -> Vec<(String, f64, f64, Vec<String>, usize, usize, bool)> {
        self.room_clusters_core(anchor_x, anchor_y, radius_m)
    }

    #[pyo3(signature = (rx, ry, cand_xy, cand_labels))]
    fn summarize_for_prompt(
        &self,
        py: Python<'_>,
        rx: f64,
        ry: f64,
        cand_xy: &Bound<'_, PyAny>,
        cand_labels: Vec<String>,
    ) -> PyResult<String> {
        let xy = read_f64_vec(&ensure_array(py, cand_xy)?)?;
        Ok(self.summarize_for_prompt_core(rx, ry, &xy, &cand_labels))
    }

    #[pyo3(signature = (x, y, z, yaw, snapshot_id=None, spacing_m=2.5, snap_frac=0.6, max_floor_dz=0.6, max_visited=64))]
    #[allow(clippy::too_many_arguments)]
    fn record_pose(
        &mut self,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        snapshot_id: Option<&str>,
        spacing_m: f64,
        snap_frac: f64,
        max_floor_dz: f64,
        max_visited: usize,
    ) -> Option<i64> {
        self.record_pose_core(
            x,
            y,
            z,
            yaw,
            snapshot_id,
            spacing_m,
            snap_frac,
            max_floor_dz,
            max_visited,
        )
    }

    fn mark_branch_rejected(&mut self, node_id: i64, branch: &str) -> bool {
        self.mark_branch_rejected_core(node_id, branch)
    }

    #[pyo3(signature = (rx, ry, ryaw, limit=12))]
    fn visited_node_table(
        &self,
        py: Python<'_>,
        rx: f64,
        ry: f64,
        ryaw: f64,
        limit: usize,
    ) -> PyResult<Vec<Py<PyDict>>> {
        let rows = self.visited_node_table_core(rx, ry, ryaw, limit);
        let mut out = Vec::with_capacity(rows.len());
        for (nid, x, y, z, dist, bearing, visits, neighbors, walked, snap_id, room, rejected, is_cur) in rows {
            let d = PyDict::new(py);
            d.set_item(pyo3::intern!(py, "node_id"), nid)?;
            d.set_item(pyo3::intern!(py, "x"), (x * 1000.0).round_ties_even() / 1000.0)?;
            d.set_item(pyo3::intern!(py, "y"), (y * 1000.0).round_ties_even() / 1000.0)?;
            d.set_item(pyo3::intern!(py, "z"), (z * 1000.0).round_ties_even() / 1000.0)?;
            d.set_item(pyo3::intern!(py, "dist_m"), (dist * 100.0).round_ties_even() / 100.0)?;
            d.set_item(pyo3::intern!(py, "rel_bearing_deg"), (bearing * 10.0).round_ties_even() / 10.0)?;
            d.set_item(pyo3::intern!(py, "visits"), visits)?;
            d.set_item(pyo3::intern!(py, "neighbors"), neighbors)?;
            d.set_item(pyo3::intern!(py, "return_walked_m"), (walked * 100.0).round_ties_even() / 100.0)?;
            d.set_item(pyo3::intern!(py, "snapshot_id"), snap_id)?;
            d.set_item(pyo3::intern!(py, "room"), room)?;
            d.set_item(pyo3::intern!(py, "rejected_branches"), rejected)?;
            d.set_item(pyo3::intern!(py, "is_current"), is_cur)?;
            out.push(d.unbind());
        }
        Ok(out)
    }

    #[pyo3(signature = (node_id, x, y, z, yaw, visits, path_index, snapshot_id, room, rejected))]
    #[allow(clippy::too_many_arguments)]
    fn push_visited_node(
        &mut self,
        node_id: i64,
        x: f64,
        y: f64,
        z: f64,
        yaw: f64,
        visits: i64,
        path_index: usize,
        snapshot_id: Option<String>,
        room: String,
        rejected: Vec<String>,
    ) {
        self.load_visited_node(
            node_id,
            x,
            y,
            z,
            yaw,
            visits,
            path_index,
            snapshot_id,
            room,
            rejected,
        );
    }

    /// Compute viewport and render semantic top-down map directly from internal memory buffers.
    #[pyo3(signature = (
        rx, ry, ryaw, focus_xy, range_m, size_px,
        snap_xyyaw, snap_tags, landmark_colors, default_color,
        occ_grid=None, occ_origin_x=0.0, occ_origin_y=0.0, occ_res_m=0.20,
        frontier_xy=None, rejected_xy=None
    ))]
    #[allow(clippy::too_many_arguments)]
    fn render_semantic_topdown(
        &self,
        py: Python<'_>,
        rx: f64,
        ry: f64,
        ryaw: f64,
        focus_xy: Option<(f64, f64)>,
        range_m: f64,
        size_px: usize,
        snap_xyyaw: &Bound<'_, PyAny>,
        snap_tags: Vec<String>,
        landmark_colors: Vec<(String, (u8, u8, u8))>,
        default_color: (u8, u8, u8),
        occ_grid: Option<&Bound<'_, PyAny>>,
        occ_origin_x: f64,
        occ_origin_y: f64,
        occ_res_m: f64,
        frontier_xy: Option<&Bound<'_, PyAny>>,
        rejected_xy: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<(Py<PyAny>, f64, f64, f64, usize)> {
        let s_vals = read_f64_vec(snap_xyyaw)?;
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (rx, rx, ry, ry);
        let mut pts_xy: Vec<(f64, f64)> = Vec::with_capacity(
            1 + self.lm_xs.len() + s_vals.len() / 3 + self.vis_xs.len(),
        );
        pts_xy.push((rx, ry));
        for i in 0..self.lm_xs.len() {
            let (px, py_w) = (self.lm_xs[i], self.lm_ys[i]);
            min_x = min_x.min(px);
            max_x = max_x.max(px);
            min_y = min_y.min(py_w);
            max_y = max_y.max(py_w);
            pts_xy.push((px, py_w));
        }
        for c in s_vals.chunks_exact(3) {
            min_x = min_x.min(c[0]);
            max_x = max_x.max(c[0]);
            min_y = min_y.min(c[1]);
            max_y = max_y.max(c[1]);
            pts_xy.push((c[0], c[1]));
        }
        for i in 0..self.vis_xs.len() {
            let (px, py_w) = (self.vis_xs[i], self.vis_ys[i]);
            min_x = min_x.min(px);
            max_x = max_x.max(px);
            min_y = min_y.min(py_w);
            max_y = max_y.max(py_w);
            pts_xy.push((px, py_w));
        }
        let (cx, cy) = match focus_xy {
            Some((fx, fy)) => (fx, fy),
            None => (0.5 * (min_x + max_x), 0.5 * (min_y + max_y)),
        };
        let mut span = 0.0_f64;
        for (px, py_w) in pts_xy {
            span = span.max((px - cx).abs()).max((py_w - cy).abs());
        }
        let eff_range = range_m.max((span * 1.18 + 1.5).min(24.0)).clamp(6.0, 24.0);
        let sz = size_px.max(256);

        let clusters = self.room_clusters_core(rx, ry, 3.5);
        let mut cluster_xy = Vec::with_capacity(clusters.len().min(6) * 2);
        let mut cluster_tags = Vec::with_capacity(clusters.len().min(6));
        for (room, gx, gy, _, _, _, _) in clusters.into_iter().take(6) {
            cluster_xy.push(gx);
            cluster_xy.push(gy);
            cluster_tags.push(if room == "unknown" {
                "AREA".to_owned()
            } else {
                room.to_ascii_uppercase()
            });
        }

        let mut col_map = HashMap::with_capacity(landmark_colors.len());
        for (k, rgb) in landmark_colors {
            col_map.insert(k.to_ascii_lowercase(), [rgb.0, rgb.1, rgb.2]);
        }
        let (lm_xy, lm_door, lm_bgr, lm_tags) =
            self.export_topdown_landmarks(&col_map, [default_color.0, default_color.1, default_color.2]);

        let n_vis = self.vis_id.len().min(32);
        let mut v_xy = Vec::with_capacity(n_vis * 2);
        for i in 0..n_vis {
            v_xy.push(self.vis_xs[i]);
            v_xy.push(self.vis_ys[i]);
        }
        let f_vals = match frontier_xy {
            Some(obj) if !obj.is_none() => read_f64_vec(obj)?,
            _ => Vec::new(),
        };
        let r_vals = match rejected_xy {
            Some(obj) if !obj.is_none() => read_f64_vec(obj)?,
            _ => Vec::new(),
        };
        let occ_view = match occ_grid {
            Some(obj) if !obj.is_none() => Some(read_occ_grid_view(obj)?),
            _ => None,
        };
        let (_, buf) = match occ_view {
            Some(ref ov) => {
                let slice = ov.as_slice(py);
                let (oh, ow) = ov.dims();
                render_semantic_topdown_slice(
                    rx,
                    ry,
                    ryaw,
                    cx,
                    cy,
                    eff_range,
                    sz,
                    &s_vals,
                    &snap_tags,
                    &cluster_xy,
                    &cluster_tags,
                    &lm_xy,
                    &lm_door,
                    &lm_bgr,
                    &lm_tags,
                    &v_xy,
                    &self.vis_id[..n_vis],
                    Some((slice, oh, ow, occ_origin_x, occ_origin_y, occ_res_m)),
                    &f_vals,
                    &r_vals,
                )
            }
            None => render_semantic_topdown_slice(
                rx,
                ry,
                ryaw,
                cx,
                cy,
                eff_range,
                sz,
                &s_vals,
                &snap_tags,
                &cluster_xy,
                &cluster_tags,
                &lm_xy,
                &lm_door,
                &lm_bgr,
                &lm_tags,
                &v_xy,
                &self.vis_id[..n_vis],
                None,
                &f_vals,
                &r_vals,
            ),
        };
        Ok((make_u8_array_shape(py, &[sz, sz, 3], &buf)?, cx, cy, eff_range, sz))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clusters_and_visited_metrics_work() {
        let xy = [6.0, 2.0, 6.4, 2.2, -4.0, -2.0, -2.5, -1.5];
        let confs = [0.85, 0.80, 0.90, 0.75];
        let hits = [2, 1, 3, 1];
        let doors = [0, 0, 0, 1];
        // 2 rooms: room 0 = kitchen (weights on node 0,1), room 1 = bedroom (node 2)
        let weights = [
            2.0, 0.0,
            2.0, 0.0,
            0.0, 2.4,
            0.0, 0.0,
        ];
        let res = cluster_and_vote_rooms_core(
            &xy, &confs, &hits, &doors, &weights, 2, [0.0, 0.0], 3.5,
        );
        assert_eq!(res.len(), 2);
        assert_eq!(res[0].0, Some(1)); // bedroom closer to (0,0)
        assert_eq!(res[1].0, Some(0)); // kitchen farther

        let near = nearest_visited_node_core(&[0.0, 0.0, 0.0, 2.0, 0.0, 3.0, 1.0, 0.0, 0.1], 0.9, 0.0, 0.0, 0.6);
        assert_eq!(near.unwrap().0, 2);

        let (dists, _, walked) = visited_node_metrics_core(
            &[0.0, 0.0, 0.0, 3.0, 0.0, 0.0],
            &[0, 2],
            &[0.0, 0.0, 1.5, 0.0, 3.0, 0.0],
            3.0,
            0.0,
            0.0,
        );
        assert!((dists[0] - 3.0).abs() < 1e-12);
        assert!((walked[0] - 3.0).abs() < 1e-12);
        assert!((walked[1] - 0.0).abs() < 1e-12);
    }

    #[test]
    fn scene_memory_core_tracks_landmarks_rooms_and_o1_arc() {
        let mut core = SceneMemoryCore::from_tables(
            vec!["office".to_owned(), "qc_lab".to_owned()],
            vec![
                ("office".to_owned(), vec![("sofa".to_owned(), 0.9), ("desk".to_owned(), 1.8)]),
                ("qc_lab".to_owned(), vec![("cmm machine".to_owned(), 2.5)]),
            ],
            vec![("sofa".to_owned(), vec![("office".to_owned(), 0.18), ("qc_lab".to_owned(), -0.15)])],
            vec![("沙发".to_owned(), "sofa".to_owned()), ("sofa".to_owned(), "sofa".to_owned())],
            96,
        );
        assert_eq!(
            core.observe_landmark_core("sofa", 2.0, 1.0, 0.5, 0.8),
            LandmarkUpdate::Inserted { evicted: None }
        );
        assert_eq!(core.observe_landmark_core("sofa", 2.4, 1.0, 0.5, 0.9), LandmarkUpdate::Merged(0));
        core.observe_landmark_core("doorway", -3.0, -3.0, 0.4, 0.9);
        assert_eq!(core.lm_hits.len(), 2);
        let hits = core.query_landmarks_core("沙发", "", 4);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].4, "office");
        assert!(hits[0].7);
        assert!((core.frontier_room_prior_core(2.1, 1.0, "找蓝色沙发") - 0.18).abs() < 1e-12);
        assert!((core.frontier_room_prior_core(-2.5, -2.5, "找蓝色沙发") - 0.10).abs() < 1e-12);

        core.record_pose_core(0.0, 0.0, 0.45, 0.0, Some("snap_01"), 2.5, 0.6, 0.6, 64);
        core.record_pose_core(3.0, 0.0, 0.45, 0.0, Some("snap_02"), 2.5, 0.6, 0.6, 64);
        let table = core.visited_node_table_core(3.0, 0.0, 0.0, 12);
        assert_eq!(table.len(), 2);
        assert!((table[0].8 - 3.0).abs() < 1e-12);
        assert!((table[1].8 - 0.0).abs() < 1e-12);
        let summary = core.summarize_for_prompt_core(2.0, 1.0, &[-2.5, -2.5], &["A".to_owned()]);
        assert!(summary.contains("office(sofa)") && summary.contains("A=doorway"));

        // Elevation Z-gate (>0.8m stays separate, <=0.8m merges).
        let n_before = core.lm_hits.len();
        core.observe_landmark_core("chair", 1.0, 1.0, 0.4, 0.7);
        core.observe_landmark_core("chair", 1.1, 1.0, 2.8, 0.7);
        assert_eq!(core.lm_hits.len(), n_before + 2);
        core.observe_landmark_core("chair", 1.1, 1.0, 0.7, 0.8);
        assert_eq!(core.lm_hits.len(), n_before + 2);
    }
}
