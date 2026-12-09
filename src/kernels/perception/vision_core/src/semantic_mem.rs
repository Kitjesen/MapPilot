//! 3D landmark matching, room clustering/voting, and visited-node lookup kernels.

#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::py_array::{
    ensure_array, make_f64_array1, read_f64_vec, read_i64_vec, read_u8_vec,
};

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
}
