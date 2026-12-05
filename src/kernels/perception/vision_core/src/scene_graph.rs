//! Scene graph kernels: Euclidean DBSCAN region clustering and 3D spatial-hash AABB relations.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::intern;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PyList, PyString};

#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, read_f64_vec, read_i64_vec};

#[derive(Default)]
struct GridHasher(u64);

impl Hasher for GridHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut h = self.0;
        for &b in bytes {
            h = h.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(b as u64);
        }
        self.0 = h;
    }

    #[inline]
    fn write_i64(&mut self, i: i64) {
        let mut x = (i as u64).wrapping_add(0x9e37_79b9_7f4a_7c15);
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        self.0 = self.0.rotate_left(13) ^ x ^ (x >> 31);
    }
}

type GridMap3<V> = HashMap<(i64, i64, i64), V, BuildHasherDefault<GridHasher>>;
type GridMap2<V> = HashMap<(i64, i64), V, BuildHasherDefault<GridHasher>>;

pub type SpatialRelationTuple = (i64, &'static str, i64, f64);

#[inline]
fn round2(val: f64) -> f64 {
    (val * 100.0).round_ties_even() / 100.0
}

/// Exact Euclidean DBSCAN supporting 2D and 3D (or general D>=1) point arrays.
pub fn dbscan_regions_3d_core(
    positions: &[f64],
    n: usize,
    dim: usize,
    eps: f64,
    min_samples: usize,
) -> Vec<i64> {
    if n == 0 || dim == 0 || positions.len() < n * dim {
        return Vec::new();
    }
    if !(eps >= 0.0) || !eps.is_finite() {
        return vec![-1; n];
    }

    let eps_sq_pad = if eps > 0.0 {
        let p = eps * (1.0 + 1e-9);
        p * p
    } else {
        0.0
    };

    let mut adj: Vec<Vec<usize>> = (0..n).map(|i| vec![i]).collect();

    let can_hash = n > 64
        && eps > 0.0
        && (dim == 2 || dim == 3)
        && positions[..n * dim]
            .iter()
            .all(|&v| v.is_finite() && (v / eps).abs() < 1e14);

    if can_hash && dim == 2 {
        let inv_eps = 1.0 / eps;
        let mut buckets: GridMap2<Vec<usize>> =
            HashMap::with_capacity_and_hasher(n, BuildHasherDefault::default());
        let mut cells = Vec::with_capacity(n);
        for i in 0..n {
            let p = &positions[i * 2..i * 2 + 2];
            let key = ((p[0] * inv_eps).floor() as i64, (p[1] * inv_eps).floor() as i64);
            buckets.entry(key).or_default().push(i);
            cells.push(key);
        }
        for i in 0..n {
            let (cx, cy) = cells[i];
            let pi = &positions[i * 2..i * 2 + 2];
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if let Some(bucket) = buckets.get(&(cx + dx, cy + dy)) {
                        for &j in bucket {
                            if j <= i {
                                continue;
                            }
                            let pj = &positions[j * 2..j * 2 + 2];
                            let d0 = pi[0] - pj[0];
                            let d1 = pi[1] - pj[1];
                            let d_sq = d0 * d0 + d1 * d1;
                            if d_sq <= eps_sq_pad && d_sq.sqrt() <= eps {
                                adj[i].push(j);
                                adj[j].push(i);
                            }
                        }
                    }
                }
            }
        }
    } else if can_hash && dim == 3 {
        let inv_eps = 1.0 / eps;
        let mut buckets: GridMap3<Vec<usize>> =
            HashMap::with_capacity_and_hasher(n, BuildHasherDefault::default());
        let mut cells = Vec::with_capacity(n);
        for i in 0..n {
            let p = &positions[i * 3..i * 3 + 3];
            let key = (
                (p[0] * inv_eps).floor() as i64,
                (p[1] * inv_eps).floor() as i64,
                (p[2] * inv_eps).floor() as i64,
            );
            buckets.entry(key).or_default().push(i);
            cells.push(key);
        }
        for i in 0..n {
            let (cx, cy, cz) = cells[i];
            let pi = &positions[i * 3..i * 3 + 3];
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(bucket) = buckets.get(&(cx + dx, cy + dy, cz + dz)) {
                            for &j in bucket {
                                if j <= i {
                                    continue;
                                }
                                let pj = &positions[j * 3..j * 3 + 3];
                                let d0 = pi[0] - pj[0];
                                let d1 = pi[1] - pj[1];
                                let d2 = pi[2] - pj[2];
                                let d_sq = d0 * d0 + d1 * d1 + d2 * d2;
                                if d_sq <= eps_sq_pad && d_sq.sqrt() <= eps {
                                    adj[i].push(j);
                                    adj[j].push(i);
                                }
                            }
                        }
                    }
                }
            }
        }
    } else {
        for i in 0..n {
            let pi = &positions[i * dim..(i + 1) * dim];
            for j in (i + 1)..n {
                let pj = &positions[j * dim..(j + 1) * dim];
                let mut d_sq = 0.0_f64;
                for k in 0..dim {
                    let diff = pi[k] - pj[k];
                    d_sq += diff * diff;
                }
                if d_sq <= eps_sq_pad && d_sq.sqrt() <= eps {
                    adj[i].push(j);
                    adj[j].push(i);
                }
            }
        }
    }

    let is_core: Vec<bool> = adj.iter().map(|nbrs| nbrs.len() >= min_samples).collect();
    const UNVISITED: i64 = -2;
    let mut labels = vec![UNVISITED; n];
    let mut stack: Vec<usize> = Vec::with_capacity(n.min(64));
    let mut cluster_id = 0i64;

    for i in 0..n {
        if labels[i] != UNVISITED || !is_core[i] {
            continue;
        }
        labels[i] = cluster_id;
        stack.clear();
        stack.push(i);
        while let Some(u) = stack.pop() {
            for &v in &adj[u] {
                if labels[v] == UNVISITED || labels[v] == -1 {
                    let was_unvisited = labels[v] == UNVISITED;
                    labels[v] = cluster_id;
                    if was_unvisited && is_core[v] {
                        stack.push(v);
                    }
                }
            }
        }
        cluster_id += 1;
    }

    for lbl in &mut labels {
        if *lbl == UNVISITED {
            *lbl = -1;
        }
    }
    labels
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn emit_pair_relations(
    out: &mut Vec<SpatialRelationTuple>,
    id_a: i64,
    pos_a: &[f64],
    ext_a: &[f64],
    id_b: i64,
    pos_b: &[f64],
    ext_b: &[f64],
    near_threshold: f64,
    on_threshold: f64,
) {
    let dx = pos_a[0] - pos_b[0];
    let dy = pos_a[1] - pos_b[1];
    let dz = pos_a[2] - pos_b[2];
    let dist_3d = (dx * dx + dy * dy + dz * dz).sqrt();

    let abs_dx = dx.abs();
    let abs_dy = dy.abs();
    let abs_dz = dz.abs();
    let sum_ext_x = ext_a[0] + ext_b[0];
    let sum_ext_y = ext_a[1] + ext_b[1];
    let sum_ext_z = ext_a[2] + ext_b[2];

    let gap_x = (abs_dx - sum_ext_x).max(0.0);
    let gap_y = (abs_dy - sum_ext_y).max(0.0);
    let gap_z = (abs_dz - sum_ext_z).max(0.0);
    let bbox_gap_3d = (gap_x * gap_x + gap_y * gap_y + gap_z * gap_z).sqrt();
    let bbox_gap_2d = (gap_x * gap_x + gap_y * gap_y).sqrt();

    let horizontal_overlap = abs_dx < sum_ext_x && abs_dy < sum_ext_y;

    if bbox_gap_3d < near_threshold {
        out.push((id_a, "near", id_b, round2(dist_3d)));
    }

    let offset = [abs_dx, abs_dy, abs_dz];
    let contains = |outer: &[f64], inner: &[f64]| {
        (0..3).all(|k| offset[k] <= outer[k] - inner[k])
            && (0..3).any(|k| inner[k] < outer[k])
    };
    if contains(ext_b, ext_a) {
        out.push((id_a, "inside", id_b, 0.0));
    } else if contains(ext_a, ext_b) {
        out.push((id_b, "inside", id_a, 0.0));
    }

    if horizontal_overlap {
        let a_bottom = pos_a[2] - ext_a[2];
        let a_top = pos_a[2] + ext_a[2];
        let b_bottom = pos_b[2] - ext_b[2];
        let b_top = pos_b[2] + ext_b[2];
        let on_tolerance = on_threshold + 0.1 * sum_ext_z;

        let ab_diff = (a_bottom - b_top).abs();
        let ba_diff = (b_bottom - a_top).abs();
        if ab_diff < on_tolerance && dz > 0.0 {
            out.push((id_a, "on", id_b, round2(ab_diff)));
        } else if ba_diff < on_tolerance && dz < 0.0 {
            out.push((id_b, "on", id_a, round2(ba_diff)));
        }

        if gap_z > on_tolerance {
            if dz > 0.0 {
                out.push((id_a, "above", id_b, round2(gap_z)));
            } else {
                out.push((id_a, "below", id_b, round2(gap_z)));
            }
        }
    }

    if bbox_gap_2d < near_threshold * 2.0 {
        let dir_threshold_y = sum_ext_y + 0.3;
        let dir_threshold_x = sum_ext_x + 0.3;

        if dy > dir_threshold_y {
            out.push((id_a, "left_of", id_b, 0.0));
        } else if dy < -dir_threshold_y {
            out.push((id_a, "right_of", id_b, 0.0));
        }

        if dx > dir_threshold_x {
            out.push((id_a, "in_front_of", id_b, 0.0));
        } else if dx < -dir_threshold_x {
            out.push((id_a, "behind", id_b, 0.0));
        }
    }
}

/// 3D spatial-hash or brute-force AABB spatial relation classification matching `SceneGraphBuilder`.
#[allow(clippy::too_many_arguments)]
pub fn compute_spatial_relations_3d_core(
    object_ids: &[i64],
    positions: &[f64],
    extents: &[f64],
    near_threshold: f64,
    on_threshold: f64,
    cell_size: f64,
    hash_threshold: usize,
    strategy: &str,
) -> Result<Vec<SpatialRelationTuple>, String> {
    let n = object_ids.len();
    let use_hash = match strategy {
        "auto" => n > hash_threshold,
        "hash" => true,
        "bruteforce" => false,
        other => return Err(format!("unknown strategy: '{other}'")),
    };

    if n < 2 || positions.len() < n * 3 || extents.len() < n * 3 {
        return Ok(Vec::new());
    }

    let mut relations: Vec<SpatialRelationTuple> = Vec::with_capacity(n.min(256) * 4);
    let max_relation_dist = near_threshold * 3.0;
    let can_hash = use_hash
        && extents[..n * 3].iter().all(|&e| e <= max_relation_dist)
        && cell_size > 0.0
        && cell_size.is_finite()
        && positions[..n * 3]
            .iter()
            .all(|&v| v.is_finite() && (v / cell_size).abs() < 1e14);

    if can_hash {
        let inv_cell = 1.0 / cell_size;
        let mut buckets: GridMap3<Vec<usize>> =
            HashMap::with_capacity_and_hasher(n, BuildHasherDefault::default());
        let mut cell_of = Vec::with_capacity(n);
        for idx in 0..n {
            let p = &positions[idx * 3..idx * 3 + 3];
            let key = (
                (p[0] * inv_cell).floor() as i64,
                (p[1] * inv_cell).floor() as i64,
                (p[2] * inv_cell).floor() as i64,
            );
            buckets.entry(key).or_default().push(idx);
            cell_of.push(key);
        }

        let ring = ((max_relation_dist / cell_size).ceil() as i64).max(1);
        let mut neighbors: Vec<usize> = Vec::with_capacity(64);

        for i in 0..n {
            let (cx, cy, cz) = cell_of[i];
            neighbors.clear();
            for ox in -ring..=ring {
                for oy in -ring..=ring {
                    for oz in -ring..=ring {
                        if let Some(bucket) = buckets.get(&(cx + ox, cy + oy, cz + oz)) {
                            for &j in bucket {
                                if j > i {
                                    neighbors.push(j);
                                }
                            }
                        }
                    }
                }
            }
            // Each object lives in exactly one cell, so neighbors are unique; sorting
            // yields exact ascending (i, j) brute-force order with zero global pair set.
            neighbors.sort_unstable();
            let pos_a = &positions[i * 3..i * 3 + 3];
            let ext_a = &extents[i * 3..i * 3 + 3];
            let id_a = object_ids[i];
            for &j in &neighbors {
                emit_pair_relations(
                    &mut relations,
                    id_a,
                    pos_a,
                    ext_a,
                    object_ids[j],
                    &positions[j * 3..j * 3 + 3],
                    &extents[j * 3..j * 3 + 3],
                    near_threshold,
                    on_threshold,
                );
            }
        }
    } else {
        for i in 0..n {
            let pos_a = &positions[i * 3..i * 3 + 3];
            let ext_a = &extents[i * 3..i * 3 + 3];
            let id_a = object_ids[i];
            for j in (i + 1)..n {
                emit_pair_relations(
                    &mut relations,
                    id_a,
                    pos_a,
                    ext_a,
                    object_ids[j],
                    &positions[j * 3..j * 3 + 3],
                    &extents[j * 3..j * 3 + 3],
                    near_threshold,
                    on_threshold,
                );
            }
        }
    }

    Ok(relations)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (positions, eps, min_samples=1))]
pub fn dbscan_regions_3d(
    py: Python<'_>,
    positions: &Bound<'_, PyAny>,
    eps: f64,
    min_samples: usize,
) -> PyResult<Vec<i64>> {
    let arr = ensure_array(py, positions)?;
    let ndim: usize = arr.getattr("ndim")?.extract()?;
    if ndim != 2 {
        return Ok(Vec::new());
    }
    let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
    let (n, dim) = (shape[0], shape[1]);
    if n == 0 || dim == 0 {
        return Ok(Vec::new());
    }
    let vals = read_f64_vec(&arr)?;
    Ok(dbscan_regions_3d_core(&vals, n, dim, eps, min_samples))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (object_ids, positions, extents, near_threshold=1.5, on_threshold=0.3, cell_size=2.5, hash_threshold=100, strategy="auto"))]
#[allow(clippy::too_many_arguments)]
pub fn compute_spatial_relations_3d(
    py: Python<'_>,
    object_ids: &Bound<'_, PyAny>,
    positions: &Bound<'_, PyAny>,
    extents: &Bound<'_, PyAny>,
    near_threshold: f64,
    on_threshold: f64,
    cell_size: f64,
    hash_threshold: usize,
    strategy: &str,
) -> PyResult<Vec<SpatialRelationTuple>> {
    let ids_arr = ensure_array(py, object_ids)?;
    let pos_arr = ensure_array(py, positions)?;
    let ext_arr = ensure_array(py, extents)?;

    let ids = read_i64_vec(&ids_arr)?;
    let n = ids.len();
    if n < 2 {
        return match strategy {
            "auto" | "hash" | "bruteforce" => Ok(Vec::new()),
            other => Err(PyValueError::new_err(format!("unknown strategy: '{other}'"))),
        };
    }

    let pos_shape: Vec<usize> = pos_arr.getattr("shape")?.extract()?;
    let ext_shape: Vec<usize> = ext_arr.getattr("shape")?.extract()?;
    if pos_shape.len() != 2
        || ext_shape.len() != 2
        || pos_shape[0] < n
        || ext_shape[0] < n
        || pos_shape[1] < 3
        || ext_shape[1] < 3
    {
        return Ok(Vec::new());
    }

    let pos_raw = read_f64_vec(&pos_arr)?;
    let ext_raw = read_f64_vec(&ext_arr)?;
    let pos_xyz: Vec<f64> = if pos_shape[1] == 3 {
        pos_raw
    } else {
        pos_raw
            .chunks_exact(pos_shape[1])
            .take(n)
            .flat_map(|r| [r[0], r[1], r[2]])
            .collect()
    };
    let ext_xyz: Vec<f64> = if ext_shape[1] == 3 {
        ext_raw
    } else {
        ext_raw
            .chunks_exact(ext_shape[1])
            .take(n)
            .flat_map(|r| [r[0], r[1], r[2]])
            .collect()
    };

    compute_spatial_relations_3d_core(
        &ids,
        &pos_xyz,
        &ext_xyz,
        near_threshold,
        on_threshold,
        cell_size,
        hash_threshold,
        strategy,
    )
    .map_err(PyValueError::new_err)
}

#[cfg(feature = "extension-module")]
#[pyclass(name = "SpatialRelation", module = "lingtu_vision_core")]
#[derive(Clone, Debug)]
pub struct PySpatialRelation {
    #[pyo3(get, set)]
    pub subject_id: i64,
    rel_static: Option<&'static str>,
    rel_owned: String,
    #[pyo3(get, set)]
    pub object_id: i64,
    #[pyo3(get, set)]
    pub distance: f64,
}

#[cfg(feature = "extension-module")]
impl PySpatialRelation {
    #[inline]
    fn relation_str(&self) -> &str {
        self.rel_static.unwrap_or(self.rel_owned.as_str())
    }
}

#[cfg(feature = "extension-module")]
#[pymethods]
impl PySpatialRelation {
    #[new]
    #[pyo3(signature = (subject_id=-1, relation="", object_id=-1, distance=0.0))]
    fn new(subject_id: i64, relation: &str, object_id: i64, distance: f64) -> Self {
        let rel_static = match relation {
            "" => Some(""),
            "near" => Some("near"),
            "inside" => Some("inside"),
            "on" => Some("on"),
            "above" => Some("above"),
            "below" => Some("below"),
            "left_of" => Some("left_of"),
            "right_of" => Some("right_of"),
            "in_front_of" => Some("in_front_of"),
            "behind" => Some("behind"),
            _ => None,
        };
        let rel_owned = if rel_static.is_some() {
            String::new()
        } else {
            relation.to_owned()
        };
        Self {
            subject_id,
            rel_static,
            rel_owned,
            object_id,
            distance,
        }
    }

    #[getter]
    fn relation<'py>(&self, py: Python<'py>) -> Bound<'py, PyString> {
        match self.rel_static {
            Some("") => intern!(py, "").clone(),
            Some("near") => intern!(py, "near").clone(),
            Some("inside") => intern!(py, "inside").clone(),
            Some("on") => intern!(py, "on").clone(),
            Some("above") => intern!(py, "above").clone(),
            Some("below") => intern!(py, "below").clone(),
            Some("left_of") => intern!(py, "left_of").clone(),
            Some("right_of") => intern!(py, "right_of").clone(),
            Some("in_front_of") => intern!(py, "in_front_of").clone(),
            Some("behind") => intern!(py, "behind").clone(),
            Some(s) => PyString::new(py, s),
            None => PyString::new(py, &self.rel_owned),
        }
    }

    #[setter]
    fn set_relation(&mut self, value: String) {
        self.rel_static = None;
        self.rel_owned = value;
    }

    fn __eq__(&self, other: &Bound<'_, PyAny>) -> PyResult<bool> {
        if let Ok(rhs) = other.extract::<PyRef<'_, PySpatialRelation>>() {
            return Ok(self.subject_id == rhs.subject_id
                && self.object_id == rhs.object_id
                && self.distance == rhs.distance
                && self.relation_str() == rhs.relation_str());
        }
        let Ok(sid) = other.getattr("subject_id").and_then(|v| v.extract::<i64>()) else {
            return Ok(false);
        };
        let Ok(oid) = other.getattr("object_id").and_then(|v| v.extract::<i64>()) else {
            return Ok(false);
        };
        let Ok(dist) = other.getattr("distance").and_then(|v| v.extract::<f64>()) else {
            return Ok(false);
        };
        let Ok(rel) = other.getattr("relation").and_then(|v| v.extract::<String>()) else {
            return Ok(false);
        };
        Ok(self.subject_id == sid
            && self.object_id == oid
            && self.distance == dist
            && self.relation_str() == rel)
    }

    fn __repr__(&self) -> String {
        format!(
            "SpatialRelation(subject_id={}, relation='{}', object_id={}, distance={})",
            self.subject_id,
            self.relation_str(),
            self.object_id,
            self.distance
        )
    }

    fn __copy__(&self) -> Self {
        self.clone()
    }

    fn __deepcopy__(&self, _memo: &Bound<'_, PyAny>) -> Self {
        self.clone()
    }

    fn __reduce__<'py>(&self, py: Python<'py>) -> PyResult<(Py<PyAny>, (i64, String, i64, f64))> {
        let cls = py.get_type::<Self>().into_any().unbind();
        Ok((
            cls,
            (
                self.subject_id,
                self.relation_str().to_owned(),
                self.object_id,
                self.distance,
            ),
        ))
    }
}

/// Build an eager Python `list[SpatialRelation]` directly in Rust without intermediate tuples.
#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (object_ids, positions, extents, near_threshold=1.5, on_threshold=0.3, cell_size=2.5, hash_threshold=100, strategy="auto"))]
#[allow(clippy::too_many_arguments)]
pub fn compute_spatial_relations_objects(
    py: Python<'_>,
    object_ids: &Bound<'_, PyAny>,
    positions: &Bound<'_, PyAny>,
    extents: &Bound<'_, PyAny>,
    near_threshold: f64,
    on_threshold: f64,
    cell_size: f64,
    hash_threshold: usize,
    strategy: &str,
) -> PyResult<Py<PyList>> {
    let raw = compute_spatial_relations_3d(
        py,
        object_ids,
        positions,
        extents,
        near_threshold,
        on_threshold,
        cell_size,
        hash_threshold,
        strategy,
    )?;
    let items: Vec<Py<PySpatialRelation>> = raw
        .into_iter()
        .map(|(subject_id, rel, object_id, distance)| {
            Py::new(
                py,
                PySpatialRelation {
                    subject_id,
                    rel_static: Some(rel),
                    rel_owned: String::new(),
                    object_id,
                    distance,
                },
            )
        })
        .collect::<PyResult<_>>()?;
    Ok(PyList::new(py, items)?.unbind())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dbscan_clusters_2d_and_3d_points() {
        let pts_2d = [0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 10.0, 10.0, 11.0, 10.0];
        let labels = dbscan_regions_3d_core(&pts_2d, 5, 2, 1.5, 1);
        assert_eq!(labels, vec![0, 0, 0, 1, 1]);

        let pts_3d = [0.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 5.5];
        let labels_3d = dbscan_regions_3d_core(&pts_3d, 3, 3, 1.0, 1);
        assert_eq!(labels_3d, vec![0, 1, 1]);
    }

    #[test]
    fn contained_boxes() {
        let ids = [9, 4, 7];
        let pos = [0.,0.,0., 7.,0.,0., 0.,0.,0.];
        let ext = [8.,8.,8., 1.,1.,1., 8.,8.,8.];
        let relations = compute_spatial_relations_3d_core(
            &ids, &pos, &ext, 1.5, 0.3, 1., 2, "hash",
        ).unwrap();
        let inside: Vec<_> = relations.into_iter().filter(|r| r.1 == "inside").collect();
        assert_eq!(inside, [(4,"inside",9,0.), (4,"inside",7,0.)]);
    }

    #[test]
    fn spatial_hash_matches_bruteforce_exact_order() {
        let mut ids = Vec::new();
        let mut pos = Vec::new();
        let mut ext = Vec::new();
        let mut state: u64 = 123456789;
        let mut next_u = || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((state >> 33) as f64) / ((1u64 << 31) as f64)
        };
        for i in 0..140 {
            ids.push(i as i64);
            pos.extend_from_slice(&[next_u() * 20.0, next_u() * 20.0, next_u() * 2.5]);
            let e = 0.1 + next_u() * 0.3;
            ext.extend_from_slice(&[e, e, e]);
        }
        let brute = compute_spatial_relations_3d_core(
            &ids, &pos, &ext, 1.5, 0.3, 2.5, 100, "bruteforce",
        )
        .unwrap();
        let hashed = compute_spatial_relations_3d_core(
            &ids, &pos, &ext, 1.5, 0.3, 2.5, 100, "hash",
        )
        .unwrap();
        assert!(!brute.is_empty());
        assert_eq!(hashed, brute);
    }
}
