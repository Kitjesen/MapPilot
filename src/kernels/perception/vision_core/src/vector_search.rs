//! High-throughput cosine top-K vector search and spatial filtering kernels.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyUntypedBuffer, ReadOnlyCell};
#[cfg(feature = "extension-module")]
use pyo3::intern;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::PyDict;

#[cfg(feature = "extension-module")]
use crate::py_array::{read_f32_vec, read_f64_vec};

/// Unrolled 8-way dot product for auto-vectorized SIMD f32 accumulation.
#[inline]
pub fn dot_f32(a: &[f32], b: &[f32]) -> f32 {
    let n = a.len().min(b.len());
    let mut s0 = 0.0_f32;
    let mut s1 = 0.0_f32;
    let mut s2 = 0.0_f32;
    let mut s3 = 0.0_f32;
    let mut s4 = 0.0_f32;
    let mut s5 = 0.0_f32;
    let mut s6 = 0.0_f32;
    let mut s7 = 0.0_f32;
    let mut ca = a[..n].chunks_exact(8);
    let mut cb = b[..n].chunks_exact(8);
    for (xa, xb) in ca.by_ref().zip(cb.by_ref()) {
        s0 += xa[0] * xb[0];
        s1 += xa[1] * xb[1];
        s2 += xa[2] * xb[2];
        s3 += xa[3] * xb[3];
        s4 += xa[4] * xb[4];
        s5 += xa[5] * xb[5];
        s6 += xa[6] * xb[6];
        s7 += xa[7] * xb[7];
    }
    let mut rem = ((s0 + s4) + (s1 + s5)) + ((s2 + s6) + (s3 + s7));
    for (&va, &vb) in ca.remainder().iter().zip(cb.remainder().iter()) {
        rem += va * vb;
    }
    rem
}

#[cfg(feature = "extension-module")]
#[inline]
fn dot_f32_cells(a: &[ReadOnlyCell<f32>], b: &[f32]) -> f32 {
    let n = a.len().min(b.len());
    let mut s0 = 0.0_f32;
    let mut s1 = 0.0_f32;
    let mut s2 = 0.0_f32;
    let mut s3 = 0.0_f32;
    let mut s4 = 0.0_f32;
    let mut s5 = 0.0_f32;
    let mut s6 = 0.0_f32;
    let mut s7 = 0.0_f32;
    let mut ca = a[..n].chunks_exact(8);
    let mut cb = b[..n].chunks_exact(8);
    for (xa, xb) in ca.by_ref().zip(cb.by_ref()) {
        s0 += xa[0].get() * xb[0];
        s1 += xa[1].get() * xb[1];
        s2 += xa[2].get() * xb[2];
        s3 += xa[3].get() * xb[3];
        s4 += xa[4].get() * xb[4];
        s5 += xa[5].get() * xb[5];
        s6 += xa[6].get() * xb[6];
        s7 += xa[7].get() * xb[7];
    }
    let mut rem = ((s0 + s4) + (s1 + s5)) + ((s2 + s6) + (s3 + s7));
    for (va, &vb) in ca.remainder().iter().zip(cb.remainder().iter()) {
        rem += va.get() * vb;
    }
    rem
}

#[inline]
fn l2_norm_f32(a: &[f32]) -> f32 {
    dot_f32(a, a).sqrt()
}

#[cfg(feature = "extension-module")]
#[inline]
fn l2_norm_f32_cells(a: &[ReadOnlyCell<f32>]) -> f32 {
    let n = a.len();
    let mut s = 0.0_f32;
    for i in 0..n {
        let v = a[i].get();
        s += v * v;
    }
    s.sqrt()
}

/// Min-heap entry keeping the smallest score on top so we pop weakest candidates in O(log K).
#[derive(Clone, Copy)]
struct TopHit {
    score: f32,
    idx: usize,
}

impl PartialEq for TopHit {
    fn eq(&self, other: &Self) -> bool {
        self.score == other.score && self.idx == other.idx
    }
}

impl Eq for TopHit {}

impl Ord for TopHit {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse order: smallest score (and largest index on tie) sits at heap root.
        other
            .score
            .total_cmp(&self.score)
            .then_with(|| self.idx.cmp(&other.idx))
    }
}

impl PartialOrd for TopHit {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

struct TopKCollector {
    k: usize,
    heap: BinaryHeap<TopHit>,
}

impl TopKCollector {
    fn new(k: usize) -> Self {
        Self {
            k,
            heap: BinaryHeap::with_capacity(k + 1),
        }
    }

    #[inline]
    fn push(&mut self, idx: usize, score: f32) {
        if self.k == 0 || !score.is_finite() {
            return;
        }
        let item = TopHit { score, idx };
        if self.heap.len() < self.k {
            self.heap.push(item);
        } else if let Some(&worst) = self.heap.peek() {
            if score > worst.score || (score == worst.score && idx < worst.idx) {
                self.heap.pop();
                self.heap.push(item);
            }
        }
    }

    fn finish(self) -> Vec<(usize, f64)> {
        let mut items: Vec<TopHit> = self.heap.into_vec();
        items.sort_by(|a, b| {
            b.score
                .total_cmp(&a.score)
                .then_with(|| a.idx.cmp(&b.idx))
        });
        items
            .into_iter()
            .map(|h| (h.idx, h.score as f64))
            .collect()
    }
}

/// Top-K cosine similarity over a flat `(n_rows, dim)` matrix with optional spatial radius filter.
#[allow(clippy::too_many_arguments)]
pub fn cosine_top_k_core(
    matrix: &[f32],
    n_rows: usize,
    dim: usize,
    query: &[f32],
    k: usize,
    min_score: f32,
    normalize: bool,
    positions_xy: Option<&[f64]>,
    center_xy: Option<[f64; 2]>,
    max_radius: Option<f64>,
) -> Vec<(usize, f64)> {
    if n_rows == 0 || dim == 0 || k == 0 || query.len() < dim || matrix.len() < n_rows * dim {
        return Vec::new();
    }

    let q_slice = &query[..dim];
    let q_norm = if normalize {
        let nrm = l2_norm_f32(q_slice);
        if nrm <= 1e-8 {
            return Vec::new();
        }
        nrm
    } else {
        1.0
    };

    let spatial_r2 = match (positions_xy, center_xy, max_radius) {
        (Some(pos), Some(_), Some(r)) if pos.len() >= n_rows * 2 && r.is_finite() && r >= 0.0 => {
            Some(r * r)
        }
        _ => None,
    };
    let center = center_xy.unwrap_or([0.0, 0.0]);

    let mut collector = TopKCollector::new(k);
    for i in 0..n_rows {
        if let Some(r2) = spatial_r2 {
            let pos = positions_xy.unwrap();
            let dx = pos[i * 2] - center[0];
            let dy = pos[i * 2 + 1] - center[1];
            if dx * dx + dy * dy > r2 {
                continue;
            }
        }
        let row = &matrix[i * dim..(i + 1) * dim];
        let mut score = dot_f32(row, q_slice);
        if normalize {
            let r_norm = l2_norm_f32(row);
            if r_norm <= 1e-8 {
                continue;
            }
            score /= r_norm * q_norm;
        }
        if score.is_finite() && score > min_score {
            collector.push(i, score);
        }
    }
    collector.finish()
}

#[cfg(feature = "extension-module")]
fn read_query_f32(py: Python<'_>, query: &Bound<'_, PyAny>) -> PyResult<Vec<f32>> {
    #[allow(deprecated)]
    if let Ok(untyped) = PyUntypedBuffer::get(query) {
        if ElementType::from_format(untyped.format()) == (ElementType::Float { bytes: 4 }) {
            if let Ok(buf) = untyped.into_typed::<f32>() {
                if let Some(s) = buf.as_slice(py) {
                    return Ok(s.iter().map(ReadOnlyCell::get).collect());
                }
            }
        }
    }
    read_f32_vec(query)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (embeddings, query, k=5, min_score=0.1, normalize=false, positions_xy=None, center_xy=None, max_radius=None))]
#[allow(clippy::too_many_arguments)]
pub fn cosine_top_k(
    py: Python<'_>,
    embeddings: &Bound<'_, PyAny>,
    query: &Bound<'_, PyAny>,
    k: usize,
    min_score: f32,
    normalize: bool,
    positions_xy: Option<&Bound<'_, PyAny>>,
    center_xy: Option<[f64; 2]>,
    max_radius: Option<f64>,
) -> PyResult<Vec<(usize, f64)>> {
    if k == 0 {
        return Ok(Vec::new());
    }
    let q_vec = read_query_f32(py, query)?;
    let dim = q_vec.len();
    if dim == 0 {
        return Ok(Vec::new());
    }

    let q_norm = if normalize {
        let nrm = l2_norm_f32(&q_vec);
        if nrm <= 1e-8 {
            return Ok(Vec::new());
        }
        nrm
    } else {
        1.0
    };

    let pos_vec: Option<Vec<f64>> = match positions_xy {
        Some(obj) if !obj.is_none() => Some(read_f64_vec(obj)?),
        _ => None,
    };
    let spatial_r2 = match (&pos_vec, center_xy, max_radius) {
        (Some(_), Some(_), Some(r)) if r.is_finite() && r >= 0.0 => Some(r * r),
        _ => None,
    };
    let center = center_xy.unwrap_or([0.0, 0.0]);

    // Fast path: contiguous 2D float32 NumPy matrix.
    #[allow(deprecated)]
    if let Ok(untyped) = PyUntypedBuffer::get(embeddings) {
        if untyped.dimensions() == 2
            && ElementType::from_format(untyped.format()) == (ElementType::Float { bytes: 4 })
        {
            let shape = untyped.shape();
            let (n_rows, cols) = (shape[0], shape[1]);
            if cols != dim {
                return Ok(Vec::new());
            }
            if let Ok(buf) = untyped.into_typed::<f32>() {
                if let Some(slice) = buf.as_slice(py) {
                    if slice.len() >= n_rows * dim {
                        let mut collector = TopKCollector::new(k);
                        if !normalize && spatial_r2.is_none() {
                            for (i, row) in slice[..n_rows * dim].chunks_exact(dim).enumerate() {
                                let score = dot_f32_cells(row, &q_vec);
                                if score > min_score && score.is_finite() {
                                    collector.push(i, score);
                                }
                            }
                            return Ok(collector.finish());
                        }
                        for i in 0..n_rows {
                            if let (Some(r2), Some(pos)) = (spatial_r2, pos_vec.as_ref()) {
                                if pos.len() < (i + 1) * 2 {
                                    break;
                                }
                                let dx = pos[i * 2] - center[0];
                                let dy = pos[i * 2 + 1] - center[1];
                                if dx * dx + dy * dy > r2 {
                                    continue;
                                }
                            }
                            let row = &slice[i * dim..(i + 1) * dim];
                            let mut score = dot_f32_cells(row, &q_vec);
                            if normalize {
                                let rn = l2_norm_f32_cells(row);
                                if rn <= 1e-8 {
                                    continue;
                                }
                                score /= rn * q_norm;
                            }
                            if score.is_finite() && score > min_score {
                                collector.push(i, score);
                            }
                        }
                        return Ok(collector.finish());
                    }
                }
            }
        }
    }

    // Sequence / deque of 1D arrays path: zero np.stack copy.
    let mut collector = TopKCollector::new(k);
    for (idx, item_res) in embeddings.try_iter()?.enumerate() {
        let item = item_res?;
        if let (Some(r2), Some(pos)) = (spatial_r2, pos_vec.as_ref()) {
            if pos.len() < (idx + 1) * 2 {
                break;
            }
            let dx = pos[idx * 2] - center[0];
            let dy = pos[idx * 2 + 1] - center[1];
            if dx * dx + dy * dy > r2 {
                continue;
            }
        }
        let mut score_opt: Option<f32> = None;
        #[allow(deprecated)]
        if let Ok(untyped) = PyUntypedBuffer::get(&item) {
            if untyped.item_count() == dim
                && ElementType::from_format(untyped.format()) == (ElementType::Float { bytes: 4 })
            {
                if let Ok(buf) = untyped.into_typed::<f32>() {
                    if let Some(s) = buf.as_slice(py) {
                        let mut sc = dot_f32_cells(s, &q_vec);
                        if normalize {
                            let rn = l2_norm_f32_cells(s);
                            sc = if rn > 1e-8 { sc / (rn * q_norm) } else { f32::NAN };
                        }
                        score_opt = Some(sc);
                    }
                }
            }
        }
        let score = match score_opt {
            Some(v) => v,
            None => {
                let row = read_f32_vec(&item)?;
                if row.len() != dim {
                    continue;
                }
                let mut sc = dot_f32(&row, &q_vec);
                if normalize {
                    let rn = l2_norm_f32(&row);
                    if rn <= 1e-8 {
                        continue;
                    }
                    sc /= rn * q_norm;
                }
                sc
            }
        };
        if score.is_finite() && score > min_score {
            collector.push(idx, score);
        }
    }
    Ok(collector.finish())
}

#[cfg(feature = "extension-module")]
#[inline]
fn meta_matches_encoder(
    meta: &Bound<'_, PyAny>,
    enc_key: &Bound<'_, PyAny>,
    dim_key: &Bound<'_, PyAny>,
    active_encoder: &str,
    active_dim: Option<i64>,
) -> bool {
    let Ok(dict) = meta.cast::<PyDict>() else {
        return false;
    };
    let Ok(Some(enc_obj)) = dict.get_item(enc_key) else {
        return false;
    };
    if enc_obj.is_none() {
        return false;
    }
    if let Ok(s) = enc_obj.extract::<&str>() {
        if s != active_encoder {
            return false;
        }
    } else if enc_obj
        .str()
        .map(|s| s.to_string_lossy() != active_encoder)
        .unwrap_or(true)
    {
        return false;
    }
    if let Some(exp_dim) = active_dim {
        if let Ok(Some(dim_obj)) = dict.get_item(dim_key) {
            if !dim_obj.is_none() {
                let parsed = if let Ok(v) = dim_obj.extract::<i64>() {
                    Some(v)
                } else if let Ok(s) = dim_obj.extract::<&str>() {
                    s.trim().parse::<i64>().ok()
                } else {
                    None
                };
                if parsed != Some(exp_dim) {
                    return false;
                }
            }
        }
    }
    true
}

/// Fused zero-copy VectorMemoryModule query over `(deque_embeddings, deque_metas)`.
#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (embeddings, metas, query, encoder_type, embedding_dim=None, k=5, min_score=0.1))]
#[allow(clippy::too_many_arguments)]
pub fn vector_query_top_k(
    py: Python<'_>,
    embeddings: &Bound<'_, PyAny>,
    metas: &Bound<'_, PyAny>,
    query: &Bound<'_, PyAny>,
    encoder_type: &str,
    embedding_dim: Option<i64>,
    k: usize,
    min_score: f32,
) -> PyResult<Vec<(usize, f64)>> {
    if k == 0 {
        return Ok(Vec::new());
    }
    let q_vec = read_query_f32(py, query)?;
    let dim = q_vec.len();
    if dim == 0 {
        return Ok(Vec::new());
    }

    let enc_key = intern!(py, "encoder_type").as_any();
    let dim_key = intern!(py, "embedding_dim").as_any();
    let mut collector = TopKCollector::new(k);

    let mut emb_iter = embeddings.try_iter()?;
    let mut meta_iter = metas.try_iter()?;
    let mut idx = 0usize;

    while let (Some(emb_res), Some(meta_res)) = (emb_iter.next(), meta_iter.next()) {
        let emb_obj = emb_res?;
        let meta_obj = meta_res?;
        let cur_idx = idx;
        idx += 1;

        if !meta_matches_encoder(&meta_obj, enc_key, dim_key, encoder_type, embedding_dim) {
            continue;
        }

        let mut score_opt: Option<f32> = None;
        #[allow(deprecated)]
        if let Ok(untyped) = PyUntypedBuffer::get(&emb_obj) {
            if untyped.item_count() == dim
                && ElementType::from_format(untyped.format()) == (ElementType::Float { bytes: 4 })
            {
                if let Ok(buf) = untyped.into_typed::<f32>() {
                    if let Some(s) = buf.as_slice(py) {
                        score_opt = Some(dot_f32_cells(s, &q_vec));
                    }
                }
            }
        }
        let score = match score_opt {
            Some(v) => v,
            None => {
                let row = read_f32_vec(&emb_obj)?;
                if row.len() != dim {
                    continue;
                }
                dot_f32(&row, &q_vec)
            }
        };
        if score.is_finite() && score > min_score {
            collector.push(cur_idx, score);
        }
    }

    Ok(collector.finish())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cosine_top_k_ranks_and_filters_spatially() {
        let mat = [
            1.0_f32, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.8, 0.6, 0.0, 0.0,
            0.9, 0.43589, 0.0, 0.0,
        ];
        let q = [1.0_f32, 0.0, 0.0, 0.0];
        let pos = [
            10.0, 0.0, // outside radius 5
            0.0, 0.0,  // low score
            1.0, 1.0,  // inside radius, score 0.8
            2.0, 0.0,  // inside radius, score 0.9
        ];

        let all = cosine_top_k_core(&mat, 4, 4, &q, 2, 0.1, false, None, None, None);
        assert_eq!(all.len(), 2);
        assert_eq!(all[0].0, 0);
        assert_eq!(all[1].0, 3);

        let local = cosine_top_k_core(
            &mat,
            4,
            4,
            &q,
            2,
            0.1,
            false,
            Some(&pos),
            Some([0.0, 0.0]),
            Some(5.0),
        );
        assert_eq!(local.len(), 2);
        assert_eq!(local[0].0, 3);
        assert_eq!(local[1].0, 2);
    }
}
