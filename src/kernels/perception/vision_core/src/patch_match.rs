//! Local visual patch mutual-nearest-neighbor matching and occlusion-aware NBV viewpoint scoring.

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

use crate::online_grid::{CELL_FREE, CELL_OCCUPIED};
#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, read_f32_vec, read_f64_vec, read_u8_vec};
use crate::vector_search::dot_f32;

fn normalize_valid_rows(src: &[f32], n_rows: usize, dim: usize) -> (Vec<f32>, usize) {
    if n_rows == 0 || dim == 0 || src.len() < n_rows * dim {
        return (Vec::new(), 0);
    }
    let mut compact = Vec::with_capacity(n_rows * dim);
    let mut valid_count = 0usize;
    for i in 0..n_rows {
        let row = &src[i * dim..(i + 1) * dim];
        let sq = dot_f32(row, row);
        if !sq.is_finite() || sq <= 1e-12 {
            continue;
        }
        let inv = 1.0_f32 / sq.sqrt();
        let start = compact.len();
        let mut all_ok = true;
        for &v in row {
            let scaled = v * inv;
            if !scaled.is_finite() {
                all_ok = false;
                break;
            }
            compact.push(scaled);
        }
        if all_ok {
            valid_count += 1;
        } else {
            compact.truncate(start);
        }
    }
    (compact, valid_count)
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn dot2x4_f32(
    a0: &[f32],
    a1: &[f32],
    b0: &[f32],
    b1: &[f32],
    b2: &[f32],
    b3: &[f32],
    dim: usize,
) -> [[f32; 4]; 2] {
    if a0.len() < dim
        || a1.len() < dim
        || b0.len() < dim
        || b1.len() < dim
        || b2.len() < dim
        || b3.len() < dim
    {
        return [[0.0_f32; 4]; 2];
    }
    let n4 = (dim / 4) * 4;
    let (a0s, a1s) = (&a0[..n4], &a1[..n4]);
    let (b0s, b1s, b2s, b3s) = (&b0[..n4], &b1[..n4], &b2[..n4], &b3[..n4]);

    let mut c00 = [0.0_f32; 4];
    let mut c01 = [0.0_f32; 4];
    let mut c02 = [0.0_f32; 4];
    let mut c03 = [0.0_f32; 4];
    let mut c10 = [0.0_f32; 4];
    let mut c11 = [0.0_f32; 4];
    let mut c12 = [0.0_f32; 4];
    let mut c13 = [0.0_f32; 4];

    for chunk in 0..(n4 / 4) {
        let k = chunk * 4;
        for lane in 0..4 {
            let idx = k + lane;
            let u0 = a0s[idx];
            let u1 = a1s[idx];
            let v0 = b0s[idx];
            let v1 = b1s[idx];
            let v2 = b2s[idx];
            let v3 = b3s[idx];
            c00[lane] += u0 * v0;
            c01[lane] += u0 * v1;
            c02[lane] += u0 * v2;
            c03[lane] += u0 * v3;
            c10[lane] += u1 * v0;
            c11[lane] += u1 * v1;
            c12[lane] += u1 * v2;
            c13[lane] += u1 * v3;
        }
    }

    let mut r0 = [
        (c00[0] + c00[1]) + (c00[2] + c00[3]),
        (c01[0] + c01[1]) + (c01[2] + c01[3]),
        (c02[0] + c02[1]) + (c02[2] + c02[3]),
        (c03[0] + c03[1]) + (c03[2] + c03[3]),
    ];
    let mut r1 = [
        (c10[0] + c10[1]) + (c10[2] + c10[3]),
        (c11[0] + c11[1]) + (c11[2] + c11[3]),
        (c12[0] + c12[1]) + (c12[2] + c12[3]),
        (c13[0] + c13[1]) + (c13[2] + c13[3]),
    ];

    for k in n4..dim {
        let u0 = a0[k];
        let u1 = a1[k];
        let v0 = b0[k];
        let v1 = b1[k];
        let v2 = b2[k];
        let v3 = b3[k];
        r0[0] += u0 * v0;
        r0[1] += u0 * v1;
        r0[2] += u0 * v2;
        r0[3] += u0 * v3;
        r1[0] += u1 * v0;
        r1[1] += u1 * v1;
        r1[2] += u1 * v2;
        r1[3] += u1 * v3;
    }
    [r0, r1]
}

#[inline]
fn dot1x4_f32(
    a0: &[f32],
    b0: &[f32],
    b1: &[f32],
    b2: &[f32],
    b3: &[f32],
    dim: usize,
) -> [f32; 4] {
    if a0.len() < dim || b0.len() < dim || b1.len() < dim || b2.len() < dim || b3.len() < dim {
        return [0.0_f32; 4];
    }
    let n4 = (dim / 4) * 4;
    let a0s = &a0[..n4];
    let (b0s, b1s, b2s, b3s) = (&b0[..n4], &b1[..n4], &b2[..n4], &b3[..n4]);

    let mut c0 = [0.0_f32; 4];
    let mut c1 = [0.0_f32; 4];
    let mut c2 = [0.0_f32; 4];
    let mut c3 = [0.0_f32; 4];
    for chunk in 0..(n4 / 4) {
        let k = chunk * 4;
        for lane in 0..4 {
            let idx = k + lane;
            let u0 = a0s[idx];
            c0[lane] += u0 * b0s[idx];
            c1[lane] += u0 * b1s[idx];
            c2[lane] += u0 * b2s[idx];
            c3[lane] += u0 * b3s[idx];
        }
    }
    let mut r = [
        (c0[0] + c0[1]) + (c0[2] + c0[3]),
        (c1[0] + c1[1]) + (c1[2] + c1[3]),
        (c2[0] + c2[1]) + (c2[2] + c2[3]),
        (c3[0] + c3[1]) + (c3[2] + c3[3]),
    ];
    for k in n4..dim {
        let u0 = a0[k];
        r[0] += u0 * b0[k];
        r[1] += u0 * b1[k];
        r[2] += u0 * b2[k];
        r[3] += u0 * b3[k];
    }
    r
}

#[allow(clippy::too_many_arguments)]
fn patch_mnn_pre_norm(
    na_buf: &[f32],
    m_a: usize,
    n_a_orig: usize,
    nb_buf: &[f32],
    m_b: usize,
    n_b_orig: usize,
    dim: usize,
    min_sim: f32,
) -> (f64, f64, usize) {
    if m_a == 0 || m_b == 0 || dim == 0 || n_a_orig == 0 || n_b_orig == 0 {
        return (0.0, 0.0, 0);
    }

    let mut best_b = vec![(usize::MAX, f32::NEG_INFINITY); m_a];
    let mut best_a = vec![(usize::MAX, f32::NEG_INFINITY); m_b];

    // Keep each 16-row B strip resident in L1 cache across all A row pairs.
    const B_STRIP: usize = 16;
    for jb_base in (0..m_b).step_by(B_STRIP) {
        let jb_end = (jb_base + B_STRIP).min(m_b);
        let jb_quad_end = jb_base + ((jb_end - jb_base) / 4) * 4;

        let mut i = 0usize;
        while i + 1 < m_a {
            let a0 = &na_buf[i * dim..(i + 1) * dim];
            let a1 = &na_buf[(i + 1) * dim..(i + 2) * dim];

            let mut j = jb_base;
            while j < jb_quad_end {
                let b0 = &nb_buf[j * dim..(j + 1) * dim];
                let b1 = &nb_buf[(j + 1) * dim..(j + 2) * dim];
                let b2 = &nb_buf[(j + 2) * dim..(j + 3) * dim];
                let b3 = &nb_buf[(j + 3) * dim..(j + 4) * dim];
                let [r0, r1] = dot2x4_f32(a0, a1, b0, b1, b2, b3, dim);
                for off in 0..4 {
                    let s0 = r0[off].clamp(-1.0, 1.0);
                    let jj = j + off;
                    if s0 > best_b[i].1 {
                        best_b[i] = (jj, s0);
                    }
                    if s0 > best_a[jj].1 {
                        best_a[jj] = (i, s0);
                    }
                }
                for off in 0..4 {
                    let s1 = r1[off].clamp(-1.0, 1.0);
                    let jj = j + off;
                    if s1 > best_b[i + 1].1 {
                        best_b[i + 1] = (jj, s1);
                    }
                    if s1 > best_a[jj].1 {
                        best_a[jj] = (i + 1, s1);
                    }
                }
                j += 4;
            }
            for jj in jb_quad_end..jb_end {
                let rb = &nb_buf[jj * dim..(jj + 1) * dim];
                let s0 = dot_f32(a0, rb).clamp(-1.0, 1.0);
                if s0 > best_b[i].1 {
                    best_b[i] = (jj, s0);
                }
                if s0 > best_a[jj].1 {
                    best_a[jj] = (i, s0);
                }
                let s1 = dot_f32(a1, rb).clamp(-1.0, 1.0);
                if s1 > best_b[i + 1].1 {
                    best_b[i + 1] = (jj, s1);
                }
                if s1 > best_a[jj].1 {
                    best_a[jj] = (i + 1, s1);
                }
            }
            i += 2;
        }

        if i < m_a {
            let a0 = &na_buf[i * dim..(i + 1) * dim];
            let mut j = jb_base;
            while j < jb_quad_end {
                let b0 = &nb_buf[j * dim..(j + 1) * dim];
                let b1 = &nb_buf[(j + 1) * dim..(j + 2) * dim];
                let b2 = &nb_buf[(j + 2) * dim..(j + 3) * dim];
                let b3 = &nb_buf[(j + 3) * dim..(j + 4) * dim];
                let r0 = dot1x4_f32(a0, b0, b1, b2, b3, dim);
                for off in 0..4 {
                    let s0 = r0[off].clamp(-1.0, 1.0);
                    let jj = j + off;
                    if s0 > best_b[i].1 {
                        best_b[i] = (jj, s0);
                    }
                    if s0 > best_a[jj].1 {
                        best_a[jj] = (i, s0);
                    }
                }
                j += 4;
            }
            for jj in jb_quad_end..jb_end {
                let rb = &nb_buf[jj * dim..(jj + 1) * dim];
                let s0 = dot_f32(a0, rb).clamp(-1.0, 1.0);
                if s0 > best_b[i].1 {
                    best_b[i] = (jj, s0);
                }
                if s0 > best_a[jj].1 {
                    best_a[jj] = (i, s0);
                }
            }
        }
    }

    let mut mnn_count: usize = 0;
    let mut sim_sum: f64 = 0.0;
    let thr = if min_sim.is_finite() { min_sim } else { 0.0 };
    for (i, &(j, sim)) in best_b.iter().enumerate() {
        if j != usize::MAX && best_a[j].0 == i && sim >= thr {
            mnn_count += 1;
            sim_sum += f64::from(sim);
        }
    }

    let denom = n_a_orig.min(n_b_orig);
    let mnn_frac = (mnn_count as f64) / (denom as f64);
    let mean_mnn_sim = if mnn_count > 0 {
        sim_sum / (mnn_count as f64)
    } else {
        0.0
    };
    (mnn_frac, mean_mnn_sim, mnn_count)
}

/// Compute mutual-nearest-neighbor cosine statistics over two `(N, D)` local patch sets.
///
/// Returns `(mnn_frac, mean_mnn_sim, mnn_count)` where `mnn_frac = mnn_count / min(n_a, n_b)`.
pub fn patch_mnn_similarity_core(
    a: &[f32],
    n_a: usize,
    b: &[f32],
    n_b: usize,
    dim: usize,
    min_sim: f32,
) -> (f64, f64, usize) {
    if n_a == 0 || n_b == 0 || dim == 0 || a.len() < n_a * dim || b.len() < n_b * dim {
        return (0.0, 0.0, 0);
    }

    let (na_buf, m_a) = normalize_valid_rows(a, n_a, dim);
    if m_a == 0 {
        return (0.0, 0.0, 0);
    }
    let (nb_buf, m_b) = normalize_valid_rows(b, n_b, dim);
    patch_mnn_pre_norm(&na_buf, m_a, n_a, &nb_buf, m_b, n_b, dim, min_sim)
}

/// Evaluate mutual-nearest-neighbor similarity between one `(N_q, D)` query and a gallery batch.
pub fn patch_mnn_batch_core(
    query: &[f32],
    n_q: usize,
    gallery: &[(&[f32], usize)],
    dim: usize,
    min_sim: f32,
) -> Vec<(f64, f64, usize)> {
    if gallery.is_empty() {
        return Vec::new();
    }
    let (nq_buf, m_q) = normalize_valid_rows(query, n_q, dim);
    if m_q == 0 || dim == 0 {
        return vec![(0.0, 0.0, 0); gallery.len()];
    }

    let eval_one = |(g_buf, n_g): &(&[f32], usize)| -> (f64, f64, usize) {
        if *n_g == 0 || g_buf.len() < (*n_g) * dim {
            return (0.0, 0.0, 0);
        }
        let (nb_buf, m_b) = normalize_valid_rows(g_buf, *n_g, dim);
        patch_mnn_pre_norm(&nq_buf, m_q, n_q, &nb_buf, m_b, *n_g, dim, min_sim)
    };

    let n_threads = if gallery.len() >= 2 && n_q * dim >= 4096 {
        std::thread::available_parallelism()
            .map(|n| n.get().min(8))
            .unwrap_or(1)
            .min(gallery.len())
    } else {
        1
    };

    if n_threads <= 1 {
        return gallery.iter().map(eval_one).collect();
    }

    let mut out = vec![(0.0_f64, 0.0_f64, 0usize); gallery.len()];
    let chunk_size = gallery.len().div_ceil(n_threads);
    std::thread::scope(|scope| {
        for (chunk_g, chunk_out) in gallery.chunks(chunk_size).zip(out.chunks_mut(chunk_size)) {
            let nq_ref = &nq_buf;
            scope.spawn(move || {
                for (item, slot) in chunk_g.iter().zip(chunk_out.iter_mut()) {
                    let (g_buf, n_g) = *item;
                    if n_g == 0 || g_buf.len() < n_g * dim {
                        *slot = (0.0, 0.0, 0);
                        continue;
                    }
                    let (nb_buf, m_b) = normalize_valid_rows(g_buf, n_g, dim);
                    *slot = patch_mnn_pre_norm(nq_ref, m_q, n_q, &nb_buf, m_b, n_g, dim, min_sim);
                }
            });
        }
    });
    out
}

#[inline]
fn line_of_sight_clear(
    grid: &[u8],
    rows: usize,
    cols: usize,
    x0: isize,
    y0: isize,
    x1: isize,
    y1: isize,
) -> bool {
    let mut x = x0;
    let mut y = y0;
    let dx = (x1 - x0).abs();
    let dy = -(y1 - y0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;

    loop {
        if (x != x0 || y != y0) && (x != x1 || y != y1) {
            if x < 0 || x >= cols as isize || y < 0 || y >= rows as isize {
                return false;
            }
            if grid[(y as usize) * cols + (x as usize)] == CELL_OCCUPIED {
                return false;
            }
        }
        if x == x1 && y == y1 {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
    }
    true
}

pub type NbvViewTuple = (f64, f64, f64, f64, f64, f64, f64, f64);

/// Score collision-clear inspection viewpoints on concentric rings around `target_xy`.
///
/// Returns `(x, y, yaw_to_target, score, gain, occlusion_escape, mark_vis, travel_m)` sorted by `score` descending.
#[allow(clippy::too_many_arguments)]
pub fn score_nbv_ring_core(
    grid: &[u8],
    rows: usize,
    cols: usize,
    origin: f64,
    res: f64,
    target_xy: [f64; 2],
    robot_xy: [f64; 2],
    blocked_azimuths: &[f64],
    mark_normal_xy: Option<[f64; 2]>,
    radii: &[f64],
    n_angles: usize,
    dist_weight: f64,
) -> Vec<NbvViewTuple> {
    if rows == 0
        || cols == 0
        || grid.len() < rows * cols
        || res <= 0.0
        || n_angles == 0
        || radii.is_empty()
    {
        return Vec::new();
    }

    let unit_normal = mark_normal_xy.and_then(|[nx, ny]| {
        let norm = nx.hypot(ny);
        if norm.is_finite() && norm > 1e-9 {
            Some([nx / norm, ny / norm])
        } else {
            None
        }
    });

    let tix = (((target_xy[0] - origin) / res).floor() as isize).clamp(0, (cols as isize) - 1);
    let tiy = (((target_xy[1] - origin) / res).floor() as isize).clamp(0, (rows as isize) - 1);
    let dw = if dist_weight.is_finite() {
        dist_weight.max(0.0)
    } else {
        0.0
    };

    let mut out: Vec<NbvViewTuple> = Vec::with_capacity(radii.len() * n_angles);

    for &radius in radii {
        if !radius.is_finite() || radius <= 0.0 {
            continue;
        }
        for k in 0..n_angles {
            let angle = (std::f64::consts::TAU * (k as f64)) / (n_angles as f64);
            let ca = angle.cos();
            let sa = angle.sin();
            let cx = target_xy[0] + radius * ca;
            let cy = target_xy[1] + radius * sa;

            let cix = ((cx - origin) / res).floor() as isize;
            let ciy = ((cy - origin) / res).floor() as isize;
            if cix < 0 || cix >= cols as isize || ciy < 0 || ciy >= rows as isize {
                continue;
            }
            if grid[(ciy as usize) * cols + (cix as usize)] != CELL_FREE {
                continue;
            }

            let mut near_occupied = false;
            for dy in -1_isize..=1 {
                let ny = ciy + dy;
                if ny < 0 || ny >= rows as isize {
                    continue;
                }
                for dx in -1_isize..=1 {
                    let nx = cix + dx;
                    if nx < 0 || nx >= cols as isize {
                        continue;
                    }
                    if grid[(ny as usize) * cols + (nx as usize)] == CELL_OCCUPIED {
                        near_occupied = true;
                        break;
                    }
                }
                if near_occupied {
                    break;
                }
            }
            if near_occupied {
                continue;
            }

            if !line_of_sight_clear(grid, rows, cols, cix, ciy, tix, tiy) {
                continue;
            }

            let occlusion_escape = if blocked_azimuths.is_empty() {
                1.0
            } else {
                blocked_azimuths
                    .iter()
                    .copied()
                    .filter(|b| b.is_finite())
                    .map(|b| 0.5 * (1.0 - (angle - b).cos()))
                    .fold(1.0_f64, f64::min)
            };

            let mark_vis = match unit_normal {
                Some([unx, uny]) => (unx * ca + uny * sa).max(0.0),
                None => 1.0,
            };

            let gain = if unit_normal.is_some() {
                0.55 * occlusion_escape + 0.45 * mark_vis
            } else {
                occlusion_escape
            };
            let travel_m = (cx - robot_xy[0]).hypot(cy - robot_xy[1]);
            let score = gain / (1.0 + dw * travel_m);
            let yaw = (target_xy[1] - cy).atan2(target_xy[0] - cx);
            out.push((
                cx,
                cy,
                yaw,
                score,
                gain,
                occlusion_escape,
                mark_vis,
                travel_m,
            ));
        }
    }

    out.sort_by(|a, b| {
        b.3.total_cmp(&a.3)
            .then_with(|| b.4.total_cmp(&a.4))
            .then_with(|| a.7.total_cmp(&b.7))
    });
    out
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (patches_a, patches_b, min_sim=0.35))]
pub fn patch_mnn_similarity<'py>(
    patches_a: &Bound<'py, PyAny>,
    patches_b: &Bound<'py, PyAny>,
    min_sim: f32,
) -> PyResult<(f64, f64, usize)> {
    let py = patches_a.py();
    let arr_a = ensure_array(py, patches_a)?;
    let arr_b = ensure_array(py, patches_b)?;
    let shape_a: Vec<usize> = arr_a.getattr("shape")?.extract()?;
    let shape_b: Vec<usize> = arr_b.getattr("shape")?.extract()?;
    if shape_a.len() != 2 || shape_b.len() != 2 {
        return Err(PyValueError::new_err(
            "patches_a and patches_b must both be 2D arrays",
        ));
    }
    let (n_a, dim_a) = (shape_a[0], shape_a[1]);
    let (n_b, dim_b) = (shape_b[0], shape_b[1]);
    if n_a == 0 || n_b == 0 {
        return Ok((0.0, 0.0, 0));
    }
    if dim_a != dim_b {
        return Err(PyValueError::new_err(format!(
            "patch dimension mismatch: {dim_a} vs {dim_b}"
        )));
    }
    let vec_a = read_f32_vec(&arr_a)?;
    let vec_b = read_f32_vec(&arr_b)?;
    Ok(py.detach(|| patch_mnn_similarity_core(&vec_a, n_a, &vec_b, n_b, dim_a, min_sim)))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (query, gallery, min_sim=0.35))]
pub fn patch_mnn_batch<'py>(
    py: Python<'py>,
    query: &Bound<'py, PyAny>,
    gallery: Vec<Bound<'py, PyAny>>,
    min_sim: f32,
) -> PyResult<Vec<(f64, f64, usize)>> {
    let arr_q = ensure_array(py, query)?;
    let shape_q: Vec<usize> = arr_q.getattr("shape")?.extract()?;
    if shape_q.len() != 2 {
        return Err(PyValueError::new_err("query must be a 2D array"));
    }
    let (n_q, dim_q) = (shape_q[0], shape_q[1]);
    let q_vec = if n_q > 0 && dim_q > 0 {
        read_f32_vec(&arr_q)?
    } else {
        Vec::new()
    };

    let mut g_vecs: Vec<(Vec<f32>, usize)> = Vec::with_capacity(gallery.len());
    for item in &gallery {
        let arr_g = ensure_array(py, item)?;
        let shape_g: Vec<usize> = arr_g.getattr("shape")?.extract()?;
        if shape_g.len() != 2 {
            return Err(PyValueError::new_err("each gallery entry must be a 2D array"));
        }
        let (n_g, dim_g) = (shape_g[0], shape_g[1]);
        if dim_g != dim_q {
            return Err(PyValueError::new_err(format!(
                "patch dimension mismatch: {dim_q} vs {dim_g}"
            )));
        }
        if n_g == 0 || dim_g == 0 {
            g_vecs.push((Vec::new(), 0));
        } else {
            g_vecs.push((read_f32_vec(&arr_g)?, n_g));
        }
    }

    if n_q == 0 || dim_q == 0 || g_vecs.is_empty() {
        return Ok(vec![(0.0, 0.0, 0); g_vecs.len()]);
    }

    Ok(py.detach(|| {
        let refs: Vec<(&[f32], usize)> = g_vecs.iter().map(|(v, n)| (v.as_slice(), *n)).collect();
        patch_mnn_batch_core(&q_vec, n_q, &refs, dim_q, min_sim)
    }))
}

#[cfg(feature = "extension-module")]
#[allow(clippy::too_many_arguments)]
#[pyfunction]
#[pyo3(signature = (grid, origin, res, target_xy, robot_xy, blocked_azimuths, mark_normal_xy, radii, n_angles=16, dist_weight=0.25))]
pub fn score_nbv_ring<'py>(
    grid: &Bound<'py, PyAny>,
    origin: f64,
    res: f64,
    target_xy: [f64; 2],
    robot_xy: [f64; 2],
    blocked_azimuths: Vec<f64>,
    mark_normal_xy: Option<[f64; 2]>,
    radii: Vec<f64>,
    n_angles: usize,
    dist_weight: f64,
) -> PyResult<Vec<NbvViewTuple>> {
    let py = grid.py();
    let arr = ensure_array(py, grid)?;
    let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
    if shape.len() != 2 {
        return Err(PyValueError::new_err("grid must be a 2D uint8 array"));
    }
    let (rows, cols) = (shape[0], shape[1]);
    let grid_vec = read_u8_vec(&arr)?;
    Ok(py.detach(|| {
        score_nbv_ring_core(
            &grid_vec,
            rows,
            cols,
            origin,
            res,
            target_xy,
            robot_xy,
            &blocked_azimuths,
            mark_normal_xy,
            &radii,
            n_angles,
            dist_weight,
        )
    }))
}

#[inline]
fn round5(val: f64) -> f64 {
    (val * 100_000.0).round_ties_even() / 100_000.0
}

#[inline]
fn push_unique_reason(reasons: &mut Vec<u8>, code: u8) {
    if !reasons.contains(&code) {
        reasons.push(code);
    }
}

/// Score exploration frontiers against memory hints (`0=clear, 1=blocked, 2=partial, 3=stale, 4=unknown, 5=other`).
/// Reason codes: `0=refuted_clear_site`, `1=relocation_near_support`, `2=relocation_halo`,
/// `3=blocked_view_direction`, `4=occlusion_escape_frontier`, `5=uncertain_blocked_site`,
/// `6=uncertain_partial_site`, `7=uncertain_stale_site`, `8=uncertain_unknown_site`,
/// `9=anchor_proximity`, `10=checked_absent_support`, `11=room_semantic_prior`, `12=low_prior_room`.
#[allow(clippy::too_many_arguments)]
pub fn score_frontiers_memory_core(
    frontiers_xy_score: &[f64],
    hints_xy: &[f64],
    hint_states: &[u8],
    blocked_az_flat: &[f64],
    blocked_offsets: &[usize],
    support_xy: &[f64],
    clear_suppress_r: f64,
    relocation_r: f64,
    relocation_bonus: f64,
    stale_bonus: f64,
    anchor_xy: &[f64],
    absent_support_xy: &[f64],
    room_priors: &[f64],
    anchor_r: f64,
    anchor_bonus: f64,
    absent_suppress_r: f64,
    absent_penalty: f64,
) -> Vec<(f64, f64, Vec<u8>)> {
    let n_f = frontiers_xy_score.len() / 3;
    let n_h = hint_states.len().min(hints_xy.len() / 2);
    let n_s = support_xy.len() / 2;
    let n_a = anchor_xy.len() / 2;
    let n_e = absent_support_xy.len() / 2;
    let has_anchors =
        n_a > 0 && anchor_r.is_finite() && anchor_r > 1e-6 && anchor_bonus.is_finite() && anchor_bonus > 0.0;
    let has_absent = n_e > 0
        && absent_suppress_r.is_finite()
        && absent_suppress_r > 1e-6
        && absent_penalty.is_finite()
        && absent_penalty > 0.0;
    let span = (relocation_r - clear_suppress_r).max(1e-6);
    let max_u = relocation_r + 1.5;
    let max_u_den = max_u.max(1e-6);
    let ar_den = anchor_r.max(1e-6);

    let mut out = Vec::with_capacity(n_f);
    for fi in 0..n_f {
        let fx = frontiers_xy_score[fi * 3];
        let fy = frontiers_xy_score[fi * 3 + 1];
        let base = frontiers_xy_score[fi * 3 + 2];

        let near_support = (0..n_s)
            .any(|si| (fx - support_xy[si * 2]).hypot(fy - support_xy[si * 2 + 1]) <= 1.5);

        let mut suppress_pen = 0.0_f64;
        let mut reloc_boost = 0.0_f64;
        let mut stale_boost = 0.0_f64;
        let mut anchor_boost = 0.0_f64;
        let mut reasons: Vec<u8> = Vec::with_capacity(6);

        for hi in 0..n_h {
            let hx = hints_xy[hi * 2];
            let hy = hints_xy[hi * 2 + 1];
            let dist = (fx - hx).hypot(fy - hy);
            let st = hint_states[hi];
            if st == 0 {
                if dist <= clear_suppress_r {
                    suppress_pen = suppress_pen.max(0.45);
                    push_unique_reason(&mut reasons, 0);
                } else if dist <= relocation_r {
                    let decay = (1.0 - (dist - clear_suppress_r) / span).max(0.0);
                    let cand_boost = if n_s > 0 {
                        if near_support {
                            push_unique_reason(&mut reasons, 1);
                            relocation_bonus * (0.45 + 0.55 * decay) * 1.35
                        } else {
                            push_unique_reason(&mut reasons, 2);
                            relocation_bonus * decay * 0.45
                        }
                    } else {
                        push_unique_reason(&mut reasons, 2);
                        relocation_bonus * decay
                    };
                    reloc_boost = reloc_boost.max(cand_boost);
                }
            } else if (1..=4).contains(&st) && dist <= max_u {
                let decay = (1.0 - dist / max_u_den).max(0.25);
                let b_start = blocked_offsets.get(hi).copied().unwrap_or(0);
                let b_end = blocked_offsets
                    .get(hi + 1)
                    .copied()
                    .unwrap_or(b_start)
                    .min(blocked_az_flat.len());
                let blocked_az = if (st == 1 || st == 2) && b_end > b_start {
                    &blocked_az_flat[b_start..b_end]
                } else {
                    &[]
                };
                if !blocked_az.is_empty() && dist > 1e-4 {
                    let f_az = (fy - hy).atan2(fx - hx);
                    let occ_esc = blocked_az
                        .iter()
                        .map(|&b| 0.5 * (1.0 - (f_az - b).cos()))
                        .fold(f64::INFINITY, f64::min);
                    if occ_esc < 0.15 {
                        suppress_pen = suppress_pen.max(0.25);
                        push_unique_reason(&mut reasons, 3);
                    } else if occ_esc >= 0.45 {
                        stale_boost =
                            stale_boost.max(stale_bonus * decay * (0.65 + 0.70 * occ_esc));
                        push_unique_reason(&mut reasons, 4);
                    } else {
                        stale_boost = stale_boost.max(stale_bonus * decay * 0.50);
                        push_unique_reason(&mut reasons, 4 + st);
                    }
                } else {
                    stale_boost = stale_boost.max(stale_bonus * decay);
                    push_unique_reason(&mut reasons, 4 + st);
                }
            }
        }

        if has_anchors {
            for ai in 0..n_a {
                let dist = (fx - anchor_xy[ai * 2]).hypot(fy - anchor_xy[ai * 2 + 1]);
                if dist <= anchor_r {
                    let decay = (1.0 - dist / ar_den).max(0.0);
                    anchor_boost = anchor_boost.max(anchor_bonus * (0.40 + 0.60 * decay));
                    push_unique_reason(&mut reasons, 9);
                }
            }
        }
        if has_absent {
            for ei in 0..n_e {
                let dist =
                    (fx - absent_support_xy[ei * 2]).hypot(fy - absent_support_xy[ei * 2 + 1]);
                if dist <= absent_suppress_r {
                    suppress_pen = suppress_pen.max(absent_penalty);
                    push_unique_reason(&mut reasons, 10);
                }
            }
        }
        let room_prior = room_priors
            .get(fi)
            .copied()
            .filter(|v| v.is_finite())
            .map(|v| v.clamp(-0.25, 0.35))
            .unwrap_or(0.0);
        if room_prior > 1e-6 {
            push_unique_reason(&mut reasons, 11);
        } else if room_prior < -1e-6 {
            push_unique_reason(&mut reasons, 12);
        }

        let base_delta = if suppress_pen > 0.0 {
            -suppress_pen + stale_boost + anchor_boost
        } else {
            reloc_boost + stale_boost + anchor_boost
        };
        let delta = base_delta + room_prior;
        out.push((round5(base + delta), round5(delta), reasons));
    }
    out
}

#[cfg(feature = "extension-module")]
#[allow(clippy::too_many_arguments)]
#[pyfunction]
#[pyo3(signature = (frontiers_xy_score, hints_xy, hint_states, blocked_az_flat, blocked_offsets, support_xy, clear_suppress_r=1.0, relocation_r=3.5, relocation_bonus=0.35, stale_bonus=0.25, anchor_xy=None, absent_support_xy=None, room_priors=None, anchor_r=3.0, anchor_bonus=0.32, absent_suppress_r=1.35, absent_penalty=0.25))]
pub fn score_frontiers_memory(
    py: Python<'_>,
    frontiers_xy_score: &Bound<'_, PyAny>,
    hints_xy: &Bound<'_, PyAny>,
    hint_states: Vec<u8>,
    blocked_az_flat: Vec<f64>,
    blocked_offsets: Vec<usize>,
    support_xy: &Bound<'_, PyAny>,
    clear_suppress_r: f64,
    relocation_r: f64,
    relocation_bonus: f64,
    stale_bonus: f64,
    anchor_xy: Option<&Bound<'_, PyAny>>,
    absent_support_xy: Option<&Bound<'_, PyAny>>,
    room_priors: Option<Vec<f64>>,
    anchor_r: f64,
    anchor_bonus: f64,
    absent_suppress_r: f64,
    absent_penalty: f64,
) -> PyResult<Vec<(f64, f64, Vec<u8>)>> {
    let f_arr = ensure_array(py, frontiers_xy_score)?;
    let h_arr = ensure_array(py, hints_xy)?;
    let s_arr = ensure_array(py, support_xy)?;
    let f_vec = read_f64_vec(&f_arr)?;
    let h_vec = if hint_states.is_empty() {
        Vec::new()
    } else {
        read_f64_vec(&h_arr)?
    };
    let s_vec = read_f64_vec(&s_arr)?;
    let a_vec = if let Some(obj) = anchor_xy {
        let a_arr = ensure_array(py, obj)?;
        read_f64_vec(&a_arr)?
    } else {
        Vec::new()
    };
    let e_vec = if let Some(obj) = absent_support_xy {
        let e_arr = ensure_array(py, obj)?;
        read_f64_vec(&e_arr)?
    } else {
        Vec::new()
    };
    let r_vec = room_priors.unwrap_or_default();
    Ok(py.detach(|| {
        score_frontiers_memory_core(
            &f_vec,
            &h_vec,
            &hint_states,
            &blocked_az_flat,
            &blocked_offsets,
            &s_vec,
            clear_suppress_r,
            relocation_r,
            relocation_bonus,
            stale_bonus,
            &a_vec,
            &e_vec,
            &r_vec,
            anchor_r,
            anchor_bonus,
            absent_suppress_r,
            absent_penalty,
        )
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn naive_mnn_ref(a: &[f32], n_a: usize, b: &[f32], n_b: usize, dim: usize, min_sim: f32) -> (f64, f64, usize) {
        if n_a == 0 || n_b == 0 || dim == 0 {
            return (0.0, 0.0, 0);
        }
        let norm_row = |src: &[f32], idx: usize| -> Option<Vec<f32>> {
            let r = &src[idx * dim..(idx + 1) * dim];
            let sq = dot_f32(r, r);
            if !sq.is_finite() || sq <= 1e-12 {
                return None;
            }
            let inv = 1.0_f32 / sq.sqrt();
            Some(r.iter().map(|&v| v * inv).collect())
        };
        let na: Vec<Option<Vec<f32>>> = (0..n_a).map(|i| norm_row(a, i)).collect();
        let nb: Vec<Option<Vec<f32>>> = (0..n_b).map(|j| norm_row(b, j)).collect();
        let mut best_b = vec![(usize::MAX, f32::NEG_INFINITY); n_a];
        let mut best_a = vec![(usize::MAX, f32::NEG_INFINITY); n_b];
        for (i, oa) in na.iter().enumerate() {
            let Some(ra) = oa.as_deref() else { continue; };
            for (j, ob) in nb.iter().enumerate() {
                let Some(rb) = ob.as_deref() else { continue; };
                let s = dot_f32(ra, rb).clamp(-1.0, 1.0);
                if s > best_b[i].1 {
                    best_b[i] = (j, s);
                }
                if s > best_a[j].1 {
                    best_a[j] = (i, s);
                }
            }
        }
        let mut cnt = 0usize;
        let mut sum = 0.0_f64;
        for (i, &(j, s)) in best_b.iter().enumerate() {
            if j != usize::MAX && best_a[j].0 == i && s >= min_sim {
                cnt += 1;
                sum += f64::from(s);
            }
        }
        let denom = n_a.min(n_b);
        ((cnt as f64) / (denom as f64), if cnt > 0 { sum / (cnt as f64) } else { 0.0 }, cnt)
    }

    #[test]
    fn identical_and_orthogonal_patches() {
        let a = vec![
            1.0_f32, 0.0, 0.0, 0.0, // p0
            0.0, 1.0, 0.0, 0.0, // p1
            0.0, 0.0, 1.0, 0.0, // p2
        ];
        let b_perm = vec![
            0.0_f32, 0.0, 1.0, 0.0, // matches p2
            2.0, 0.0, 0.0, 0.0, // scaled p0 -> still sim 1.0
            0.0, 1.0, 0.0, 0.0, // matches p1
        ];
        let (frac, sim, cnt) = patch_mnn_similarity_core(&a, 3, &b_perm, 3, 4, 0.35);
        assert_eq!(cnt, 3);
        assert!((frac - 1.0).abs() < 1e-6);
        assert!((sim - 1.0).abs() < 1e-6);

        let ortho = vec![0.0_f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        let (o_frac, o_sim, o_cnt) = patch_mnn_similarity_core(&a, 3, &ortho, 2, 4, 0.35);
        assert_eq!(o_cnt, 0);
        assert_eq!(o_frac, 0.0);
        assert_eq!(o_sim, 0.0);
    }

    #[test]
    fn empty_and_zero_norm_patches() {
        assert_eq!(patch_mnn_similarity_core(&[], 0, &[1.0, 0.0], 1, 2, 0.3), (0.0, 0.0, 0));
        let zeros = vec![0.0_f32; 6];
        let valid = vec![1.0_f32, 0.0, 0.0];
        assert_eq!(patch_mnn_similarity_core(&zeros, 2, &valid, 1, 3, 0.3), (0.0, 0.0, 0));
    }

    #[test]
    fn patch_mnn_batch_matches_pairwise() {
        let gen = |rows: usize, dim: usize, seed: u64, zero_row: Option<usize>| -> Vec<f32> {
            let mut s = seed.wrapping_add(1);
            let mut v = vec![0.0_f32; rows * dim];
            for (r, chunk) in v.chunks_exact_mut(dim).enumerate() {
                if zero_row == Some(r) {
                    continue;
                }
                for x in chunk {
                    s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                    *x = (((s >> 33) as i32) as f32) / (i32::MAX as f32);
                }
            }
            v
        };

        let dim = 29; // deliberately non-multiple of 4 to stress tail loops
        let n_q = 65; // guarantees multi-threaded trigger alongside gallery.len() >= 4 when large
        let n_q_large = 197;
        let dim_large = 67;
        let q = gen(n_q_large, dim_large, 7, Some(3));
        let g1 = gen(13, dim_large, 11, Some(5));
        let g2 = gen(19, dim_large, 7, None);
        let g3 = Vec::new();
        let g4 = vec![0.0_f32; 5 * dim_large];
        let gallery = [
            (g1.as_slice(), 13),
            (g2.as_slice(), 19),
            (g3.as_slice(), 0),
            (g4.as_slice(), 5),
        ];

        let batch = patch_mnn_batch_core(&q, n_q_large, &gallery, dim_large, 0.25);
        assert_eq!(batch.len(), 4);
        for (idx, &(gb, ng)) in gallery.iter().enumerate() {
            let pair = patch_mnn_similarity_core(&q, n_q_large, gb, ng, dim_large, 0.25);
            let brute = naive_mnn_ref(&q, n_q_large, gb, ng, dim_large, 0.25);
            assert_eq!(batch[idx].2, pair.2);
            assert_eq!(pair.2, brute.2);
            assert!((batch[idx].0 - brute.0).abs() < 1e-6);
            assert!((batch[idx].1 - brute.1).abs() < 1e-5);
        }

        let q_small = gen(n_q.min(5), dim, 99, None);
        let g_small = gen(7, dim, 101, None);
        let p_small = patch_mnn_similarity_core(&q_small, 5, &g_small, 7, dim, 0.2);
        let r_small = naive_mnn_ref(&q_small, 5, &g_small, 7, dim, 0.2);
        assert_eq!(p_small.2, r_small.2);
        assert!((p_small.0 - r_small.0).abs() < 1e-6);
        assert!((p_small.1 - r_small.1).abs() < 1e-5);
    }

    #[test]
    fn nbv_ring_rejects_wall_and_prefers_opposite_mark_side() {
        let rows = 40;
        let cols = 40;
        let res = 0.25;
        let origin = -5.0;
        let mut grid = vec![CELL_FREE; rows * cols];

        // Put an occluding wall at y = -0.75..-0.50 (rows corresponding to y = -0.625) blocking south views of target at (0, 0).
        let wy = (((-0.625_f64 - origin) / res).floor() as usize).min(rows - 1);
        for wx in 12..=28 {
            grid[wy * cols + wx] = CELL_OCCUPIED;
        }

        // Robot is north-west, blocked observer came from south (-pi/2), distinguishing mark faces north (0, +1).
        let cands = score_nbv_ring_core(
            &grid,
            rows,
            cols,
            origin,
            res,
            [0.0, 0.0],
            [-1.0, 1.5],
            &[-std::f64::consts::FRAC_PI_2],
            Some([0.0, 1.0]),
            &[1.5],
            16,
            0.2,
        );
        assert!(!cands.is_empty());
        // None of the returned viewpoints may lie south of the wall (cy < -0.75) where sightline crosses the wall.
        assert!(cands.iter().all(|c| c.1 >= -0.75));
        // Best viewpoint faces south toward target from +y side (aligned with north mark normal and opposite blocked azimuth).
        assert!(cands[0].1 > 0.5);
        assert!(cands[0].5 > 0.9);
        assert!(cands[0].6 > 0.8);
    }

    #[test]
    fn frontier_memory_scoring_handles_clear_support_and_blocked_ray() {
        let frontiers = [0.0, -1.2, 0.80, 0.0, 1.2, 0.65, 2.2, 0.0, 0.50];
        let hints = [0.0, 0.0];
        let states = [1_u8]; // blocked at (0, 0) from south
        let blocked_az = [-std::f64::consts::FRAC_PI_2];
        let offsets = [0_usize, 1_usize];
        let res = score_frontiers_memory_core(
            &frontiers,
            &hints,
            &states,
            &blocked_az,
            &offsets,
            &[],
            1.0,
            3.5,
            0.35,
            0.25,
            &[],
            &[],
            &[],
            3.0,
            0.32,
            1.35,
            0.25,
        );
        assert!(res[0].2.contains(&3)); // blocked_view_direction
        assert!(res[1].2.contains(&4)); // occlusion_escape_frontier
        assert!(res[1].0 > res[0].0);
    }

    #[test]
    fn score_frontiers_memory_anchors_absent_and_room_priors() {
        // Two equidistant unseen frontiers: f0 near anchor (4.0, 0.0) and f1 near absent desk (8.0, 0.0).
        let frontiers = [4.4, 0.0, 0.60, 8.2, 0.0, 0.60, 0.0, 12.0, 0.60];
        let anchors = [4.0, 0.0];
        let absent = [8.0, 0.0];
        let priors = [0.20, 0.0, -0.10];
        let res = score_frontiers_memory_core(
            &frontiers,
            &[],
            &[],
            &[],
            &[0],
            &[],
            1.0,
            3.5,
            0.35,
            0.25,
            &anchors,
            &absent,
            &priors,
            3.0,
            0.32,
            1.35,
            0.25,
        );
        assert!(res[0].2.contains(&9)); // anchor_proximity
        assert!(res[0].2.contains(&11)); // room_semantic_prior
        assert!(res[1].2.contains(&10)); // checked_absent_support
        assert!(res[2].2.contains(&12)); // low_prior_room
        assert!(res[0].0 > res[2].0);
        assert!(res[2].0 > res[1].0);
    }
}
