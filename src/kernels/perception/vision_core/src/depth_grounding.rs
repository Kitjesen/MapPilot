//! Fast depth-patch world projection and robust percentile/IQR target grounding kernels.

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyUntypedBuffer};
#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::py_array::{make_f64_array2, read_f32_vec, read_f64_vec, slice_2d};

#[inline]
fn median_f64(vals: &mut [f64]) -> f64 {
    let n = vals.len();
    if n == 0 {
        return f64::NAN;
    }
    let (lower, mid, _) = vals.select_nth_unstable_by(n / 2, f64::total_cmp);
    if n % 2 == 1 {
        *mid
    } else {
        let m_lo = lower.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        0.5 * (m_lo + *mid)
    }
}

#[inline]
fn median_axis(pts: &[[f64; 3]], axis: usize) -> f64 {
    let mut vals: Vec<f64> = pts.iter().map(|p| p[axis]).collect();
    median_f64(&mut vals)
}

#[inline]
fn percentile_pos(n: usize, pct: f64) -> (usize, usize, f64) {
    let pos = (pct.clamp(0.0, 100.0) / 100.0) * ((n - 1) as f64);
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    (lo, hi, pos - (lo as f64))
}

#[cfg(any(feature = "extension-module", test))]
fn percentile_f32_sorted(sorted: &[f32], pct: f64) -> f64 {
    let n = sorted.len();
    if n == 1 {
        return f64::from(sorted[0]);
    }
    let (lo, hi, frac) = percentile_pos(n, pct);
    let a = f64::from(sorted[lo]);
    let b = f64::from(sorted[hi]);
    a + frac * (b - a)
}

#[cfg(any(feature = "extension-module", test))]
fn foreground_cluster_values(values: &mut Vec<f32>) {
    if values.len() < 5 {
        return;
    }
    values.sort_unstable_by(f32::total_cmp);
    let n = values.len();
    let med_all = if n % 2 == 1 {
        f64::from(values[n / 2])
    } else {
        f64::from(0.5_f32 * (values[n / 2 - 1] + values[n / 2]))
    };
    let mut start = 0usize;
    if med_all > 0.90 {
        let n_glint = values.partition_point(|&v| f64::from(v) < 0.35);
        if n_glint > 0 && n_glint <= (0.15 * n as f64) as usize && (n - n_glint) >= 5 {
            start = n_glint;
        }
    }
    let sub = &values[start..];
    let q12 = percentile_f32_sorted(sub, 12.0);
    let q25 = percentile_f32_sorted(sub, 25.0);
    let q75 = percentile_f32_sorted(sub, 75.0);
    let iqr = q75 - q25;
    let band_q25 = (0.22 * q25).clamp(0.35, 1.2);
    let fg_anchor = if iqr > band_q25 {
        Some(if (q25 - q12) > band_q25 { q12 } else { q25 })
    } else {
        let band_q12 = (0.35 * q12).clamp(0.55, 1.2);
        ((q75 - q12) > band_q12).then_some(q12)
    };

    if let Some(anchor) = fg_anchor {
        let anchor_band = (0.22 * anchor).clamp(0.35, 1.2);
        let lo = (anchor - anchor_band).min(q12 - 0.25);
        let hi = anchor + anchor_band;
        let fg_lo = start + sub.partition_point(|&v| f64::from(v) < lo);
        let fg_hi = start + sub.partition_point(|&v| f64::from(v) <= hi);
        let min_fg = 5usize.max((0.10 * sub.len() as f64).ceil() as usize);
        if fg_hi - fg_lo >= min_fg {
            let fg_ds = &values[fg_lo..fg_hi];
            let fq25 = percentile_f32_sorted(fg_ds, 25.0);
            let fq75 = percentile_f32_sorted(fg_ds, 75.0);
            let fiqr = (fq75 - fq25).max(0.05);
            let cap = if fiqr > 0.25 { (1.5 * fiqr).min(0.45) } else { 1.5 * fiqr };
            let r_lo = fg_lo + fg_ds.partition_point(|&v| f64::from(v) < fq25 - cap);
            let r_hi = fg_lo + fg_ds.partition_point(|&v| f64::from(v) <= fq75 + cap.max(1.5 * fiqr));
            let (keep_lo, keep_hi) = if r_hi - r_lo >= 5 { (r_lo, r_hi) } else { (fg_lo, fg_hi) };
            values.copy_within(keep_lo..keep_hi, 0);
            values.truncate(keep_hi - keep_lo);
            return;
        }
    }

    let step = 1.5 * iqr.max(0.08);
    let in_lo = start + sub.partition_point(|&v| f64::from(v) < q25 - step);
    let in_hi = start + sub.partition_point(|&v| f64::from(v) <= q75 + step);
    let (keep_lo, keep_hi) = if in_hi - in_lo >= 5 { (in_lo, in_hi) } else { (start, values.len()) };
    values.copy_within(keep_lo..keep_hi, 0);
    values.truncate(keep_hi - keep_lo);
}

#[cfg(any(feature = "extension-module", test))]
fn patch_p25(
    width: usize,
    (x0, y0, x1, y1): (usize, usize, usize, usize),
    depth_at: impl Fn(usize) -> f64,
    scale: f32,
    min_valid: usize,
) -> Option<f64> {
    let patch_size = (x1 - x0) * (y1 - y0);
    let mut values = Vec::with_capacity(patch_size);
    for y in y0..y1 {
        for idx in (y * width + x0)..(y * width + x1) {
            // Match Python's float32 scaling, [0.25, 20.0] range, sparse-glint and cluster filter.
            let raw = depth_at(idx) as f32;
            let depth = if scale != 1.0 { raw * scale } else { raw };
            if depth.is_finite() && depth >= 0.25 && depth <= 20.0 {
                values.push(depth);
            }
        }
    }
    if values.len() < min_valid.max(1) {
        return None;
    }
    if patch_size >= 100 && (values.len() as f64 / patch_size as f64) < 0.03 {
        return None;
    }
    if values.len() >= 5 {
        foreground_cluster_values(&mut values);
    } else {
        values.sort_unstable_by(f32::total_cmp);
    }
    if values.len() < 3usize.max(min_valid / 2) {
        return None;
    }
    Some(percentile_f32_sorted(&values, 25.0))
}

/// Compute `p10`, `p15`, `p20`, and `p75` in O(N), returning `(d_cutoff, slender)` when depth spread > 0.70m.
fn bbox_fg_cutoff(ds: &[f64], scratch: &mut Vec<f64>) -> Option<(f64, bool)> {
    let n = ds.len();
    if n < 5 {
        return None;
    }
    scratch.clear();
    scratch.extend_from_slice(ds);
    if n < 32 {
        scratch.sort_unstable_by(f64::total_cmp);
        let p10 = percentile_linear(scratch, 10.0);
        let p15 = percentile_linear(scratch, 15.0);
        let p20 = percentile_linear(scratch, 20.0);
        let p75 = percentile_linear(scratch, 75.0);
        if (p75 - p10) <= 0.70 {
            return None;
        }
        return if (p75 - p20) > 0.70 {
            Some((p15 + 0.60, false))
        } else {
            Some((p10 + 0.60, true))
        };
    }
    let (lo75, hi75, frac75) = percentile_pos(n, 75.0);
    let (left75, mid75, right75) = scratch.select_nth_unstable_by(lo75, f64::total_cmp);
    let v_lo75 = *mid75;
    let v_hi75 = if hi75 == lo75 {
        v_lo75
    } else {
        right75.iter().copied().fold(f64::INFINITY, f64::min)
    };
    let p75 = v_lo75 + frac75 * (v_hi75 - v_lo75);

    let (lo20, hi20, frac20) = percentile_pos(n, 20.0);
    let (left20, mid20, right20) = left75.select_nth_unstable_by(lo20, f64::total_cmp);
    let v_lo20 = *mid20;
    let v_hi20 = if hi20 == lo20 {
        v_lo20
    } else if hi20 >= lo75 {
        v_lo75
    } else {
        right20.iter().copied().fold(f64::INFINITY, f64::min)
    };
    let p20 = v_lo20 + frac20 * (v_hi20 - v_lo20);

    let (lo15, hi15, frac15) = percentile_pos(n, 15.0);
    let (left15, mid15, right15) = left20.select_nth_unstable_by(lo15, f64::total_cmp);
    let v_lo15 = *mid15;
    let v_hi15 = if hi15 == lo15 {
        v_lo15
    } else if hi15 >= lo20 {
        v_lo20
    } else {
        right15.iter().copied().fold(f64::INFINITY, f64::min)
    };
    let p15 = v_lo15 + frac15 * (v_hi15 - v_lo15);
    if (p75 - p20) > 0.70 {
        return Some((p15 + 0.60, false));
    }

    let (lo10, hi10, frac10) = percentile_pos(n, 10.0);
    let (_, mid10, right10) = left15.select_nth_unstable_by(lo10, f64::total_cmp);
    let v_lo10 = *mid10;
    let v_hi10 = if hi10 == lo10 {
        v_lo10
    } else if hi10 >= lo15 {
        v_lo15
    } else {
        right10.iter().copied().fold(f64::INFINITY, f64::min)
    };
    let p10 = v_lo10 + frac10 * (v_hi10 - v_lo10);
    ((p75 - p10) > 0.70).then_some((p10 + 0.60, true))
}

#[inline]
fn percentile_linear(sorted: &[f64], pct: f64) -> f64 {
    let n = sorted.len();
    if n == 0 {
        return f64::NAN;
    }
    if n == 1 {
        return sorted[0];
    }
    let pos = (pct.clamp(0.0, 100.0) / 100.0) * ((n - 1) as f64);
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let frac = pos - (lo as f64);
    sorted[lo] + frac * (sorted[hi] - sorted[lo])
}

#[cfg(feature = "extension-module")]
#[inline]
fn valid_mat4(mat: &[f64]) -> Option<[f64; 16]> {
    if mat.len() < 16 || !mat[..16].iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut out = [0.0_f64; 16];
    out.copy_from_slice(&mat[..16]);
    Some(out)
}

/// Back-project valid depth pixels inside a clamped square patch into 3D map coordinates.
#[allow(clippy::too_many_arguments)]
pub fn project_patch_world_core<D: Fn(usize) -> f64>(
    iu_c: isize,
    iv_c: isize,
    rad: isize,
    depth_at: &D,
    h: usize,
    w: usize,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    mat: &[f64; 16],
    min_depth: f64,
    max_depth: f64,
) -> Vec<[f64; 3]> {
    let x0 = (iu_c - rad).max(0).min(w as isize) as usize;
    let x1 = (iu_c + rad + 1).max(0).min(w as isize) as usize;
    let y0 = (iv_c - rad).max(0).min(h as isize) as usize;
    let y1 = (iv_c + rad + 1).max(0).min(h as isize) as usize;
    if x1 <= x0 || y1 <= y0 {
        return Vec::new();
    }
    let inv_fx = 1.0 / fx;
    let inv_fy = 1.0 / fy;
    let mut pts = Vec::with_capacity((y1 - y0) * (x1 - x0));
    for y in y0..y1 {
        let row_off = y * w;
        let y_unit = ((y as f64) - cy) * inv_fy;
        for x in x0..x1 {
            let d = depth_at(row_off + x);
            if d.is_finite() && d >= min_depth && d <= max_depth {
                let px = ((x as f64) - cx) * inv_fx * d;
                let py = y_unit * d;
                pts.push([
                    mat[0] * px + mat[1] * py + mat[2] * d + mat[3],
                    mat[4] * px + mat[5] * py + mat[6] * d + mat[7],
                    mat[8] * px + mat[9] * py + mat[10] * d + mat[11],
                ]);
            }
        }
    }
    pts
}

#[inline]
fn cam_distance(pt: [f64; 3], cam: [f64; 3]) -> f64 {
    let dx = pt[0] - cam[0];
    let dy = pt[1] - cam[1];
    let dz = pt[2] - cam[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Project a normalized `[0, 1000]` image point into a 3D map target and pixel bbox.
#[allow(clippy::too_many_arguments)]
pub fn project_visual_point_core<D: Fn(usize) -> f64>(
    u_norm: f64,
    v_norm: f64,
    depth_at: &D,
    h: usize,
    w: usize,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    mat: &[f64; 16],
    min_depth: f64,
    max_depth: f64,
    min_z: Option<f64>,
    max_z: Option<f64>,
    max_depth_iqr_m: Option<f64>,
) -> Option<([f64; 3], [i64; 4])> {
    if h == 0
        || w == 0
        || !(u_norm.is_finite()
            && v_norm.is_finite()
            && fx.is_finite()
            && fy.is_finite()
            && cx.is_finite()
            && cy.is_finite()
            && fx > 0.0
            && fy > 0.0)
    {
        return None;
    }
    let u = u_norm.clamp(0.0, 1000.0) * 0.001 * ((w - 1) as f64);
    let v = v_norm.clamp(0.0, 1000.0) * 0.001 * ((h - 1) as f64);
    let iu = u.round_ties_even() as isize;
    let iv = v.round_ties_even() as isize;

    let mut world_pts: Vec<[f64; 3]> = Vec::new();
    for rad in [8_isize, 18_isize] {
        let px0 = (iu - rad).max(0);
        let px1 = (iu + rad + 1).min(w as isize);
        let py0 = (iv - rad).max(0);
        let py1 = (iv + rad + 1).min(h as isize);
        let patch_area = ((px1 - px0).max(0) * (py1 - py0).max(0)).max(1) as f64;
        let pts = project_patch_world_core(
            iu, iv, rad, depth_at, h, w, fx, fy, cx, cy, mat, min_depth, max_depth,
        );
        if pts.len() >= 5 && ((pts.len() as f64) / patch_area) >= 0.05 {
            world_pts = pts;
            break;
        }
    }
    if world_pts.is_empty() {
        return None;
    }

    let cam_origin = [mat[3], mat[7], mat[11]];
    let mut elevated: Vec<[f64; 3]> = world_pts
        .iter()
        .copied()
        .filter(|p| p[2] >= 0.22 && p[2] <= 2.5)
        .collect();
    let need_up = elevated.len() < 3 || (min_z.is_some() && median_axis(&elevated, 2) < 0.45);
    if need_up && iv > 12 {
        let mut base_dists: Vec<f64> = world_pts
            .iter()
            .map(|&p| cam_distance(p, cam_origin))
            .collect();
        let base_dist = median_f64(&mut base_dists);
        for dy in [16_isize, 36_isize] {
            if iv <= dy / 2 {
                continue;
            }
            let up_pts = project_patch_world_core(
                iu,
                (iv - dy).max(0),
                12,
                depth_at,
                h,
                w,
                fx,
                fy,
                cx,
                cy,
                mat,
                min_depth,
                max_depth,
            );
            if up_pts.is_empty() {
                continue;
            }
            let up_elevated: Vec<[f64; 3]> = up_pts
                .into_iter()
                .filter(|&p| {
                    p[2] >= 0.22 && p[2] <= 2.5 && (cam_distance(p, cam_origin) - base_dist).abs() <= 4.0
                })
                .collect();
            if up_elevated.len() >= 5
                && (elevated.len() < 3 || median_axis(&up_elevated, 2) >= 0.45)
            {
                elevated = up_elevated;
                if median_axis(&elevated, 2) >= 0.45 {
                    break;
                }
            }
        }
    }

    let mut selected = if elevated.len() >= 3 {
        elevated
    } else {
        world_pts
    };

    if let Some(raw_iqr) = max_depth_iqr_m {
        if selected.len() >= 5 {
            let iqr_limit = raw_iqr.max(0.05);
            let dists: Vec<f64> = selected
                .iter()
                .map(|&p| cam_distance(p, cam_origin))
                .collect();
            let mut sorted_d = dists.clone();
            sorted_d.sort_unstable_by(f64::total_cmp);
            let p15 = percentile_linear(&sorted_d, 15.0);
            let p25 = percentile_linear(&sorted_d, 25.0);
            let p75 = percentile_linear(&sorted_d, 75.0);
            if (p75 - p25) > iqr_limit {
                let mut fg_pts = Vec::with_capacity(selected.len());
                let mut fg_dists = Vec::with_capacity(selected.len());
                for (pt, &d) in selected.iter().zip(dists.iter()) {
                    if d <= p15 + iqr_limit {
                        fg_pts.push(*pt);
                        fg_dists.push(d);
                    }
                }
                if fg_pts.len() < 5 {
                    return None;
                }
                fg_dists.sort_unstable_by(f64::total_cmp);
                let fg_p25 = percentile_linear(&fg_dists, 25.0);
                let fg_p75 = percentile_linear(&fg_dists, 75.0);
                if (fg_p75 - fg_p25) > iqr_limit {
                    return None;
                }
                selected = fg_pts;
            }
        }
    }

    let wx = median_axis(&selected, 0);
    let wy = median_axis(&selected, 1);
    let wz = median_axis(&selected, 2);
    if !(wx.is_finite() && wy.is_finite() && wz.is_finite()) {
        return None;
    }
    if let Some(mz) = min_z {
        if wz < mz {
            return None;
        }
    }
    if let Some(mz) = max_z {
        if wz > mz {
            return None;
        }
    }

    let half_w = 48_isize.max((w as isize) / 6);
    let half_h = 48_isize.max((h as isize) / 5);
    let bx0 = 0_isize.max(iu - half_w) as i64;
    let by0 = 0_isize.max(iv - half_h) as i64;
    let bx1 = (w as isize).min(iu + half_w) as i64;
    let by1 = (h as isize).min(iv + half_h) as i64;
    if bx1 - bx0 < 4 || by1 - by0 < 4 {
        return None;
    }
    Some(([wx, wy, wz], [bx0, by0, bx1, by1]))
}

/// Project foreground depth cluster inside a 2D pixel bounding box into a 3D map target.
#[allow(clippy::too_many_arguments)]
pub fn project_bbox_target_core<D: Fn(usize) -> f64>(
    raw_bbox: [f64; 4],
    depth_at: &D,
    h: usize,
    w: usize,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    mat: &[f64; 16],
    min_depth: f64,
    max_depth: f64,
    min_z: Option<f64>,
    max_z: Option<f64>,
) -> Option<([f64; 3], [i64; 4])> {
    if h == 0
        || w == 0
        || !raw_bbox.iter().all(|v| v.is_finite())
        || !(fx.is_finite()
            && fy.is_finite()
            && cx.is_finite()
            && cy.is_finite()
            && fx > 0.0
            && fy > 0.0)
    {
        return None;
    }
    let x0 = (raw_bbox[0].round_ties_even() as isize).max(0);
    let y0 = (raw_bbox[1].round_ties_even() as isize).max(0);
    let x1 = (raw_bbox[2].round_ties_even() as isize).min(w as isize);
    let y1 = (raw_bbox[3].round_ties_even() as isize).min(h as isize);
    let bw = x1 - x0;
    let bh = y1 - y0;
    if bw < 4 || bh < 4 {
        return None;
    }

    let ix0 = if bw >= 8 {
        x0.max((x0 as f64 + 0.15 * bw as f64).round_ties_even() as isize)
    } else {
        x0
    } as usize;
    let ix1 = if bw >= 8 {
        x1.min((x1 as f64 - 0.15 * bw as f64).round_ties_even() as isize)
    } else {
        x1
    } as usize;
    let iy0 = if bh >= 8 {
        y0.max((y0 as f64 + 0.15 * bh as f64).round_ties_even() as isize)
    } else {
        y0
    } as usize;
    let iy1 = if bh >= 8 {
        y1.min((y1 as f64 - 0.15 * bh as f64).round_ties_even() as isize)
    } else {
        y1
    } as usize;
    if ix1 <= ix0 || iy1 <= iy0 {
        return None;
    }

    let inv_fx = 1.0 / fx;
    let inv_fy = 1.0 / fy;
    let roi_area = (iy1 - iy0) * (ix1 - ix0);
    let has_z_bounds = min_z.is_some() || max_z.is_some();
    let mut keep_x: Vec<u16> = Vec::with_capacity(roi_area);
    let mut keep_y: Vec<u16> = Vec::with_capacity(roi_area);
    let mut ds: Vec<f64> = Vec::with_capacity(roi_area);

    // Defer wx/wy computation until after foreground cutoff while keeping bit-exact math.
    for y in iy0..iy1 {
        let row_off = y * w;
        let y_unit = ((y as f64) - cy) * inv_fy;
        for x in ix0..ix1 {
            let d = depth_at(row_off + x);
            if d.is_finite() && d >= min_depth && d <= max_depth {
                if has_z_bounds {
                    let px = ((x as f64) - cx) * inv_fx * d;
                    let py = y_unit * d;
                    let wz = mat[8] * px + mat[9] * py + mat[10] * d + mat[11];
                    if min_z.is_some_and(|mz| wz < mz) || max_z.is_some_and(|mz| wz > mz) {
                        continue;
                    }
                }
                keep_x.push(x as u16);
                keep_y.push(y as u16);
                ds.push(d);
            }
        }
    }
    if ds.is_empty() {
        return None;
    }

    let mut scratch: Vec<f64> = Vec::new();
    let cutoff = bbox_fg_cutoff(&ds, &mut scratch).and_then(|(d_cutoff, slender)| {
        let min_fg = if slender { 5_usize.max((ds.len() * 8 + 99) / 100) } else { 5 };
        let fg_cnt = ds.iter().filter(|&&d| d <= d_cutoff).count();
        (fg_cnt >= min_fg).then_some((d_cutoff, fg_cnt))
    });
    let out_cap = cutoff.map_or(ds.len(), |(_, cnt)| cnt);
    let mut xs: Vec<f64> = Vec::with_capacity(out_cap);
    let mut ys: Vec<f64> = Vec::with_capacity(out_cap);
    let mut zs: Vec<f64> = Vec::with_capacity(out_cap);
    for i in 0..ds.len() {
        let d = ds[i];
        if cutoff.is_some_and(|(d_cut, _)| d > d_cut) {
            continue;
        }
        let x = keep_x[i] as f64;
        let y = keep_y[i] as f64;
        let px = (x - cx) * inv_fx * d;
        let py = ((y - cy) * inv_fy) * d;
        xs.push(mat[0] * px + mat[1] * py + mat[2] * d + mat[3]);
        ys.push(mat[4] * px + mat[5] * py + mat[6] * d + mat[7]);
        zs.push(mat[8] * px + mat[9] * py + mat[10] * d + mat[11]);
    }

    let wx = median_f64(&mut xs);
    let wy = median_f64(&mut ys);
    let wz = median_f64(&mut zs);
    if !(wx.is_finite() && wy.is_finite() && wz.is_finite()) {
        return None;
    }
    Some(([wx, wy, wz], [x0 as i64, y0 as i64, x1 as i64, y1 as i64]))
}

#[allow(dead_code)]
pub(crate) fn invert_4x4(m: &[f64; 16]) -> Option<[f64; 16]> {
    let s0 = m[0] * m[5] - m[4] * m[1];
    let s1 = m[0] * m[6] - m[4] * m[2];
    let s2 = m[0] * m[7] - m[4] * m[3];
    let s3 = m[1] * m[6] - m[5] * m[2];
    let s4 = m[1] * m[7] - m[5] * m[3];
    let s5 = m[2] * m[7] - m[6] * m[3];

    let c5 = m[10] * m[15] - m[14] * m[11];
    let c4 = m[9] * m[15] - m[13] * m[11];
    let c3 = m[9] * m[14] - m[13] * m[10];
    let c2 = m[8] * m[15] - m[12] * m[11];
    let c1 = m[8] * m[14] - m[12] * m[10];
    let c0 = m[8] * m[13] - m[12] * m[9];

    let det = s0 * c5 - s1 * c4 + s2 * c3 + s3 * c2 - s4 * c1 + s5 * c0;
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let out = [
        (m[5] * c5 - m[6] * c4 + m[7] * c3) * inv_det,
        (-m[1] * c5 + m[2] * c4 - m[3] * c3) * inv_det,
        (m[13] * s5 - m[14] * s4 + m[15] * s3) * inv_det,
        (-m[9] * s5 + m[10] * s4 - m[11] * s3) * inv_det,
        (-m[4] * c5 + m[6] * c2 - m[7] * c1) * inv_det,
        (m[0] * c5 - m[2] * c2 + m[3] * c1) * inv_det,
        (-m[12] * s5 + m[14] * s2 - m[15] * s1) * inv_det,
        (m[8] * s5 - m[10] * s2 + m[11] * s1) * inv_det,
        (m[4] * c4 - m[5] * c2 + m[7] * c0) * inv_det,
        (-m[0] * c4 + m[1] * c2 - m[3] * c0) * inv_det,
        (m[12] * s4 - m[13] * s2 + m[15] * s0) * inv_det,
        (-m[8] * s4 + m[9] * s2 - m[11] * s0) * inv_det,
        (-m[4] * c3 + m[5] * c1 - m[6] * c0) * inv_det,
        (m[0] * c3 - m[1] * c1 + m[2] * c0) * inv_det,
        (-m[12] * s3 + m[13] * s1 - m[14] * s0) * inv_det,
        (m[8] * s3 - m[9] * s1 + m[10] * s0) * inv_det,
    ];
    out.iter().all(|v| v.is_finite()).then_some(out)
}

const COMPASS_DIRS: [&str; 8] = ["E", "NE", "N", "NW", "W", "SW", "S", "SE"];

#[allow(clippy::type_complexity, clippy::too_many_arguments)]
pub fn project_view_candidates_core(
    raw_vals: &[f64],
    visible_cells: &[i64],
    robot_xyzyaw: [f64; 4],
    cam_from_map: Option<&[f64; 16]>,
    intrinsics: Option<[f64; 6]>, // fx, fy, cx, cy, width, height
    max_candidates: usize,
) -> Vec<(char, f64, f64, f64, f64, f64, i64, f64, f64, &'static str, Option<(i64, i64)>, f64)> {
    let n = (raw_vals.len() / 7).min(visible_cells.len()).min(max_candidates.max(1));
    let [rx, ry, _rz, ryaw] = robot_xyzyaw;
    let mut in_view = Vec::with_capacity(n);
    let mut off_screen = Vec::with_capacity(n);

    for i in 0..n {
        let row = &raw_vals[i * 7..i * 7 + 7];
        let (cx, cy, cz, cyaw, route_cost, score, sem_val) =
            (row[0], row[1], row[2], row[3], row[4], row[5], row[6]);
        let vis = visible_cells[i];
        let dx = cx - rx;
        let dy = cy - ry;
        let rel_angle = (dy.atan2(dx) - ryaw).sin().atan2((dy.atan2(dx) - ryaw).cos());
        let bearing_deg = rel_angle.to_degrees();
        let compass_ang = dy.atan2(dx).to_degrees();
        let compass_idx = (((compass_ang + 22.5) / 45.0).floor() as isize).rem_euclid(8) as usize;
        let compass = COMPASS_DIRS[compass_idx];

        let mut pixel_uv: Option<(i64, i64)> = None;
        if let (Some(c_mat), Some([fx, fy, icx, icy, iw, ih])) = (cam_from_map, intrinsics) {
            if fx > 0.0 && fy > 0.0 {
                let pc_x = c_mat[0] * cx + c_mat[1] * cy + c_mat[2] * cz + c_mat[3];
                let pc_y = c_mat[4] * cx + c_mat[5] * cy + c_mat[6] * cz + c_mat[7];
                let pc_z = c_mat[8] * cx + c_mat[9] * cy + c_mat[10] * cz + c_mat[11];
                if pc_z > 0.5 {
                    let u = (fx * pc_x / pc_z + icx).round_ties_even() as i64;
                    let v = (fy * pc_y / pc_z + icy).round_ties_even() as i64;
                    let w_lim = (iw as i64) - 20;
                    let h_lim = (ih as i64) - 20;
                    if u >= 20 && u <= w_lim && v >= 20 && v <= h_lim {
                        pixel_uv = Some((u, v));
                    }
                }
            }
        }
        let item = (cx, cy, cz, cyaw, route_cost, vis, score, bearing_deg, compass, pixel_uv, sem_val);
        if pixel_uv.is_some() {
            in_view.push(item);
        } else {
            off_screen.push(item);
        }
    }

    in_view.sort_by_key(|it| it.9.unwrap().0);
    off_screen.sort_by(|a, b| a.7.abs().total_cmp(&b.7.abs()));
    in_view.into_iter()
        .chain(off_screen)
        .enumerate()
        .map(|(idx, it)| {
            let lbl = char::from(b'A' + (idx as u8).min(25));
            (lbl, it.0, it.1, it.2, it.3, it.4, it.5, it.6, it.7, it.8, it.9, it.10)
        })
        .collect()
}

#[cfg(feature = "extension-module")]
fn depth_2d_dims(depth_arr: &Bound<'_, PyAny>) -> PyResult<Option<(usize, usize)>> {
    let shape: Vec<usize> = depth_arr.getattr("shape")?.extract()?;
    if shape.len() != 2 {
        return Ok(None);
    }
    Ok(Some((shape[0], shape[1])))
}

#[cfg(feature = "extension-module")]
macro_rules! dispatch_depth_roi {
    ($py:expr, $depth_arr:expr, $h:expr, $w:expr, $roi:expr, $depth_scale:expr, $depth_at:ident => $body:expr) => {{
        let (h, w) = ($h, $w);
        let total = h * w;
        let (ry0, ry1, rx0, rx1) = $roi;
        let scale: f64 = $depth_scale;
        let has_scale = (scale - 1.0).abs() > 1e-12;
        let mut handled: Option<_> = None;
        #[allow(deprecated)]
        if let Ok(untyped) = PyUntypedBuffer::get($depth_arr) {
            if untyped.dimensions() == 2 {
                match ElementType::from_format(untyped.format()) {
                    ElementType::Float { bytes: 4 } => {
                        if let Ok(buf) = untyped.into_typed::<f32>() {
                            if let Some(s) = buf.as_slice($py) {
                                if s.len() >= total {
                                    if has_scale {
                                        let $depth_at = |idx: usize| (s[idx].get() as f64) * scale;
                                        handled = Some($body);
                                    } else {
                                        let $depth_at = |idx: usize| s[idx].get() as f64;
                                        handled = Some($body);
                                    }
                                }
                            }
                        }
                    }
                    ElementType::Float { bytes: 8 } => {
                        if let Ok(buf) = untyped.into_typed::<f64>() {
                            if let Some(s) = buf.as_slice($py) {
                                if s.len() >= total {
                                    if has_scale {
                                        let $depth_at = |idx: usize| s[idx].get() * scale;
                                        handled = Some($body);
                                    } else {
                                        let $depth_at = |idx: usize| s[idx].get();
                                        handled = Some($body);
                                    }
                                }
                            }
                        }
                    }
                    ElementType::UnsignedInteger { bytes: 2 } => {
                        if let Ok(buf) = untyped.into_typed::<u16>() {
                            if let Some(s) = buf.as_slice($py) {
                                if s.len() >= total {
                                    // Convert via f32 intermediate to match full-frame u16->f32*scale semantics.
                                    let scale_f32 = scale as f32;
                                    let $depth_at = |idx: usize| ((s[idx].get() as f32) * scale_f32) as f64;
                                    handled = Some($body);
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        match handled {
            Some(res) => res,
            None => {
                // Non-contiguous or integer array: extract only the ROI sub-window.
                let rw = rx1.saturating_sub(rx0);
                let sub = slice_2d($py, $depth_arr, ry0, ry1, rx0, rx1)?;
                let roi_vec = read_f32_vec(&sub)?;
                if roi_vec.len() < (ry1.saturating_sub(ry0)) * rw {
                    return Err(PyValueError::new_err("depth ROI buffer smaller than expected"));
                }
                let scale_f32 = scale as f32;
                let $depth_at = |idx: usize| -> f64 {
                    let y = idx / w;
                    let x = idx % w;
                    let raw = roi_vec[(y - ry0) * rw + (x - rx0)];
                    if has_scale {
                        (raw * scale_f32) as f64
                    } else {
                        raw as f64
                    }
                };
                $body
            }
        }
    }};
}

/// Counts are in surface, foreground, background, unknown and outside order.
/// The Host decides what these samples mean for an object and its history.
/// The half-open rectangle encloses on-screen samples in the new camera, including depth holes.
pub type SurfaceReading = ([usize; 5], Option<(f64, f64)>, Option<[usize; 4]>);

pub struct SurfaceView {
    pub size: (usize, usize),
    pub intrinsics: [f64; 4],
    pub map_from_camera: [f64; 16],
    pub bounds: (f64, f64),
    pub scale: f64,
}

impl SurfaceView {
    pub fn measure(&self, points: &[f64], margin: f64, depth_at: &impl Fn(usize) -> f64) -> SurfaceReading {
        let (height, width) = self.size;
        let [fx, fy, cx, cy] = self.intrinsics;
        let m = &self.map_from_camera;
        let (lo, hi) = self.bounds;
        let mut counts = [0; 5];
        let mut rect = [width, height, 0, 0];
        let (mut min_delta, mut max_delta) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut min_through_delta = f64::INFINITY;
        let mut surf_min_delta = f64::INFINITY;
        let mut surf_max_z = f64::NEG_INFINITY;
        let (mut patch_min_z, mut patch_max_z) = (f64::INFINITY, f64::NEG_INFINITY);
        for p in points.chunks_exact(3) {
            // Invert the rigid camera pose with R^T, using optical depth rather than ray length.
            let dx = p[0] - m[3];
            let dy = p[1] - m[7];
            let dz = p[2] - m[11];
            let axis = |i: usize| dx * m[i] + dy * m[i + 4] + dz * m[i + 8];
            let z = axis(2);
            if z <= 0.0 {
                counts[4] += 1;
                continue;
            }
            let u = ((fx * axis(0) + cx * z) / z).round_ties_even();
            let v = ((fy * axis(1) + cy * z) / z).round_ties_even();
            if !(u >= 0.0 && u < width as f64 && v >= 0.0 && v < height as f64) {
                counts[4] += 1;
                continue;
            }
            let (u, v) = (u as usize, v as usize);
            rect[0] = rect[0].min(u);
            rect[1] = rect[1].min(v);
            rect[2] = rect[2].max(u + 1);
            rect[3] = rect[3].max(v + 1);
            let depth = depth_at(v * width + u) * self.scale;
            if !(z <= hi && depth > lo && depth <= hi) {
                counts[3] += 1;
                continue;
            }
            patch_min_z = patch_min_z.min(p[2]);
            patch_max_z = patch_max_z.max(p[2]);
            let delta = depth - z;
            min_delta = min_delta.min(delta);
            max_delta = max_delta.max(delta);
            let kind = if delta < -margin {
                1
            } else if delta > margin {
                min_through_delta = min_through_delta.min(delta);
                2
            } else {
                surf_min_delta = surf_min_delta.min(delta);
                surf_max_z = surf_max_z.max(p[2]);
                0
            };
            counts[kind] += 1;
        }
        // Reclassify trailing bottom-band grazing hits on horizontal support planes when pitched down.
        let z_span = patch_max_z - patch_min_z;
        if m[10] < -0.05
            && counts[1] == 0
            && counts[3] == 0
            && counts[4] == 0
            && counts[0] > 0
            && counts[2] > 0
            && counts[2] * 4 >= (counts[0] + counts[2]) * 3
            && surf_min_delta > 0.015
            && z_span >= 0.015
            && surf_max_z <= patch_min_z + 0.35 * z_span
        {
            counts[2] += counts[0];
            counts[0] = 0;
            min_delta = min_through_delta;
        }
        let delta = min_delta.is_finite().then_some((min_delta, max_delta));
        (counts, delta, (rect[2] > 0).then_some(rect))
    }
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn measure_surfaces(
    py: Python<'_>,
    depth: &Bound<'_, PyAny>,
    map_from_camera: &Bound<'_, PyAny>,
    intrinsics: [f64; 4],
    bounds: (f64, f64),
    scale: f64,
    patches: Vec<(Bound<'_, PyAny>, f64)>,
) -> PyResult<Vec<SurfaceReading>> {
    let size = depth_2d_dims(depth)?.ok_or_else(|| PyValueError::new_err("expected a depth image"))?;
    let pose = valid_mat4(&read_f64_vec(map_from_camera)?)
        .ok_or_else(|| PyValueError::new_err("expected a calibrated camera pose"))?;
    let camera = SurfaceView { size, intrinsics, map_from_camera: pose, bounds, scale };
    let samples: Vec<_> = patches
        .into_iter()
        .map(|(points, margin)| {
            let xyz = read_f64_vec(&points)?;
            if xyz.len() % 3 != 0 {
                return Err(PyValueError::new_err("surface points must be XYZ triples"));
            }
            Ok((xyz, margin))
        })
        .collect::<PyResult<_>>()?;
    let (h, w) = size;
    Ok(dispatch_depth_roi!(py, depth, h, w, (0, h, 0, w), 1.0, getter => {
        samples.iter().map(|(points, margin)| camera.measure(points, *margin, &getter)).collect()
    }))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn depth_patch_p25(
    py: Python<'_>,
    depth: &Bound<'_, PyAny>,
    roi: (usize, usize, usize, usize),
    scale: f32,
    min_valid: usize,
) -> PyResult<Option<f64>> {
    let Some((h, w)) = depth_2d_dims(depth)? else {
        return Ok(None);
    };
    let (x0, y0, x1, y1) = roi;
    if x0 >= x1 || y0 >= y1 || x1 > w || y1 > h {
        return Ok(None);
    }
    Ok(dispatch_depth_roi!(py, depth, h, w, (y0, y1, x0, x1), 1.0, getter => {
        patch_p25(w, roi, getter, scale, min_valid)
    }))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (iu_c, iv_c, rad, depth_f32, fx, fy, cx, cy, map_from_camera, min_depth=0.35, max_depth=20.0, depth_scale=1.0))]
#[allow(clippy::too_many_arguments)]
pub fn project_patch_world_points(
    py: Python<'_>,
    iu_c: isize,
    iv_c: isize,
    rad: isize,
    depth_f32: &Bound<'_, PyAny>,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    map_from_camera: &Bound<'_, PyAny>,
    min_depth: f64,
    max_depth: f64,
    depth_scale: f64,
) -> PyResult<Py<PyAny>> {
    let mat_vals = read_f64_vec(map_from_camera)?;
    let Some(mat) = valid_mat4(&mat_vals) else {
        return make_f64_array2(py, 0, 3, &[]);
    };
    let Some((h, w)) = depth_2d_dims(depth_f32)? else {
        return make_f64_array2(py, 0, 3, &[]);
    };
    let x0 = (iu_c - rad).max(0).min(w as isize) as usize;
    let x1 = (iu_c + rad + 1).max(0).min(w as isize) as usize;
    let y0 = (iv_c - rad).max(0).min(h as isize) as usize;
    let y1 = (iv_c + rad + 1).max(0).min(h as isize) as usize;
    if x1 <= x0 || y1 <= y0 {
        return make_f64_array2(py, 0, 3, &[]);
    }
    let pts = dispatch_depth_roi!(py, depth_f32, h, w, (y0, y1, x0, x1), depth_scale, getter => {
        project_patch_world_core(
            iu_c, iv_c, rad, &getter, h, w, fx, fy, cx, cy, &mat, min_depth, max_depth,
        )
    });
    let n = pts.len();
    let mut flat = Vec::with_capacity(n * 3);
    for p in pts {
        flat.extend_from_slice(&p);
    }
    make_f64_array2(py, n, 3, &flat)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (u_norm, v_norm, depth_f32, fx, fy, cx, cy, map_from_camera, min_depth=0.35, max_depth=20.0, min_z=None, max_z=None, max_depth_iqr_m=Some(0.85), depth_scale=1.0))]
#[allow(clippy::too_many_arguments)]
pub fn project_visual_point_coords(
    py: Python<'_>,
    u_norm: f64,
    v_norm: f64,
    depth_f32: &Bound<'_, PyAny>,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    map_from_camera: &Bound<'_, PyAny>,
    min_depth: f64,
    max_depth: f64,
    min_z: Option<f64>,
    max_z: Option<f64>,
    max_depth_iqr_m: Option<f64>,
    depth_scale: f64,
) -> PyResult<Option<((f64, f64, f64), (i64, i64, i64, i64))>> {
    let mat_vals = read_f64_vec(map_from_camera)?;
    let Some(mat) = valid_mat4(&mat_vals) else {
        return Ok(None);
    };
    let Some((h, w)) = depth_2d_dims(depth_f32)? else {
        return Ok(None);
    };
    if h == 0
        || w == 0
        || !(u_norm.is_finite()
            && v_norm.is_finite()
            && fx.is_finite()
            && fy.is_finite()
            && cx.is_finite()
            && cy.is_finite()
            && fx > 0.0
            && fy > 0.0)
    {
        return Ok(None);
    }
    let u = u_norm.clamp(0.0, 1000.0) * 0.001 * ((w - 1) as f64);
    let v = v_norm.clamp(0.0, 1000.0) * 0.001 * ((h - 1) as f64);
    let iu = u.round_ties_even() as isize;
    let iv = v.round_ties_even() as isize;
    let ry0 = (iv - 48).max(0).min(h as isize) as usize;
    let ry1 = (iv + 19).max(0).min(h as isize) as usize;
    let rx0 = (iu - 18).max(0).min(w as isize) as usize;
    let rx1 = (iu + 19).max(0).min(w as isize) as usize;
    let res = dispatch_depth_roi!(py, depth_f32, h, w, (ry0, ry1, rx0, rx1), depth_scale, getter => {
        project_visual_point_core(
            u_norm,
            v_norm,
            &getter,
            h,
            w,
            fx,
            fy,
            cx,
            cy,
            &mat,
            min_depth,
            max_depth,
            min_z,
            max_z,
            max_depth_iqr_m,
        )
    });
    Ok(res.map(|(p, b)| ((p[0], p[1], p[2]), (b[0], b[1], b[2], b[3]))))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (x0, y0, x1, y1, depth_f32, fx, fy, cx, cy, map_from_camera, min_depth=0.35, max_depth=20.0, min_z=None, max_z=None, depth_scale=1.0))]
#[allow(clippy::too_many_arguments)]
pub fn project_bbox_target_coords(
    py: Python<'_>,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    depth_f32: &Bound<'_, PyAny>,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    map_from_camera: &Bound<'_, PyAny>,
    min_depth: f64,
    max_depth: f64,
    min_z: Option<f64>,
    max_z: Option<f64>,
    depth_scale: f64,
) -> PyResult<Option<((f64, f64, f64), (i64, i64, i64, i64))>> {
    let mat_vals = read_f64_vec(map_from_camera)?;
    let Some(mat) = valid_mat4(&mat_vals) else {
        return Ok(None);
    };
    let Some((h, w)) = depth_2d_dims(depth_f32)? else {
        return Ok(None);
    };
    if h == 0
        || w == 0
        || ![x0, y0, x1, y1].iter().all(|v| v.is_finite())
        || !(fx.is_finite()
            && fy.is_finite()
            && cx.is_finite()
            && cy.is_finite()
            && fx > 0.0
            && fy > 0.0)
    {
        return Ok(None);
    }
    let bx0 = (x0.round_ties_even() as isize).max(0);
    let by0 = (y0.round_ties_even() as isize).max(0);
    let bx1 = (x1.round_ties_even() as isize).min(w as isize);
    let by1 = (y1.round_ties_even() as isize).min(h as isize);
    let bw = bx1 - bx0;
    let bh = by1 - by0;
    if bw < 4 || bh < 4 {
        return Ok(None);
    }
    let ix0 = if bw >= 8 { bx0.max((bx0 as f64 + 0.15 * bw as f64).round_ties_even() as isize) } else { bx0 } as usize;
    let ix1 = if bw >= 8 { bx1.min((bx1 as f64 - 0.15 * bw as f64).round_ties_even() as isize) } else { bx1 } as usize;
    let iy0 = if bh >= 8 { by0.max((by0 as f64 + 0.15 * bh as f64).round_ties_even() as isize) } else { by0 } as usize;
    let iy1 = if bh >= 8 { by1.min((by1 as f64 - 0.15 * bh as f64).round_ties_even() as isize) } else { by1 } as usize;
    if ix1 <= ix0 || iy1 <= iy0 {
        return Ok(None);
    }
    let res = dispatch_depth_roi!(py, depth_f32, h, w, (iy0, iy1, ix0, ix1), depth_scale, getter => {
        project_bbox_target_core(
            [x0, y0, x1, y1],
            &getter,
            h,
            w,
            fx,
            fy,
            cx,
            cy,
            &mat,
            min_depth,
            max_depth,
            min_z,
            max_z,
        )
    });
    Ok(res.map(|(p, b)| ((p[0], p[1], p[2]), (b[0], b[1], b[2], b[3]))))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (raw_vals, visible_cells, rx, ry, rz, ryaw, map_from_camera=None, intrinsics=None, max_candidates=6))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn project_view_candidates(
    raw_vals: &Bound<'_, PyAny>,
    visible_cells: Vec<i64>,
    rx: f64,
    ry: f64,
    rz: f64,
    ryaw: f64,
    map_from_camera: Option<&Bound<'_, PyAny>>,
    intrinsics: Option<[f64; 6]>,
    max_candidates: usize,
) -> PyResult<Vec<(String, f64, f64, f64, f64, f64, i64, f64, f64, String, Option<(i64, i64)>, f64)>> {
    let vals = read_f64_vec(raw_vals)?;
    let cam_from_map = match map_from_camera {
        Some(obj) if !obj.is_none() => {
            let m = read_f64_vec(obj)?;
            valid_mat4(&m).and_then(|arr| invert_4x4(&arr))
        }
        _ => None,
    };
    let rows = project_view_candidates_core(
        &vals,
        &visible_cells,
        [rx, ry, rz, ryaw],
        cam_from_map.as_ref(),
        intrinsics,
        max_candidates,
    );
    Ok(rows
        .into_iter()
        .map(|r| (r.0.to_string(), r.1, r.2, r.3, r.4, r.5, r.6, r.7, r.8, r.9.to_owned(), r.10, r.11))
        .collect())
}

fn backproject_rect_5x5<D: Fn(usize) -> f64>(
    depth_at: &D,
    h: usize,
    w: usize,
    rect: [isize; 4],
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    mat: &[f64; 16],
    scale: f64,
) -> Option<Vec<[f64; 3]>> {
    let [x0, y0, x1, y1] = rect;
    if x0 < 0 || y0 < 0 || x1 < x0 || y1 < y0 || (x1 as usize) >= w || (y1 as usize) >= h {
        return None;
    }
    let mut us = [0usize; 5];
    let mut vs = [0usize; 5];
    for k in 0..5 {
        let frac = (k as f64) * 0.25;
        us[k] = ((x0 as f64) + frac * ((x1 - x0) as f64)).round_ties_even() as usize;
        vs[k] = ((y0 as f64) + frac * ((y1 - y0) as f64)).round_ties_even() as usize;
    }
    let mut uniq_u: Vec<usize> = us.to_vec();
    uniq_u.sort_unstable();
    uniq_u.dedup();
    let mut uniq_v: Vec<usize> = vs.to_vec();
    uniq_v.sort_unstable();
    uniq_v.dedup();

    let inv_fx = 1.0 / fx;
    let inv_fy = 1.0 / fy;
    let mut world = Vec::with_capacity(uniq_v.len() * uniq_u.len());
    for &vv in &uniq_v {
        let row_off = vv * w;
        let ry = ((vv as f64) - cy) * inv_fy;
        for &uu in &uniq_u {
            let z = depth_at(row_off + uu) * scale;
            if z.is_finite() && z > 0.0 {
                let px = ((uu as f64) - cx) * inv_fx * z;
                let py = ry * z;
                world.push([
                    px * mat[0] + py * mat[1] + z * mat[2] + mat[3],
                    px * mat[4] + py * mat[5] + z * mat[6] + mat[7],
                    px * mat[8] + py * mat[9] + z * mat[10] + mat[11],
                ]);
            }
        }
    }
    Some(world)
}

#[allow(clippy::type_complexity)]
pub fn sample_surface_patches_core<D: Fn(usize) -> f64>(
    depth_at: &D,
    h: usize,
    w: usize,
    scale: f64,
    intrinsics: [f64; 4],
    mat: &[f64; 16],
    bounds: (f64, f64),
    boxes: &[[i64; 4]],
) -> Vec<Option<(Vec<[f64; 3]>, Vec<[f64; 3]>, f64)>> {
    let [fx, fy, cx, cy] = intrinsics;
    if h == 0 || w == 0 || fx <= 0.0 || fy <= 0.0 {
        return vec![None; boxes.len()];
    }
    let (lo, hi) = bounds;
    let cam_t = [mat[3], mat[7], mat[11]];
    let cam_fwd = [mat[2], mat[6], mat[10]];
    let mut out = Vec::with_capacity(boxes.len());

    for &b in boxes {
        let [x, y, right, bottom] = [b[0] as isize, b[1] as isize, b[2] as isize, b[3] as isize];
        let bw = right - x;
        let bh = bottom - y;
        let left = ((x as f64) + (bw as f64) / 3.0).round_ties_even() as isize;
        let right_c = ((x as f64) + (2.0 * bw as f64) / 3.0).round_ties_even() as isize;
        let top = ((y as f64) + (bh as f64) / 3.0).round_ties_even() as isize;
        let end = ((y as f64) + (2.0 * bh as f64) / 3.0).round_ties_even() as isize;

        let Some(mut points) = backproject_rect_5x5(
            depth_at, h, w, [left, top, right_c, end], fx, fy, cx, cy, mat, scale,
        ) else {
            out.push(None);
            continue;
        };
        let raw_len = points.len();
        if raw_len == 0 {
            out.push(None);
            continue;
        }
        let mut zs = Vec::with_capacity(raw_len);
        for pt in &points {
            let zv = (pt[0] - cam_t[0]) * cam_fwd[0]
                + (pt[1] - cam_t[1]) * cam_fwd[1]
                + (pt[2] - cam_t[2]) * cam_fwd[2];
            zs.push(zv);
        }
        let mut z_sorted = zs.clone();
        z_sorted.sort_by(f64::total_cmp);
        let z_fg = z_sorted[raw_len / 4];
        let bg_cutoff = z_fg + (2.0 * (0.05 + 0.02 * z_fg)).max(0.10);
        let fg_count = zs.iter().filter(|&&zv| zv <= bg_cutoff).count();
        if fg_count >= 12 && fg_count < raw_len {
            let mut fg_pts = Vec::with_capacity(fg_count);
            let mut fg_zs = Vec::with_capacity(fg_count);
            for (pt, zv) in points.into_iter().zip(zs.into_iter()) {
                if zv <= bg_cutoff {
                    fg_pts.push(pt);
                    fg_zs.push(zv);
                }
            }
            points = fg_pts;
            zs = fg_zs;
        }
        let z_min = zs.iter().copied().fold(f64::INFINITY, f64::min);
        let z_max = zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if z_min < lo || z_max > hi {
            out.push(None);
            continue;
        }

        let mut nearby = Vec::new();
        if raw_len == 25 {
            let candidates = [
                [
                    left,
                    ((bottom as f64) + (bh as f64) * 0.15).round_ties_even() as isize,
                    right_c,
                    ((bottom as f64) + (bh as f64) * 0.45).round_ties_even() as isize,
                ],
                [left - bw, top, right_c - bw, end],
                [left + bw, top, right_c + bw, end],
            ];
            for cand in candidates {
                if let Some(patch) =
                    backproject_rect_5x5(depth_at, h, w, cand, fx, fy, cx, cy, mat, scale)
                {
                    if patch.len() == 25 {
                        nearby = patch;
                        break;
                    }
                }
            }
        }

        let margin = 0.05 + 0.02 * median_f64(&mut zs);
        out.push(Some((points, nearby, margin)));
    }
    out
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::type_complexity)]
pub fn sample_surface_patches<'py>(
    py: Python<'py>,
    depth: &Bound<'py, PyAny>,
    scale: f64,
    intrinsics: [f64; 4],
    map_from_camera: &Bound<'py, PyAny>,
    bounds: (f64, f64),
    boxes: Vec<[i64; 4]>,
) -> PyResult<Vec<Option<(Py<PyAny>, Py<PyAny>, f64)>>> {
    if boxes.is_empty() {
        return Ok(Vec::new());
    }
    let Some((h, w)) = depth_2d_dims(depth)? else {
        return Ok((0..boxes.len()).map(|_| None).collect());
    };
    let pose = valid_mat4(&read_f64_vec(map_from_camera)?)
        .ok_or_else(|| PyValueError::new_err("expected a calibrated camera pose"))?;
    let raw = dispatch_depth_roi!(py, depth, h, w, (0, h, 0, w), 1.0, getter => {
        sample_surface_patches_core(&getter, h, w, scale, intrinsics, &pose, bounds, &boxes)
    });
    let mut out = Vec::with_capacity(raw.len());
    for item in raw {
        match item {
            None => out.push(None),
            Some((pts, nearby, margin)) => {
                let mut p_flat = Vec::with_capacity(pts.len() * 3);
                for p in &pts {
                    p_flat.extend_from_slice(p);
                }
                let mut n_flat = Vec::with_capacity(nearby.len() * 3);
                for p in &nearby {
                    n_flat.extend_from_slice(p);
                }
                let p_arr = make_f64_array2(py, pts.len(), 3, &p_flat)?;
                let n_arr = make_f64_array2(py, nearby.len(), 3, &n_flat)?;
                out.push(Some((p_arr, n_arr, margin)));
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn surface_depth_evidence() {
        let view = SurfaceView {
            size: (1, 4),
            intrinsics: [1.0, 1.0, 0.0, 0.0],
            map_from_camera: [1., 0., 0., 1., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.],
            bounds: (0.25, 3.0),
            scale: 0.001,
        };
        let points = [1., 0., 1., 2., 0., 1., 3., 0., 1., 4., 0., 1., 5., 0., 1., 1., 0., -1.];
        let (counts, delta, rect) = view.measure(&points, 0.02, &|i| [1000., 500., 1500., 0.][i]);
        assert_eq!(rect, Some([0, 0, 4, 1]));
        assert_eq!(view.measure(&points[12..], 0.02, &|_| unreachable!()).2, None);
        assert_eq!(counts, [1, 1, 1, 1, 2]);
        assert_eq!(delta, Some((-0.5, 0.5)));
    }

    #[test]
    fn verification_depth_quartile() {
        let depth = [0.0, 1000.0, 3000.0, 9.0, 0.0, f64::NAN, 2000.0, 4000.0];
        let sample = |i: usize| depth[i];
        let roi = (1, 0, 4, 2);
        assert_eq!(patch_p25(4, roi, sample, 0.001, 4), Some(1.75));
        assert_eq!(patch_p25(4, roi, sample, 0.001, 5), None);
    }

    #[test]
    fn visual_point_rejects_mixed_bleed_and_isolates_foreground() {
        let (h, w) = (480usize, 640usize);
        let mat = [
            0.0, 0.0, 1.0, 0.0,
            -1.0, 0.0, 0.0, 0.0,
            0.0, -1.0, 0.0, 0.5,
            0.0, 0.0, 0.0, 1.0,
        ];
        // Clean 3.0m wall
        let clean = vec![3.0_f64; h * w];
        let res = project_visual_point_core(
            500.0, 500.0, &|i| clean[i], h, w, 520.0, 520.0, 320.0, 240.0, &mat, 0.35, 20.0, None, None, Some(0.85),
        )
        .unwrap();
        assert!((res.0[0] - 3.0).abs() < 0.05);

        // Foreground 2.4m patch inside 9.0m background
        let mut fg_bg = vec![9.0_f64; h * w];
        for y in 236..245 {
            for x in 316..325 {
                fg_bg[y * w + x] = 2.4;
            }
        }
        let fg_res = project_visual_point_core(
            500.0, 500.0, &|i| fg_bg[i], h, w, 520.0, 520.0, 320.0, 240.0, &mat, 0.35, 20.0, None, None, Some(0.6),
        )
        .unwrap();
        assert!((fg_res.0[0] - 2.4).abs() < 0.1);

        let inv = invert_4x4(&mat).unwrap();
        let proj = project_view_candidates_core(
            &[4.0, 1.0, 0.5, 0.1, 4.1, 30.0, 0.7, 4.0, -1.0, 0.5, -0.1, 4.2, 25.0, 0.5],
            &[40, 25],
            [0.0, 0.0, 0.5, 0.0],
            Some(&inv),
            Some([500.0, 500.0, 320.0, 240.0, 640.0, 480.0]),
            6,
        );
        assert_eq!(proj.len(), 2);
        assert_eq!(proj[0].0, 'A');
        assert!(proj[0].10.unwrap().0 < proj[1].10.unwrap().0);
    }

    #[test]
    fn slender_bbox_isolates_foreground_and_ignores_sparse_noise() {
        let (h, w) = (480usize, 640usize);
        let mat = [
            0.0, 0.0, 1.0, 0.0,
            -1.0, 0.0, 0.0, 0.0,
            0.0, -1.0, 0.0, 0.5,
            0.0, 0.0, 0.0, 1.0,
        ];
        // 14% slender foreground (14 rows of 100) at 2.0m against 5.5m back wall -> ~2.0m
        let mut slender = vec![5.5_f64; h * w];
        for y in 200..214 {
            for x in 270..370 {
                slender[y * w + x] = 2.0;
            }
        }
        let s_res = project_bbox_target_core(
            [250.0, 180.0, 390.0, 320.0],
            &|i| slender[i],
            h,
            w,
            520.0,
            520.0,
            320.0,
            240.0,
            &mat,
            0.35,
            20.0,
            None,
            None,
        )
        .unwrap();
        assert!((s_res.0[0] - 2.0).abs() < 0.05);

        // 2% stray noise at 1.2m on 4.5m wall -> stays near 4.5m
        let mut noisy = vec![4.5_f64; h * w];
        for y in 200..202 {
            for x in 270..370 {
                noisy[y * w + x] = 1.2;
            }
        }
        let n_res = project_bbox_target_core(
            [250.0, 180.0, 390.0, 320.0],
            &|i| noisy[i],
            h,
            w,
            520.0,
            520.0,
            320.0,
            240.0,
            &mat,
            0.35,
            20.0,
            None,
            None,
        )
        .unwrap();
        assert!((n_res.0[0] - 4.5).abs() < 0.05);
    }

    #[test]
    fn sample_surface_patches_extracts_target_and_nearby() {
        let (h, w) = (240usize, 320usize);
        let depth = vec![2.0_f64; h * w];
        let mat = [
            0.0, 0.0, 1.0, 0.0,
            -1.0, 0.0, 0.0, 0.0,
            0.0, -1.0, 0.0, 0.87,
            0.0, 0.0, 0.0, 1.0,
        ];
        let res = sample_surface_patches_core(
            &|i| depth[i],
            h,
            w,
            1.0,
            [260.0, 260.0, 160.0, 120.0],
            &mat,
            (0.25, 5.0),
            &[[114, 94, 146, 140], [10, 220, 40, 238]],
        );
        let (pts, nearby, margin) = res[0].as_ref().expect("in-bounds cup box must sample");
        assert_eq!(pts.len(), 25);
        assert_eq!(nearby.len(), 25);
        assert!((margin - (0.05 + 0.02 * 2.0)).abs() < 1e-9);
        assert_eq!(res.len(), 2);
    }

    #[test]
    fn surface_downward_support_grazing_clears() {
        // Clean orthonormal frame: right=(1,0,0), down=(0,-0.35,-cos_a), fwd=(0,cos_a,-0.35)
        let cos_a = (1.0 - 0.35_f64 * 0.35).sqrt();
        let pose = [
            1.0, 0.0, 0.0, 0.0,
            0.0, -0.35, cos_a, 0.0,
            0.0, -cos_a, -0.35, 1.20,
            0.0, 0.0, 0.0, 1.0,
        ];
        let (h, w) = (10usize, 10usize);
        let fx = 100.0;
        let fy = 100.0;
        let cx = 5.0;
        let cy = 5.0;
        let view = SurfaceView {
            size: (h, w),
            intrinsics: [fx, fy, cx, cy],
            map_from_camera: pose,
            bounds: (0.2, 8.0),
            scale: 1.0,
        };
        // Construct 25 points (5 columns x 5 heights z in [0.76..0.88]) at fixed camera depth z_cam = 1.50.
        let mut pts = Vec::with_capacity(25 * 3);
        let mut depth_through = vec![1.90_f64; h * w];
        for r in 0..5 {
            let v_c = (r as f64) - 2.0; // offsets in optical Y
            for c in 0..5 {
                let u_c = (c as f64) - 2.0;
                let xc = u_c * 1.50 / fx;
                let yc = v_c * 1.50 / fy;
                let zc = 1.50;
                let wx = pose[0] * xc + pose[1] * yc + pose[2] * zc + pose[3];
                let wy = pose[4] * xc + pose[5] * yc + pose[6] * zc + pose[7];
                let wz = pose[8] * xc + pose[9] * yc + pose[10] * zc + pose[11];
                pts.extend_from_slice(&[wx, wy, wz]);
                if r == 4 {
                    // Bottom row hits receding desk surface at delta = +0.05 (< margin 0.08, > 0.015).
                    let iu = ((fx * xc + cx * zc) / zc).round_ties_even() as usize;
                    let iv = ((fy * yc + cy * zc) / zc).round_ties_even() as usize;
                    depth_through[iv * w + iu] = 1.55;
                }
            }
        }
        let (counts, delta, _) = view.measure(&pts, 0.08, &|i| depth_through[i]);
        assert_eq!(counts, [0, 0, 25, 0, 0]);
        assert!((delta.unwrap().0 - 0.40).abs() < 1e-6);

        // Shorter replacement object touching same front face (delta = 0.0 in bottom row) must NOT clear.
        let mut depth_short = depth_through.clone();
        for c in 0..5 {
            let xc = ((c as f64) - 2.0) * 1.50 / fx;
            let yc = 2.0 * 1.50 / fy;
            let zc = 1.50;
            let iu = ((fx * xc + cx * zc) / zc).round_ties_even() as usize;
            let iv = ((fy * yc + cy * zc) / zc).round_ties_even() as usize;
            depth_short[iv * w + iu] = 1.50;
        }
        let (counts_short, _, _) = view.measure(&pts, 0.08, &|i| depth_short[i]);
        assert_eq!(counts_short, [5, 0, 20, 0, 0]);

        // Partial foreground occlusion must NOT clear.
        let mut depth_blk = depth_through;
        depth_blk[5 * w + 5] = 0.90;
        let (counts_blk, _, _) = view.measure(&pts, 0.08, &|i| depth_blk[i]);
        assert_eq!(counts_blk[1], 1);
        assert_eq!(counts_blk[0], 5);
    }

    #[test]
    fn sample_surface_strips_background_bleed() {
        let (h, w) = (240usize, 320usize);
        let mut depth = vec![1.45_f64; h * w];
        // Box (90, 90, 180, 180) has center-third rect [120, 120, 150, 150]; set 4 columns to 1.10m
        // and leave rightmost edge column (u=150) at 1.45m desk background.
        for y in 90..180 {
            for x in 90..149 {
                depth[y * w + x] = 1.10;
            }
        }
        let mat = [
            0.0, 0.0, 1.0, 0.0,
            -1.0, 0.0, 0.0, 0.0,
            0.0, -1.0, 0.0, 0.87,
            0.0, 0.0, 0.0, 1.0,
        ];
        let res = sample_surface_patches_core(
            &|i| depth[i],
            h,
            w,
            1.0,
            [260.0, 260.0, 160.0, 120.0],
            &mat,
            (0.25, 5.0),
            &[[90, 90, 180, 180]],
        );
        let (pts, nearby, margin) = res[0].as_ref().expect("sampled surface");
        assert_eq!(pts.len(), 20);
        assert_eq!(nearby.len(), 25);
        assert!((margin - (0.05 + 0.02 * 1.10)).abs() < 1e-9);
    }

    // Reject NaN VLM coordinates, bboxes, and intrinsics instead of clamping to pixel (0, 0).
    #[test]
    fn rejects_nonfinite_grounding() {
        let (h, w) = (64usize, 64usize);
        let depth = vec![2.0_f64; h * w];
        let mat = [
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ];
        assert!(project_visual_point_core(
            f64::NAN, 500.0, &|i| depth[i], h, w, 100.0, 100.0, 32.0, 32.0, &mat, 0.2, 8.0,
            None, None, None,
        )
        .is_none());
        assert!(project_visual_point_core(
            500.0, 500.0, &|i| depth[i], h, w, f64::NAN, 100.0, 32.0, 32.0, &mat, 0.2, 8.0,
            None, None, None,
        )
        .is_none());
        assert!(project_bbox_target_core(
            [f64::NAN, 10.0, 50.0, 50.0], &|i| depth[i], h, w, 100.0, 100.0, 32.0, 32.0, &mat,
            0.2, 8.0, None, None,
        )
        .is_none());
    }

    // Reject <3% sparse glass glints and isolate foreground cluster in patch_p25.
    #[test]
    fn patch_p25_rejects_glints_and_isolates_fg() {
        let (h, w) = (480usize, 640usize);
        let mut glass = vec![0.0_f64; h * w];
        for (dy, dx) in [(0, 0), (3, 4), (-2, 5), (10, -8)] {
            glass[(240 + dy) as usize * w + (320 + dx) as usize] = 0.42;
            glass[(260 + dy) as usize * w + (340 + dx) as usize] = 8.90;
        }
        assert!(patch_p25(w, (100, 100, 540, 380), |i| glass[i], 1.0, 8).is_none());

        let mut mixed = vec![7.5_f64; 40 * 40];
        for y in 0..15 {
            for x in 0..20 {
                mixed[y * 40 + x] = 1.2;
            }
        }
        let d = patch_p25(40, (0, 0, 40, 40), |i| mixed[i], 1.0, 8).expect("foreground cluster");
        assert!((d - 1.2).abs() < 1e-5, "got {d}");
    }
}
