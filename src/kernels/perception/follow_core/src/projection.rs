//! Pure-Rust 2D-to-3D person depth projection with optional Brown-Conrady undistortion.

use crate::types::{CameraIntrinsics, DepthBuffer, Transform3D};

const PERSON_DEPTH_BIN_M: f64 = 0.12;
const PERSON_DEPTH_MAX_BINS: f64 = 100_000.0;
const PERSON_DEPTH_MIN_PIXELS: usize = 12;
const PERSON_DEPTH_MIN_FRACTION: f64 = 0.04;
const PERSON_DEPTH_ANCHOR_X: f64 = 0.50;
const PERSON_DEPTH_ANCHOR_Y: f64 = 0.35;
const PERSON_DEPTH_PATCH_HALF_WIDTH: f64 = 0.12;
const PERSON_DEPTH_PATCH_HALF_HEIGHT: f64 = 0.12;
const PERSON_DEPTH_SHOULDER_ANCHOR_Y: f64 = 0.15;
const PERSON_DEPTH_SHOULDER_HALF_HEIGHT: f64 = 0.07;
const PERSON_DEPTH_SHOULDER_MIN_FRACTION: f64 = 0.15;

pub fn median_f64(vals: &mut [f64]) -> f64 {
    vals.sort_unstable_by(f64::total_cmp);
    let n = vals.len();
    if n == 0 {
        return 0.0;
    }
    if n % 2 == 1 {
        vals[n / 2]
    } else {
        0.5 * (vals[n / 2 - 1] + vals[n / 2])
    }
}

/// Iterative Brown-Conrady inverse distortion matching `cv2.undistortPoints` normalized coordinates.
pub fn undistort_normalized_ray(u: f64, v: f64, k: &CameraIntrinsics) -> [f64; 2] {
    let x0 = (u - k.cx) / k.fx;
    let y0 = (v - k.cy) / k.fy;
    if !k.has_distortion() {
        return [x0, y0];
    }
    let [k1, k2, p1, p2, k3] = k.dist;
    let mut x = x0;
    let mut y = y0;
    for _ in 0..5 {
        let r2 = x * x + y * y;
        let radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
        if !radial.is_finite() || radial.abs() < 1e-12 {
            return [f64::NAN, f64::NAN];
        }
        let dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (x0 - dx) / radial;
        y = (y0 - dy) / radial;
    }
    [x, y]
}

fn anchor_patch(
    [x1, y1, box_w, box_h]: [usize; 4],
    [w, h]: [usize; 2],
    anchor_y: f64,
    half_height: f64,
) -> Option<([f64; 2], usize, usize, usize, usize)> {
    let anchor_u = x1 as f64 + PERSON_DEPTH_ANCHOR_X * box_w as f64;
    let anchor_v = y1 as f64 + anchor_y * box_h as f64;
    let half_w = (((box_w as f64) * PERSON_DEPTH_PATCH_HALF_WIDTH).round_ties_even() as isize).max(2);
    let half_h = (((box_h as f64) * half_height).round_ties_even() as isize).max(2);
    let cu = anchor_u.round_ties_even() as isize;
    let cv = anchor_v.round_ties_even() as isize;
    let px1 = (cu - half_w).max(0) as usize;
    let px2 = ((cu + half_w + 1).max(0) as usize).min(w);
    let py1 = (cv - half_h).max(0) as usize;
    let py2 = ((cv + half_h + 1).max(0) as usize).min(h);
    if px2 <= px1 || py2 <= py1 {
        return None;
    }
    Some(([anchor_u, anchor_v], px1, px2, py1, py2))
}

fn histogram_layers(depths: &[f64], min_depth: f64, max_depth: f64, first_only: bool) -> Vec<(f64, f64)> {
    if depths.len() < PERSON_DEPTH_MIN_PIXELS {
        return Vec::new();
    }
    let span = max_depth - min_depth;
    if !span.is_finite() || span <= 0.0 {
        return Vec::new();
    }
    let bins_f = (span / PERSON_DEPTH_BIN_M).ceil().max(1.0);
    if !bins_f.is_finite() || bins_f > PERSON_DEPTH_MAX_BINS {
        return Vec::new();
    }
    let bin_count = bins_f as usize;
    let step = span / bin_count as f64;
    let inv_span = (bin_count as f64) / span;
    let required = (PERSON_DEPTH_MIN_PIXELS as i64)
        .max(((depths.len() as f64) * PERSON_DEPTH_MIN_FRACTION).ceil() as i64);

    let mut bounds = Vec::new();
    let edge_at = |k: usize| -> f64 {
        if k >= bin_count {
            max_depth
        } else {
            min_depth + (k as f64) * step
        }
    };

    if bin_count <= 64 {
        let mut edges = [0.0_f64; 65];
        for (k, edge) in edges[..bin_count].iter_mut().enumerate() {
            *edge = min_depth + (k as f64) * step;
        }
        edges[bin_count] = max_depth;
        let mut counts = [0i64; 64];
        for &d in depths {
            let mut idx = (((d - min_depth) * inv_span).floor() as isize).clamp(0, (bin_count - 1) as isize) as usize;
            while idx > 0 && d < edges[idx] {
                idx -= 1;
            }
            while idx + 1 < bin_count && d >= edges[idx + 1] {
                idx += 1;
            }
            counts[idx] += 1;
        }
        let mut full = [0i64; 66];
        for i in 0..bin_count {
            let c = counts[i];
            full[i] += c;
            full[i + 1] += c;
            full[i + 2] += c;
        }
        let out_len = bin_count.max(3);
        let start = (bin_count + 2 - out_len) / 2;
        let support = &full[start..start + out_len];
        let mut prev: Option<usize> = None;
        for (seed, &sup) in support.iter().enumerate() {
            if sup < required || prev.is_some_and(|p| seed <= p + 2) {
                continue;
            }
            let mut peak = seed;
            while peak + 1 < bin_count
                && (support[peak + 1] > support[peak]
                    || (support[peak + 1] == support[peak] && counts[peak + 1] > counts[peak]))
            {
                peak += 1;
            }
            if prev.is_some_and(|p| peak <= p + 2) {
                continue;
            }
            prev = Some(peak);
            let lo = edges[peak.saturating_sub(1).min(bin_count)];
            let hi = edges[(peak + 2).min(bin_count)];
            if depths.iter().filter(|&&d| d >= lo && d <= hi).count() as i64 >= required {
                bounds.push((lo, hi));
                if first_only {
                    break;
                }
            }
        }
        return bounds;
    }

    let mut counts = vec![0i64; bin_count];
    for &d in depths {
        let mut idx = (((d - min_depth) * inv_span).floor() as isize).clamp(0, (bin_count - 1) as isize) as usize;
        while idx > 0 && d < edge_at(idx) {
            idx -= 1;
        }
        while idx + 1 < bin_count && d >= edge_at(idx + 1) {
            idx += 1;
        }
        counts[idx] += 1;
    }

    let mut full = vec![0i64; bin_count + 2];
    for (i, &c) in counts.iter().enumerate() {
        full[i] += c;
        full[i + 1] += c;
        full[i + 2] += c;
    }
    let out_len = bin_count.max(3);
    let start = (full.len() - out_len) / 2;
    let support = &full[start..start + out_len];

    let mut prev: Option<usize> = None;
    for (seed, &sup) in support.iter().enumerate() {
        if sup < required || prev.is_some_and(|p| seed <= p + 2) {
            continue;
        }
        let mut peak = seed;
        while peak + 1 < bin_count
            && (support[peak + 1] > support[peak]
                || (support[peak + 1] == support[peak] && counts[peak + 1] > counts[peak]))
        {
            peak += 1;
        }
        if prev.is_some_and(|p| peak <= p + 2) {
            continue;
        }
        prev = Some(peak);
        let lo = edge_at(peak.saturating_sub(1).min(bin_count));
        let hi = edge_at((peak + 2).min(bin_count));
        if depths.iter().filter(|&&d| d >= lo && d <= hi).count() as i64 >= required {
            bounds.push((lo, hi));
            if first_only {
                break;
            }
        }
    }
    bounds
}

fn patch_valid_depths(depth: &DepthBuffer, x1: usize, x2: usize, y1: usize, y2: usize) -> Vec<f64> {
    let mut out = Vec::with_capacity((x2 - x1) * (y2 - y1));
    for r in y1..y2 {
        for c in x1..x2 {
            if let Some(d) = depth.depth_m_at(r, c) {
                out.push(d);
            }
        }
    }
    out
}

pub fn person_depth_sample(depth: &DepthBuffer, bbox: [f64; 4]) -> Option<[f64; 3]> {
    if !bbox.iter().all(|v| v.is_finite()) || depth.width == 0 || depth.height == 0 {
        return None;
    }
    let w = depth.width as usize;
    let h = depth.height as usize;
    let x1 = bbox[0].floor().clamp(0.0, w as f64) as usize;
    let y1 = bbox[1].floor().clamp(0.0, h as f64) as usize;
    let x2 = bbox[2].ceil().clamp(0.0, w as f64) as usize;
    let y2 = bbox[3].ceil().clamp(0.0, h as f64) as usize;
    if x2 <= x1 || y2 <= y1 {
        return None;
    }
    let bw = x2 - x1;
    let bh = y2 - y1;
    let (torso_anchor, tx1, tx2, ty1, ty2) = anchor_patch(
        [x1, y1, bw, bh],
        [w, h],
        PERSON_DEPTH_ANCHOR_Y,
        PERSON_DEPTH_PATCH_HALF_HEIGHT,
    )?;
    if (tx2 - tx1) * (ty2 - ty1) < PERSON_DEPTH_MIN_PIXELS {
        return None;
    }
    let [min_d, max_d] = depth.range_m;
    let torso_valid = patch_valid_depths(depth, tx1, tx2, ty1, ty2);
    let torso_bounds = histogram_layers(&torso_valid, min_d, max_d, false);
    if torso_bounds.is_empty() {
        return None;
    }

    let shoulder = anchor_patch(
        [x1, y1, bw, bh],
        [w, h],
        PERSON_DEPTH_SHOULDER_ANCHOR_Y,
        PERSON_DEPTH_SHOULDER_HALF_HEIGHT,
    );
    let shoulder_depths = shoulder.and_then(|(_, sx1, sx2, sy1, sy2)| {
        if (sx2 - sx1) * (sy2 - sy1) < PERSON_DEPTH_MIN_PIXELS {
            return None;
        }
        let sd = patch_valid_depths(depth, sx1, sx2, sy1, sy2);
        (sd.len() >= PERSON_DEPTH_MIN_PIXELS).then_some(sd)
    });

    let Some(ref s_depths) = shoulder_depths else {
        let (lo, hi) = torso_bounds[0];
        let mut layer: Vec<f64> = torso_valid.into_iter().filter(|&d| d >= lo && d <= hi).collect();
        return Some([torso_anchor[0], torso_anchor[1], median_f64(&mut layer)]);
    };

    let shoulder_req = (PERSON_DEPTH_MIN_PIXELS / 2)
        .max(((s_depths.len() as f64) * PERSON_DEPTH_SHOULDER_MIN_FRACTION).ceil() as usize);
    for (t_lo, t_hi) in torso_bounds {
        let mut layer: Vec<f64> = torso_valid
            .iter()
            .copied()
            .filter(|&d| d >= t_lo && d <= t_hi)
            .collect();
        let l_min = layer.iter().copied().fold(f64::INFINITY, f64::min);
        let l_max = layer.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let band_lo = l_min - PERSON_DEPTH_BIN_M;
        let band_hi = l_max + PERSON_DEPTH_BIN_M;
        if s_depths.iter().filter(|&&d| d >= band_lo && d <= band_hi).count() >= shoulder_req {
            return Some([torso_anchor[0], torso_anchor[1], median_f64(&mut layer)]);
        }
    }

    let (shoulder_anchor, _, _, _, _) = shoulder?;
    let s_bounds = histogram_layers(s_depths, min_d, max_d, true);
    let &(s_lo, s_hi) = s_bounds.first()?;
    let mut s_layer: Vec<f64> = s_depths
        .iter()
        .copied()
        .filter(|&d| d >= s_lo && d <= s_hi)
        .collect();
    Some([shoulder_anchor[0], shoulder_anchor[1], median_f64(&mut s_layer)])
}

pub fn project_person_3d(
    bbox: [f64; 4],
    depth: &DepthBuffer,
    intrinsics: &CameraIntrinsics,
    map_from_camera: Option<&Transform3D>,
) -> Option<[f64; 3]> {
    if !(intrinsics.fx.is_finite()
        && intrinsics.fy.is_finite()
        && intrinsics.cx.is_finite()
        && intrinsics.cy.is_finite()
        && intrinsics.fx > 0.0
        && intrinsics.fy > 0.0)
    {
        return None;
    }
    let [u, v, z] = person_depth_sample(depth, bbox)?;
    let [rx, ry] = undistort_normalized_ray(u, v, intrinsics);
    let cam = [rx * z, ry * z, z];
    if !cam.iter().all(|v| v.is_finite()) {
        return None;
    }
    match map_from_camera {
        None => Some(cam),
        Some(tf) => {
            let wx = tf[0][0] * cam[0] + tf[0][1] * cam[1] + tf[0][2] * cam[2] + tf[0][3];
            let wy = tf[1][0] * cam[0] + tf[1][1] * cam[1] + tf[1][2] * cam[2] + tf[1][3];
            let wz = tf[2][0] * cam[0] + tf[2][1] * cam[1] + tf[2][2] * cam[2] + tf[2][3];
            (wx.is_finite() && wy.is_finite() && wz.is_finite()).then_some([wx, wy, wz])
        }
    }
}
