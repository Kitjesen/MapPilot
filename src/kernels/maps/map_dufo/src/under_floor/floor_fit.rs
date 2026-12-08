use crate::dufo::LtMapDufoPointXyzi;

use super::*;

/// Sensor height above the median of the lowest fifth of ring points. Robust
/// across a bundle (median over keyframes), not per single keyframe.
pub(super) fn raw_sensor_height(s: [f64; 3], world: &[LtMapDufoPointXyzi]) -> Option<f64> {
    let r_min_sq = RING_MIN_M * RING_MIN_M;
    let r_max_sq = RING_MAX_M * RING_MAX_M;
    let mut zs = Vec::with_capacity(512);
    for p in world {
        if !finite_pt(p) {
            continue;
        }
        let dx = p.x as f64 - s[0];
        let dy = p.y as f64 - s[1];
        let d2 = dx * dx + dy * dy;
        if d2 > r_min_sq && d2 < r_max_sq {
            zs.push(p.z as f64);
        }
    }
    if zs.len() < 2 * MIN_FLOOR_POINTS {
        return None;
    }
    let k = (zs.len() / 5) / 2;
    zs.select_nth_unstable_by(k, f64::total_cmp);
    let h = s[2] - zs[k];
    h.is_finite().then_some(h)
}

/// Least-squares floor plane around the expected height, refit on inliers.
/// Returns `None` where the keyframe does not stand on a broad planar floor.
pub(super) fn fit_floor(s: [f64; 3], expected: f64, world: &[LtMapDufoPointXyzi]) -> Option<FloorPlane> {
    if !expected.is_finite() {
        return None;
    }
    let r_min_sq = RING_MIN_M * RING_MIN_M;
    let r_max_sq = RING_MAX_M * RING_MAX_M;
    let mut seed = Vec::with_capacity(512);
    for p in world {
        if !finite_pt(p) {
            continue;
        }
        let (dx, dy, pz) = (p.x as f64 - s[0], p.y as f64 - s[1], p.z as f64);
        let d2 = dx * dx + dy * dy;
        if d2 > r_min_sq && d2 < r_max_sq && (pz - expected).abs() < SEED_BAND_M {
            seed.push([dx, dy, pz]);
        }
    }
    let (a, b, c) = solve_plane(&seed)?;
    let inliers: Vec<[f64; 3]> = seed
        .into_iter()
        .filter(|p| (p[2] - (a * p[0] + b * p[1] + c)).abs() < INLIER_BAND_M)
        .collect();
    let (a, b, c) = solve_plane(&inliers)?;
    let rms = (inliers
        .iter()
        .map(|p| (p[2] - (a * p[0] + b * p[1] + c)).powi(2))
        .sum::<f64>()
        / inliers.len() as f64)
        .sqrt();
    let tilt = a.hypot(b).atan();
    if !rms.is_finite()
        || !tilt.is_finite()
        || rms > MAX_FLOOR_RMS_M
        || (c - expected).abs() > MAX_FLOOR_OFFSET_M
        || tilt > MAX_FLOOR_TILT_RAD
    {
        return None;
    }
    Some(FloorPlane {
        sx: s[0],
        sy: s[1],
        a,
        b,
        c,
        tilt,
    })
}

/// z = a*x + b*y + c through local (sensor-relative) XY.
pub(super) fn solve_plane(pts: &[[f64; 3]]) -> Option<(f64, f64, f64)> {
    if pts.len() < MIN_FLOOR_POINTS {
        return None;
    }
    let (mut sxx, mut sxy, mut syy, mut sx, mut sy) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let (mut sxz, mut syz, mut sz) = (0.0, 0.0, 0.0);
    for p in pts {
        sxx += p[0] * p[0];
        sxy += p[0] * p[1];
        syy += p[1] * p[1];
        sx += p[0];
        sy += p[1];
        sxz += p[0] * p[2];
        syz += p[1] * p[2];
        sz += p[2];
    }
    let n = pts.len() as f64;
    let m = [[sxx, sxy, sx], [sxy, syy, sy], [sx, sy, n]];
    let r = [sxz, syz, sz];
    let det3 = |m: &[[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det3(&m);
    if !d.is_finite() || d.abs() < 1e-9 {
        return None;
    }
    let mut out = [0.0; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let mut mk = m;
        for row in 0..3 {
            mk[row][k] = r[row];
        }
        let val = det3(&mk) / d;
        if !val.is_finite() {
            return None;
        }
        *o = val;
    }
    Some((out[0], out[1], out[2]))
}

/// Returns `(removed, ref_floor_height)` for a below-floor candidate.
///
/// Re-anchors the floor height at the crossing so gentle floor slope or drift
/// across a large hall does not shift the slab intersection. On level-tilt
/// frames where the flat crossing misses floor evidence (e.g. a 1-3 deg sloped
/// hall), falls back to intersecting the fitted local floor plane.
pub(super) fn passes_through_slab(
    s: [f64; 3],
    p: [f64; 3],
    pl: &FloorPlane,
    ev: &FloorEvidence,
) -> (bool, f64) {
    let hf = pl.c;
    let mut from_plane = false;
    let mut anchored = crossing(s, p, hf)
        .and_then(|(fx0, fy0)| ev.local_height(fx0, fy0, hf).map(|h0| (fx0, fy0, h0)));
    if anchored.is_none() && pl.tilt <= LEVEL_TILT_RAD {
        if let Some((fxp, fyp, z_exp)) = plane_crossing(s, p, pl) {
            if (z_exp - hf).abs() <= MAX_PLANE_CROSS_SHIFT_M {
                anchored = ev.local_height(fxp, fyp, z_exp).map(|h0| (fxp, fyp, h0));
                from_plane = anchored.is_some();
            }
        }
    }
    let Some((fx0, fy0, mut h)) = anchored else {
        return (false, hf);
    };
    // On gentle slopes where observed floor at the *flat* crossing differs from
    // `hf`, secant-interpolate the ray/floor intersection and re-anchor once so
    // `h` matches the true crossing height rather than floating above/below it.
    // Skip when `anchored` came from `plane_crossing`, where the ray height is
    // already `z_exp` rather than `hf`.
    if !from_plane && (h - hf).abs() > 0.04 {
        let denom = s[2] - 2.0 * hf + h;
        if denom > 1e-6 {
            let ratio = (s[2] - hf) / denom;
            if (0.25..=2.0).contains(&ratio) {
                let fxs = s[0] + ratio * (fx0 - s[0]);
                let fys = s[1] + ratio * (fy0 - s[1]);
                let hs = hf + ratio * (h - hf);
                if let Some(h2) = ev.local_height(fxs, fys, hs) {
                    h = h2;
                }
            }
        }
    }
    if p[2] >= h - MARGIN_M {
        return (false, h);
    }
    let Some((fx, fy)) = crossing(s, p, h) else {
        return (false, h);
    };
    let (dx, dy) = (p[0] - fx, p[1] - fy);
    let dxy = dx.hypot(dy);
    if dxy < 1e-6 {
        return (false, h);
    }
    let slope = (h - p[2]) / dxy;
    let (ux, uy) = (dx / dxy, dy / dxy);

    // 1. Grazing slab-band check.
    let band = (SLAB_M / slope).min(dxy);
    if band >= SAMPLE_START_M + SAMPLE_STEP_M {
        let (mut samples, mut covered) = (0usize, 0usize);
        let mut d = SAMPLE_START_M;
        while d <= band + 1e-9 {
            samples += 1;
            if ev.solid(fx + d * ux, fy + d * uy, h - d * slope, h + HEIGHT_TOL_M) {
                covered += 1;
            }
            d += SAMPLE_STEP_M;
        }
        if samples >= MIN_SAMPLES && covered as f64 >= MIN_COVER * samples as f64 {
            return (true, h);
        }
    }

    // 2. Steep interior-floor check: 5x5 solid patch with surrounded-hole guard
    //    (plus outer-ring forward-corridor allowance for 13..30 deg specular rays).
    let allow_forward =
        band < SAMPLE_START_M + SAMPLE_STEP_M && slope <= MAX_STEEP_FWD_SLOPE;
    (
        ev.surrounded_interior(fx, fy, h, slope, ux, uy, allow_forward),
        h,
    )
}

/// XY where the sensor->point ray crosses horizontal height `z`.
pub(super) fn crossing(s: [f64; 3], p: [f64; 3], z: f64) -> Option<(f64, f64)> {
    if s[2] <= z || p[2] >= z {
        return None;
    }
    let t = (s[2] - z) / (s[2] - p[2]);
    Some((s[0] + t * (p[0] - s[0]), s[1] + t * (p[1] - s[1])))
}

/// Intersection of the sensor->point ray with the fitted floor plane `pl`.
pub(super) fn plane_crossing(s: [f64; 3], p: [f64; 3], pl: &FloorPlane) -> Option<(f64, f64, f64)> {
    if s[2] <= pl.c {
        return None;
    }
    let denom = (s[2] - p[2]) + pl.a * (p[0] - s[0]) + pl.b * (p[1] - s[1]);
    if !denom.is_finite() || denom.abs() < 1e-6 {
        return None;
    }
    let t = (s[2] - pl.c) / denom;
    if !(0.0 < t && t < 1.0) {
        return None;
    }
    let fx = s[0] + t * (p[0] - s[0]);
    let fy = s[1] + t * (p[1] - s[1]);
    Some((fx, fy, pl.z_at(fx, fy)))
}

