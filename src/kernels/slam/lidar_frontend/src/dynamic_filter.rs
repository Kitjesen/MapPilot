#![forbid(unsafe_code)]

//! Lightweight M-detector-style spherical visibility dynamic point filter.
//!
//! Maintains a small ring buffer of recent world-aligned spherical depth images
//! (`2 deg x 2 deg` bins over `360 deg` azimuth and `[-26 deg, +64 deg)` elevation)
//! centered at each accepted scan's LiDAR origin. A downsampled scan point is
//! classified as dynamic when at least `MIN_DYNAMIC_VOTES` prior scans saw dense
//! background returns strictly behind it across a `3x3` angular neighborhood
//! (`r + margin < min_bg_3x3`), matching HKU-MaRS M-detector Case 1 while protecting
//! thin poles, flat floors, newly disoccluded static objects, and pose jumps.

use std::f32::consts::{FRAC_PI_2, PI};

use crate::deskew::{LtSlamExtrinsic, LtSlamPoint};
use crate::math::{add3, mat3_mul, mat3_vec, quat_wxyz_to_rot, row_major_to_mat3};

const HISTORY_FRAMES: usize = 5;
const AZ_BINS: usize = 180; // 2.0 deg azimuth resolution
const EL_BINS: usize = 45; // 2.0 deg elevation over [-26 deg, +64 deg)
const GRID_CELLS: usize = AZ_BINS * EL_BINS;
const STEP_RAD: f32 = 2.0 * PI / (AZ_BINS as f32);
const INV_STEP_RAD: f32 = 1.0 / STEP_RAD;
const EL_MIN_RAD: f32 = -26.0 * PI / 180.0;

const MIN_RANGE_M: f32 = 0.50;
const MIN_RANGE_SQ: f32 = MIN_RANGE_M * MIN_RANGE_M;
const MAX_RECORD_RANGE_M: f32 = 30.0;
const MAX_RECORD_RANGE_SQ: f32 = MAX_RECORD_RANGE_M * MAX_RECORD_RANGE_M;
const MAX_QUERY_RANGE_M: f32 = 20.0;

const DEPTH_MARGIN_BASE_M: f32 = 0.35;
const DEPTH_MARGIN_REL: f32 = 0.04;
const MIN_PATCH_VALID_BINS: u8 = 2;
const MIN_DYNAMIC_VOTES: u8 = 2;
const MAX_DYNAMIC_FRACTION_PCT: usize = 45;

#[derive(Clone)]
struct DepthFrame {
    origin: [f64; 3],
    min_depth: Vec<f32>,
}

impl DepthFrame {
    fn new() -> Self {
        Self {
            origin: [0.0; 3],
            min_depth: vec![f32::INFINITY; GRID_CELLS],
        }
    }
}

// Max error < 0.28 deg (0.14 bin); both record and classify share this mapping,
// avoiding 55k libm `atan2f` calls per 10 Hz Mid-360 scan on embedded ARM CPUs.
#[inline(always)]
fn fast_atan2(y: f32, x: f32) -> f32 {
    let ax = x.abs();
    let ay = y.abs();
    if ax >= ay {
        if ax == 0.0 {
            return 0.0;
        }
        let z = y / x;
        let a = z / (1.0 + 0.28125 * z * z);
        if x < 0.0 {
            if y >= 0.0 { a + PI } else { a - PI }
        } else {
            a
        }
    } else {
        let z = x / y;
        let a = -z / (1.0 + 0.28125 * z * z);
        if y >= 0.0 { a + FRAC_PI_2 } else { a - FRAC_PI_2 }
    }
}

#[inline(always)]
fn spherical_bin(dx: f32, dy: f32, dz: f32) -> Option<(usize, usize, f32)> {
    let r_xy_sq = dx * dx + dy * dy;
    let r_sq = r_xy_sq + dz * dz;
    if !(r_sq >= MIN_RANGE_SQ && r_sq <= MAX_RECORD_RANGE_SQ) {
        return None;
    }
    let r = r_sq.sqrt();
    let r_xy = r_xy_sq.sqrt();
    let el_f = (fast_atan2(dz, r_xy) - EL_MIN_RAD) * INV_STEP_RAD;
    if !(el_f >= 0.0 && el_f < EL_BINS as f32) {
        return None;
    }
    let az_f = (fast_atan2(dy, dx) + PI) * INV_STEP_RAD;
    let az_bin = (az_f.floor() as isize).rem_euclid(AZ_BINS as isize) as usize;
    Some((az_bin, el_f as usize, r))
}

#[inline]
fn world_lidar_pose(
    ext: &LtSlamExtrinsic,
    q_wxyz: [f64; 4],
    p_wb: [f64; 3],
) -> Option<([[f32; 3]; 3], [f64; 3])> {
    let r_wb = quat_wxyz_to_rot(q_wxyz)?;
    let r_il = row_major_to_mat3(&ext.r_il);
    let r_wl_f64 = mat3_mul(&r_wb, &r_il);
    let origin_w = add3(p_wb, mat3_vec(&r_wb, ext.t_il));
    if !origin_w[0].is_finite() || !origin_w[1].is_finite() || !origin_w[2].is_finite() {
        return None;
    }
    let r_wl = [
        [r_wl_f64[0][0] as f32, r_wl_f64[0][1] as f32, r_wl_f64[0][2] as f32],
        [r_wl_f64[1][0] as f32, r_wl_f64[1][1] as f32, r_wl_f64[1][2] as f32],
        [r_wl_f64[2][0] as f32, r_wl_f64[2][1] as f32, r_wl_f64[2][2] as f32],
    ];
    Some((r_wl, origin_w))
}

/// Rolling spherical depth-map dynamic point filter for LiDAR-inertial frontends.
pub struct SphericalDynamicFilter {
    frames: Vec<DepthFrame>,
    head: usize,
    count: usize,
}

impl Default for SphericalDynamicFilter {
    fn default() -> Self {
        Self::new()
    }
}

impl SphericalDynamicFilter {
    pub fn new() -> Self {
        Self {
            frames: (0..HISTORY_FRAMES).map(|_| DepthFrame::new()).collect(),
            head: 0,
            count: 0,
        }
    }

    pub fn clear(&mut self) {
        self.head = 0;
        self.count = 0;
    }

    pub fn history_len(&self) -> usize {
        self.count
    }

    /// Record a full deskewed scan (in LiDAR frame) at its accepted world pose.
    pub fn record_lidar_scan(
        &mut self,
        lidar_pts: &[LtSlamPoint],
        ext: &LtSlamExtrinsic,
        q_wxyz: [f64; 4],
        p_wb: [f64; 3],
    ) {
        if lidar_pts.is_empty() {
            return;
        }
        let Some((r_wl, origin_w)) = world_lidar_pose(ext, q_wxyz, p_wb) else {
            return;
        };
        let slot = &mut self.frames[self.head];
        slot.origin = origin_w;
        slot.min_depth.fill(f32::INFINITY);

        for p in lidar_pts {
            let (px, py, pz) = (p.x, p.y, p.z);
            let vx = r_wl[0][0] * px + r_wl[0][1] * py + r_wl[0][2] * pz;
            let vy = r_wl[1][0] * px + r_wl[1][1] * py + r_wl[1][2] * pz;
            let vz = r_wl[2][0] * px + r_wl[2][1] * py + r_wl[2][2] * pz;
            if let Some((az, el, r)) = spherical_bin(vx, vy, vz) {
                let idx = el * AZ_BINS + az;
                if r < slot.min_depth[idx] {
                    slot.min_depth[idx] = r;
                }
            }
        }

        self.head = (self.head + 1) % HISTORY_FRAMES;
        if self.count < HISTORY_FRAMES {
            self.count += 1;
        }
    }

    /// Classify downsampled LiDAR-frame points against recent spherical depth history.
    ///
    /// Populates `out_is_dynamic` with one flag per input point and returns the number
    /// of points flagged dynamic. Aborts (returning 0 and all `false`) if more than 45%
    /// of points would be dropped or fewer than `min_keep_points` static points remain,
    /// safeguarding IESKF registration against pose jumps or closing elevator doors.
    pub fn classify_lidar_points(
        &self,
        lidar_pts: &[LtSlamPoint],
        ext: &LtSlamExtrinsic,
        q_wxyz: [f64; 4],
        p_wb: [f64; 3],
        min_keep_points: usize,
        out_is_dynamic: &mut Vec<bool>,
    ) -> usize {
        out_is_dynamic.clear();
        out_is_dynamic.resize(lidar_pts.len(), false);
        if self.count < MIN_DYNAMIC_VOTES as usize || lidar_pts.len() <= min_keep_points {
            return 0;
        }
        let Some((r_wl, origin_now)) = world_lidar_pose(ext, q_wxyz, p_wb) else {
            return 0;
        };

        let mut flagged = 0usize;
        for (i, p) in lidar_pts.iter().enumerate() {
            let (px, py, pz) = (p.x, p.y, p.z);
            let vx = r_wl[0][0] * px + r_wl[0][1] * py + r_wl[0][2] * pz;
            let vy = r_wl[1][0] * px + r_wl[1][1] * py + r_wl[1][2] * pz;
            let vz = r_wl[2][0] * px + r_wl[2][1] * py + r_wl[2][2] * pz;
            let r_cur_sq = vx * vx + vy * vy + vz * vz;
            if !(r_cur_sq >= MIN_RANGE_SQ && r_cur_sq <= MAX_QUERY_RANGE_M * MAX_QUERY_RANGE_M) {
                continue;
            }
            let wx = origin_now[0] + vx as f64;
            let wy = origin_now[1] + vy as f64;
            let wz = origin_now[2] + vz as f64;

            let mut votes = 0u8;
            for h_idx in 0..self.count {
                let frame = &self.frames[h_idx];
                let dx = (wx - frame.origin[0]) as f32;
                let dy = (wy - frame.origin[1]) as f32;
                let dz = (wz - frame.origin[2]) as f32;
                let Some((az, el, r)) = spherical_bin(dx, dy, dz) else {
                    continue;
                };
                if r > MAX_QUERY_RANGE_M {
                    continue;
                }
                let el_lo = el.saturating_sub(1);
                let el_hi = (el + 1).min(EL_BINS - 1);
                let az_prev = if az == 0 { AZ_BINS - 1 } else { az - 1 };
                let az_next = if az + 1 == AZ_BINS { 0 } else { az + 1 };

                let mut min_bg = f32::INFINITY;
                let mut valid_bins = 0u8;
                for e in el_lo..=el_hi {
                    let row = e * AZ_BINS;
                    for a in [az_prev, az, az_next] {
                        let d = frame.min_depth[row + a];
                        if d.is_finite() {
                            valid_bins += 1;
                            if d < min_bg {
                                min_bg = d;
                            }
                        }
                    }
                }
                if valid_bins >= MIN_PATCH_VALID_BINS {
                    let margin = DEPTH_MARGIN_BASE_M + DEPTH_MARGIN_REL * r;
                    if r + margin < min_bg {
                        votes += 1;
                        if votes >= MIN_DYNAMIC_VOTES {
                            break;
                        }
                    }
                }
            }
            if votes >= MIN_DYNAMIC_VOTES {
                out_is_dynamic[i] = true;
                flagged += 1;
            }
        }

        let max_flagged = (lidar_pts.len() * MAX_DYNAMIC_FRACTION_PCT) / 100;
        if flagged > max_flagged || lidar_pts.len() - flagged < min_keep_points {
            out_is_dynamic.fill(false);
            return 0;
        }
        flagged
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: f32, y: f32, z: f32) -> LtSlamPoint {
        LtSlamPoint {
            x,
            y,
            z,
            ..LtSlamPoint::default()
        }
    }

    fn identity_ext() -> LtSlamExtrinsic {
        LtSlamExtrinsic {
            r_il: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            t_il: [0.0; 3],
        }
    }

    // Walking pedestrian appearing in front of a previously observed wall is flagged dynamic,
    // while static wall, floor, thin pole, and pose-jump (>45%) scenes stay preserved.
    #[test]
    fn filters_moving_pedestrian_keeps_static_floor_wall_and_guards_pose_jump() {
        let ext = identity_ext();
        let q = [1.0, 0.0, 0.0, 0.0];
        let mut filt = SphericalDynamicFilter::new();

        // Build static corridor: 3.3 m wall at x = 6.0 m, flat floor at z = -0.45 m, pole at (3.0, 1.5).
        let mut bg = Vec::new();
        for iy in -25..=25 {
            for iz in -3..=24 {
                bg.push(pt(6.0, iy as f32 * 0.12, iz as f32 * 0.12));
            }
        }
        for ix in 6..=45 {
            for iy in -20..=20 {
                bg.push(pt(ix as f32 * 0.14, iy as f32 * 0.14, -0.45));
            }
        }
        for iz in -3..=12 {
            bg.push(pt(3.0, 1.5, iz as f32 * 0.10));
        }

        // Record 3 historical static frames as the robot walks slightly forward.
        for k in 0..3 {
            let p_wb = [k as f64 * 0.10, 0.0, 0.45];
            let shifted: Vec<LtSlamPoint> = bg
                .iter()
                .map(|p| pt(p.x - p_wb[0] as f32, p.y, p.z))
                .collect();
            filt.record_lidar_scan(&shifted, &ext, q, p_wb);
        }

        // Next frame at x = 0.30: a pedestrian steps into (2.5, 0.0, 0.0..1.1) in world frame.
        let p_now = [0.30, 0.0, 0.45];
        let mut cand: Vec<LtSlamPoint> = bg
            .iter()
            .step_by(3)
            .map(|p| pt(p.x - p_now[0] as f32, p.y, p.z))
            .collect();
        let static_count = cand.len();
        for dy in [-0.15_f32, 0.0, 0.15] {
            for dz in [0.0_f32, 0.25, 0.50, 0.75, 1.00] {
                cand.push(pt(2.5 - p_now[0] as f32, dy, dz));
            }
        }
        let ped_count = cand.len() - static_count;

        let mut mask = Vec::new();
        let flagged = filt.classify_lidar_points(&cand, &ext, q, p_now, 24, &mut mask);
        let static_fp = mask[..static_count].iter().filter(|&&d| d).count();
        let ped_tp = mask[static_count..].iter().filter(|&&d| d).count();

        assert_eq!(static_fp, 0, "static wall/floor/pole must have 0 false positives");
        assert_eq!(
            ped_tp, ped_count,
            "all pedestrian points in front of background wall must be filtered ({ped_tp}/{ped_count})"
        );
        assert_eq!(flagged, ped_count);

        // Pose-jump / closing-door guard: if >45% of points shift radially closer along
        // observed rays, abort filtering cleanly so IESKF is never starved.
        let closer_wall: Vec<LtSlamPoint> = bg
            .iter()
            .filter(|p| p.x > 4.0)
            .step_by(4)
            .map(|p| pt(p.x * 0.5, p.y * 0.5, p.z * 0.5))
            .collect();
        let jumped = filt.classify_lidar_points(&closer_wall, &ext, q, p_now, 24, &mut mask);
        assert_eq!(jumped, 0, "mass foreground shift (>45%) must abort filtering");
        assert!(mask.iter().all(|&d| !d));
    }

    // Performance check on 20k Mid-360 record + 1.5k downsampled classify.
    #[test]
    fn bench_20k_record_and_1500_classify() {
        let ext = identity_ext();
        let q = [1.0, 0.0, 0.0, 0.0];
        let mut filt = SphericalDynamicFilter::new();

        let mut raw = Vec::with_capacity(20_000);
        for i in 0..20_000 {
            let az = (i as f32) * 0.0174533 * 1.37;
            let el = -0.10 + ((i % 40) as f32) * 0.02;
            let r = 5.0 + ((i % 7) as f32) * 0.8;
            raw.push(pt(r * el.cos() * az.cos(), r * el.cos() * az.sin(), r * el.sin()));
        }
        let down: Vec<LtSlamPoint> = raw.iter().step_by(13).copied().collect();

        for k in 0..5 {
            filt.record_lidar_scan(&raw, &ext, q, [k as f64 * 0.05, 0.0, 0.45]);
        }

        let mut mask = Vec::new();
        let t0 = std::time::Instant::now();
        let iters = 20;
        for _ in 0..iters {
            let _ = filt.classify_lidar_points(&down, &ext, q, [0.25, 0.0, 0.45], 24, &mut mask);
        }
        let classify_us = t0.elapsed().as_secs_f64() * 1e6 / iters as f64;

        let t1 = std::time::Instant::now();
        for _ in 0..iters {
            filt.record_lidar_scan(&raw, &ext, q, [0.25, 0.0, 0.45]);
        }
        let record_us = t1.elapsed().as_secs_f64() * 1e6 / iters as f64;
        eprintln!(
            "[slam_dynamic_filter] record_20k={record_us:.1}us classify_{}={classify_us:.1}us total={:.1}us",
            down.len(),
            record_us + classify_us
        );
    }
}
