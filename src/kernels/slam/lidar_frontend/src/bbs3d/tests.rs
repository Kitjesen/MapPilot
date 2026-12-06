use super::types::*;
use super::voxel_grid::*;
use super::*;
use crate::math::{mat3_mul, mat3_vec};
use std::f64::consts::PI;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering as AtomicOrdering};
use std::time::Instant;
use crate::math::{sub3, transpose3};

fn identity_rot() -> [[f64; 3]; 3] {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

/// Deterministic PRNG (xorshift64*) for reproducible synthetic clouds & noise.
struct Rng64(u64);
impl Rng64 {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        let u = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
        lo + (hi - lo) * u
    }
}

fn add_rect_xy(pts: &mut Vec<[f64; 3]>, x0: f64, x1: f64, y0: f64, y1: f64, z: f64, step: f64) {
    let nx = ((x1 - x0) / step).round().max(1.0) as usize;
    let ny = ((y1 - y0) / step).round().max(1.0) as usize;
    for ix in 0..=nx {
        let x = x0 + (x1 - x0) * (ix as f64 / nx as f64);
        for iy in 0..=ny {
            let y = y0 + (y1 - y0) * (iy as f64 / ny as f64);
            pts.push([x, y, z]);
        }
    }
}

fn add_wall_segment(
    pts: &mut Vec<[f64; 3]>,
    a: [f64; 2],
    b: [f64; 2],
    z0: f64,
    z1: f64,
    step: f64,
) {
    let len = (b[0] - a[0]).hypot(b[1] - a[1]);
    let ns = (len / step).round().max(1.0) as usize;
    let nz = ((z1 - z0) / step).round().max(1.0) as usize;
    for is in 0..=ns {
        let t = is as f64 / ns as f64;
        let x = a[0] + (b[0] - a[0]) * t;
        let y = a[1] + (b[1] - a[1]) * t;
        for iz in 0..=nz {
            let z = z0 + (z1 - z0) * (iz as f64 / nz as f64);
            pts.push([x, y, z]);
        }
    }
}

fn add_box(
    pts: &mut Vec<[f64; 3]>,
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
    z0: f64,
    z1: f64,
    step: f64,
) {
    add_wall_segment(pts, [x0, y0], [x1, y0], z0, z1, step);
    add_wall_segment(pts, [x1, y0], [x1, y1], z0, z1, step);
    add_wall_segment(pts, [x1, y1], [x0, y1], z0, z1, step);
    add_wall_segment(pts, [x0, y1], [x0, y0], z0, z1, step);
    add_rect_xy(pts, x0, x1, y0, y1, z1, step);
}

/// Build a rich asymmetric L-corridor + main hall 3D indoor environment.
fn build_asymmetric_indoor_map(step: f64) -> Vec<[f64; 3]> {
    let mut pts = Vec::new();
    // Floor (z = 0) & stepped ceiling (z = 3.6 in hall, z = 2.8 in corridor).
    add_rect_xy(&mut pts, 0.0, 16.0, 0.0, 10.0, 0.0, step);
    add_rect_xy(&mut pts, 10.0, 16.0, 10.0, 20.0, 0.0, step);
    add_rect_xy(&mut pts, 0.0, 16.0, 0.0, 10.0, 3.6, step);
    add_rect_xy(&mut pts, 10.0, 16.0, 10.0, 20.0, 2.8, step);

    // Outer L-shaped perimeter walls.
    add_wall_segment(&mut pts, [0.0, 0.0], [16.0, 0.0], 0.0, 3.6, step);
    add_wall_segment(&mut pts, [16.0, 0.0], [16.0, 20.0], 0.0, 3.6, step);
    add_wall_segment(&mut pts, [16.0, 20.0], [10.0, 20.0], 0.0, 2.8, step);
    add_wall_segment(&mut pts, [10.0, 20.0], [10.0, 10.0], 0.0, 2.8, step);
    add_wall_segment(&mut pts, [10.0, 10.0], [0.0, 10.0], 0.0, 3.6, step);
    add_wall_segment(&mut pts, [0.0, 10.0], [0.0, 0.0], 0.0, 3.6, step);

    // Asymmetric diagonal partition, pillars, and raised blocks.
    add_wall_segment(&mut pts, [2.5, 2.0], [6.5, 4.8], 0.0, 2.4, step);
    add_box(&mut pts, 11.2, 12.6, 2.2, 3.4, 0.0, 3.6, step);
    add_box(&mut pts, 7.0, 8.8, 6.2, 7.6, 0.0, 1.5, step);
    add_box(&mut pts, 12.0, 14.5, 13.0, 15.2, 0.0, 1.2, step);
    add_box(&mut pts, 10.2, 11.4, 16.8, 18.2, 0.0, 2.8, step);
    add_wall_segment(&mut pts, [1.5, 7.5], [4.5, 8.5], 0.0, 2.0, step);
    pts
}

/// Extract a synthetic LiDAR scan in body frame around `T_map_body = (r_true, t_true)`.
fn sample_body_scan(
    map: &[[f64; 3]],
    r_map_body: &[[f64; 3]; 3],
    t_map_body: [f64; 3],
    max_range: f64,
    stride: usize,
    noise_m: f64,
    seed: u64,
) -> Vec<[f64; 3]> {
    let r_inv = transpose3(r_map_body);
    let r2_max = max_range * max_range;
    let mut rng = Rng64(seed);
    let mut scan = Vec::new();
    for (i, &mp) in map.iter().enumerate() {
        if i % stride != 0 {
            continue;
        }
        let diff = sub3(mp, t_map_body);
        let r2 = diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2];
        if r2 > r2_max || r2 < 0.25 {
            continue;
        }
        let mut bp = mat3_vec(&r_inv, diff);
        if noise_m > 0.0 {
            bp[0] += rng.uniform(-noise_m, noise_m);
            bp[1] += rng.uniform(-noise_m, noise_m);
            bp[2] += rng.uniform(-noise_m, noise_m);
        }
        scan.push(bp);
    }
    scan
}

fn rotation_error_deg(r_est: &[[f64; 3]; 3], r_true: &[[f64; 3]; 3]) -> f64 {
    let rel = mat3_mul(&transpose3(r_true), r_est);
    let trace = rel[0][0] + rel[1][1] + rel[2][2];
    let cos_ang = ((trace - 1.0) * 0.5).clamp(-1.0, 1.0);
    cos_ang.acos().to_degrees()
}

fn yaw_from_rot(r: &[[f64; 3]; 3]) -> f64 {
    r[1][0].atan2(r[0][0])
}

fn angle_diff_deg(a: f64, b: f64) -> f64 {
    let mut d = (a - b) % (2.0 * PI);
    if d > PI {
        d -= 2.0 * PI;
    }
    if d < -PI {
        d += 2.0 * PI;
    }
    d.abs().to_degrees()
}

#[test]
fn synthetic_indoor_360_yaw_and_tilt_recovery() {
    let map = build_asymmetric_indoor_map(0.25);

    for &num_threads in &[1usize, 4usize] {
        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 5,
            trans_search_margin: 2.0,
            roll_pitch_margin: 0.10,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 14.0,
            timeout_ms: 15_000,
            num_threads,
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));
        assert!(loc.has_map());

        // Test poses across hall & L-corridor, full 360° yaw, and non-zero roll/pitch.
        let cases: [([f64; 3], [f64; 3], [f64; 2]); 5] = [
            ([4.73, 5.28, 0.82], [0.06, -0.05, 0.0], [0.06, -0.05]),
            ([12.37, 6.41, 0.91], [-0.08, 0.07, 1.29], [-0.08, 0.07]),
            ([13.15, 14.62, 0.68], [0.05, 0.04, 2.84], [0.05, 0.04]),
            ([8.42, 3.17, 1.15], [-0.04, -0.07, -2.35], [-0.04, -0.07]),
            // Residual roll/pitch tilt (0.06 rad) left inside roll_pitch_margin (0.10 rad).
            ([5.60, 7.35, 0.77], [0.06, -0.05, -0.78], [0.0, 0.0]),
        ];

        for (idx, &(t_true, rpy_true, body_level_rp)) in cases.iter().enumerate() {
            let r_true = rpy_to_rot(rpy_true[0], rpy_true[1], rpy_true[2]);
            let body_to_level = rpy_to_rot(body_level_rp[0], body_level_rp[1], 0.0);
            let scan = sample_body_scan(&map, &r_true, t_true, 14.0, 3, 0.02, 100 + idx as u64);

            let res = loc.localize(&scan, body_to_level, None);
            assert!(
                res.success,
                "case {idx} (threads={num_threads}) failed: {}",
                res.message
            );
            assert!(!res.timed_out && !res.cancelled);

            let (t_est, quat) = res.pose_to_xyz_quat();
            let qnorm = (quat[0] * quat[0]
                + quat[1] * quat[1]
                + quat[2] * quat[2]
                + quat[3] * quat[3])
                .sqrt();
            assert!((qnorm - 1.0).abs() < 1e-6);

            let pos_err = ((t_est[0] - t_true[0]).powi(2)
                + (t_est[1] - t_true[1]).powi(2)
                + (t_est[2] - t_true[2]).powi(2))
            .sqrt();
            let r_est = [
                [res.pose[0][0], res.pose[0][1], res.pose[0][2]],
                [res.pose[1][0], res.pose[1][1], res.pose[1][2]],
                [res.pose[2][0], res.pose[2][1], res.pose[2][2]],
            ];
            let yaw_err = angle_diff_deg(yaw_from_rot(&r_est), yaw_from_rot(&r_true));
            let rot_err = rotation_error_deg(&r_est, &r_true);

            assert!(
                pos_err < cfg.min_level_res,
                "case {idx} (threads={num_threads}) pos_err={pos_err:.3}m >= {:.3}m (est={t_est:?}, true={t_true:?})",
                cfg.min_level_res
            );
            assert!(
                yaw_err < 10.0,
                "case {idx} (threads={num_threads}) yaw_err={yaw_err:.2} deg >= 10 deg"
            );
            assert!(
                rot_err < 10.0,
                "case {idx} (threads={num_threads}) rot_err={rot_err:.2} deg >= 10 deg"
            );
            assert!(res.score_percentage >= cfg.score_threshold);
        }
    }
}

#[test]
fn large_body_tilt_composed_via_body_to_level() {
    let map = build_asymmetric_indoor_map(0.25);
    let cfg = Bbs3dConfig {
        min_level_res: 1.0,
        max_level: 5,
        roll_pitch_margin: 0.05,
        score_threshold: 0.85,
        source_voxel_size: 0.5,
        source_max_range: 14.0,
        num_threads: 2,
        ..Bbs3dConfig::default()
    };
    let mut loc = Bbs3dLocalizer::new(cfg.clone());
    assert!(loc.set_map(&map));

    // Large body tilt (0.35 rad roll, -0.28 rad pitch — well outside roll_pitch_margin=0.05)
    // removed by `body_to_level` and re-composed into returned `T_map_body`.
    let t_true = [6.35, 4.82, 0.95];
    let body_to_level = rpy_to_rot(0.35, -0.28, 0.0);
    let r_map_level_true = rpy_to_rot(0.0, 0.0, -1.92);
    let r_map_body_true = mat3_mul(&r_map_level_true, &body_to_level);

    let scan = sample_body_scan(&map, &r_map_body_true, t_true, 14.0, 3, 0.0, 777);
    let res = loc.localize(&scan, body_to_level, None);
    assert!(res.success, "localize failed: {}", res.message);

    let (t_est, _) = res.pose_to_xyz_quat();
    let pos_err = ((t_est[0] - t_true[0]).powi(2)
        + (t_est[1] - t_true[1]).powi(2)
        + (t_est[2] - t_true[2]).powi(2))
    .sqrt();
    let r_est = [
        [res.pose[0][0], res.pose[0][1], res.pose[0][2]],
        [res.pose[1][0], res.pose[1][1], res.pose[1][2]],
        [res.pose[2][0], res.pose[2][1], res.pose[2][2]],
    ];
    let rot_err = rotation_error_deg(&r_est, &r_map_body_true);
    assert!(pos_err < cfg.min_level_res, "pos_err={pos_err:.3}m");
    assert!(rot_err < 10.0, "rot_err={rot_err:.2} deg");
}

#[test]
fn multifloor_vertical_z_discrimination() {
    let step = 0.25;
    let mut map = Vec::new();
    // Floor 1: z in [0.0, 3.0], Floor 2: z in [4.2, 7.2] with distinct interior features.
    for &(z0, z1) in &[(0.0, 3.0), (4.2, 7.2)] {
        add_rect_xy(&mut map, 0.0, 12.0, 0.0, 10.0, z0, step);
        add_rect_xy(&mut map, 0.0, 12.0, 0.0, 10.0, z1, step);
        add_wall_segment(&mut map, [0.0, 0.0], [12.0, 0.0], z0, z1, step);
        add_wall_segment(&mut map, [12.0, 0.0], [12.0, 10.0], z0, z1, step);
        add_wall_segment(&mut map, [12.0, 10.0], [0.0, 10.0], z0, z1, step);
        add_wall_segment(&mut map, [0.0, 10.0], [0.0, 0.0], z0, z1, step);
    }
    // Floor 1 unique asymmetric structures.
    add_box(&mut map, 2.0, 4.0, 2.0, 4.0, 0.0, 3.0, step);
    add_wall_segment(&mut map, [7.0, 1.0], [10.5, 4.5], 0.0, 2.2, step);
    // Floor 2 unique asymmetric structures (different quadrants + heights).
    add_box(&mut map, 7.5, 9.5, 6.0, 8.5, 4.2, 7.2, step);
    add_wall_segment(&mut map, [1.5, 6.5], [5.5, 8.5], 4.2, 6.5, step);
    add_box(&mut map, 4.5, 6.0, 1.5, 3.0, 4.2, 5.8, step);

    // Capture scans strictly from Floor 1 and strictly from Floor 2 (same XY, different Z).
    let floor1_pts: Vec<[f64; 3]> = map.iter().copied().filter(|p| p[2] <= 3.1).collect();
    let floor2_pts: Vec<[f64; 3]> = map.iter().copied().filter(|p| p[2] >= 4.1).collect();

    // Verify Z discrimination deterministically under both single- and multi-threaded search.
    for &threads in &[1usize, 4usize] {
        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 5,
            trans_search_margin: 1.5,
            roll_pitch_margin: 0.05,
            score_threshold: 0.85,
            source_voxel_size: 0.5,
            source_max_range: 12.0,
            num_threads: threads,
            ..Bbs3dConfig::default()
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        assert!(loc.set_map(&map));

        let t1 = [6.15, 5.25, 0.85];
        let r1 = rpy_to_rot(0.0, 0.0, 0.92);
        let scan1 = sample_body_scan(&floor1_pts, &r1, t1, 12.0, 2, 0.0, 11);
        let res1 = loc.localize(&scan1, identity_rot(), None);
        assert!(res1.success, "floor 1 (threads={threads}) failed: {}", res1.message);
        let (est1, _) = res1.pose_to_xyz_quat();
        assert!(
            (est1[2] - t1[2]).abs() < cfg.min_level_res,
            "floor 1 (threads={threads}) Z mismatch: est={est1:?} true={t1:?}"
        );

        let t2 = [6.15, 5.25, 5.05];
        let r2 = rpy_to_rot(0.0, 0.0, -2.14);
        let scan2 = sample_body_scan(&floor2_pts, &r2, t2, 12.0, 2, 0.0, 22);
        let res2 = loc.localize(&scan2, identity_rot(), None);
        assert!(res2.success, "floor 2 (threads={threads}) failed: {}", res2.message);
        let (est2, _) = res2.pose_to_xyz_quat();
        assert!(
            (est2[2] - t2[2]).abs() < cfg.min_level_res,
            "floor 2 (threads={threads}) Z mismatch: est={est2:?} true={t2:?}"
        );
        assert!(
            (est2[2] - est1[2]).abs() > 3.0,
            "floors not separated in Z (threads={threads}): est1={est1:?}, est2={est2:?}"
        );
    }
}

#[test]
fn edge_cases_and_cancel_and_timeout() {
    let mut loc = Bbs3dLocalizer::new(Bbs3dConfig::default());

    // 1. Empty & non-finite maps rejected.
    assert!(!loc.set_map(&[]));
    assert!(!loc.set_map(&[[f64::NAN, 0.0, 0.0], [0.0, f64::INFINITY, 0.0]]));
    assert!(!loc.has_map());
    let no_map = loc.localize(&[[1.0, 0.0, 0.0]; 30], identity_rot(), None);
    assert!(!no_map.success && no_map.message == "map not set");

    let map = build_asymmetric_indoor_map(0.35);
    assert!(loc.set_map(&map));

    // 2. Empty scan rejected.
    let empty_scan = loc.localize(&[], identity_rot(), None);
    assert!(!empty_scan.success && empty_scan.message == "scan empty");

    // 3. Too small scan (<20 points after filtering) rejected.
    let tiny_scan: Vec<[f64; 3]> = (0..15).map(|i| [i as f64 * 0.6, 1.0, 0.5]).collect();
    let small_res = loc.localize(&tiny_scan, identity_rot(), None);
    assert!(
        !small_res.success && small_res.message == "scan too small after BBS filtering",
        "unexpected message: {}",
        small_res.message
    );

    // 4. NaN in body_to_level rejected.
    let mut bad_rot = identity_rot();
    bad_rot[1][2] = f64::NAN;
    let nan_rot_res = loc.localize(&map[..200], bad_rot, None);
    assert!(
        !nan_rot_res.success && nan_rot_res.message == "scan orientation invalid",
        "unexpected message: {}",
        nan_rot_res.message
    );

    // 5. Unmatchable scan rejected cleanly by score_threshold.
    let mut alien_scan = Vec::new();
    for i in 0..80 {
        let a = (i as f64) * 0.15;
        // Tight vertical helix spanning 18m in Z (cannot fit inside a 3.6m tall room).
        alien_scan.push([1.5 * a.cos(), 1.5 * a.sin(), (i as f64) * 0.25 - 9.0]);
    }
    let no_match = loc.localize(&alien_scan, identity_rot(), None);
    assert!(
        !no_match.success && !no_match.timed_out && !no_match.cancelled,
        "expected no-match, got {no_match:?}"
    );
    assert_eq!(no_match.message, "bbs3d_no_match");

    // 6. External AtomicBool pre-cancel returns cancelled immediately.
    let cancel_flag = AtomicBool::new(true);
    let cancelled = loc.localize(&map[..200], identity_rot(), Some(&cancel_flag));
    assert!(!cancelled.success && cancelled.cancelled && !cancelled.timed_out);
    assert_eq!(cancelled.message, "bbs3d_cancelled");

    // 7. Timeout triggers deterministically on huge unmatchable search volume with 1ms cap.
    let mut slow_loc = Bbs3dLocalizer::new(Bbs3dConfig {
        min_level_res: 0.2,
        max_level: 4,
        trans_search_margin: 80.0,
        roll_pitch_margin: 0.20,
        score_threshold: 0.05,
        source_voxel_size: 0.5,
        source_max_range: 25.0,
        timeout_ms: 1,
        num_threads: 1,
        ..Bbs3dConfig::default()
    });
    assert!(slow_loc.set_map(&map));
    let timed = slow_loc.localize(&alien_scan, identity_rot(), None);
    assert!(
        !timed.success && timed.timed_out && !timed.cancelled,
        "expected timeout, got {timed:?}"
    );
    assert_eq!(timed.message, "bbs3d_timed_out");
}

#[test]
fn large_utm_coordinate_offset_exact_recovery() {
    let base_map = build_asymmetric_indoor_map(0.3);
    let utm = [512_345.0, 4_123_456.0, 128.5];
    let utm_map: Vec<[f64; 3]> = base_map
        .iter()
        .map(|p| [p[0] + utm[0], p[1] + utm[1], p[2] + utm[2]])
        .collect();

    let cfg = Bbs3dConfig {
        min_level_res: 1.0,
        max_level: 5,
        roll_pitch_margin: 0.05,
        score_threshold: 0.85,
        source_voxel_size: 0.5,
        source_max_range: 14.0,
        num_threads: 2,
        ..Bbs3dConfig::default()
    };
    let mut loc = Bbs3dLocalizer::new(cfg.clone());
    assert!(loc.set_map(&utm_map));

    let t_true = [utm[0] + 6.4, utm[1] + 4.3, utm[2] + 0.8];
    let r_true = rpy_to_rot(0.0, 0.0, 1.73);
    let scan = sample_body_scan(&utm_map, &r_true, t_true, 14.0, 3, 0.0, 99);
    let res = loc.localize(&scan, identity_rot(), None);
    assert!(res.success, "UTM localize failed: {}", res.message);

    let (t_est, _) = res.pose_to_xyz_quat();
    let pos_err = ((t_est[0] - t_true[0]).powi(2)
        + (t_est[1] - t_true[1]).powi(2)
        + (t_est[2] - t_true[2]).powi(2))
    .sqrt();
    assert!(pos_err < cfg.min_level_res, "UTM pos_err={pos_err:.3}m");
}

#[test]
fn bench_50k_room_map_and_500_point_scan() {
    // Build 50,000-point room map (~0.125m spacing) + 500-point noisy scan.
    let mut map = build_asymmetric_indoor_map(0.125);
    if map.len() > 50_000 {
        let step_pick = map.len() as f64 / 50_000.0;
        let mut sampled = Vec::with_capacity(50_000);
        for i in 0..50_000 {
            sampled.push(map[(i as f64 * step_pick) as usize]);
        }
        map = sampled;
    }

    let t_true = [11.65, 7.82, 0.94];
    let rpy_true = [0.05, -0.04, 2.18];
    let r_true = rpy_to_rot(rpy_true[0], rpy_true[1], rpy_true[2]);
    let body_to_level = rpy_to_rot(rpy_true[0], rpy_true[1], 0.0);

    let raw_scan = sample_body_scan(&map, &r_true, t_true, 15.0, 1, 0.03, 2026);
    let stride = (raw_scan.len() / 500).max(1);
    let scan: Vec<[f64; 3]> = raw_scan.into_iter().step_by(stride).take(500).collect();

    for &threads in &[1usize, 4usize] {
        let cfg = Bbs3dConfig {
            min_level_res: 1.0,
            max_level: 6,
            trans_search_margin: 2.0,
            roll_pitch_margin: 0.10,
            yaw_search_min: -PI,
            yaw_search_max: PI,
            score_threshold: 0.75,
            source_voxel_size: 0.5,
            source_max_range: 25.0,
            timeout_ms: 15_000,
            num_threads: threads,
        };
        let mut loc = Bbs3dLocalizer::new(cfg.clone());
        let t_map0 = Instant::now();
        assert!(loc.set_map(&map));
        let set_map_ms = t_map0.elapsed().as_secs_f64() * 1e3;

        let res = loc.localize(&scan, body_to_level, None);
        assert!(res.success, "bench failed: {}", res.message);

        let (t_est, _) = res.pose_to_xyz_quat();
        let pos_err = ((t_est[0] - t_true[0]).powi(2)
            + (t_est[1] - t_true[1]).powi(2)
            + (t_est[2] - t_true[2]).powi(2))
        .sqrt();
        let r_est = [
            [res.pose[0][0], res.pose[0][1], res.pose[0][2]],
            [res.pose[1][0], res.pose[1][1], res.pose[1][2]],
            [res.pose[2][0], res.pose[2][1], res.pose[2][2]],
        ];
        let yaw_err = angle_diff_deg(yaw_from_rot(&r_est), yaw_from_rot(&r_true));

        println!(
            "[BBS3D bench] map_pts={} scan_pts={} threads={} set_map={:.2}ms localize={:.2}ms score={:.3} pos_err={:.3}m yaw_err={:.2}deg",
            map.len(),
            scan.len(),
            threads,
            set_map_ms,
            res.elapsed_ms,
            res.score_percentage,
            pos_err,
            yaw_err
        );
        assert!(pos_err < cfg.min_level_res);
        assert!(yaw_err < 10.0);
    }
}

#[test]
fn localize_reports_progress() {
    let map = build_asymmetric_indoor_map(0.25);
    let cfg = Bbs3dConfig {
        min_level_res: 1.0,
        max_level: 5,
        roll_pitch_margin: 0.05,
        score_threshold: 0.80,
        source_voxel_size: 0.5,
        source_max_range: 14.0,
        num_threads: 2,
        ..Bbs3dConfig::default()
    };
    let mut loc = Bbs3dLocalizer::new(cfg);
    assert!(loc.set_map(&map));
    let t_true = [6.4, 4.3, 0.8];
    let r_true = rpy_to_rot(0.0, 0.0, 1.2);
    let scan = sample_body_scan(&map, &r_true, t_true, 14.0, 3, 0.0, 77);
    let progress = AtomicU32::new(0);
    let res = loc.localize_with_progress(&scan, identity_rot(), None, Some(&progress));
    assert!(res.success, "localize_with_progress failed: {}", res.message);
    assert_eq!(progress.load(AtomicOrdering::Relaxed), 1000);
}

#[test]
fn bench_indoor_field_preset() {
    let map = build_asymmetric_indoor_map(0.125);
    let t_true = [11.65, 7.82, 0.94];
    let rpy_true = [0.01, -0.01, 2.18];
    let r_true = rpy_to_rot(rpy_true[0], rpy_true[1], rpy_true[2]);
    let body_to_level = rpy_to_rot(rpy_true[0], rpy_true[1], 0.0);

    let raw_scan = sample_body_scan(&map, &r_true, t_true, 8.0, 2, 0.02, 2027);
    let stride = (raw_scan.len() / 600).max(1);
    let mut scan: Vec<[f64; 3]> = raw_scan.into_iter().step_by(stride).take(600).collect();
    // Inject 10% moved-furniture outliers so BnB must branch deeply (realistic field load).
    let mut rng = Rng64(9999);
    for i in 0..(scan.len() / 10) {
        scan[i * 10] = [
            rng.uniform(-5.0, 5.0),
            rng.uniform(-5.0, 5.0),
            rng.uniform(0.2, 2.5),
        ];
    }

    let cfg = Bbs3dConfig::indoor_field();
    let mut loc = Bbs3dLocalizer::new(cfg.clone());
    let t_map0 = Instant::now();
    assert!(loc.set_map(&map));
    let set_map_ms = t_map0.elapsed().as_secs_f64() * 1e3;

    let res = loc.localize(&scan, body_to_level, None);
    assert!(res.success, "indoor_field bench failed: {}", res.message);
    let (t_est, _) = res.pose_to_xyz_quat();
    let pos_err = ((t_est[0] - t_true[0]).powi(2)
        + (t_est[1] - t_true[1]).powi(2)
        + (t_est[2] - t_true[2]).powi(2))
    .sqrt();
    println!(
        "[BBS3D indoor_field] map_pts={} scan_pts={} threads={} set_map={:.2}ms localize={:.2}ms score={:.3} pos_err={:.3}m",
        map.len(),
        scan.len(),
        cfg.num_threads,
        set_map_ms,
        res.elapsed_ms,
        res.score_percentage,
        pos_err
    );
    assert!(pos_err < cfg.min_level_res * 2.0, "pos_err={pos_err:.3}m");
}

#[test]
fn dense_grid_matches_sparse_across_word_boundary() {
    // Exercise negative coordinates and Z indices straddling the 64-bit word boundary.
    let pts = [
        [-5i64, -3, -2],
        [0, 0, 0],
        [2, 4, 62],
        [2, 4, 63],
        [2, 4, 64],
        [5, 7, 127],
        [5, 7, 128],
    ];
    let mut dense = DenseBitGrid::try_new(-5, 5, -3, 7, -2, 128).expect("dense fits");
    let mut sparse = FlatVoxelSet::with_capacity(16);
    for [x, y, z] in pts {
        dense.insert(x, y, z);
        sparse.insert(x, y, z);
    }

    let d_dil = dense.dilate_3x3x3().expect("dilated dense fits");
    let s_dil = dilate_symmetric_3x3x3(&sparse);
    for x in -7..=7 {
        for y in -5..=9 {
            for z in -4..=130 {
                assert_eq!(
                    d_dil.contains(x, y, z),
                    s_dil.contains(x, y, z),
                    "dilation mismatch at ({x}, {y}, {z})"
                );
            }
        }
    }

    let d_coarse = dense.coarsen_div2();
    let mut s_coarse = FlatVoxelSet::with_capacity(16);
    sparse.for_each_coord(|[x, y, z]| {
        s_coarse.insert(x.div_euclid(2), y.div_euclid(2), z.div_euclid(2));
    });
    for x in -4..=4 {
        for y in -3..=5 {
            for z in -2..=66 {
                assert_eq!(
                    d_coarse.contains(x, y, z),
                    s_coarse.contains(x, y, z),
                    "coarsen mismatch at ({x}, {y}, {z})"
                );
            }
        }
    }
}
