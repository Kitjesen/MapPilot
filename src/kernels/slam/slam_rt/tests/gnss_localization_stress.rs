#![forbid(unsafe_code)]

//! Quantitative GNSS + LiDAR localization stress benchmark covering real-world dataset regimes:
//! 1. Real 380 m outdoor loop (`sim/evaluation/data/legkilo_outdoor/slope_trajectory.csv`)
//!    with both dual-antenna (UM982) and single-antenna (UM980 / ISPRS RTK-SLAM) RTK.
//! 2. Open-plaza / flat-wall continuous LiDAR degeneracy where LTLIO actually slips/stalls.
//! 3. 400 s GPS-denied construction hall / tunnel exit with large LIO yaw + position drift.
//! 4. Physically accurate Livox Mid-360 FOV (`[-7°, +52°]` upright & 45°-tilted) indoor rooms
//!    and halls vs. open urban street canyons.
//! 5. Deep urban canyon (UrbanNav-style) with NLOS multipath spikes, RTCM staleness, baseline
//!    cycle slips, and outage-recovery `reloc_seed` gating.
//! 6. Offline SaveMap GNC PGO over 380 m loop with 40% indoor gap + 25% gross multipath spikes
//!    in both dual-antenna and single-antenna (`has_yaw = false`) modes.

use std::f64::consts::PI;
use std::path::Path;

use lingtu_map_opt_core::georef::{enu_to_lla, lla_to_enu, GnssKeyframePrior, MapGeoRef};
use lingtu_map_opt_core::pgo::{
    solve_gravity_pgo_with_gnss_alignment, LtMapOptEdge, LtMapOptPgoConfig, LT_MAP_OPT_KERNEL_L2,
    LT_MAP_OPT_PGO_OK, LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
};
use lingtu_map_opt_core::se3::{between_poses, quat_from_rot, rot_from_pose, LtMapOptPose};
use lingtu_slam_core::math::quat_wxyz_to_rot;
use lingtu_slam_rt::gnss_fusion::{
    compute_sky_occlusion_ratio, detect_indoor_ceiling, GnssFusionConfig, GnssFusionEngine,
    GnssScanContext, FIX_TYPE_NO_FIX, FIX_TYPE_RTK_FIXED, FIX_TYPE_RTK_FLOAT, FIX_TYPE_SINGLE,
};
use lingtu_slam_rt::map_chunks::ChunkPoint;
use lingtu_slam_rt::types::{GnssFixSample, GnssHeadingSample, Pose3d};

const ORIGIN_LLA: [f64; 3] = [31.3025, 121.5092, 6.0];

fn wrap_pi(mut a: f64) -> f64 {
    a = (a + PI).rem_euclid(2.0 * PI) - PI;
    if a <= -PI {
        a + 2.0 * PI
    } else {
        a
    }
}

fn pose_from_xyzyaw(x: f64, y: f64, z: f64, yaw: f64) -> Pose3d {
    let half = 0.5 * yaw;
    Pose3d {
        x,
        y,
        z,
        qx: 0.0,
        qy: 0.0,
        qz: half.sin(),
        qw: half.cos(),
    }
}

fn lt_pose_from_xyzyaw(x: f64, y: f64, z: f64, yaw: f64) -> LtMapOptPose {
    let (s, c) = yaw.sin_cos();
    let q = quat_from_rot(&[[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]);
    LtMapOptPose {
        x,
        y,
        z,
        qw: q[0],
        qx: q[1],
        qy: q[2],
        qz: q[3],
    }
}

fn compose(a: &Pose3d, b: &Pose3d) -> Pose3d {
    let ra = quat_wxyz_to_rot([a.qw, a.qx, a.qy, a.qz]).unwrap();
    let rb = quat_wxyz_to_rot([b.qw, b.qx, b.qy, b.qz]).unwrap();
    let mut r = [[0.0_f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = ra[i][0] * rb[0][j] + ra[i][1] * rb[1][j] + ra[i][2] * rb[2][j];
        }
    }
    let t = [
        a.x + ra[0][0] * b.x + ra[0][1] * b.y + ra[0][2] * b.z,
        a.y + ra[1][0] * b.x + ra[1][1] * b.y + ra[1][2] * b.z,
        a.z + ra[2][0] * b.x + ra[2][1] * b.y + ra[2][2] * b.z,
    ];
    let q = quat_from_rot(&r);
    Pose3d {
        x: t[0],
        y: t[1],
        z: t[2],
        qx: q[1],
        qy: q[2],
        qz: q[3],
        qw: q[0],
    }
}

fn make_fix(stamp_s: f64, enu: [f64; 3], fix_type: i32, rtcm_age_s: f64) -> GnssFixSample {
    let (lat, lon, alt) = enu_to_lla(enu, ORIGIN_LLA[0], ORIGIN_LLA[1], ORIGIN_LLA[2]);
    let v = match fix_type {
        FIX_TYPE_RTK_FIXED => 0.0004,
        FIX_TYPE_RTK_FLOAT => 0.09,
        _ => 4.0,
    };
    GnssFixSample {
        stamp_s,
        latitude: lat,
        longitude: lon,
        altitude: alt,
        fix_type,
        position_covariance: [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v * 2.0],
        num_sat: 28,
        num_sat_used: 20,
        hdop: 0.8,
        rtcm_age_s,
    }
}

fn make_heading(stamp_s: f64, yaw_enu_rad: f64, baseline_m: f64, fix_type: i32) -> GnssHeadingSample {
    GnssHeadingSample {
        stamp_s,
        yaw_enu_rad,
        yaw_std_rad: 0.6_f64.to_radians(),
        heading_deg: 0.0,
        pitch_rad: 0.0,
        baseline_m,
        heading_fix_type: fix_type,
        num_sat: 24,
        num_sat_used: 18,
        rtcm_age_s: 0.4,
        valid: true,
    }
}

/// Deterministic LCG pseudo-random helper in `[-1.0, 1.0]` (zero external crates).
fn prng_signed(state: &mut u64) -> f64 {
    *state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
    let u = ((*state >> 33) as f64) / (u32::MAX as f64);
    2.0 * u - 1.0
}

/// Load and linearly densify `sim/evaluation/data/legkilo_outdoor/slope_trajectory.csv`
/// to `dt_s` resolution, shifted so epoch 0 starts at `(0, 0, 0)`.
fn load_slope_trajectory(dt_s: f64) -> Vec<(f64, [f64; 3], f64)> {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let csv_path = manifest_dir.join("../../../../sim/evaluation/data/legkilo_outdoor/slope_trajectory.csv");
    let raw = std::fs::read_to_string(&csv_path)
        .unwrap_or_else(|e| panic!("failed reading {}: {e}", csv_path.display()));
    let mut knots: Vec<(f64, [f64; 3])> = Vec::new();
    for line in raw.lines().skip(1) {
        let cols: Vec<&str> = line.split(',').collect();
        if cols.len() < 4 {
            continue;
        }
        let t: f64 = cols[0].trim().parse().unwrap();
        let x: f64 = cols[1].trim().parse().unwrap();
        let y: f64 = cols[2].trim().parse().unwrap();
        let z: f64 = cols[3].trim().parse().unwrap();
        knots.push((t, [x, y, z]));
    }
    assert!(knots.len() >= 30, "expected >= 30 slope checkpoints");
    let t0 = knots[0].0;
    let p0 = knots[0].1;
    for (t, p) in &mut knots {
        *t -= t0;
        for k in 0..3 {
            p[k] -= p0[k];
        }
    }
    let t_end = knots.last().unwrap().0;
    let mut dense = Vec::new();
    let mut t = 0.0;
    let mut seg = 0usize;
    while t <= t_end + 1e-6 {
        while seg + 2 < knots.len() && knots[seg + 1].0 < t {
            seg += 1;
        }
        let (ta, pa) = knots[seg];
        let (tb, pb) = knots[seg + 1];
        let alpha = if tb > ta { ((t - ta) / (tb - ta)).clamp(0.0, 1.0) } else { 0.0 };
        let pos = [
            pa[0] + alpha * (pb[0] - pa[0]),
            pa[1] + alpha * (pb[1] - pa[1]),
            pa[2] + alpha * (pb[2] - pa[2]),
        ];
        let yaw = (pb[1] - pa[1]).atan2(pb[0] - pa[0]);
        dense.push((t + 1.0, pos, yaw));
        t += dt_s;
    }
    dense
}

/// Synthesize drifted LTLIO odometry from ground truth by integrating body-frame increments
/// with yaw drift rate `yaw_drift_rad_s` and scale error `scale_err`.
fn synthesize_drifted_odom(
    gt: &[(f64, [f64; 3], f64)],
    yaw_drift_rad_s: f64,
    scale_err: f64,
) -> Vec<Pose3d> {
    let mut out = Vec::with_capacity(gt.len());
    let mut ox = 0.0;
    let mut oy = 0.0;
    let mut oz = 0.0;
    let mut oyaw = gt[0].2;
    out.push(pose_from_xyzyaw(ox, oy, oz, oyaw));
    for i in 1..gt.len() {
        let dt = gt[i].0 - gt[i - 1].0;
        let dx_w = gt[i].1[0] - gt[i - 1].1[0];
        let dy_w = gt[i].1[1] - gt[i - 1].1[1];
        let dz_w = gt[i].1[2] - gt[i - 1].1[2];
        let yaw_prev = gt[i - 1].2;
        let (sp, cp) = yaw_prev.sin_cos();
        // True body-frame step
        let bx = (cp * dx_w + sp * dy_w) * (1.0 + scale_err);
        let by = (-sp * dx_w + cp * dy_w) * (1.0 + scale_err);
        let dyaw = wrap_pi(gt[i].2 - yaw_prev) + yaw_drift_rad_s * dt;
        let (so, co) = oyaw.sin_cos();
        ox += co * bx - so * by;
        oy += so * bx + co * by;
        oz += dz_w;
        oyaw = wrap_pi(oyaw + dyaw);
        out.push(pose_from_xyzyaw(ox, oy, oz, oyaw));
    }
    out
}

/// Generate a realistic Livox Mid-360 raycast of a flat ceiling + walls inside a room/hall,
/// strictly respecting Mid-360 vertical FOV (`[-7°, +52°]` upright, or pitched forward by `tilt_deg`).
fn synthesize_mid360_indoor_scan(
    ceiling_z: f32,
    half_width: f32,
    tilt_deg: f32,
    open_front_door: bool,
) -> Vec<ChunkPoint> {
    let mut pts = Vec::new();
    let tilt = tilt_deg.to_radians();
    let (st, ct) = tilt.sin_cos();
    let sensor_z = 0.45_f32;
    for az_i in 0..72 {
        let az = (az_i as f32) * (std::f32::consts::TAU / 72.0);
        for el_i in -7..=52 {
            if el_i % 3 != 0 {
                continue;
            }
            let el = (el_i as f32).to_radians();
            // Ray in sensor frame
            let sx = el.cos() * az.cos();
            let sy = el.cos() * az.sin();
            let sz = el.sin();
            // Rotate sensor->body by pitch = -tilt (pitching forward/upward tilts +X up)
            let bx = ct * sx - st * sz;
            let by = sy;
            let bz = st * sx + ct * sz;

            let mut best_t = f32::INFINITY;
            // Ceiling hit
            if bz > 0.02 {
                let t_c = (ceiling_z - sensor_z) / bz;
                if t_c > 0.4 && t_c < best_t {
                    let hx = t_c * bx;
                    let hy = t_c * by;
                    if hx.abs() <= half_width && hy.abs() <= half_width {
                        best_t = t_c;
                    }
                }
            }
            // Four side walls (optionally leave +X front door open)
            if bx.abs() > 1e-4 {
                if !(open_front_door && bx > 0.0) {
                    let tx = if bx > 0.0 { half_width / bx } else { -half_width / bx };
                    if tx > 0.4 && tx < best_t {
                        let hz = sensor_z + tx * bz;
                        let hy = tx * by;
                        if hz >= 0.0 && hz <= ceiling_z && hy.abs() <= half_width {
                            best_t = tx;
                        }
                    }
                }
            }
            if by.abs() > 1e-4 {
                let ty = if by > 0.0 { half_width / by } else { -half_width / by };
                if ty > 0.4 && ty < best_t {
                    let hz = sensor_z + ty * bz;
                    let hx = ty * bx;
                    if hz >= 0.0 && hz <= ceiling_z && hx.abs() <= half_width {
                        best_t = ty;
                    }
                }
            }
            if best_t.is_finite() && best_t < 35.0 {
                pts.push(ChunkPoint {
                    x: best_t * bx,
                    y: best_t * by,
                    z: sensor_z + best_t * bz,
                    intensity: 15.0,
                });
            }
        }
    }
    pts
}

#[test]
fn stress_s1_real_380m_slope_loop_online_dual_and_single_antenna() {
    let gt = load_slope_trajectory(0.5);
    // Realistic 0.08 deg/s LTLIO yaw drift + 1.5% scale drift over 144 s (~380 m loop).
    let odoms = synthesize_drifted_odom(&gt, 0.08_f64.to_radians(), 0.015);
    let raw_end_err = (odoms.last().unwrap().x - gt.last().unwrap().1[0])
        .hypot(odoms.last().unwrap().y - gt.last().unwrap().1[1]);
    assert!(raw_end_err > 10.0, "sanity: raw LTLIO must drift > 10 m, got {raw_end_err:.2}");

    for dual_antenna in [true, false] {
        let mut cfg = GnssFusionConfig::default();
        cfg.baseline_length_nominal_m = if dual_antenna { 0.50 } else { 0.0 };
        let mut eng = GnssFusionEngine::new(cfg);
        let mut map_odom: Option<Pose3d> = None;
        let mut prev_map_body: Option<Pose3d> = None;
        let mut rng = 42_u64;
        let mut sq_err = 0.0_f64;
        let mut max_err = 0.0_f64;
        let mut max_step_jump = 0.0_f64;
        let mut evaluated = 0usize;

        // Rotate ENU by 37 deg relative to map truth to verify non-trivial ENU->map yaw.
        let true_map_to_enu_yaw = 37.0_f64.to_radians();
        let (se, ce) = true_map_to_enu_yaw.sin_cos();

        for (i, &(t, gt_pos, gt_yaw)) in gt.iter().enumerate() {
            let enu = [
                ce * gt_pos[0] - se * gt_pos[1] + 0.015 * prng_signed(&mut rng),
                se * gt_pos[0] + ce * gt_pos[1] + 0.015 * prng_signed(&mut rng),
                gt_pos[2] + 0.03 * prng_signed(&mut rng),
            ];
            let yaw_enu = wrap_pi(gt_yaw + true_map_to_enu_yaw + 0.5_f64.to_radians() * prng_signed(&mut rng));
            if dual_antenna {
                eng.feed_heading(&make_heading(t, yaw_enu, 0.50, FIX_TYPE_RTK_FIXED));
            }
            eng.feed_fix(&make_fix(t, enu, FIX_TYPE_RTK_FIXED, 0.4));
            let upd = eng.on_lidar_scan(&GnssScanContext {
                stamp_s: t,
                odom_body: odoms[i],
                current_map_odom: map_odom,
                scan_body: &[],
                map_loaded: false,
                active_mapping: false,
                lidar_degenerate: false,
                map_tracking_degraded: false,
            });
            let mut jumped_init = false;
            if let Some(u) = upd {
                map_odom = Some(u.map_odom);
                jumped_init = u.jump;
            }
            if let (Some(tf), Some(georef)) = (map_odom, eng.georef()) {
                let est = compose(&tf, &odoms[i]);
                let gt_in_locked_map = georef.enu_to_map_point([
                    ce * gt_pos[0] - se * gt_pos[1],
                    se * gt_pos[0] + ce * gt_pos[1],
                    gt_pos[2],
                ]);
                let err = (est.x - gt_in_locked_map[0]).hypot(est.y - gt_in_locked_map[1]);
                sq_err += err * err;
                max_err = max_err.max(err);
                evaluated += 1;

                if let Some(prev) = prev_map_body {
                    if !jumped_init {
                        let est_step = (est.x - prev.x).hypot(est.y - prev.y);
                        let gt_step = (gt_pos[0] - gt[i - 1].1[0]).hypot(gt_pos[1] - gt[i - 1].1[1]);
                        let jump = (est_step - gt_step).abs();
                        max_step_jump = max_step_jump.max(jump);
                    }
                }
                prev_map_body = Some(est);
            }
        }
        let rmse = (sq_err / evaluated.max(1) as f64).sqrt();
        let mode_str = if dual_antenna { "dual-antenna UM982" } else { "single-antenna UM980" };
        eprintln!(
            "[S1 {mode_str}] raw_drift={raw_end_err:.2}m | eval={evaluated} | ATE_RMSE={rmse:.3}m | MAX_ERR={max_err:.3}m | MAX_BODY_JUMP={max_step_jump:.3}m"
        );
        assert!(evaluated >= 250, "{mode_str}: georef never locked over 380 m loop");
        assert!(
            max_step_jump <= 0.25,
            "{mode_str}: lever-arm body jump exploded to {max_step_jump:.3} m (limit 0.25 m)"
        );
        assert!(rmse < 0.20, "{mode_str}: online ATE RMSE too large: {rmse:.3} m");
        assert!(max_err < 0.45, "{mode_str}: online max ATE too large: {max_err:.3} m");
    }
}

#[test]
fn stress_s2_continuous_lidar_degeneracy_slip_rescue() {
    let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());
    let mut map_odom: Option<Pose3d> = None;
    let mut odom_x = 0.0_f64;

    // Phase 1 (20 epochs, 10 s): healthy outdoor motion at 1.0 m/s -> fills 15-epoch window.
    for k in 0..20 {
        let t = 1.0 + k as f64 * 0.5;
        let true_x = k as f64 * 0.5;
        odom_x = true_x;
        eng.feed_heading(&make_heading(t, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(t, [true_x, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.3));
        if let Some(u) = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: pose_from_xyzyaw(odom_x, 0.0, 0.0, 0.0),
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
    }
    assert!(map_odom.is_some());

    // Phase 2 (10 s at 5 Hz = 50 epochs, matching UM982/UM980 native rate, plus a 0.50 m
    // single-epoch LIO freeze burst that previously deadlocked Layer 3 > max_delta_pos_err_m):
    // open plaza / flat wall degeneracy where LTLIO slips 80%.
    let mut sq_err = 0.0_f64;
    let mut max_err = 0.0_f64;
    let mut accepted_updates = 0usize;
    let mut true_x = 19.0 * 0.5;
    let mut t = 11.0;
    for k in 0..50 {
        let dt = if k == 0 { 0.5 } else { 0.2 };
        let step_true = if k == 0 { 0.55 } else { 0.24 }; // 1.2 m/s; k=0 has 0.50 m slip > 0.35 m!
        let step_odom = if k == 0 { 0.05 } else { 0.048 };
        t += dt;
        true_x += step_true;
        odom_x += step_odom;
        eng.feed_heading(&make_heading(t, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(t, [true_x, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.3));
        if let Some(u) = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: pose_from_xyzyaw(odom_x, 0.0, 0.0, 0.0),
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: true,
            map_tracking_degraded: true,
        }) {
            map_odom = Some(u.map_odom);
            accepted_updates += 1;
        }
        let est = compose(&map_odom.unwrap(), &pose_from_xyzyaw(odom_x, 0.0, 0.0, 0.0));
        let err = (est.x - true_x).hypot(est.y);
        sq_err += err * err;
        max_err = max_err.max(err);
    }
    let rmse = (sq_err / 50.0).sqrt();
    eprintln!(
        "[S2 LiDAR degeneracy slip] accepted={accepted_updates}/50 | ATE_RMSE={rmse:.3}m | MAX_ERR={max_err:.3}m"
    );
    assert!(
        accepted_updates >= 48,
        "GNSS degeneracy rescue deadlocked! only {accepted_updates}/50 updates accepted"
    );
    assert!(rmse < 0.12, "degeneracy rescue ATE RMSE too high: {rmse:.3} m");
    assert!(max_err < 0.25, "degeneracy rescue max error too high: {max_err:.3} m");
}

#[test]
fn stress_s3_400s_indoor_hall_exit_with_yaw_and_pos_drift() {
    let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());
    let mut map_odom: Option<Pose3d> = None;

    // Phase 1: 18 outdoor epochs filling the 15-epoch sliding window at T_pre = I.
    for k in 0..18 {
        let t = 1.0 + k as f64 * 0.5;
        let x = k as f64 * 0.5;
        eng.feed_heading(&make_heading(t, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(t, [x, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.3));
        if let Some(u) = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: pose_from_xyzyaw(x, 0.0, 0.0, 0.0),
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
    }

    // Phase 2: 400 s inside GPS-denied Construction Hall (no GNSS fixes).
    // LTLIO drifts +3.0 m in XY and +22 deg in yaw by exit time t = 415.0 s!
    let drift_yaw = 22.0_f64.to_radians();
    let (sd, cd) = drift_yaw.sin_cos();
    let mut first_converged_epoch: Option<usize> = None;
    let mut final_err = f64::INFINITY;
    let mut relocked_updates = 0usize;

    // Phase 3: exit outdoors walking East at 1.2 m/s (5 Hz RTK = 0.2 s/epoch) for 10 s (50 epochs).
    let mut prev_est: Option<Pose3d> = None;
    let mut max_body_jump = 0.0_f64;
    for k in 0..50 {
        let t = 415.0 + k as f64 * 0.2;
        let dx = k as f64 * 0.24;
        let true_x = 120.0 + dx;
        let true_y = 20.0;
        // Odom moves along rotated direction (yaw drift 22 deg) + offset (-3.0, +2.0)
        let odom_x = 117.0 + cd * dx;
        let odom_y = 22.0 + sd * dx;
        let odom_pose = pose_from_xyzyaw(odom_x, odom_y, 0.0, drift_yaw);

        eng.feed_heading(&make_heading(t, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(t, [true_x, true_y, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
        if let Some(u) = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: odom_pose,
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
            relocked_updates += 1;
        }
        let est = compose(&map_odom.unwrap(), &odom_pose);
        if let Some(prev) = prev_est {
            let body_step = (est.x - prev.x).hypot(est.y - prev.y);
            // Expected step is ~0.24 m motion + <= 0.15 m smooth correction -> <= 0.42 m.
            max_body_jump = max_body_jump.max((body_step - 0.24).abs());
        }
        prev_est = Some(est);
        let err = (est.x - true_x).hypot(est.y - true_y);
        if first_converged_epoch.is_none() && err < 0.25 {
            first_converged_epoch = Some(k);
        }
        final_err = err;
    }
    eprintln!(
        "[S3 400s hall exit] relocked_updates={relocked_updates}/50 | converge_epoch={first_converged_epoch:?} | final_err={final_err:.3}m | max_body_jump={max_body_jump:.3}m"
    );
    assert!(
        relocked_updates >= 48,
        "post-hall relock rejected by stale yaw vec_err! updates={relocked_updates}/50"
    );
    assert!(
        max_body_jump <= 0.20,
        "lever-arm teleportation during r=122m yaw recovery! max_body_jump={max_body_jump:.3} m"
    );
    assert!(
        final_err < 0.10,
        "stale pre-tunnel window poisoned recovery! final_err={final_err:.3} m"
    );
}

#[test]
fn stress_s4_mid360_real_fov_indoor_guard_vs_urban_canyon() {
    // 1. Upright Mid-360 (FOV [-7, +52 deg]) in 3 m indoor room
    let room_upright = synthesize_mid360_indoor_scan(3.0, 4.0, 0.0, false);
    // 2. Upright Mid-360 in 6 m tall construction hall (ISPRS RTK-SLAM Construction Hall)
    let hall_upright = synthesize_mid360_indoor_scan(6.0, 8.0, 0.0, true);
    // 3. 45-deg pitched Mid-360 (Thunder V4 / Go2 mount) in 3 m room
    let room_tilted = synthesize_mid360_indoor_scan(3.0, 4.0, 45.0, false);
    // 4. Open urban street canyon: tall walls at y = +-5.5 m, open along +-X and zenith sky
    let mut street_canyon = Vec::new();
    for i in -12..=12 {
        for iz in 1..=9 {
            let x = i as f32 * 0.5;
            let z = iz as f32 * 1.1;
            street_canyon.push(ChunkPoint { x, y: 5.5, z, intensity: 10.0 });
            street_canyon.push(ChunkPoint { x, y: -5.5, z, intensity: 10.0 });
        }
    }

    let c_room_u = detect_indoor_ceiling(&room_upright);
    let c_hall_u = detect_indoor_ceiling(&hall_upright);
    let c_room_t = detect_indoor_ceiling(&room_tilted);
    let c_canyon = detect_indoor_ceiling(&street_canyon);
    eprintln!(
        "[S4 Mid-360 FOV] room_upright={c_room_u} hall_upright={c_hall_u} room_tilted={c_room_t} street_canyon={c_canyon}"
    );
    assert!(c_room_u, "upright Mid-360 3 m room MUST trigger indoor ceiling guard");
    assert!(c_hall_u, "upright Mid-360 6 m construction hall MUST trigger indoor ceiling guard");
    assert!(c_room_t, "45-deg tilted Mid-360 room MUST trigger indoor ceiling guard");
    assert!(!c_canyon, "open urban street canyon MUST NOT trigger indoor ceiling guard");

    // Verify `indoor_occlusion_threshold` actually hard-gates enclosed 360-deg occlusion
    // even when ceiling points are beyond ceiling height range (e.g. 16 m tall glass atrium).
    let mut tall_atrium = Vec::new();
    for az_i in 0..72 {
        let az = (az_i as f32) * std::f32::consts::TAU / 72.0;
        for iz in 1..=6 {
            let z = 8.0 + iz as f32 * 1.5; // 9.5..17.0 m enclosing walls at r=10 m (> 40 deg)
            tall_atrium.push(ChunkPoint {
                x: 10.0 * az.cos(),
                y: 10.0 * az.sin(),
                z,
                intensity: 10.0,
            });
        }
    }
    let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());
    eng.feed_heading(&make_heading(1.0, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
    eng.feed_fix(&make_fix(1.0, [0.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
    let upd = eng.on_lidar_scan(&GnssScanContext {
        stamp_s: 1.0,
        odom_body: Pose3d::default(),
        current_map_odom: None,
        scan_body: &tall_atrium,
        map_loaded: false,
        active_mapping: true,
        lidar_degenerate: false,
        map_tracking_degraded: false,
    });
    assert!(
        eng.is_indoor_occluded() && upd.is_none() && eng.recorded_observation_count() == 0,
        "sky_occlusion={} >= indoor_occlusion_threshold=0.80 must hard-gate GNSS!",
        eng.sky_occlusion_ratio()
    );
}

#[test]
fn stress_s5_urban_canyon_multipath_and_outage_reloc_seed_gate() {
    let mut cfg = GnssFusionConfig::default();
    cfg.baseline_length_nominal_m = 0.50;
    cfg.baseline_length_tol_m = 0.04;
    let mut eng = GnssFusionEngine::new(cfg);

    // Load a georeferenced map so `reloc_seed` is active.
    let tmp = std::env::temp_dir().join("lingtu_gnss_stress_s5");
    let _ = std::fs::create_dir_all(&tmp);
    let georef = MapGeoRef {
        origin_lat_deg: ORIGIN_LLA[0],
        origin_lon_deg: ORIGIN_LLA[1],
        origin_alt_m: ORIGIN_LLA[2],
        t_enu_to_map_m: [0.0, 0.0, 0.0],
        yaw_enu_to_map_rad: 0.0,
        source: "test".to_owned(),
        rms_m: 0.02,
        sample_count: 50,
        locked: true,
        ..MapGeoRef::default()
    };
    lingtu_map_opt_core::georef::write_georef_json(&tmp.join("georef.json"), &georef).unwrap();
    assert!(eng.load_map_georef(&tmp, false));

    // Normal epoch -> outage via NO_FIX -> multipath RTK_FLOAT arrives during recovery!
    eng.feed_fix(&make_fix(1.0, [0.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.3));
    eng.on_lidar_scan(&GnssScanContext {
        stamp_s: 1.0,
        odom_body: Pose3d::default(),
        current_map_odom: None,
        scan_body: &[],
        map_loaded: true,
        active_mapping: false,
        lidar_degenerate: false,
        map_tracking_degraded: false,
    });
    // Outage enters recovery
    assert!(!eng.feed_fix(&make_fix(2.0, [1.0, 0.0, 0.0], FIX_TYPE_NO_FIX, 0.3)));
    // Unconfirmed noisy RTK_FLOAT (or stale RTCM demoted to FLOAT) arrives right after outage!
    assert!(eng.feed_fix(&make_fix(3.0, [18.0, -12.0, 0.0], FIX_TYPE_RTK_FLOAT, 0.3)));
    let leaked_float_seed = eng.reloc_seed(3.1, &Pose3d::default());
    eprintln!("[S5 outage float reloc_seed] leaked={}", leaked_float_seed.is_some());
    assert!(
        leaked_float_seed.is_none(),
        "unconfirmed RTK_FLOAT during outage recovery MUST NOT emit a reloc_seed!"
    );

    // Also verify stale RTCM demotes FIXED -> FLOAT and blocks outage exit, and multipath
    // 18% spikes in a 60-epoch urban canyon run keep ATE bounded.
    let mut eng2 = GnssFusionEngine::new(GnssFusionConfig {
        baseline_length_nominal_m: 0.50,
        baseline_length_tol_m: 0.04,
        ..GnssFusionConfig::default()
    });
    let mut map_odom: Option<Pose3d> = None;
    let mut max_err = 0.0_f64;
    for k in 0..60 {
        let t = 1.0 + k as f64 * 0.5;
        let true_x = k as f64 * 0.45;
        let odom_x = true_x * 0.99; // 1% odom scale drift
        let is_spike = k > 4 && k % 6 == 0;
        let is_stale_rtcm = k > 10 && k % 11 == 0;
        let is_single = k > 15 && k % 13 == 0;
        let enu_x = if is_spike { true_x + 15.0 } else { true_x };
        let enu_y = if is_spike { -12.0 } else { 0.0 };
        let fix_type = if is_single { FIX_TYPE_SINGLE } else { FIX_TYPE_RTK_FIXED };
        let rtcm_age = if is_stale_rtcm { 8.5 } else { 0.4 };
        let baseline = if is_spike { 0.65 } else { 0.50 }; // cycle slip on spike
        eng2.feed_heading(&make_heading(t, if is_spike { 1.8 } else { 0.0 }, baseline, FIX_TYPE_RTK_FIXED));
        eng2.feed_fix(&make_fix(t, [enu_x, enu_y, 0.0], fix_type, rtcm_age));
        if let Some(u) = eng2.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: pose_from_xyzyaw(odom_x, 0.0, 0.0, 0.0),
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
        if let Some(tf) = map_odom {
            let est = compose(&tf, &pose_from_xyzyaw(odom_x, 0.0, 0.0, 0.0));
            max_err = max_err.max((est.x - true_x).hypot(est.y));
        }
    }
    eprintln!("[S5 urban canyon 18% spikes] max_err={max_err:.3}m");
    assert!(max_err < 0.35, "urban canyon spikes corrupted trajectory: max_err={max_err:.3} m");
    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn stress_s6_offline_savemap_pgo_380m_40pct_indoor_25pct_multipath() {
    let gt = load_slope_trajectory(1.0); // ~145 keyframes across 380 m loop
    let odoms = synthesize_drifted_odom(&gt, 0.12_f64.to_radians(), 0.02);
    let initial_poses: Vec<LtMapOptPose> = odoms
        .iter()
        .map(|p| {
            let r = quat_wxyz_to_rot([p.qw, p.qx, p.qy, p.qz]).unwrap();
            let yaw = r[1][0].atan2(r[0][0]);
            lt_pose_from_xyzyaw(p.x, p.y, p.z, yaw)
        })
        .collect();
    let raw_max_err = initial_poses
        .iter()
        .zip(gt.iter())
        .map(|(p, (_, g, _))| (p.x - g[0]).hypot(p.y - g[1]))
        .fold(0.0_f64, f64::max);
    assert!(raw_max_err > 20.0, "sanity: raw odom max drift > 20 m, got {raw_max_err:.2}");

    // Sequential odometry edges
    let mut edges = Vec::new();
    for i in 1..initial_poses.len() {
        let rel = between_poses(initial_poses[i - 1], initial_poses[i]);
        let mut info = [0.0_f64; 21];
        info[0] = 200.0;
        info[6] = 200.0;
        info[11] = 200.0;
        info[15] = 400.0;
        info[18] = 400.0;
        info[20] = 400.0;
        edges.push(LtMapOptEdge {
            from_index: i - 1,
            to_index: i,
            pose_from_to: rel,
            information_upper: info,
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            _pad: 0,
            robust_delta: 0.0,
        });
    }

    let true_map_to_enu_yaw = -63.0_f64.to_radians();
    let (se, ce) = true_map_to_enu_yaw.sin_cos();

    for has_yaw in [true, false] {
        let mut rng = 777_u64;
        let mut priors = Vec::new();
        for (i, &(_, g, gt_yaw)) in gt.iter().enumerate() {
            // 40% contiguous GPS-denied indoor hall in the middle of the loop!
            if i >= 45 && i < 103 {
                continue;
            }
            let is_multipath = i > 5 && i % 4 == 0; // 25% gross 12-25 m NLOS spikes!
            let ex = ce * g[0] - se * g[1] + if is_multipath { 18.0 * prng_signed(&mut rng) } else { 0.02 * prng_signed(&mut rng) };
            let ey = se * g[0] + ce * g[1] + if is_multipath { 18.0 * prng_signed(&mut rng) } else { 0.02 * prng_signed(&mut rng) };
            let ez = g[2] + 0.04 * prng_signed(&mut rng);
            priors.push(GnssKeyframePrior {
                node_index: i,
                enu_xyz: [ex, ey, ez],
                pos_info: [400.0, 400.0, 100.0],
                has_yaw,
                yaw_enu_rad: wrap_pi(gt_yaw + true_map_to_enu_yaw),
                yaw_info: if has_yaw { 200.0 } else { 0.0 },
                fix_type: FIX_TYPE_RTK_FIXED,
            });
        }
        let cfg = LtMapOptPgoConfig {
            max_iterations: 40,
            relative_error_tol: 1e-9,
            absolute_error_tol: 1e-9,
            max_gravity_error_rad: 0.05,
            lambda_initial: 1e-5,
            lambda_factor: 10.0,
            robust_delta: 0.0,
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            linear_solver: LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
            pcg_max_iterations: 200,
            _pad: 0,
            pcg_tolerance: 1e-10,
        };
        let (solved, refined_georef, rep) = solve_gravity_pgo_with_gnss_alignment(
            &initial_poses,
            &initial_poses,
            &edges,
            &priors,
            MapGeoRef {
                origin_lat_deg: ORIGIN_LLA[0],
                origin_lon_deg: ORIGIN_LLA[1],
                origin_alt_m: ORIGIN_LLA[2],
                ..MapGeoRef::default()
            },
            2.5,
            &cfg,
        );
        eprintln!(
            "[S6 rep has_yaw={has_yaw}] status={} iters={} converged={} init_cost={:.3e} final_cost={:.3e}",
            rep.status, rep.iterations, rep.converged, rep.initial_cost, rep.final_cost
        );
        assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "PGO failed (has_yaw={has_yaw})");
        // Compare solved poses against ground truth projected into the solved map frame.
        let mut sq = 0.0_f64;
        let mut max_e = 0.0_f64;
        for (p, &(_, g, _)) in solved.iter().zip(gt.iter()) {
            let gt_enu = [ce * g[0] - se * g[1], se * g[0] + ce * g[1], g[2]];
            let gt_map = refined_georef.enu_to_map_point(gt_enu);
            let e = (p.x - gt_map[0]).hypot(p.y - gt_map[1]);
            sq += e * e;
            max_e = max_e.max(e);
        }
        let rmse = (sq / solved.len() as f64).sqrt();
        let _ = rot_from_pose(solved[0]);
        eprintln!(
            "[S6 SaveMap GNC PGO has_yaw={has_yaw}] raw_max_drift={raw_max_err:.2}m | PGO_RMSE={rmse:.3}m | PGO_MAX={max_e:.3}m | georef_rms={:.3}m",
            refined_georef.rms_m
        );
        assert!(rmse < 0.85, "PGO RMSE too high (has_yaw={has_yaw}): {rmse:.3} m");
    }
}

#[test]
fn stress_s7_single_antenna_doorway_multipath_yaw_and_z_spike_guard() {
    // Reproduces the exact real-world failure observed on ISPRS RTK-SLAM construction_seq2
    // at t = 110..112 s when walking into the construction hall doorway at 10 Hz with a
    // single-antenna UM980: gradual 0.25 m lateral doorway multipath + 0.40 m Z jump must
    // NOT twist `map_odom` yaw by > 1 deg or pull Z by > 0.25 m before entering the hall.
    let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());
    let mut map_odom: Option<Pose3d> = None;

    // 1. Walk 14 m East outdoors at 10 Hz (0.1 m/epoch) so single-antenna georef locks cleanly.
    for k in 0..140 {
        let t = 1.0 + k as f64 * 0.1;
        let x = k as f64 * 0.1;
        eng.feed_fix(&make_fix(t, [x, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
        if let Some(u) = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: pose_from_xyzyaw(x, 0.0, 0.0, 0.0),
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
    }
    assert!(eng.georef().is_some(), "single-antenna georef must lock by 14 m");
    let pre_tf = map_odom.expect("map_odom initialized");
    let pre_yaw = {
        let r = quat_wxyz_to_rot([pre_tf.qw, pre_tf.qx, pre_tf.qy, pre_tf.qz]).unwrap();
        r[1][0].atan2(r[0][0])
    };

    // 2. Doorway approach (15 epochs = 1.5 s @ 10 Hz): gradual 0.25 m lateral drift + sudden
    //    +0.40 m vertical multipath spike at k = 5 (matching construction_seq2 t = 110.5 s).
    for k in 0..15 {
        let t = 15.0 + k as f64 * 0.1;
        let x = 14.0 + k as f64 * 0.1;
        let lateral_mp = -0.25 * (k as f64 / 14.0);
        let z_mp = if k >= 5 { 0.45 * ((k - 4) as f64).min(3.0) } else { 0.0 };
        eng.feed_fix(&make_fix(t, [x, lateral_mp, z_mp], FIX_TYPE_RTK_FIXED, 0.4));
        if let Some(u) = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: pose_from_xyzyaw(x, 0.0, 0.0, 0.0),
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
    }

    let post_tf = map_odom.unwrap();
    let post_yaw = {
        let r = quat_wxyz_to_rot([post_tf.qw, post_tf.qx, post_tf.qy, post_tf.qz]).unwrap();
        r[1][0].atan2(r[0][0])
    };
    let dyaw_deg = wrap_pi(post_yaw - pre_yaw).to_degrees().abs();
    // Walk 65 m into GPS-denied hall using `post_tf`: check resulting position error!
    let hall_pose = compose(&post_tf, &pose_from_xyzyaw(80.0, 0.0, 0.0, 0.0));
    let hall_err_xy = (hall_pose.x - 80.0).hypot(hall_pose.y);
    let hall_err_z = hall_pose.z.abs();
    eprintln!(
        "[S7 doorway multipath guard] dyaw={dyaw_deg:.3}deg | hall_65m_xy={hall_err_xy:.3}m | hall_z={hall_err_z:.3}m"
    );
    assert!(dyaw_deg < 0.5, "single-antenna doorway multipath twisted yaw by {dyaw_deg:.2} deg!");
    assert!(hall_err_z < 0.20, "vertical Z multipath spike poisoned hall height: {hall_err_z:.3} m!");
    assert!(hall_err_xy < 0.30, "doorway yaw kink propagated into 65 m hall: {hall_err_xy:.3} m!");
}

#[test]
fn stress_s8_canopy_float_and_degraded_false_fix_blocked_when_lidar_healthy() {
    // Reproduces the exact Stuttgart park canopy failure observed on stadtgarten_seq2
    // (t = 365..425 s and t = 630..670 s): degraded `status=4` (herr = 0.08 m > 0.05 m)
    // and `RTK_FLOAT` (herr = 0.65 m) with 0.65 m correlated canopy bias must NOT drag
    // healthy LTLIO or poison `recorded_obs` for SaveMap PGO.
    let mut eng_online = GnssFusionEngine::new(GnssFusionConfig::default());
    let mut eng_map = GnssFusionEngine::new(GnssFusionConfig::default());
    let mut map_odom: Option<Pose3d> = None;

    // 1. Open sky: 120 epochs @ 10 Hz -> single-antenna georef locks cleanly.
    for k in 0..120 {
        let t = 1.0 + k as f64 * 0.1;
        let x = k as f64 * 0.1;
        let fix = make_fix(t, [x, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4);
        eng_online.feed_fix(&fix);
        eng_map.feed_fix(&fix);
        let odom = pose_from_xyzyaw(x, 0.0, 0.0, 0.0);
        if let Some(u) = eng_online.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: odom,
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
        eng_map.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: odom,
            current_map_odom: None,
            scan_body: &[],
            map_loaded: false,
            active_mapping: true,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
    }
    assert!(eng_online.georef().is_some());
    let pre_recorded = eng_map.recorded_observation_count();

    // 2. Dense tree canopy (60 epochs = 6 s): first 30 epochs have degraded false-Fix
    //    (status=4, herr=0.085 m, +0.65 m bias); next 30 epochs are RTK_FLOAT (+0.75 m bias).
    for k in 0..60 {
        let t = 13.0 + k as f64 * 0.1;
        let x = 12.0 + k as f64 * 0.1;
        let mut fix = if k < 30 {
            let mut f = make_fix(t, [x + 0.65, 0.55, 0.60], FIX_TYPE_RTK_FIXED, 0.4);
            f.position_covariance[0] = 0.085 * 0.085;
            f.position_covariance[4] = 0.085 * 0.085;
            f
        } else {
            make_fix(t, [x + 0.75, 0.65, 0.70], FIX_TYPE_RTK_FLOAT, 0.4)
        };
        fix.num_sat_used = 18;
        eng_online.feed_fix(&fix);
        eng_map.feed_fix(&fix);
        let odom = pose_from_xyzyaw(x, 0.0, 0.0, 0.0);
        if let Some(u) = eng_online.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: odom,
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
        eng_map.on_lidar_scan(&GnssScanContext {
            stamp_s: t,
            odom_body: odom,
            current_map_odom: None,
            scan_body: &[],
            map_loaded: false,
            active_mapping: true,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
    }

    let est = compose(&map_odom.unwrap(), &pose_from_xyzyaw(18.0, 0.0, 0.0, 0.0));
    let err_3d = ((est.x - 18.0).powi(2) + est.y.powi(2) + est.z.powi(2)).sqrt();
    let canopy_recorded = eng_map.recorded_observation_count() - pre_recorded;
    eprintln!(
        "[S8 canopy Float/false-Fix gate] healthy_err_3d={err_3d:.4}m | canopy_priors_recorded={canopy_recorded}"
    );
    assert!(err_3d < 0.05, "canopy Float/false-Fix dragged healthy LTLIO by {err_3d:.3} m!");
    assert_eq!(canopy_recorded, 0, "canopy Float/false-Fix poisoned SaveMap gnss_priors!");
}

#[test]
fn stress_s9_rear_shadow_indoor_guard_timestamp_interp_and_two_pass_lever_arm() {
    // (a) Single contiguous 120-deg rear operator/chassis shadow indoors MUST trigger
    // indoor_guard, while a two-ended open street canyon stays false.
    let full_hall = synthesize_mid360_indoor_scan(6.0, 8.0, 0.0, true);
    // Drop a contiguous 120-deg rear wedge (azimuth in [-pi/3, +pi/3] behind the rig).
    let shadowed_hall: Vec<ChunkPoint> = full_hall
        .into_iter()
        .filter(|p| {
            let az = (p.y as f64).atan2(p.x as f64);
            az.abs() > std::f64::consts::FRAC_PI_3
        })
        .collect();
    let occ_shadow = compute_sky_occlusion_ratio(&shadowed_hall, 30.0);
    let ceil_shadow = detect_indoor_ceiling(&shadowed_hall);

    let mut canyon = Vec::new();
    for i in -12..=12 {
        for iz in 1..=9 {
            let x = i as f32 * 0.5;
            let z = iz as f32 * 1.1;
            canyon.push(ChunkPoint { x, y: 5.5, z, intensity: 10.0 });
            canyon.push(ChunkPoint { x, y: -5.5, z, intensity: 10.0 });
        }
    }
    let occ_canyon = compute_sky_occlusion_ratio(&canyon, 30.0);
    let ceil_canyon = detect_indoor_ceiling(&canyon);
    eprintln!(
        "[S9a rear-shadow guard] hall_shadow_occ={occ_shadow:.2} hall_shadow_ceil={ceil_shadow} | canyon_occ={occ_canyon:.2} canyon_ceil={ceil_canyon}"
    );
    assert!(
        ceil_shadow || occ_shadow >= 0.80,
        "120-deg rear-shadowed indoor hall failed to trigger indoor guard!"
    );
    assert!(
        !ceil_canyon && occ_canyon < 0.80,
        "two-ended open street canyon falsely triggered indoor guard!"
    );

    // (b) Timestamp interpolation removes 40 ms LiDAR-vs-GNSS lag at 2.0 m/s
    // AND 2-pass SVD handles horizontal lever arm [0.25, -0.10, 0.30] with arbitrary startup yaw.
    let mut cfg = GnssFusionConfig::default();
    cfg.antenna_offset_body_m = [0.25, -0.10, 0.30];
    let mut eng = GnssFusionEngine::new(cfg);
    let mut map_odom: Option<Pose3d> = None;

    // Robot moves along +X in odom at 2.0 m/s, while true ENU heading is +50 deg (arbitrary yaw).
    let true_enu_yaw = 50.0_f64.to_radians();
    let (sy, cy) = true_enu_yaw.sin_cos();
    let speed = 2.0; // m/s -> 40 ms lag = 8.0 cm if uninterpolated!
    let mut last_err = f64::INFINITY;
    for k in 0..120 {
        let t_scan = 1.0 + k as f64 * 0.1;
        let t_fix = t_scan - 0.04; // 40 ms earlier than scan end, matching real Mid-360 scans
        let s_scan = speed * (t_scan - 1.0);
        let s_fix = (speed * (t_fix - 1.0)).max(0.0);
        let body_enu_at_fix = [cy * s_fix, sy * s_fix, 0.0];
        // Antenna ENU = body_enu + R(0, 0, true_enu_yaw) * lever_arm
        let ant_enu = [
            body_enu_at_fix[0] + cy * 0.25 - sy * (-0.10),
            body_enu_at_fix[1] + sy * 0.25 + cy * (-0.10),
            body_enu_at_fix[2] + 0.30,
        ];
        if k > 0 {
            eng.feed_fix(&make_fix(t_fix, ant_enu, FIX_TYPE_RTK_FIXED, 0.3));
        }
        let odom_pose = pose_from_xyzyaw(s_scan, 0.0, 0.0, 0.0);
        if let Some(u) = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: t_scan,
            odom_body: odom_pose,
            current_map_odom: map_odom,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        }) {
            map_odom = Some(u.map_odom);
        }
        if let (Some(tf), Some(g)) = (map_odom, eng.georef()) {
            let est_map = compose(&tf, &odom_pose);
            let est_local_enu = g.map_to_enu_point([est_map.x, est_map.y, est_map.z]);
            let (lat, lon, alt) = enu_to_lla(
                est_local_enu,
                g.origin_lat_deg,
                g.origin_lon_deg,
                g.origin_alt_m,
            );
            let est_global_enu =
                lla_to_enu(lat, lon, alt, ORIGIN_LLA[0], ORIGIN_LLA[1], ORIGIN_LLA[2]);
            let true_enu_now = [cy * s_scan, sy * s_scan, 0.0];
            last_err =
                (est_global_enu[0] - true_enu_now[0]).hypot(est_global_enu[1] - true_enu_now[1]);
        }
    }
    let georef = eng.georef().expect("single-antenna 2-pass SVD must lock");
    let yaw_err_deg = wrap_pi(georef.yaw_enu_to_map_rad - (-true_enu_yaw)).to_degrees().abs();
    eprintln!(
        "[S9b interp + 2-pass lever arm] final_xy_err={last_err:.4}m | yaw_err={yaw_err_deg:.3}deg | georef_rms={:.4}m",
        georef.rms_m
    );
    assert!(
        last_err < 0.02,
        "40 ms lag or horizontal lever arm left {last_err:.4} m bias (uninterpolated ~0.08 m)!"
    );
    assert!(yaw_err_deg < 0.25, "2-pass SVD yaw error too high: {yaw_err_deg:.3} deg");
}
