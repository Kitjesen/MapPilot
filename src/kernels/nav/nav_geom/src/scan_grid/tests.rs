use super::*;
use crate::body::LtNavBodyPart;
use std::time::Instant;

fn set_bit(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
    let idx = (z * sy + y) * sx + x;
    buf[idx >> 3] |= 1u8 << (idx & 7);
}

fn make_cfg(sx: i32, sy: i32, sz: i32, res: f64) -> LtScanGridConfig {
    LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: res,
        cylinder_offset: 0.18,
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.8,
        max_departure_yaw_rate_rad_s: 1.0,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: [0.0, 0.0, 0.5],
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-2.0, -2.0, 0.0],
        aabb_max: [
            -2.0 + (sx as f64) * res,
            -2.0 + (sy as f64) * res,
            (sz as f64) * res,
        ],
        grid_from_planning_translation: [0.0, 0.0, 0.0],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    }
}

fn make_test_grid(
    sx: i32,
    sy: i32,
    sz: i32,
    res: f64,
    no_go: &[LtScanNoGoBox],
    preds: &[LtScanPrediction],
    body: Option<ScanBody>,
    terrain: Option<Arc<NavTerrain>>,
) -> ScanGrid {
    let cfg = make_cfg(sx, sy, sz, res);
    ScanGrid::from_parts(
        &cfg,
        Vec::new(),
        no_go.to_vec(),
        preds.to_vec(),
        body,
        terrain,
    )
}

// Twin-cylinder occupancy and DDA segment traversal.
#[test]
fn twin_cylinder() {
    let (sx, sy, sz) = (40usize, 40usize, 20usize);
    let bytes = (sx * sy * sz + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    set_bit(&mut inf, sx, sy, 30, 20, 5);

    let grid = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.0, 0.55], 0.0), 0);
    assert_eq!(grid.cylinder_occupancy(bits, [0.87, 0.05, 0.55], 0.0), 1);
    assert_eq!(grid.cylinder_occupancy(bits, [10.0, 0.0, 0.55], 0.0), -1);
    assert_eq!(
        grid.trajectory_occupancy(
            bits,
            [0.2, 0.05, 0.55],
            [1.0, 0.0, 0.0],
            [1.4, 0.05, 0.55],
            [1.0, 0.0, 0.0],
            0.0,
            1.2,
            true,
            None,
            None,
        ),
        1
    );
}

// Measured clearance, hit lookup, and boundary departure.
#[test]
fn measured_clearance() {
    let (sx, sy, sz) = (40usize, 40usize, 20usize);
    let bytes = (sx * sy * sz + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    for x in 15..28 {
        set_bit(&mut meas, sx, sy, x, 15, 5);
        set_bit(&mut meas, sx, sy, x, 25, 5);
        set_bit(&mut inf, sx, sy, x, 20, 5);
    }
    let grid = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut hits = [LtScanClearanceSample::default(); 4];
    let n = grid.measured_clearance_hits(bits, [0.0, 0.05, 0.55], 0.0, 0.30, &mut hits);
    assert_eq!(n, 4);
    assert!(hits[0].normal_y.abs() > 0.9);
    assert!(hits[1].normal_y * hits[0].normal_y < 0.0);

    let mut dep = LtScanClearanceDeparture {
        can_start: 1,
        ..Default::default()
    };
    let state = grid.trajectory_occupancy(
        bits,
        [0.0, 0.05, 0.55],
        [0.5, 0.0, 0.0],
        [0.2, 0.05, 0.55],
        [0.5, 0.0, 0.0],
        0.0,
        0.4,
        false,
        None,
        Some(&mut dep),
    );
    assert_eq!(state, 0);
    assert_eq!(dep.started, 1);
}

// No-go regions, predictions, boundary departure, and braking scale.
#[test]
fn no_go_braking() {
    let (sx, sy, sz) = (40usize, 40usize, 20usize);
    let bytes = (sx * sy * sz + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    set_bit(&mut inf, sx, sy, 21, 20, 5);
    set_bit(&mut inf, sx, sy, 30, 20, 5);

    let no_go = [LtScanNoGoBox {
        min: [-1.5, 1.0, 0.0],
        max: [1.5, 1.8, 1.2],
    }];
    let preds = [LtScanPrediction {
        start_x: 0.5,
        start_y: -1.2,
        end_x: 0.5,
        end_y: 0.2,
        radius: 0.55,
        min_z: 0.1,
        max_z: 1.0,
    }];
    let grid = make_test_grid(40, 40, 20, 0.1, &no_go, &preds, None, None);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };

    assert_eq!(grid.cylinder_occupancy(bits, [0.0, 0.8, 0.55], 0.0), 1);
    let mut hits = [LtScanClearanceSample::default(); 4];
    let nh = grid.measured_clearance_hits(bits, [0.0, 0.5, 0.55], 0.0, 0.30, &mut hits);
    assert!(nh >= 1);
    assert!(hits[0].normal_y < -0.9);

    let mut prev_yaw = None;
    assert!(grid.trajectory_prediction_intersects(
        [0.0, -0.2, 0.55],
        [1.0, 0.0, 0.0],
        [1.0, -0.2, 0.55],
        [1.0, 0.0, 0.0],
        0.0,
        1.0,
        Some(&mut prev_yaw),
    ));
    assert_eq!(prev_yaw, Some(0.0));

    assert!(!grid.boundary_departure_free(
        bits,
        [0.0, 0.05, 0.55],
        std::f64::consts::PI,
        [-0.35, 0.05, 0.55]
    ));

    let grid_static = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
    assert!(grid_static.boundary_departure_free(
        bits,
        [0.0, 0.05, 0.55],
        std::f64::consts::PI,
        [-0.35, 0.05, 0.55]
    ));

    let scale = grid_static.braking_scale(
        bits,
        [0.4, 0.05, 0.55],
        0.0,
        2.0,
        0.0,
        0.0,
        0.05,
        2.0,
        2.0,
    );
    assert!(scale > 0.0 && scale < 1.0);
}

// Body-mode pose, sweep, departure, braking, and terrain checks with timing.
#[test]
fn body_mode_sweep() {
    let (sx, sy, sz) = (80usize, 80usize, 40usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    // Obstacle voxel at x=0.425 (ix=48), y=0.025 (iy=40), z=0.525 (iz=10)
    set_bit(&mut meas, sx, sy, 48, 40, 10);
    // Floor layer at z=0.025 (iz=0)
    for y in 20..60 {
        for x in 20..60 {
            set_bit(&mut meas, sx, sy, x, y, 0);
        }
    }
    let body_part = LtNavBodyPart {
        center: LtNavVec3 {
            x: 0.0,
            y: 0.0,
            z: 0.0,
        },
        rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        half_size: LtNavVec3 {
            x: 0.30,
            y: 0.15,
            z: 0.10,
        },
        radius_m: 0.0,
        half_length_m: 0.0,
        shape: body::LT_NAV_SHAPE_BOX,
        support_contact: 0,
    };
    let foot = LtNavBodyPart {
        center: LtNavVec3 {
            x: 0.20,
            y: 0.12,
            z: -0.40,
        },
        rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        half_size: LtNavVec3 {
            x: 0.05,
            y: 0.05,
            z: 0.05,
        },
        radius_m: 0.05,
        half_length_m: 0.0,
        shape: body::LT_NAV_SHAPE_SPHERE,
        support_contact: 1,
    };
    let scan_body = ScanBody::new(vec![body_part, foot], 0.02, 0.06).unwrap();
    let grid = make_test_grid(
        sx as i32,
        sy as i32,
        sz as i32,
        res,
        &[],
        &[],
        Some(scan_body),
        None,
    );
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };

    // Free pose with foot resting cleanly above floor voxel z in [0, 0.05] (foot bottom = 0.05)
    assert_eq!(grid.inflated_occupancy(bits, [0.0, 0.0, 0.50], 0.0), 0);
    // Moving into obstacle at x=0.425 collides with body (0.30 + 0.02 + 0.06 = 0.38)
    assert_eq!(grid.inflated_occupancy(bits, [0.05, 0.0, 0.50], 0.0), 1);
    // Boundary departure exiting away from obstacle buffer succeeds
    assert!(grid.boundary_departure_free(bits, [0.05, 0.0, 0.50], 0.0, [-0.25, 0.0, 0.50]));
    // Braking scale slows down instead of hitting x=0.425
    let scale =
        grid.braking_scale(bits, [-0.30, 0.0, 0.50], 0.0, 1.0, 0.0, 0.0, 0.05, 1.0, 1.0);
    assert!(scale > 0.0 && scale < 1.0);

    // Benchmark body-mode pose & braking queries
    let iters = 2_000usize;
    let t0 = Instant::now();
    let mut acc = 0i32;
    for _ in 0..iters {
        acc += grid.inflated_occupancy(bits, [0.0, 0.0, 0.50], 0.0);
    }
    let pose_us = t0.elapsed().as_secs_f64() * 1e6 / (iters as f64);
    assert_eq!(acc, 0);

    let t1 = Instant::now();
    let mut s_sum = 0.0;
    for _ in 0..200 {
        s_sum += grid.braking_scale(bits, [-0.30, 0.0, 0.50], 0.0, 1.0, 0.0, 0.0, 0.05, 1.0, 1.0);
    }
    let brake_us = t1.elapsed().as_secs_f64() * 1e6 / 200.0;
    assert!(s_sum > 0.0);
    println!(
        "[scan_grid body bench] body_pose_occ={pose_us:.2}us, body_braking_scale={brake_us:.2}us"
    );
}

struct OwnedBsplinePair {
    pos_ctrl: Vec<f64>,
    pos_cols: usize,
    pos_knots: Vec<f64>,
    vel_ctrl: Vec<f64>,
    vel_cols: usize,
    vel_knots: Vec<f64>,
    interval: f64,
    duration: f64,
}

impl OwnedBsplinePair {
    fn build(waypoints: &[[f64; 3]], derivs: &[[f64; 3]; 4], interval: f64) -> Self {
        let pos_cols = waypoints.len() + 2;
        let mut pos_ctrl = vec![0.0_f64; pos_cols * 3];
        assert!(crate::bspline::parameterize_to_bspline_3d(
            interval,
            waypoints,
            derivs,
            &mut pos_ctrl,
        ));
        let pos_deg = 3usize;
        let pos_last = pos_cols + pos_deg;
        let pos_knots: Vec<f64> = (0..=pos_last)
            .map(|i| ((i as isize) - (pos_deg as isize)) as f64 * interval)
            .collect();

        let vel_cols = pos_cols - 1;
        let mut vel_ctrl = vec![0.0_f64; vel_cols * 3];
        crate::bspline::derivative_control_points(
            &pos_ctrl,
            3,
            pos_cols,
            pos_deg,
            &pos_knots,
            &mut vel_ctrl,
        );
        let vel_knots = pos_knots[1..pos_knots.len() - 1].to_vec();
        let duration = pos_knots[pos_last - pos_deg] - pos_knots[pos_deg];
        Self {
            pos_ctrl,
            pos_cols,
            pos_knots,
            vel_ctrl,
            vel_cols,
            vel_knots,
            interval,
            duration,
        }
    }

    fn views(&self) -> (ScanBspline3d<'_>, ScanBspline3d<'_>) {
        let pos = ScanBspline3d {
            controls: &self.pos_ctrl,
            cols: self.pos_cols,
            degree: 3,
            last_knot: self.pos_knots.len() - 1,
            knots: &self.pos_knots,
            uniform_knots: true,
            uniform_step: self.interval,
        };
        let vel = ScanBspline3d {
            controls: &self.vel_ctrl,
            cols: self.vel_cols,
            degree: 2,
            last_knot: self.vel_knots.len() - 1,
            knots: &self.vel_knots,
            uniform_knots: true,
            uniform_step: self.interval,
        };
        (pos, vel)
    }
}

// Step-by-step reference mirroring backend.cpp::runFutureCollisionCheck / trajectoryClear.
#[allow(clippy::too_many_arguments)]
fn step_by_step_bspline_check(
    grid: &ScanGrid,
    bits: ScanBitmaps<'_>,
    pos: ScanBspline3d<'_>,
    vel: ScanBspline3d<'_>,
    start_time: f64,
    end_time: f64,
    dt: f64,
    two_thirds_time: f64,
    check_two_thirds_stop: bool,
    check_predictions: bool,
    dynamic_emergency_horizon_s: f64,
    mut dep: Option<&mut LtScanClearanceDeparture>,
) -> LtScanBsplineCheckResult {
    if start_time >= end_time {
        return LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
            hit_time_s: 0.0,
            hit_static_checked: 0,
        };
    }
    let classify = check_predictions && dynamic_emergency_horizon_s >= 0.0;
    let mut heading: Option<f64> = None;
    let mut p = pos.eval_t(start_time);
    let mut v = vel.eval_t(start_time);
    let mut time = start_time;
    while time < end_time {
        if check_two_thirds_stop
            && !dep.as_deref().is_some_and(|d| d.active != 0)
            && time >= two_thirds_time
        {
            break;
        }
        let next_time = (time + dt).min(end_time);
        let np = pos.eval_t(next_time);
        let nv = vel.eval_t(next_time);
        let prev_h = heading;
        let prev_d = dep.as_deref().copied();
        if grid.trajectory_occupancy(
            bits,
            p,
            v,
            np,
            nv,
            time - start_time,
            next_time - start_time,
            check_predictions,
            Some(&mut heading),
            dep.as_deref_mut(),
        ) == 0
        {
            p = np;
            v = nv;
            time += dt;
            continue;
        }
        if !check_predictions {
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                hit_time_s: time,
                hit_static_checked: 1,
            };
        }
        if !classify {
            return LtScanBsplineCheckResult {
                hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
                hit_time_s: time,
                hit_static_checked: if grid.predictions.is_empty() { 1 } else { 0 },
            };
        }
        let mut sh = prev_h;
        let mut sd = prev_d;
        let static_blocked = grid.trajectory_occupancy(
            bits,
            p,
            v,
            np,
            nv,
            time - start_time,
            next_time - start_time,
            false,
            Some(&mut sh),
            sd.as_mut(),
        ) != 0;
        if !static_blocked {
            if time - start_time < dynamic_emergency_horizon_s {
                return LtScanBsplineCheckResult {
                    hit_kind: LT_SCAN_TRAJ_HIT_DYNAMIC,
                    hit_time_s: time,
                    hit_static_checked: 1,
                };
            }
            heading = sh;
            if let (Some(d_out), Some(s_dep)) = (dep.as_deref_mut(), sd) {
                *d_out = s_dep;
            }
            p = np;
            v = nv;
            time += dt;
            continue;
        }
        if let (Some(d_out), Some(s_dep)) = (dep.as_deref_mut(), sd) {
            *d_out = s_dep;
        }
        return LtScanBsplineCheckResult {
            hit_kind: LT_SCAN_TRAJ_HIT_STATIC,
            hit_time_s: time,
            hit_static_checked: 1,
        };
    }
    LtScanBsplineCheckResult {
        hit_kind: LT_SCAN_TRAJ_HIT_CLEAR,
        hit_time_s: 0.0,
        hit_static_checked: 0,
    }
}

fn assert_dep_eq(a: &LtScanClearanceDeparture, b: &LtScanClearanceDeparture) {
    assert_eq!(a.origin, b.origin);
    assert_eq!(a.current_yaw, b.current_yaw);
    assert_eq!(a.min_clearance_m, b.min_clearance_m);
    assert_eq!(a.max_distance_m, b.max_distance_m);
    assert_eq!(a.preview_yaw, b.preview_yaw);
    assert_eq!(a.has_preview_yaw, b.has_preview_yaw);
    assert_eq!(a.can_start, b.can_start);
    assert_eq!(a.started, b.started);
    assert_eq!(a.active, b.active);
}

// Batched B-spline checks match per-sample static, dynamic, and departure results.
#[test]
fn batch_bspline() {
    let (sx, sy, sz) = (60usize, 40usize, 20usize);
    let res = 0.1;
    let bytes = (sx * sy * sz + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -2.0, 0.0];
    cfg.aabb_max = [5.0, 2.0, 2.0];
    cfg.robot_pos = [0.0, 0.05, 0.55];

    // 3.0s straight spline from x=0.0 to x=3.0 at 1.0 m/s.
    let waypoints: Vec<[f64; 3]> = (0..=10)
        .map(|i| [0.3 * (i as f64), 0.05, 0.55])
        .collect();
    let derivs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]];
    let spline = OwnedBsplinePair::build(&waypoints, &derivs, 0.3);
    let (pos_v, vel_v) = spline.views();
    let two_thirds = spline.duration * 2.0 / 3.0;

    // 1. Clear path equivalence.
    let grid_clear = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let r_batch = grid_clear.check_bspline_trajectory(
        bits, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
    );
    let r_ref = step_by_step_bspline_check(
        &grid_clear, bits, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true,
        1.0, None,
    );
    assert_eq!(r_batch, r_ref);
    assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);

    // 2. Static obstacle at x=1.55 (ix=25, iy=20, iz=5) -> hit before two_thirds (2.0s).
    set_bit(&mut inf, sx, sy, 25, 20, 5);
    let bits_stat = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let r_batch = grid_clear.check_bspline_trajectory(
        bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
    );
    let r_ref = step_by_step_bspline_check(
        &grid_clear, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true,
        true, 1.0, None,
    );
    assert_eq!(r_batch, r_ref);
    assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
    assert_eq!(r_batch.hit_static_checked, 1);

    // 3. Dynamic-only hit within 1.0s emergency horizon (x=0.6 at t=0.5s).
    let near_pred = [LtScanPrediction {
        start_x: 0.6,
        start_y: -0.6,
        end_x: 0.6,
        end_y: 0.6,
        radius: 0.45,
        min_z: 0.1,
        max_z: 1.0,
    }];
    let grid_dyn = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), near_pred.to_vec(), None, None);
    let r_batch = grid_dyn.check_bspline_trajectory(
        bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
    );
    let r_ref = step_by_step_bspline_check(
        &grid_dyn, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true,
        1.0, None,
    );
    assert_eq!(r_batch, r_ref);
    assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_DYNAMIC);
    assert_eq!(r_batch.hit_static_checked, 1);
    assert!(r_batch.hit_time_s < 1.0);
    assert!(grid_dyn.bspline_prediction_intersects(pos_v, vel_v, 0.0, 1.0, 0.01));

    // 4. Distant dynamic-only hit at x=1.45 (front cylinder hits at t=1.17s >= 1.0s)
    //    is ignored in future check so scan continues to static hit at x=1.55 (t~1.32s);
    //    trajectoryClear (-1.0) stops early on the dynamic hit.
    let far_pred = [LtScanPrediction {
        start_x: 1.45,
        start_y: 0.05,
        end_x: 1.45,
        end_y: 0.05,
        radius: 0.10,
        min_z: 0.1,
        max_z: 1.0,
    }];
    let grid_far = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), far_pred.to_vec(), None, None);
    let r_future_batch = grid_far.check_bspline_trajectory(
        bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0, None,
    );
    let r_future_ref = step_by_step_bspline_check(
        &grid_far, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true,
        1.0, None,
    );
    assert_eq!(r_future_batch, r_future_ref);
    assert_eq!(r_future_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
    assert!(r_future_batch.hit_time_s > 1.25);

    let r_clear_batch = grid_far.check_bspline_trajectory(
        bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, -1.0, None,
    );
    let r_clear_ref = step_by_step_bspline_check(
        &grid_far, bits_stat, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, -1.0,
        None,
    );
    assert_eq!(r_clear_batch, r_clear_ref);
    assert_eq!(r_clear_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
    assert_eq!(r_clear_batch.hit_static_checked, 0);
    assert!(r_clear_batch.hit_time_s < r_future_batch.hit_time_s);

    // 5. Clearance departure equivalence (inflated buffer cleared by measured corridor;
    //    rear cylinder exits ix=12 (x=0.30) at x_center=0.48 < max_distance_m=0.78).
    inf.fill(0);
    meas.fill(0);
    for x in 8..16 {
        set_bit(&mut meas, sx, sy, x, 15, 5);
        set_bit(&mut meas, sx, sy, x, 25, 5);
    }
    for x in 8..13 {
        set_bit(&mut inf, sx, sy, x, 20, 5);
    }
    let bits_dep = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut dep_batch = LtScanClearanceDeparture {
        can_start: 1,
        ..Default::default()
    };
    let mut dep_ref = dep_batch;
    let r_dep_batch = grid_clear.check_bspline_trajectory(
        bits_dep,
        pos_v,
        vel_v,
        0.0,
        spline.duration,
        0.01,
        two_thirds,
        true,
        true,
        1.0,
        Some(&mut dep_batch),
    );
    let r_dep_ref = step_by_step_bspline_check(
        &grid_clear,
        bits_dep,
        pos_v,
        vel_v,
        0.0,
        spline.duration,
        0.01,
        two_thirds,
        true,
        true,
        1.0,
        Some(&mut dep_ref),
    );
    assert_eq!(r_dep_batch, r_dep_ref);
    assert_eq!(r_dep_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);
    assert_eq!(dep_batch.started, 0);
    assert_eq!(dep_batch.active, 0);
    assert_dep_eq(&dep_batch, &dep_ref);

    // 5b. Short horizon where departure stays active past two_thirds_time.
    let mut dep_active_batch = LtScanClearanceDeparture {
        can_start: 1,
        ..Default::default()
    };
    let mut dep_active_ref = dep_active_batch;
    let short_end = 0.40;
    let short_two_thirds = short_end * 2.0 / 3.0;
    let r_act_batch = grid_clear.check_bspline_trajectory(
        bits_dep,
        pos_v,
        vel_v,
        0.0,
        short_end,
        0.01,
        short_two_thirds,
        true,
        true,
        1.0,
        Some(&mut dep_active_batch),
    );
    let r_act_ref = step_by_step_bspline_check(
        &grid_clear,
        bits_dep,
        pos_v,
        vel_v,
        0.0,
        short_end,
        0.01,
        short_two_thirds,
        true,
        true,
        1.0,
        Some(&mut dep_active_ref),
    );
    assert_eq!(r_act_batch, r_act_ref);
    assert_eq!(r_act_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);
    assert_eq!(dep_active_batch.active, 1);
    assert_dep_eq(&dep_active_batch, &dep_active_ref);

    // 6. Fixed body_headings alignment check at start_ahead_s == 0 (blocked turn at robot pos).
    inf.fill(0);
    // Obstacle just to the robot's +Y side so rotating from 0 to pi/2 collides at robot_pos.
    set_bit(&mut inf, sx, sy, 10, 22, 5);
    let bits_align = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let headings = vec![0.0, 0.5, std::f64::consts::FRAC_PI_2];
    let grid_heading =
        ScanGrid::from_parts(&cfg, headings, Vec::new(), Vec::new(), None, None);
    let r_h_batch = grid_heading.check_bspline_trajectory(
        bits_align, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true, true, 1.0,
        None,
    );
    let r_h_ref = step_by_step_bspline_check(
        &grid_heading, bits_align, pos_v, vel_v, 0.0, spline.duration, 0.01, two_thirds, true,
        true, 1.0, None,
    );
    assert_eq!(r_h_batch, r_h_ref);
    assert_eq!(r_h_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);
    assert_eq!(r_h_batch.hit_time_s, 0.0);
}

// Batched B-spline body checks on sloped terrain, with timing.
#[test]
fn batch_bspline_slope() {
    let (sx, sy, sz) = (100usize, 60usize, 40usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    let mut cfg = make_cfg(sx as i32, sy as i32, sz as i32, res);
    cfg.aabb_min = [-1.0, -1.5, 0.0];
    cfg.aabb_max = [4.0, 1.5, 2.0];
    cfg.robot_pos = [0.0, 0.0, 0.55];

    // Build a 10-degree sloped ramp along +X: z_ground(x) = 0.15 + 0.175 * x.
    let slope = 0.175_f64;
    let z0_base = 0.15_f64;
    let mut terrain_boxes = Vec::new();
    for ix in 4..92 {
        let x = cfg.aabb_min[0] + ((ix as f64) + 0.5) * res;
        let gz = z0_base + slope * x;
        let iz = ((gz - cfg.aabb_min[2]) / res).floor() as usize;
        if iz >= sz {
            continue;
        }
        for iy in 12..48 {
            let y = cfg.aabb_min[1] + ((iy as f64) + 0.5) * res;
            set_bit(&mut meas, sx, sy, ix, iy, iz);
            terrain_boxes.push(LtNavAabb {
                center: LtNavVec3 { x, y, z: gz },
                half_size: LtNavVec3 {
                    x: 0.015,
                    y: 0.015,
                    z: 0.001,
                },
            });
        }
    }
    let terrain = Arc::new(NavTerrain::from_hit_bounds(&terrain_boxes, res).unwrap());

    let torso = LtNavBodyPart {
        center: LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 },
        rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        half_size: LtNavVec3 { x: 0.28, y: 0.14, z: 0.08 },
        radius_m: 0.0,
        half_length_m: 0.0,
        shape: body::LT_NAV_SHAPE_BOX,
        support_contact: 0,
    };
    let mut parts = vec![torso];
    for &(fx, fy) in &[(0.18, 0.11), (0.18, -0.11), (-0.18, 0.11), (-0.18, -0.11)] {
        parts.push(LtNavBodyPart {
            center: LtNavVec3 { x: fx, y: fy, z: -0.35 },
            rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            half_size: LtNavVec3 { x: 0.04, y: 0.04, z: 0.04 },
            radius_m: 0.04,
            half_length_m: 0.0,
            shape: body::LT_NAV_SHAPE_SPHERE,
            support_contact: 1,
        });
    }
    let scan_body = ScanBody::new(parts.clone(), 0.02, 0.04).unwrap();

    // Spline climbing the ramp cleanly: base at z_ground(x) + 0.44 puts front foot
    // bottom (fx=+0.18, r=0.04) ~1.8 cm above z_ground(x+0.18) while padded foot
    // overlaps the sloped ground voxels and relies on terrain plane refinement.
    let waypoints: Vec<[f64; 3]> = (0..=10)
        .map(|i| {
            let x = 0.25 * (i as f64);
            [x, 0.0, z0_base + slope * x + 0.44]
        })
        .collect();
    let derivs = [
        [1.0, 0.0, slope],
        [1.0, 0.0, slope],
        [0.0; 3],
        [0.0; 3],
    ];
    let spline = OwnedBsplinePair::build(&waypoints, &derivs, 0.25);
    let (pos_v, vel_v) = spline.views();

    let grid = ScanGrid::from_parts(
        &cfg,
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Some(scan_body),
        Some(Arc::clone(&terrain)),
    );
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let r_batch = grid.check_bspline_trajectory(
        bits, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None,
    );
    let r_ref = step_by_step_bspline_check(
        &grid, bits, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None,
    );
    assert_eq!(r_batch, r_ref);
    assert_eq!(r_batch.hit_kind, LT_SCAN_TRAJ_HIT_CLEAR);

    // Add a step obstacle protruding on the ramp at x=1.525 (ix=50, iy=30) -> both must detect identically.
    let mut meas_step = meas.clone();
    let step_z = z0_base + slope * 1.525 + 0.15;
    let step_iz = ((step_z - cfg.aabb_min[2]) / res).floor() as usize;
    set_bit(&mut meas_step, sx, sy, 50, 30, step_iz);
    let bits_step = ScanBitmaps {
        inflated: &inf,
        measured: &meas_step,
    };
    let r_step_batch = grid.check_bspline_trajectory(
        bits_step, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None,
    );
    let r_step_ref = step_by_step_bspline_check(
        &grid, bits_step, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0,
        None,
    );
    assert_eq!(r_step_batch, r_step_ref);
    assert_eq!(r_step_batch.hit_kind, LT_SCAN_TRAJ_HIT_STATIC);

    // Exercise >16 parts heap fallback path in PartSurfaceCache.
    let mut many_parts = parts;
    while many_parts.len() < 18 {
        many_parts.push(torso);
    }
    let big_body = ScanBody::new(many_parts, 0.02, 0.04).unwrap();
    let grid_big = ScanGrid::from_parts(
        &cfg,
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Some(big_body),
        Some(terrain),
    );
    assert_eq!(
        grid_big
            .check_bspline_trajectory(
                bits, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0, None
            )
            .hit_kind,
        LT_SCAN_TRAJ_HIT_CLEAR
    );
    assert_eq!(
        grid_big
            .check_bspline_trajectory(
                bits_step, pos_v, vel_v, 0.0, spline.duration, 0.01, 0.0, false, true, 1.0,
                None
            )
            .hit_kind,
        LT_SCAN_TRAJ_HIT_STATIC
    );

    // Release timing comparison (flat body+terrain trajectory, 250 steps).
    let mut meas_flat = vec![0u8; bytes];
    let mut flat_boxes = Vec::new();
    for ix in 4..92 {
        let x = cfg.aabb_min[0] + ((ix as f64) + 0.5) * res;
        for iy in 12..48 {
            let y = cfg.aabb_min[1] + ((iy as f64) + 0.5) * res;
            set_bit(&mut meas_flat, sx, sy, ix, iy, 2);
            flat_boxes.push(LtNavAabb {
                center: LtNavVec3 { x, y, z: 0.125 },
                half_size: LtNavVec3 {
                    x: 0.015,
                    y: 0.015,
                    z: 0.001,
                },
            });
        }
    }
    let flat_terrain = Arc::new(NavTerrain::from_hit_bounds(&flat_boxes, res).unwrap());
    let flat_body = ScanBody::new(
        vec![
            torso,
            LtNavBodyPart {
                center: LtNavVec3 { x: 0.18, y: 0.11, z: -0.35 },
                rotation: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                half_size: LtNavVec3 { x: 0.04, y: 0.04, z: 0.04 },
                radius_m: 0.04,
                half_length_m: 0.0,
                shape: body::LT_NAV_SHAPE_SPHERE,
                support_contact: 1,
            },
        ],
        0.02,
        0.04,
    )
    .unwrap();
    let flat_grid = ScanGrid::from_parts(
        &cfg,
        Vec::new(),
        Vec::new(),
        Vec::new(),
        Some(flat_body),
        Some(flat_terrain),
    );
    let flat_wp: Vec<[f64; 3]> = (0..=10).map(|i| [0.25 * (i as f64), 0.0, 0.55]).collect();
    let flat_derivs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]];
    let flat_spline = OwnedBsplinePair::build(&flat_wp, &flat_derivs, 0.25);
    let (fp, fv) = flat_spline.views();
    let bits_flat = ScanBitmaps {
        inflated: &inf,
        measured: &meas_flat,
    };
    // Interleaved median-of-5 release timing comparison (flat body+terrain, 250 steps).
    let iters = 40usize;
    let mut ref_samples = [0.0_f64; 5];
    let mut batch_samples = [0.0_f64; 5];
    for round in 0..5 {
        let t0 = Instant::now();
        for _ in 0..iters {
            assert_eq!(
                step_by_step_bspline_check(
                    &flat_grid,
                    bits_flat,
                    fp,
                    fv,
                    0.0,
                    flat_spline.duration,
                    0.01,
                    0.0,
                    false,
                    true,
                    1.0,
                    None,
                )
                .hit_kind,
                LT_SCAN_TRAJ_HIT_CLEAR
            );
        }
        ref_samples[round] = t0.elapsed().as_secs_f64() * 1e6 / (iters as f64);

        let t1 = Instant::now();
        for _ in 0..iters {
            assert_eq!(
                flat_grid
                    .check_bspline_trajectory(
                        bits_flat,
                        fp,
                        fv,
                        0.0,
                        flat_spline.duration,
                        0.01,
                        0.0,
                        false,
                        true,
                        1.0,
                        None,
                    )
                    .hit_kind,
                LT_SCAN_TRAJ_HIT_CLEAR
            );
        }
        batch_samples[round] = t1.elapsed().as_secs_f64() * 1e6 / (iters as f64);
    }
    ref_samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
    batch_samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let ref_us = ref_samples[2];
    let batch_us = batch_samples[2];
    println!(
        "[scan_grid batch bench] step_by_step={ref_us:.1}us, batch={batch_us:.1}us, speedup={:.2}x",
        ref_us / batch_us.max(1e-6)
    );
}

// Updating dynamic state keeps the static band cache.
#[test]
fn band_cache() {
    let (sx, sy, sz) = (40usize, 40usize, 20usize);
    let bytes = (sx * sy * sz + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    for x in 15..28 {
        set_bit(&mut meas, sx, sy, x, 15, 5);
        set_bit(&mut meas, sx, sy, x, 25, 5);
        set_bit(&mut inf, sx, sy, x, 20, 5);
    }
    let mut grid = make_test_grid(40, 40, 20, 0.1, &[], &[], None, None);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    assert_eq!(grid.band_cache_valid_count(), 0);
    let mut hits = [LtScanClearanceSample::default(); 4];
    let n_before = grid.measured_clearance_hits(bits, [0.0, 0.05, 0.55], 0.0, 0.30, &mut hits);
    assert_eq!(n_before, 4);
    let cached_before = grid.band_cache_valid_count();
    assert!(cached_before >= 1);

    let waypoints: Vec<[f64; 3]> = (0..=5).map(|i| [0.2 * (i as f64), 0.05, 0.55]).collect();
    let derivs = [[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0; 3], [0.0; 3]];
    let spline = OwnedBsplinePair::build(&waypoints, &derivs, 0.2);
    let (pos_v, vel_v) = spline.views();
    assert!(!grid.bspline_prediction_intersects(pos_v, vel_v, 0.0, spline.duration, 0.01));

    // Update robot pose, disable boundary departure, and inject a dynamic prediction in-place.
    let preds = [LtScanPrediction {
        start_x: 0.4,
        start_y: 0.05,
        end_x: 0.4,
        end_y: 0.05,
        radius: 0.35,
        min_z: 0.1,
        max_z: 1.0,
    }];
    grid.update_dynamic_state([0.25, -0.1, 0.55], 0.75, false, 0.05, 1.5, &preds);

    // Band cache must remain populated and clearance queries unchanged.
    assert_eq!(grid.band_cache_valid_count(), cached_before);
    let mut hits_after = [LtScanClearanceSample::default(); 4];
    assert_eq!(
        grid.measured_clearance_hits(bits, [0.0, 0.05, 0.55], 0.0, 0.30, &mut hits_after),
        n_before
    );
    assert_eq!(hits_after, hits);

    // Dynamic fields took effect immediately.
    assert!(grid.at_robot_position([0.25, -0.1, 0.55]));
    assert_eq!(grid.robot_yaw(), 0.75);
    assert!(!grid.allow_boundary_departure());
    assert!(grid.begin_clearance_departure(bits, [0.0, 0.05, 0.55], 0.0, 0.0, false, None).is_none());
    assert!(grid.bspline_prediction_intersects(pos_v, vel_v, 0.0, spline.duration, 0.01));

    // Clearing predictions restores clear prediction query without losing band_cache.
    grid.update_dynamic_state([0.0, 0.05, 0.55], 0.0, true, 0.0, 1.0, &[]);
    assert_eq!(grid.band_cache_valid_count(), cached_before);
    assert!(grid.allow_boundary_departure());
    assert!(!grid.bspline_prediction_intersects(pos_v, vel_v, 0.0, spline.duration, 0.01));
}

// Gentle ramp columns follow the measured slope floor, while columns with vertical
// walls or barriers above ground stay anchored at ref_z.
#[test]
fn follow_surface_z_ramp_vs_wall() {
    let (sx, sy, sz, res) = (40usize, 40usize, 30usize, 0.05);
    let bytes = (sx * sy * sz + 7) / 8;
    let inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    // Flat floor at iz = 2 (center z = 0.125) for x < 0.0, rising linearly to iz = 4 (0.225) at x = 0.40 m.
    set_bit(&mut meas, sx, sy, 36, 20, 2); // world x = -0.20.. -> idx = (-0.2 + 2.0)/0.05 = 36
    set_bit(&mut meas, sx, sy, 38, 20, 3);
    set_bit(&mut meas, sx, sy, 39, 20, 4);
    // Wall column at ix = 39, iy = 21 with floor at iz = 4 plus obstacle voxels up to iz = 14.
    set_bit(&mut meas, sx, sy, 39, 21, 4);
    for z in 9..=14 {
        set_bit(&mut meas, sx, sy, 39, 21, z);
    }
    let grid = make_test_grid(40, 40, 30, res, &[], &[], None, None);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let support_h = 0.40;
    let ref_z = 0.525; // ref_floor = 0.125 (iz = 2)
    // ix = 39 -> x = -0.025; iy = 20 -> y = -0.975; iy = 21 -> y = -0.925.
    let ramp_z = grid.follow_surface_z(bits, -0.025, -0.975, ref_z, support_h, 0.15);
    assert!(
        (ramp_z - 0.625).abs() < 1e-6,
        "expected ramp z=0.625 (iz=4), got {ramp_z}"
    );
    let wall_z = grid.follow_surface_z(bits, -0.025, -0.925, ref_z, support_h, 0.15);
    assert!(
        (wall_z - ref_z).abs() < 1e-6,
        "expected wall column to keep ref_z={ref_z}, got {wall_z}"
    );
}
