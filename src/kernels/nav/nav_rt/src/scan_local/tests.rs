use super::*;
use crate::geofence::GeofenceStore;
use crate::navd::{
    build_final_eval_input, NavdConfig, ObstacleScene3D, PathTracker, TrackOutcome,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg};

fn make_cloud(points: &[[f32; 3]], stamp_s: f64) -> msg::PointCloud2 {
    let mut data = Vec::with_capacity(points.len() * 12);
    for p in points {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    let sec = stamp_s.floor() as i32;
    let nanosec = ((stamp_s - stamp_s.floor()) * 1e9).round() as u32;
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec, nanosec },
            frame_id: "map".into(),
        },
        height: 1,
        width: points.len() as u32,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: (points.len() * 12) as u32,
        data,
        is_dense: true,
    }
}

// Verifies SCAN L-BFGS B-spline rebound curves smoothly around a 3D pillar and
// ClosedLoopController produces bounded forward tracking commands.
#[test]
fn scan_bspline_rebounds_around_pillar_and_tracks() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = ScanLocalPlanner::new();

    // Inject a narrow 3D pillar directly at (1.5, 0.0) blocking the straight chord to (3.5, 0.0).
    let mut pts = Vec::new();
    for ix in -1..=1 {
        for iy in -1..=1 {
            for iz in 2..=6 {
                pts.push([
                    1.5 + (ix as f32) * 0.08,
                    (iy as f32) * 0.08,
                    (iz as f32) * 0.10,
                ]);
            }
        }
    }
    let cloud = make_cloud(&pts, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let ref_path = vec![[0.0, 0.0, 0.0], [1.5, 0.0, 0.0], [3.5, 0.0, 0.0]];
    let outcome = scene.plan_scan_spline(
        &mut planner,
        [0.0, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [3.5, 0.0, 0.0],
        Some(0.0),
        false,
        0.25,
        0.75,
        0.8,
        1.2,
        1.0,
        &geofence,
    );
    let local_path = match outcome {
        ScanPlanOutcome::Ready { local_path } => local_path,
        ScanPlanOutcome::TooShort => panic!("expected B-spline, got TooShort"),
        ScanPlanOutcome::Blocked(r) => panic!("expected B-spline rebound, got Blocked({r})"),
    };
    assert!(local_path.len() >= 5);
    // Curve must bend laterally away from the pillar at y = 0.
    let max_lateral = local_path.iter().map(|p| p[1].abs()).fold(0.0_f64, f64::max);
    assert!(
        max_lateral > 0.25,
        "B-spline should curve laterally around pillar, max_lateral={max_lateral:.3}"
    );
    assert!(planner.has_trajectory());

    // Step ClosedLoopController over a short closed-loop rollout and verify smooth
    // detour alignment + bounded forward acceleration along the rebounded B-spline.
    let mut sim_pos = [0.0_f64, 0.0, 0.0];
    let mut sim_yaw = 0.0_f64;
    let mut peak_vx = 0.0_f64;
    let mut peak_wz = 0.0_f64;
    for step_idx in 1..=20 {
        let now_s = 1.0 + (step_idx as f64) * 0.1;
        match planner.step(sim_pos, sim_yaw, [3.5, 0.0, 0.0], now_s, &cfg, None) {
            ScanStepOutcome::Command { twist, .. } => {
                assert!(
                    twist.vx.hypot(twist.vy) <= cfg.max_speed_mps + 1e-6,
                    "speed exceeded limit: {:?}",
                    twist
                );
                peak_vx = peak_vx.max(twist.vx);
                peak_wz = peak_wz.max(twist.wz.abs());
                let c = sim_yaw.cos();
                let s = sim_yaw.sin();
                sim_pos[0] += (c * twist.vx - s * twist.vy) * 0.1;
                sim_pos[1] += (s * twist.vx + c * twist.vy) * 0.1;
                sim_yaw += twist.wz * 0.1;
            }
            ScanStepOutcome::Reached => break,
            ScanStepOutcome::NoSpline => panic!("unexpected NoSpline during rollout"),
        }
    }
    assert!(
        peak_wz > 0.1,
        "expected steering turn around pillar, peak_wz={peak_wz:.3}"
    );
    assert!(
        peak_vx > 0.15,
        "expected forward acceleration along B-spline, peak_vx={peak_vx:.3}"
    );
}

// Verifies MotionLayer confirms a moving 3D obstacle, feeds predicted volumes into
// final safety evaluation, and triggers safety braking ahead of an oncoming obstacle.
#[test]
fn motion_layer_predicts_moving_obstacle_for_safety_braking() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.10;
    cfg.live_obstacle_inflation_radius_m = 0.20;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let origin = [0.0, 0.0, 0.35];

    // 1. Prime free-space rays along x = 1.0..2.5 so MotionLayer knows the corridor was empty.
    let mut far_wall = Vec::new();
    for iy in -4..=4 {
        for iz in 2..=6 {
            far_wall.push([3.5_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
        }
    }
    for (idx, t) in [0.1, 0.2, 0.3, 0.4].iter().enumerate() {
        let cloud = make_cloud(&far_wall, *t);
        scene.ingest_cloud(origin, &cloud, *t, 0.1 * (idx as f64 + 1.0));
    }

    // 2. Move a pedestrian-sized 3D cluster toward the robot from x=2.2 -> 1.4 at -1.0 m/s.
    let cluster_pts = |cx: f32| -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        for ix in 0..=1 {
            for iy in -1..=1 {
                for iz in 2..=6 {
                    pts.push([
                        cx + (ix as f32) * 0.08,
                        (iy as f32) * 0.10,
                        (iz as f32) * 0.10,
                    ]);
                }
            }
        }
        pts
    };
    for (i, cx) in [2.2_f32, 2.0, 1.8, 1.6, 1.4].iter().enumerate() {
        let t = 1.0 + (i as f64) * 0.2;
        let cloud = make_cloud(&cluster_pts(*cx), t);
        scene.ingest_cloud(origin, &cloud, t, t);
    }
    assert!(
        scene.dynamic_cluster_count() >= 1,
        "MotionLayer should confirm moving cluster"
    );
    assert!(
        scene.predicted_volume_count() >= 1,
        "MotionLayer should emit predicted volumes for oncoming obstacle"
    );

    // 3. Evaluate final safety with forward command -> oncoming prediction reduces or stops speed.
    let raw_cmd = LtNavTwist { vx: 0.8, vy: 0.0, wz: 0.0 };
    let eval_in = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        false,
        false,
        raw_cmd,
        LtNavTwist::default(),
        true,
        Some(([0.0, 0.0, 0.0], 0.0)),
        None,
        false,
    );
    let decision = scene.evaluate_safety(&eval_in, &geofence, true, 1.85);
    assert!(
        decision.stopped != 0 || decision.cmd.vx < raw_cmd.vx,
        "oncoming dynamic prediction should brake or stop forward command, got {:?}",
        decision
    );
}

#[test]
fn sparse_reference_interpolates_horizon() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = ScanLocalPlanner::new();
    let ref_path = vec![[0.0, 0.0, 0.45], [15.0, 0.0, 0.45]];

    for (i, pos) in [[0.0, 0.0, 0.45], [5.0, 0.0, 0.45]].into_iter().enumerate() {
        let t = (i as f64) + 1.0;
        let floor_pt = [[(pos[0] + 1.0) as f32, 0.0, 0.0]];
        scene.ingest_cloud(pos, &make_cloud(&floor_pt, t), t, t);
        let outcome = scene.plan_scan_spline(
            &mut planner,
            pos,
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [15.0, 0.0, 0.45],
            Some(0.0),
            false,
            0.25,
            0.75,
            0.8,
            1.2,
            t,
            &geofence,
        );
        let local_path = match outcome {
            ScanPlanOutcome::Ready { local_path } => local_path,
            ScanPlanOutcome::TooShort => panic!("expected interpolated spline, got TooShort"),
            ScanPlanOutcome::Blocked(r) => panic!("expected clear horizon spline, got Blocked({r})"),
        };
        let end = local_path.last().copied().unwrap();
        let dist = (end[0] - pos[0]).hypot(end[1] - pos[1]);
        assert!(
            dist <= PLANNING_HORIZON_M + 0.5 && end[0] > pos[0] + 1.0,
            "horizon endpoint {end:?} should interpolate forward from {pos:?}"
        );
    }
}

#[test]
fn blocked_forward_allows_inplace_turn() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut wall = Vec::new();
    // Wall right ahead of default front cylinder (x=0.048 + offset 0.15 = 0.198, inflated wall starts at x=0.20).
    for iy in -4..=4 {
        for iz in 3..=7 {
            wall.push([0.48_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
        }
    }
    let cloud = make_cloud(&wall, 1.0);
    scene.ingest_cloud([0.048, 0.0, 0.45], &cloud, 1.0, 1.0);

    let raw_cmd = LtNavTwist { vx: 0.8, vy: 0.0, wz: 0.8 };
    let eval_in = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        false,
        false,
        raw_cmd,
        LtNavTwist::default(),
        true,
        Some(([0.048, 0.0, 0.45], 0.0)),
        None,
        false,
    );
    let decision = scene.evaluate_safety(&eval_in, &geofence, true, 1.0);
    assert_eq!(decision.cmd.vx, 0.0);
    assert_eq!(decision.cmd.vy, 0.0);
    assert!(
        decision.cmd.wz > 0.1,
        "expected in-place yaw command when forward path is blocked, got {:?}",
        decision
    );
}

#[test]
fn tracker_projects_cursor_forward() {
    let cfg = NavdConfig::default();
    let mut tracker = PathTracker::default();
    tracker.set_path(
        vec![
            [3.0, 4.0, 0.45],
            [24.5, 17.5, 0.45],
            [38.3, 17.5, 0.45],
            [56.0, 32.0, 0.45],
        ],
        0.25,
        0.75,
    );
    assert_eq!(tracker.cursor, 0);
    match tracker.step([34.69, 17.94, 0.45], 0.0, &cfg, None) {
        TrackOutcome::Follow { twist, .. } => {
            assert!(tracker.cursor >= 2, "cursor stayed stale: {}", tracker.cursor);
            assert!(twist.vx > 0.3, "expected forward vx, got {:?}", twist);
            assert!(!tracker.aligning_heading, "unexpected backward turn alignment");
        }
        TrackOutcome::Reached => panic!("expected Follow, got Reached"),
    }
}

#[test]
fn corner_rebound_retimes_cleanly() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let pos = [34.69, 17.94, 0.45];

    let mut pts = vec![[35.5_f32, 17.9, 0.0]];
    for ix in 0..=2 {
        for iy in 0..=20 {
            for iz in 2..=8 {
                pts.push([
                    37.8 + (ix as f32) * 0.10,
                    18.0 + (iy as f32) * 0.15,
                    (iz as f32) * 0.10,
                ]);
            }
        }
    }
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let ref_path = vec![
        [29.5, 17.5, 0.45],
        [38.3, 17.5, 0.45],
        [38.9, 18.1, 0.45],
        [51.7, 30.9, 0.45],
    ];
    for (i, vel) in [
        LtNavTwist::default(),
        LtNavTwist { vx: 0.99, vy: 0.0, wz: 0.0 },
    ]
    .into_iter()
    .enumerate()
    {
        let mut planner = ScanLocalPlanner::new();
        let outcome = scene.plan_scan_spline(
            &mut planner,
            pos,
            0.0,
            vel,
            &ref_path,
            [51.7, 30.9, 0.45],
            Some(0.785),
            false,
            0.25,
            0.75,
            1.0,
            1.0,
            1.0 + (i as f64),
            &geofence,
        );
        match outcome {
            ScanPlanOutcome::Ready { local_path } => assert!(local_path.len() >= 5),
            ScanPlanOutcome::TooShort => panic!("case {i}: unexpected TooShort"),
            ScanPlanOutcome::Blocked(r) => panic!("case {i}: blocked with {r}"),
        }
    }
}

#[test]
fn scan_worker_plans_async_spline() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let pos = [34.69, 17.94, 0.45];
    let mut pts = vec![[35.5_f32, 17.9, 0.0]];
    for ix in 0..=2 {
        for iy in 0..=20 {
            for iz in 2..=8 {
                pts.push([
                    37.8 + (ix as f32) * 0.10,
                    18.0 + (iy as f32) * 0.15,
                    (iz as f32) * 0.10,
                ]);
            }
        }
    }
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let worker = ScanPlanWorker::spawn(0.05, CLEARANCE_M);
    let mut planner = ScanLocalPlanner::new();
    let handoff = planner.prepare_handoff_state(pos, 0.0, LtNavTwist::default(), 1.0);
    let grid_snapshot = scene.snapshot_scan_grid(pos, 0.0, &geofence, 1.0);
    assert!(worker.submit(ScanPlanRequest {
        job_id: 1,
        goal_epoch: 1,
        collision_hit: None,
        replan_failures: 0,
        preferred_side: 0,
        handoff,
        pos,
        yaw: 0.0,
        measured_body_vel: LtNavTwist::default(),
        reference_path: vec![
            [29.5, 17.5, 0.45],
            [38.3, 17.5, 0.45],
            [38.9, 18.1, 0.45],
            [51.7, 30.9, 0.45],
        ],
        goal_xyz: [51.7, 30.9, 0.45],
        goal_yaw: Some(0.785),
        align_terminal_yaw: false,
        acceptance_radius_m: 0.25,
        height_tolerance_m: 0.75,
        max_vel: 1.0,
        max_acc: 1.0,
        submit_s: 1.0,
        grid_snapshot,
    }));

    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    let reply = loop {
        if let Some(r) = worker.try_recv() {
            break r;
        }
        assert!(
            std::time::Instant::now() < deadline,
            "timed out waiting for ScanPlanWorker reply"
        );
        std::thread::sleep(std::time::Duration::from_millis(5));
    };
    let planned = match reply.outcome {
        ScanWorkerOutcome::Ready(p) => *p,
        ScanWorkerOutcome::TooShort => panic!("unexpected TooShort"),
        ScanWorkerOutcome::Blocked(r) => panic!("unexpected Blocked({r})"),
    };
    let path = planner.install_spline(planned, 1.02).expect("install spline");
    assert!(planner.has_trajectory());
    assert!(path.len() >= 5);
}

#[test]
fn departure_spline_clears_active_check() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let pos = [24.99, 17.32, 0.45];
    let mut pts = Vec::new();
    for ix in 0..=20 {
        for iy in 0..=1 {
            for iz in 2..=8 {
                pts.push([
                    25.3 + (ix as f32) * 0.10,
                    16.9 + (iy as f32) * 0.15,
                    (iz as f32) * 0.10,
                ]);
            }
        }
    }
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut planner = ScanLocalPlanner::new();
    let ref_path = vec![
        [21.0, 14.5, 0.45],
        [24.5, 17.5, 0.45],
        [30.0, 17.5, 0.45],
    ];
    match scene.plan_scan_spline(
        &mut planner,
        pos,
        0.45,
        LtNavTwist::default(),
        &ref_path,
        [30.0, 17.5, 0.45],
        Some(0.0),
        false,
        0.25,
        0.75,
        1.0,
        1.0,
        1.0,
        &geofence,
    ) {
        ScanPlanOutcome::Ready { .. } => {}
        ScanPlanOutcome::TooShort => panic!("unexpected TooShort"),
        ScanPlanOutcome::Blocked(r) => panic!("unexpected Blocked({r})"),
    }
    assert_eq!(
        scene.check_scan_spline_collision(&mut planner, pos, 0.45, 1.06, &geofence),
        None
    );
}

#[test]
fn slow_clock_tracks_without_overshoot() {
    let mut cfg = NavdConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = ScanLocalPlanner::new();
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = std::f64::consts::FRAC_PI_2;
    scene.ingest_cloud(pos, &make_cloud(&[[0.0, 0.5, 0.0]], 1.0), 1.0, 1.0);

    let ref_path = vec![[0.0, 0.0, 0.45], [0.0, 1.5, 0.45], [1.5, 1.5, 0.45]];
    match scene.plan_scan_spline(
        &mut planner,
        pos,
        yaw,
        LtNavTwist::default(),
        &ref_path,
        [1.5, 1.5, 0.45],
        Some(0.0),
        false,
        0.25,
        0.75,
        1.0,
        1.0,
        1.0,
        &geofence,
    ) {
        ScanPlanOutcome::Ready { .. } => {}
        ScanPlanOutcome::TooShort => panic!("unexpected TooShort"),
        ScanPlanOutcome::Blocked(r) => panic!("unexpected Blocked({r})"),
    }

    let dt = 0.05;
    for step_idx in 1..=10 {
        let sim_s = 1.0 + (step_idx as f64) * dt;
        match planner.step(pos, yaw, [1.5, 1.5, 0.45], sim_s, &cfg, None) {
            ScanStepOutcome::Command { twist, .. } => {
                let c = yaw.cos();
                let s = yaw.sin();
                pos[0] += (c * twist.vx - s * twist.vy) * dt;
                pos[1] += (s * twist.vx + c * twist.vy) * dt;
                yaw = normalize_angle(yaw + twist.wz * dt);
            }
            ScanStepOutcome::Reached | ScanStepOutcome::NoSpline => {
                panic!("expected Command on north leg at step {step_idx}")
            }
        }
    }
    assert!(
        planner.last_exec_time_s <= 0.85,
        "spatial progress jumped ahead of slow sim clock: {}",
        planner.last_exec_time_s
    );
    assert!(
        pos[1] > 0.05 && pos[1] < 0.50,
        "expected bounded progress along north leg: {pos:?}"
    );
    assert!(
        pos[0].abs() < 0.20,
        "robot cut east prematurely off north leg: {pos:?}"
    );
}

// Verifies confirmed moving clusters clear earlier open-sky static ghost voxels while
// keeping unrelated static walls occupied in LocalObstacleMap.
#[test]
fn dynamic_clears_ghost_voxels() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.10;
    cfg.live_obstacle_inflation_radius_m = 0.20;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let origin = [0.0, 0.0, 0.35];

    let static_wall = || -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        for iy in 6..=12 {
            for iz in 2..=6 {
                pts.push([3.5_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
            }
        }
        pts
    };

    // Prime free-space rays along y = 0 up to x = 4.0 alongside the side static wall.
    let mut prime_pts = static_wall();
    for iy in -3..=3 {
        for iz in 2..=6 {
            prime_pts.push([4.0_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
        }
    }
    for (idx, t) in [0.1, 0.2, 0.3, 0.4].iter().enumerate() {
        let cloud = make_cloud(&prime_pts, *t);
        scene.ingest_cloud(origin, &cloud, *t, 0.1 * (idx as f64 + 1.0));
    }

    // Move a pedestrian-sized cluster across open space from x = 2.4 to x = 1.2.
    for (i, cx) in [2.4_f32, 2.1, 1.8, 1.5, 1.2].iter().enumerate() {
        let t = 1.0 + (i as f64) * 0.2;
        let mut pts = static_wall();
        for ix in 0..=1 {
            for iy in -1..=1 {
                for iz in 2..=6 {
                    pts.push([
                        *cx + (ix as f32) * 0.08,
                        (iy as f32) * 0.10,
                        (iz as f32) * 0.10,
                    ]);
                }
            }
        }
        let cloud = make_cloud(&pts, t);
        scene.ingest_cloud(origin, &cloud, t, t);
    }

    assert!(
        scene.dynamic_cluster_count() >= 1,
        "expected confirmed dynamic cluster"
    );
    assert!(
        scene.predicted_volume_count() >= 1,
        "expected predicted volumes for confirmed cluster"
    );

    let (vacated_clear, current_clear, wall_clear) = scene
        .with_grid_view(origin, 0.0, &geofence, false, |view| {
            let g = view.expect("static grid view");
            (
                g.pose_clear([1.8, 0.0, 0.45], 0.0),
                g.pose_clear([1.2, 0.0, 0.45], 0.0),
                g.pose_clear([3.5, 0.9, 0.45], 0.0),
            )
        });
    assert!(vacated_clear, "vacated trail in static map should be clear");
    assert!(current_clear, "current dynamic actor should be excluded from static map");
    assert!(!wall_clear, "unrelated static wall should remain occupied");
}

// Verifies body-pose ingest uses floor elevation (tz - support_height_m) so
// open-sky clearing rays (z = 0.10..0.48 m) confirm a crossing pedestrian.
#[test]
fn body_pose_dynamic_separation() {
    use crate::traversability::RigidTransform;

    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.10;
    cfg.live_obstacle_inflation_radius_m = 0.20;
    cfg.sensor_offset_x_m = 0.40;
    cfg.sensor_offset_y_m = 0.0;
    cfg.sensor_offset_z_m = 0.06;
    cfg.octo_options.support_height_m = 0.45;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);

    let yaw = std::f64::consts::FRAC_PI_2;
    let half = 0.5 * yaw;
    let map_body = RigidTransform {
        tx: 42.0,
        ty: 6.0,
        tz: 0.44,
        qx: 0.0,
        qy: 0.0,
        qz: half.sin(),
        qw: half.cos(),
        stamp_s: 1.0,
    };
    let origin = map_body.transform_point([
        cfg.sensor_offset_x_m,
        cfg.sensor_offset_y_m,
        cfg.sensor_offset_z_m,
    ]);

    let static_bg = || -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        for iy in 0..=4 {
            for iz in 2..=8 {
                pts.push([40.0_f32, 7.6 + (iy as f32) * 0.10, (iz as f32) * 0.10]);
            }
        }
        // Open-sky floor hits beyond y = 8.0 keep clearing rays in z = 0.10..0.45 m.
        for ix in 0..=24 {
            let x = 40.2 + (ix as f32) * 0.10;
            for &y in &[8.8_f32, 9.6, 10.6, 12.0, 14.0] {
                pts.push([x, y, 0.0]);
            }
        }
        pts
    };

    for (idx, t) in [1.2, 1.4, 1.6, 1.8].iter().enumerate() {
        let cloud = make_cloud(&static_bg(), *t);
        scene.ingest_cloud_transformed(
            origin,
            &cloud,
            Some(&map_body),
            None,
            *t,
            1.2 + 0.2 * (idx as f64),
        );
    }

    // Cross pedestrian cluster at y = 8.0 from x = 40.8 to x = 42.0 (0.20 s steps -> 1.0 m/s).
    for (i, cx) in [40.8_f32, 41.0, 41.2, 41.4, 41.6, 41.8, 42.0].iter().enumerate() {
        let t = 2.0 + (i as f64) * 0.2;
        let mut pts = static_bg();
        for ix in -1..=1 {
            for iy in -1..=1 {
                for iz in 1..=15 {
                    pts.push([
                        *cx + (ix as f32) * 0.08,
                        8.0 + (iy as f32) * 0.08,
                        (iz as f32) * 0.10,
                    ]);
                }
            }
        }
        let cloud = make_cloud(&pts, t);
        scene.ingest_cloud_transformed(origin, &cloud, Some(&map_body), None, t, t);
    }

    assert!(
        scene.dynamic_cluster_count() >= 1,
        "expected confirmed dynamic pedestrian cluster with body_pose height"
    );
    assert!(
        scene.predicted_volume_count() >= 1,
        "expected predicted volumes for crossing pedestrian"
    );

    let (vacated_clear, current_clear, wall_clear) = scene
        .with_grid_view([42.0, 6.0, 0.44], yaw, &geofence, false, |view| {
            let g = view.expect("static grid view");
            (
                g.pose_clear([41.4, 8.0, 0.44], yaw),
                g.pose_clear([42.0, 8.0, 0.44], yaw),
                g.pose_clear([40.0, 7.8, 0.44], yaw),
            )
        });
    assert!(vacated_clear, "vacated trail in static map should be clear");
    assert!(current_clear, "current pedestrian should be excluded from static map");
    assert!(!wall_clear, "unrelated static wall should remain occupied");
}

// Verifies tight under-belly leg/wheel self-hits from a nose-mounted LiDAR
// are filtered out without suppressing close external obstacles.
#[test]
fn chassis_core_filters_self_hit() {
    use crate::traversability::RigidTransform;

    let mut cfg = NavdConfig::default();
    cfg.sensor_offset_x_m = 0.40;
    cfg.sensor_offset_y_m = 0.0;
    cfg.sensor_offset_z_m = 0.06;
    cfg.octo_options.support_height_m = 0.45;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);

    let map_body = RigidTransform {
        tx: 10.51,
        ty: 7.50,
        tz: 0.44,
        qx: 0.0,
        qy: 0.0,
        qz: 0.0,
        qw: 1.0,
        stamp_s: 15.0,
    };
    let origin = map_body.transform_point([
        cfg.sensor_offset_x_m,
        cfg.sensor_offset_y_m,
        cfg.sensor_offset_z_m,
    ]);

    let self_hit = map_body.transform_point([0.24, 0.05, -0.28]);
    let ext_hit = map_body.transform_point([0.45, 0.22, 0.0]);
    let cloud = make_cloud(
        &[
            [self_hit[0] as f32, self_hit[1] as f32, self_hit[2] as f32],
            [ext_hit[0] as f32, ext_hit[1] as f32, ext_hit[2] as f32],
        ],
        15.0,
    );
    scene.ingest_cloud_transformed(origin, &cloud, Some(&map_body), None, 15.0, 15.0);

    assert!(
        scene.occupied_cells() >= 1,
        "external obstacle should remain occupied"
    );
    let (pose_ok, ext_ok) = scene
        .with_grid_view([10.51, 7.50, 0.44], 0.0, &geofence, false, |view| {
            let g = view.expect("grid view");
            (
                g.pose_clear([10.51, 7.50, 0.44], 0.0),
                g.pose_clear([ext_hit[0], ext_hit[1], 0.44], 0.0),
            )
        });
    assert!(pose_ok, "robot pose should remain clear of under-chassis self-hit");
    assert!(!ext_ok, "external obstacle near robot must still block");
}

// Replan failure counter must clear on reset so prior blocked cycles do not trigger immediate resets later.
#[test]
fn reset_clears_replan_failures() {
    let mut planner = ScanLocalPlanner::new();
    planner.record_replan_failure();
    planner.record_replan_failure();
    assert_eq!(planner.replan_failures(), 2);
    planner.reset();
    assert_eq!(planner.replan_failures(), 0);
}

// Flyaway guard rejects sideways whips on short approaches while allowing clean pillar detours.
#[test]
fn flyaway_guard_rejects_sideways_whip() {
    let start = [0.0, 0.0, 0.0];
    let short_goal = [0.8, 0.0, 0.0];
    let short_ref = vec![start, short_goal];
    let whip = vec![
        [0.0, 0.0, 0.0],
        [0.2, 0.75, 0.0],
        [0.5, 0.85, 0.0],
        [0.8, 0.0, 0.0],
    ];
    assert!(is_spline_flyaway(&whip, start, short_goal, &short_ref));

    let clean_short = vec![
        [0.0, 0.0, 0.0],
        [0.25, 0.08, 0.0],
        [0.55, 0.05, 0.0],
        [0.8, 0.0, 0.0],
    ];
    assert!(!is_spline_flyaway(&clean_short, start, short_goal, &short_ref));

    let long_goal = [3.5, 0.0, 0.0];
    let long_ref = vec![start, long_goal];
    let pillar_detour = vec![
        [0.0, 0.0, 0.0],
        [1.0, 0.55, 0.0],
        [1.75, 0.85, 0.0],
        [2.6, 0.45, 0.0],
        [3.5, 0.0, 0.0],
    ];
    assert!(!is_spline_flyaway(&pillar_detour, start, long_goal, &long_ref));

    // U-turn around a thin partition has a short straight chord (< 1.5 m) but long reference arc.
    let uturn_goal = [0.3, 0.8, 0.0];
    let uturn_ref = vec![[0.0, 0.0, 0.0], [1.6, 0.0, 0.0], [1.6, 0.8, 0.0], uturn_goal];
    let uturn_spline = vec![
        [0.0, 0.0, 0.0],
        [0.9, 0.05, 0.0],
        [1.65, 0.4, 0.0],
        [1.0, 0.82, 0.0],
        uturn_goal,
    ];
    assert!(!is_spline_flyaway(&uturn_spline, start, uturn_goal, &uturn_ref));
}

// Remaining path sampler trims the already-traversed head as execution advances.
#[test]
fn remaining_path_trims_traversed_head() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = ScanLocalPlanner::new();
    let cloud = make_cloud(&[[6.0, 0.0, 0.3]], 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);
    let ref_path = vec![[0.0, 0.0, 0.0], [2.4, 0.0, 0.0]];
    let outcome = scene.plan_scan_spline(
        &mut planner,
        [0.0, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [2.4, 0.0, 0.0],
        None,
        false,
        0.25,
        0.5,
        0.8,
        0.8,
        1.0,
        &geofence,
    );
    assert!(matches!(outcome, ScanPlanOutcome::Ready { .. }));
    let full = planner.sample_remaining_path();
    assert!(full.len() >= 3);
    let full_start_x = full[0][0];

    planner.last_exec_time_s = planner.duration_s * 0.5;
    let tail = planner.sample_remaining_path();
    assert!(tail.len() >= 2);
    assert!(
        tail[0][0] > full_start_x + 0.5,
        "expected trimmed head to advance past start (full_x={full_start_x}, tail_x={})",
        tail[0][0]
    );
}

// Command shaper drops translation instantly when frozen, caps yaw slew rate,
// and suppresses sub-deadband lateral/yaw micro-jitter during forward tracking.
#[test]
fn command_shaper_smooths_and_freezes() {
    let mut cfg = NavdConfig::default();
    cfg.tick_hz = 50.0;
    cfg.max_speed_mps = 1.0;
    cfg.max_accel_mps2 = 0.75;
    cfg.max_yaw_rate_rad_s = 1.0;
    cfg.max_yaw_accel_rad_s2 = 4.0;
    let mut shaper = ScanCommandShaper::default();

    // First tick ramps smoothly from zero instead of stepping to full speed.
    let t1 = shaper.shape(
        LtNavTwist { vx: 0.8, vy: 0.02, wz: 0.02 },
        false,
        1.00,
        &cfg,
        cfg.max_speed_mps,
        cfg.max_yaw_rate_rad_s,
        cfg.min_speed_mps,
    );
    assert!(t1.vx > 0.0 && t1.vx < 0.10, "expected smooth vx ramp, got {t1:?}");
    assert_eq!(t1.vy, 0.0, "sub-deadband lateral micro-jitter must be suppressed");
    assert_eq!(t1.wz, 0.0, "sub-deadband yaw micro-jitter must be suppressed");

    // Rapidly build forward motion then trigger alignment freeze -> translation drops to zero immediately.
    let mut cur = t1;
    for i in 1..=25 {
        cur = shaper.shape(
            LtNavTwist { vx: 0.8, vy: 0.0, wz: 0.8 },
            false,
            1.00 + (i as f64) * 0.02,
            &cfg,
            cfg.max_speed_mps,
            cfg.max_yaw_rate_rad_s,
            cfg.min_speed_mps,
        );
    }
    assert!(cur.vx > 0.6 && cur.wz > 0.7);
    let frozen = shaper.shape(
        LtNavTwist { vx: 0.0, vy: 0.0, wz: -0.9 },
        true,
        1.52,
        &cfg,
        cfg.max_speed_mps,
        cfg.max_yaw_rate_rad_s,
        cfg.min_speed_mps,
    );
    assert_eq!(frozen.vx, 0.0, "freeze must drop vx immediately");
    assert_eq!(frozen.vy, 0.0, "freeze must drop vy immediately");
    assert!(
        (frozen.wz - cur.wz).abs() <= 0.13,
        "yaw reversal must be slew-limited: prev={} next={}",
        cur.wz,
        frozen.wz
    );
}

// Terminal alignment stays latched across 5 cm quadruped spin drift, clears the ~0.35 rad/s
// RL yaw deadband at small residual yaw error, and returns Reached once within tolerance.
#[test]
fn terminal_align_hysteresis_and_deadband() {
    let mut cfg = NavdConfig::default();
    cfg.tick_hz = 50.0;
    cfg.max_speed_mps = 0.8;
    cfg.max_yaw_rate_rad_s = 1.0;
    cfg.max_yaw_accel_rad_s2 = 6.0;
    let limits = QuadrupedTrackLimits {
        max_speed_mps: 0.8,
        max_vy_mps: 0.30,
        max_yaw_rate_rad_s: 1.0,
        min_speed_mps: 0.05,
    };
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let cloud = make_cloud(&[[6.0, 0.0, 0.44]], 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.44], &cloud, 1.0, 1.0);
    let mut planner = ScanLocalPlanner::new();
    let goal = [2.0, 0.0, 0.44];
    let ref_path = [[0.0, 0.0, 0.44], goal];
    let outcome = scene.plan_scan_spline(
        &mut planner,
        [0.0, 0.0, 0.44],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        Some(0.5 * std::f64::consts::PI),
        true,
        0.28,
        0.75,
        0.8,
        0.8,
        1.0,
        &geofence,
    );
    assert!(matches!(outcome, ScanPlanOutcome::Ready { .. }));

    // Enter terminal acceptance zone (d = 0.24 <= 0.28), then drift 5 cm outside (d = 0.33 <= 0.46)
    // with small remaining yaw_err = 0.20 rad: must remain latched and clear 0.40 rad/s floor.
    let mut term_wz = 0.0_f64;
    for i in 0..15 {
        let pos = if i == 0 { [1.76, 0.0, 0.44] } else { [1.67, 0.0, 0.44] };
        let yaw = 0.5 * std::f64::consts::PI - 0.20;
        match planner.step_with_limits(pos, yaw, goal, 2.0 + (i as f64) * 0.02, &cfg, limits) {
            ScanStepOutcome::Command { twist, execution_frozen, .. } => {
                assert!(execution_frozen, "must stay latched across 5 cm spin drift");
                assert_eq!(twist.vx, 0.0);
                term_wz = twist.wz.abs();
            }
            _ => panic!("expected latched terminal yaw Command"),
        }
    }
    assert!(
        term_wz >= 0.40 - 1e-6,
        "terminal yaw align must clear RL deadband >= 0.40 rad/s, got {term_wz:.3}"
    );
    let done = planner.step_with_limits(
        [1.67, 0.0, 0.44],
        0.5 * std::f64::consts::PI - 0.10,
        goal,
        2.32,
        &cfg,
        limits,
    );
    assert!(matches!(done, ScanStepOutcome::Reached), "must reach once yaw error <= 0.15 rad");
}

// Low task speed limit (0.20 m/s -> cap 0.196 < 0.25) must never panic in handoff clamp.
#[test]
fn low_speed_handoff_no_panic() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let cloud = make_cloud(&[[6.0, 0.0, 0.44]], 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.44], &cloud, 1.0, 1.0);
    let mut planner = ScanLocalPlanner::new();
    let goal = [2.5, 0.0, 0.44];
    let outcome = scene.plan_scan_spline(
        &mut planner,
        [0.0, 0.0, 0.44],
        0.0,
        LtNavTwist::default(),
        &[[0.0, 0.0, 0.44], goal],
        goal,
        None,
        false,
        0.25,
        0.75,
        1.0,
        0.8,
        1.0,
        &geofence,
    );
    assert!(matches!(outcome, ScanPlanOutcome::Ready { .. }));
    // Step mid-spline so spline tangent velocity v_norm > 1e-6 and clamp(0.25.min(cap), cap) executes.
    let _ = planner.step([0.35, 0.0, 0.44], 0.0, goal, 1.40, &cfg, Some(0.20));
    let (_, vel, _, _, from_spline) = planner.compute_handoff_state(
        [0.35, 0.0, 0.44],
        0.0,
        LtNavTwist { vx: 0.12, vy: 0.0, wz: 0.0 },
        0.20,
    );
    assert!(from_spline);
    let spd = (vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2]).sqrt();
    assert!(
        (0.11..=0.20 * 0.98 + 1e-6).contains(&spd),
        "handoff speed should match clamped cap without panic: {spd}"
    );
}

// Stacked-floor polyline overlapping in XY must select the robot's upper deck, not floor 0.
#[test]
fn select_target_stacked_floors() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let cloud = make_cloud(&[[8.0, 0.0, 3.45]], 1.0);
    scene.ingest_cloud([2.0, 0.0, 3.45], &cloud, 1.0, 1.0);
    let route = [
        [0.0, 0.0, 0.45],
        [4.0, 0.0, 0.45],
        [4.0, 0.0, 3.45],
        [0.0, 0.0, 3.45],
    ];
    let target = scene
        .with_grid_view([2.0, 0.0, 3.45], std::f64::consts::PI, &geofence, false, |v| {
            let g = v.expect("grid view");
            select_local_target([2.0, 0.0, 3.45], &route, [0.0, 0.0, 3.45], &g).0
        });
    assert!(
        (target[2] - 3.45).abs() < 0.15 && target[0] < 2.0,
        "expected upper-floor target heading toward -X, got {target:?}"
    );
}

// Reaching goal XY while Z differs by > height_tolerance_m must request replan instead of stalling at 0.
#[test]
fn xy_reached_z_mismatch_requests_replan() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let cloud = make_cloud(&[[8.0, 0.0, 0.44]], 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.44], &cloud, 1.0, 1.0);
    let mut planner = ScanLocalPlanner::new();
    let end_floor0 = [1.8, 0.0, 0.44];
    let outcome = scene.plan_scan_spline(
        &mut planner,
        [0.0, 0.0, 0.44],
        0.0,
        LtNavTwist::default(),
        &[[0.0, 0.0, 0.44], end_floor0],
        end_floor0,
        None,
        false,
        0.25,
        0.75,
        0.8,
        0.8,
        1.0,
        &geofence,
    );
    assert!(matches!(outcome, ScanPlanOutcome::Ready { .. }));
    let goal_floor1 = [1.8, 0.0, 3.44];
    for (x, t) in [(0.45, 1.6), (0.90, 2.3), (1.35, 3.0), (1.75, 3.7)] {
        let _ = planner.step([x, 0.0, 0.44], 0.0, goal_floor1, t, &cfg, None);
    }
    match planner.step(end_floor0, 0.0, goal_floor1, 4.2, &cfg, None) {
        ScanStepOutcome::Command { twist, needs_replan, .. } => {
            assert_eq!(twist.vx, 0.0);
            assert!(
                needs_replan,
                "finished spline at wrong floor Z must request replan instead of silent stall"
            );
        }
        other => panic!("expected Command(needs_replan=true), got {:?}", std::mem::discriminant(&other)),
    }
}
