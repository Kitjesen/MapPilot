use super::*;
use lingtu_zenoh_bus::generated::messages as msg;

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

fn pillar_points(cx: f32, cy: f32, half_w: f32) -> Vec<[f32; 3]> {
    let mut pts = Vec::new();
    let mut x = cx - half_w;
    while x <= cx + half_w + 1e-4 {
        let mut y = cy - half_w;
        while y <= cy + half_w + 1e-4 {
            for iz in 2..=7 {
                pts.push([x, y, (iz as f32) * 0.10]);
            }
            y += 0.08;
        }
        x += 0.08;
    }
    pts
}

// Open space leaves forward teleop velocity untouched.
#[test]
fn open_space_passthrough() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let out = planner.assist(
        op,
        [0.0, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        true,
        1.0,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(!out.active);
    assert!((out.cmd.vx - 0.6).abs() < 1e-9);
    assert!(out.cmd.wz.abs() < 1e-9);
}

// Centered obstacle in front triggers 3D detour and passes around it while stick stays forward.
#[test]
fn detours_around_centered_obstacle_on_forward_stick() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let cloud = make_cloud(&pillar_points(1.4, 0.0, 0.16), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let mut max_abs_y = 0.0_f64;
    let mut steered = false;

    for step in 0..80 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op,
            pos,
            yaw,
            measured,
            true,
            t,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        if out.active && out.cmd.wz.abs() > 0.05 {
            steered = true;
        }
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        max_abs_y = max_abs_y.max(pos[1].abs());
        assert!(
            (pos[0] - 1.4).hypot(pos[1]) > 0.30,
            "collided with pillar at pos={pos:?}"
        );
        if pos[0] > 2.3 {
            break;
        }
    }

    assert!(steered, "expected steering around obstacle");
    assert!(max_abs_y > 0.40, "expected lateral detour, max_abs_y={max_abs_y:.3}");
    assert!(pos[0] > 2.1, "expected robot to pass beyond pillar x=1.4, got x={:.3}", pos[0]);
}

// Closed dead-end box has no valid detour and falls back cleanly for safety braking.
#[test]
fn dead_end_falls_back_to_stop() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    // Build a tight U-shaped enclosure blocking front, left, and right.
    let mut pts = Vec::new();
    for iy in -12..=12 {
        for iz in 2..=7 {
            pts.push([0.85, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    for ix in -4..=9 {
        for iz in 2..=7 {
            pts.push([ix as f32 * 0.10, 0.55, iz as f32 * 0.10]);
            pts.push([ix as f32 * 0.10, -0.55, iz as f32 * 0.10]);
        }
    }
    let cloud = make_cloud(&pts, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let out = planner.assist(
        op,
        [0.0, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        true,
        1.0,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(!out.active, "dead-end must not fabricate an unsafe detour: {out:?}");
}

// Close-range person standing 0.70 m straight ahead still steers smoothly around them.
#[test]
fn detours_around_close_person_ahead() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let cloud = make_cloud(&pillar_points(0.75, 0.0, 0.14), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 };

    for step in 0..90 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op,
            pos,
            yaw,
            measured,
            true,
            t,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        assert!(
            (pos[0] - 0.75).hypot(pos[1]) > 0.28,
            "collided with close person at pos={pos:?}"
        );
        if pos[0] > 1.7 {
            break;
        }
    }
    assert!(pos[0] > 1.5, "expected robot to pass close person at x=0.75, got x={:.3}", pos[0]);
}

// Reverse stick command bypasses forward detour planner.
#[test]
fn reverse_passthrough() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();
    let cloud = make_cloud(&pillar_points(1.0, 0.0, 0.15), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let op = LtNavTwist { vx: -0.4, vy: 0.0, wz: 0.0 };
    let out = planner.assist(
        op,
        [0.0, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        true,
        1.0,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(!out.active);
    assert!((out.cmd.vx + 0.4).abs() < 1e-9);
}

// After rounding a centered pillar, robot rejoins the original line and aligns heading.
#[test]
fn recovers_corridor_and_heading() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let cloud = make_cloud(&pillar_points(1.4, 0.0, 0.16), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let mut max_abs_y = 0.0_f64;
    let mut last_active = true;

    for step in 0..130 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op,
            pos,
            yaw,
            measured,
            true,
            t,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        last_active = out.active;
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        max_abs_y = max_abs_y.max(pos[1].abs());
        assert!(
            (pos[0] - 1.4).hypot(pos[1]) > 0.30,
            "collided with pillar at pos={pos:?}"
        );
        if pos[0] > 3.8 && !out.active {
            break;
        }
    }

    assert!(max_abs_y > 0.40, "expected lateral detour, max_abs_y={max_abs_y:.3}");
    assert!(pos[0] > 3.8, "expected forward recovery beyond x=3.8, got x={:.3}", pos[0]);
    assert!(pos[1].abs() < 0.25, "expected corridor rejoin |y|<0.25, got y={:.3}", pos[1]);
    assert!(yaw.abs() < 0.18, "expected heading alignment |yaw|<0.18, got yaw={yaw:.3}");
    assert!(!last_active, "expected assist to exit once recovered");
}

// Close-range obstacle detour still rejoins the original corridor line and heading.
#[test]
fn recovers_after_close_obstacle() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let cloud = make_cloud(&pillar_points(0.75, 0.0, 0.14), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 };

    for step in 0..150 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op,
            pos,
            yaw,
            measured,
            true,
            t,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        assert!(
            (pos[0] - 0.75).hypot(pos[1]) > 0.28,
            "collided with close obstacle at pos={pos:?}"
        );
        if pos[0] > 3.2 && !out.active {
            break;
        }
    }

    assert!(pos[0] > 3.2, "expected recovery past x=3.2, got x={:.3}", pos[0]);
    assert!(pos[1].abs() < 0.25, "expected corridor rejoin |y|<0.25, got y={:.3}", pos[1]);
    assert!(yaw.abs() < 0.18, "expected heading alignment |yaw|<0.18, got yaw={yaw:.3}");
}

// Alongside a long parallel barrier, robot realigns heading instead of drifting diagonally.
#[test]
fn parallel_barrier_realigns_heading() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    for ix in 14..=60 {
        for iy in -1..=1 {
            for iz in 2..=7 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    let cloud = make_cloud(&pts, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };

    for step in 0..100 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op,
            pos,
            yaw,
            measured,
            true,
            t,
            &cfg,
            &mut scene,
            &geofence,
            None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        if pos[0] >= 1.4 {
            assert!(pos[1].abs() > 0.25, "collided with barrier at pos={pos:?}");
        }
        if pos[0] > 2.4 && !out.active {
            break;
        }
    }

    assert!(pos[0] > 2.2, "expected forward travel beside barrier, got x={:.3}", pos[0]);
    assert!(yaw.abs() < 0.18, "expected parallel heading |yaw|<0.18, got yaw={yaw:.3}");
}

// Manual operator yaw clears both anchor_yaw and anchor_pos immediately.
#[test]
fn manual_yaw_cancels_anchor() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let cloud = make_cloud(&pillar_points(1.4, 0.0, 0.16), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let out1 = planner.assist(
        LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 },
        [0.0, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        true,
        1.0,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(out1.active);
    assert!(planner.anchor_yaw.is_some());
    assert!(planner.anchor_pos.is_some());

    let turn_cmd = LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.5 };
    let out2 = planner.assist(
        turn_cmd,
        [0.1, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        true,
        1.1,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(planner.anchor_yaw.is_none());
    assert!(planner.anchor_pos.is_none());
    assert!(!out2.active);
    assert!((out2.cmd.wz - 0.5).abs() < 1e-9);
}

// Wide obstacle with clear floor behind must still retain lateral virtual carrots and bypass it.
#[test]
fn wide_desk_uses_lateral_carrot() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    for ix in 13..=16 {
        for iy in -8..=8 {
            for iz in 2..=7 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    let cloud = make_cloud(&pts, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let carrots = collect_virtual_carrots(
        &mut scene,
        [0.0, 0.0, 0.0],
        0.0,
        [0.0, 0.0, 0.0],
        0.0,
        0.0,
        &geofence,
        1.0,
        0.38,
    );
    assert!(
        carrots.iter().any(|&(c, is_c)| !is_c && c[1].abs() > 0.30),
        "expected lateral bypass carrots alongside centerline, got {carrots:?}"
    );

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };

    for step in 0..160 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        if pos[0] >= 1.25 && pos[0] <= 1.65 {
            assert!(pos[1].abs() > 0.80, "collided with wide desk at pos={pos:?}");
        }
        if pos[0] > 2.6 && !out.active {
            break;
        }
    }
    assert!(pos[0] > 2.5, "expected robot to bypass wide desk, got x={:.3}", pos[0]);
}

// Longitudinal partition separating parallel lane from centerline realigns heading and exits cleanly.
#[test]
fn partition_wall_realigns_and_exits() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    // Front block at x=1.2, y in [-1.8, 0.4] plus thin partition y=0.40 for x in [1.2, 6.0].
    for iy in -18..=4 {
        for iz in 2..=7 {
            pts.push([1.2, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    for ix in 12..=60 {
        for iz in 2..=7 {
            pts.push([ix as f32 * 0.10, 0.40, iz as f32 * 0.10]);
        }
    }
    let cloud = make_cloud(&pts, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let mut exited_parallel = false;

    for step in 0..140 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        if pos[0] > 1.8 && pos[1] > 0.55 && !out.active {
            exited_parallel = true;
            break;
        }
    }

    assert!(exited_parallel, "expected parallel realign & exit alongside partition, pos={pos:?}, yaw={yaw:.3}");
    assert!(yaw.abs() < 0.10, "expected heading aligned |yaw|<0.10, got yaw={yaw:.3}");
}

// Full 1.0 m/s stick facing a close 0.95 m obstacle smoothly scales speed via braking_scale instead of stalling.
#[test]
fn close_full_stick_slows_and_detours() {
    let mut cfg = NavdConfig::default();
    cfg.teleop_max_speed_mps = 1.0;
    cfg.teleop_max_yaw_rate = 1.0;
    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(4.0);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let cloud = make_cloud(&pillar_points(0.95, 0.0, 0.15), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 };

    for step in 0..120 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        assert!(out.active || pos[0] > 1.8, "unexpected stall near close obstacle at step={step} pos={pos:?}");
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        assert!(
            (pos[0] - 0.95).hypot(pos[1]) > 0.28,
            "collided with close pillar under 1.0 m/s stick at pos={pos:?}"
        );
        if pos[0] > 2.2 {
            break;
        }
    }
    assert!(pos[0] > 2.1, "expected smooth scaled bypass past x=2.1, got x={:.3}", pos[0]);
}

// 1.25 m narrow corridor with offset obstacle exits with |yaw|<0.10 and avoids wall-to-wall ping-pong.
#[test]
fn narrow_corridor_no_pingpong_and_sidestep() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    // Corridor walls at y = +-0.63 (1.26 m clear width) over x in [-1.0, 6.0].
    for ix in -10..=60 {
        for iz in 2..=7 {
            pts.push([ix as f32 * 0.10, 0.63, iz as f32 * 0.10]);
            pts.push([ix as f32 * 0.10, -0.63, iz as f32 * 0.10]);
        }
    }
    pts.extend(pillar_points(1.4, -0.22, 0.12));
    let cloud = make_cloud(&pts, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let mut post_exit_clean = 0usize;

    for step in 0..160 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        assert!(pos[1].abs() < 0.38, "hit corridor wall at pos={pos:?}");
        assert!((pos[0] - 1.4).hypot(pos[1] + 0.22) > 0.25, "hit offset obstacle at pos={pos:?}");
        if pos[0] > 2.4 && !out.active {
            post_exit_clean += 1;
            if post_exit_clean >= 8 {
                break;
            }
        } else {
            post_exit_clean = 0;
        }
    }

    assert!(post_exit_clean >= 8, "expected ping-pong-free exit in narrow corridor, pos={pos:?}, yaw={yaw:.3}");
    assert!(yaw.abs() < 0.10, "expected |yaw|<0.10 in narrow corridor, got yaw={yaw:.3}");
}

// 1.80 m wide desk with lagged RL-like yaw response bypasses without stalling and rejoins centerline.
#[test]
fn wide_desk_laggy_yaw_no_stall() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(4.0);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    for ix in 18..=22 {
        for iy in -9..=9 {
            for iz in 2..=8 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };
    let mut replan_count = 0usize;
    let mut stall_steps = 0usize;
    let mut max_stall_steps = 0usize;

    for step in 0..240 {
        let t = 1.0 + (step as f64) * 0.1;
        if step % 5 == 0 {
            scene.ingest_cloud([pos[0], pos[1], pos[2] + 0.35], &make_cloud(&pts, t), t, t);
        }
        let out = planner.assist(
            op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        if out.replanned {
            replan_count += 1;
        }
        if out.active && out.cmd.vx.hypot(out.cmd.vy) < 0.05 {
            stall_steps += 1;
            max_stall_steps = max_stall_steps.max(stall_steps);
        } else {
            stall_steps = 0;
        }
        let actual_vx = 0.50 * measured.vx + 0.50 * out.cmd.vx;
        let actual_vy = 0.50 * measured.vy + 0.50 * out.cmd.vy;
        let actual_wz = 0.45 * measured.wz + 0.55 * out.cmd.wz;
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * actual_vx - s * actual_vy) * 0.1;
        pos[1] += (s * actual_vx + c * actual_vy) * 0.1;
        yaw = normalize_angle(yaw + actual_wz * 0.1);
        measured = LtNavTwist { vx: actual_vx, vy: actual_vy, wz: actual_wz };
        if pos[0] >= 1.78 && pos[0] <= 2.22 {
            assert!(pos[1].abs() > 1.15, "collided with 1.8 m desk at pos={pos:?}");
        }
        if pos[0] > 4.6 && !out.active {
            break;
        }
    }
    assert!(pos[0] > 4.5, "stalled before wide desk rejoin, pos={pos:?}");
    assert!(pos[1].abs() < 0.25, "expected centerline rejoin, pos={pos:?}");
    assert!(yaw.abs() < 0.12, "expected |yaw|<0.12 after exit, yaw={yaw:.3}");
    assert!(
        replan_count <= 10,
        "expected low-frequency spline replans on wide desk, got replan_count={replan_count}"
    );
    assert!(
        max_stall_steps <= 4,
        "expected no corner stall during wide desk bypass, got max_stall_steps={max_stall_steps}"
    );
}

// Tier 2 steer arc never picks a backward world sidestep near a desk corner.
#[test]
fn steer_arc_rejects_backward_sidestep() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    for ix in 18..=22 {
        for iy in -9..=9 {
            for iz in 2..=8 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    scene.ingest_cloud([1.18, -0.58, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let pos = [1.18, -0.58, 0.0];
    let yaw = -0.83;
    let chosen = scene.with_grid_view(pos, yaw, &geofence, false, |view| {
        let g = view.expect("grid view");
        select_3d_steer_arc(
            &g, pos, yaw, 0.0, [0.0, 0.0, 0.0], false, 0.55, 0.0, -1.0,
            0.8, 0.4, 1.0, 0.35, 0.10, 4.0, 4.0, 0.38,
        )
    });
    if let Some((cmd, preview, _)) = chosen {
        let end = *preview.last().unwrap();
        assert!(end[0] >= pos[0] - MAX_DETOUR_BACKTRACK_M, "backward arc picked: {end:?}");
        if linear_speed(cmd) > 1e-3 {
            let travel = normalize_angle(yaw + cmd.vy.atan2(cmd.vx));
            assert!(travel.abs() <= MAX_DETOUR_HEADING_RAD, "backward cmd travel={travel:.3}");
        }
    }
}

// Grazing the outer inflated margin halo escapes cleanly via boundary_departure_free instead of deadlocking.
#[test]
fn margin_graze_escapes_without_deadlock() {
    use crate::navd::build_final_eval_input;
    use lingtu_nav_core::control::evaluate_final_safety_with_grid;

    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(4.0);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    for ix in 18..=22 {
        for iy in -9..=9 {
            for iz in 2..=8 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    let pos = [1.60, -1.05, 0.0];
    let yaw = -1.00;
    scene.ingest_cloud([pos[0], pos[1], 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let grazed = scene.with_grid_view(pos, yaw, &geofence, false, |v| {
        v.is_some_and(|g| g.cylinder_occupancy(pos, yaw) != 0)
    });
    assert!(grazed, "test setup expects rear cylinder inside inflated corner margin");

    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };
    let measured = LtNavTwist::default();
    let out = planner.assist(op, pos, yaw, measured, true, 1.0, &cfg, &mut scene, &geofence, None);
    assert!(out.active);
    assert!(out.margin_escaping);
    assert_eq!(out.reason, "teleop_3d_escape");
    assert_eq!(out.cmd.wz, 0.0);

    let eval_in = build_final_eval_input(
        &cfg,
        lingtu_zenoh_bus::generated::enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        out.cmd,
        measured,
        true,
        Some((pos, yaw)),
        None,
        out.margin_escaping,
    );
    let dec = scene.with_grid_view(pos, yaw, &geofence, out.margin_escaping, |v| {
        evaluate_final_safety_with_grid(&eval_in, v.as_ref())
    });
    assert_eq!(dec.stopped, 0, "expected final safety margin escape to allow exit, reason={}", dec.reason_code);
    assert!(linear_speed(dec.cmd) > 0.05);
}

// Ultra-wide 2.8 m desk preserves wide lateral virtual carrots (+/-1.4 m) and bypasses without starving.
#[test]
fn ultra_wide_desk_detour() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(4.0);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);

    let mut pts = Vec::new();
    for ix in 13..=19 {
        for iy in -14..=14 {
            for iz in 2..=8 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let carrots = collect_virtual_carrots(
        &mut scene,
        [0.4, 0.0, 0.0],
        0.0,
        [0.4, 0.0, 0.0],
        0.0,
        1.0,
        &geofence,
        1.0,
        0.38,
    );
    assert!(
        carrots.iter().any(|(c, is_center)| !is_center && c[1].abs() >= 1.3),
        "expected wide lateral carrot |y|>=1.3 for 2.8 m desk, got {carrots:?}"
    );

    let mut planner = TeleopAvoidPlanner::default();
    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };
    let mut saw_detour = false;
    for step in 0..280 {
        let t = 1.0 + (step as f64) * 0.1;
        let out = planner.assist(
            op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        if out.reason == "teleop_3d_detour" {
            saw_detour = true;
        }
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        if pos[0] > 4.6 && !out.active {
            break;
        }
    }
    assert!(saw_detour, "expected teleop_3d_detour on 2.8 m desk");
    assert!(pos[0] > 4.5, "stalled before clearing 2.8 m desk, pos={pos:?}");
}

// Confirmed MotionLayer predicted pedestrian volume triggers proactive detour in teleop_avoid.
#[test]
fn detours_around_predicted_pedestrian() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    // Warm up free rays across the corridor before feeding the crossing actor
    // so MotionLayer marks vacated corridor cells Free and confirms the dynamic track.
    let origin = [0.0, 0.0, 0.35];
    let mut wall_pts = Vec::new();
    for iy in -25..=25 {
        for iz in 2..=12 {
            wall_pts.push([4.8_f32, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    for warm in 0..3 {
        let t = 0.2 * (warm + 1) as f64;
        scene.ingest_cloud(origin, &make_cloud(&wall_pts, t), t, t);
    }
    for frame in 0..5 {
        let t = 1.0 + (frame as f64) * 0.2;
        let py = -1.0_f32 + (frame as f32) * 0.25;
        let mut pts = wall_pts.clone();
        for ix in -1..=1 {
            for iy in -1..=1 {
                for iz in 2..=12 {
                    pts.push([1.5 + ix as f32 * 0.08, py + iy as f32 * 0.08, iz as f32 * 0.10]);
                }
            }
        }
        scene.ingest_cloud(origin, &make_cloud(&pts, t), t, t);
    }
    assert!(
        scene.predicted_volume_count() > 0,
        "expected MotionLayer to produce predicted_volumes"
    );

    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let out = planner.assist(
        op,
        [0.0, 0.0, 0.0],
        0.0,
        LtNavTwist::default(),
        true,
        1.85,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(out.active, "expected proactive teleop_avoid activation for predicted pedestrian: {out:?}");
    assert!(
        out.cmd.wz.abs() > 0.05 || out.cmd.vy.abs() > 0.05,
        "expected steering/sidestep around predicted pedestrian, got {out:?}"
    );
}

// Continuous 14-deg uphill ramp is followed smoothly in Z instead of false-blocking as an obstacle.
#[test]
fn uphill_ramp_stays_passthrough() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.octo_options.support_height_m = 0.39;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let slope = 14.0_f32.to_radians().tan();
    let mut pts = Vec::new();
    for ix in -6..=60 {
        let x = ix as f32 * 0.05;
        let z = if x <= 0.40 { 0.0 } else { (x - 0.40) * slope };
        for iy in -16..=16 {
            pts.push([x, iy as f32 * 0.05, z]);
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    let out = planner.assist(
        op,
        [0.0, 0.0, 0.39],
        0.0,
        LtNavTwist::default(),
        true,
        1.1,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(
        !out.active,
        "14-deg continuous uphill ramp must stay passthrough, got {out:?}"
    );
    assert!((out.cmd.vx - 0.50).abs() < 1e-6);
}

// Confirmed sub-ground drop-off rays overlay a negative-obstacle barrier that blocks forward passthrough and final safety.
#[test]
fn dropoff_edge_blocks_forward_carrot() {
    use crate::navd::build_final_eval_input;
    use lingtu_nav_core::control::evaluate_final_safety_with_grid;

    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.octo_options.support_height_m = 0.39;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    for ix in -6..=20 {
        for iy in -12..=12 {
            pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
        }
    }
    for ix in 28..=44 {
        for iy in -12..=12 {
            pts.push([ix as f32 * 0.05, iy as f32 * 0.05, -0.90]);
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let op = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
    let pos = [0.65, 0.0, 0.39];
    let out = planner.assist(
        op,
        pos,
        0.0,
        LtNavTwist::default(),
        true,
        1.1,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(
        out.active || out.cmd.vx < 0.59,
        "drop-off edge must prevent open passthrough over cliff: {out:?}"
    );

    let eval_in = build_final_eval_input(
        &cfg,
        lingtu_zenoh_bus::generated::enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        op,
        LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 },
        true,
        Some((pos, 0.0)),
        None,
        false,
    );
    let dec = scene.with_predicted_grid_view(pos, 0.0, &geofence, false, 1.1, |v| {
        evaluate_final_safety_with_grid(&eval_in, v.as_ref())
    });
    assert!(
        dec.stopped != 0 || dec.cmd.vx < 0.60,
        "final safety must brake/limit forward drive toward cliff edge: {dec:?}"
    );
}

// After bypassing a 1.80 m desk, Stanley-damped rejoin converges monotonically without
// opposite-side overshoot.
#[test]
fn wide_obstacle_rejoin_no_overshoot() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(4.0);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    for ix in 18..=22 {
        for iy in -9..=9 {
            for iz in 2..=8 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut pos = [0.0_f64, 0.0, 0.0];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };
    let mut detour_sign = 0.0_f64;
    let mut worst_opposite_overshoot = 0.0_f64;

    for step in 0..240 {
        let t = 1.0 + (step as f64) * 0.1;
        if step % 5 == 0 {
            scene.ingest_cloud([pos[0], pos[1], pos[2] + 0.35], &make_cloud(&pts, t), t, t);
        }
        let out = planner.assist(
            op, pos, yaw, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        if detour_sign == 0.0 && pos[1].abs() > 0.60 {
            detour_sign = pos[1].signum();
        }
        if detour_sign != 0.0 && pos[0] > 2.4 {
            let opp = -(pos[1] * detour_sign);
            if opp > worst_opposite_overshoot {
                worst_opposite_overshoot = opp;
            }
        }
        if pos[0] > 6.5 && !out.active {
            break;
        }
    }
    assert!(pos[0] > 5.0, "expected progress past x=5.0, pos={pos:?}");
    assert!(
        worst_opposite_overshoot < 0.18,
        "excessive opposite-side overshoot={worst_opposite_overshoot:.3} m"
    );
    assert!(pos[1].abs() <= 0.20, "expected centerline convergence, pos={pos:?}");
}

// Continuous 25 deg ascending and descending slopes stay passthrough without false braking.
#[test]
fn stair_slope_teleop_follows_elevation() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.octo_options.support_height_m = 0.39;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let slope = 25.0_f32.to_radians().tan();
    let mut pts = Vec::new();
    for ix in -8..=70 {
        let x = ix as f32 * 0.05;
        let z = if x <= 0.40 { 0.0 } else { (x - 0.40) * slope };
        for iy in -16..=16 {
            pts.push([x, iy as f32 * 0.05, z]);
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.39], &make_cloud(&pts, 1.0), 1.0, 1.0);
    let op = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    let up = planner.assist(
        op, [0.0, 0.0, 0.39], 0.0, LtNavTwist::default(), true, 1.1, &cfg, &mut scene, &geofence, None,
    );
    assert!(!up.active && (up.cmd.vx - 0.45).abs() < 1e-6, "25 deg ascent must stay passthrough: {up:?}");

    // Descending 25 deg staircase (step drops smoothly ahead).
    let mut desc_scene = ObstacleScene3D::new(&cfg);
    let mut dpts = Vec::new();
    for ix in -8..=70 {
        let x = ix as f32 * 0.05;
        let z = if x <= 0.35 { 1.40 } else { 1.40 - (x - 0.35) * slope };
        for iy in -16..=16 {
            dpts.push([x, iy as f32 * 0.05, z]);
        }
    }
    desc_scene.ingest_cloud([0.0, 0.0, 1.79], &make_cloud(&dpts, 1.0), 1.0, 1.0);
    let mut desc_planner = TeleopAvoidPlanner::default();
    let down = desc_planner.assist(
        op, [0.0, 0.0, 1.79], 0.0, LtNavTwist::default(), true, 1.1, &cfg, &mut desc_scene, &geofence, None,
    );
    assert!(!down.active && (down.cmd.vx - 0.45).abs() < 1e-6, "25 deg descent must stay passthrough: {down:?}");
}
