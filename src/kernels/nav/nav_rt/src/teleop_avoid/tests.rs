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

fn alcove_cloud(face: f32, side: f32, now: f64) -> msg::PointCloud2 {
    let mut pts = Vec::new();
    for iz in 2..=7 {
        let z = iz as f32 * 0.1;
        for i in -15..=15 {
            pts.push([face, i as f32 * 0.1, z]);
        }
        for i in -24..=(face * 10.0).ceil() as i32 {
            pts.push([i as f32 * 0.1, side, z]);
            pts.push([i as f32 * 0.1, -side, z]);
        }
    }
    make_cloud(&pts, now)
}

// A steady stick at a U-shaped wall must settle, even as scans cross a cell face.
#[test]
fn dead_end_settles() {
    use crate::navd::build_final_eval_input;
    use lingtu_zenoh_bus::generated::enums::NavigationControlMode;

    let mut cfg = NavdConfig {
        tick_hz: 100.0,
        collision_cylinder_radius_m: 0.25,
        collision_cylinder_offset_m: 0.19,
        collision_clearance_below_m: 0.10,
        collision_clearance_above_m: 0.24,
        turn_half_extents_m: Some([0.43, 0.205]),
        smoother_x_decel_mps2: Some(4.0),
        smoother_y_decel_mps2: Some(4.0),
        ..NavdConfig::default()
    };
    cfg.octo_options.support_height_m = 0.35;
    let mut scene = ObstacleScene3D::new(&cfg);
    let fence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();
    let stick = LtNavTwist { vx: 0.25, ..Default::default() };
    let mut measured = LtNavTwist::default();
    let mut pos = [0.0, 0.0, 0.35];
    let mut changes = 0;
    let mut direction = 0.0;
    let mut brake_ticks = 0;
    for tick in 0..250 {
        let now = 1.0 + tick as f64 * 0.01;
        if tick % 10 == 0 {
            let face = 0.77 + (0.035 * (tick as f64 * 0.194).sin()) as f32;
            scene.ingest_cloud([pos[0] + 0.24, pos[1], 0.55], &alcove_cloud(face, 0.53, now), now, now);
        }
        let out = planner.assist(stick, pos, 0.0, measured, true, now, &cfg, &mut scene, &fence, None);
        let input = build_final_eval_input(
            &cfg, NavigationControlMode::TELEOP_AVOID, false, false, false, false,
            out.cmd, measured, true, Some((pos, 0.0)), None, out.margin_escaping,
        );
        let decision = scene.evaluate_safety(&input, &fence, false, now);
        planner.observe_safety(stick, &decision, &cfg);
        if decision.stopped != 0 {
            brake_ticks += usize::from(linear_speed(out.cmd) > 1e-4);
        }
        measured = decision.cmd;
        if measured.vx.abs() > 0.03 {
            if measured.vx * direction < 0.0 {
                changes += 1;
            }
            direction = measured.vx.signum();
        }
        pos[0] += 0.01 * measured.vx;
        pos[1] += 0.01 * measured.vy;
    }
    assert!(pos[0] > 0.1 && pos[0] < 0.39, "expected an approach and stop: {pos:?}");
    assert!(changes <= 1 && brake_ticks <= 1, "reversals={changes}, brake ticks={brake_ticks}");
    assert!(linear_speed(measured) <= 0.03);

    // A later scan puts the stopped front bumper back inside the buffer.
    let cloud = alcove_cloud(pos[0] as f32 + 0.395, 0.53, 3.5);
    scene.ingest_cloud([pos[0], pos[1], 0.55], &cloud, 3.5, 3.5);
    let held = planner.assist(stick, pos, 0.0, measured, true, 3.5, &cfg, &mut scene, &fence, None);
    assert_eq!(held.cmd, LtNavTwist::default(), "rearmed on a held stick: {held:?}");
    planner.assist(LtNavTwist::default(), pos, 0.0, measured, true, 3.51, &cfg, &mut scene, &fence, None);
    let fresh = planner.assist(stick, pos, 0.0, measured, true, 3.52, &cfg, &mut scene, &fence, None);
    assert!(fresh.margin_escaping && fresh.cmd.vx < 0.0, "fresh input: {fresh:?}");
}

// Only the safety-limited target describes available motion. The first, small
// output of the velocity smoother must never be interpreted as a blocked stick.
#[test]
fn limited_stick_settles() {
    let cfg = NavdConfig::default();
    let stick = LtNavTwist { vx: 0.25, ..Default::default() };
    for (vx, slowed, hold) in [(0.039, 1, true), (0.039, 0, false), (0.20, 1, false)] {
        let mut planner = TeleopAvoidPlanner { anchor_yaw: Some(0.0), ..Default::default() };
        let decision = LtNavCmdSafetyDecision {
            cmd: LtNavTwist { vx, ..Default::default() },
            slowed,
            ..Default::default()
        };
        planner.observe_safety(stick, &decision, &cfg);
        assert_eq!(planner.blocked_stick.is_some(), hold, "vx={vx}, slowed={slowed}");
    }
}

// Normal assist ramping must not become a second speed limiter inside MPPI.
#[test]
fn assist_ramp_feedback() {
    let cfg = wide_body_config();
    let mut scene = ObstacleScene3D::new(&cfg);
    let fence = GeofenceStore::new(None);
    let pos = [0.0, 0.0, 0.39];
    let goal = [3.0, 0.0, 0.39];
    scene.ingest_cloud(pos, &make_cloud(&pillar_points(1.0, 2.0, 0.1), 1.0), 1.0, 1.0);
    let stick = LtNavTwist { vx: 0.45, ..Default::default() };
    for (mode, slowed, limited) in [
        (AssistMode::Detour, 0, false),
        (AssistMode::Detour, 1, true),
        (AssistMode::Steer, 1, false),
    ] {
        let mut planner = TeleopAvoidPlanner { last_mode: mode, ..Default::default() };
        planner.mppi.record_applied(stick);
        let decision = LtNavCmdSafetyDecision {
            cmd: LtNavTwist { vx: 0.20, ..Default::default() },
            slowed,
            ..Default::default()
        };
        planner.observe_safety(stick, &decision, &cfg);
        assert_eq!(planner.last_cmd, Some(decision.cmd));
        let step = scene.with_predicted_grid_view(pos, 0.0, &fence, true, 1.0, |view| {
            let grid = view.unwrap();
            planner.esdf.update_if_needed_for_z_range(&grid, pos, pos[2], pos[2], 1, 0);
            planner.mppi.step(
                pos, 0.0, stick, &[pos, goal], goal, None, false, 1.0,
                &cfg.mppi_config(cfg.goal_reached_m, None), &grid, &planner.esdf,
            )
        });
        let Mppi3dStepOutcome::Command { twist, .. } = step else { panic!("open path blocked") };
        assert_eq!(twist.vx < 0.30, limited, "{mode:?} slowed={slowed} vx={}", twist.vx);
    }
}

fn wide_body_config() -> NavdConfig {
    let mut cfg = NavdConfig {
        tick_hz: 100.0,
        collision_cylinder_radius_m: 0.31,
        collision_cylinder_offset_m: 0.17,
        collision_clearance_below_m: 0.05,
        collision_clearance_above_m: 0.35,
        turn_half_extents_m: Some([0.55, 0.35]),
        smoother_x_decel_mps2: Some(4.0),
        smoother_y_decel_mps2: Some(4.0),
        smoother_yaw_decel_rad_s2: Some(4.0),
        teleop_max_yaw_rate: 1.0,
        ..NavdConfig::default()
    };
    cfg.octo_options.support_height_m = 0.39;
    cfg
}

// An oblique approach can make the first steering side infeasible. Repeatedly
// favouring it over the selected arc reverses yaw every one or two ticks.
#[test]
fn steering_side_settles() {
    let cfg = wide_body_config();
    let mut scene = ObstacleScene3D::new(&cfg);
    let fence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();
    let stick = LtNavTwist { vx: 0.2584, ..Default::default() };
    let mut measured = LtNavTwist::default();
    let mut pos = [0.0, 0.0004, 0.39];
    let mut yaw = 0.06326_f64;
    let mut reversals = 0;
    let mut reused = false;
    for tick in 0..100 {
        let now = 1.0 + tick as f64 * 0.01;
        if tick % 20 == 0 {
            let face = 1.318 + (0.035 * (tick as f64 * 0.097).sin()) as f32;
            let origin = [pos[0] + 0.403 * yaw.cos(), pos[1] + 0.403 * yaw.sin(), 0.45];
            scene.ingest_cloud(origin, &alcove_cloud(face, 0.8312, now), now, now);
        }
        let out = planner.assist(stick, pos, yaw, measured, true, now, &cfg, &mut scene, &fence, None);
        if out.reason == "teleop_3d_steer" && !out.replanned {
            assert_eq!(out.cmd, measured);
            reused = true;
        }
        if out.cmd.wz * measured.wz < 0.0 {
            reversals += 1;
        }
        measured = out.cmd;
        let (s, c) = (yaw + 0.005 * measured.wz).sin_cos();
        pos[0] += 0.01 * (c * measured.vx - s * measured.vy);
        pos[1] += 0.01 * (s * measured.vx + c * measured.vy);
        yaw += 0.01 * measured.wz;
    }
    assert!(pos[0] > 0.1, "no approach: {pos:?}");
    assert!(reversals <= 2, "steering reversals={reversals}");
    assert!(reused, "reselected the steering arc every tick");
}

// A front-only scan leaves the rear corners unseen. An A* guide around
// those blind corners must not turn a forward stick into a local backout.
#[test]
fn blind_corner_detour() {
    let cfg = wide_body_config();
    let mut scene = ObstacleScene3D::new(&cfg);
    let fence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();
    let pos = [0.0, 0.0, 0.39];
    let stick = LtNavTwist { vx: 0.35, ..Default::default() };
    let mut pts = Vec::new();
    for k in -450..450 {
        let (s, c) = ((k as f64 + 0.5) * std::f64::consts::PI / 900.0).sin_cos();
        let d = (0.45 / c).min(0.55 / s.abs());
        pts.push([(0.40 + d * c) as f32, (d * s) as f32, 0.45]);
    }
    scene.ingest_cloud([0.40, 0.0, 0.45], &make_cloud(&pts, 1.0), 1.0, 1.0);
    let out = planner.assist(
        stick, pos, 0.0, LtNavTwist::default(), true, 1.0, &cfg, &mut scene, &fence, None,
    );
    assert!(out.cmd.vx >= 0.0);
    assert_eq!(out.cmd.wz, 0.0, "turn despite a blocked front and no observed exit");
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

// The bumper starts inside the margin. The operator must be able to back out,
// unless the rear swept volume also contains an obstacle.
#[test]
fn reverse_from_margin() {
    use crate::navd::build_final_eval_input;
    use lingtu_nav_core::control::evaluate_final_safety_with_grid_pitched;
    use lingtu_zenoh_bus::generated::enums::NavigationControlMode;

    let cfg = NavdConfig {
        turn_half_extents_m: Some([0.55, 0.35]),
        collision_cylinder_radius_m: 0.31,
        collision_cylinder_offset_m: 0.17,
        collision_clearance_below_m: 0.05,
        collision_clearance_above_m: 0.35,
        ..NavdConfig::default()
    };
    let fence = GeofenceStore::new(None);
    let stick = LtNavTwist { vx: -0.25, ..Default::default() };
    let pos = [0.0, 0.0, 0.39];
    for (rear_post, ledge) in [(false, false), (true, false), (false, true)] {
        let mut scene = ObstacleScene3D::new(&cfg);
        let mut pts = pillar_points(0.535, 0.0, 0.02);
        if rear_post {
            pts.extend(pillar_points(-0.65, 0.3, 0.02));
        }
        for x in (if ledge { 0 } else { -12 })..=4 {
            for y in -4..=4 {
                pts.push([x as f32 * 0.05, y as f32 * 0.05, 0.0]);
            }
        }
        scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);
        let mut planner = TeleopAvoidPlanner::default();
        let out = planner.assist(
            stick, pos, 0.0, LtNavTwist::default(), true, 1.0, &cfg, &mut scene, &fence, None,
        );
        assert!(!out.active && out.cmd.vx == stick.vx);
        let input = build_final_eval_input(
            &cfg, NavigationControlMode::TELEOP_AVOID, false, false, false, false,
            out.cmd, LtNavTwist::default(), true, Some((pos, 0.0)), None, out.margin_escaping,
        );
        let dec = scene.with_predicted_grid_view(pos, 0.0, &fence, out.margin_escaping, 1.0, |v| {
            let g = v.as_ref().unwrap();
            assert!(g.has_ground_support(pos, 0.39));
            assert_eq!(g.has_ground_support([-0.20, 0.0, 0.39], 0.39), !ledge);
            evaluate_final_safety_with_grid_pitched(&input, Some(g), 0.0, 0.39)
        });
        assert_eq!(dec.cmd.vx < -0.03, !rear_post && !ledge, "post={rear_post}, ledge={ledge}, {dec:?}");
    }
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

// Forward Euler put this 0.70 m steering preview about 4.4 cm off the circular arc.
#[test]
fn steering_arc_endpoint() {
    let cfg = wide_body_config();
    let fence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [0.0, 0.0, 0.39];
    scene.ingest_cloud(pos, &alcove_cloud(2.0, 1.5, 1.0), 1.0, 1.0);
    scene.with_grid_view(pos, 0.0, &fence, false, |view| {
        let grid = view.expect("grid");
        for wz in [-0.30, 0.30] {
            let cmd = LtNavTwist { vx: 0.173025, vy: 0.0, wz };
            let (distance, end, yaw, _) = rollout_arc(&grid, pos, 0.0, 0.0, cmd, MIN_ARC_FREE_M, 0.39);
            assert!((distance - MIN_ARC_FREE_M).abs() < 1e-9, "overshoot {distance}");
            let radius = cmd.vx / wz;
            let dx = end[0] - radius * yaw.sin();
            let dy = end[1] - radius * (1.0 - yaw.cos());
            assert!(dx.hypot(dy) < 0.001, "arc error = {} m", dx.hypot(dy));

            // If the next pose is blocked, the preview and its yaw must both
            // describe the same last accepted sample.
            let pos = [1.22, 0.0, 0.39];
            let (distance, _, yaw, _) = rollout_arc(&grid, pos, 0.0, 0.0, cmd, MIN_ARC_FREE_M, 0.39);
            assert!(distance < MIN_ARC_FREE_M);
            assert!((yaw - distance * wz / cmd.vx).abs() < 1e-9, "endpoint yaw {yaw}");
        }
    });
}


// A 0.85 m arc suffices to keep steering, but not to switch sides
// automatically. A wider opening or an explicit turn can change sides.
#[test]
fn steering_side_change() {
    let cfg = wide_body_config();
    let fence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    scene.ingest_cloud([0.0, 0.0, 0.6], &alcove_cloud(2.0, 0.55, 1.0), 1.0, 1.0);
    let mut choose = |x, stick_yaw, preference| {
        let pos = [x, 0.0, 0.39];
        scene.with_grid_view(pos, 0.20, &fence, false, |view| {
            select_3d_steer_arc(
                &view.expect("grid"), pos, 0.20, 0.0, 0.0, 0.0, pos, false, 0.60, stick_yaw, preference,
                0.8, 0.4, 1.0, 0.35, 0.10, 4.0, 4.0, 0.39, None, None,
            )
            .map(|(_, _, side)| side)
        })
    };
    assert_eq!(choose(0.65, 0.0, -1.0), Some(-1.0));
    assert_eq!(choose(0.65, 0.0, 1.0), None);
    assert_eq!(choose(0.65, -0.4, 1.0), Some(-1.0));
    assert_eq!(choose(0.20, 0.0, 1.0), Some(-1.0));
}

// The next pose can make a previously clear arc unsafe even between scans.
#[test]
fn steer_rechecks_arc() {
    let cfg = wide_body_config();
    let fence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    scene.ingest_cloud([0.0, 0.0, 0.6], &alcove_cloud(2.0, 1.5, 1.0), 1.0, 1.0);
    let prior = LtNavTwist { vx: 0.60 * 0.85, vy: 0.0, wz: -0.30 };
    let mut choose = |x, speed| {
        let pos = [x, 0.0, 0.39];
        scene.with_grid_view(pos, 0.0, &fence, false, |view| {
            select_3d_steer_arc(
                &view.expect("grid"), pos, 0.0, 0.0, 0.0, 0.0, pos, false, speed, 0.0, 1.0,
                0.8, 0.4, 1.0, 0.35, 0.10, 4.0, 4.0, 0.39, Some(prior), None,
            )
            .map(|(cmd, _, _)| cmd)
        })
    };
    assert_eq!(choose(0.0, 0.60), Some(prior));
    assert_ne!(choose(0.0, 0.30), Some(prior));
    assert_ne!(choose(1.30, 0.60), Some(prior));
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
            &g, pos, yaw, 0.0, 0.0, 0.0, [0.0, 0.0, 0.0], false, 0.55, 0.0, -1.0,
            0.8, 0.4, 1.0, 0.35, 0.10, 4.0, 4.0, 0.38, None, None,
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
    let next = planner.assist(op, pos, yaw, measured, true, 1.01, &cfg, &mut scene, &geofence, None);
    assert!(out.replanned && !next.replanned && next.margin_escaping);
    assert_eq!(next.cmd, out.cmd);

    // New returns in the selected exit invalidate that direction on the next tick.
    let end = *out.local_path.as_ref().unwrap().last().unwrap();
    pts.extend(pillar_points(end[0] as f32, end[1] as f32, 0.12));
    scene.ingest_cloud([pos[0], pos[1], 0.35], &make_cloud(&pts, 1.1), 1.1, 1.1);
    let blocked = planner.assist(op, pos, yaw, measured, true, 1.1, &cfg, &mut scene, &geofence, None);
    assert!(!blocked.margin_escaping || (blocked.replanned && blocked.cmd != out.cmd));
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

// Flat-floor approach to discrete 16 cm risers stays passthrough, while a box on the stairs triggers avoidance.
#[test]
fn discrete_stairs_climb_and_block_box() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.octo_options.support_height_m = 0.39;
    let geofence = GeofenceStore::new(None);

    let mut pts = Vec::new();
    for ix in -8..=70 {
        let x = ix as f32 * 0.05;
        let step = if x < 0.30 {
            0
        } else {
            (((x - 0.30) / 0.30).floor() as i32 + 1).min(8)
        };
        let z = step as f32 * 0.16;
        for iy in -16..=16 {
            let y = iy as f32 * 0.05;
            pts.push([x, y, z]);
            // Add vertical riser face points at each tread transition.
            if step > 0 && ((x - 0.30) % 0.30).abs() < 0.03 {
                for rz in 1..=3 {
                    pts.push([x, y, (step - 1) as f32 * 0.16 + rz as f32 * 0.04]);
                }
            }
        }
    }
    let mut scene = ObstacleScene3D::new(&cfg);
    scene.ingest_cloud([0.0, 0.0, 0.39], &make_cloud(&pts, 1.0), 1.0, 1.0);
    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    let climb = planner.assist(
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
        !climb.active && (climb.cmd.vx - 0.45).abs() < 1e-6,
        "discrete 16 cm staircase entry must stay passthrough: {climb:?}"
    );

    // Place a 0.60 m tall box sitting on step 2 (x = 0.65..0.95) -> must trigger avoidance/brake.
    let mut blocked_pts = pts;
    for ix in 13..=19 {
        for iy in -6..=6 {
            for iz in 0..=12 {
                blocked_pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.32 + iz as f32 * 0.05]);
            }
        }
    }
    let mut blocked_scene = ObstacleScene3D::new(&cfg);
    blocked_scene.ingest_cloud([0.0, 0.0, 0.39], &make_cloud(&blocked_pts, 1.0), 1.0, 1.0);
    let mut blocked_planner = TeleopAvoidPlanner::default();
    let avoid = blocked_planner.assist(
        op,
        [0.0, 0.0, 0.39],
        0.0,
        LtNavTwist::default(),
        true,
        1.1,
        &cfg,
        &mut blocked_scene,
        &geofence,
        None,
    );
    assert!(
        avoid.active || avoid.cmd.vx < 0.44,
        "box placed on staircase must still trigger avoidance/braking: {avoid:?}"
    );
}

// A centerline A* guide can be reachable even when no safe first motion exists.
#[test]
fn rejected_guide_retries() {
    let cfg = wide_body_config();
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut pts = pillar_points(1.91, -0.24, 0.16);
    for i in -30..=80 {
        for z in 2..=7 {
            for y in [-0.7809, 0.7809] {
                pts.push([i as f32 * 0.075, y, z as f32 * 0.1]);
            }
        }
    }
    let pos = [1.1232, 0.1539, 0.39];
    let yaw = 0.234;
    scene.ingest_cloud([1.515, 0.247, 0.45], &make_cloud(&pts, 1.0), 1.0, 1.0);
    let mut planner = TeleopAvoidPlanner {
        anchor_yaw: Some(0.0),
        anchor_pos: Some([0.0, 0.053, 0.39]),
        blocked_stick: Some(0.0),
        ..Default::default()
    };
    let stick = LtNavTwist { vx: 0.4953, ..Default::default() };
    let fence = GeofenceStore::new(None);
    let mut attempts = 0;
    for tick in 0..20 {
        let now = 1.0 + tick as f64 * 0.01;
        let out = planner.assist(stick, pos, yaw, LtNavTwist::default(), true, now, &cfg, &mut scene, &fence, None);
        attempts += usize::from(planner.last_detour_plan_s == now);
        assert_eq!(out.cmd, LtNavTwist::default(), "{tick} {out:?}");
    }
    assert_eq!(attempts, 1);
}

struct CountingScene {
    inner: ObstacleScene3D,
    calls: usize,
    rollout_views: usize,
    tried_side: bool,
}

impl NavScene for CountingScene {
    fn with_grid_view<R>(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.inner
            .with_grid_view(pos, yaw, geofence, allow_boundary_departure, f)
    }
    fn with_predicted_grid_view<R>(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        geofence: &GeofenceStore,
        allow_boundary_departure: bool,
        mono_s: f64,
        f: impl FnOnce(Option<ScanGridView<'_>>) -> R,
    ) -> R {
        self.rollout_views += usize::from(allow_boundary_departure);
        self.inner.with_predicted_grid_view(
            pos,
            yaw,
            geofence,
            allow_boundary_departure,
            mono_s,
            f,
        )
    }
    fn path_segment_blocked(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
    ) -> bool {
        self.inner
            .path_segment_blocked(pos, yaw, waypoints, cursor, lookahead_m, geofence)
    }
    fn path_segment_blocked_at(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        waypoints: &[[f64; 3]],
        cursor: usize,
        lookahead_m: f64,
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> bool {
        self.inner.path_segment_blocked_at(
            pos,
            yaw,
            waypoints,
            cursor,
            lookahead_m,
            geofence,
            mono_s,
        )
    }
    fn plan_local_detour(
        &mut self,
        start: [f64; 3],
        yaw: f64,
        goal: [f64; 3],
        geofence: &GeofenceStore,
    ) -> Option<Vec<[f64; 3]>> {
        self.plan_local_detour_at(start, yaw, goal, geofence, 0.0)
    }
    fn plan_local_detour_at(
        &mut self,
        start: [f64; 3],
        yaw: f64,
        goal: [f64; 3],
        geofence: &GeofenceStore,
        mono_s: f64,
    ) -> Option<Vec<[f64; 3]>> {
        self.calls += 1;
        if goal[1].abs() > 0.25 {
            self.tried_side = true;
        }
        let _ = (start, yaw, geofence, mono_s);
        None
    }
    fn map_generation(&self) -> u64 {
        self.inner.map_generation()
    }
}

// Failed A* detour must honor the 0.70 s cooldown and reserve a slot for side carrots.
#[test]
fn failed_astar_cooldown_and_side_slot() {

    let cfg = NavdConfig::default();
    let mut inner = ObstacleScene3D::new(&cfg);
    // Wall across x = 1.0 m so centerline goals beyond the wall are pose_clear, while A* fails.
    let mut pts = Vec::new();
    for iy in -24..=24 {
        for iz in 4..=18 {
            pts.push([1.0, iy as f32 * 0.05, iz as f32 * 0.05]);
        }
    }
    inner.ingest_cloud([0.0, 0.0, 0.45], &make_cloud(&pts, 1.0), 1.0, 1.0);
    let mut scene = CountingScene {
        inner,
        calls: 0,
        rollout_views: 0,
        tried_side: false,
    };
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };

    // Tick 1: immediate attempt runs up to 2 A* calls and includes a side carrot.
    let _ = planner.assist(
        op, [0.0, 0.0, 0.45], 0.0, LtNavTwist::default(), true, 1.00, &cfg, &mut scene, &geofence, None,
    );
    assert_eq!(scene.calls, 2, "expected 2 A* tries on initial blocked tick");
    assert!(scene.tried_side, "second A* slot must try a side carrot instead of 2 center carrots");

    // Subsequent ticks within 0.70 s cooldown must NOT re-run A*.
    for k in 1..=10 {
        let t = 1.00 + k as f64 * 0.05; // 1.05..1.50 s (< 1.70 s)
        let _ = planner.assist(
            op, [0.0, 0.0, 0.45], 0.0, LtNavTwist::default(), true, t, &cfg, &mut scene, &geofence, None,
        );
    }
    assert_eq!(scene.calls, 2, "cooldown must block A* retries for 0.70 s after failure");

    // Once 0.70 s elapses, retry is permitted again.
    let _ = planner.assist(
        op, [0.0, 0.0, 0.45], 0.0, LtNavTwist::default(), true, 1.75, &cfg, &mut scene, &geofence, None,
    );
    assert!(scene.calls > 2, "expected A* retry after 0.70 s cooldown elapsed");

    // Dead-end boxed enclosure hits clear_detour() fallback and must STILL preserve the 0.70 s cooldown.
    let mut box_pts = Vec::new();
    for s in -12..=12 {
        for iz in 4..=18 {
            let v = s as f32 * 0.05;
            let z = iz as f32 * 0.05;
            box_pts.push([0.55, v, z]);
            box_pts.push([-0.55, v, z]);
            box_pts.push([v, 0.55, z]);
            box_pts.push([v, -0.55, z]);
        }
    }
    let mut boxed_inner = ObstacleScene3D::new(&cfg);
    boxed_inner.ingest_cloud([0.0, 0.0, 0.45], &make_cloud(&box_pts, 1.0), 1.0, 1.0);
    let mut boxed_scene = CountingScene {
        inner: boxed_inner,
        calls: 0,
        rollout_views: 0,
        tried_side: false,
    };
    let mut boxed_planner = TeleopAvoidPlanner::default();
    let out0 = boxed_planner.assist(
        op, [0.0, 0.0, 0.45], 0.0, LtNavTwist::default(), true, 1.00, &cfg, &mut boxed_scene, &geofence, None,
    );
    assert!(!out0.active, "boxed dead-end should fall back to passthrough/clear_detour");
    let calls_after_box = boxed_scene.calls;
    assert!(calls_after_box > 0);
    for k in 1..=8 {
        let t = 1.00 + k as f64 * 0.05;
        let _ = boxed_planner.assist(
            op, [0.0, 0.0, 0.45], 0.0, LtNavTwist::default(), true, t, &cfg, &mut boxed_scene, &geofence, None,
        );
    }
    assert_eq!(
        boxed_scene.calls, calls_after_box,
        "dead-end clear_detour must not wipe last_detour_failed cooldown"
    );

    // Once stopped, one failed rollout is enough for this static observation.
    let stop = LtNavCmdSafetyDecision { stopped: 1, ..Default::default() };
    boxed_planner.observe_safety(op, &stop, &cfg);
    let pos = [0.0, 0.0, 0.45];
    assert_eq!(
        boxed_planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 1.45, &cfg, &mut boxed_scene, &geofence, None).cmd,
        LtNavTwist::default()
    );
    let views = boxed_scene.rollout_views;
    assert_eq!(
        boxed_planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 1.46, &cfg, &mut boxed_scene, &geofence, None).cmd,
        LtNavTwist::default()
    );
    assert_eq!(boxed_scene.rollout_views, views);
    boxed_scene.inner.ingest_cloud(pos, &make_cloud(&box_pts, 1.5), 1.5, 1.5);
    let _ = boxed_planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 1.8, &cfg, &mut boxed_scene, &geofence, None);
    assert!(boxed_scene.rollout_views > views);
    let settled_views = boxed_scene.rollout_views;
    let settled_guides = boxed_planner.search_counts().0;
    boxed_scene.inner.ingest_cloud(pos, &make_cloud(&box_pts, 2.6), 2.6, 2.6);
    assert_eq!(
        boxed_planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 2.6, &cfg, &mut boxed_scene, &geofence, None).cmd,
        LtNavTwist::default()
    );
    assert_eq!(boxed_scene.rollout_views, settled_views);
    assert_eq!(boxed_planner.search_counts().0, settled_guides);
    // Opening a gap in the enclosure flips occupied voxels and wakes search on the next tick.
    let gap_pts: Vec<[f32; 3]> = box_pts
        .into_iter()
        .filter(|p| !(p[0] > 0.45 && p[1].abs() < 0.35))
        .collect();
    boxed_scene.inner.ingest_cloud(pos, &make_cloud(&gap_pts, 2.7), 2.7, 2.7);
    let _ = boxed_planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 2.7, &cfg, &mut boxed_scene, &geofence, None);
    assert!(boxed_scene.rollout_views > settled_views);
    assert_eq!(boxed_planner.search_counts().0, boxed_scene.calls as u64);
}

// Stationary robot receiving unchanged wall clouds skips redundant search until world/stick changes.
#[test]
fn stationary_same_wall_skips_search() {
    let cfg = NavdConfig::default();
    let geofence = GeofenceStore::new(None);
    let pos = [0.0, 0.0, 0.45];
    let op = LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 };
    let mut wall_pts = Vec::new();
    for s in -12..=12 {
        for iz in 4..=18 {
            let v = s as f32 * 0.05;
            let z = iz as f32 * 0.05;
            wall_pts.push([0.55, v, z]);
            wall_pts.push([v, 0.55, z]);
            wall_pts.push([v, -0.55, z]);
        }
    }
    let mut inner = ObstacleScene3D::new(&cfg);
    inner.ingest_cloud(pos, &make_cloud(&wall_pts, 1.0), 1.0, 1.0);
    inner.ingest_cloud(pos, &make_cloud(&wall_pts, 1.1), 1.1, 1.1);
    let mut scene = CountingScene {
        inner,
        calls: 0,
        rollout_views: 0,
        tried_side: false,
    };
    let mut planner = TeleopAvoidPlanner::default();
    let _ = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 1.9, &cfg, &mut scene, &geofence, None);
    let stop = LtNavCmdSafetyDecision { stopped: 1, ..Default::default() };
    planner.observe_safety(op, &stop, &cfg);
    // Run the settled stopped search once A* cooldown (0.70 s) allows a full check.
    let _ = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 2.65, &cfg, &mut scene, &geofence, None);
    let base_counts = planner.search_counts();
    let base_views = scene.rollout_views;
    for k in 1..=10 {
        let t = 2.7 + k as f64 * 0.25;
        scene.inner.ingest_cloud(pos, &make_cloud(&wall_pts, t), t, t);
        let out = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, t, &cfg, &mut scene, &geofence, None);
        assert_eq!(out.cmd, LtNavTwist::default());
    }
    assert_eq!(planner.search_counts(), base_counts);
    assert_eq!(scene.rollout_views, base_views);

    // Changing stick direction triggers a fresh search immediately.
    let turn_op = LtNavTwist { vx: 0.0, vy: 0.5, wz: 0.0 };
    let _ = planner.assist(turn_op, pos, 0.0, LtNavTwist::default(), true, 4.7, &cfg, &mut scene, &geofence, None);
    assert!(scene.rollout_views > base_views);

    // Restoring stick & settling again, then changing geofence also wakes search.
    let _ = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 4.8, &cfg, &mut scene, &geofence, None);
    planner.observe_safety(op, &stop, &cfg);
    let _ = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 5.6, &cfg, &mut scene, &geofence, None);
    let views_before_gf = scene.rollout_views;
    let mut gf2 = GeofenceStore::new(None);
    let ack = gf2.handle_command(&msg::GeofenceCommandRequest {
        request_id: "r-gf".into(),
        action: lingtu_zenoh_bus::generated::enums::GeofenceAction::ADD,
        name: "block".into(),
        polygon: vec![
            msg::Point { x: -2.5, y: -2.0, z: 0.0 },
            msg::Point { x: -1.0, y: -2.0, z: 0.0 },
            msg::Point { x: -1.0, y: 2.0, z: 0.0 },
            msg::Point { x: -2.5, y: 2.0, z: 0.0 },
        ],
        ..Default::default()
    });
    assert!(ack.accepted);
    let _ = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 5.7, &cfg, &mut scene, &gf2, None);
    assert!(scene.rollout_views > views_before_gf);
}

// Front cliff must brake direct forward commands in evaluate_safety and full dead-end teleop_avoid.
#[test]
fn cliff_stops_through_evaluate_safety() {
    use crate::navd::build_final_eval_input;
    use lingtu_zenoh_bus::generated::enums;

    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    // Case A: open platform (x in [-1.2, 0.55], z = 0.0) with sheer front cliff at x in [0.70, 2.4].
    // Sample voxel centers `(ix + 0.5) * 0.05` so IEEE-754 f32 boundary rounding (`7 * 0.05 < 0.35`)
    // does not leave an artificial 1-cell crack in the solid platform.
    let mut pts = Vec::new();
    for ix in -24..=10 {
        for iy in -30..=30 {
            pts.push([(ix as f32 + 0.5) * 0.05, (iy as f32 + 0.5) * 0.05, 0.0]);
        }
    }
    for ix in 14..=48 {
        for iy in -30..=30 {
            pts.push([(ix as f32 + 0.5) * 0.05, (iy as f32 + 0.5) * 0.05, -1.20]);
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.45], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let op = LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 };
    let direct_eval = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        op,
        LtNavTwist::default(),
        true,
        Some(([0.0, 0.0, 0.45], 0.0)),
        None,
        false,
    );
    let direct_decision = scene.evaluate_safety(&direct_eval, &geofence, false, 1.0);
    assert!(
        direct_decision.slowed != 0 && direct_decision.cmd.vx < op.vx,
        "evaluate_safety must brake forward command approaching front cliff, got {:?}",
        direct_decision
    );
    let near_eval = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        op,
        LtNavTwist::default(),
        true,
        Some(([0.25, 0.0, 0.45], 0.0)),
        None,
        false,
    );
    let near_decision = scene.evaluate_safety(&near_eval, &geofence, false, 1.0);
    assert!(
        near_decision.cmd.vx <= 0.02 && near_decision.stopped != 0,
        "evaluate_safety must stop raw forward command near front cliff lip, got {:?}",
        near_decision
    );

    let open_out = planner.assist(
        op,
        [0.0, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        true,
        1.0,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    if let Some(ref path) = open_out.local_path {
        let max_x = path.iter().map(|p| p[0]).fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_x < 0.35,
            "open-cliff teleop detour must stay safely behind cliff edge, max_x={:.3}",
            max_x
        );
    }

    // Case B: side walls at y = +-0.45 close off lateral detour near cliff lip -> full stop.
    let mut boxed_scene = ObstacleScene3D::new(&cfg);
    let mut boxed_pts = pts;
    for ix in -24..=12 {
        for iz in 0..=16 {
            let x = ix as f32 * 0.05;
            let z = iz as f32 * 0.05;
            boxed_pts.push([x, 0.45, z]);
            boxed_pts.push([x, -0.45, z]);
        }
    }
    boxed_scene.ingest_cloud([0.25, 0.0, 0.45], &make_cloud(&boxed_pts, 1.0), 1.0, 1.0);
    let mut boxed_planner = TeleopAvoidPlanner::default();
    let boxed_out = boxed_planner.assist(
        op,
        [0.25, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        true,
        1.0,
        &cfg,
        &mut boxed_scene,
        &geofence,
        None,
    );
    let boxed_eval = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        boxed_out.cmd,
        LtNavTwist::default(),
        true,
        Some(([0.25, 0.0, 0.45], 0.0)),
        None,
        boxed_out.margin_escaping,
    );
    let boxed_decision = boxed_scene.evaluate_safety(&boxed_eval, &geofence, false, 1.0);
    assert!(
        boxed_decision.cmd.vx <= 0.02 && boxed_decision.cmd.vy.abs() <= 0.02,
        "dead-end front cliff must brake to zero through assist + evaluate_safety, got assist={:?} final={:?}",
        boxed_out,
        boxed_decision.cmd
    );
}

// Codex witness: when center #0 and lateral #0 are unreachable (enclosed) while center #1 is
// reachable, consecutive retries rotate center slots instead of starving center #1.
#[test]
fn retry_rotates_deferred_center_carrot() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(4.0);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);

    // Wall off x = 2.25 completely across y in [-2.8, 2.8] so center #0 (3.0, 0) and
    // lateral #0 (3.0, 0.6) are endpoint-clear but unreachable, while center #1 (1.4, 0) is open.
    let mut pts = Vec::new();
    for iy in -28..=28 {
        for iz in 2..=8 {
            pts.push([2.25, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let carrots = vec![
        ([3.0, 0.0, 0.0], true),
        ([1.4, 0.0, 0.0], true),
        ([3.0, 0.6, 0.0], false),
    ];
    let mut planner = TeleopAvoidPlanner::default();
    // Retry 0 tries center #0 (blocked) and lateral #0 (blocked), incrementing detour_retry_count.
    let ok0 = planner.refresh_carrot_reference(
        &mut scene,
        [0.0, 0.0, 0.0],
        0.0,
        0.0,
        &carrots,
        false,
        &geofence,
        1.0,
    );
    assert!(!ok0, "attempt 0 tests unreachable center #0 and lateral #0");
    // Retry 1 must rotate to center #1 (1.4, 0.0) and succeed instead of repeating center #0.
    let ok1 = planner.refresh_carrot_reference(
        &mut scene,
        [0.0, 0.0, 0.0],
        0.0,
        0.0,
        &carrots,
        false,
        &geofence,
        1.4,
    );
    assert!(ok1, "attempt 1 must rotate to reachable center #1 instead of starving it");
    assert!(planner.active_target_is_center);
}

// Discrete 16 cm stairs stay passthrough on approach and mid-climb while a solid box on step 3 blocks or detours.
#[test]
fn discrete_16cm_stair_passthrough_and_box_blocked() {
    use crate::navd::build_final_eval_input;
    use lingtu_zenoh_bus::generated::enums;

    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.426;
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    for ix in -30..=16 {
        let x = ix as f32 * 0.05;
        for iy in -36..=36 {
            pts.push([x, iy as f32 * 0.05, 0.0]);
        }
    }
    // 8 steps: 16 cm rise, 28 cm tread starting at x = 0.80 m (with vertical risers).
    for s in 0..8 {
        let x0 = 0.80_f32 + (s as f32) * 0.28;
        let x1 = x0 + 0.28;
        let z_top = ((s + 1) as f32) * 0.16;
        let z_bot = (s as f32) * 0.16;
        for iy in -36..=36 {
            let y = iy as f32 * 0.05;
            for ix in 0..=6 {
                let x = x0 + (ix as f32) * (0.28 / 6.0);
                pts.push([x, y, z_top]);
            }
            for iz in 0..=4 {
                let z = z_bot + (iz as f32) * 0.04;
                pts.push([x0, y, z]);
            }
        }
        let _ = x1;
    }

    let mut scene = ObstacleScene3D::new(&cfg);
    scene.ingest_cloud([0.55, 0.0, 0.426], &make_cloud(&pts, 1.0), 1.0, 1.0);
    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };

    // Case A: flat approach right before step 1 (pose_pitch = 0.0).
    let out_flat = planner.assist_pitched(
        op, [0.55, 0.0, 0.426], 0.0, 0.0, op, true, 1.05, &cfg, &mut scene, &geofence, None,
    );
    let eval_flat = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        out_flat.cmd,
        op,
        true,
        Some(([0.55, 0.0, 0.426], 0.0)),
        None,
        out_flat.margin_escaping,
    );
    let dec_flat = scene.evaluate_safety_pitched(&eval_flat, &geofence, false, 1.05, 0.0, 0.426);
    assert!(
        !out_flat.active && dec_flat.stopped == 0 && dec_flat.cmd.vx > 0.40,
        "flat stair approach must pass cleanly: assist={out_flat:?} dec={dec_flat:?}"
    );

    // Case B: mid-climb crouched at x = 1.22 (step 2) with pitch = 0.45 rad.
    scene.ingest_cloud([1.22, 0.0, 0.687], &make_cloud(&pts, 1.2), 1.2, 1.2);
    let out_mid = planner.assist_pitched(
        op, [1.22, 0.0, 0.687], 0.0, 0.45, op, true, 1.25, &cfg, &mut scene, &geofence, None,
    );
    let eval_mid = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        out_mid.cmd,
        op,
        true,
        Some(([1.22, 0.0, 0.687], 0.0)),
        None,
        out_mid.margin_escaping,
    );
    let dec_mid = scene.evaluate_safety_pitched(&eval_mid, &geofence, false, 1.25, 0.45, 0.426);
    assert!(
        dec_mid.stopped == 0 && dec_mid.cmd.vx > 0.40,
        "mid-stair climb must proceed cleanly: assist={out_mid:?} dec={dec_mid:?}"
    );

    // Case C: solid 0.50 m box on step 3 (x in [1.30, 1.70], y in [-0.30, 0.30], z in [0.48, 0.98]).
    let mut box_pts = pts;
    for ix in 26..=34 {
        for iy in -6..=6 {
            for iz in 10..=20 {
                box_pts.push([ix as f32 * 0.05, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
    }
    let mut box_scene = ObstacleScene3D::new(&cfg);
    box_scene.ingest_cloud([0.85, 0.0, 0.58], &make_cloud(&box_pts, 1.0), 1.0, 1.0);
    let mut box_planner = TeleopAvoidPlanner::default();
    let out_box = box_planner.assist_pitched(
        op, [0.85, 0.0, 0.58], 0.0, 0.30, op, true, 1.05, &cfg, &mut box_scene, &geofence, None,
    );
    let eval_box = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        out_box.cmd,
        op,
        true,
        Some(([0.85, 0.0, 0.58], 0.0)),
        None,
        out_box.margin_escaping,
    );
    let dec_box = box_scene.evaluate_safety_pitched(&eval_box, &geofence, false, 1.05, 0.30, 0.426);
    assert!(
        out_box.active || dec_box.stopped != 0 || dec_box.cmd.vx < 0.35,
        "solid box on stair tread must trigger detour or braking: assist={out_box:?} dec={dec_box:?}"
    );
}

// Switching from forward stick to lateral strafe mid-detour must release the old forward corridor.
#[test]
fn strafe_mid_detour_releases_old_anchor() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    // Small pillar ahead at (1.1, 0.0) forces a forward detour and locks anchor_yaw = 0.
    let cloud = make_cloud(&pillar_points(1.1, 0.0, 0.14), 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);
    let out_fwd = planner.assist(
        LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 },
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
    assert!(out_fwd.active);

    // Move laterally off-corridor where forward rejoin would pull back toward y=0, then command pure left strafe.
    let out_strafe = planner.assist(
        LtNavTwist { vx: 0.0, vy: 0.4, wz: 0.0 },
        [0.6, 0.85, 0.0],
        0.0,
        LtNavTwist { vx: 0.3, vy: 0.0, wz: 0.0 },
        true,
        1.1,
        &cfg,
        &mut scene,
        &geofence,
        None,
    );
    assert!(
        !out_strafe.active && out_strafe.cmd.vy > 0.30 && out_strafe.cmd.vx.abs() < 0.05 && out_strafe.cmd.wz.abs() < 0.05,
        "strafe must not be hijacked by old forward corridor: {out_strafe:?}"
    );
}

// On a wide 16 cm staircase, pitched carrot sampling finds clear lateral targets around a center box
// and pitched margin escape finds a stair-aligned escape step.
#[test]
fn wide_stair_detour_and_margin_escape_pitched() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.426;
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    for ix in -10..=16 {
        let x = ix as f32 * 0.05;
        for iy in -44..=44 {
            pts.push([x, iy as f32 * 0.05, 0.0]);
        }
    }
    for s in 0..8 {
        let x0 = 0.80_f32 + (s as f32) * 0.28;
        let z_top = ((s + 1) as f32) * 0.16;
        let z_bot = (s as f32) * 0.16;
        for iy in -44..=44 {
            let y = iy as f32 * 0.05;
            for ix in 0..=6 {
                pts.push([x0 + (ix as f32) * (0.28 / 6.0), y, z_top]);
            }
            for iz in 0..=4 {
                pts.push([x0, y, z_bot + (iz as f32) * 0.04]);
            }
        }
    }
    // Box blocking center lane on steps 3-4 while leaving lateral stair lanes clear.
    for ix in 30..=38 {
        for iy in -6..=6 {
            for iz in 10..=22 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
    }
    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [1.05, 0.0, 0.62];
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let carrots = super::collect_virtual_carrots(
        &mut scene, pos, 0.0, 0.45, pos, 0.0, 1.0, &geofence, 1.05, 0.426,
    );
    assert!(
        carrots.iter().any(|(c, is_center)| !is_center && c[1].abs() >= 0.50 && c[2] > pos[2]),
        "wide pitched stair detour must emit elevated lateral stair carrots: {carrots:?}"
    );

    let escape = scene.with_predicted_grid_view(pos, 0.0, &geofence, true, 1.05, |view| {
        let g = view?;
        super::select_margin_escape(
            &g,
            pos,
            0.0,
            0.45,
            0.0,
            1.0,
            None,
            LtNavTwist::default(),
            false,
            0.25,
            0.05,
            1.0,
            1.0,
            0.35,
            2.5,
            0.426,
        )
    });
    assert!(escape.is_some(), "pitched stair margin escape must stay feasible");
}

// Blocked narrow stair corridor latches dead_end_stop cleanly without reversing ping-pong,
// and releases when stick is released or turned.
#[test]
fn dead_end_stair_latches_stop_without_rocking() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.426;
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    for ix in -10..=44 {
        let x = ix as f32 * 0.05;
        let z_floor = if x < 0.80 {
            0.0
        } else {
            (((x - 0.80) / 0.28).floor() + 1.0) * 0.16
        };
        for iy in -12..=12 {
            pts.push([x, iy as f32 * 0.05, z_floor]);
        }
        // Solid narrow corridor walls at y = +-0.64 m
        for &y_wall in &[-0.64_f32, 0.64_f32] {
            for iz in 0..=14 {
                pts.push([x, y_wall, z_floor + iz as f32 * 0.06]);
            }
        }
    }
    // Full-width obstacle barrier at x in [1.58, 1.98]
    for ix in 32..=39 {
        for iy in -12..=12 {
            for iz in 8..=22 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
    }
    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [1.05, 0.0, 0.62];
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    // Moving robot must not falsely latch dead_end_stop on a single tick.
    let moving = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    let out_mov = planner.assist_pitched(
        op, pos, 0.0, 0.40, moving, true, 0.95, &cfg, &mut scene, &geofence, None,
    );
    assert_ne!(out_mov.reason, "dead_end_stop", "moving robot must not latch dead_end_stop on single tick");

    let out1 = planner.assist_pitched(
        op, pos, 0.0, 0.40, LtNavTwist::default(), true, 1.00, &cfg, &mut scene, &geofence, None,
    );
    assert!(out1.cmd.vx >= 0.0, "dead-end must never reverse back down stairs: {out1:?}");

    let _out_mid = planner.assist_pitched(
        op, pos, 0.0, 0.40, LtNavTwist::default(), true, 1.10, &cfg, &mut scene, &geofence, None,
    );

    // Sustained stationary dwell (>= DEAD_END_CONFIRM_S) latches zero command without reversing.
    let out2 = planner.assist_pitched(
        op, pos, 0.0, 0.40, LtNavTwist::default(), true, 1.25, &cfg, &mut scene, &geofence, None,
    );
    assert_eq!(out2.reason, "dead_end_stop");
    assert_eq!(out2.cmd.vx, 0.0);

    // Releasing stick resets dead_end latch.
    let out_idle = planner.assist_pitched(
        LtNavTwist::default(), pos, 0.0, 0.40, LtNavTwist::default(), true, 1.30, &cfg, &mut scene, &geofence, None,
    );
    assert!(!out_idle.active && !planner.dead_end_latched);
}

// Transient misses while cruising must not latch dead_end_stop until near-stationary dwell elapses.
#[test]
fn moving_miss_never_latches_dead_end() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.426;
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    for ix in -10..=44 {
        let x = ix as f32 * 0.05;
        let z_floor = if x < 0.80 {
            0.0
        } else {
            (((x - 0.80) / 0.28).floor() + 1.0) * 0.16
        };
        for iy in -12..=12 {
            pts.push([x, iy as f32 * 0.05, z_floor]);
        }
        for &y_wall in &[-0.64_f32, 0.64_f32] {
            for iz in 0..=14 {
                pts.push([x, y_wall, z_floor + iz as f32 * 0.06]);
            }
        }
    }
    for ix in 32..=39 {
        for iy in -12..=12 {
            for iz in 8..=22 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
    }
    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [1.05, 0.0, 0.62];
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    let moving = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    let m1 = planner.assist_pitched(
        op, pos, 0.0, 0.40, moving, true, 1.00, &cfg, &mut scene, &geofence, None,
    );
    let m2 = planner.assist_pitched(
        op, pos, 0.0, 0.40, moving, true, 1.30, &cfg, &mut scene, &geofence, None,
    );
    assert!(!planner.dead_end_latched && m1.reason != "dead_end_stop" && m2.reason != "dead_end_stop");

    let _s1 = planner.assist_pitched(
        op, pos, 0.0, 0.40, LtNavTwist::default(), true, 1.40, &cfg, &mut scene, &geofence, None,
    );
    let s2 = planner.assist_pitched(
        op, pos, 0.0, 0.40, LtNavTwist::default(), true, 1.65, &cfg, &mut scene, &geofence, None,
    );
    assert!(planner.dead_end_latched && s2.reason == "dead_end_stop");
}

// Flat approach to a wide staircase with a centered obstacle infers flanking stair pitch and detours laterally.
#[test]
fn wide_stair_center_box_emits_flanking_stair_detour() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.426;
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    for ix in -16..=68 {
        let x = ix as f32 * 0.05;
        let z_floor = if x < 0.80 {
            0.0
        } else {
            (((x - 0.80) / 0.28).floor() + 1.0) * 0.16
        };
        for iy in -40..=40 {
            pts.push([x, iy as f32 * 0.05, z_floor]);
        }
    }
    // Box blocking center lane on steps 3-4 while wide stair flanks remain open.
    for ix in 26..=34 {
        for iy in -6..=6 {
            for iz in 9..=20 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
    }
    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [0.35, 0.0, 0.426];
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    let out = planner.assist_pitched(
        op, pos, 0.0, 0.0, op, true, 1.0, &cfg, &mut scene, &geofence, None,
    );
    assert!(out.active && out.reason != "dead_end_stop", "must emit active detour, got {out:?}");
    let lp = out.local_path.expect("flanking stair detour must emit local path");
    // M1 ESDF ignores clean stairs so MPPI emits a smooth uphill flanking rollout directly on tick 1.
    assert!(
        lp.last().is_some_and(|p| p[1].abs() >= 0.20 && p[2] > pos[2]),
        "flanking detour path must step laterally and ascend stairs: {lp:?}"
    );
}

// Single-tick clear flicker must not bounce out of detour before REJOIN_DWELL_S settles.
#[test]
fn detour_to_realign_requires_clear_dwell() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    scene.ingest_cloud([0.0, 0.0, 0.35], &make_cloud(&pillar_points(0.85, 0.0, 0.20), 1.0), 1.0, 1.0);

    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    let out0 = planner.assist(op, [0.0, 0.0, 0.0], 0.0, LtNavTwist::default(), true, 1.0, &cfg, &mut scene, &geofence, None);
    assert!(out0.active && (out0.reason == "teleop_3d_detour" || out0.reason == "teleop_3d_steer"));

    // Simulate stepping past obstacle laterally: 0.05s clear is below dwell, 0.35s clear enters realign.
    let clear_pos = [1.2, -0.75, 0.0];
    let out_short = planner.assist(op, clear_pos, 0.0, LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.0 }, true, 1.05, &cfg, &mut scene, &geofence, None);
    assert_ne!(out_short.reason, "teleop_3d_realign", "must not flicker to realign after 0.05s");
    let out_settled = planner.assist(op, clear_pos, 0.0, LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.0 }, true, 1.40, &cfg, &mut scene, &geofence, None);
    assert_eq!(out_settled.reason, "teleop_3d_realign", "must enter realign after continuous dwell");
}

// Held-forward stick in dead-end auto-releases once clear dwell matures without releasing stick.
#[test]
fn dead_end_latch_auto_releases_while_stick_held_after_clear() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut planner = TeleopAvoidPlanner::default();
    let pos = [0.0, 0.0, 0.437];
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };

    // Pocket enclosing front and both flanks so all detour probes are blocked.
    let mut pts = Vec::new();
    for ix in -10..=20 {
        for iy in -24..=24 {
            pts.push([ix as f32 * 0.10, iy as f32 * 0.10, 0.0]);
        }
    }
    for iy in -12..=12 {
        for iz in 2..=8 {
            pts.push([0.85, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    for ix in 0..=8 {
        for side in [-0.65_f32, 0.65] {
            for iz in 2..=8 {
                pts.push([ix as f32 * 0.10, side, iz as f32 * 0.10]);
            }
        }
    }
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let _ = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 1.00, &cfg, &mut scene, &geofence, None);
    let latched = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 1.30, &cfg, &mut scene, &geofence, None);
    assert_eq!(latched.reason, "dead_end_stop");
    assert!(planner.dead_end_latched);

    // Clear obstacles while keeping forward stick continuously held.
    let mut flat_pts = Vec::new();
    for ix in -10..=30 {
        for iy in -20..=20 {
            flat_pts.push([ix as f32 * 0.10, iy as f32 * 0.10, 0.0]);
        }
    }
    scene.clear();
    scene.ingest_cloud(pos, &make_cloud(&flat_pts, 2.0), 2.0, 2.0);
    let still_held = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 2.00, &cfg, &mut scene, &geofence, None);
    assert_eq!(still_held.reason, "dead_end_stop");
    let released = planner.assist(op, pos, 0.0, LtNavTwist::default(), true, 2.50, &cfg, &mut scene, &geofence, None);
    assert!(!planner.dead_end_latched, "dead_end latch must auto-release once clear dwell matures");
    assert_ne!(released.reason, "dead_end_stop");
    let mut final_cmd = released.cmd;
    for step in 1..=4 {
        let t = 2.50 + 0.10 * (step as f64);
        final_cmd = planner
            .assist(op, pos, 0.0, final_cmd, true, t, &cfg, &mut scene, &geofence, None)
            .cmd;
    }
    assert!(final_cmd.vx > 0.20, "robot must ramp back to forward motion, got {final_cmd:?}");
}

// High-rate restarts after reset_command_shaper clear the min_motion deadband and stop cleanly at rest.
#[test]
fn shaper_restarts_above_min_motion_100hz() {
    use lingtu_nav_core::control::evaluate_command_safety;

    let cfg = NavdConfig::default();
    let safety = cfg.base_safety_config(true, None);
    let mut planner = TeleopAvoidPlanner::default();
    let target = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };

    // Establish prior timestamp and clear velocity as after a hard_stop reset.
    let _ = planner.shape_assist_cmd(target, 1.00, 2.5, 3.0, safety.min_motion_speed_mps);
    planner.reset_command_shaper();

    let first = planner.shape_assist_cmd(target, 1.01, 2.5, 3.0, safety.min_motion_speed_mps);
    assert!(
        linear_speed(first) >= safety.min_motion_speed_mps,
        "100 Hz restart must jump above min_motion deadband, got {first:?}"
    );
    let dec = evaluate_command_safety(&safety, first);
    assert_eq!(dec.stopped, 0, "first restart command must pass command safety: {dec:?}");

    let second = planner.shape_assist_cmd(target, 1.02, 2.5, 3.0, safety.min_motion_speed_mps);
    assert!(second.vx > first.vx, "second 100 Hz tick must continue smooth ramp: {first:?} -> {second:?}");

    let snapped = planner.shape_assist_cmd(
        LtNavTwist::default(),
        1.035,
        2.5,
        3.0,
        safety.min_motion_speed_mps,
    );
    assert_eq!(linear_speed(snapped), 0.0, "deceleration below min_motion must snap to zero: {snapped:?}");
}

// Wide-stair detour preserves anchor past unobserved landing crest, then rejoins centerline on landing.
#[test]
fn wide_stair_realigns_after_detour() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.43;
    cfg.lower_body_half_length_m = 0.52;
    cfg.lower_body_half_width_m = 0.30;
    cfg.wheelbase_half_length_m = 0.40;
    cfg.track_half_width_m = 0.22;
    cfg.max_step_height_m = 0.25;
    cfg.max_climb_pitch_rad = 0.75;
    cfg.smoother_x_decel_mps2 = Some(2.5);
    cfg.smoother_y_decel_mps2 = Some(2.5);
    cfg.smoother_yaw_decel_rad_s2 = Some(3.0);
    let geofence = GeofenceStore::new(None);

    let mut pts = Vec::new();
    for ix in -30..=16 {
        let x = ix as f32 * 0.05;
        for iy in -44..=44 {
            pts.push([x, iy as f32 * 0.05, 0.0]);
        }
    }
    for s in 0..8 {
        let x0 = 0.80_f32 + (s as f32) * 0.28;
        let z_top = ((s + 1) as f32) * 0.16;
        let z_bot = (s as f32) * 0.16;
        for iy in -44..=44 {
            let y = iy as f32 * 0.05;
            for ix in 0..=6 {
                pts.push([x0 + (ix as f32) * (0.28 / 6.0), y, z_top]);
            }
            for iz in 0..=4 {
                pts.push([x0, y, z_bot + (iz as f32) * 0.04]);
            }
        }
    }
    for ix in 26..=34 {
        for iy in -6..=6 {
            for iz in 10..=20 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
    }

    let mut scene = ObstacleScene3D::new(&cfg);
    let app_pos = [0.20, 0.0, 0.43];
    scene.ingest_cloud(app_pos, &make_cloud(&pts, 1.0), 1.0, 1.0);
    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    let out0 = planner.assist_pitched(
        op, app_pos, 0.0, 0.0, op, true, 1.00, &cfg, &mut scene, &geofence, None,
    );
    assert!(out0.active && planner.anchor_pos.is_some() && planner.anchor_yaw.is_some());

    // Steeply angled mid-stair detour must stay with MPPI instead of hijacking into realign.
    let stair_pos = [2.25, 0.90, 1.25];
    let out_oblique = planner.assist_pitched(
        op, stair_pos, 0.50, 0.40, op, true, 1.05, &cfg, &mut scene, &geofence, None,
    );
    assert_ne!(
        out_oblique.reason, "teleop_3d_realign",
        "steep oblique stair climb must not hijack into realign"
    );
    let _ = planner.assist_pitched(
        op, stair_pos, 0.50, 0.40, op, true, 1.45, &cfg, &mut scene, &geofence, None,
    );
    assert!(
        planner.anchor_pos.is_some() && planner.anchor_yaw.is_some(),
        "anchor must remain intact while angled on stairs"
    );

    // Once straightened on upper stairs with unobserved landing ahead, keep anchor and hold heading.
    let _ = planner.assist_pitched(
        op, stair_pos, 0.0, 0.40, op, true, 1.50, &cfg, &mut scene, &geofence, None,
    );
    let out_hold = planner.assist_pitched(
        op, stair_pos, 0.0, 0.40, op, true, 1.90, &cfg, &mut scene, &geofence, None,
    );
    assert!(
        planner.anchor_pos.is_some() && planner.anchor_yaw.is_some(),
        "anchor must not be wiped while off-corridor on stairs"
    );
    assert_eq!(out_hold.reason, "teleop_3d_realign");

    // Once the upper landing is observed, Stanley rejoin pulls back to centerline and exits cleanly.
    let mut landing_pts = pts;
    for ix in 61..=145 {
        let x = ix as f32 * 0.05;
        for iy in -44..=44 {
            landing_pts.push([x, iy as f32 * 0.05, 1.28]);
        }
    }
    scene.ingest_cloud([3.30, 0.90, 1.71], &make_cloud(&landing_pts, 2.0), 2.0, 2.0);

    let mut pos = [3.30_f64, 0.90, 1.71];
    let mut yaw = 0.0_f64;
    let mut measured = op;
    let mut saw_realign = false;
    let mut saw_inward_turn = false;
    let mut last_active = true;
    for step in 0..110 {
        let t = 2.05 + (step as f64) * 0.1;
        let out = planner.assist_pitched(
            op, pos, yaw, 0.0, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        if out.reason == "teleop_3d_realign" {
            saw_realign = true;
            if out.cmd.wz < -0.15 {
                saw_inward_turn = true;
            }
        }
        last_active = out.active;
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.1;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.1;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.1);
        measured = out.cmd;
        if pos[0] > 4.2 && !out.active {
            break;
        }
    }
    assert!(saw_realign && saw_inward_turn, "expected inward teleop_3d_realign on landing");
    assert!(pos[1].abs() <= 0.22, "expected centerline rejoin, pos={pos:?}");
    assert!(yaw.abs() <= 0.10, "expected aligned exit heading, yaw={yaw:.3}");
    assert!(!last_active, "expected passthrough exit after landing rejoin, pos={pos:?}");
}

// Clear stair crest passthrough emits a 3D preview that levels on unobserved landing ground.
#[test]
fn stair_crest_preview_levels_on_unobserved_landing() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.437;
    cfg.lower_body_half_length_m = 0.52;
    cfg.lower_body_half_width_m = 0.30;
    cfg.wheelbase_half_length_m = 0.40;
    cfg.track_half_width_m = 0.22;
    cfg.max_step_height_m = 0.25;
    cfg.max_climb_pitch_rad = 0.75;
    cfg.smoother_x_decel_mps2 = Some(2.5);
    cfg.smoother_y_decel_mps2 = Some(2.5);
    cfg.smoother_yaw_decel_rad_s2 = Some(3.0);
    let geofence = GeofenceStore::new(None);

    let mut pts = Vec::new();
    for ix in -30..=16 {
        let x = ix as f32 * 0.05;
        for iy in -44..=44 {
            pts.push([x, iy as f32 * 0.05, 0.0]);
        }
    }
    for s in 0..8 {
        let x0 = 0.80_f32 + (s as f32) * 0.32;
        let z_top = ((s + 1) as f32) * 0.24;
        let z_bot = (s as f32) * 0.24;
        for iy in -44..=44 {
            let y = iy as f32 * 0.05;
            for ix in 0..=6 {
                pts.push([x0 + (ix as f32) * (0.32 / 6.0), y, z_top]);
            }
            for iz in 0..=5 {
                pts.push([x0, y, z_bot + (iz as f32) * 0.04]);
            }
        }
    }

    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [2.95, 0.0, 1.68 + 0.437];
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);
    let mut planner = TeleopAvoidPlanner::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    let out = planner.assist_pitched(
        op, pos, 0.0, 0.60, op, true, 1.05, &cfg, &mut scene, &geofence, None,
    );
    assert!(!out.active, "clear stair crest should pass through");
    let preview = out
        .local_path
        .expect("clear stair crest passthrough should emit local_path preview");
    assert!(preview.len() >= 4, "preview too short: {preview:?}");
    let last = *preview.last().unwrap();
    assert!(last[0] > 3.5, "preview must extend past crest onto landing: {last:?}");
    let max_z_allowed = 1.92 + 0.437 + 0.15;
    for p in &preview {
        assert!(
            p[2] <= max_z_allowed,
            "preview climbed into sky above unobserved landing: p={p:?}, limit={max_z_allowed:.3}"
        );
    }
}

fn go2_stair_cfg() -> NavdConfig {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.collision_cylinder_radius_m = 0.25;
    cfg.collision_cylinder_offset_m = 0.19;
    cfg.collision_clearance_below_m = 0.10;
    cfg.collision_clearance_above_m = 0.24;
    cfg.octo_options.support_height_m = 0.35;
    cfg
}

fn gate_stair_cmd(
    scene: &mut ObstacleScene3D,
    cfg: &NavdConfig,
    geofence: &GeofenceStore,
    pos: [f64; 3],
    yaw: f64,
    pitch: f64,
    cmd: LtNavTwist,
    measured: LtNavTwist,
    margin_escaping: bool,
    t: f64,
    support_h: f64,
) -> lingtu_nav_core::control::LtNavCmdSafetyDecision {
    use crate::navd::build_final_eval_input;
    use lingtu_nav_core::control::evaluate_final_safety_with_grid_pitched;
    use lingtu_zenoh_bus::generated::enums;

    let eval_in = build_final_eval_input(
        cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        cmd,
        measured,
        true,
        Some((pos, yaw)),
        None,
        margin_escaping,
    );
    scene.with_predicted_grid_view(pos, yaw, geofence, margin_escaping, t, |view| {
        evaluate_final_safety_with_grid_pitched(&eval_in, view.as_ref(), pitch, support_h)
    })
}

// Reverse-in-margin authorizes escape, dominant strafe/stick shift release anchor_yaw,
// gentle stick scales lookahead, and effective_support_height_m preserves low-chassis robots.
#[test]
fn teleop_reverse_anchor_and_gentle() {
    let mut cfg = NavdConfig::default();
    cfg.octo_options.support_height_m = 0.178;
    cfg.collision_clearance_below_m = 0.14;
    assert!((cfg.effective_support_height_m() - 0.178).abs() < 1e-9);
    cfg.octo_options.support_height_m = 0.0;
    assert!((cfg.effective_support_height_m() - 0.32).abs() < 1e-9);

    let mut cfg_go2 = go2_stair_cfg();
    cfg_go2.octo_options.support_height_m = 0.35;
    let support_h = cfg_go2.effective_support_height_m();
    let mut scene = ObstacleScene3D::new(&cfg_go2);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    // Floor + wall touching front cylinder margin at x in [0.40, 0.60] (cyl_off+cyl_rad=0.44).
    let mut pts = Vec::new();
    for ix in -24..=16 {
        for iy in -16..=16 {
            pts.push([ix as f32 * 0.05, iy as f32 * 0.05, 0.0]);
        }
    }
    for ix in 8..=12 {
        for iy in -12..=12 {
            for iz in 1..=16 {
                pts.push([ix as f32 * 0.05, iy as f32 * 0.05, iz as f32 * 0.05]);
            }
        }
    }
    let pos = [0.0, 0.0, support_h];
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    // 1. Reverse-in-margin returns margin_escaping=true so final safety allows backing out.
    let rev = LtNavTwist { vx: -0.30, vy: 0.0, wz: 0.0 };
    let rev_out = planner.assist_pitched(
        rev, pos, 0.0, 0.0, LtNavTwist::default(), true, 1.0, &cfg_go2, &mut scene, &geofence, None,
    );
    assert!(rev_out.margin_escaping, "reverse inside margin must set margin_escaping");
    let gated = gate_stair_cmd(
        &mut scene, &cfg_go2, &geofence, pos, 0.0, 0.0, rev_out.cmd, LtNavTwist::default(),
        rev_out.margin_escaping, 1.0, support_h,
    );
    assert_eq!(gated.stopped, 0, "reverse-in-margin must back out cleanly: {gated:?}");
    assert!(gated.cmd.vx < -0.10);

    // 2. Dominant strafe bypasses forward corridor lock; gentle forward stick scales lookahead.
    let mut scene2 = ObstacleScene3D::new(&cfg_go2);
    let pts2 = pillar_points(1.25, 0.0, 0.15);
    scene2.ingest_cloud(pos, &make_cloud(&pts2, 1.0), 1.0, 1.0);
    let mut p2 = TeleopAvoidPlanner::default();
    let gentle = LtNavTwist { vx: 0.20, vy: 0.0, wz: 0.0 };
    let g_out = p2.assist_pitched(
        gentle, pos, 0.0, 0.0, LtNavTwist::default(), true, 1.0, &cfg_go2, &mut scene2, &geofence, None,
    );
    assert!(!g_out.active, "gentle 0.20 m/s stick must not detour 0.85 m early");

    // Lock anchor on fast stick, then shift stick > 0.35 rad and verify anchor resets.
    let fast = LtNavTwist { vx: 0.70, vy: 0.0, wz: 0.0 };
    let _ = p2.assist_pitched(
        fast, pos, 0.0, 0.0, LtNavTwist::default(), true, 1.1, &cfg_go2, &mut scene2, &geofence, None,
    );
    assert!(p2.is_active());
    let strafe = LtNavTwist { vx: 0.05, vy: 0.35, wz: 0.0 };
    let s_out = p2.assist_pitched(
        strafe, pos, 0.0, 0.0, LtNavTwist::default(), true, 1.2, &cfg_go2, &mut scene2, &geofence, None,
    );
    assert!(!s_out.active && !p2.is_active(), "dominant strafe must bypass corridor anchor");
}

// Centered 0.8m x 0.9m box in 3.6m corridor with 3D surface layers must detour past x=6.0 cleanly.
#[test]
fn corridor_detour_box_surface_layers() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.39;
    cfg.teleop_max_speed_mps = 1.0;
    cfg.teleop_max_yaw_rate = 1.0;

    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    // Flat floor y in [-1.8, 1.8], x in [0.0, 11.0]
    for ix in 0..=110 {
        let x = ix as f32 * 0.10;
        for iy in -18..=18 {
            pts.push([x, iy as f32 * 0.10, 0.0]);
        }
        // Corridor walls at y = +-1.80
        for iz in 1..=12 {
            let z = iz as f32 * 0.10;
            pts.push([x, -1.80, z]);
            pts.push([x, 1.80, z]);
        }
    }
    // Centered box at x in [4.20, 5.00], y in [-0.45, 0.45], z in [0.0, 1.30]
    for ix in 42..=50 {
        for iy in -5..=5 {
            let y = (iy as f32 * 0.09).clamp(-0.45, 0.45);
            for iz in 1..=13 {
                pts.push([ix as f32 * 0.10, y, iz as f32 * 0.10]);
            }
        }
    }

    let mut pos = [1.5_f64, 0.0, 0.465];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    for step in 0..240 {
        let t = 1.0 + step as f64 * 0.05;
        if step % 2 == 0 {
            scene.ingest_cloud(pos, &make_cloud(&pts, t), t, t);
        }
        let out = planner.assist_pitched(
            op, pos, yaw, 0.0, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.05;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.05;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.05);
        measured = out.cmd;
        if pos[0] > 7.5 {
            break;
        }
    }
    assert!(pos[0] > 6.5, "corridor_detour_box must detour past box, stopped at pos={pos:?} yaw={yaw:.2}");
}

// Dead-end latch must not release merely because body yaw angles past a still-blocking obstacle.
#[test]
fn dead_end_latch_holds_when_angled_at_blocked_corridor() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.octo_options.support_height_m = 0.39;
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut planner = TeleopAvoidPlanner::default();
    let pos = [0.0, 0.0, 0.437];
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };

    // Floor + blocking slab straight ahead (+X), open space to the right (-0.80 rad).
    let mut pts = Vec::new();
    for ix in -10..=25 {
        for iy in -25..=25 {
            pts.push([ix as f32 * 0.10, iy as f32 * 0.10, 0.0]);
        }
    }
    for ix in 7..=12 {
        for iy in -4..=4 {
            for iz in 2..=10 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);
    // Establish locked anchor_yaw = 0.0 and dead_end_latched = true.
    planner.anchor_yaw = Some(0.0);
    planner.anchor_cmd_angle = Some(0.0);
    planner.anchor_pos = Some(pos);
    planner.dead_end_latched = true;

    // Angled away (-0.85 rad): straight_blocked is false, but anchor_yaw=0.0 is still blocked.
    let angled = -0.85;
    let out1 = planner.assist_pitched(
        op, pos, angled, 0.0, LtNavTwist::default(), true, 1.0, &cfg, &mut scene, &geofence, None,
    );
    let out2 = planner.assist_pitched(
        op, pos, angled, 0.0, LtNavTwist::default(), true, 1.6, &cfg, &mut scene, &geofence, None,
    );
    assert_eq!(out1.reason, "dead_end_stop");
    assert_eq!(out2.reason, "dead_end_stop");
    assert!(planner.dead_end_latched, "latch must stay held while locked corridor remains blocked");
}

// A latched dead-end whose anchor ray stays blocked must still unlock into a verified detour
// when the obstacle map changes and opens a wide passable flank (P1-05).
#[test]
fn dead_end_latch_releases_when_flank_opens() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.octo_options.support_height_m = 0.39;
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut planner = TeleopAvoidPlanner::default();
    let pos = [0.0, 0.0, 0.437];
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };

    // 1. Sealed wall across y in [-2.0, +2.0] at x = 1.0 -> latch dead_end_stop.
    let mut floor = Vec::new();
    for ix in -8..=36 {
        for iy in -24..=24 {
            floor.push([ix as f32 * 0.10, iy as f32 * 0.10, 0.0]);
        }
    }
    let mut sealed = floor.clone();
    for iy in -20..=20 {
        for iz in 2..=12 {
            sealed.push([1.0, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    scene.ingest_cloud(pos, &make_cloud(&sealed, 1.0), 1.0, 1.0);
    planner.anchor_yaw = Some(0.0);
    planner.anchor_cmd_angle = Some(0.0);
    planner.anchor_pos = Some(pos);
    planner.dead_end_latched = true;
    planner.dead_end_latch_map_gen = scene.map_generation();
    planner.dead_end_probe_s = 1.0;

    // Static unchanged wall stays silently latched.
    let hold = planner.assist_pitched(
        op, pos, 0.0, 0.0, LtNavTwist::default(), true, 1.6, &cfg, &mut scene, &geofence, None,
    );
    assert_eq!(hold.reason, "dead_end_stop");
    assert!(planner.dead_end_latched);

    // 2. Flanking door opens (only a compact center pillar remains at y in [-0.2, 0.2],
    //    so anchor_yaw=0.0 is STILL blocked, while wide flanks open cleanly).
    let mut opened = floor;
    for iy in -2..=2 {
        for iz in 2..=12 {
            opened.push([1.15, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    scene.clear();
    // Ingest two scans after clear so map_generation advances past the latched generation
    // (matching live LiDAR updates when a flanking barrier moves away).
    scene.ingest_cloud(pos, &make_cloud(&opened, 1.8), 1.8, 1.8);
    scene.ingest_cloud(pos, &make_cloud(&opened, 2.0), 2.0, 2.0);
    let released = planner.assist_pitched(
        op, pos, 0.0, 0.0, LtNavTwist::default(), true, 2.0, &cfg, &mut scene, &geofence, None,
    );
    assert_eq!(
        released.reason, "teleop_3d_detour",
        "newly opened flank must release dead-end latch into verified detour, got {released:?}"
    );
    assert!(!planner.dead_end_latched);
}

// Stress closed-loop detour -> realign -> passthrough continuity and rapid stick reversals:
// verify zero NaNs, bounded per-tick yaw-rate step (no rejoin snap), and clean obstacle clearance.
#[test]
fn teleop_avoid_stress_continuity_and_reversals() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.25;
    cfg.collision_cylinder_offset_m = 0.16;
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut planner = TeleopAvoidPlanner::default();

    // Narrow corridor (y in [-1.5, +1.5]) with an offset box forcing a smooth detour + rejoin.
    let mut pts = Vec::new();
    for ix in -5..=55 {
        let x = ix as f32 * 0.10;
        for iz in 2..=8 {
            let z = iz as f32 * 0.10;
            pts.push([x, 1.50, z]);
            pts.push([x, -1.50, z]);
        }
    }
    for ix in 16..=22 {
        for iy in -3..=3 {
            for iz in 2..=8 {
                pts.push([ix as f32 * 0.10, iy as f32 * 0.10, iz as f32 * 0.10]);
            }
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.40], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut pos = [0.0, 0.0, 0.40];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.65, vy: 0.0, wz: 0.0 };
    let dt = 0.04;
    let mut prev_wz = 0.0_f64;
    let mut max_dwz = 0.0_f64;
    let mut saw_detour = false;
    let mut saw_realign = false;
    let mut rapid_sign_flips = 0usize;
    for step in 0..220 {
        let t = 1.0 + step as f64 * dt;
        let out = planner.assist_pitched(
            op, pos, yaw, 0.0, vel, true, t, &cfg, &mut scene, &geofence, None,
        );
        assert!(
            out.cmd.vx.is_finite() && out.cmd.vy.is_finite() && out.cmd.wz.is_finite(),
            "non-finite command at step {step}: {out:?}"
        );
        if out.reason == "teleop_3d_detour" {
            saw_detour = true;
        }
        if out.reason == "teleop_3d_realign" {
            saw_realign = true;
        }
        if step > 0 {
            let dwz = (out.cmd.wz - prev_wz).abs();
            max_dwz = max_dwz.max(dwz);
            if prev_wz.abs() > 0.35 && out.cmd.wz.abs() > 0.35 && prev_wz * out.cmd.wz < 0.0 {
                rapid_sign_flips += 1;
            }
        }
        prev_wz = out.cmd.wz;
        let (sy, cy) = yaw.sin_cos();
        pos[0] += (cy * out.cmd.vx - sy * out.cmd.vy) * dt;
        pos[1] += (sy * out.cmd.vx + cy * out.cmd.vy) * dt;
        yaw = normalize_angle(yaw + out.cmd.wz * dt);
        vel = out.cmd;
        if pos[0] > 3.6 {
            break;
        }
    }
    assert!(saw_detour, "expected teleop_3d_detour around box");
    assert!(pos[0] > 3.0, "expected robot to clear box, ended at x={:.2}", pos[0]);
    assert_eq!(
        rapid_sign_flips, 0,
        "detour->realign must have zero instantaneous large wz sign flips (saw_realign={saw_realign}, max_dwz={max_dwz:.3})"
    );
    assert!(
        max_dwz <= 0.35,
        "per-tick wz step must remain bounded during handoff, got max_dwz={max_dwz:.3}"
    );

    // Sudden joystick reversal mid-motion must reset stale anchor without panicking.
    let rev = planner.assist_pitched(
        LtNavTwist { vx: -0.45, vy: 0.0, wz: 0.0 },
        pos, yaw, 0.0, vel, true, 12.0, &cfg, &mut scene, &geofence, None,
    );
    assert!(rev.cmd.vx.is_finite() && rev.cmd.vy.is_finite() && rev.cmd.wz.is_finite());
}

// Stress back-to-back angled baffle -> realign -> opposite-side baffle chicane under steady
// forward stick: verify zero false dead-end latches, zero rapid wz sign flips, and full traversal.
#[test]
fn teleop_angled_chicane_stress() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.25;
    cfg.collision_cylinder_offset_m = 0.16;
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    for ix in -5..=80 {
        let x = ix as f32 * 0.10;
        for iz in 2..=8 {
            let z = iz as f32 * 0.10;
            pts.push([x, 1.65, z]);
            pts.push([x, -1.65, z]);
        }
    }
    // Baffle 1: 30 deg angled wall obstructing center/left (pass right).
    for i in 0..=14 {
        let frac = i as f32 / 14.0;
        let bx = 1.80 + 0.85 * frac;
        let by = -0.30 + 1.05 * frac;
        for iz in 2..=8 {
            pts.push([bx, by, iz as f32 * 0.10]);
        }
    }
    // Baffle 2: opposite-side baffle obstructing center/right (pass left).
    for i in 0..=12 {
        let frac = i as f32 / 12.0;
        let bx = 4.30 + 0.60 * frac;
        let by = -1.10 + 1.35 * frac;
        for iz in 2..=8 {
            pts.push([bx, by, iz as f32 * 0.10]);
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.40], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut pos = [0.0, 0.0, 0.40];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.65, vy: 0.0, wz: 0.0 };
    let dt = 0.04;
    let mut prev_wz = 0.0_f64;
    let mut max_dwz = 0.0_f64;
    let mut rapid_sign_flips = 0usize;
    let mut dead_end_hits = 0usize;
    for step in 0..420 {
        let t = 1.0 + step as f64 * dt;
        if step % 15 == 0 {
            scene.ingest_cloud(pos, &make_cloud(&pts, t), t, t);
        }
        let out = planner.assist_pitched(
            op, pos, yaw, 0.0, vel, true, t, &cfg, &mut scene, &geofence, None,
        );
        assert!(out.cmd.vx.is_finite() && out.cmd.vy.is_finite() && out.cmd.wz.is_finite());
        if out.reason == "dead_end_stop" {
            dead_end_hits += 1;
        }
        if step > 0 {
            max_dwz = max_dwz.max((out.cmd.wz - prev_wz).abs());
            if prev_wz.abs() > 0.35 && out.cmd.wz.abs() > 0.35 && prev_wz * out.cmd.wz < 0.0 {
                rapid_sign_flips += 1;
            }
        }
        prev_wz = out.cmd.wz;
        let (sy, cy) = yaw.sin_cos();
        pos[0] += (cy * out.cmd.vx - sy * out.cmd.vy) * dt;
        pos[1] += (sy * out.cmd.vx + cy * out.cmd.vy) * dt;
        yaw = normalize_angle(yaw + out.cmd.wz * dt);
        vel = out.cmd;
        assert!(pos[1].abs() < 1.65 - 0.18, "wall contact at y={:.3}, x={:.2}", pos[1], pos[0]);
        if pos[0] > 6.2 {
            break;
        }
    }
    assert!(pos[0] > 6.0, "angled chicane must traverse past both baffles, ended at x={:.2}", pos[0]);
    assert_eq!(dead_end_hits, 0, "passable angled chicane must never false-latch dead_end_stop");
    assert_eq!(rapid_sign_flips, 0, "chicane must have zero rapid wz flips (max_dwz={max_dwz:.3})");
    assert!(max_dwz <= 0.35, "chicane per-tick dwz must stay bounded, got {max_dwz:.3}");
}

// Wide 1.7 m desk in 4.2 m corridor (1.25 m clear side gaps) with 3D surface layers must
// detour cleanly past x = 6.5 instead of false-latching dead_end_stop.
#[test]
fn wide_desk_passable_surface_layers() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.39;
    cfg.teleop_max_speed_mps = 1.0;
    cfg.teleop_max_yaw_rate = 1.0;

    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut pts = Vec::new();
    for ix in 0..=110 {
        let x = ix as f32 * 0.10;
        for iy in -21..=21 {
            pts.push([x, iy as f32 * 0.10, 0.0]);
        }
        for iz in 1..=12 {
            let z = iz as f32 * 0.10;
            pts.push([x, -2.10, z]);
            pts.push([x, 2.10, z]);
        }
    }
    for ix in 42..=50 {
        for iy in -9..=9 {
            let y = (iy as f32 * 0.10).clamp(-0.85, 0.85);
            for iz in 1..=13 {
                pts.push([ix as f32 * 0.10, y, iz as f32 * 0.10]);
            }
        }
    }

    let mut pos = [1.5_f64, 0.0, 0.465];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut dead_end_hits = 0usize;
    for step in 0..320 {
        let t = 1.0 + step as f64 * 0.05;
        if step % 2 == 0 {
            scene.ingest_cloud(pos, &make_cloud(&pts, t), t, t);
        }
        let out = planner.assist_pitched(
            op, pos, yaw, 0.0, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        if out.reason == "dead_end_stop" {
            dead_end_hits += 1;
        }
        let (s, c) = yaw.sin_cos();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.05;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.05;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.05);
        measured = out.cmd;
        if pos[0] > 7.5 {
            break;
        }
    }
    assert!(
        pos[0] > 6.5,
        "wide_desk_passable must detour cleanly past desk, stopped at pos={pos:?} yaw={yaw:.2} dead_end={dead_end_hits}"
    );
    assert_eq!(dead_end_hits, 0, "passable wide desk must never false-latch dead_end_stop");
}

// Same 1.7 m desk in 4.2 m corridor with realistic 2D raycast occlusion (no points behind desk
// until the robot clears the desk corner) matching MuJoCo teleop_wide_desk_passable.
#[test]
fn wide_desk_occluded_surface_layers() {
    let mut cfg = NavdConfig::default();
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.collision_clearance_below_m = 0.05;
    cfg.collision_clearance_above_m = 0.35;
    cfg.octo_options.support_height_m = 0.39;
    cfg.teleop_max_speed_mps = 1.0;
    cfg.teleop_max_yaw_rate = 1.0;
    cfg.tick_hz = 100.0;
    cfg.teleop_cmd_max_age_s = 0.50;

    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TeleopAvoidPlanner::default();

    let mut all_pts = Vec::new();
    for ix in 0..=110 {
        let x = ix as f32 * 0.10;
        for iy in -21..=21 {
            all_pts.push([x, iy as f32 * 0.10, 0.0]);
        }
        for iz in 1..=12 {
            let z = iz as f32 * 0.10;
            all_pts.push([x, -2.10, z]);
            all_pts.push([x, 2.10, z]);
        }
    }
    for ix in 42..=50 {
        for iy in -9..=9 {
            let y = (iy as f32 * 0.10).clamp(-0.85, 0.85);
            for iz in 1..=13 {
                all_pts.push([ix as f32 * 0.10, y, iz as f32 * 0.10]);
            }
        }
    }

    // Ray-box occlusion test against the desk [4.25, 4.95] x [-0.85, 0.85].
    let visible_cloud = |origin: [f64; 3], t: f64| {
        let (ox, oy) = (origin[0], origin[1]);
        let vis: Vec<[f32; 3]> = all_pts
            .iter()
            .copied()
            .filter(|p| {
                let (px, py) = (p[0] as f64, p[1] as f64);
                let (dx, dy) = (px - ox, py - oy);
                if dx.hypot(dy) > 8.0 {
                    return false;
                }
                // Slab intersection with desk interior [4.28, 4.92] x [-0.82, 0.82].
                let (mut tmin, mut tmax) = (0.0_f64, 0.98_f64);
                for &(o, d, lo, hi) in &[(ox, dx, 4.28, 4.92), (oy, dy, -0.82, 0.82)] {
                    if d.abs() < 1e-9 {
                        if o < lo || o > hi {
                            return true;
                        }
                    } else {
                        let t1 = (lo - o) / d;
                        let t2 = (hi - o) / d;
                        tmin = tmin.max(t1.min(t2));
                        tmax = tmax.min(t1.max(t2));
                        if tmin > tmax {
                            return true;
                        }
                    }
                }
                tmin > tmax
            })
            .collect();
        make_cloud(&vis, t)
    };

    let mut pos = [1.5_f64, 0.0, 0.465];
    let mut yaw = 0.0_f64;
    let mut measured = LtNavTwist::default();
    let op = LtNavTwist { vx: 0.50, vy: 0.0, wz: 0.0 };
    scene.ingest_cloud(pos, &visible_cloud(pos, 1.0), 1.0, 1.0);

    let mut dead_end_hits = 0usize;
    let mut align_ticks = 0usize;
    for step in 0..1600 {
        let t = 1.0 + step as f64 * 0.01;
        if step % 10 == 0 {
            scene.ingest_cloud(pos, &visible_cloud(pos, t), t, t);
        }
        let out = planner.assist_pitched(
            op, pos, yaw, 0.0, measured, true, t, &cfg, &mut scene, &geofence, None,
        );
        if planner.mppi.aligning_heading() {
            align_ticks += 1;
        }
        if out.reason == "dead_end_stop" {
            dead_end_hits += 1;
        }
        let (s, c) = yaw.sin_cos();
        pos[0] += (c * out.cmd.vx - s * out.cmd.vy) * 0.01;
        pos[1] += (s * out.cmd.vx + c * out.cmd.vy) * 0.01;
        yaw = normalize_angle(yaw + out.cmd.wz * 0.01);
        measured = out.cmd;
        if pos[0] > 7.5 {
            break;
        }
    }
    assert!(
        pos[0] > 6.5,
        "occluded wide_desk_passable must detour cleanly past desk, stopped at pos={pos:?} yaw={yaw:.2} dead_end={dead_end_hits}"
    );
    assert_eq!(dead_end_hits, 0, "occluded passable wide desk must never false-latch dead_end_stop");
    assert_eq!(
        align_ticks, 0,
        "lateral bypass around wide desk must not falsely latch heading-alignment mode"
    );
}
