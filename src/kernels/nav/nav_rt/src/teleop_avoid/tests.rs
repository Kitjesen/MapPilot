use super::*;
use lingtu_zenoh_bus::generated::messages as msg;

#[derive(Default)]
struct TestTeleopPlanner {
    inner: TeleopAvoidPlanner,
    mppi: Mppi3dController,
    esdf: LocalEsdf3d,
}

impl std::ops::Deref for TestTeleopPlanner {
    type Target = TeleopAvoidPlanner;
    fn deref(&self) -> &Self::Target {
        &self.inner
    }
}

impl std::ops::DerefMut for TestTeleopPlanner {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.inner
    }
}

impl TestTeleopPlanner {
    #[allow(clippy::too_many_arguments)]
    fn assist<S: NavScene>(
        &mut self,
        op_cmd: LtNavTwist,
        pos: [f64; 3],
        yaw: f64,
        measured: LtNavTwist,
        measured_valid: bool,
        mono_s: f64,
        cfg: &NavdConfig,
        scene: &mut S,
        geofence: &GeofenceStore,
        task_speed_limit: Option<f64>,
    ) -> TeleopAvoidOutcome {
        self.inner.assist(
            op_cmd, pos, yaw, measured, measured_valid, mono_s, cfg, scene, geofence,
            task_speed_limit, &mut self.mppi, &mut self.esdf,
        )
    }
}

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
    let mut planner = TestTeleopPlanner::default();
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
    let mut planner = TestTeleopPlanner::default();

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
    let mut planner = TestTeleopPlanner::default();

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

// Front cliff must brake direct forward commands in evaluate_safety and full dead-end teleop_avoid.
#[test]
fn cliff_stops_through_evaluate_safety() {
    use crate::navd::build_final_eval_input;
    use lingtu_zenoh_bus::generated::enums;

    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = TestTeleopPlanner::default();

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
    let mut boxed_planner = TestTeleopPlanner::default();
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

