use super::*;

#[test]
fn op_authority_estop_and_epoch() {
    let mut auth = OperatorAuthority::default();
    let claim1 = msg::OperatorMotionControl {
        source_id: "pad".into(),
        source_epoch: 1,
        source_sequence: 1,
        request_id: "r1".into(),
        action: enums::OperatorMotionAction::CLAIM,
        lease_ttl_ms: 2000,
        ..Default::default()
    };
    // Reject CLAIM during ESTOP.
    let ack = auth.handle_control(
        &claim1,
        10.0,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        true,
        0,
    );
    assert!(!ack.accepted);
    assert_eq!(ack.reason, "estop_active");
    assert!(!auth.has_authority);

    // Claim succeeds once ESTOP is cleared.
    let ack = auth.handle_control(
        &claim1,
        10.0,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        0,
    );
    assert!(ack.accepted);
    let sample = msg::OperatorMotionSample {
        source_id: "pad".into(),
        source_epoch: 1,
        source_sequence: 5,
        deadman: true,
        velocity: msg::Twist {
            linear: msg::Vector3 { x: 0.4, y: 0.0, z: 0.0 },
            angular: msg::Vector3::default(),
        },
        freshness_budget_ms: 500,
        ..Default::default()
    };
    // Ignored while ESTOP active.
    auth.handle_sample(&sample, 10.1, 0.35, true);
    assert!(!auth.has_sample);

    // Accepted when not estopped.
    auth.handle_sample(&sample, 10.1, 0.35, false);
    assert!(auth.has_sample);
    assert_eq!(auth.last_sample_seq, 5);
    assert!((auth.sample_twist.vx - 0.4).abs() < 1e-6);

    // New source_epoch resets stale sample state and allows seq 1.
    let claim2 = msg::OperatorMotionControl {
        source_epoch: 2,
        source_sequence: 1,
        request_id: "r2".into(),
        ..claim1
    };
    let ack2 = auth.handle_control(
        &claim2,
        10.2,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        1,
    );
    assert!(ack2.accepted);
    assert!(!auth.has_sample);
    assert_eq!(auth.last_sample_seq, 0);
    assert_eq!(auth.sample_twist.vx, 0.0);

    let sample_new_epoch = msg::OperatorMotionSample {
        source_epoch: 2,
        source_sequence: 1,
        ..sample
    };
    auth.handle_sample(&sample_new_epoch, 10.3, 0.35, false);
    assert!(auth.has_sample);
    assert_eq!(auth.last_sample_seq, 1);
}


#[test]
fn loc_gate_tf_and_health() {
    let mut gate = LocalizationGate::default();
    // Missing map->odom TF blocks autonomy.
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            true,
            true,
            false,
            false,
            true,
            true,
            None,
            5.0,
            2.0,
        ),
        (false, "tf_missing", true)
    );
    // Stale TF blocks autonomy.
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            true,
            true,
            true,
            false,
            true,
            true,
            None,
            5.0,
            2.0,
        ),
        (false, "tf_stale", true)
    );
    // Health publisher active but no sample yet.
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            true,
            true,
            true,
            true,
            true,
            true,
            None,
            5.0,
            2.0,
        ),
        (false, "localization_health_missing", true)
    );
    // MAPPING allowed mapless, blocked with static map.
    assert!(!gate.on_health_json(
        r#"{"state":"MAPPING","reason":"ok","source_epoch":1,"map_frame_jump_sequence":0}"#,
        5.0
    ));
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            false,
            true,
            true,
            true,
            true,
            true,
            None,
            5.5,
            2.0,
        ),
        (true, "ready", true)
    );
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            true,
            true,
            true,
            true,
            true,
            true,
            None,
            5.5,
            2.0,
        ),
        (false, "localization_not_tracking", true)
    );
    // First map_frame_jump_sequence increment (0 -> 1) is detected.
    assert!(gate.on_health_json(
        r#"{"state":"TRACKING","reason":"ok","source_epoch":1,"map_frame_jump_sequence":1}"#,
        6.0
    ));
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            true,
            true,
            true,
            true,
            true,
            true,
            None,
            6.2,
            2.0,
        ),
        (true, "ready", true)
    );
    // LOST blocks autonomy; TELEOP still passes.
    assert!(!gate.on_health_json(
        r#"{"state":"LOST","reason":"low_inliers","source_epoch":1,"map_frame_jump_sequence":1}"#,
        6.5
    ));
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            true,
            true,
            true,
            true,
            true,
            true,
            true,
            None,
            6.6,
            2.0,
        ),
        (false, "localization_unhealthy", true)
    );
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::TELEOP,
            true,
            true,
            true,
            false,
            false,
            false,
            true,
            None,
            6.6,
            2.0,
        ),
        (true, "ready", false)
    );
    // AUTONOMY with check_obstacle=false must still block stale odometry.
    assert_eq!(
        gate.evaluate(
            enums::NavigationControlMode::AUTONOMY,
            false,
            false,
            false,
            false,
            false,
            false,
            false,
            Some(false),
            6.6,
            2.0,
        ),
        (false, "waiting_for_odometry", false)
    );
    // Mode switch clears sample without flagging next health message as a jump.
    gate.on_mode_switch();
    assert!(!gate.on_health_json(
        r#"{"state":"TRACKING","reason":"ok","source_epoch":2,"map_frame_jump_sequence":0}"#,
        7.0
    ));
}

// Physical Yunzhuo RC unconditionally preempts Web teleop and blocks Web from stealing it back.
#[test]
fn physical_rc_preempts_web_and_blocks_web_steal() {
    let mut auth = OperatorAuthority::default();
    let web_claim = msg::OperatorMotionControl {
        header: now_header("map"),
        source_id: "web:101".to_owned(),
        source_epoch: 10,
        source_sequence: 1,
        request_id: "req-web-1".to_owned(),
        action: enums::OperatorMotionAction::CLAIM,
        lease_ttl_ms: 1500,
        reason: String::new(),
    };
    let ack1 = auth.handle_control(
        &web_claim,
        10.0,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        1,
    );
    assert!(ack1.accepted);
    assert_eq!(auth.active_source_id, "web:101");

    // Physical RC preempts active Web session immediately.
    let rc_claim = msg::OperatorMotionControl {
        source_id: "yunzhuo:rc".to_owned(),
        source_epoch: 20,
        source_sequence: 1,
        request_id: "req-rc-1".to_owned(),
        ..web_claim.clone()
    };
    let ack2 = auth.handle_control(
        &rc_claim,
        10.2,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        2,
    );
    assert!(ack2.accepted);
    assert_eq!(ack2.reason, "preempted_by_higher_priority");
    assert_eq!(auth.active_source_id, "yunzhuo:rc");

    // Web cannot steal back while physical RC lease is active.
    let web_retry = msg::OperatorMotionControl {
        source_epoch: 30,
        source_sequence: 2,
        request_id: "req-web-2".to_owned(),
        ..web_claim
    };
    let ack3 = auth.handle_control(
        &web_retry,
        10.4,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        3,
    );
    assert!(!ack3.accepted);
    assert_eq!(ack3.reason, "authority_held_by:yunzhuo:rc");
    assert_eq!(auth.active_source_id, "yunzhuo:rc");

    // Even an explicit software takeover must never preempt physical RC.
    let web_takeover = msg::OperatorMotionControl {
        source_epoch: 31,
        source_sequence: 3,
        request_id: "web:101:takeover:3".to_owned(),
        reason: "takeover".to_owned(),
        ..web_retry
    };
    let ack4 = auth.handle_control(
        &web_takeover,
        10.5,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        4,
    );
    assert!(!ack4.accepted);
    assert_eq!(ack4.reason, "authority_held_by:yunzhuo:rc");
    assert_eq!(auth.active_source_id, "yunzhuo:rc");
}

fn make_test_depth_frame(w: u32, h: u32, dist_m: f64, stamp_s: f64) -> crate::depth_supplement::DepthFrame {
    let raw = (dist_m * 1000.0).round() as u16;
    let mut data = Vec::with_capacity((w * h * 2) as usize);
    for _ in 0..(w * h) {
        data.extend_from_slice(&raw.to_le_bytes());
    }
    crate::depth_supplement::DepthFrame {
        stamp_s,
        width: w,
        height: h,
        step: (w * 2) as usize,
        encoding: "16UC1".to_owned(),
        data,
        source: "unit_test",
        inline_intrinsics: None,
    }
}

fn make_test_cloud(pts: &[[f32; 3]], stamp_s: f64) -> msg::PointCloud2 {
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    let sec = stamp_s.floor() as i32;
    let nanosec = ((stamp_s - sec as f64) * 1e9).round() as u32;
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec, nanosec },
            frame_id: "map".into(),
        },
        height: 1,
        width: pts.len() as u32,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: (pts.len() * 12) as u32,
        data,
        is_dense: true,
    }
}

// Depth frames and their TTL expiry must never mutate or erase LiDAR log-odds occupancy.
#[test]
fn depth_never_erases_lidar() {
    use std::f64::consts::FRAC_PI_2;
    use crate::depth_supplement::DepthIntrinsics;
    use crate::navd::scene::ObstacleScene3D;

    let mut cfg = NavdConfig::default();
    cfg.depth_supplement.enabled = true;
    cfg.depth_supplement.camera_to_body = [0.42, 0.0, 0.11, -FRAC_PI_2, 0.0, -FRAC_PI_2];
    cfg.depth_supplement.extrinsic_set = true;
    cfg.depth_supplement.confirm_frames = 2;
    cfg.depth_supplement.ttl_s = 0.40;
    cfg.depth_supplement.max_hz = 20.0;
    cfg.depth_supplement.pixel_stride = 2;

    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let pos = [0.0, 0.0, 0.45];
    let map_body = RigidTransform {
        tx: pos[0],
        ty: pos[1],
        tz: pos[2],
        qx: 0.0,
        qy: 0.0,
        qz: 0.0,
        qw: 1.0,
        stamp_s: 0.0,
    };

    let mut pts = Vec::new();
    for iy in -8..=8 {
        for iz in 4..=14 {
            pts.push([0.62, iy as f32 * 0.05, iz as f32 * 0.05]);
        }
    }
    scene.ingest_cloud([0.0, 0.0, 0.55], &make_test_cloud(&pts, 10.0), 10.0, 10.0);
    let lidar_cells = scene.occupied_cells();
    assert!(lidar_cells > 0);

    let intr = DepthIntrinsics {
        width: 48,
        height: 36,
        fx: 40.0,
        fy: 40.0,
        cx: 24.0,
        cy: 18.0,
        depth_scale: 0.001,
    };
    let depth_frame1 = make_test_depth_frame(48, 36, 0.35, 10.1);
    let depth_frame2 = make_test_depth_frame(48, 36, 0.35, 10.2);
    let _ = scene.ingest_depth_frame(&depth_frame1, &intr, &map_body, 10.1);
    let _ = scene.ingest_depth_frame(&depth_frame2, &intr, &map_body, 10.2);
    assert!(scene.depth_stats().confirmed_voxels > 0);
    assert_eq!(scene.occupied_cells(), lidar_cells);

    assert!(scene.prune_depth(10.8));
    assert_eq!(scene.depth_stats().confirmed_voxels, 0);
    assert_eq!(scene.occupied_cells(), lidar_cells);

    let eval = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        LtNavTwist { vx: 0.7, vy: 0.0, wz: 0.0 },
        LtNavTwist { vx: 0.7, vy: 0.0, wz: 0.0 },
        true,
        Some((pos, 0.0)),
        None,
        false,
    );
    let dec = scene.evaluate_safety(&eval, &geofence, true, 10.8);
    assert_eq!(dec.stopped, 1, "LiDAR wall must still block: {dec:?}");
    assert_eq!(dec.cmd.vx, 0.0);
}

// All-NaN or self-filtered clouds must never refresh cloud_fresh or bump cloud_count.
#[test]
fn all_nan_cloud_does_not_refresh_freshness() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut nan_data = Vec::with_capacity(24);
    for _ in 0..6 {
        nan_data.extend_from_slice(&f32::NAN.to_le_bytes());
    }
    let nan_cloud = msg::PointCloud2 {
        header: msg::Header {
            frame_id: "map".into(),
            ..Default::default()
        },
        height: 1,
        width: 2,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: 24,
        data: nan_data,
        is_dense: false,
    };
    scene.ingest_cloud_transformed([0.0, 0.0, 0.5], &nan_cloud, None, None, 100.0, 10.0);
    assert_eq!(scene.cloud_count, 0);
    assert!(scene.last_cloud_mono_s.is_none());

    // Valid cloud updates freshness; a subsequent all-NaN cloud must not extend last_cloud_mono_s.
    let mut ok_data = Vec::with_capacity(12);
    for v in [1.5_f32, 0.0_f32, 0.4_f32] {
        ok_data.extend_from_slice(&v.to_le_bytes());
    }
    let ok_cloud = msg::PointCloud2 {
        width: 1,
        row_step: 12,
        data: ok_data,
        ..nan_cloud.clone()
    };
    scene.ingest_cloud_transformed([0.0, 0.0, 0.5], &ok_cloud, None, None, 101.0, 11.0);
    assert_eq!(scene.cloud_count, 1);
    assert_eq!(scene.last_cloud_mono_s, Some(11.0));
    scene.ingest_cloud_transformed([0.0, 0.0, 0.5], &nan_cloud, None, None, 110.0, 20.0);
    assert_eq!(scene.cloud_count, 1);
    assert_eq!(scene.last_cloud_mono_s, Some(11.0));
}

// Classified 3D surface scenes skip redundant 3D inflation packing and expose
// sub-voxel hit_bounds via zero-copy ScanGridView without cloning ScanGrid.
#[test]
fn scene_lazy_inflation_and_zerocopy_hit_bounds() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut data = Vec::new();
    for ix in -20..=20 {
        for iy in -20..=20 {
            let x = ix as f32 * 0.10;
            let y = iy as f32 * 0.10;
            for v in [x, y, 0.0_f32] {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
    // Add an obstacle column at x = 1.2 m, y = 0.0 m.
    for iz in 2..=8 {
        for v in [1.2_f32, 0.0_f32, iz as f32 * 0.10] {
            data.extend_from_slice(&v.to_le_bytes());
        }
    }
    let n_pts = (data.len() / 12) as u32;
    let cloud = msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec: 10, nanosec: 0 },
            frame_id: "map".into(),
        },
        height: 1,
        width: n_pts,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: n_pts * 12,
        data,
        is_dense: true,
    };
    scene.ingest_cloud_transformed([0.0, 0.0, 0.35], &cloud, None, None, 10.0, 10.0);

    scene.with_predicted_grid_view([0.0, 0.0, 0.35], 0.0, &geofence, true, 10.0, |view| {
        let gv = view.expect("predicted grid view");
        assert!(gv.has_surface_layers(), "expected active 3D surface layers");
        assert!(
            gv.bits.inflated.is_empty(),
            "3D surface-layer path must skip redundant 3D inflation packing"
        );
        assert!(
            gv.hit_bounds().is_some(),
            "zero-copy ScanGridView must expose hit_bounds without cloning ScanGrid"
        );
        assert!(gv.grid.hit_bounds().is_none(), "base ScanGrid must stay uncloned");
        assert!(gv.pose_clear([0.0, 0.0, 0.35], 0.0), "start floor must be clear");
        assert!(!gv.pose_clear([1.2, 0.0, 0.35], 0.0), "obstacle pose must be blocked");
    });

    // Floating wall-only cloud (zero floor, zero subground void): lazy fallback still blocks safely.
    let mut wall_scene = ObstacleScene3D::new(&cfg);
    let mut wall_data = Vec::new();
    for iy in -5..=5 {
        for iz in 2..=10 {
            for v in [1.0_f32, iy as f32 * 0.10, iz as f32 * 0.10] {
                wall_data.extend_from_slice(&v.to_le_bytes());
            }
        }
    }
    let wn = (wall_data.len() / 12) as u32;
    let wall_cloud = msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec: 11, nanosec: 0 },
            frame_id: "map".into(),
        },
        height: 1,
        width: wn,
        fields: cloud.fields.clone(),
        is_bigendian: false,
        point_step: 12,
        row_step: wn * 12,
        data: wall_data,
        is_dense: true,
    };
    wall_scene.ingest_cloud_transformed([0.0, 0.0, 0.35], &wall_cloud, None, None, 11.0, 11.0);
    wall_scene.with_predicted_grid_view([0.0, 0.0, 0.35], 0.0, &geofence, true, 11.0, |view| {
        let gv = view.expect("wall-only grid view");
        assert!(gv.pose_clear([0.0, 0.0, 0.35], 0.0), "free start pose must stay clear");
        assert!(!gv.pose_clear([1.0, 0.0, 0.35], 0.0), "wall pose must be blocked");
    });
}

// Robot at top landing (ground z = 3.0 m) overlooking descending stairs: an oncoming pedestrian
// walking up from lower treads (z = 1.6..2.9 m, below robot ground_z) must still be tracked.
#[test]
fn descending_stair_oncoming_pedestrian_tracked() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let body_tf = RigidTransform {
        tx: 0.0,
        ty: 0.0,
        tz: 3.0 + cfg.support_height_m(),
        qx: 0.0,
        qy: 0.0,
        qz: 0.0,
        qw: 1.0,
        stamp_s: 0.0,
    };
    let origin = [0.0, 0.0, body_tf.tz + 0.10];

    // Establish descending stair treads from x = 0.6..3.2 m dropping from z = 2.8 down to z = 1.4 m
    // so the air above the treads is confirmed free before the pedestrian walks up.
    let make_stairs = || {
        let mut pts = Vec::new();
        for ix in 0..=26 {
            let x = 0.6 + ix as f32 * 0.10;
            let z = 2.85 - (x - 0.6) * 0.55;
            for iy in -6..=6 {
                pts.push([x, iy as f32 * 0.10, z]);
            }
        }
        pts
    };
    for k in 0..5 {
        let t = 0.2 * (k as f64 + 1.0);
        let cloud = make_test_cloud(&make_stairs(), t);
        scene.ingest_cloud_transformed(origin, &cloud, Some(&body_tf), None, t, t);
    }

    // Pedestrian ascends along x = 2.9 -> 2.15 m (below robot ground_z = 3.0 m!).
    for (k, &px) in [2.90_f32, 2.75, 2.60, 2.45, 2.30, 2.15].iter().enumerate() {
        let t = 1.2 + k as f64 * 0.2;
        let mut pts = make_stairs();
        let tread_z = 2.85 - (px - 0.6) * 0.55;
        for dx in -2..=2 {
            for dy in -2..=2 {
                for iz in 2..=12 {
                    pts.push([
                        px + dx as f32 * 0.05,
                        dy as f32 * 0.05,
                        tread_z + iz as f32 * 0.08,
                    ]);
                }
            }
        }
        let cloud = make_test_cloud(&pts, t);
        scene.ingest_cloud_transformed(origin, &cloud, Some(&body_tf), None, t, t);
    }
    assert!(
        scene.dynamic_cluster_count() >= 1 && scene.predicted_volume_count() >= 1,
        "oncoming pedestrian ascending below robot on descending stairs must be tracked & predicted (clusters={}, preds={})",
        scene.dynamic_cluster_count(),
        scene.predicted_volume_count()
    );
}

