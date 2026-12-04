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
fn stop_evidence_fresh_and_seq() {
    let mut ev = StopEvidence::default();
    assert!(!ev.driver_zero_output);
    let (st, reason, ok) = ev.evaluate(true, true, 1.0, 1.0);
    assert_eq!((st, reason, ok), ("PENDING", "driver_control_missing", false));

    // Moving with driver sequence 10.
    ev.on_cmd_published(false);
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: false,
            ready: true,
            connected: true,
            motors_enabled: true,
            accepted_sequence: 10,
            ..Default::default()
        },
        1.1,
    );
    assert_eq!(
        ev.evaluate(false, true, 1.2, 1.0),
        ("NOT_REQUESTED", "nonzero_output_published", false)
    );

    // Stop requested and zero published; driver still reports nonzero output.
    ev.on_stop_requested();
    ev.on_cmd_published(true);
    assert_eq!(
        ev.evaluate(true, true, 1.3, 1.0),
        ("PENDING", "driver_nonzero_output", false)
    );
    // Old sequence 10 with zero_output=true cannot confirm stop after nonzero seq 10.
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            accepted_sequence: 10,
            ..Default::default()
        },
        1.35,
    );
    assert_eq!(
        ev.evaluate(true, true, 1.4, 1.0),
        ("PENDING", "awaiting_driver_sequence_advance", false)
    );

    // Fresh post-zero sample with advanced sequence confirms stop.
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            accepted_sequence: 11,
            ..Default::default()
        },
        1.45,
    );
    assert_eq!(
        ev.evaluate(true, true, 1.5, 1.0),
        ("CONFIRMED", "stop_confirmed", true)
    );

    // New stop request requires a new post-zero driver sample even if already zero.
    ev.on_stop_requested();
    ev.on_cmd_published(true);
    assert_eq!(
        ev.evaluate(true, true, 1.55, 1.0),
        ("PENDING", "awaiting_driver_zero_confirmation", false)
    );
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            accepted_sequence: 12,
            ..Default::default()
        },
        1.6,
    );
    assert_eq!(
        ev.evaluate(true, true, 1.65, 1.0),
        ("CONFIRMED", "stop_confirmed", true)
    );

    // Stale driver telemetry revokes confirmation.
    assert_eq!(
        ev.evaluate(true, true, 3.0, 1.0),
        ("UNCONFIRMED", "driver_control_stale", false)
    );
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
    // Mode switch clears sample without flagging next health message as a jump.
    gate.on_mode_switch();
    assert!(!gate.on_health_json(
        r#"{"state":"TRACKING","reason":"ok","source_epoch":2,"map_frame_jump_sequence":0}"#,
        7.0
    ));
}

#[test]
fn tf_jump_threshold_sub10m() {
    let a = RigidTransform {
        tx: 0.0,
        ty: 0.0,
        tz: 0.0,
        qx: 0.0,
        qy: 0.0,
        qz: 0.0,
        qw: 1.0,
        stamp_s: 0.0,
    };
    let small = RigidTransform { tx: 0.05, ..a };
    let jump_t = RigidTransform { tx: 0.5, ..a };
    let half = 0.25_f64 * 0.5;
    let jump_r = RigidTransform {
        qz: half.sin(),
        qw: half.cos(),
        ..a
    };
    assert!(!is_tf_jump(&a, &small));
    assert!(is_tf_jump(&a, &jump_t));
    assert!(is_tf_jump(&a, &jump_r));
}

#[test]
fn req_cache_ttl_and_cap() {
    let mut cache = RequestIdCache::new(2, 5.0);
    cache.insert("r1".into(), (1, true), 1.0);
    cache.insert("r2".into(), (2, false), 2.0);
    cache.insert("r3".into(), (3, true), 3.0);
    assert!(cache.get("r1", 3.1).is_none());
    assert_eq!(cache.get("r2", 3.1), Some(&(2, false)));
    assert!(cache.get("r2", 8.0).is_none());
    assert_eq!(cache.get("r3", 7.5), Some(&(3, true)));
}

#[test]
fn boottime_and_host_boot_id() {
    let id = read_host_boot_id(None);
    assert!(!id.trim().is_empty());
    assert!(!id.starts_with("nav-client-rs-"));
    let t1 = now_boottime_ns();
    let t2 = now_boottime_ns();
    assert!(t1 > 0 && t2 >= t1);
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

// Idle software controllers hand off seamlessly; actively moving software blocks peer
// claims unless an explicit takeover is requested.
#[test]
fn software_handoff_respects_motion_and_takeover() {
    let mut auth = OperatorAuthority::default();
    let kb_claim = msg::OperatorMotionControl {
        header: now_header("map"),
        source_id: "operator-keyboard".to_owned(),
        source_epoch: 10,
        source_sequence: 1,
        request_id: "kb-1".to_owned(),
        action: enums::OperatorMotionAction::CLAIM,
        lease_ttl_ms: 1500,
        reason: "keyboard_connect".to_owned(),
    };
    let ack1 = auth.handle_control(
        &kb_claim,
        10.0,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        1,
    );
    assert!(ack1.accepted);

    // Zero keepalive from keyboard counts as stationary -> Web claims cleanly.
    let zero_sample = msg::OperatorMotionSample {
        header: now_header("map"),
        source_id: "operator-keyboard".to_owned(),
        source_epoch: 10,
        source_sequence: 1,
        request_id: "s-0".to_owned(),
        deadman: true,
        manual_mode: false,
        velocity: msg::Twist::default(),
        freshness_budget_ms: 350,
        source_stamp_ns: 0,
    };
    auth.handle_sample(&zero_sample, 10.1, 0.35, false);

    let web_claim = msg::OperatorMotionControl {
        source_id: "web:202".to_owned(),
        source_epoch: 20,
        source_sequence: 1,
        request_id: "web:202:claim:1".to_owned(),
        reason: "claim".to_owned(),
        ..kb_claim.clone()
    };
    let ack2 = auth.handle_control(
        &web_claim,
        10.2,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        2,
    );
    assert!(ack2.accepted);
    assert_eq!(auth.active_source_id, "web:202");

    // While Web is actively moving, another software client without takeover is blocked.
    let mut move_sample = zero_sample;
    move_sample.source_id = "web:202".to_owned();
    move_sample.source_epoch = 20;
    move_sample.source_sequence = 1;
    move_sample.velocity.linear.x = 0.35;
    auth.handle_sample(&move_sample, 10.3, 0.35, false);

    let kb_retry = msg::OperatorMotionControl {
        source_epoch: 11,
        source_sequence: 2,
        request_id: "kb-2".to_owned(),
        ..kb_claim.clone()
    };
    let ack3 = auth.handle_control(
        &kb_retry,
        10.4,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        3,
    );
    assert!(!ack3.accepted);
    assert_eq!(ack3.reason, "authority_held_by:web:202");

    // Explicit takeover preempts active peer software controller.
    let app_takeover = msg::OperatorMotionControl {
        source_id: "web:303".to_owned(),
        source_epoch: 30,
        source_sequence: 1,
        request_id: "web:303:takeover:1".to_owned(),
        reason: "claim".to_owned(),
        ..kb_claim
    };
    let ack4 = auth.handle_control(
        &app_takeover,
        10.45,
        enums::NavigationControlMode::TELEOP_AVOID,
        true,
        false,
        4,
    );
    assert!(ack4.accepted);
    assert_eq!(auth.active_source_id, "web:303");
}

// Verifies default step height and floor-change penalty alignment in NavdConfig.
#[test]
fn octo_defaults_align_with_global_settings() {
    let cfg = NavdConfig::default();
    assert_eq!(cfg.octo_options.max_step_height, 0.23);
    assert_eq!(cfg.octo_options.floor_change_penalty, 4.0);
}

// Verifies AsyncObstacleScene ingests clouds off-thread and drops stale snapshots on clear().
#[test]
fn async_scene_discards_stale_clear() {
    let mut scene = AsyncObstacleScene::new(&NavdConfig::default());
    scene.ensure_initialized([0.0, 0.0, 0.0]);

    let mut data = Vec::new();
    for iy in -2..=2 {
        for iz in 2..=6 {
            data.extend_from_slice(&1.5_f32.to_le_bytes());
            data.extend_from_slice(&(iy as f32 * 0.1).to_le_bytes());
            data.extend_from_slice(&(iz as f32 * 0.1).to_le_bytes());
        }
    }
    let cloud = msg::PointCloud2 {
        header: now_header("map"),
        height: 1,
        width: 25,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: 25 * 12,
        data,
        is_dense: true,
    };
    scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud.clone(), None, None, 1.0, 1.0);
    let dl = std::time::Instant::now() + std::time::Duration::from_secs(2);
    while std::time::Instant::now() < dl {
        scene.poll_snapshot();
        if scene.occupied_cells() > 0 {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert!(scene.occupied_cells() > 0);
    assert!(!scene.live_obstacle_columns().is_empty());

    // Submit another job right before clear() and ensure stale snapshots cannot resurrect cells.
    scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud.clone(), None, None, 2.0, 2.0);
    scene.clear();
    std::thread::sleep(std::time::Duration::from_millis(40));
    scene.poll_snapshot();
    assert_eq!(scene.occupied_cells(), 0);
    assert_eq!(scene.cloud_count(), 0);
    assert!(scene.live_obstacle_columns().is_empty());

    // cloud_count must stay 0 after submit until poll_snapshot() installs the snapshot.
    scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud, None, None, 3.0, 3.0);
    assert_eq!(scene.cloud_count(), 0);
    let dl2 = std::time::Instant::now() + std::time::Duration::from_secs(2);
    while std::time::Instant::now() < dl2 && !scene.poll_snapshot() {
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert!(scene.cloud_count() >= 1);
}

// Pure-yaw rotation brakes for dynamic predictions and prediction-aware grid views
// retain FSM blockages covered only by predicted dynamic actors.
#[test]
fn pure_yaw_and_blockage_predictions() {
    use lingtu_nav_core::nav_fsm::{GoalReplanIdentity, LtNavFsmConfig, MapIdentity, NavFsm};

    let cfg = NavdConfig::default();
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [0.0, 0.0, 0.45];
    scene.ensure_initialized(pos);
    // Inject a dynamic pedestrian prediction beside the robot (empty static voxels).
    scene.grid.predictions.push(LtScanPrediction {
        start_x: 0.05,
        start_y: 0.52,
        end_x: 0.05,
        end_y: 0.44,
        radius: 0.45,
        min_z: 0.0,
        max_z: 1.0,
    });
    scene.grid.last_prediction_mono_s = 10.0;

    // Pure-yaw autonomy command must brake against the dynamic prediction.
    let eval_cmd = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        false,
        false,
        LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.8 },
        LtNavTwist::default(),
        true,
        Some((pos, 0.0)),
        None,
        false,
    );
    let dec_cmd = scene.evaluate_safety(&eval_cmd, &geofence, true, 10.05);
    assert!(
        dec_cmd.stopped != 0 || dec_cmd.cmd.wz.abs() < 0.8,
        "pure-yaw autonomy command must brake for dynamic prediction: {dec_cmd:?}"
    );

    // Measured pure-yaw spin into the dynamic prediction must also trigger measured brake.
    let eval_meas = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        false,
        false,
        LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.4 },
        LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.8 },
        true,
        Some((pos, 0.0)),
        None,
        false,
    );
    let dec_meas = scene.evaluate_safety(&eval_meas, &geofence, true, 10.05);
    assert_eq!(dec_meas.stopped, 1, "measured pure-yaw spin must brake");

    // Prediction-enabled grid view blocks turn_clear and keeps FSM blockages over predictions.
    let mut fsm = NavFsm::new(LtNavFsmConfig::default()).unwrap();
    let tid = GoalReplanIdentity {
        task_id: "t-dyn".into(),
        request_id: "r-dyn".into(),
        map_identity: MapIdentity {
            map_id: "m".into(),
            content_epoch: 1,
            frame_id: "map".into(),
        },
    };
    // Record blockage at (0.05, 1.05, 0.45) and move pedestrian prediction onto it.
    scene.grid.predictions[0] = LtScanPrediction {
        start_x: 0.05,
        start_y: 1.05,
        end_x: 0.05,
        end_y: 1.05,
        radius: 0.45,
        min_z: 0.0,
        max_z: 1.0,
    };
    fsm.record_blockage(&tid, Some([0.05, 1.05, 0.45]), Some(0.35), 1, pos, 0.30, 0.15);
    assert!(fsm.has_blockages());

    // Static-only view sees empty space, while predicted view keeps the blockage intact.
    scene.with_predicted_grid_view(pos, 0.0, &geofence, true, 10.05, |view| {
        let g = view.expect("grid view");
        let removed = fsm.prune_blockages(|r| {
            let c = [r.center_x, r.center_y, r.center_z];
            !(g.pose_clear(c, 0.0) && g.pose_clear(c, std::f64::consts::FRAC_PI_2))
        });
        assert_eq!(removed, 0, "blockage covered by dynamic prediction must stay");
    });
    assert!(fsm.has_blockages());
}

// Restarted slamd in odometry/map_loaded=false must be rejected on a loaded static map.
#[test]
fn loc_gate_rejects_odometry_static_map() {
    let mut gate = LocalizationGate::default();
    assert!(!gate.on_health_json(
        r#"{"state":"TRACKING","mode":"odometry","map_loaded":false,"source_epoch":2,"map_frame_jump_sequence":0}"#,
        5.0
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
            5.2,
            2.0,
        ),
        (false, "localization_not_tracking", true)
    );
    // Same odometry health remains valid when no static map is loaded.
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
            5.2,
            2.0,
        ),
        (true, "ready", true)
    );
    // Proper localization mode with map_loaded=true is accepted on static map.
    assert!(gate.on_health_json(
        r#"{"state":"TRACKING","mode":"localization","map_loaded":true,"source_epoch":3,"map_frame_jump_sequence":0}"#,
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
    // mode="localization" with map_loaded=false must still be rejected on static map.
    assert!(!gate.on_health_json(
        r#"{"state":"TRACKING","mode":"localization","map_loaded":false,"source_epoch":3,"map_frame_jump_sequence":0}"#,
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
        (false, "localization_not_tracking", true)
    );
}

// Periodic map-ICP DEGRADED keeps autonomy ready; LIO or initial-lock DEGRADED still blocks.
#[test]
fn loc_gate_tiers_degraded_reasons() {
    let mut gate = LocalizationGate::default();
    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
        10.0,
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
            10.2,
            2.0,
        ),
        (true, "ready", true)
    );

    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"map_tracking_repeated_failures","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
        10.5,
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
            10.6,
            2.0,
        ),
        (true, "ready", true)
    );

    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"map_tracking_initial_alignment_failed","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
        11.0,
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
            11.1,
            2.0,
        ),
        (false, "localization_not_tracking", true)
    );

    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"translation_jump_rejected","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
        11.5,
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
            11.6,
            2.0,
        ),
        (false, "localization_unhealthy", true)
    );
}

// Configured braking decelerations override the fallback 1.5x accel heuristic in safety eval.
#[test]
fn smoother_config_honors_decel_overrides() {
    let mut cfg = NavdConfig::default();
    assert!((cfg.smoother_config().x.deceleration - 1.8).abs() < 1e-9);
    assert!((cfg.smoother_config().yaw.deceleration - 3.0).abs() < 1e-9);

    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(3.5);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.5);
    let sm = cfg.smoother_config();
    assert!((sm.x.deceleration - 4.0).abs() < 1e-9);
    assert!((sm.y.deceleration - 3.5).abs() < 1e-9);
    assert!((sm.yaw.deceleration - 4.5).abs() < 1e-9);

    let eval = build_final_eval_input(
        &cfg,
        enums::NavigationControlMode::TELEOP_AVOID,
        false,
        false,
        false,
        false,
        LtNavTwist::default(),
        LtNavTwist::default(),
        true,
        None,
        None,
        false,
    );
    assert!((eval.params.smoother_x_decel - 4.0).abs() < 1e-9);
    assert!((eval.params.smoother_y_decel - 3.5).abs() < 1e-9);
    assert!((eval.yaw_decel - 4.5).abs() < 1e-9);
}
