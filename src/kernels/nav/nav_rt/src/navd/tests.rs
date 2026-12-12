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
    ev.on_stop_requested("first");
    ev.on_cmd_published(true);
    assert_eq!(
        ev.evaluate(true, true, 1.3, 1.0),
        ("PENDING", "driver_nonzero_output", false)
    );
    // Disconnected zero sample with seq 0 cannot confirm stop or clear nonzero seq 10.
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            connected: false,
            accepted_sequence: 0,
            ..Default::default()
        },
        1.32,
    );
    assert_eq!(
        ev.evaluate(true, true, 1.33, 1.0),
        ("UNCONFIRMED", "driver_disconnected", false)
    );
    assert_eq!(ev.last_nonzero_driver_seq, Some(10));

    // Old sequence 10 (or seq 0) with zero_output=true cannot confirm stop after nonzero seq 10.
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            connected: true,
            accepted_sequence: 10,
            ..Default::default()
        },
        1.35,
    );
    assert_eq!(
        ev.evaluate(true, true, 1.4, 1.0),
        ("PENDING", "awaiting_driver_sequence_advance", false)
    );
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            connected: true,
            accepted_sequence: 0,
            ..Default::default()
        },
        1.42,
    );
    assert_eq!(
        ev.evaluate(true, true, 1.43, 1.0),
        ("PENDING", "awaiting_driver_sequence_advance", false)
    );

    // Fresh post-zero connected sample with advanced sequence confirms stop.
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            connected: true,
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
    ev.on_stop_requested("second");
    assert_eq!(ev.request_id, "second");
    assert!(!ev.evaluate(true, false, 1.55, 1.0).2);
    ev.on_cmd_published(true);
    assert_eq!(
        ev.evaluate(true, true, 1.55, 1.0),
        ("PENDING", "awaiting_driver_zero_confirmation", false)
    );
    ev.on_driver_state(
        &msg::DriverControlState {
            zero_output: true,
            connected: true,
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
    ev.on_cmd_published(false);
    assert!(ev.request_id.is_empty());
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

    // At x = 30 m in odom, a 1 deg yaw update shifts map->odom origin by ~0.52 m,
    // yet physical body displacement is ~0 m -> must not false-trigger a TF jump.
    let dyaw = 1.0_f64.to_radians();
    let half_d = 0.5 * dyaw;
    let body_far = RigidTransform { tx: 30.0, ..a };
    let corr = RigidTransform {
        tx: 30.0 * (1.0 - dyaw.cos()),
        ty: -30.0 * dyaw.sin(),
        qz: half_d.sin(),
        qw: half_d.cos(),
        ..a
    };
    assert!(is_tf_jump(&a, &corr));
    assert!(!is_tf_jump_at_body(&a, &corr, Some(&body_far)));
    let real_body_jump = RigidTransform {
        tx: corr.tx + 0.4,
        ..corr
    };
    assert!(is_tf_jump_at_body(&a, &real_body_jump, Some(&body_far)));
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
    assert!(scene.cloud_fresh(2.0, 2.0));
    assert!(!scene.cloud_fresh(4.0, 2.0));

    // Submit another job right before clear() and ensure stale snapshots cannot resurrect cells.
    scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud.clone(), None, None, 2.0, 2.0);
    scene.clear();
    let gen_after_clear = scene.generation();
    scene.ensure_initialized([0.0, 0.0, 0.0]);
    let gen_after_reinit = scene.generation();
    assert!(gen_after_reinit > gen_after_clear);
    std::thread::sleep(std::time::Duration::from_millis(40));
    scene.poll_snapshot();
    assert_eq!(scene.occupied_cells(), 0);
    assert_eq!(scene.cloud_count(), 0);
    assert!(!scene.cloud_fresh(2.5, 2.0));
    assert!(scene.live_obstacle_columns().is_empty());

    // cloud_count must stay 0 after submit until poll_snapshot() installs the snapshot.
    scene.submit_cloud_transformed([0.0, 0.0, 0.3], cloud, None, None, 3.0, 3.0);
    assert_eq!(scene.cloud_count(), 0);
    let dl2 = std::time::Instant::now() + std::time::Duration::from_secs(2);
    while std::time::Instant::now() < dl2 && !scene.poll_snapshot() {
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert!(scene.cloud_count() >= 1);
    assert!(
        scene.generation() > gen_after_reinit,
        "fresh snapshot generation must strictly advance past clear+reinit"
    );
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
    assert!(gate.allow_static_map_mutation());
    gate.on_health_json(
        r#"{"state":"TRACKING","reason":"tracking","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
        9.5,
    );
    assert!(gate.allow_static_map_mutation());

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
    assert!(!gate.allow_static_map_mutation());

    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"map_tracking_repeated_failures","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
        10.5,
    );
    assert!(!gate.allow_static_map_mutation());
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
        r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1,"track_against_map":{"last_success_age_s":1.0,"stale_after_s":15.0}}"#,
        10.65,
    );
    // `slamd` forces localization_quality=0.0 whenever DEGRADED; must ramp from age (~0.054 m),
    // not jump straight to ~0.19 m by double-counting quality.
    gate.on_quality(0.0, 10.65);
    let u_early = gate.pose_uncertainty_m(10.68);
    assert!(
        (0.050..=0.065).contains(&u_early),
        "1s DEGRADED with forced quality=0.0 must stay on smooth ramp, got {u_early:.3}"
    );

    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1,"track_against_map":{"last_success_age_s":25.0,"stale_after_s":15.0}}"#,
        10.7,
    );
    assert!(
        gate.pose_uncertainty_m(10.8) >= 0.14 && gate.pose_uncertainty_m(10.8) <= 0.18,
        "25s DEGRADED stale tracking must raise DUCCT pose uncertainty, got {:.3}",
        gate.pose_uncertainty_m(10.8)
    );
    // Healthy MAPPING (`explore`/`map`) publishes LIO effective_ratio (~0.55) -> zero slowdown.
    let mut map_gate = LocalizationGate::default();
    map_gate.on_health_json(
        r#"{"state":"MAPPING","reason":"tracking","mode":"mapping","map_loaded":false,"source_epoch":1}"#,
        1.0,
    );
    map_gate.on_quality(0.55, 1.0);
    assert_eq!(map_gate.pose_uncertainty_m(1.1), 0.0);
    map_gate.on_quality(0.15, 1.2);
    assert!(
        map_gate.pose_uncertainty_m(1.25) >= 0.06,
        "degenerate MAPPING effective_ratio must raise pose uncertainty"
    );
    // TRACKING with IMU-only bridge must enforce uncertainty floor even if cached quality is high.
    let mut imu_gate = LocalizationGate::default();
    imu_gate.on_health_json(
        r#"{"state":"TRACKING","reason":"tracking_imu_bridge","mode":"localization","map_loaded":true,"source_epoch":1}"#,
        2.0,
    );
    imu_gate.on_quality(0.95, 2.0);
    assert!((imu_gate.pose_uncertainty_m(2.1) - 0.08).abs() < 1e-6);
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
            10.8,
            2.0,
        ),
        (true, "ready", true)
    );

    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"map_tracking_stale","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1,"track_against_map":{"last_success_age_s":65.0,"stale_after_s":15.0}}"#,
        10.85,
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
            10.9,
            2.0,
        ),
        (false, "localization_unhealthy", true)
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

// Depth points require consecutive-frame confirmation, never mark cloud_fresh (P0-1),
// block forward teleop safety once confirmed, and clear cleanly after TTL expiry.
#[test]
fn depth_confirm_and_ttl_expiry() {
    use std::f64::consts::FRAC_PI_2;
    use crate::depth_supplement::DepthIntrinsics;
    use crate::navd::scene::ObstacleScene3D;

    let mut cfg = NavdConfig::default();
    cfg.depth_supplement.enabled = true;
    cfg.depth_supplement.camera_to_body = [0.25, 0.0, 0.11, -FRAC_PI_2, 0.0, -FRAC_PI_2];
    cfg.depth_supplement.extrinsic_set = true;
    cfg.depth_supplement.confirm_frames = 2;
    cfg.depth_supplement.ttl_s = 0.50;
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
    let intr = DepthIntrinsics {
        width: 48,
        height: 36,
        fx: 40.0,
        fy: 40.0,
        cx: 24.0,
        cy: 18.0,
        depth_scale: 0.001,
    };
    let frame1 = make_test_depth_frame(48, 36, 0.35, 100.0);
    let frame2 = make_test_depth_frame(48, 36, 0.35, 100.1);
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

    // Frame 1 alone stays unconfirmed and does not block forward motion.
    assert!(!scene.ingest_depth_frame(&frame1, &intr, &map_body, 10.0));
    assert_eq!(scene.depth_stats().confirmed_voxels, 0);
    let dec1 = scene.evaluate_safety(&eval, &geofence, true, 10.0);
    assert_eq!(dec1.stopped, 0);
    assert_eq!(dec1.slowed, 0);

    // Frame 2 confirms the wall inside the braking envelope without touching cloud_fresh.
    assert!(scene.ingest_depth_frame(&frame2, &intr, &map_body, 10.1));
    assert!(scene.depth_stats().confirmed_voxels > 0);
    assert_eq!(scene.cloud_count, 0);
    assert!(scene.last_cloud_mono_s.is_none());
    let dec2 = scene.evaluate_safety(&eval, &geofence, true, 10.1);
    assert_eq!(dec2.stopped, 1, "expected depth wall brake: {dec2:?}");
    assert_eq!(dec2.cmd.vx, 0.0);

    // Pruning past ttl_s clears confirmed voxels and restores forward clearance.
    assert!(scene.prune_depth(10.75));
    assert_eq!(scene.depth_stats().confirmed_voxels, 0);
    let dec3 = scene.evaluate_safety(&eval, &geofence, true, 10.75);
    assert_eq!(dec3.stopped, 0);
    assert!(dec3.cmd.vx > 0.5, "expected clear forward motion after TTL: {dec3:?}");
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

// Level-2 physical settling requires command-zero confirmation plus sustained low body speed.
#[test]
fn stop_evidence_physical_settled_proof() {
    let mut ev = StopEvidence::default();
    let driver_zero = msg::DriverControlState {
        connected: true,
        ready: true,
        motors_enabled: true,
        zero_output: true,
        accepted_sequence: 10,
        ..Default::default()
    };
    ev.on_stop_requested("req-1");
    ev.on_cmd_published(true);
    ev.on_driver_state(&driver_zero, 1.0);
    assert_eq!(ev.evaluate(true, true, 1.0, 1.0).2, true);
    // Without odometry, L1 is confirmed but L2 physical settling stays false.
    let (settled, reason, _) = ev.physical_settled(true, true, 1.0, 1.0, 1.0);
    assert!(!settled);
    assert_eq!(reason, "odometry_missing");

    // Moving body fails L2 even after L1 command-zero confirmation.
    ev.on_odometry_twist([0.15, 0.0, 0.0], [0.0, 0.0, 0.0], 1.1);
    let (settled, reason, _) = ev.physical_settled(true, true, 1.1, 1.0, 1.0);
    assert!(!settled);
    assert_eq!(reason, "body_still_moving");

    // Quiet below thresholds must hold for at least SETTLED_HOLD_DURATION_S (0.40s).
    ev.on_odometry_twist([0.005, 0.0, 0.0], [0.0, 0.0, 0.01], 1.2);
    ev.on_driver_state(&driver_zero, 1.4);
    let (settled, reason, dur) = ev.physical_settled(true, true, 1.4, 1.0, 1.0);
    assert!(!settled);
    assert_eq!(reason, "settling_hold_pending");
    assert!(dur >= 0.19 && dur < SETTLED_HOLD_DURATION_S);

    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.65);
    ev.on_driver_state(&driver_zero, 1.65);
    let (settled, reason, dur) = ev.physical_settled(true, true, 1.65, 1.0, 1.0);
    assert!(settled);
    assert_eq!(reason, "physical_settled");
    assert!(dur >= SETTLED_HOLD_DURATION_S);

    // Non-zero command publication resets the physical settling window.
    ev.on_cmd_published(false);
    assert!(ev.quiet_since_s.is_none());
}

// VP-Nav proprioceptive glass guard must ignore normal driving and safety stops, inject a
// non-destructive virtual barrier on sustained unobserved contact without mutating LiDAR
// log-odds, and automatically clear the virtual patch once its TTL expires.
#[test]
fn proprioceptive_glass_barrier() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.08;
    cfg.live_obstacle_inflation_radius_m = 0.28;
    cfg.collision_cylinder_radius_m = 0.28;
    cfg.collision_cylinder_offset_m = 0.15;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);

    // Populate side corridor walls only (clear straight ahead along +X, simulating invisible glass).
    let mut data = Vec::new();
    let mut pt_count = 0u32;
    for ix in 0..40 {
        let x = ix as f32 * 0.15;
        for z in [0.30_f32, 0.50] {
            for y in [1.4_f32, -1.4_f32] {
                data.extend_from_slice(&x.to_le_bytes());
                data.extend_from_slice(&y.to_le_bytes());
                data.extend_from_slice(&z.to_le_bytes());
                pt_count += 1;
            }
        }
    }
    let cloud = msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec: 1, nanosec: 0 },
            frame_id: "map".into(),
        },
        height: 1,
        width: pt_count,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: pt_count * 12,
        data,
        is_dense: true,
    };
    scene.ingest_cloud([0.0, 0.0, 0.45], &cloud, 1.0, 1.0);
    let gen_before = scene.generation();

    // 1) Normal forward progress -> zero false positives.
    let fwd_cmd = LtNavTwist { vx: 0.60, vy: 0.0, wz: 0.0 };
    for k in 0..40 {
        let t = 1.0 + k as f64 * 0.02;
        let x = k as f64 * 0.012;
        let _ = scene.record_proprioceptive_feedback([x, 0.0, 0.45], 0.0, fwd_cmd, false, t);
    }
    assert_eq!(scene.virtual_barrier_inject_count(), 0);

    // 2) Safety-stopped -> zero false positives even while stationary.
    for k in 0..40 {
        let t = 2.0 + k as f64 * 0.02;
        let _ = scene.record_proprioceptive_feedback([0.5, 0.0, 0.45], 0.0, fwd_cmd, true, t);
    }
    assert_eq!(scene.virtual_barrier_inject_count(), 0);

    // 3) Refresh cached grid view (clear ahead), then hold stationary under active forward cmd.
    let clear_before = scene.with_grid_view([0.5, 0.0, 0.45], 0.0, &geofence, true, |v| {
        v.unwrap().pose_clear([0.85, 0.0, 0.45], 0.0)
    });
    assert!(clear_before);

    let mut injected = false;
    for k in 0..35 {
        let t = 3.0 + k as f64 * 0.02;
        if scene.record_proprioceptive_feedback([0.5, 0.0, 0.45], 0.0, fwd_cmd, false, t) {
            injected = true;
            break;
        }
    }
    assert!(injected, "sustained unobserved stall must inject a virtual barrier");
    assert_eq!(scene.virtual_barrier_inject_count(), 1);
    // LiDAR log-odds map generation must remain untouched (non-destructive overlay only).
    assert_eq!(scene.generation(), gen_before);

    let clear_after = scene.with_grid_view([0.5, 0.0, 0.45], 0.0, &geofence, true, |v| {
        v.unwrap().pose_clear([0.85, 0.0, 0.45], 0.0)
    });
    assert!(!clear_after, "injected virtual barrier must block pose_clear ahead");

    // 4) After TTL expiry (>25 s), virtual barrier prunes cleanly and space clears again.
    let _ = scene.record_proprioceptive_feedback(
        [0.5, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        false,
        35.0,
    );
    let clear_expired = scene.with_grid_view([0.5, 0.0, 0.45], 0.0, &geofence, true, |v| {
        v.unwrap().pose_clear([0.85, 0.0, 0.45], 0.0)
    });
    assert!(clear_expired, "expired virtual barrier must clear cleanly");
}

// Pre-contact LiDAR specular glass overlay blocks pose_clear, resists penetrating ray-clear, and
// ignores glossy solid walls / oblique retro-signs / thin shiny poles.
#[test]
fn specular_glass_blocks_before_contact() {
    let make_xyzi_cloud = |pts: &[[f32; 4]], stamp_s: f64| -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(pts.len() * 16);
        for p in pts {
            for v in p {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
        msg::PointCloud2 {
            header: msg::Header {
                stamp: msg::Time { sec: stamp_s.floor() as i32, nanosec: 0 },
                frame_id: "map".into(),
            },
            height: 1,
            width: pts.len() as u32,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
                msg::PointField { name: "intensity".into(), offset: 12, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 16,
            row_step: (pts.len() * 16) as u32,
            data,
            is_dense: true,
        }
    };

    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);

    // 1) Two scans facing a clear glass wall at x = 2.5 m (normal specular peak +-4 deg, oblique rays
    //    penetrate to back wall at x = 5.5 m) must confirm glass pre-contact and block pose_clear.
    let mut glass_pts = Vec::new();
    for bi in 0..360 {
        let ang = (bi as f64) * (std::f64::consts::TAU / 360.0);
        let (dy, dx) = ang.sin_cos();
        if dx <= 0.2 {
            continue;
        }
        let near_norm = dx >= 4.0_f64.to_radians().cos();
        let (x_hit, inten) = if near_norm { (2.5, 215.0_f32) } else { (5.5, 55.0_f32) };
        let y_hit = x_hit * (dy / dx);
        for z in [0.30_f32, 0.45, 0.60] {
            glass_pts.push([x_hit as f32, y_hit as f32, z, inten]);
        }
    }
    let cloud1 = make_xyzi_cloud(&glass_pts, 1.0);
    let cloud2 = make_xyzi_cloud(&glass_pts, 1.1);
    scene.ingest_cloud([0.0, 0.0, 0.45], &cloud1, 1.0, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.45], &cloud2, 1.1, 1.1);
    assert!(scene.specular_glass_plane_count() >= 1, "glass wall must confirm in 2 scans");
    let blocked_glass = scene.with_grid_view([0.5, 0.0, 0.45], 0.0, &geofence, true, |v| {
        !v.unwrap().pose_clear([2.45, 0.0, 0.45], 0.0)
    });
    assert!(blocked_glass, "confirmed specular glass must block pose_clear on glass plane");

    // 2) Subsequent penetrating oblique scans (zero hits at x = 2.5, all rays hit x = 5.5) must NOT
    //    erase the confirmed glass overlay via LiDAR ray-clearing.
    let mut oblique_pts = Vec::new();
    for bi in -20..=20 {
        let ang = (bi as f64).to_radians();
        let (dy, dx) = ang.sin_cos();
        let y_hit = 5.5 * (dy / dx);
        for z in [0.30_f32, 0.45, 0.60] {
            oblique_pts.push([5.5, y_hit as f32, z, 55.0]);
        }
    }
    for k in 0..4 {
        let t = 1.3 + k as f64 * 0.1;
        let c = make_xyzi_cloud(&oblique_pts, t);
        scene.ingest_cloud([0.4, 0.9, 0.45], &c, t, t);
    }
    let still_blocked = scene.with_grid_view([0.4, 0.9, 0.45], 0.0, &geofence, true, |v| {
        !v.unwrap().pose_clear([2.45, 0.0, 0.45], 0.0)
    });
    assert!(still_blocked, "penetrating oblique scans must not erase confirmed glass overlay");

    // 3) Glossy solid wall + oblique retro sign + thin 5 cm shiny pole -> zero false glass planes.
    let mut decoy_scene = ObstacleScene3D::new(&cfg);
    let mut decoy_pts = Vec::new();
    for bi in 0..360 {
        let ang = (bi as f64) * (std::f64::consts::TAU / 360.0);
        let (dy, dx) = ang.sin_cos();
        if dy > 0.15 {
            let t = 1.45 / dy;
            if t <= 5.5 {
                for z in [0.30_f32, 0.45, 0.60] {
                    decoy_pts.push([(t * dx) as f32, 1.45, z, 210.0]);
                }
            }
        } else if dy < -0.15 {
            let t = -1.45 / dy;
            if t <= 5.5 {
                let x = t * dx;
                let inten = if (2.5..=3.2).contains(&x) { 235.0 } else { 55.0 };
                for z in [0.30_f32, 0.45, 0.60] {
                    decoy_pts.push([x as f32, -1.45, z, inten]);
                }
            }
        }
    }
    // Add thin 5 cm shiny pole
    for z in [0.30_f32, 0.45, 0.60] {
        decoy_pts.push([2.20, -0.90, z, 215.0]);
        decoy_pts.push([2.24, -0.90, z, 215.0]);
    }
    for k in 0..4 {
        let t = 2.0 + k as f64 * 0.1;
        let c = make_xyzi_cloud(&decoy_pts, t);
        decoy_scene.ingest_cloud([k as f64 * 0.15, 0.0, 0.45], &c, t, t);
    }
    assert_eq!(decoy_scene.specular_glass_confirmed_total(), 0, "decoys must trigger zero glass planes");
}

// End-to-end AsyncObstacleScene wiring: SemanticImage -> extract_glass_masks_from_semantic ->
// submit_glass_masks -> 2-view depth-free confirmation blocks 3D pose_clear on the AR glass pane.
#[test]
fn async_scene_glass_guard_wiring() {
    use crate::glass_guard::{extract_glass_masks_from_semantic, CameraModel2d};
    use std::time::Instant;

    let mut cfg = NavdConfig::default();
    cfg.glass_guard_enabled = true;
    cfg.obstacle_voxel_size_m = 0.08;
    cfg.sensor_offset_z_m = 0.45;
    let mut scene = AsyncObstacleScene::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let cam = CameraModel2d::default();
    let robot_pos = [0.6, 0.0, 0.45];
    let robot_yaw = 0.0;

    let mut pts = Vec::new();
    for iz in 0..6 {
        let z = 0.22 + iz as f32 * 0.14;
        pts.push([3.25_f32, -1.25_f32, z]);
        pts.push([3.25_f32, 0.35_f32, z]);
    }
    for iy in -12..=4 {
        pts.push([6.0_f32, iy as f32 * 0.10, 0.55_f32]);
    }
    let cloud = make_test_cloud(&pts, 1.0);
    scene.submit_cloud_transformed(robot_pos, cloud, None, None, 1.0, 1.0);
    let dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl && !scene.poll_snapshot() {
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(scene.glass_guard_plane_count(), 0);

    let (u_l, v_t, _) = cam.project_world([3.25, 0.35, 1.05], robot_pos, robot_yaw).unwrap();
    let (u_r, v_b, _) = cam.project_world([3.25, -1.25, 0.18], robot_pos, robot_yaw).unwrap();
    let sem = msg::SemanticImage {
        width: 640,
        height: 480,
        metadata_json: format!(
            r#"{{"detections":[{{"label":"glass_wall","bbox":[{:.1},{:.1},{:.1},{:.1}],"confidence":0.91}}]}}"#,
            u_l.min(u_r),
            v_t.min(v_b),
            u_l.max(u_r),
            v_t.max(v_b),
        ),
        ..Default::default()
    };
    let masks = extract_glass_masks_from_semantic(&sem, 0);
    assert_eq!(masks.len(), 1);

    scene.submit_glass_masks(robot_pos, robot_yaw, cam, masks.clone(), 1.05);
    thread::sleep(Duration::from_millis(30));
    scene.poll_snapshot();
    assert_eq!(scene.glass_guard_plane_count(), 0, "single view must stay tentative");

    scene.submit_glass_masks(robot_pos, robot_yaw, cam, masks, 1.25);
    let dl2 = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl2 && scene.glass_guard_plane_count() == 0 {
        scene.poll_snapshot();
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(scene.glass_guard_plane_count(), 1, "second view must confirm AR glass plane");
    let blocked = scene.with_grid_view(robot_pos, robot_yaw, &geofence, true, |v| {
        !v.unwrap().pose_clear([3.25, -0.45, 0.45], 0.0)
    });
    assert!(blocked, "confirmed GlassGuard plane must block 3D pose_clear");

    // Once SemanticImage stops publishing, a subsequent LiDAR cloud past TTL must prune the
    // expired GlassGuard plane back to zero.
    let cloud_late = make_test_cloud(&pts, 30.0);
    scene.submit_cloud_transformed(robot_pos, cloud_late, None, None, 30.0, 30.0);
    let dl3 = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl3 && scene.glass_guard_plane_count() > 0 {
        scene.poll_snapshot();
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(
        scene.glass_guard_plane_count(),
        0,
        "expired GlassGuard plane must prune on LiDAR clouds even when semantic_sub is silent"
    );

    // Stale LiDAR (> 0.50 s old) or post-clear empty scan must not confirm a glass plane.
    scene.clear();
    scene.submit_glass_masks(robot_pos, robot_yaw, cam, extract_glass_masks_from_semantic(&sem, 0), 5.00);
    scene.submit_glass_masks(robot_pos, robot_yaw, cam, extract_glass_masks_from_semantic(&sem, 0), 5.20);
    thread::sleep(Duration::from_millis(40));
    scene.poll_snapshot();
    assert_eq!(
        scene.glass_guard_plane_count(),
        0,
        "post-clear masks without a fresh LiDAR scan must not reuse stale scratch_xyzh"
    );
}

// AsyncObstacleScene worker never populates `worker_scene.grid.cached_grid`: VP-Nav must still
// suppress false virtual-barrier injection against visible LiDAR walls via `local_map`, while
// injecting on invisible barriers and republishing immediately when a patch expires.
#[test]
fn async_proprio_skips_visible_wall() {
    use std::time::Instant;

    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.08;
    cfg.sensor_offset_z_m = 0.45;
    let geofence = GeofenceStore::new(None);
    let fwd = LtNavTwist {
        vx: 0.45,
        vy: 0.0,
        wz: 0.0,
    };

    // 1. Visible solid LiDAR wall right ahead of the robot (`x = 0.68`, blocking `probe = 0.32`
    //    since front cylinder reaches `0.32 + 0.15 + 0.28 = 0.75`): stalling must NOT inject.
    let mut wall_scene = AsyncObstacleScene::new(&cfg);
    let mut wall_pts = Vec::new();
    for iy in -8..=8 {
        for iz in 0..6 {
            wall_pts.push([0.68_f32, iy as f32 * 0.08, 0.20 + iz as f32 * 0.12]);
        }
    }
    let wall_cloud = make_test_cloud(&wall_pts, 1.0);
    wall_scene.submit_cloud_transformed([0.20, 0.0, 0.45], wall_cloud, None, None, 1.0, 1.0);
    let dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl && !wall_scene.poll_snapshot() {
        thread::sleep(Duration::from_millis(5));
    }
    for k in 0..16 {
        wall_scene.submit_proprioceptive_feedback(
            [0.20, 0.0, 0.45],
            0.0,
            fwd,
            false,
            1.10 + k as f64 * 0.05,
        );
        thread::sleep(Duration::from_millis(8));
        wall_scene.poll_snapshot();
    }
    let wall_blocks_probe = wall_scene.with_grid_view([0.20, 0.0, 0.45], 0.0, &geofence, true, |v| {
        !v.unwrap().pose_clear([0.32, 0.0, 0.45], 0.0)
    });
    assert!(wall_blocks_probe, "test setup sanity: solid wall must block 12 cm ahead probe");
    assert_eq!(
        wall_scene.virtual_barrier_inject_count(),
        0,
        "VP-Nav in AsyncObstacleScene must not inject phantom patches against visible LiDAR walls"
    );

    // 2. Invisible AR glass (empty LiDAR ahead): stalling must inject a patch and TTL expiry must
    //    republish a cleared snapshot without needing a new cloud.
    let mut open_scene = AsyncObstacleScene::new(&cfg);
    let far_pts = vec![[4.5_f32, 0.0, 0.50]];
    open_scene.submit_cloud_transformed(
        [0.20, 0.0, 0.45],
        make_test_cloud(&far_pts, 1.0),
        None,
        None,
        1.0,
        1.0,
    );
    let dl2 = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl2 && !open_scene.poll_snapshot() {
        thread::sleep(Duration::from_millis(5));
    }
    for k in 0..16 {
        open_scene.submit_proprioceptive_feedback(
            [0.20, 0.0, 0.45],
            0.0,
            fwd,
            false,
            1.10 + k as f64 * 0.05,
        );
        thread::sleep(Duration::from_millis(8));
        open_scene.poll_snapshot();
        if open_scene.virtual_barrier_inject_count() > 0 {
            break;
        }
    }
    assert_eq!(open_scene.virtual_barrier_inject_count(), 1);
    let blocked = open_scene.with_grid_view([0.20, 0.0, 0.45], 0.0, &geofence, true, |v| {
        !v.unwrap().pose_clear([0.45, 0.0, 0.45], 0.0)
    });
    assert!(blocked, "injected VP-Nav barrier must block forward pose_clear");

    // Advance past PATCH_TTL_S (25 s) with zero command: prune must republish a cleared snapshot.
    open_scene.submit_proprioceptive_feedback(
        [0.20, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        false,
        30.0,
    );
    let dl3 = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl3 && !open_scene.poll_snapshot() {
        thread::sleep(Duration::from_millis(5));
    }
    let cleared = open_scene.with_grid_view([0.20, 0.0, 0.45], 0.0, &geofence, true, |v| {
        v.unwrap().pose_clear([0.45, 0.0, 0.45], 0.0)
    });
    assert!(cleared, "expired VP-Nav patch must clear snapshot immediately on prune");
}
