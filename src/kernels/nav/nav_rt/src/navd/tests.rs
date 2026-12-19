use super::*;

fn rolling_grid(width: u32, height: u32) -> msg::ExplorationExecutionGrid {
    let cells = (width * height) as usize;
    msg::ExplorationExecutionGrid {
        header: msg::Header { frame_id: "map".into(), ..Default::default() },
        info: msg::MapMetaData { width, height, resolution: 0.125, ..Default::default() },
        occupancy: vec![0; cells],
        terrain_cost: vec![0; cells],
        terrain_risk_ready: true,
        live: true,
        ..Default::default()
    }
}

#[test]
fn rolling_threshold_config() {
    let args = |stop: &str, resume: &str| {
        NavdConfig::parse_args(&[
            "--segment-risk-stop".into(), stop.into(),
            "--segment-risk-resume".into(), resume.into(),
        ])
    };
    let cfg = args("60", "45").unwrap().unwrap();
    assert_eq!((cfg.segment_risk_stop, cfg.segment_risk_resume), (60.0, 45.0));
    for (stop, resume) in [("50", "51"), ("101", "40"), ("NaN", "0"), ("40", "-1")] {
        assert!(args(stop, resume).is_err());
    }
}

#[test]
fn rolling_risk_units() {
    let mut grid = rolling_grid(5, 1);
    for (limit, cost) in [
        (50.0, 60), (50.0, 49), (50.0, 50), (50.0, 51), (50.0, 80),
        (0.0, 1), (0.0, 0), (40.0, 41), (40.0, 40),
    ] {
        grid.terrain_cost[2] = cost;
        let path = plan_execution_segment(&grid, [0.0625, 0.0625, 0.3], [0.5625, 0.0625], limit, 5.0);
        assert_eq!(path.is_ok(), f64::from(cost) <= limit, "limit {limit}, cost {cost}: {path:?}");
    }
}

#[test]
fn rolling_rejects_missing_costs() {
    let mut grid = rolling_grid(5, 1);
    grid.terrain_cost.pop();
    let result = plan_execution_segment(&grid, [0.0625, 0.0625, 0.3], [0.5625, 0.0625], 50.0, 5.0);
    assert_eq!(result.unwrap_err(), "terrain_cost_grid_invalid");
}

#[test]
fn rolling_rejects_unsafe_endpoints() {
    for (occ, cost) in [(100, 0), (255, 0), (0, 100)] {
        let mut grid = rolling_grid(5, 1);
        grid.occupancy[4] = occ;
        grid.terrain_cost[4] = cost;
        for start in [0.0625, 0.4375] {
            let result = plan_execution_segment(&grid, [start, 0.0625, 0.3], [0.5625, 0.0625], 50.0, 5.0);
            assert_eq!(result.unwrap_err(), "segment_target_not_traversable");
        }
        let backwards = plan_execution_segment(&grid, [0.5625, 0.0625, 0.3], [0.0625, 0.0625], 50.0, 5.0);
        assert_eq!(backwards.unwrap_err(), "segment_start_not_traversable");
    }
}

#[test]
fn rolling_preserves_tight_corner() {
    let mut grid = rolling_grid(2, 2);
    grid.occupancy[2] = 100;
    let path = plan_execution_segment(&grid, [0.0625, 0.0625, 0.3], [0.1875, 0.1875], 50.0, 5.0).unwrap();
    assert_eq!(path, [[0.0625, 0.0625, 0.3], [0.1875, 0.0625, 0.3], [0.1875, 0.1875, 0.3]]);
}

#[test]
fn rolling_route_limits() {
    let mut grid = rolling_grid(5, 3);
    grid.terrain_cost[7] = 60;
    // The straight-line distance is exactly 0.5 m, the only safe detour is longer.
    let result = plan_execution_segment(&grid, [0.0625, 0.1875, 0.3], [0.5625, 0.1875], 40.0, 0.5);
    assert_eq!(result.unwrap_err(), "segment_exceeds_max_distance");
}

#[test]
fn rolling_waypoint_minimum() {
    assert!(NavdConfig::parse_args(&["--segment-max-waypoints".into(), "1".into()]).is_err());
}

#[test]
fn rolling_follows_detour() {
    let mut grid = rolling_grid(5, 3);
    grid.terrain_cost[7] = 60;
    let path = plan_execution_segment(&grid, [0.0625, 0.1875, 0.3], [0.5625, 0.1875], 50.0, 5.0).unwrap();
    assert!(path.iter().any(|p| p[1] != 0.1875), "{path:?}");
    grid.occupancy[2] = 255;
    grid.occupancy[12] = 100;
    let blocked = plan_execution_segment(&grid, [0.0625, 0.1875, 0.3], [0.5625, 0.1875], 50.0, 5.0);
    assert_eq!(blocked.unwrap_err(), "segment_no_path");
}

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
    while std::time::Instant::now() < dl2 {
        scene.poll_snapshot();
        if scene.cloud_count() >= 1 {
            break;
        }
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

// A 0.80 m doorway permits translation, but the wheels sweep into its sides on a 30° turn.
#[test]
fn doorway_turn_clearance() {
    let args = [
        "--vehicle-length-m",
        "1.0",
        "--vehicle-width-m",
        "0.60",
        "--collision-cylinder-radius-m",
        "0.31",
        "--collision-cylinder-offset-m",
        "0.17",
        "--collision-clearance-below-m",
        "0.05",
        "--collision-clearance-above-m",
        "0.35",
        "--obstacle-voxel-size-m",
        "0.05",
        "--check-obstacle",
        "true",
    ]
    .map(String::from);
    let cfg = NavdConfig::parse_args(&args).unwrap().unwrap();
    assert_eq!(cfg.collision_cylinder_radius_m, 0.31);
    assert_eq!(cfg.collision_cylinder_offset_m, 0.17);
    let pos = [0., 0., 0.39];
    let fence = GeofenceStore::new(None);
    // Returns above and below the configured body band must not seal the opening.
    for (edge, z, clear) in [
        (0.425, 0.475, false),
        (0.825, 0.475, true),
        (0.425, 0.925, true),
        (0.425, 0.175, true),
    ] {
        let mut scene = ObstacleScene3D::new(&cfg);
        let mut points = Vec::new();
        for i in -6..6 {
            for y in [-edge, edge] {
                points.push([(i as f32 + 0.5) * 0.05, y, z]);
            }
        }
        scene.ingest_cloud(pos, &make_test_cloud(&points, 1.0), 1.0, 1.0);
        let check = |grid: ScanGridView<'_>| {
            assert_eq!(
                grid.segment_inflated_occupancy([-0.8, 0., 0.39], 0., [0.8, 0., 0.39], 0.),
                0
            );
            for yaw in [-PI / 6., PI / 6.] {
                assert_eq!(grid.turn_clear(pos, 0., yaw), clear, "edge={edge}, z={z}, yaw={yaw}");
            }
        };
        scene.with_grid_view(pos, 0., &fence, false, |v| check(v.unwrap()));
        scene.with_predicted_grid_view(pos, 0., &fence, false, 1., |v| check(v.unwrap()));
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

    // Quiet below thresholds must hold continuously for at least SETTLED_HOLD_DURATION_S (0.40s).
    ev.on_odometry_twist([0.005, 0.0, 0.0], [0.0, 0.0, 0.01], 1.2);
    ev.on_odometry_twist([0.005, 0.0, 0.0], [0.0, 0.0, 0.01], 1.4);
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

// StopEvidence::physical_settled blocks while driver_lease_valid is true and clears once released.
#[test]
fn settled_driver_lease_gate() {
    let mut ev = StopEvidence::default();
    let driver_leased = msg::DriverControlState {
        connected: true,
        ready: true,
        motors_enabled: true,
        zero_output: true,
        lease_valid: true,
        accepted_sequence: 10,
        ..Default::default()
    };
    ev.on_stop_requested("req-lease");
    ev.on_cmd_published(true);
    ev.on_driver_state(&driver_leased, 1.0);
    assert!(ev.driver_lease_valid);
    assert!(ev.evaluate(true, true, 1.0, 1.0).2);

    // Quiet past SETTLED_HOLD_DURATION_S must still block while walking lease is active.
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.0);
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.25);
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.5);
    ev.on_driver_state(&driver_leased, 1.5);
    assert_eq!(
        ev.physical_settled(true, true, 1.5, 1.0, 1.0),
        (false, "driver_lease_active", 0.0)
    );

    // Releasing the lease settles immediately once hold duration is already met.
    let driver_idle = msg::DriverControlState {
        lease_valid: false,
        ..driver_leased.clone()
    };
    ev.on_driver_state(&driver_idle, 1.55);
    assert!(!ev.driver_lease_valid);
    let (settled, reason, dur) = ev.physical_settled(true, true, 1.55, 1.0, 1.0);
    assert!(settled);
    assert_eq!(reason, "physical_settled");
    assert!(dur >= SETTLED_HOLD_DURATION_S);

    // Releasing the lease before SETTLED_HOLD_DURATION_S still waits for the hold window.
    ev.on_cmd_published(false);
    ev.on_cmd_published(true);
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 2.0);
    ev.on_driver_state(&driver_leased, 2.0);
    assert_eq!(
        ev.physical_settled(true, true, 2.0, 1.0, 1.0),
        (false, "driver_lease_active", 0.0)
    );
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 2.2);
    ev.on_driver_state(&driver_idle, 2.2);
    let (settled, reason, dur) = ev.physical_settled(true, true, 2.2, 1.0, 1.0);
    assert!(!settled);
    assert_eq!(reason, "settling_hold_pending");
    assert!(dur < SETTLED_HOLD_DURATION_S);
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 2.45);
    ev.on_driver_state(&driver_idle, 2.45);
    let (settled, reason, dur) = ev.physical_settled(true, true, 2.45, 1.0, 1.0);
    assert!(settled);
    assert_eq!(reason, "physical_settled");
    assert!(dur >= SETTLED_HOLD_DURATION_S);

    // Disconnecting clears driver_lease_valid and fails closed on disconnect.
    ev.on_driver_state(&driver_leased, 2.5);
    assert!(ev.driver_lease_valid);
    ev.on_driver_state(
        &msg::DriverControlState {
            connected: false,
            lease_valid: true,
            ..Default::default()
        },
        2.55,
    );
    assert!(!ev.driver_lease_valid);
    assert_eq!(
        ev.physical_settled(true, true, 2.55, 1.0, 1.0),
        (false, "driver_disconnected", 0.0)
    );
}

// Repeated HOLD heartbeats refresh lease_deadline_s past 60 s while holding zero twist until RELEASE.
#[test]
fn hold_heartbeat_extends_lease() {
    let mut auth = OperatorAuthority::default();
    let claim = msg::OperatorMotionControl {
        source_id: "arm:supervisor".into(),
        source_epoch: 1,
        source_sequence: 1,
        request_id: "arm-claim-1".into(),
        action: enums::OperatorMotionAction::CLAIM,
        lease_ttl_ms: 60_000,
        ..Default::default()
    };
    let ack = auth.handle_control(
        &claim,
        10.0,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        0,
    );
    assert!(ack.accepted);
    assert!(auth.has_authority && !auth.holding);
    assert!((auth.lease_deadline_s - 70.0).abs() < 1e-6);

    let make_hold = |seq: u64, ttl_ms: u32| msg::OperatorMotionControl {
        source_sequence: seq,
        request_id: format!("arm-hold-{seq}"),
        action: enums::OperatorMotionAction::HOLD,
        lease_ttl_ms: ttl_ms,
        ..claim.clone()
    };

    // Initial HOLD enters holding mode and refreshes deadline from lease_ttl_ms.
    let ack = auth.handle_control(
        &make_hold(2, 30_000),
        10.5,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        1,
    );
    assert!(ack.accepted);
    assert_eq!(ack.reason, "holding");
    assert!(auth.holding);
    assert!((auth.lease_deadline_s - 40.5).abs() < 1e-6);

    // Zero lease_ttl_ms keeps existing deadline intact.
    let ack = auth.handle_control(
        &make_hold(3, 0),
        12.0,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        2,
    );
    assert!(ack.accepted);
    assert!(auth.holding);
    assert!((auth.lease_deadline_s - 40.5).abs() < 1e-6);

    // Heartbeat HOLDs keep holding past the initial 60 s window (t = 70.0) with zero twist.
    let ack = auth.handle_control(
        &make_hold(4, 60_000),
        35.0,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        3,
    );
    assert!(ack.accepted);
    assert!(auth.holding);
    assert!((auth.lease_deadline_s - 95.0).abs() < 1e-6);

    let ack = auth.handle_control(
        &make_hold(5, 120_000),
        65.0,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        4,
    );
    assert!(ack.accepted);
    assert!(auth.holding);
    assert!((auth.lease_deadline_s - 125.0).abs() < 1e-6);

    let (twist, manual) = auth.evaluate(80.0).expect("hold lease should stay active past 60s");
    assert!(!manual);
    assert_eq!((twist.vx, twist.vy, twist.wz), (0.0, 0.0, 0.0));
    assert!(auth.has_authority && auth.holding);
    assert_eq!(auth.input_gate_reason, "holding");

    // RELEASE cleanly returns authority.
    let release = msg::OperatorMotionControl {
        source_sequence: 6,
        request_id: "arm-rel-6".into(),
        action: enums::OperatorMotionAction::RELEASE,
        lease_ttl_ms: 0,
        ..claim
    };
    let ack = auth.handle_control(
        &release,
        80.1,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        5,
    );
    assert!(ack.accepted);
    assert_eq!(ack.reason, "released");
    assert!(!auth.has_authority && !auth.holding);
    assert!(auth.evaluate(80.1).is_none());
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

#[test]
fn mppi_uses_platform_box() {
    for dims in [None, Some([0.55, 0.35]), Some([0.43, 0.205])] {
        let cfg = NavdConfig { turn_half_extents_m: dims, ..Default::default() };
        assert_eq!(cfg.mppi_config(0.25, Some(0.3)).rect_half_extents, dims);
    }
}

#[test]
fn recovery_uses_hit_bounds() {
    let cfg = NavdConfig {
        obstacle_voxel_size_m: 0.05,
        sensor_offset_z_m: 0.45,
        turn_half_extents_m: Some([0.55, 0.35]),
        ..Default::default()
    };
    let fence = GeofenceStore::new(None);
    let mut scene = AsyncObstacleScene::new(&cfg);
    let p = [0.018, 0.0, 0.45];
    let check = |scene: &mut AsyncObstacleScene, t: f64, x: f32, rail: bool| {
        let mut hits = vec![[x, 0.32, 0.50]];
        if rail {
            for i in -18..=18 {
                let y = i as f32 * 0.05;
                hits.extend([[2.0, y, 0.08], [2.0, y, 2.05], [4.2, y * 2.1, 0.65]]);
            }
        }
        let cloud = make_test_cloud(&hits, t);
        scene.submit_cloud_transformed([0.0, 0.0, 0.45], cloud, None, None, t, t);
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while std::time::Instant::now() < deadline && scene.last_cloud_mono_s() != Some(t) {
            scene.poll_snapshot();
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(scene.last_cloud_mono_s(), Some(t));
        scene.with_recovery_view(p, 0.0, &fence, true, t, |view| {
            let v = view.unwrap();
            assert!(!v.escape_clear_supported(p, 0.0, [0.26, 0.0, 0.45], 0.45));
            v.escape_clear_supported(p, 0.0, [-0.23, 0.0, 0.45], 0.45)
        })
    };
    // The same 5 cm cell spans the bumper at x=0.568. Its first return is outside.
    assert!(!check(&mut scene, 1.0, 0.592, false));
    assert!(check(&mut scene, 1.1, 0.592, false));
    // A return inside the actual footprint must still veto the initial overlap.
    assert!(!check(&mut scene, 1.2, 0.556, false));

    // Raw LiDAR bounds cannot clear cells supplied by a virtual overlay.
    scene.clear();
    assert!(!check(&mut scene, 2.0, 0.592, true));
    assert!(!check(&mut scene, 2.1, 0.592, true));
    assert_eq!(scene.specular_glass_plane_count(), 1);
}

#[test]
fn reversals_are_not_contact() {
    let mut scene = ObstacleScene3D::new(&NavdConfig::default());
    let origin = [0.0, 0.0, 0.45];
    let cloud = make_test_cloud(&[[2.6, 0.0, 0.5]], 1.0);
    scene.ingest_cloud(origin, &cloud, 1.0, 1.0);
    let mut pos = origin;
    for k in 0..40 {
        // Small forward/reverse corrections track the command exactly.
        let vx = if (k / 2) % 2 == 0 { 0.5 } else { -0.48 };
        let cmd = LtNavTwist { vx, vy: 0.0, wz: 0.0 };
        pos[0] += vx * 0.02;
        scene.record_proprioceptive_feedback(pos, 0.0, cmd, false, 1.0 + k as f64 * 0.02);
    }
    assert_eq!(scene.virtual_barrier_inject_count(), 0);
}

#[test]
fn contact_tracks_executed_motion() {
    let mut scene = ObstacleScene3D::new(&NavdConfig::default());
    let pos = [0.0, 0.0, 0.45];
    let cloud = make_test_cloud(&[[2.6, 0.0, 0.5]], 1.0);
    for lateral in [false, true] {
        scene.clear();
        scene.ingest_cloud(pos, &cloud, 1.0, 1.0);
        for dt in [0.0, 0.01, 0.10, 0.20, 0.32] {
            // The new fast command has not run yet. A 0.5 m/s strafe executes at 45% gain.
            let cmd = if lateral {
                LtNavTwist { vx: 0.0, vy: 0.5, wz: 0.0 }
            } else {
                let vx = if dt < 0.32 { 0.25 } else { 0.7 };
                LtNavTwist { vx, vy: 0.0, wz: 0.0 }
            };
            scene.record_proprioceptive_feedback(pos, 0.0, cmd, false, 1.0 + dt);
        }
        assert!(scene.virtual_barrier_points().is_empty(), "premature contact, lateral={lateral}");
        let cmd = LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 };
        assert!(scene.record_proprioceptive_feedback(pos, 0.0, cmd, false, 1.5));
        let patch = scene.virtual_barrier_points()[5];
        assert_eq!(patch[0].abs() < 1e-6, lateral);
    }
}

#[test]
fn contact_preserves_retreat() {
    let fence = GeofenceStore::new(None);
    for (size, r, off, voxel, z) in [
        ([0.55, 0.35], 0.31, 0.17, 0.05, 0.39),
        ([0.43, 0.205], 0.25, 0.19, 0.10, 0.35),
    ] {
        let cfg = NavdConfig {
            turn_half_extents_m: Some(size),
            collision_cylinder_radius_m: r,
            collision_cylinder_offset_m: off,
            live_obstacle_inflation_radius_m: r,
            sensor_offset_z_m: z,
            obstacle_voxel_size_m: voxel,
            ..Default::default()
        };
        let mut scene = ObstacleScene3D::new(&cfg);
        let cloud = make_test_cloud(&[[2.6, 0.0, 0.5]], 1.0);
        for angle in [0.0_f64, 30.0, 90.0, -150.0] {
            scene.clear();
            scene.ingest_cloud([0.0, 0.0, z], &cloud, 1.0, 1.0);
            let p = [0.0, 0.8 * voxel, z];
            let (s, c) = angle.to_radians().sin_cos();
            let cmd = LtNavTwist { vx: 0.5 * c, vy: 0.5 * s, wz: 0.0 };
            for k in 0..12 {
                scene.record_proprioceptive_feedback(p, 0.0, cmd, false, 1.0 + k as f64 * 0.05);
            }
            assert!(!scene.virtual_barrier_points().is_empty());
            scene.with_grid_view(p, 0.0, &fence, true, |view| {
                let g = view.unwrap();
                let free = |d| g.escape_clear_supported(p, 0.0, [p[0] + c * d, p[1] + s * d, z], z);
                assert!(free(-0.25), "self-blocked at {angle} degrees, {size:?}");
                assert!(!free(0.25), "missed contact at {angle} degrees, {size:?}");
            });
        }
    }
}

#[test]
fn contact_blocks_short_retry() {
    let cfg = NavdConfig {
        turn_half_extents_m: Some([0.43, 0.205]),
        collision_cylinder_radius_m: 0.25,
        collision_cylinder_offset_m: 0.19,
        obstacle_voxel_size_m: 0.05,
        sensor_offset_z_m: 0.35,
        ..Default::default()
    };
    let mut scene = ObstacleScene3D::new(&cfg);
    let p = [0.0135, 0.0265, 0.35];
    let cloud = make_test_cloud(&[[2.6, 0.0, 0.5]], 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);
    let (s, c) = (-105.0_f64).to_radians().sin_cos();
    let cmd = LtNavTwist { vx: 0.5 * c, vy: 0.5 * s, wz: 0.0 };
    for k in 0..12 {
        scene.record_proprioceptive_feedback(p, 0.0, cmd, false, 1.0 + k as f64 * 0.05);
    }
    let drive = cfg.mppi_config(cfg.goal_reached_m, None).actuator;
    let [x, y, _] = drive.effective_twist([cmd.vx, cmd.vy, 0.0]);
    let d = x.hypot(y);
    let fence = GeofenceStore::new(None);
    scene.with_grid_view(p, 0.0, &fence, true, |v| {
        let grid = v.unwrap();
        let can_move = |m| grid.escape_clear_supported(
            p, 0.0, [p[0] + m * x / d, p[1] + m * y / d, p[2]], p[2],
        );
        assert!(can_move(-0.25));
        assert!(!can_move(0.12));
    });
}

#[test]
fn glass_expires_on_ground_scans() {
    let mut cfg = NavdConfig::default();
    cfg.sensor_offset_z_m = 0.45;
    let mut scene = ObstacleScene3D::new(&cfg);
    let fence = GeofenceStore::new(None);
    let origin = [0.0, 0.0, 0.45];
    let mut points = Vec::new();
    for i in -18..=18 {
        let y = i as f32 * 0.05;
        points.extend([[2.0, y, 0.08], [2.0, y, 2.05], [4.2, y * 2.1, 0.65]]);
    }
    for t in [1.0, 1.1] {
        scene.ingest_cloud(origin, &make_test_cloud(&points, t), t, t);
    }
    let blocked = |scene: &mut ObstacleScene3D| {
        scene.with_grid_view(origin, 0.0, &fence, true, |v| {
            !v.unwrap().pose_clear([2.0, 0.0, 0.45], 0.0)
        })
    };
    assert_eq!(scene.specular_glass_plane_count(), 1);
    assert!(blocked(&mut scene));

    // A valid ground-only scan has no returns in the detector's height bands.
    for t in [20.0, 22.0] {
        scene.ingest_cloud(origin, &make_test_cloud(&[[1.0, 0.0, 0.0]], t), t, t);
        assert_eq!(scene.specular_glass_plane_count(), usize::from(t == 20.0));
        assert_eq!(blocked(&mut scene), t == 20.0);
    }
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
                stamp: msg::Time {
                    sec: stamp_s.floor() as i32,
                    nanosec: (stamp_s.fract() * 1e9).round() as u32,
                },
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
    scene.ingest_cloud([0.0, 0.0, 0.45], &cloud1, 1.05, 1.05);
    assert_eq!(scene.specular_glass_plane_count(), 0, "duplicate cloud");
    scene.ingest_cloud([0.0, 0.0, 0.45], &cloud2, 1.1, 1.1);
    assert!(scene.specular_glass_plane_count() >= 1, "glass wall must confirm in 2 scans");
    let blocked_glass = scene.with_grid_view([0.5, 0.0, 0.45], 0.0, &geofence, true, |v| {
        !v.unwrap().pose_clear([2.45, 0.0, 0.45], 0.0)
    });
    assert!(blocked_glass, "confirmed specular glass must block pose_clear on glass plane");
    // The pane lies on a voxel face. The front cylinder reaches 5 mm into it.
    let touch_x = 2.5 - cfg.collision_cylinder_offset_m - cfg.collision_cylinder_radius_m + 0.005;
    scene.with_grid_view([0.5, 0.0, 0.45], 0.0, &geofence, true, |v| {
        let view = v.unwrap();
        assert!(!view.pose_clear([touch_x, 0.0, 0.45], 0.0));
        assert!(view.pose_clear([touch_x - 0.15, 0.0, 0.45], 0.0));
    });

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

    let mut live = AsyncObstacleScene::new(&cfg);
    let mut peaks = |c: msg::PointCloud2, t: f64| {
        live.submit_cloud_transformed([0.0, 0.0, 0.45], c, None, None, t, t);
        let end = std::time::Instant::now() + Duration::from_secs(2);
        while std::time::Instant::now() < end && live.last_cloud_mono_s() != Some(t) {
            live.poll_snapshot();
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(live.last_cloud_mono_s(), Some(t));
        live.lidar_peak_points()
    };
    let count = peaks(cloud1, 1.0);
    assert!(count.is_some_and(|n| n > 0));
    assert_eq!(peaks(make_xyzi_cloud(&oblique_pts, 1.0), 1.05), count);
    assert_eq!(peaks(make_xyzi_cloud(&oblique_pts, 1.1), 1.1), Some(0));
    assert_eq!(peaks(make_test_cloud(&[[2.0, 0.0, 0.5]], 1.2), 1.2), None);

    // A forward-mounted scanner can cross the plane before the body center.
    for (t, x, present) in [(1.8, 2.23, true), (1.9, 2.6, false)] {
        let body = RigidTransform {
            tx: x, ty: 0.0, tz: 0.45, qx: 0.0, qy: 0.0, qz: 0.0, qw: 1.0, stamp_s: t,
        };
        scene.ingest_cloud_transformed(
            [x + 0.30, 0.0, 0.45], &make_test_cloud(&[[4.1, 0.0, 0.0]], t),
            Some(&body), None, t, t,
        );
        assert_eq!(scene.specular_glass_plane_count() > 0, present, "body x={x}");
    }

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
    let mut sem = msg::SemanticImage {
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
    sem.header.stamp.sec = 1;
    let masks = extract_glass_masks_from_semantic(&sem, 0);
    assert_eq!(masks.len(), 1);

    assert!(scene.submit_glass_frame(robot_pos, robot_yaw, cam, &sem, 0, 1.05, 1.05));
    scene.flush_plan_columns(robot_pos, 0.0, true, false);
    scene.poll_snapshot();
    assert_eq!(scene.glass_guard_plane_count(), 0, "single view must stay tentative");

    assert!(!scene.submit_glass_frame(robot_pos, robot_yaw, cam, &sem, 0, 1.15, 1.15));
    assert_eq!(scene.semantic_input(), Some((1.05, 1)));
    scene.poll_snapshot();
    assert_eq!(scene.glass_guard_plane_count(), 0, "replayed semantic image");

    sem.header.stamp.nanosec = 200_000_000;
    assert!(scene.submit_glass_frame(robot_pos, robot_yaw, cam, &sem, 0, 1.25, 1.25));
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

    // The semantic rig can have a wider FOV than the RGB-D CameraInfo.
    let mut wide = msg::SemanticImage {
        width: 64,
        height: 48,
        class_ids: vec![0; 64 * 48],
        metadata_json: r#"{"configuration":{"calibration_model":"pinhole",
            "calibration":{"width":64,"height":48,"fx_px":32,"fy_px":32,
            "cx_px":32,"cy_px":24}}}"#.to_owned(),
        ..Default::default()
    };
    for row in wide.class_ids.chunks_exact_mut(64).skip(17).take(13) {
        row[27..49].fill(7);
    }
    for n in 1..=2 {
        wide.header.stamp = msg::Time { sec: 30, nanosec: n * 100_000_000 };
        let t = 30.0 + n as f64 * 0.1;
        scene.submit_glass_frame(robot_pos, robot_yaw, cam.scaled_to(64, 48), &wide, 7, t, t);
        scene.flush_plan_columns(robot_pos, 0.0, true, false);
    }
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline && scene.glass_guard_plane_count() == 0 {
        scene.poll_snapshot();
        thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(scene.glass_guard_plane_count(), 1, "semantic camera calibration");

    // Stale LiDAR (> 0.50 s old) or post-clear empty scan must not confirm a glass plane.
    scene.clear();
    assert_eq!(scene.semantic_input(), None);
    assert_eq!(scene.lidar_peak_points(), None);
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

// Verifies: (1) NavScene::map_generation advances on overlay updates while ObstacleScene3D::generation
// preserves raw LiDAR generation; (2) duplicate sensor timestamps keep dynamic tracks alive using
// monotonic elapsed dt; (3) plan_local_detour never appends a colliding raw target endpoint.
#[test]
fn scene_overlay_gen_dup_ts_and_detour() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.08;
    cfg.sensor_offset_z_m = 0.45;
    let geofence = GeofenceStore::new(None);
    let mut scene = ObstacleScene3D::new(&cfg);

    // Build open corridor plus a solid wall block at x = [2.2, 2.5], y = [-0.4, 0.4].
    let mut pts = Vec::new();
    for iy in -5..=5 {
        for iz in 2..=8 {
            pts.push([2.30_f32, iy as f32 * 0.08, iz as f32 * 0.10]);
        }
    }
    let c0 = make_test_cloud(&pts, 1.0);
    scene.ingest_cloud([0.0, 0.0, 0.45], &c0, 1.0, 1.0);
    let lidar_gen = scene.generation();
    let map_gen_before = NavScene::map_generation(&scene);

    // 1) Proprioceptive barrier injection leaves raw LiDAR generation untouched but bumps
    //    `NavScene::map_generation()` so `LocalEsdf3d` rebuilds immediately.
    let fwd = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    for k in 0..25 {
        if scene.record_proprioceptive_feedback([0.0, 0.0, 0.45], 0.0, fwd, false, 1.2 + k as f64 * 0.02) {
            break;
        }
    }
    assert_eq!(scene.generation(), lidar_gen);
    assert_ne!(
        NavScene::map_generation(&scene),
        map_gen_before,
        "NavScene::map_generation must advance when overlay barrier changes"
    );

    // 2) plan_local_detour toward a wall-occupied target must not append the colliding target.
    let mut detour_scene = ObstacleScene3D::new(&cfg);
    detour_scene.ingest_cloud([0.0, 0.0, 0.45], &c0, 1.0, 1.0);
    if let Some(path) = detour_scene.plan_local_detour([0.0, 0.0, 0.45], 0.0, [2.30, 0.0, 0.45], &geofence) {
        let end = *path.last().unwrap();
        let end_clear = detour_scene.with_grid_view([0.0, 0.0, 0.45], 0.0, &geofence, false, |v| {
            v.unwrap().pose_clear(end, 0.0)
        });
        assert!(end_clear, "detour must not append colliding raw target {end:?}");
    }

    // 3) Duplicate LiDAR header timestamp must advance MotionLayer by monotonic elapsed dt instead
    //    of +1 ms so confirmed dynamic tracks are not wiped by a bogus >2.5 m/s velocity spike.
    let mut dyn_scene = ObstacleScene3D::new(&cfg);
    let mut bg = Vec::new();
    for iy in -12..=12 {
        for iz in 2..=8 {
            bg.push([4.8_f32, iy as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    for k in 0..3 {
        let t = 1.0 + k as f64 * 0.1;
        dyn_scene.ingest_cloud([0.0, 0.0, 0.45], &make_test_cloud(&bg, t), t, t);
    }
    let actor_cloud = |cx: f32, hdr_t: f64| {
        let mut p = bg.clone();
        for dx in [-0.08_f32, 0.0, 0.08] {
            for dy in [-0.08_f32, 0.0, 0.08] {
                for dz in [0.30_f32, 0.46, 0.62] {
                    p.push([cx + dx, dy, dz]);
                }
            }
        }
        make_test_cloud(&p, hdr_t)
    };
    let mut mono = 1.4;
    let mut cx = 3.8_f32;
    for _ in 0..8 {
        dyn_scene.ingest_cloud([0.0, 0.0, 0.45], &actor_cloud(cx, mono), mono, mono);
        cx -= 0.08;
        mono += 0.10;
    }
    assert!(dyn_scene.dynamic_cluster_count() >= 1, "actor must confirm before dup stamp");
    // Repeat the previous header timestamp (`mono - 0.10`) while real `mono` advances by +0.10 s.
    dyn_scene.ingest_cloud([0.0, 0.0, 0.45], &actor_cloud(cx, mono - 0.10), mono, mono);
    assert!(
        dyn_scene.dynamic_cluster_count() >= 1,
        "duplicate LiDAR header stamp must not wipe confirmed dynamic tracks"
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

    let mut far_wall = Vec::new();
    for iy in -4..=4 {
        for iz in 2..=6 {
            far_wall.push([3.5_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
        }
    }
    for (idx, t) in [0.1, 0.2, 0.3, 0.4].iter().enumerate() {
        let cloud = make_test_cloud(&far_wall, *t);
        scene.ingest_cloud(origin, &cloud, *t, 0.1 * (idx as f64 + 1.0));
    }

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
        let cloud = make_test_cloud(&cluster_pts(*cx), t);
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
fn blocked_forward_allows_inplace_turn() {
    let cfg = NavdConfig::default();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let pos = [0.017, 0.027, 0.45];
    let mut cloud_pts = Vec::new();
    // Provide flat ground support under the robot so 3D surface classification succeeds.
    for ix in -20..=20 {
        for iy in -20..=20 {
            cloud_pts.push([(ix as f32 + 0.5) * 0.05, (iy as f32 + 0.5) * 0.05, 0.0]);
        }
    }
    // Barrier hugging just outside the robot's 360-deg OBB circumradius (`hypot(0.455, 0.305) = 0.548 m`)
    // directly ahead of the robot: blocks every forward/arcing scale down to min_motion_speed_mps
    // while keeping pure in-place rotation physically collision-free.
    for &(x, y) in &[
        (0.475_f32, -0.275_f32),
        (0.525_f32, -0.225_f32),
        (0.575_f32, -0.175_f32),
        (0.575_f32, -0.125_f32),
        (0.575_f32, -0.075_f32),
        (0.575_f32, -0.025_f32),
        (0.575_f32, 0.025_f32),
        (0.575_f32, 0.075_f32),
        (0.575_f32, 0.125_f32),
        (0.575_f32, 0.175_f32),
        (0.575_f32, 0.225_f32),
        (0.575_f32, 0.275_f32),
        (0.575_f32, 0.325_f32),
    ] {
        for iz in 6..=14 {
            cloud_pts.push([x, y, iz as f32 * 0.05]);
        }
    }
    let cloud = make_test_cloud(&cloud_pts, 1.0);
    scene.ingest_cloud(pos, &cloud, 1.0, 1.0);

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
        Some((pos, 0.0)),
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

    let mut prime_pts = static_wall();
    for iy in -3..=3 {
        for iz in 2..=6 {
            prime_pts.push([4.0_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
        }
    }
    for (idx, t) in [0.1, 0.2, 0.3, 0.4].iter().enumerate() {
        let cloud = make_test_cloud(&prime_pts, *t);
        scene.ingest_cloud(origin, &cloud, *t, 0.1 * (idx as f64 + 1.0));
    }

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
        let cloud = make_test_cloud(&pts, t);
        scene.ingest_cloud(origin, &cloud, t, t);
    }

    assert!(scene.dynamic_cluster_count() >= 1, "expected confirmed dynamic cluster");
    assert!(scene.predicted_volume_count() >= 1, "expected predicted volumes for confirmed cluster");

    let (vacated_clear, current_clear, wall_clear) =
        scene.with_grid_view(origin, 0.0, &geofence, false, |view| {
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
        for ix in 0..=24 {
            let x = 40.2 + (ix as f32) * 0.10;
            for &y in &[8.8_f32, 9.6, 10.6, 12.0, 14.0] {
                pts.push([x, y, 0.0]);
            }
        }
        pts
    };

    for (idx, t) in [1.2, 1.4, 1.6, 1.8].iter().enumerate() {
        let cloud = make_test_cloud(&static_bg(), *t);
        scene.ingest_cloud_transformed(
            origin,
            &cloud,
            Some(&map_body),
            None,
            *t,
            1.2 + 0.2 * (idx as f64),
        );
    }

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
        let cloud = make_test_cloud(&pts, t);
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

    let (vacated_clear, current_clear, wall_clear) =
        scene.with_grid_view([42.0, 6.0, 0.44], yaw, &geofence, false, |view| {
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
    let cloud = make_test_cloud(
        &[
            [self_hit[0] as f32, self_hit[1] as f32, self_hit[2] as f32],
            [ext_hit[0] as f32, ext_hit[1] as f32, ext_hit[2] as f32],
        ],
        15.0,
    );
    scene.ingest_cloud_transformed(origin, &cloud, Some(&map_body), None, 15.0, 15.0);

    assert!(scene.occupied_cells() >= 1, "external obstacle should remain occupied");
    let (pose_ok, ext_ok) =
        scene.with_grid_view([10.51, 7.50, 0.44], 0.0, &geofence, false, |view| {
            let g = view.expect("grid view");
            (
                g.pose_clear([10.51, 7.50, 0.44], 0.0),
                g.pose_clear([ext_hit[0], ext_hit[1], 0.44], 0.0),
            )
        });
    assert!(pose_ok, "robot pose should remain clear of under-chassis self-hit");
    assert!(!ext_ok, "external obstacle near robot must still block");
}

// ObstacleScene3D cross-checks MotionLayer against persistent LocalObstacleMap L_MAX so a low
// static barrier never fires dynamic predictions while a real moving pedestrian still predicts.
#[test]
fn scene_rejects_persistent_static_keeps_mover() {
    let cfg = NavdConfig::default();
    let origin = [0.0, 0.0, 0.50];
    let mut scene = ObstacleScene3D::new(&cfg);
    // Warm up a static low barrier along x = 1.4..2.2, y = -0.15..0.15, z = 0.20..0.38 so
    // LocalObstacleMap saturates to L_MAX while free air at y = 0.50..1.40 is ray-cleared.
    let mut warmup = Vec::new();
    for ix in 0..17 {
        let x = 1.4 + ix as f32 * 0.05;
        for iy in -3..=3 {
            let y = iy as f32 * 0.05;
            for iz in 0..4 {
                warmup.push([x, y, 0.20 + iz as f32 * 0.05]);
            }
        }
    }
    for iy in 6..=56 {
        let y = iy as f32 * 0.05;
        for iz in 0..=24 {
            let z = 0.08 + iz as f32 * 0.08;
            warmup.push([4.2, y, z]);
        }
    }
    for k in 0..4 {
        let t = 1.0 + k as f64 * 0.2;
        let cloud = make_test_cloud(&warmup, t);
        scene.ingest_cloud_transformed(origin, &cloud, None, None, t, t);
    }

    // Confirm barrier sits at saturated L_MAX in LocalObstacleMap.
    assert!(scene.is_saturated_static_near(1.8, 0.0, 0.25));

    // Wait 0.6 s (> MotionLayer 0.45 s decay_s) and sweep 1 stray ray across the barrier
    // (1 miss leaves LocalObstacleMap >= L_OCC_EXIT, then re-hit saturates L_MAX again, while
    // MotionLayer erased the Static barrier and saw free air -> only L_MAX check kills phantom).
    let mut stray = Vec::new();
    for iy in -3..=3 {
        stray.push([4.2, iy as f32 * 0.05, 0.28]);
    }
    let stray_cloud = make_test_cloud(&stray, 2.2);
    scene.ingest_cloud_transformed(origin, &stray_cloud, None, None, 2.2, 2.2);
    // Re-saturate the static barrier once so L_MAX holds across x = 1.4..2.2, then slide a patch.
    let resat = make_test_cloud(&warmup, 2.3);
    scene.ingest_cloud_transformed(origin, &resat, None, None, 2.3, 2.3);
    for (k, &bx) in [1.45_f32, 1.65, 1.85, 2.05].iter().enumerate() {
        let t = 2.4 + k as f64 * 0.2;
        let mut patch = Vec::new();
        for dx in -2..=2 {
            for dy in -2..=2 {
                for iz in 0..4 {
                    patch.push([bx + dx as f32 * 0.05, dy as f32 * 0.05, 0.20 + iz as f32 * 0.05]);
                }
            }
        }
        let cloud = make_test_cloud(&patch, t);
        scene.ingest_cloud_transformed(origin, &cloud, None, None, t, t);
        assert_eq!(
            scene.predicted_volume_count(),
            0,
            "sliding patch over persistent static low barrier must not predict at step {k}"
        );
    }

    // Real pedestrian walking across y = 0.70 -> 1.15 enters known-free air and must predict.
    for (k, &py) in [0.70_f32, 0.85, 1.00, 1.15].iter().enumerate() {
        let t = 3.2 + k as f64 * 0.2;
        let mut pts = Vec::new();
        for dx in -2..=2 {
            for dy in -2..=2 {
                for iz in 3..=12 {
                    pts.push([2.2 + dx as f32 * 0.06, py + dy as f32 * 0.06, iz as f32 * 0.08]);
                }
            }
        }
        let cloud = make_test_cloud(&pts, t);
        scene.ingest_cloud_transformed(origin, &cloud, None, None, t, t);
    }
    assert_eq!(
        scene.predicted_volume_count(),
        1,
        "real pedestrian moving through free air must still predict"
    );
}

// Verify sensor timestamp pairing has no 5 s clock-domain cliff, raw depth inherits
// CameraInfo.depth_scale even when depth occupancy is off, and SemanticImage never
// overwrites a pending real glass_observation_v1 job.
#[test]
fn glass_sensor_pairing_scale_and_slot_priority() {
    use crate::depth_supplement::{DepthFrame, DepthIntrinsics};
    use crate::glass_guard::{CameraModel2d, GlassMask2d};
    use crate::navd::scene::pair_sensor_fresh;

    // Same-domain skew > max_skew_s must fail at BOTH 4.9 s and 5.1 s (no 5 s cliff).
    assert!(!pair_sensor_fresh(Some(10.0), Some(14.9), Some(1.0), 1.05, None, 0.25));
    assert!(!pair_sensor_fresh(Some(10.0), Some(15.1), Some(1.0), 1.05, None, 0.25));
    // Replayed cache with matching old stamps but stale mono receipt must fail.
    assert!(!pair_sensor_fresh(Some(10.0), Some(10.0), Some(1.0), 11.0, None, 0.25));
    // Valid inference delay (0.20 s) with matching source stamps succeeds.
    assert!(pair_sensor_fresh(Some(12.50), Some(12.50), Some(1.0), 1.20, None, 0.25));
    // Cross-domain Unix wall clock + boot clock requires both wall freshness and mono proximity.
    assert!(pair_sensor_fresh(
        Some(1_750_000_010.0),
        Some(42.3),
        Some(1.0),
        1.10,
        Some(1_750_000_010.12),
        0.25
    ));
    assert!(!pair_sensor_fresh(
        Some(1_750_000_004.0),
        Some(42.3),
        Some(1.0),
        1.10,
        Some(1_750_000_010.12),
        0.25
    ));
    assert!(!pair_sensor_fresh(
        Some(1_750_000_010.0),
        Some(42.3),
        Some(1.0),
        1.10,
        None,
        0.25
    ));

    // P1-03: CameraInfo.depth_scale = 0.00025 must apply to GlassGuard even with feed_occupancy=false.
    // Raw value 11200 * 0.00025 = 2.80 m (on-plane solid wall -> REJECTED), whereas stale fallback
    // 0.001 would turn 11200 into 11.2 m (far background -> false transparent!).
    let mut cfg = NavdConfig::default();
    cfg.glass_guard_enabled = true;
    cfg.depth_supplement.enabled = false;
    cfg.depth_supplement.depth_scale = 0.001;
    let mut scene = ObstacleScene3D::new(&cfg);
    let cam = CameraModel2d::default();
    let robot_pos = [0.0, 0.0, 0.45];
    let p0 = [2.8, 0.8];
    let p1 = [2.8, -0.8];
    let mut bottom = Vec::new();
    let (mut u_min, mut u_max, mut v_min, mut v_max) =
        (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for i in 0..=20 {
        let f = i as f64 / 20.0;
        let x = p0[0] + f * (p1[0] - p0[0]);
        let y = p0[1] + f * (p1[1] - p0[1]);
        let (ub, vb, _) = cam.project_world([x, y, 0.0], robot_pos, 0.0).unwrap();
        let (_, vt, _) = cam.project_world([x, y, 1.1], robot_pos, 0.0).unwrap();
        bottom.push((ub, vb));
        u_min = u_min.min(ub);
        u_max = u_max.max(ub);
        v_min = v_min.min(vt);
        v_max = v_max.max(vb);
    }
    let obs = crate::glass_guard::GlassInstanceObs {
        mask: GlassMask2d {
            u_min: u_min.clamp(0.0, 640.0),
            u_max: u_max.clamp(0.0, 640.0),
            v_min: v_min.clamp(0.0, 480.0),
            v_max: v_max.clamp(0.0, 480.0),
            confidence: 0.90,
        },
        bottom_edge_uv: bottom,
        mask_w: 0,
        mask_h: 0,
        mask_bits: Vec::new(),
        is_real_prediction: true,
    };
    let mut data = Vec::with_capacity(640 * 480 * 2);
    for _ in 0..(640 * 480) {
        data.extend_from_slice(&11200u16.to_le_bytes());
    }
    let depth_frame = DepthFrame {
        stamp_s: 12.496,
        width: 640,
        height: 480,
        step: 1280,
        encoding: "16UC1".to_owned(),
        data,
        source: "zenoh",
        inline_intrinsics: None,
    };
    let cam_info = DepthIntrinsics {
        width: 640,
        height: 480,
        fx: 520.0,
        fy: 520.0,
        cx: 320.0,
        cy: 240.0,
        depth_scale: 0.00025,
    };
    assert!(!scene.ingest_depth_frame_ex(&depth_frame, Some(&cam_info), None, false, 1.0));
    let mut floor_pts = Vec::new();
    for ix in 1..=8 {
        for iy in -4..=4 {
            floor_pts.push([ix as f32 * 0.4, iy as f32 * 0.35, 0.0]);
        }
    }
    let cloud = make_test_cloud(&floor_pts, 12.50);
    scene.ingest_cloud_transformed(robot_pos, &cloud, None, None, 12.50, 1.02);
    scene.ingest_glass_instances_latest_scan(
        robot_pos,
        0.0,
        &cam,
        &[obs],
        Some(12.50),
        Some(12.496),
        None,
        1.05,
    );
    assert_eq!(scene.glass_guard_plane_count(), 0);
    assert!(
        scene.glass_caution_zones().is_empty(),
        "0.00025 depth_scale turns raw 11200 into 2.80 m on-plane opaque wall, rejecting false glass"
    );
}

// Single quiet odometry sample followed by a 500 ms dropout (and a resumed sample after the gap)
// must never falsely satisfy physical_settled.
#[test]
fn settled_rejects_odom_stall() {
    let mut ev = StopEvidence::default();
    let driver_zero = msg::DriverControlState {
        connected: true,
        ready: true,
        motors_enabled: true,
        zero_output: true,
        lease_valid: false,
        accepted_sequence: 5,
        ..Default::default()
    };
    ev.on_stop_requested("req-stall");
    ev.on_cmd_published(true);
    ev.on_driver_state(&driver_zero, 1.0);
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.0);

    // 500 ms later with fresh driver state and odom_max_age_s=1.5, no new odom arrived -> not settled.
    ev.on_driver_state(&driver_zero, 1.5);
    let (settled, reason, dur) = ev.physical_settled(true, true, 1.5, 1.0, 1.5);
    assert!(!settled, "single quiet odom + 500 ms stall must not settle");
    assert_eq!(reason, "settling_hold_pending");
    assert_eq!(dur, 0.0);

    // A quiet sample arriving after a >0.35 s gap resets quiet_since_s instead of bridging the stall.
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.5);
    let (settled, reason, dur) = ev.physical_settled(true, true, 1.5, 1.0, 1.5);
    assert!(!settled, "sample after >0.35 s odom gap must restart hold timer");
    assert_eq!(reason, "settling_hold_pending");
    assert_eq!(dur, 0.0);

    // Continuous quiet samples spanning >= 0.40 s settle cleanly.
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.75);
    ev.on_odometry_twist([0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 1.95);
    ev.on_driver_state(&driver_zero, 1.95);
    let (settled, reason, dur) = ev.physical_settled(true, true, 1.95, 1.0, 1.5);
    assert!(settled);
    assert_eq!(reason, "physical_settled");
    assert!(dur >= SETTLED_HOLD_DURATION_S);
}

// HOLD heartbeat arriving after lease_deadline_s must expire authority and reject renewal instead
// of reviving the expired lease, even if evaluate() has not run yet.
#[test]
fn hold_after_expiry_rejected() {
    let mut auth = OperatorAuthority::default();
    let claim = msg::OperatorMotionControl {
        source_id: "arm:supervisor".into(),
        source_epoch: 1,
        source_sequence: 1,
        request_id: "arm-claim-1".into(),
        action: enums::OperatorMotionAction::CLAIM,
        lease_ttl_ms: 2_000,
        ..Default::default()
    };
    let ack = auth.handle_control(
        &claim,
        10.0,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        0,
    );
    assert!(ack.accepted);
    assert!((auth.lease_deadline_s - 12.0).abs() < 1e-6);

    let hold = msg::OperatorMotionControl {
        source_sequence: 2,
        request_id: "arm-hold-2".into(),
        action: enums::OperatorMotionAction::HOLD,
        lease_ttl_ms: 2_000,
        ..claim.clone()
    };
    let ack = auth.handle_control(
        &hold,
        10.5,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        1,
    );
    assert!(ack.accepted);
    assert_eq!(ack.reason, "holding");
    assert!((auth.lease_deadline_s - 12.5).abs() < 1e-6);

    // Jump directly past lease_deadline_s (12.5) without calling evaluate(): heartbeat HOLD is rejected.
    let late_hold = msg::OperatorMotionControl {
        source_sequence: 3,
        request_id: "arm-hold-3".into(),
        action: enums::OperatorMotionAction::HOLD,
        lease_ttl_ms: 30_000,
        ..claim.clone()
    };
    let ack = auth.handle_control(
        &late_hold,
        13.0,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        2,
    );
    assert!(!ack.accepted, "expired lease must reject HOLD renewal");
    assert_eq!(ack.reason, "lease_expired");
    assert!(!auth.has_authority && !auth.holding);
    assert!(auth.lease_deadline_s <= 12.5 + 1e-6);
    assert!(auth.evaluate(13.0).is_none());

    // Zero-TTL stop HOLD after expiry stays idempotent without reviving authority.
    let stop_hold = msg::OperatorMotionControl {
        source_sequence: 4,
        request_id: "arm-hold-stop".into(),
        action: enums::OperatorMotionAction::HOLD,
        lease_ttl_ms: 0,
        ..claim
    };
    let ack = auth.handle_control(
        &stop_hold,
        13.1,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        3,
    );
    assert!(ack.accepted);
    assert_eq!(ack.reason, "hold_no_motion");
    assert!(!auth.has_authority && !auth.holding);
}

// Mapless uphill goal exceeding local 3D rolling-map Z bounds (-1 out-of-bounds) must stop
// lookahead without falsely reporting blocked, while an in-bounds ramp obstacle still blocks.
#[test]
fn uphill_oob_path_not_blocked() {
    let mut cfg = NavdConfig::default();
    cfg.sensor_offset_z_m = 0.45;
    cfg.octo_options.support_height_m = 0.45;
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);

    let robot_pos = [0.0, 0.0, 0.45];
    let body_tf = RigidTransform {
        tx: 0.0,
        ty: 0.0,
        tz: 0.45,
        qx: 0.0,
        qy: 0.0,
        qz: 0.0,
        qw: 1.0,
        stamp_s: 1.0,
    };
    // Flat start pad leading into a smooth 30-deg uphill ramp along +X (matching CL4_dry_ramp30).
    let tan30 = 30.0_f32.to_radians().tan();
    let mut ramp_pts = Vec::new();
    for ix in -12..=70 {
        let x = ix as f32 * 0.05;
        let z = (x - 0.60).max(0.0) * tan30;
        for iy in -16..=16 {
            let y = iy as f32 * 0.05;
            ramp_pts.push([x, y, z]);
        }
    }
    let cloud = make_test_cloud(&ramp_pts, 1.0);
    scene.ingest_cloud_transformed(robot_pos, &cloud, Some(&body_tf), None, 1.0, 1.0);

    // Goal climbs the 30-deg ramp to z = 2.75 m, exiting the +/-1.5 m local Z rolling box.
    let uphill_path = [[0.0, 0.0, 0.45], [0.6, 0.0, 0.45], [4.6, 0.0, 2.75]];
    let seg_pitch = (2.75_f64 - 0.45).atan2(4.0);
    let goal_occ = scene.with_grid_view(robot_pos, 0.0, &geofence, false, |view| {
        view.unwrap()
            .surface_cylinder_occupancy_pitched([4.6, 0.0, 2.75], 0.0, seg_pitch, 0.45)
    });
    assert_eq!(goal_occ, -1, "test setup: uphill goal must lie outside local rolling Z bounds");
    assert!(
        !scene.path_segment_blocked(robot_pos, 0.0, &uphill_path, 0, 5.0, &geofence),
        "out-of-bounds uphill goal (-1) must not report path_blocked"
    );

    // Flat segment exiting local XY bounds along -X must also stop lookahead without false block.
    let flat_far = [[0.0, 0.0, 0.45], [-12.0, 0.0, 0.45]];
    assert!(
        !scene.path_segment_blocked(robot_pos, std::f64::consts::PI, &flat_far, 0, 12.0, &geofence),
        "out-of-bounds flat goal (-1) must not report path_blocked"
    );

    // A real wall standing on the in-bounds section of the ramp must still block.
    let mut blocked_pts = ramp_pts;
    let wall_x = 1.6_f32;
    let wall_base = (wall_x - 0.60) * tan30;
    for iy in -8..=8 {
        for iz in 4..=14 {
            blocked_pts.push([wall_x, iy as f32 * 0.05, wall_base + iz as f32 * 0.05]);
        }
    }
    let wall_cloud = make_test_cloud(&blocked_pts, 1.2);
    scene.ingest_cloud_transformed(robot_pos, &wall_cloud, Some(&body_tf), None, 1.2, 1.2);
    assert!(
        scene.path_segment_blocked(robot_pos, 0.0, &uphill_path, 0, 5.0, &geofence),
        "real obstacle on in-bounds ramp segment must still report blocked"
    );
}

// 20-deg lateral camber (roll=20 deg, pitch=0) must suppress phantom proprioceptive glass walls,
// while flat-ground blocked stall still injects a virtual barrier.
#[test]
fn camber_roll_suppresses_barrier() {
    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.08;
    cfg.sensor_offset_z_m = 0.45;
    let mut scene = ObstacleScene3D::new(&cfg);
    let pos = [0.0, 0.0, 0.45];
    let cmd = LtNavTwist { vx: 0.55, vy: 0.0, wz: 0.0 };
    let far_cloud = make_test_cloud(&[[4.5, 0.0, 0.5]], 1.0);

    // 20-deg lateral camber about +X (`roll = 20 deg`, `pitch = 0 deg`).
    let half_roll = 20.0_f64.to_radians() * 0.5;
    let camber_tf = RigidTransform {
        tx: pos[0],
        ty: pos[1],
        tz: pos[2],
        qx: half_roll.sin(),
        qy: 0.0,
        qz: 0.0,
        qw: half_roll.cos(),
        stamp_s: 1.0,
    };
    let p6 = camber_tf.to_pose6d();
    assert!((p6.roll.to_degrees() - 20.0).abs() < 0.1);
    assert!(p6.pitch.abs() < 1e-6);

    scene.ingest_cloud_transformed(pos, &far_cloud, Some(&camber_tf), None, 1.0, 1.0);
    for k in 0..30 {
        assert!(
            !scene.record_proprioceptive_feedback(pos, 0.0, cmd, false, 1.0 + k as f64 * 0.02),
            "20-deg lateral camber must suppress phantom barrier injection"
        );
    }
    assert_eq!(scene.virtual_barrier_inject_count(), 0);

    // Returning to flat ground (roll=0, pitch=0) preserves unobserved barrier detection.
    let flat_tf = RigidTransform {
        qx: 0.0,
        qw: 1.0,
        stamp_s: 2.0,
        ..camber_tf
    };
    scene.ingest_cloud_transformed(pos, &make_test_cloud(&[[4.5, 0.0, 0.5]], 2.0), Some(&flat_tf), None, 2.0, 2.0);
    let mut injected = false;
    for k in 0..30 {
        if scene.record_proprioceptive_feedback(pos, 0.0, cmd, false, 2.0 + k as f64 * 0.02) {
            injected = true;
            break;
        }
    }
    assert!(injected, "flat-ground blocked stall must still inject virtual barrier");
    assert_eq!(scene.virtual_barrier_inject_count(), 1);
}

// Codex R2 P1-R2-06: When LocalSurfaceClassifier fails (bfs_reached == 0) on a populated map
// (walls present, no ground seed under robot), keep surface layers active with all-zero support
// and raw measured obstacles so MPPI UnobsRun and SCAN full-body braking stay engaged.
#[test]
fn classify_fail_keeps_unobs_layers() {
    use lingtu_nav_core::scan_grid::SupportQuery;

    let mut cfg = NavdConfig::default();
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.sensor_offset_z_m = 0.45;
    let geofence = GeofenceStore::new(None);
    let robot_pos = [0.0, 0.0, 0.45];

    // Empty / uninitialized grid must still keep surface layers disabled.
    let mut empty_scene = ObstacleScene3D::new(&cfg);
    empty_scene.with_grid_view(robot_pos, 0.0, &geofence, false, |view| {
        let v = view.expect("empty grid view");
        assert!(!v.has_surface_layers(), "unpopulated grid must not enable surface layers");
    });

    // Pure obstacle-only wall cloud (no prior ground and no sub-ground void evidence) falls back
    // cleanly to 3D obstacle collision instead of fabricating an impassable zero-support void.
    let mut wall_only_scene = ObstacleScene3D::new(&cfg);
    let mut wall_pts = Vec::new();
    for iy in -12..=12 {
        for iz in 8..=24 {
            wall_pts.push([1.20_f32, iy as f32 * 0.05, iz as f32 * 0.05]);
        }
    }
    let wall_cloud = make_test_cloud(&wall_pts, 1.0);
    wall_only_scene.ingest_cloud(robot_pos, &wall_cloud, 1.0, 1.0);
    wall_only_scene.with_grid_view(robot_pos, 0.0, &geofence, false, |view| {
        let v = view.expect("wall-only grid view");
        assert!(
            !v.has_surface_layers(),
            "wall-only cloud without floor history or sub-ground void must fall back to 3D obstacle checks"
        );
    });

    // Populated map with vertical walls + sub-ground void returns (no ground seed near z = 0)
    // must keep surface layers active with empty support so MPPI and SCAN fail closed over the void.
    let mut scene = ObstacleScene3D::new(&cfg);
    let mut void_pts = wall_pts.clone();
    for ix in 46..=56 {
        for iy in -6..=6 {
            void_pts.push([ix as f32 * 0.05, iy as f32 * 0.05, -0.80]);
        }
    }
    let cloud = make_test_cloud(&void_pts, 1.0);
    scene.ingest_cloud(robot_pos, &cloud, 1.0, 1.0);
    assert!(scene.occupied_cells() > 0);

    scene.with_grid_view(robot_pos, 0.0, &geofence, false, |view| {
        let v = view.expect("void-with-wall grid view");
        assert!(
            v.has_surface_layers(),
            "failed classification with sub-ground void must keep surface layers active"
        );
        assert!(
            v.support_bits.iter().all(|&b| b == 0) && v.support_z_cols.iter().all(|&c| c == 0),
            "failed classification must produce all-zero support layer"
        );
        assert!(
            v.obstacle_bits.iter().any(|&b| b != 0),
            "failed classification must keep wall voxels in obstacle_bits"
        );
        assert_eq!(v.obstacle_bits, v.bits.measured);

        // Confirm directly that LocalSurfaceClassifier returns false (bfs_reached == 0).
        let (sx, sy, sz) = v.grid.dimensions();
        let mut clf = LocalSurfaceClassifier::default();
        let mut sup_chk = vec![0u8; v.bits.measured.len()];
        let mut obs_chk = vec![0u8; v.bits.measured.len()];
        let ok = clf.classify(
            sx as usize,
            sy as usize,
            sz as usize,
            v.grid.resolution(),
            v.grid.aabb_min(),
            v.bits.measured,
            v.known_free_bits,
            robot_pos,
            LocalSurfaceConfig::default(),
            &mut sup_chk,
            &mut obs_chk,
        );
        assert!(!ok, "test setup: void-with-wall scene must fail classification (bfs_reached == 0)");

        // Wall stays a real full-body obstacle, footing is Unobserved, and SCAN brakes forward drive.
        assert!(
            v.full_body_occupancy_3d([1.05, 0.0, 0.45], 0.0, 0.0, 0.0) > 0,
            "wall must remain occupied in full_body_occupancy_3d"
        );
        assert!(matches!(
            v.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.45, 0.0),
            SupportQuery::Unobserved
        ));
        assert!(
            v.braking_occupancy_pitched(
                robot_pos,
                0.0,
                0.0,
                cfg.octo_options.support_height_m,
                0.40,
                0.0,
                0.0,
                0.20,
                1.5,
                1.5,
            ) > 0,
            "SCAN full-body braking must block forward motion over zero-support void"
        );
    });
}
