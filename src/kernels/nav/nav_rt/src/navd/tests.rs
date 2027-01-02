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
fn topo_defaults_align_with_global_settings() {
    let cfg = NavdConfig::default();
    assert_eq!(cfg.topo_options.max_step_height, 0.25);
    assert_eq!(cfg.topo_options.floor_change_penalty, 1.5);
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
    scene.submit_cloud_transformed_opts([0.0, 0.0, 0.3], cloud.clone(), None, None, 1.0, None, 1.0);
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
    scene.submit_cloud_transformed_opts([0.0, 0.0, 0.3], cloud.clone(), None, None, 2.0, None, 2.0);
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
    scene.submit_cloud_transformed_opts([0.0, 0.0, 0.3], cloud, None, None, 3.0, None, 3.0);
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
    scene.predictions.push(LtScanPrediction {
        start_x: 0.05,
        start_y: 0.52,
        end_x: 0.05,
        end_y: 0.44,
        radius: 0.45,
        min_z: 0.0,
        max_z: 1.0,
    });
    scene.last_prediction_mono_s = 10.0;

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
    scene.predictions[0] = LtScanPrediction {
        start_x: 0.05,
        start_y: 1.05,
        end_x: 0.05,
        end_y: 1.05,
        radius: 0.45,
        min_z: 0.0,
        max_z: 1.0,
    };
    fsm.record_blockage_at(&tid, Some([0.05, 1.05, 0.45]), Some(0.35), 1, pos, 0.30, 0.15, 10.05);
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

    // Brief DEGRADED within TRANSIENT_DEGRADED_GRACE_S stays operable after prior TRACKING,
    // and fails closed once sustained past the grace window.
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
        (true, "ready", true)
    );
    gate.on_health_json(
        r#"{"state":"DEGRADED","reason":"translation_jump_rejected","mode":"localization","map_loaded":true,"source_epoch":1,"map_frame_jump_sequence":1}"#,
        21.5,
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
            21.6,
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

fn make_test_depth_frame(w: u32, h: u32, dist_m: f64, stamp_s: f64) -> lingtu_nav_sensors::depth_supplement::DepthFrame {
    let raw = (dist_m * 1000.0).round() as u16;
    let mut data = Vec::with_capacity((w * h * 2) as usize);
    for _ in 0..(w * h) {
        data.extend_from_slice(&raw.to_le_bytes());
    }
    lingtu_nav_sensors::depth_supplement::DepthFrame {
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
            assert!(grid.has_surface_layers());
            for step in -8..=8 {
                let x = step as f64 * 0.1;
                assert!(
                    grid.pose_clear([x, 0., 0.39], 0.),
                    "expected clear translation at x={x}, edge={edge}, z={z}"
                );
            }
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
    use lingtu_nav_sensors::depth_supplement::DepthIntrinsics;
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
    use lingtu_nav_sensors::depth_supplement::DepthIntrinsics;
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
        scene.submit_cloud_transformed_opts([0.0, 0.0, 0.45], cloud, None, None, t, None, t);
        let deadline = std::time::Instant::now() + Duration::from_secs(2);
        while std::time::Instant::now() < deadline && scene.last_cloud_mono_s() != Some(t) {
            scene.poll_snapshot();
            thread::sleep(Duration::from_millis(2));
        }
        assert_eq!(scene.last_cloud_mono_s(), Some(t));
        scene.with_predicted_grid_view(p, 0.0, &fence, true, t, |view| {
            let v = view.unwrap();
            assert!(!v.escape_clear_supported(p, 0.0, [0.26, 0.0, 0.45], 0.45));
            v.pose_clear(p, 0.0)
        })
    };
    // The same 5 cm cell spans the bumper at x=0.568; sub-voxel hit bounds clear it on frame 1.
    assert!(check(&mut scene, 1.0, 0.592, false));
    assert!(check(&mut scene, 1.1, 0.592, false));
    // A return inside the actual footprint must still veto the initial overlap.
    assert!(!check(&mut scene, 1.2, 0.556, false));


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
        (0.451_f32, -0.251_f32),
        (0.501_f32, -0.201_f32),
        (0.551_f32, -0.175_f32),
        (0.551_f32, -0.125_f32),
        (0.551_f32, -0.075_f32),
        (0.551_f32, -0.025_f32),
        (0.551_f32, 0.025_f32),
        (0.551_f32, 0.075_f32),
        (0.551_f32, 0.125_f32),
        (0.551_f32, 0.175_f32),
        (0.551_f32, 0.225_f32),
        (0.551_f32, 0.275_f32),
        (0.551_f32, 0.325_f32),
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
fn active_route_flat_xyz_and_clear() {
    let mut route = ActiveRoute::default();
    assert!(!route.has_path());
    route.set_path(vec![[1.0, 2.0, 0.5], [3.0, 4.0, 0.5]]);
    assert!(route.has_path());
    assert_eq!(route.waypoints_flat_xyz(), vec![1.0, 2.0, 0.5, 3.0, 4.0, 0.5]);
    route.aligning_heading = true;
    route.last_heading_error_rad = 0.7;
    route.clear();
    assert!(!route.has_path());
    assert!(!route.aligning_heading);
    assert_eq!(route.last_heading_error_rad, 0.0);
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
    cfg.topo_options.support_height_m = 0.45;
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
    cfg.topo_options.support_height_m = 0.45;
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
    for k in 0..10 {
        let t = 1.0 + k as f64 * 0.1;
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
    cfg.topo_options.support_height_m = 0.45;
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
            .full_body_occupancy_3d([4.6, 0.0, 2.75], 0.0, seg_pitch, 0.0)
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

    // Empty / uninitialized grid skips legacy inflated packing with all-zero surface layers.
    let mut empty_scene = ObstacleScene3D::new(&cfg);
    empty_scene.with_grid_view(robot_pos, 0.0, &geofence, false, |view| {
        let v = view.expect("empty grid view");
        assert!(v.bits.inflated.is_empty(), "empty grid must skip legacy inflated packing");
        assert!(v.has_surface_layers(), "empty grid uses zeroed surface layers");
        assert!(
            v.support_bits.iter().all(|&b| b == 0) && v.obstacle_bits.iter().all(|&b| b == 0),
            "empty grid layers must be all-zero"
        );
        assert!(v.pose_clear(robot_pos, 0.0), "empty grid must stay clear");
    });

    // Pure obstacle-only wall cloud (no prior ground and no sub-ground void evidence)
    // still emits classified surface layers (sup = 0, obs = meas) so 3D full-body checks
    // catch the wall while flat footing stays Unobserved instead of fabricating a cliff void.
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
            v.has_surface_layers(),
            "non-empty floorless scan must still emit classified surface layers (sup=0, obs=meas)"
        );
        assert!(v.support_bits.iter().all(|&b| b == 0));
        assert_eq!(v.obstacle_bits, v.bits.measured);
        assert_eq!(v.full_body_occupancy_3d(robot_pos, 0.0, 0.0, 0.0), 0);
        assert!(v.full_body_occupancy_3d([1.05, 0.0, 0.45], 0.0, 0.0, 0.0) > 0);
        assert_eq!(
            v.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.45, 0.0),
            SupportQuery::Unobserved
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

        // Wall stays a real full-body obstacle, footing at origin is Unobserved, and SCAN brakes
        // both approaching the wall and crossing the confirmed known_free drop-off void.
        assert!(
            v.full_body_occupancy_3d([1.05, 0.0, 0.45], 0.0, 0.0, 0.0) > 0,
            "wall must remain occupied in full_body_occupancy_3d"
        );
        assert!(matches!(
            v.query_4wheel_support_pitched([0.0, 0.0], 0.0, 0.45, 0.0),
            SupportQuery::Unobserved
        ));
        assert!(
            v.braking_occupancy(
                [0.65, 0.0, 0.45],
                0.0,
                0.0,
                0.40,
                0.0,
                0.0,
                0.20,
                1.5,
                1.5,
            ) > 0,
            "SCAN full-body braking must still block wall approach when support is empty"
        );
        assert!(
            v.braking_occupancy(
                [1.80, 0.0, 0.45],
                0.0,
                0.0,
                0.40,
                0.0,
                0.0,
                0.20,
                1.5,
                1.5,
            ) > 0,
            "SCAN full-body braking must block confirmed known_free sub-ground void"
        );
    });
}

// Explicit lower_body_half_* must not inflate to turn_half_extents_m, upper_half_width_m must
// respect vehicle_width_m instead of twin-cylinder radius bloat, and upper_clearance_above_m
// must preserve Go2's 0.24 m envelope while keeping fallback formulas unchanged when unset.
#[test]
fn body_profile_explicit_bounds() {
    // Go2 physical envelope (length=0.76, width=0.31, hard_margin=0.05 -> turn=[0.43, 0.205]).
    let mut go2 = NavdConfig::default();
    go2.vehicle_width_m = 0.31;
    go2.collision_hard_margin_m = 0.05;
    go2.turn_half_extents_m = Some([0.43, 0.205]);
    go2.collision_cylinder_radius_m = 0.25;
    go2.collision_cylinder_offset_m = 0.19;
    go2.collision_clearance_below_m = 0.10;
    go2.collision_clearance_above_m = 0.24;
    go2.topo_options.support_height_m = 0.35;
    go2.lower_body_half_length_m = 0.38;
    go2.lower_body_half_width_m = 0.17;
    go2.wheelbase_half_length_m = 0.22;
    go2.track_half_width_m = 0.14;
    go2.max_step_height_m = 0.23;
    go2.max_climb_pitch_rad = 0.72;
    let bp_g = go2.body_profile_3d();
    assert!((bp_g.lower_half_length_m - 0.38).abs() < 1e-9);
    assert!((bp_g.lower_half_width_m - 0.17).abs() < 1e-9);
    assert!((bp_g.wheelbase_half_m - 0.22).abs() < 1e-9);
    assert!((bp_g.track_half_m - 0.14).abs() < 1e-9);
    assert!((bp_g.upper_half_width_m - 0.195).abs() < 1e-9);
    assert!((bp_g.upper_clearance_above_m - 0.24).abs() < 1e-9);
    assert!((bp_g.max_step_height_m - 0.23).abs() < 1e-9);
    assert!((bp_g.max_climb_pitch_rad - 0.72).abs() < 1e-9);
    assert_eq!(go2.mppi_config(0.25, None).rect_half_extents, Some([0.38, 0.17]));

    // Thunder V4 physical envelope (length=1.0, width=0.60, hard_margin=0.05 -> turn=[0.55, 0.35]).
    let mut th = NavdConfig::default();
    th.vehicle_width_m = 0.60;
    th.collision_hard_margin_m = 0.05;
    th.turn_half_extents_m = Some([0.55, 0.35]);
    th.collision_cylinder_radius_m = 0.31;
    th.collision_cylinder_offset_m = 0.17;
    th.collision_clearance_below_m = 0.05;
    th.collision_clearance_above_m = 0.35;
    th.topo_options.support_height_m = 0.39;
    th.lower_body_half_length_m = 0.50;
    th.lower_body_half_width_m = 0.31;
    th.wheelbase_half_length_m = 0.35;
    th.track_half_width_m = 0.23;
    th.max_step_height_m = 0.25;
    th.max_climb_pitch_rad = 0.65;
    let bp_t = th.body_profile_3d();
    assert!((bp_t.lower_half_length_m - 0.50).abs() < 1e-9);
    assert!((bp_t.lower_half_width_m - 0.31).abs() < 1e-9);
    assert!((bp_t.wheelbase_half_m - 0.35).abs() < 1e-9);
    assert!((bp_t.track_half_m - 0.23).abs() < 1e-9);
    assert!((bp_t.upper_half_width_m - 0.34).abs() < 1e-9);
    assert!((bp_t.upper_clearance_above_m - 0.35).abs() < 1e-9);
    assert!((bp_t.max_step_height_m - 0.25).abs() < 1e-9);
    assert!((bp_t.max_climb_pitch_rad - 0.65).abs() < 1e-9);
    assert_eq!(th.mppi_config(0.25, None).rect_half_extents, Some([0.50, 0.31]));

    // Unset lower_body_half_* preserves legacy turn_half_extents_m fallback unchanged.
    let mut fb = NavdConfig::default();
    fb.vehicle_width_m = 0.31;
    fb.collision_hard_margin_m = 0.05;
    fb.turn_half_extents_m = Some([0.43, 0.205]);
    fb.collision_cylinder_radius_m = 0.25;
    fb.collision_cylinder_offset_m = 0.19;
    let bp_f = fb.body_profile_3d();
    assert!((bp_f.lower_half_length_m - 0.44).abs() < 1e-9);
    assert!((bp_f.lower_half_width_m - 0.25).abs() < 1e-9);
    assert!((bp_f.upper_half_width_m - 0.25).abs() < 1e-9);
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
