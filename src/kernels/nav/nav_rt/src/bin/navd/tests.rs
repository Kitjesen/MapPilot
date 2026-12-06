use super::*;

#[test]
fn recovery_hint_uses_local_path() {
    let mut goal = ActiveGoal {
        task_id: "t1".to_owned(),
        request_id: "r1".to_owned(),
        goal_epoch: 1,
        plan_job_id: 1,
        goal_xyz: [0.0, 5.0, 0.0],
        goal_yaw: 0.0,
        align_terminal_yaw: false,
        acceptance_radius_m: 0.25,
        paused: false,
        planning: false,
        replan_in_flight: false,
        spline_dirty: false,
        from_inspection: false,
        reference_path: Vec::new(),
        reference_path_flat: Vec::new(),
        cancel_flag: Arc::new(AtomicBool::new(false)),
    };
    assert_eq!(recovery_goal_hint(&goal, [0.0, 0.0, 0.0]), [0.0, 5.0, 0.0]);

    goal.set_reference_path(vec![
        [0.0, 0.0, 0.0],
        [0.8, 0.0, 0.0],
        [1.6, 0.0, 0.0],
        [1.6, 5.0, 0.0],
        [0.0, 5.0, 0.0],
    ]);
    // Picks the >= 1.2 m local corridor waypoint ahead rather than final behind-wall goal.
    assert_eq!(recovery_goal_hint(&goal, [0.0, 0.0, 0.0]), [1.6, 0.0, 0.0]);
}

// Detects sloped stair segments inside the robot body window without triggering on flat landings.
#[test]
fn stair_override_detects_slope_band() {
    let route = flatten_path_xyz(&[
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.6, 0.0, 0.0],
        [2.6, 0.0, 0.25],
        [3.6, 0.0, 0.50],
        [4.2, 0.0, 0.65],
        [5.2, 0.0, 0.65],
        [6.0, 0.0, 0.65],
    ]);
    assert!(!ref_route_on_stair([0.4, 0.0, 0.0], &route), "flat lower landing must stay ordinary");
    assert!(ref_route_on_stair([2.8, 0.0, 0.30], &route), "mid-stair pose must enable stair override");
    assert!(!ref_route_on_stair([5.4, 0.0, 0.65], &route), "flat upper landing must stay ordinary");
}

// Autonomy/teleop_avoid gate requires fresh obstacle clouds; pure teleop bypasses it.
#[test]
fn gate_requires_fresh_cloud_except_manual_teleop() {
    let mut cfg = NavdConfig::default();
    cfg.control_mode = enums::NavigationControlMode::AUTONOMY;
    cfg.check_obstacle = true;
    cfg.cloud_max_age_s = 1.0;

    let mut rt = NavdRuntime::new(cfg);
    rt.pose = Some(([0.0, 0.0, 0.0], 0.0));
    rt.last_odom_frame_id = "map".to_owned();
    rt.last_odom_mono_s = 1.0;
    assert_eq!(rt.evaluate_gate(1.0), (false, "cloud_missing", false));

    let mut data = Vec::new();
    for ix in 0..4 {
        data.extend_from_slice(&(1.0 + ix as f32 * 0.1).to_le_bytes());
        data.extend_from_slice(&0.0_f32.to_le_bytes());
        data.extend_from_slice(&0.2_f32.to_le_bytes());
    }
    let cloud = msg::PointCloud2 {
        header: now_header("map"),
        height: 1,
        width: 4,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: 48,
        data,
        is_dense: true,
    };
    rt.scene
        .submit_cloud_transformed([0.0, 0.0, 0.3], cloud, None, None, 1.0, 1.0);
    let dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl && !rt.scene.poll_snapshot() {
        thread::sleep(Duration::from_millis(5));
    }
    assert!(rt.scene.cloud_count() >= 1);
    assert_eq!(rt.evaluate_gate(1.5), (true, "ready", false));

    rt.last_odom_mono_s = 3.0;
    assert_eq!(rt.evaluate_gate(3.0), (false, "cloud_stale", false));

    rt.control_mode = enums::NavigationControlMode::TELEOP;
    assert_eq!(rt.evaluate_gate(3.0), (true, "ready", false));
}

// Control loop health honors configured miss-ratio and P95 utilization thresholds.
#[test]
fn control_loop_health_flags_overrun_and_p95_util() {
    let cfg = NavdConfig::parse_args(&[
        "--control-loop-deadline-miss-ratio-limit".into(),
        "0.10".into(),
        "--control-loop-p95-utilization-limit".into(),
        "0.75".into(),
    ])
    .unwrap()
    .unwrap();
    assert!((cfg.control_loop_deadline_miss_ratio_limit - 0.10).abs() < 1e-9);
    assert!((cfg.control_loop_p95_utilization_limit - 0.75).abs() < 1e-9);

    let overruns_ok = vec![0.0; 40];
    let utils_high = vec![0.80; 40];
    let (healthy, reason, _, _, _, p95) =
        evaluate_control_loop_health(&overruns_ok, &utils_high, cfg.control_loop_deadline_miss_ratio_limit, cfg.control_loop_p95_utilization_limit);
    assert!(!healthy);
    assert_eq!(reason, "p95_utilization_high");
    assert!((p95 - 0.80).abs() < 1e-9);

    let mut overruns_high = vec![0.0; 35];
    overruns_high.extend(vec![2.5; 5]); // 5/40 = 0.125 > 0.10
    let (healthy2, reason2, cnt, _, ratio, _) = evaluate_control_loop_health(
        &overruns_high,
        &overruns_ok,
        cfg.control_loop_deadline_miss_ratio_limit,
        cfg.control_loop_p95_utilization_limit,
    );
    assert!(!healthy2);
    assert_eq!(reason2, "deadline_miss_ratio_high");
    assert_eq!(cnt, 5);
    assert!((ratio - 0.125).abs() < 1e-9);

    assert_eq!(summarize_loop_periods(&[]), (0.0, 0.0, 0.0));
    let mut periods = vec![10.0; 19];
    periods.push(24.0);
    let (last_ms, p95_ms, max_ms) = summarize_loop_periods(&periods);
    assert!((last_ms - 24.0).abs() < 1e-9);
    assert!((p95_ms - 10.0).abs() < 1e-9);
    assert!((max_ms - 24.0).abs() < 1e-9);
}

// Wrong-floor TooShort reply must clear an installed finished spline and record a
// failure so blockage escalation cannot be starved by back-to-back awaiting cycles.
#[test]
fn too_short_z_mismatch_clears_spline() {
    let cfg = NavdConfig::default();
    let mut rt = NavdRuntime::new(cfg);
    let spline = lingtu_nav_rt::scan_local::PlannedSpline {
        pos_controls: vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 2.0, 0.0, 0.0, 2.0, 0.0, 0.0],
        pos_cols: 4,
        pos_knots: vec![-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0],
        vel_controls: vec![0.0; 9],
        vel_cols: 3,
        vel_knots: vec![-1.0, -0.5, 0.0, 0.5, 1.0, 1.5],
        interval_s: 0.5,
        duration_s: 0.5,
        local_path: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
        local_target: [2.0, 0.0, 0.0],
        is_final_segment: true,
        rolling_target: false,
        goal_yaw: None,
        align_terminal_yaw: false,
        acceptance_radius_m: 0.25,
        height_tolerance_m: 0.75,
        total_length_m: 2.0,
        from_spline: false,
        submit_s: 0.0,
        detour_side: 0,
        departure_window: None,
    };
    let installed = rt.scan_local.install_spline(spline, 0.0).unwrap();
    assert_eq!(installed.len(), 2);
    assert!(rt.scan_local.has_trajectory());
    // Step past duration_s so the installed spline is genuinely finished.
    let _ = rt
        .scan_local
        .step([2.0, 0.0, 0.0], 0.0, [2.0, 0.0, 1.5], 1.0, &rt.cfg, None);
    assert!(rt.scan_local.is_finished());

    rt.pose = Some(([2.0, 0.0, 0.0], 0.0));
    rt.active_goal = Some(ActiveGoal {
        task_id: "t-z".to_owned(),
        request_id: "r-z".to_owned(),
        goal_epoch: 7,
        plan_job_id: 1,
        goal_xyz: [2.0, 0.0, 1.5],
        goal_yaw: 0.0,
        align_terminal_yaw: false,
        acceptance_radius_m: 0.25,
        paused: false,
        planning: false,
        replan_in_flight: false,
        spline_dirty: false,
        from_inspection: false,
        reference_path: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
        reference_path_flat: vec![0.0, 0.0, 0.0, 2.0, 0.0, 0.0],
        cancel_flag: Arc::new(AtomicBool::new(false)),
    });
    rt.scan_plan_in_flight = Some(11);
    rt.apply_scan_reply(
        lingtu_nav_rt::scan_local::ScanPlanReply {
            job_id: 11,
            goal_epoch: 7,
            outcome: ScanWorkerOutcome::TooShort,
            collision_hit: None,
        },
        1.0,
        None,
    );
    assert_eq!(rt.scan_plan_in_flight, None);
    assert!(!rt.scan_local.has_trajectory());
    assert_eq!(rt.last_local_reason, "goal_z_mismatch");
    assert_eq!(rt.scan_local.replan_failures(), 1);
    // A second TooShort reply without a trajectory must keep accumulating replan failures.
    rt.scan_plan_in_flight = Some(12);
    rt.apply_scan_reply(
        lingtu_nav_rt::scan_local::ScanPlanReply {
            job_id: 12,
            goal_epoch: 7,
            outcome: ScanWorkerOutcome::TooShort,
            collision_hit: None,
        },
        1.3,
        None,
    );
    assert_eq!(rt.scan_local.replan_failures(), 2);
}
