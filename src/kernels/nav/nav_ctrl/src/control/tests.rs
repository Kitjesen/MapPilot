use super::*;

fn smoother_cfg() -> LtNavSmootherConfig {
    LtNavSmootherConfig {
        x: LtNavAxisLimits {
            minimum: -1.0,
            maximum: 1.0,
            acceleration: 1.0,
            deceleration: 2.0,
            deadband: 0.0,
        },
        y: LtNavAxisLimits {
            minimum: -0.5,
            maximum: 0.5,
            acceleration: 2.0,
            deceleration: 2.0,
            deadband: 0.0,
        },
        yaw: LtNavAxisLimits {
            minimum: -1.5,
            maximum: 1.5,
            acceleration: 2.0,
            deceleration: 3.0,
            deadband: 0.0,
        },
        feedback_mode: LT_NAV_FEEDBACK_OPEN_LOOP,
        scale_velocities: 0,
        target_timeout_s: 0.5,
        feedback_timeout_s: 0.2,
        max_step_s: 0.2,
        future_tolerance_s: 0.05,
    }
}

// Decelerates to zero before reversing direction.
#[test]
fn smoother_zero_cross() {
    let mut s = LtNavSmootherState::default();
    assert_eq!(s.configure(&smoother_cfg()), LT_SMOOTHER_ERR_OK);
    assert_eq!(
        s.set_target(
            LtNavTwist {
                vx: 1.0,
                vy: 0.0,
                wz: 0.0
            },
            0.0
        ),
        LT_SMOOTHER_ERR_OK
    );
    assert!((s.step(0.0).command.vx - 0.0).abs() < 1e-12);
    assert!((s.step(0.1).command.vx - 0.1).abs() < 1e-12);
    assert!((s.step(0.2).command.vx - 0.2).abs() < 1e-12);

    // Reverse with high decel: must clamp at 0.0 first, never cross in one step.
    assert_eq!(
        s.set_target(
            LtNavTwist {
                vx: -1.0,
                vy: 0.0,
                wz: 0.0
            },
            0.2
        ),
        LT_SMOOTHER_ERR_OK
    );
    assert!((s.step(0.3).command.vx - 0.0).abs() < 1e-12);
    assert!((s.step(0.4).command.vx + 0.1).abs() < 1e-12);
}

// Tracks a straight spline and reports completion at its end.
#[test]
fn follower_spline() {
    let mut f = SplineFollower::default();
    // Degree 1 spline from (0,0,0) to (1,0,0) over interval 1.0: knots [-1, 0, 1, 2].
    let ctrl = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0];
    let knots = [-1.0, 0.0, 1.0, 2.0];
    assert!(f.set_trajectory(&ctrl, 2, &knots, 1, 42, 1.0, 1.0));
    let params = LtNavFollowerParams {
        heading_error_threshold: 2.0,
        position_gain: 0.8,
        ..LtNavFollowerParams::default()
    };
    let st0 = LtNavFollowerState {
        now_s: 1.0,
        ..LtNavFollowerState::default()
    };
    let o0 = f.step(&st0, &params);
    assert_eq!(o0.finished, 0);
    assert!((o0.cmd.vx - 1.0).abs() < 1e-9);
    assert_eq!(o0.tracking.trajectory_id, 42);

    let st_end = LtNavFollowerState {
        pos_x: 1.0,
        now_s: 2.1,
        ..LtNavFollowerState::default()
    };
    let o1 = f.step(&st_end, &params);
    assert_eq!(o1.finished, 1);
    assert_eq!(o1.cmd.vx, 0.0);
    assert_eq!(o1.cmd.wz, 0.0);
}

// Stop, slow, and braking-scale decisions of the command safety gate.
#[test]
fn command_safety() {
    let cfg = LtNavCmdSafetyConfig {
        max_speed_mps: 0.6,
        max_yaw_rate: 1.0,
        min_motion_speed_mps: 0.03,
        max_vx_mps: 1.0,
        max_vy_mps: 1.0,
    };
    let d = evaluate_command_safety(
        &cfg,
        LtNavTwist {
            vx: 1.0,
            vy: 1.0,
            wz: 1.5,
        },
    );
    assert_eq!(d.limited, 1);
    assert_eq!(d.stopped, 0);
    assert!((linear_speed(d.cmd) - 0.6).abs() < 1e-12);
    assert!((d.cmd.wz - 1.0).abs() < 1e-12);

    let mut d2 = d;
    apply_braking_scale(&mut d2, false, 0.5);
    assert_eq!(d2.slowed, 1);
    assert_eq!(d2.reason_code, LT_SAFETY_REASON_CMD_LIMITED);
    assert!((linear_speed(d2.cmd) - 0.3).abs() < 1e-12);

    let mut d3 = d;
    apply_braking_scale(&mut d3, true, 0.8);
    assert_eq!(d3.stopped, 1);
    assert_eq!(d3.reason_code, LT_SAFETY_REASON_BRAKE_BLOCKED);
    assert_eq!(d3.cmd.vx, 0.0);

    // Non-finite velocity inputs must fail closed to a full zero stop.
    let d_nan = evaluate_command_safety(
        &cfg,
        LtNavTwist {
            vx: f64::NAN,
            vy: 0.2,
            wz: 0.0,
        },
    );
    assert_eq!(d_nan.stopped, 1);
    assert_eq!(d_nan.limited, 1);
    assert_eq!(d_nan.should_publish, 1);
    assert_eq!(d_nan.reason_code, LT_SAFETY_REASON_CMD_BLOCKED);
    assert_eq!(d_nan.cmd.vx, 0.0);
    assert_eq!(d_nan.cmd.vy, 0.0);
    assert_eq!(d_nan.cmd.wz, 0.0);
}

// Pure-yaw recovery commands brake against dynamic obstacle predictions.
#[test]
fn recovery_yaw_brakes_prediction() {
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};

    let (sx, sy, sz, res) = (40, 40, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let pred = LtScanPrediction {
        start_x: 0.05,
        start_y: 0.55,
        end_x: 0.05,
        end_y: 0.45,
        radius: 0.45,
        min_z: 0.1,
        max_z: 1.0,
    };
    let cfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 0,
        configured_resolution: res,
        cylinder_offset: 0.23,
        cylinder_radius: 0.32,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.8,
        max_departure_yaw_rate_rad_s: 1.0,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: [0.0, 0.0, 0.5],
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-1.0, -1.0, 0.0],
        aabb_max: [1.0, 1.0, 1.0],
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: inf.as_ptr(),
        inflated_bytes: inf.len(),
        measured_bits: meas.as_ptr(),
        measured_bytes: meas.len(),
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), vec![pred], None, None);
    let view = grid.view(bits);

    let inp = LtNavFinalEvalInput {
        params: LtNavFinalSafetyParams {
            active_max_speed_mps: 0.8,
            teleop_cmd_max_age_s: 0.25,
            tick_hz: 20.0,
            smoother_x_decel: 2.0,
            smoother_y_decel: 2.0,
            is_autonomy: 1,
            has_route: 1,
            is_scan_backend: 1,
            check_obstacle: 1,
            teleop_local_planner: 1,
            ..LtNavFinalSafetyParams::default()
        },
        base_safety: LtNavCmdSafetyConfig {
            max_speed_mps: 0.8,
            max_yaw_rate: 0.8,
            min_motion_speed_mps: 0.03,
            max_vx_mps: 0.8,
            max_vy_mps: 0.4,
        },
        command: LtNavTwist {
            vx: 0.0,
            vy: 0.0,
            wz: 0.8,
        },
        pose_pos: [0.0, 0.0, 0.5],
        pose_yaw: 0.0,
        yaw_decel: 2.0,
        has_pose: 1,
        recovery_escaping: 1,
        ..LtNavFinalEvalInput::default()
    };
    let dec = evaluate_final_safety_with_grid(&inp, Some(&view));
    assert!(
        dec.stopped != 0 || dec.cmd.wz.abs() < 0.8,
        "pure-yaw recovery must brake for dynamic prediction: {dec:?}"
    );
}

// Tiny quadruped gait sway does not block turning away, while real forward momentum
// stops and blocked linear+yaw commands safely fall back to pure in-place rotation.
#[test]
fn sway_deadband_and_turn_fallback() {
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

    let (sx, sy, sz, res) = (40, 40, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    for iz in 2..16 {
        for iy in 12..28 {
            for ix in 25..34 {
                let lin = ((iz * sy + iy) * sx + ix) as usize;
                inf[lin >> 3] |= 1u8 << (lin & 7);
            }
            for ix in 31..34 {
                // Measured wall starts at x = 0.55 m; robot at x = 0.075 has 0.005 m front clearance to x = 0.25 m inflated boundary.
                let lin = ((iz * sy + iy) * sx + ix) as usize;
                meas[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
    }
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let cfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 0,
        configured_resolution: res,
        cylinder_offset: 0.17,
        cylinder_radius: 0.31,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.8,
        max_departure_yaw_rate_rad_s: 1.0,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: [0.075, 0.0, 0.5],
        prediction_age_s: 0.0,
        prediction_horizon_s: 0.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-1.0, -1.0, 0.0],
        aabb_max: [1.0, 1.0, 1.0],
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: inf.as_ptr(),
        inflated_bytes: inf.len(),
        measured_bits: meas.as_ptr(),
        measured_bytes: meas.len(),
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
    let view = grid.view(bits);

    let mk_input = |command: LtNavTwist, measured: LtNavTwist| LtNavFinalEvalInput {
        params: LtNavFinalSafetyParams {
            active_max_speed_mps: 0.8,
            teleop_cmd_max_age_s: 0.25,
            tick_hz: 20.0,
            smoother_x_decel: 2.0,
            smoother_y_decel: 2.0,
            is_scan_backend: 1,
            check_obstacle: 1,
            teleop_local_planner: 1,
            ..LtNavFinalSafetyParams::default()
        },
        base_safety: LtNavCmdSafetyConfig {
            max_speed_mps: 0.8,
            max_yaw_rate: 1.0,
            min_motion_speed_mps: 0.03,
            max_vx_mps: 0.8,
            max_vy_mps: 0.4,
        },
        command,
        measured,
        measured_velocity_valid: 1,
        pose_pos: [0.075, 0.0, 0.5],
        pose_yaw: 0.0,
        yaw_decel: 2.0,
        has_pose: 1,
        ..LtNavFinalEvalInput::default()
    };

    // 0.04 m/s sway near obstacle allows pure turn-away instead of locking in brake_blocked.
    let turn_sway = evaluate_final_safety_with_grid(
        &mk_input(
            LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.6 },
            LtNavTwist { vx: 0.04, vy: 0.0, wz: 0.0 },
        ),
        Some(&view),
    );
    assert_eq!(turn_sway.stopped, 0, "sway must not block pure turn: {turn_sway:?}");
    assert!(turn_sway.cmd.wz > 0.2);

    // Same tiny sway still blocks linear drive straight into the obstacle.
    let fwd_sway = evaluate_final_safety_with_grid(
        &mk_input(
            LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.0 },
            LtNavTwist { vx: 0.04, vy: 0.0, wz: 0.0 },
        ),
        Some(&view),
    );
    assert_eq!(fwd_sway.stopped, 1, "forward into obstacle must still stop");

    // Real 0.25 m/s forward momentum toward obstacle triggers measured brake stop even with wz.
    let real_momentum = evaluate_final_safety_with_grid(
        &mk_input(
            LtNavTwist { vx: 0.0, vy: 0.0, wz: 0.6 },
            LtNavTwist { vx: 0.25, vy: 0.0, wz: 0.0 },
        ),
        Some(&view),
    );
    assert_eq!(real_momentum.stopped, 1, "real momentum into wall must brake");

    // Stationary robot commanding forward+turn falls back cleanly to pure in-place turn.
    let arc_fallback = evaluate_final_safety_with_grid(
        &mk_input(
            LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.6 },
            LtNavTwist::default(),
        ),
        Some(&view),
    );
    assert_eq!(arc_fallback.stopped, 0, "expected pure-turn fallback: {arc_fallback:?}");
    assert_eq!(arc_fallback.cmd.vx, 0.0);
    assert_eq!(arc_fallback.cmd.vy, 0.0);
    assert!(arc_fallback.cmd.wz > 0.2);
}
