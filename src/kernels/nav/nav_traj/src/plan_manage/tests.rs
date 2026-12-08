use super::*;

#[test]
fn reference_durations_respect_trapezoidal_bounds() {
    let pts = [[0.0, 0.0, 0.0], [0.001, 0.0, 0.0], [2.0, 0.0, 0.0], [4.0, 0.0, 0.0]];
    let mut times = [0.0_f64; 3];
    assert!(reference_durations(&pts, [0.0; 3], [0.0; 3], 1.0, 2.0, &mut times));
    // Tiny first segment gets non-vanishing ramp time from rest rather than dist/v
    assert!(times[0] > 0.02);
    assert!(times[1] >= 2.0);
    assert!(times[2] >= 4.0); // final nominal factor 2x
}

#[test]
fn bounded_velocity_seed_converges_and_hits_boundaries() {
    let inp = LtScanBoundedSeedInput {
        max_vel: 1.0,
        max_acc: 2.0,
        max_jerk: 4.0,
        start: [0.0, 0.0, 0.5],
        start_vel: [0.2, 0.1, 0.0],
        start_acc: [0.0; 3],
        target: [6.0, 0.5, 0.5],
        target_vel: [0.0; 3],
        interval_in: 0.5,
    };
    let (out, traj) = bounded_velocity_seed(&inp).expect("should converge");
    assert_eq!(out.segment_count, 3);
    assert!(out.duration > 5.0);
    assert!(out.interval <= 0.5);
    assert!(norm3(sub3(traj.evaluate(0.0), inp.start)) < 1e-12);
    assert!(norm3(sub3(traj.evaluate(out.duration), inp.target)) < 1e-10);
    assert!(norm3(sub3(traj.evaluate_vel(0.0), inp.start_vel)) < 1e-12);
    assert!(norm3(sub3(traj.evaluate_vel(out.duration), inp.target_vel)) < 1e-10);
}

#[test]
fn apply_reference_seed_chord_clear_bend_selection() {
    // L-shaped planar reference where start is offset laterally past the bend
    // and heading toward the target: chord-clear rule yields (returns false).
    let planar_ref = [[0.0, 0.0, 0.5], [1.0, 0.0, 0.5], [1.0, 2.0, 0.5]];
    let seed_pts = [
        [0.4, 0.6, 0.5],
        [0.6, 1.0, 0.5],
        [0.8, 1.5, 0.5],
        [1.0, 2.0, 0.5],
    ];
    let outcome = apply_reference_seed(
        &seed_pts,
        0.2,
        Some(&planar_ref),
        true,
        &[],
        [0.4, 0.6, 0.5],
        [0.3, 0.9, 0.0], // moving directly toward target (1.0, 2.0), not back to bend (1.0, 0.0)
        [1.0, 2.0, 0.5],
        0.2,
        None,
        false,
        0.0,
    );
    assert!(!outcome.applied);
}

#[test]
fn closed_loop_controller_tracks_and_finishes() {
    let mut ctrl = ClosedLoopControllerCore::default();
    let pts = [
        0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, 1.5, 0.0, 0.0, 2.0, 0.0, 0.0, 2.5, 0.0,
        0.0,
    ];
    let knots = build_uniform_cubic_knots(6, 0.5);
    assert!(ctrl.set_trajectory(&pts, 6, &knots, 3, 42, 10.0, 10.0));
    assert!(ctrl.has_trajectory());
    assert_eq!(ctrl.trajectory_id(), 42);

    let params = LtScanControllerParams::default();
    let st = LtScanControllerState {
        position: [0.5, 0.0, 0.0],
        yaw: 0.0,
        now_s: 10.1,
        desired_heading: 0.0,
        desired_yaw_rate: 0.0,
        has_desired_heading: 1,
        has_desired_yaw_rate: 0,
    };
    let out = ctrl.step(&st, &params);
    assert_eq!(out.execution_frozen, 0);
    assert!(out.vx > 0.0);
    assert!((out.execution_time_s - 0.1).abs() < 1e-12);

    // Advance past end at final point -> finished
    let end_st = LtScanControllerState {
        position: [2.0, 0.0, 0.0],
        yaw: 0.0,
        now_s: 20.0,
        desired_heading: 0.0,
        desired_yaw_rate: 0.0,
        has_desired_heading: 1,
        has_desired_yaw_rate: 0,
    };
    let fin = ctrl.step(&end_st, &params);
    assert_eq!(fin.finished, 1);
    assert_eq!(fin.vx, 0.0);
}

#[test]
fn linear_z_and_subdivide_waypoints_match_spec() {
    let mut pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [3.0, 0.0, 0.0]];
    apply_linear_z_reference(&mut pts, 0.2, 0.8);
    assert!((pts[0][2] - 0.2).abs() < 1e-12);
    assert!((pts[1][2] - 0.4).abs() < 1e-12);
    assert!((pts[2][2] - 0.8).abs() < 1e-12);

    let sub = subdivide_waypoints(&[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]], 4.0);
    assert_eq!(sub.len(), 4); // 3 sub-intervals -> 4 points
    assert!((sub[1][0] - (10.0 / 3.0)).abs() < 1e-12);
    assert!((sub[3][0] - 10.0).abs() < 1e-12);
}

#[test]
fn deadend_retreat_and_motion_intent_reversal_detection() {
    // Straight backward spline from (0,0) to (-1,0) while reference goes forward (+x)
    let ref_wp = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
    let ctrl = [
        0.0, 0.0, 0.0, -0.2, 0.0, 0.0, -0.4, 0.0, 0.0, -0.6, 0.0, 0.0, -0.8, 0.0, 0.0, -1.0,
        0.0, 0.0,
    ];
    let knots = build_uniform_cubic_knots(6, 0.2);
    assert!(check_deadend_retreat(
        &ctrl,
        6,
        3,
        9,
        &knots,
        true,
        0.2,
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        &ref_wp,
    ));
    assert!(check_motion_intent_reverses(
        &ctrl,
        6,
        3,
        9,
        &knots,
        true,
        0.2,
        [0.0, 0.0, 0.0],
        0.0,
        0.05,
    ));
}
