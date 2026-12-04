//! Closed-loop 3D tight-space navigation heading stability regressions.
//!
//! Exercises Thunder V4 twin-cylinder geometry (r=0.31 m, offset=0.17 m, 0.05 m voxels)
//! across ScanLocalPlanner + BlockageGate + RotateRecovery + final safety evaluation.

use std::collections::VecDeque;

use lingtu_nav_core::control::{linear_speed, LtNavTwist};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::recovery::{
    BlockageGate, LtNavBlockageGateInput, LtNavRecoveryConfig, RotateRecovery,
    LT_BLOCKAGE_ACTION_REPLAN_LOCATED, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
    LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP, LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
    LT_LOCAL_PLAN_STATUS_READY, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE, LT_RECOVERY_STATUS_RUNNING,
};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{build_final_eval_input, normalize_angle, NavdConfig, ObstacleScene3D};
use lingtu_nav_rt::scan_local::{
    ScanLocalPlanner, ScanPlanOutcome, ScanStepOutcome, EMERGENCY_COLLISION_TIME_S,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg};

fn thunder_cfg() -> NavdConfig {
    let mut cfg = NavdConfig::default();
    cfg.tick_hz = 50.0;
    cfg.max_speed_mps = 1.0;
    cfg.max_accel_mps2 = 0.75;
    cfg.max_yaw_rate_rad_s = 1.0;
    cfg.max_yaw_accel_rad_s2 = 4.0;
    cfg.heading_align_enter_rad = 0.7854;
    cfg.heading_align_exit_rad = 0.35;
    cfg.collision_cylinder_radius_m = 0.31;
    cfg.collision_cylinder_offset_m = 0.17;
    cfg.live_obstacle_inflation_radius_m = 0.31;
    cfg.obstacle_voxel_size_m = 0.05;
    cfg.scan_collision_distance_m = 0.12;
    cfg.collision_clearance_below_m = 0.20;
    cfg.collision_clearance_above_m = 0.40;
    cfg.goal_reached_m = 0.25;
    cfg.goal_height_tolerance_m = 0.75;
    cfg.local_block_replan_timeout_s = 1.5;
    cfg.recovery_translation_speed_mps = 0.50;
    cfg.scan_local_enabled = true;
    cfg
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

fn add_box_pts(pts: &mut Vec<[f32; 3]>, x0: f32, x1: f32, y0: f32, y1: f32) {
    let mut x = x0;
    while x <= x1 + 1e-4 {
        let mut y = y0;
        while y <= y1 + 1e-4 {
            let mut z = 0.25_f32;
            while z <= 0.75 {
                pts.push([x, y, z]);
                z += 0.10;
            }
            y += 0.06;
        }
        x += 0.06;
    }
}

#[derive(Debug, Default)]
struct RunMetrics {
    reached: bool,
    elapsed_s: f64,
    wz_sign_flips: u32,
    align_toggles: u32,
    splines_planned: u64,
    replan_fails: u32,
    safety_stops: u32,
    total_yaw_rad: f64,
    max_wz_step: f64,
    final_dist_m: f64,
}

#[allow(clippy::too_many_arguments)]
fn run_closed_loop(
    pts: &[[f32; 3]],
    start_pos: [f64; 3],
    start_yaw: f64,
    ref_path: &[[f64; 3]],
    goal: [f64; 3],
    max_s: f64,
    act_tau_s: f64,
    vy_gain: f64,
    delay_steps: usize,
    voxel_jitter: bool,
) -> RunMetrics {
    let cfg = thunder_cfg();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut planner = ScanLocalPlanner::new();
    let mut gate = BlockageGate::default();
    let mut rec_cfg = LtNavRecoveryConfig::default();
    rec_cfg.translation_speed = cfg.recovery_translation_speed_mps;
    let mut recovery = RotateRecovery::new(rec_cfg);

    let mut pos = start_pos;
    let mut yaw = start_yaw;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;
    let steps = (max_s / dt) as usize;
    let mut cmd_pipe: VecDeque<LtNavTwist> = VecDeque::new();
    for _ in 0..delay_steps {
        cmd_pipe.push_back(LtNavTwist::default());
    }

    let mut m = RunMetrics::default();
    let mut spline_dirty = true;
    let mut recovering = false;
    let mut prev_wz_sign: i8 = 0;
    let mut prev_cmd_wz: f64 = 0.0;
    let mut prev_frozen = false;
    let mut last_cloud_s = -1.0;

    let mut ref_flat = Vec::with_capacity(ref_path.len() * 3);
    for p in ref_path {
        ref_flat.extend_from_slice(p);
    }

    for i in 0..steps {
        let t = 1.0 + (i as f64) * dt;
        if t - last_cloud_s >= 0.10 - 1e-9 {
            last_cloud_s = t;
            let cloud = if voxel_jitter && (i / 5) % 2 == 1 {
                let jittered: Vec<[f32; 3]> = pts
                    .iter()
                    .map(|p| [p[0] + 0.015, p[1] + if p[1] >= 0.0 { -0.015 } else { 0.015 }, p[2]])
                    .collect();
                make_cloud(&jittered, t)
            } else {
                make_cloud(pts, t)
            };
            scene.ingest_cloud([pos[0], pos[1], pos[2] + 0.10], &cloud, t, t);
        }

        let d_goal = (goal[0] - pos[0]).hypot(goal[1] - pos[1]);
        if d_goal <= cfg.goal_reached_m {
            m.reached = true;
            m.elapsed_s = (i as f64) * dt;
            m.final_dist_m = d_goal;
            break;
        }

        let mut using_scan_spline = false;
        let mut scan_blocked = false;
        let mut recovery_escaping = false;
        let mut recovery_active = false;
        let mut raw_cmd = LtNavTwist::default();

        if recovering {
            recovery.set_goal_hint(Some(goal));
            let step = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
                recovery.step(
                    view.as_ref(),
                    pos,
                    yaw,
                    cfg.max_yaw_rate_rad_s,
                    t,
                    cfg.recovery_translation_speed_mps,
                )
            });
            if step.status == LT_RECOVERY_STATUS_RUNNING {
                recovery_active = true;
                recovery_escaping = step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                raw_cmd = step.cmd;
            } else {
                recovering = false;
                spline_dirty = true;
                planner.reset();
            }
        } else {
            let collision_hit =
                scene.check_scan_spline_collision(&mut planner, pos, yaw, t, &geofence);
            if collision_hit.is_some_and(|ht| ht < 0.25) {
                planner.reset();
            }
            let need_plan = spline_dirty
                || collision_hit.is_some()
                || (!planner.has_trajectory() && planner.can_replan(t));
            if need_plan {
                spline_dirty = false;
                match scene.plan_scan_spline(
                    &mut planner,
                    pos,
                    yaw,
                    vel,
                    ref_path,
                    goal,
                    None,
                    false,
                    cfg.goal_reached_m,
                    cfg.goal_height_tolerance_m,
                    cfg.max_speed_mps,
                    cfg.max_accel_mps2,
                    t,
                    &geofence,
                ) {
                    ScanPlanOutcome::Ready { .. } | ScanPlanOutcome::TooShort => {}
                    ScanPlanOutcome::Blocked(reason) => {
                        m.replan_fails += 1;
                        let imminent = collision_hit.is_some_and(|ht| {
                            ht < EMERGENCY_COLLISION_TIME_S || planner.execution_frozen()
                        });
                        let deadend =
                            matches!(reason, "collision_no_free_exit" | "reference_deadend_retreat")
                                || planner.replan_failures() >= 3;
                        if planner.is_finished() || imminent || deadend {
                            planner.reset();
                        }
                    }
                }
            }

            if planner.has_trajectory() {
                match planner.step(pos, yaw, goal, t, &cfg, None) {
                    ScanStepOutcome::Command {
                        twist,
                        execution_frozen,
                        needs_replan,
                        ..
                    } => {
                        using_scan_spline = true;
                        raw_cmd = twist;
                        if execution_frozen != prev_frozen {
                            m.align_toggles += 1;
                            prev_frozen = execution_frozen;
                        }
                        if needs_replan && planner.can_replan(t) {
                            spline_dirty = true;
                        }
                    }
                    ScanStepOutcome::Reached => {
                        m.reached = true;
                        m.elapsed_s = (i as f64) * dt;
                        m.final_dist_m = d_goal;
                        break;
                    }
                    ScanStepOutcome::NoSpline => {
                        scan_blocked = true;
                    }
                }
            } else {
                scan_blocked = true;
            }
        }

        let heading_thr = if planner.execution_frozen() {
            cfg.heading_align_exit_rad
                .clamp(0.15, cfg.heading_align_enter_rad)
        } else {
            cfg.heading_align_enter_rad
        };
        let mut pre_gate = None;
        if !recovering && linear_speed(raw_cmd) <= 1e-6 {
            let g_out = scene.with_predicted_grid_view(pos, yaw, &geofence, false, t, |view| {
                let inp = LtNavBlockageGateInput {
                    timestamp_s: t,
                    local_block_replan_timeout_s: cfg.local_block_replan_timeout_s,
                    recovery_check_step: 0.25,
                    heading_error_threshold: heading_thr,
                    direction_error: planner.last_yaw_error_rad(),
                    heading_error_rad: planner.last_yaw_error_rad(),
                    robot_pos: pos,
                    robot_yaw: yaw,
                    cmd_vx: raw_cmd.vx,
                    cmd_vy: raw_cmd.vy,
                    cmd_wz: raw_cmd.wz,
                    body_vx: vel.vx,
                    body_vy: vel.vy,
                    voxel_resolution: cfg.obstacle_voxel_size_m,
                    prediction_count: 0,
                    plan_status: if scan_blocked {
                        LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
                    } else {
                        LT_LOCAL_PLAN_STATUS_READY
                    },
                    body_velocity_valid: 1,
                    plan_ready: u8::from(!scan_blocked),
                    local_plan_failed: u8::from(scan_blocked),
                    near_field_stop: u8::from(scan_blocked),
                    has_stair_override: 0,
                    stair_ordinary: 1,
                    execution_frozen: u8::from(planner.execution_frozen()),
                    awaiting_trajectory: 0,
                    has_reference_route: 1,
                    _pad: [0; 3],
                };
                gate.step(&inp, view.as_ref(), view.as_ref(), &ref_flat)
            });
            if g_out.action == LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP {
                raw_cmd = LtNavTwist::default();
            } else if g_out.align_turn_blocked == 0 && raw_cmd.wz.abs() > 1e-6 {
                raw_cmd.wz = g_out.cmd_wz;
            }
            pre_gate = Some(g_out);
        }

        let eval_in = build_final_eval_input(
            &cfg,
            enums::NavigationControlMode::AUTONOMY,
            true,
            false,
            false,
            false,
            raw_cmd,
            vel,
            true,
            Some((pos, yaw)),
            None,
            recovery_escaping,
        );
        let enforce_braking = (!recovering
            && (!using_scan_spline
                || planner.replan_failures() > 0
                || planner.last_yaw_error_rad().abs() > cfg.heading_align_enter_rad))
            || (recovery_active && !recovery_escaping);
        let decision = scene.evaluate_safety(&eval_in, &geofence, enforce_braking, t);
        if decision.stopped != 0 && (linear_speed(raw_cmd) > 1e-4 || raw_cmd.wz.abs() > 1e-4) {
            m.safety_stops += 1;
        }

        if !recovering {
            let g_out = pre_gate.unwrap_or_else(|| {
                let blocked_linear =
                    scan_blocked || (decision.stopped != 0 && linear_speed(raw_cmd) > 1e-4);
                scene.with_predicted_grid_view(pos, yaw, &geofence, false, t, |view| {
                    let inp = LtNavBlockageGateInput {
                        timestamp_s: t,
                        local_block_replan_timeout_s: cfg.local_block_replan_timeout_s,
                        recovery_check_step: 0.25,
                        heading_error_threshold: heading_thr,
                        direction_error: planner.last_yaw_error_rad(),
                        heading_error_rad: planner.last_yaw_error_rad(),
                        robot_pos: pos,
                        robot_yaw: yaw,
                        cmd_vx: raw_cmd.vx,
                        cmd_vy: raw_cmd.vy,
                        cmd_wz: raw_cmd.wz,
                        body_vx: vel.vx,
                        body_vy: vel.vy,
                        voxel_resolution: cfg.obstacle_voxel_size_m,
                        prediction_count: 0,
                        plan_status: if blocked_linear {
                            LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
                        } else {
                            LT_LOCAL_PLAN_STATUS_READY
                        },
                        body_velocity_valid: 1,
                        plan_ready: u8::from(!blocked_linear),
                        local_plan_failed: u8::from(blocked_linear),
                        near_field_stop: u8::from(blocked_linear),
                        has_stair_override: 0,
                        stair_ordinary: 1,
                        execution_frozen: u8::from(planner.execution_frozen()),
                        awaiting_trajectory: 0,
                        has_reference_route: 1,
                        _pad: [0; 3],
                    };
                    gate.step(&inp, view.as_ref(), view.as_ref(), &ref_flat)
                })
            });
            if matches!(
                g_out.action,
                LT_BLOCKAGE_ACTION_REPLAN_LOCATED | LT_BLOCKAGE_ACTION_REPLAN_STUCK
            ) {
                recovering = true;
                planner.reset();
                recovery.reset();
                gate.clear_blocked_timer();
            }
        }

        let cmd = if decision.stopped != 0 {
            planner.reset_command_shaper();
            LtNavTwist::default()
        } else {
            decision.cmd
        };
        m.max_wz_step = m.max_wz_step.max((cmd.wz - prev_cmd_wz).abs());
        prev_cmd_wz = cmd.wz;
        let wz_sign = if cmd.wz > 0.12 {
            1
        } else if cmd.wz < -0.12 {
            -1
        } else {
            0
        };
        if wz_sign != 0 && prev_wz_sign != 0 && wz_sign != prev_wz_sign {
            m.wz_sign_flips += 1;
        }
        if wz_sign != 0 {
            prev_wz_sign = wz_sign;
        }

        cmd_pipe.push_back(cmd);
        let act_cmd = cmd_pipe.pop_front().unwrap_or(cmd);
        let alpha = (dt / (act_tau_s + dt)).clamp(0.05, 1.0);
        vel.vx += alpha * (act_cmd.vx - vel.vx);
        vel.vy += alpha * (act_cmd.vy * vy_gain - vel.vy);
        vel.wz += alpha * (act_cmd.wz - vel.wz);
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * vel.vx - s * vel.vy) * dt;
        pos[1] += (s * vel.vx + c * vel.vy) * dt;
        let dyaw = vel.wz * dt;
        yaw = normalize_angle(yaw + dyaw);
        m.total_yaw_rad += dyaw.abs();
    }

    m.splines_planned = planner.splines_planned();
    if !m.reached {
        m.elapsed_s = max_s;
        m.final_dist_m = (goal[0] - pos[0]).hypot(goal[1] - pos[1]);
    }
    m
}

// Tight 0.90-0.96 m L-corridors with actuation lag must turn cleanly without
// mid-corner stop-replan yaw reversals or safety brake trips.
#[test]
fn tight_l_corridor_decisive_turn() {
    let mut pts_096 = Vec::new();
    add_box_pts(&mut pts_096, -0.5, 2.2, -0.90, -0.48);
    add_box_pts(&mut pts_096, 1.78, 2.2, -0.90, 3.2);
    add_box_pts(&mut pts_096, -0.5, 0.82, 0.48, 3.2);
    let ref_path = vec![
        [0.0, 0.0, 0.45],
        [1.30, 0.0, 0.45],
        [1.30, 1.30, 0.45],
        [1.30, 2.80, 0.45],
    ];
    let m1 = run_closed_loop(
        &pts_096,
        [0.0, 0.0, 0.45],
        0.0,
        &ref_path,
        [1.30, 2.80, 0.45],
        16.0,
        0.14,
        1.0,
        0,
        true,
    );
    assert!(m1.reached, "0.96 m L-corridor did not reach: {m1:?}");
    assert_eq!(m1.wz_sign_flips, 0, "expected zero yaw reversals: {m1:?}");
    assert_eq!(m1.replan_fails, 0, "unexpected replan failures: {m1:?}");
    assert_eq!(m1.safety_stops, 0, "unexpected safety stops: {m1:?}");

    let mut pts_090 = Vec::new();
    add_box_pts(&mut pts_090, -0.5, 2.2, -0.90, -0.45);
    add_box_pts(&mut pts_090, 1.75, 2.2, -0.90, 3.2);
    add_box_pts(&mut pts_090, -0.5, 0.85, 0.45, 3.2);
    let m2 = run_closed_loop(
        &pts_090,
        [0.0, 0.0, 0.45],
        0.0,
        &ref_path,
        [1.30, 2.80, 0.45],
        18.0,
        0.18,
        0.35,
        5,
        true,
    );
    assert!(m2.reached, "0.90 m L-corridor with lag did not reach: {m2:?}");
    assert!(m2.wz_sign_flips <= 1, "excessive yaw reversals: {m2:?}");
    assert_eq!(m2.replan_fails, 0, "unexpected replan failures: {m2:?}");
    assert_eq!(m2.safety_stops, 0, "unexpected safety stops: {m2:?}");
}

// Compact S-slalom and angled tight doorway must stay within physical turn reversals
// without stop-and-head-shake replanning or 45 deg alignment chatter.
#[test]
fn compact_slalom_and_doorway_steady() {
    let mut slalom_pts = Vec::new();
    add_box_pts(&mut slalom_pts, -0.5, 4.5, 1.10, 1.45);
    add_box_pts(&mut slalom_pts, -0.5, 4.5, -1.45, -1.10);
    add_box_pts(&mut slalom_pts, 1.15, 1.45, 0.08, 1.10);
    add_box_pts(&mut slalom_pts, 2.55, 2.85, -1.10, -0.08);
    let slalom_ref = vec![
        [0.0, 0.0, 0.45],
        [1.30, -0.52, 0.45],
        [2.70, 0.52, 0.45],
        [4.0, 0.0, 0.45],
    ];
    let ms = run_closed_loop(
        &slalom_pts,
        [0.0, 0.0, 0.45],
        0.0,
        &slalom_ref,
        [4.0, 0.0, 0.45],
        18.0,
        0.18,
        0.35,
        5,
        true,
    );
    assert!(ms.reached, "compact slalom did not reach: {ms:?}");
    assert!(ms.wz_sign_flips <= 2, "slalom had extra yaw reversals: {ms:?}");
    assert!(ms.splines_planned <= 4, "slalom replanned excessively: {ms:?}");
    assert_eq!(ms.safety_stops, 0, "unexpected safety stops: {ms:?}");

    let mut door_pts = Vec::new();
    add_box_pts(&mut door_pts, 0.90, 1.35, 0.48, 2.20);
    add_box_pts(&mut door_pts, 0.90, 1.35, -2.20, -0.48);
    let door_ref = vec![
        [0.0, -0.55, 0.45],
        [0.55, -0.15, 0.45],
        [1.15, 0.0, 0.45],
        [2.8, 0.0, 0.45],
    ];
    let md = run_closed_loop(
        &door_pts,
        [0.0, -0.55, 0.45],
        -0.25,
        &door_ref,
        [2.8, 0.0, 0.45],
        14.0,
        0.18,
        0.35,
        5,
        true,
    );
    assert!(md.reached, "angled doorway did not reach: {md:?}");
    assert!(md.wz_sign_flips <= 1, "doorway had extra yaw reversals: {md:?}");
    assert_eq!(md.align_toggles, 0, "doorway should arc through without freezing: {md:?}");
    assert_eq!(md.splines_planned, 1, "doorway should finish in 1 spline: {md:?}");
    assert_eq!(
        ms.splines_planned, 1,
        "4.54 m slalom should finish in 1 spline with goal-snap horizon: {ms:?}"
    );
    assert!(
        ms.max_wz_step <= 0.20,
        "slalom had unsmoothed wz spike: {ms:?}"
    );

    // 10 m narrow corridor with two alternating 0.90 m wall-protrusion pinch points
    // and LiDAR jitter must cruise cleanly with <= 5 total splines and bounded yaw slew.
    let mut hall_pts = Vec::new();
    add_box_pts(&mut hall_pts, -0.5, 10.6, 0.68, 1.00);
    add_box_pts(&mut hall_pts, -0.5, 10.6, -1.00, -0.68);
    add_box_pts(&mut hall_pts, 3.20, 3.60, -0.68, -0.22);
    add_box_pts(&mut hall_pts, 6.60, 7.00, 0.22, 0.68);
    let hall_ref = vec![
        [0.0, 0.0, 0.45],
        [2.4, 0.0, 0.45],
        [3.4, 0.23, 0.45],
        [5.0, 0.0, 0.45],
        [6.8, -0.23, 0.45],
        [7.8, 0.0, 0.45],
        [10.0, 0.0, 0.45],
    ];
    let mh = run_closed_loop(
        &hall_pts,
        [0.0, 0.0, 0.45],
        0.0,
        &hall_ref,
        [10.0, 0.0, 0.45],
        24.0,
        0.18,
        0.35,
        5,
        true,
    );
    assert!(mh.reached, "10 m narrow hall did not reach: {mh:?}");
    assert!(
        mh.splines_planned <= 5,
        "10 m narrow hall replanned too often: {mh:?}"
    );
    assert_eq!(mh.safety_stops, 0, "unexpected safety stops in 10 m hall: {mh:?}");
    assert!(
        mh.max_wz_step <= 0.20,
        "10 m hall had unsmoothed wz spike: {mh:?}"
    );
}

// RotateRecovery backs out of a tight pocket and rotates decisively into the goal's
// forward cone (<= 45 deg) without premature sideways exit or mid-turn head-wagging.
#[test]
fn recovery_finishes_goal_cone_cleanly() {
    let cfg = thunder_cfg();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut pts = Vec::new();
    add_box_pts(&mut pts, -0.50, 0.95, 0.54, 0.95);
    add_box_pts(&mut pts, -0.50, 0.95, -0.95, -0.54);
    add_box_pts(&mut pts, 0.62, 0.95, -0.95, 0.95);
    scene.ingest_cloud([0.0, 0.0, 0.55], &make_cloud(&pts, 1.0), 1.0, 1.0);

    let mut rec_cfg = LtNavRecoveryConfig::default();
    rec_cfg.translation_speed = cfg.recovery_translation_speed_mps;
    let mut rec = RotateRecovery::new(rec_cfg);
    let goal = [-2.0, 0.0, 0.45];
    rec.set_goal_hint(Some(goal));

    let mut pos = [0.0_f64, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let dt = 0.05;
    let mut wz_flips = 0u32;
    let mut prev_s: i8 = 0;
    let mut done = false;
    for i in 0..240 {
        let t = 1.0 + (i as f64) * dt;
        let step = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
            rec.step(
                view.as_ref(),
                pos,
                yaw,
                cfg.max_yaw_rate_rad_s,
                t,
                cfg.recovery_translation_speed_mps,
            )
        });
        let s = if step.cmd.wz > 0.1 {
            1
        } else if step.cmd.wz < -0.1 {
            -1
        } else {
            0
        };
        if s != 0 && prev_s != 0 && s != prev_s {
            wz_flips += 1;
        }
        if s != 0 {
            prev_s = s;
        }
        if step.status != LT_RECOVERY_STATUS_RUNNING {
            done = true;
            break;
        }
        let c = yaw.cos();
        let s_y = yaw.sin();
        pos[0] += (c * step.cmd.vx - s_y * step.cmd.vy) * dt;
        pos[1] += (s_y * step.cmd.vx + c * step.cmd.vy) * dt;
        yaw = normalize_angle(yaw + step.cmd.wz * dt);
    }
    assert!(done, "tight pocket recovery did not complete");
    assert_eq!(wz_flips, 0, "recovery wagged heading mid-turn");
    let goal_yaw = (goal[1] - pos[1]).atan2(goal[0] - pos[0]);
    let rem_err = normalize_angle(goal_yaw - yaw).abs();
    assert!(
        rem_err <= 0.85,
        "recovery exited sideways instead of goal forward cone: yaw={yaw:.2} rem_err={rem_err:.2}"
    );
}

#[allow(clippy::too_many_arguments)]
fn run_mppi_closed_loop(
    world_pts: &[[f32; 3]],
    start_pos: [f64; 3],
    start_yaw: f64,
    ref_path: &[[f64; 3]],
    goal: [f64; 3],
    max_time_s: f64,
    lag_tau_s: f64,
    vy_gain: f64,
    lidar_jitter_m: f32,
) -> RunMetrics {
    let cfg = thunder_cfg();
    let mppi_cfg = cfg.mppi_config(cfg.goal_reached_m, None);
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut ctrl = Mppi3dController::new();
    let mut esdf = LocalEsdf3d::default();

    let mut pos = start_pos;
    let mut yaw = start_yaw;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;
    let steps = (max_time_s / dt) as usize;
    let mut m = RunMetrics::default();
    let mut prev_wz_sign: i8 = 0;
    let mut prev_cmd_wz = 0.0_f64;
    let mut prev_frozen = false;

    scene.ingest_cloud(
        [pos[0], pos[1], pos[2] + 0.10],
        &make_cloud(world_pts, 0.0),
        0.0,
        0.0,
    );

    for i in 1..=steps {
        let t = (i as f64) * dt;
        if i % 5 == 0 {
            let jittered: Vec<[f32; 3]> = if lidar_jitter_m > 0.0 {
                world_pts
                    .iter()
                    .enumerate()
                    .map(|(k, p)| {
                        let s = ((i as u32)
                            .wrapping_mul(2654435761)
                            ^ (k as u32).wrapping_mul(2246822519))
                            as f32
                            * (1.0 / u32::MAX as f32);
                        let dx = (s * 2.0 - 1.0) * lidar_jitter_m;
                        let dy = (((s * 17.0).fract()) * 2.0 - 1.0) * lidar_jitter_m;
                        [p[0] + dx, p[1] + dy, p[2]]
                    })
                    .collect()
            } else {
                world_pts.to_vec()
            };
            scene.ingest_cloud(
                [pos[0], pos[1], pos[2] + 0.10],
                &make_cloud(&jittered, t),
                t,
                t,
            );
        }

        let map_gen = scene.generation();
        let gf_rev = geofence.revision();
        let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
            let Some(gv) = view else {
                return Mppi3dStepOutcome::Blocked("grid_missing");
            };
            esdf.update_if_needed(&gv, pos, map_gen, gf_rev);
            ctrl.step(
                pos,
                yaw,
                vel,
                ref_path,
                goal,
                None,
                false,
                t,
                &mppi_cfg,
                &gv,
                &esdf,
            )
        });

        let (raw_cmd, frozen, margin_escaping) = match outcome {
            Mppi3dStepOutcome::Reached => {
                m.reached = true;
                m.elapsed_s = t;
                break;
            }
            Mppi3dStepOutcome::Command {
                twist,
                execution_frozen,
                margin_escaping,
                ..
            } => (twist, execution_frozen, margin_escaping),
            Mppi3dStepOutcome::Blocked(_) => {
                m.replan_fails += 1;
                (LtNavTwist::default(), false, false)
            }
        };
        if frozen != prev_frozen {
            m.align_toggles += 1;
            prev_frozen = frozen;
        }

        // Independent 50 Hz 3D safety braking gate (exact same contract as bin/navd.rs).
        let eval_in = build_final_eval_input(
            &cfg,
            enums::NavigationControlMode::AUTONOMY,
            true,
            false,
            false,
            false,
            raw_cmd,
            vel,
            true,
            Some((pos, yaw)),
            None,
            false,
        );
        let dec = scene.evaluate_safety(&eval_in, &geofence, !margin_escaping, t);
        let cmd = if dec.stopped != 0 {
            if linear_speed(raw_cmd) > 1e-4 || raw_cmd.wz.abs() > 1e-4 {
                m.safety_stops += 1;
            }
            ctrl.reset_shaper();
            LtNavTwist::default()
        } else {
            dec.cmd
        };

        m.max_wz_step = m.max_wz_step.max((cmd.wz - prev_cmd_wz).abs());
        prev_cmd_wz = cmd.wz;
        let s = if cmd.wz > 0.12 {
            1
        } else if cmd.wz < -0.12 {
            -1
        } else {
            0
        };
        if s != 0 && prev_wz_sign != 0 && s != prev_wz_sign {
            m.wz_sign_flips += 1;
        }
        if s != 0 {
            prev_wz_sign = s;
        }

        let alpha = if lag_tau_s > 1e-6 {
            (dt / lag_tau_s).clamp(0.05, 1.0)
        } else {
            1.0
        };
        vel.vx += alpha * (cmd.vx - vel.vx);
        vel.vy += alpha * (vy_gain * cmd.vy - vel.vy);
        vel.wz += alpha * (cmd.wz - vel.wz);
        let c = yaw.cos();
        let sn = yaw.sin();
        pos[0] += (c * vel.vx - sn * vel.vy) * dt;
        pos[1] += (sn * vel.vx + c * vel.vy) * dt;
        yaw = normalize_angle(yaw + vel.wz * dt);
        m.elapsed_s = t;
    }
    m.final_dist_m = (goal[0] - pos[0]).hypot(goal[1] - pos[1]);
    m
}

// Full 3D ESDF + 3D MPPI + 50 Hz evaluate_safety closed-loop check across tight spaces
// and a sudden unmapped obstacle with realistic actuator lag and ±1.5 cm LiDAR jitter.
#[test]
fn mppi_tight_spaces_and_sudden_pillar_steady() {
    // 1. 0.90 m 90 deg L-corridor.
    let mut pts_090 = Vec::new();
    add_box_pts(&mut pts_090, -0.5, 2.2, -0.90, -0.45);
    add_box_pts(&mut pts_090, 1.75, 2.2, -0.90, 3.2);
    add_box_pts(&mut pts_090, -0.5, 0.85, 0.45, 3.2);
    let ref_l = vec![
        [0.0, 0.0, 0.45],
        [1.30, 0.0, 0.45],
        [1.30, 2.80, 0.45],
    ];
    let ml = run_mppi_closed_loop(
        &pts_090,
        [0.0, 0.0, 0.45],
        0.0,
        &ref_l,
        [1.30, 2.80, 0.45],
        16.0,
        0.10,
        0.35,
        0.015,
    );
    assert!(ml.reached, "MPPI 0.90 m L-corridor did not reach: {ml:?}");
    assert!(ml.wz_sign_flips <= 2, "MPPI L-corridor yaw flips: {ml:?}");
    assert_eq!(ml.safety_stops, 0, "MPPI L-corridor safety stops: {ml:?}");

    // 2. 45 deg narrow doorway.
    let mut door_pts = Vec::new();
    add_box_pts(&mut door_pts, 0.90, 1.35, 0.48, 2.20);
    add_box_pts(&mut door_pts, 0.90, 1.35, -2.20, -0.48);
    let door_ref = vec![
        [0.0, -0.55, 0.45],
        [0.55, -0.15, 0.45],
        [1.15, 0.0, 0.45],
        [2.8, 0.0, 0.45],
    ];
    let md = run_mppi_closed_loop(
        &door_pts,
        [0.0, -0.55, 0.45],
        -0.25,
        &door_ref,
        [2.8, 0.0, 0.45],
        14.0,
        0.10,
        0.35,
        0.015,
    );
    assert!(md.reached, "MPPI doorway did not reach: {md:?}");
    assert!(md.wz_sign_flips <= 2, "MPPI doorway yaw flips: {md:?}");
    assert_eq!(md.safety_stops, 0, "MPPI doorway safety stops: {md:?}");

    // 3. 10 m narrow hallway with two alternating 0.90 m pinch points + LiDAR jitter.
    let mut hall_pts = Vec::new();
    add_box_pts(&mut hall_pts, -0.5, 10.6, 0.68, 1.00);
    add_box_pts(&mut hall_pts, -0.5, 10.6, -1.00, -0.68);
    add_box_pts(&mut hall_pts, 3.20, 3.60, -0.68, -0.22);
    add_box_pts(&mut hall_pts, 6.60, 7.00, 0.22, 0.68);
    let hall_ref = vec![
        [0.0, 0.0, 0.45],
        [2.4, 0.0, 0.45],
        [3.4, 0.23, 0.45],
        [5.0, 0.0, 0.45],
        [6.8, -0.23, 0.45],
        [7.8, 0.0, 0.45],
        [10.0, 0.0, 0.45],
    ];
    let mh = run_mppi_closed_loop(
        &hall_pts,
        [0.0, 0.0, 0.45],
        0.0,
        &hall_ref,
        [10.0, 0.0, 0.45],
        24.0,
        0.10,
        0.35,
        0.015,
    );
    assert!(mh.reached, "MPPI 10 m hall did not reach: {mh:?}");
    assert_eq!(mh.safety_stops, 0, "MPPI 10 m hall safety stops: {mh:?}");

    // 4. Sudden unmapped centered pillar directly on the straight reference path.
    let mut pillar_pts = Vec::new();
    add_box_pts(&mut pillar_pts, -0.5, 4.2, 1.35, 1.65);
    add_box_pts(&mut pillar_pts, -0.5, 4.2, -1.65, -1.35);
    add_box_pts(&mut pillar_pts, 1.45, 1.75, -0.16, 0.16);
    let pillar_ref = vec![[0.0, 0.0, 0.45], [3.5, 0.0, 0.45]];
    let mp = run_mppi_closed_loop(
        &pillar_pts,
        [0.0, 0.0, 0.45],
        0.0,
        &pillar_ref,
        [3.5, 0.0, 0.45],
        14.0,
        0.10,
        0.35,
        0.015,
    );
    assert!(mp.reached, "MPPI sudden centered pillar did not reach: {mp:?}");
    assert_eq!(mp.safety_stops, 0, "MPPI pillar safety stops: {mp:?}");
}

// End-to-end 10 Hz 3D LiDAR -> ObstacleScene3D (MotionLayer + ghost clearing + LocalObstacleMap)
// -> LocalEsdf3d -> Mppi3dController -> 50 Hz evaluate_safety with 100 ms command delay, 180 ms
// actuator lag, and 0.35 lateral gain across both head-on and crossing pedestrians.
#[test]
fn mppi_lidar_dynamic_e2e() {
    fn append_wall(pts: &mut Vec<[f32; 3]>, x0: f32, y0: f32, x1: f32, y1: f32) {
        let len = (x1 - x0).hypot(y1 - y0);
        let steps = (len / 0.08).ceil().max(1.0) as usize;
        for i in 0..=steps {
            let f = i as f32 / steps as f32;
            let x = x0 + f * (x1 - x0);
            let y = y0 + f * (y1 - y0);
            for iz in 2..=18 {
                pts.push([x, y, iz as f32 * 0.10]);
            }
        }
    }
    fn append_ped(pts: &mut Vec<[f32; 3]>, cx: f64, cy: f64, r: f64, ang_steps: usize) {
        for ang_i in 0..ang_steps {
            let a = (ang_i as f64) * (2.0 * std::f64::consts::PI / ang_steps as f64);
            let x = (cx + r * a.cos()) as f32;
            let y = (cy + r * a.sin()) as f32;
            for iz in 2..=14 {
                pts.push([x, y, iz as f32 * 0.08]);
            }
        }
    }
    fn run_e2e(
        half_width: f64,
        goal_x: f64,
        ang_steps: usize,
        ped_fn: impl Fn(f64) -> (f64, f64, bool),
    ) -> (bool, f64, usize, usize, usize) {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.live_obstacle_inflation_radius_m = 0.31;
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        cfg.collision_clearance_below_m = 0.05;
        cfg.collision_clearance_above_m = 0.35;
        cfg.sensor_offset_z_m = 0.39;
        cfg.octo_options.support_height_m = 0.39;
        cfg.max_speed_mps = 0.85;
        cfg.max_accel_mps2 = 1.0;
        cfg.max_yaw_rate_rad_s = 1.1;
        cfg.max_yaw_accel_rad_s2 = 3.0;

        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut esdf = LocalEsdf3d::default();
        let mut ctrl = Mppi3dController::new();
        let mut mppi_cfg = cfg.mppi_config(0.25, None);
        mppi_cfg.max_lateral_mps = 0.30;

        let mut static_pts = Vec::new();
        append_wall(&mut static_pts, -0.5, -half_width as f32, (goal_x + 0.9) as f32, -half_width as f32);
        append_wall(&mut static_pts, -0.5, half_width as f32, (goal_x + 0.9) as f32, half_width as f32);
        append_wall(&mut static_pts, (goal_x + 0.8) as f32, -half_width as f32, (goal_x + 0.8) as f32, half_width as f32);
        for ix in -1..=((goal_x * 4.0) as i32 + 4) {
            for iy in -((half_width * 4.0) as i32)..=((half_width * 4.0) as i32) {
                static_pts.push([ix as f32 * 0.25, iy as f32 * 0.25, 0.0]);
            }
        }

        let mut pos = [0.0, 0.0, 0.39];
        let mut yaw = 0.0_f64;
        let ref_path = [[0.0, 0.0, 0.39], [goal_x * 0.5, 0.0, 0.39], [goal_x, 0.0, 0.39]];
        let goal = [goal_x, 0.0, 0.39];
        for k in 0..4 {
            let t = 0.1 * (k as f64 + 1.0);
            let mut frame = static_pts.clone();
            let shift = (k * 137) % frame.len().max(1);
            frame.rotate_left(shift);
            scene.ingest_cloud(pos, &make_cloud(&frame, t), t, t);
        }

        let mut delay_q: VecDeque<LtNavTwist> = VecDeque::from(vec![LtNavTwist::default(); 5]);
        let mut vel = LtNavTwist::default();
        let mut reached = false;
        let mut min_sep = f64::INFINITY;
        let mut wall_hits = 0usize;
        let mut max_dyn = 0usize;
        let mut max_pred = 0usize;
        let dt = 0.02;

        for tick in 1..=600 {
            let sim_t = tick as f64 * dt;
            let t = 0.5 + sim_t;
            let (px, py, vis) = ped_fn(sim_t);
            if tick % 5 == 1 {
                let mut pts = static_pts.clone();
                let shift = (tick * 137) % pts.len().max(1);
                pts.rotate_left(shift);
                if vis {
                    append_ped(&mut pts, px, py, 0.22, ang_steps);
                }
                scene.ingest_cloud(pos, &make_cloud(&pts, t), t, t);
                max_dyn = max_dyn.max(scene.dynamic_cluster_count());
                max_pred = max_pred.max(scene.predicted_volume_count());
            }
            let map_gen = scene.generation();
            let gf_rev = geofence.revision();
            let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
                let gv = view.unwrap();
                let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
                esdf.update_if_needed_for_z_range(&gv, pos, z_lo, z_hi, map_gen, gf_rev);
                ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &mppi_cfg, &gv, &esdf)
            });
            let (raw_cmd, margin_esc) = match outcome {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => (twist, margin_escaping),
                Mppi3dStepOutcome::Blocked(_) => (LtNavTwist::default(), false),
            };
            let eval_in = build_final_eval_input(
                &cfg,
                enums::NavigationControlMode::AUTONOMY,
                true,
                false,
                false,
                false,
                raw_cmd,
                vel,
                true,
                Some((pos, yaw)),
                None,
                false,
            );
            let enforce = !margin_esc
                && (ctrl.consecutive_blocked() > 0
                    || ctrl.last_yaw_error_rad().abs() > cfg.heading_align_enter_rad);
            let dec = scene.evaluate_safety(&eval_in, &geofence, enforce, t);
            let cmd = if dec.stopped != 0 {
                ctrl.reset_shaper();
                LtNavTwist::default()
            } else {
                dec.cmd
            };
            delay_q.push_back(cmd);
            let delayed = delay_q.pop_front().unwrap_or_default();
            let alpha = dt / 0.18;
            vel.vx += alpha * (delayed.vx - vel.vx);
            vel.vy += alpha * (0.35 * delayed.vy - vel.vy);
            vel.wz += alpha * (delayed.wz - vel.wz);
            pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
            pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
            yaw = normalize_angle(yaw + vel.wz * dt);

            let (s, c) = yaw.sin_cos();
            if (pos[1] + 0.17 * s).abs() + 0.31 > half_width + 0.01
                || (pos[1] - 0.17 * s).abs() + 0.31 > half_width + 0.01
            {
                wall_hits += 1;
            }
            if vis {
                let fsep = (pos[0] + 0.17 * c - px).hypot(pos[1] + 0.17 * s - py);
                let rsep = (pos[0] - 0.17 * c - px).hypot(pos[1] - 0.17 * s - py);
                min_sep = min_sep.min(fsep.min(rsep));
            }
        }
        (reached, min_sep, wall_hits, max_dyn, max_pred)
    }

    // 1. Head-on 0.85 m/s pedestrian in 2.2 m hallway.
    let (r_ho, sep_ho, w_ho, dyn_ho, pred_ho) =
        run_e2e(1.10, 3.6, 28, |t| (3.4 - 0.85 * t, 0.05, true));
    assert!(
        r_ho && w_ho == 0 && sep_ho >= 0.53 && dyn_ho >= 1 && pred_ho >= 1,
        "E2E LiDAR head-on failed: reach={r_ho} sep={sep_ho:.3} wall={w_ho} dyn={dyn_ho} pred={pred_ho}"
    );

    // 2. Lateral crossing 0.80 m/s pedestrian in 2.4 m hallway.
    let (r_cr, sep_cr, w_cr, dyn_cr, pred_cr) = run_e2e(1.20, 3.6, 28, |t| {
        let py = -1.0 + 0.80 * t;
        (1.8, py, py.abs() < 1.15)
    });
    assert!(
        r_cr && w_cr == 0 && sep_cr >= 0.53 && dyn_cr >= 1 && pred_cr >= 1,
        "E2E LiDAR crossing failed: reach={r_cr} sep={sep_cr:.3} wall={w_cr} dyn={dyn_cr} pred={pred_cr}"
    );

    // 3. Real LiDAR 90 deg juke: MotionLayer keeps track confirmed across sudden turn.
    let (r_jk, sep_jk, w_jk, dyn_jk, pred_jk) = run_e2e(1.20, 3.6, 28, |t| {
        if t < 1.5 {
            (3.2 - 0.75 * t, 0.05, true)
        } else {
            let py = 0.05 - 0.75 * (t - 1.5);
            (3.2 - 0.75 * 1.5, py, py.abs() < 1.12)
        }
    });
    assert!(
        r_jk && w_jk == 0 && sep_jk >= 0.53 && dyn_jk >= 1 && pred_jk >= 1,
        "E2E LiDAR 90 deg juke failed: reach={r_jk} sep={sep_jk:.3} wall={w_jk} dyn={dyn_jk} pred={pred_jk}"
    );

    // 4. Real LiDAR sudden stop on centerline: hands off cleanly to LocalObstacleMap without invisibility.
    let (r_st, sep_st, w_st, dyn_st, pred_st) = run_e2e(1.20, 3.6, 28, |t| {
        if t < 1.4 {
            (1.8, -1.0 + 0.75 * t, true)
        } else {
            (1.8, -1.0 + 0.75 * 1.4, true)
        }
    });
    assert!(
        r_st && w_st == 0 && sep_st >= 0.53 && dyn_st >= 1 && pred_st >= 1,
        "E2E LiDAR sudden stop failed: reach={r_st} sep={sep_st:.3} wall={w_st} dyn={dyn_st} pred={pred_st}"
    );

    // 5. Real LiDAR sparse 10-point pedestrian (~13.6 cm chord gap): 0.08 m MotionLayer + 1536 rays stays locked.
    let (r_sp, sep_sp, w_sp, dyn_sp, pred_sp) =
        run_e2e(1.15, 3.6, 10, |t| (3.4 - 0.85 * t, 0.05, true));
    assert!(
        r_sp && w_sp == 0 && sep_sp >= 0.53 && dyn_sp >= 1 && pred_sp >= 1,
        "E2E LiDAR sparse pedestrian failed: reach={r_sp} sep={sep_sp:.3} wall={w_sp} dyn={dyn_sp} pred={pred_sp}"
    );

    // 6. Real 10 Hz LiDAR narrow choke (1.15 m) + wide bay (2.4 m): reverse-yield out of choke,
    // swing cleanly into wide-bay shoulder for >= 0.55 m clearance, then resume to goal.
    {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.05;
        cfg.live_obstacle_inflation_radius_m = 0.31;
        cfg.collision_cylinder_radius_m = 0.31;
        cfg.collision_cylinder_offset_m = 0.17;
        cfg.collision_clearance_below_m = 0.05;
        cfg.collision_clearance_above_m = 0.35;
        cfg.sensor_offset_z_m = 0.39;
        cfg.octo_options.support_height_m = 0.39;
        cfg.max_speed_mps = 0.85;
        cfg.max_accel_mps2 = 1.0;
        cfg.max_yaw_rate_rad_s = 1.1;
        cfg.max_yaw_accel_rad_s2 = 3.0;

        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut esdf = LocalEsdf3d::default();
        let mut ctrl = Mppi3dController::new();
        let mut mppi_cfg = cfg.mppi_config(0.25, None);
        mppi_cfg.max_lateral_mps = 0.30;

        let mut static_pts = Vec::new();
        let bay_hw = 1.20_f32;
        let choke_hw = 0.575_f32;
        // Wide entry bay [-1.6, 0.5], narrow choke [0.5, 3.5], wide exit bay [3.5, 4.6].
        append_wall(&mut static_pts, -1.6, -bay_hw, 0.5, -bay_hw);
        append_wall(&mut static_pts, -1.6, bay_hw, 0.5, bay_hw);
        append_wall(&mut static_pts, -1.6, -bay_hw, -1.6, bay_hw);
        append_wall(&mut static_pts, 0.5, -bay_hw, 0.5, -choke_hw);
        append_wall(&mut static_pts, 0.5, choke_hw, 0.5, bay_hw);
        append_wall(&mut static_pts, 0.5, -choke_hw, 3.5, -choke_hw);
        append_wall(&mut static_pts, 0.5, choke_hw, 3.5, choke_hw);
        append_wall(&mut static_pts, 3.5, -bay_hw, 3.5, -choke_hw);
        append_wall(&mut static_pts, 3.5, choke_hw, 3.5, bay_hw);
        append_wall(&mut static_pts, 3.5, -bay_hw, 4.6, -bay_hw);
        append_wall(&mut static_pts, 3.5, bay_hw, 4.6, bay_hw);
        append_wall(&mut static_pts, 4.6, -bay_hw, 4.6, bay_hw);
        for ix in -6..=18 {
            for iy in -5..=5 {
                static_pts.push([ix as f32 * 0.25, iy as f32 * 0.25, 0.0]);
            }
        }

        let mut pos = [0.70, 0.0, 0.39];
        let mut yaw = 0.0_f64;
        let ref_path = [
            [-0.8, 0.0, 0.39],
            [0.7, 0.0, 0.39],
            [2.2, 0.0, 0.39],
            [3.8, 0.0, 0.39],
        ];
        let goal = [3.8, 0.0, 0.39];
        for k in 0..4 {
            let t = 0.1 * (k as f64 + 1.0);
            let mut frame = static_pts.clone();
            let shift = (k * 137) % frame.len().max(1);
            frame.rotate_left(shift);
            scene.ingest_cloud(pos, &make_cloud(&frame, t), t, t);
        }

        let mut delay_q: VecDeque<LtNavTwist> = VecDeque::from(vec![LtNavTwist::default(); 5]);
        let mut vel = LtNavTwist::default();
        let mut reached = false;
        let mut min_sep = f64::INFINITY;
        let mut min_x = pos[0];
        let mut wall_hits = 0usize;
        let mut max_dyn = 0usize;
        let mut max_pred = 0usize;
        let dt = 0.02;

        for tick in 1..=900 {
            let sim_t = tick as f64 * dt;
            let t = 0.5 + sim_t;
            let px = 3.4 - 0.70 * sim_t;
            let py = 0.04;
            let vis = px > -1.45;
            if tick % 5 == 1 {
                let mut pts = static_pts.clone();
                let shift = (tick * 137) % pts.len().max(1);
                pts.rotate_left(shift);
                if vis {
                    append_ped(&mut pts, px, py, 0.22, 28);
                }
                scene.ingest_cloud(pos, &make_cloud(&pts, t), t, t);
                max_dyn = max_dyn.max(scene.dynamic_cluster_count());
                max_pred = max_pred.max(scene.predicted_volume_count());
            }
            let map_gen = scene.generation();
            let gf_rev = geofence.revision();
            let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
                let gv = view.unwrap();
                let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
                esdf.update_if_needed_for_z_range(&gv, pos, z_lo, z_hi, map_gen, gf_rev);
                ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &mppi_cfg, &gv, &esdf)
            });
            let (raw_cmd, margin_esc) = match outcome {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => (twist, margin_escaping),
                Mppi3dStepOutcome::Blocked(_) => (LtNavTwist::default(), false),
            };
            let eval_in = build_final_eval_input(
                &cfg,
                enums::NavigationControlMode::AUTONOMY,
                true,
                false,
                false,
                false,
                raw_cmd,
                vel,
                true,
                Some((pos, yaw)),
                None,
                false,
            );
            let enforce = !margin_esc
                && (ctrl.consecutive_blocked() > 0
                    || ctrl.last_yaw_error_rad().abs() > cfg.heading_align_enter_rad);
            let dec = scene.evaluate_safety(&eval_in, &geofence, enforce, t);
            let cmd = if dec.stopped != 0 {
                ctrl.reset_shaper();
                LtNavTwist::default()
            } else {
                dec.cmd
            };
            delay_q.push_back(cmd);
            let delayed = delay_q.pop_front().unwrap_or_default();
            let alpha = dt / 0.18;
            vel.vx += alpha * (delayed.vx - vel.vx);
            vel.vy += alpha * (0.35 * delayed.vy - vel.vy);
            vel.wz += alpha * (delayed.wz - vel.wz);
            pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
            pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
            yaw = normalize_angle(yaw + vel.wz * dt);
            min_x = min_x.min(pos[0]);

            let (s, c) = yaw.sin_cos();
            for sign in [1.0_f64, -1.0] {
                let cx = pos[0] + sign * 0.17 * c;
                let cy = pos[1] + sign * 0.17 * s;
                // Exact clearance against narrow choke walls [0.5, 3.5] and wide bay walls.
                let hit_bay = cy.abs() + 0.31 > bay_hw as f64 + 0.03
                    || cx - 0.31 < -1.6 - 0.03
                    || cx + 0.31 > 4.6 + 0.03;
                let hit_choke = if cx >= 0.5 && cx <= 3.5 {
                    cy.abs() + 0.31 > choke_hw as f64 + 0.03
                } else {
                    let edge_x = if cx < 0.5 { 0.5 } else { 3.5 };
                    let edge_y = cy.abs().clamp(choke_hw as f64, bay_hw as f64);
                    (cx - edge_x).hypot(cy.abs() - edge_y) < 0.31 - 0.03
                };
                if hit_bay || hit_choke {
                    wall_hits += 1;
                }
            }
            if vis {
                let fsep = (pos[0] + 0.17 * c - px).hypot(pos[1] + 0.17 * s - py);
                let rsep = (pos[0] - 0.17 * c - px).hypot(pos[1] - 0.17 * s - py);
                min_sep = min_sep.min(fsep.min(rsep));
            }
        }
        assert!(
            reached && wall_hits == 0 && min_sep >= 0.55 && min_x < 0.30 && max_dyn >= 1 && max_pred >= 1,
            "E2E LiDAR narrow choke reverse-yield failed: reach={reached} sep={min_sep:.3} min_x={min_x:.2} wall={wall_hits} dyn={max_dyn} pred={max_pred}"
        );
    }
}
