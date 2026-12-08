use super::*;
use lingtu_nav_geom::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};

fn make_grid_with_predictions(
    inflated: &[u8],
    measured: &[u8],
    sx: i32,
    sy: i32,
    sz: i32,
    res: f64,
    robot_pos: [f64; 3],
    robot_yaw: f64,
    predictions: Vec<LtScanPrediction>,
) -> ScanGrid {
    let cfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: res,
        cylinder_offset: 0.23,
        cylinder_radius: 0.32,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.8,
        max_departure_yaw_rate_rad_s: 1.0,
        heading_sweep_padding: 0.0,
        robot_yaw,
        robot_pos,
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-(sx as f64) * res * 0.5, -(sy as f64) * res * 0.5, 0.0],
        aabb_max: [(sx as f64) * res * 0.5, (sy as f64) * res * 0.5, (sz as f64) * res],
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: inflated.as_ptr(),
        inflated_bytes: inflated.len(),
        measured_bits: measured.as_ptr(),
        measured_bytes: measured.len(),
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), predictions, None, None)
}

fn make_grid(
    inflated: &[u8],
    measured: &[u8],
    sx: i32,
    sy: i32,
    sz: i32,
    res: f64,
    robot_pos: [f64; 3],
    robot_yaw: f64,
) -> ScanGrid {
    make_grid_with_predictions(inflated, measured, sx, sy, sz, res, robot_pos, robot_yaw, Vec::new())
}

fn paint_box(
    buf: &mut [u8],
    sx: i32,
    sy: i32,
    sz: i32,
    res: f64,
    min_xyz: [f64; 3],
    max_xyz: [f64; 3],
) {
    let ax = -(sx as f64) * res * 0.5;
    let ay = -(sy as f64) * res * 0.5;
    for z in 0..sz {
        let cz = (z as f64 + 0.5) * res;
        if cz < min_xyz[2] || cz > max_xyz[2] {
            continue;
        }
        for y in 0..sy {
            let cy = ay + (y as f64 + 0.5) * res;
            if cy < min_xyz[1] || cy > max_xyz[1] {
                continue;
            }
            for x in 0..sx {
                let cx = ax + (x as f64 + 0.5) * res;
                if cx < min_xyz[0] || cx > max_xyz[0] {
                    continue;
                }
                let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize)
                    + (x as usize);
                buf[idx >> 3] |= 1u8 << (idx & 7);
            }
        }
    }
}

// Verifies narrow U-pocket triggers Phase A backup (-X) above deadband then transitions to Rotate.
// A tight pocket backs out first, then rotates toward the open side.
#[test]
fn pocket_escape() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Tight U-pocket facing +Y: walls at x=-0.45, x=+0.45, front y=+0.72 (inflated +0.10).
    paint_box(&mut inf, sx, sy, sz, res, [-0.65, -0.55, 0.2], [-0.40, 0.85, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [0.40, -0.55, 0.2], [0.65, 0.85, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [-0.65, 0.62, 0.2], [0.65, 0.85, 0.9]);

    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    let g0 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.5 * PI);
    let s0 = rec.step(Some(&g0.view(bits)), [0.0, 0.0, 0.5], 0.5 * PI, 0.8, 1.0, 0.5);
    assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert_eq!(s0.reason_code, LT_RECOVERY_REASON_ESCAPE_RUNNING);
    assert!(s0.cmd.vx <= -0.18, "expected -X backup, got {}", s0.cmd.vx);

    // Once backed clear of the U-pocket walls (y = -1.2), turn opens and switches to Rotate.
    let g1 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, -1.2, 0.5], 0.5 * PI);
    let s1 = rec.step(Some(&g1.view(bits)), [0.0, -1.2, 0.5], 0.5 * PI, 0.8, 2.5, 0.5);
    assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s1.phase, LT_RECOVERY_PHASE_ROTATE);
    assert!(s1.cmd.wz.abs() >= 0.35);
}

// Verifies static blockage timeout fires only when prediction_count == 0 and decelerated.
// Holds while predictions exist; a static blockage escalates after the timeout.
#[test]
fn gate_escalation() {
    let mut gate = BlockageGate::default();
    let mut inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 1.0,
        recovery_check_step: 0.25,
        heading_error_threshold: 0.5,
        plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
        local_plan_failed: 1,
        near_field_stop: 1,
        stair_ordinary: 1,
        prediction_count: 1,
        ..LtNavBlockageGateInput::default()
    };
    let o0 = gate.step(&inp, None, None, &[]);
    assert_eq!(o0.action, LT_BLOCKAGE_ACTION_CONTINUE);
    inp.timestamp_s = 3.0;
    let o1 = gate.step(&inp, None, None, &[]);
    assert_eq!(o1.action, LT_BLOCKAGE_ACTION_CONTINUE);

    // Clear prediction -> static timeout accumulates and triggers stuck escalation.
    inp.prediction_count = 0;
    inp.timestamp_s = 3.1;
    assert_eq!(gate.step(&inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
    inp.timestamp_s = 4.2;
    assert_eq!(gate.step(&inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
}

// A bystander pedestrian 3 m off to the side must not reset static blockage escalation,
// while a pedestrian intersecting the upcoming corridor still pauses escalation.
#[test]
fn bystander_pred_keeps_static_timer() {
    let (sx, sy, sz, res) = (80, 80, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let route = [0.0, 0.0, 0.5, 3.0, 0.0, 0.5];

    let g_side = make_grid_with_predictions(
        &inf,
        &meas,
        sx,
        sy,
        sz,
        res,
        [0.0, 0.0, 0.5],
        0.0,
        vec![LtScanPrediction {
            start_x: 1.0,
            start_y: 3.0,
            end_x: 2.0,
            end_y: 3.0,
            radius: 0.40,
            min_z: 0.0,
            max_z: 1.8,
        }],
    );
    let view_side = g_side.view(bits);
    let mut gate = BlockageGate::default();
    let mut inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 1.0,
        recovery_check_step: 0.25,
        heading_error_threshold: 0.5,
        robot_pos: [0.0, 0.0, 0.5],
        plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
        local_plan_failed: 1,
        near_field_stop: 1,
        stair_ordinary: 1,
        prediction_count: 1,
        ..LtNavBlockageGateInput::default()
    };
    assert_eq!(
        gate.step(&inp, Some(&view_side), Some(&view_side), &route).action,
        LT_BLOCKAGE_ACTION_CONTINUE
    );
    inp.timestamp_s = 2.2;
    assert_eq!(
        gate.step(&inp, Some(&view_side), Some(&view_side), &route).action,
        LT_BLOCKAGE_ACTION_REPLAN_STUCK
    );

    // Pedestrian directly in the doorway corridor must pause escalation.
    let g_block = make_grid_with_predictions(
        &inf,
        &meas,
        sx,
        sy,
        sz,
        res,
        [0.0, 0.0, 0.5],
        0.0,
        vec![LtScanPrediction {
            start_x: 1.0,
            start_y: 0.0,
            end_x: 1.0,
            end_y: 0.4,
            radius: 0.45,
            min_z: 0.0,
            max_z: 1.8,
        }],
    );
    let view_block = g_block.view(bits);
    inp.timestamp_s = 3.0;
    assert_eq!(
        gate.step(&inp, Some(&view_block), Some(&view_block), &route).action,
        LT_BLOCKAGE_ACTION_CONTINUE
    );
    inp.timestamp_s = 5.0;
    assert_eq!(
        gate.step(&inp, Some(&view_block), Some(&view_block), &route).action,
        LT_BLOCKAGE_ACTION_CONTINUE
    );
}

// Transient narrow-corridor occlusion dwells briefly before failing and resumes escape once clear.
#[test]
fn surrounded_dwell_recovery() {
    let (sx, sy, sz, res) = (80, 80, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut boxed = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Fully boxed in around origin (0, 0).
    paint_box(&mut boxed, sx, sy, sz, res, [-0.65, -0.65, 0.2], [0.65, 0.65, 0.9]);

    let bits_boxed = ScanBitmaps {
        inflated: &boxed,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    let g_boxed = make_grid(&boxed, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let s0 = rec.step(Some(&g_boxed.view(bits_boxed)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s0.cmd.vx, 0.0);
    assert_eq!(s0.cmd.wz, 0.0);

    // Next scan clears -X exit within dwell window -> immediately resumes linear escape.
    let mut cleared = boxed.clone();
    // Paint walls only in +X, +Y, -Y, leaving -X corridor open.
    cleared.fill(0);
    paint_box(&mut cleared, sx, sy, sz, res, [-0.65, -0.65, 0.2], [0.65, -0.40, 0.9]);
    paint_box(&mut cleared, sx, sy, sz, res, [-0.65, 0.40, 0.2], [0.65, 0.65, 0.9]);
    paint_box(&mut cleared, sx, sy, sz, res, [0.40, -0.65, 0.2], [0.65, 0.65, 0.9]);
    let bits_open = ScanBitmaps {
        inflated: &cleared,
        measured: &meas,
    };
    let g_open = make_grid(&cleared, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let s1 = rec.step(Some(&g_open.view(bits_open)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.2, 0.5);
    assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s1.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert!(s1.cmd.vx <= -0.18, "expected -X backup after clear, got {}", s1.cmd.vx);

    // Persistently boxed past SURROUNDED_DWELL_S -> reports SURROUNDED_BLOCKED.
    let mut rec_blocked = RotateRecovery::new(LtNavRecoveryConfig::default());
    let _ = rec_blocked.step(Some(&g_boxed.view(bits_boxed)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    let s_end = rec_blocked.step(Some(&g_boxed.view(bits_boxed)), [0.0, 0.0, 0.5], 0.0, 0.8, 2.0, 0.5);
    assert_eq!(s_end.status, LT_RECOVERY_STATUS_BLOCKED);
    assert_eq!(s_end.reason_code, LT_RECOVERY_REASON_SURROUNDED_BLOCKED);
}

// Blocked rotation inside a slot resumes backing out rather than quitting early at the mouth.
#[test]
fn blocked_rotate_resumes_escape() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Inflated tight slot (±0.58 m walls - 0.40 m inflation = ±0.18 m), open toward -X.
    paint_box(&mut inf, sx, sy, sz, res, [-0.35, -0.50, 0.2], [0.85, -0.18, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [-0.35, 0.18, 0.2], [0.85, 0.50, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [0.35, -0.50, 0.2], [0.85, 0.50, 0.9]);

    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    // Simulate starting inside ROTATE at x = -0.15 after prior 0.40 m backup.
    rec.active = true;
    rec.phase = LT_RECOVERY_PHASE_ROTATE;
    rec.prior_escape_moved_m = 0.40;
    rec.start_time_s = 1.0;
    rec.phase_start_time_s = 2.0;
    rec.last_yaw = 0.0;
    rec.dir = 1;
    rec.flipped = true;

    // Step rotation until +dir hits right/left wall, flips, hits opposite wall, and resumes -X escape.
    let mut yaw = 0.0_f64;
    let mut t = 2.0_f64;
    let mut resumed_step = None;
    for _ in 0..20 {
        let g_mouth = make_grid(&inf, &meas, sx, sy, sz, res, [-0.15, 0.0, 0.5], yaw);
        let step = rec.step(Some(&g_mouth.view(bits)), [-0.15, 0.0, 0.5], yaw, 0.8, t, 0.5);
        assert_eq!(step.status, LT_RECOVERY_STATUS_RUNNING);
        if step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE {
            resumed_step = Some(step);
            break;
        }
        yaw += step.cmd.wz * 0.25;
        t += 0.25;
    }
    let step = resumed_step.expect("blocked ROTATE should resume ESCAPE_TRANSLATE");
    assert!(step.cmd.vx <= -0.18, "expected -X resume, got {}", step.cmd.vx);
}

// Robot parked close to one wall sidesteps away to open a safe in-place turn.
#[test]
fn wall_sidestep_opens_turn() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Inflated left wall at y >= +0.18 blocks 90 deg turn; right side (-Y) is open.
    paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [2.0, 0.80, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.set_goal_hint(Some([-0.8, 0.0, 0.5]));
    let g0 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let s0 = rec.step(Some(&g0.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert!(
        s0.cmd.vy <= -0.10,
        "expected escape moving right (-Y) away from left wall, got {:?}",
        s0.cmd
    );

    // After following the commanded escape for 0.30 m, turn opens and recovery rotates.
    let spd = s0.cmd.vx.hypot(s0.cmd.vy);
    let p1 = [0.30 * s0.cmd.vx / spd, 0.30 * s0.cmd.vy / spd, 0.5];
    let g1 = make_grid(&inf, &meas, sx, sy, sz, res, p1, 0.0);
    let s1 = rec.step(Some(&g1.view(bits)), p1, 0.0, 0.8, 2.2, 0.5);
    assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s1.phase, LT_RECOVERY_PHASE_ROTATE);
    assert!(s1.cmd.wz.abs() >= 0.35);
}

// Sustained narrow corridor with behind-robot close goal backs toward goal and caps extension.
#[test]
fn corridor_behind_goal_backs() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Both walls at y = +/-0.18 across x in [-2.0, +2.0]; body fits along X, cannot spin.
    paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [2.0, 0.80, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [-2.0, -0.80, 0.2], [2.0, -0.18, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.set_goal_hint(Some([-0.65, 0.0, 0.5]));
    let g0 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let s0 = rec.step(Some(&g0.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert!(s0.cmd.vx <= -0.18, "expected -X toward behind goal, got {:?}", s0.cmd);

    // Once arrived at the behind goal (-0.65), recovery finishes instead of overshooting.
    let g1 = make_grid(&inf, &meas, sx, sy, sz, res, [-0.65, 0.0, 0.5], 0.0);
    let s1 = rec.step(Some(&g1.view(bits)), [-0.65, 0.0, 0.5], 0.0, 0.8, 3.0, 0.5);
    assert_eq!(s1.status, LT_RECOVERY_STATUS_DONE);
    assert_eq!(s1.reason_code, LT_RECOVERY_REASON_ESCAPE_DONE);
}

// Narrow corridor that opens into a wide bay just ahead steps forward to open a 180 deg turn.
#[test]
fn corridor_front_bay_opens_turn() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Narrow walls flank the robot up to x = +0.25; x >= +0.55 is a wide open bay.
    paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [0.25, 0.80, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [-2.0, -0.80, 0.2], [0.25, -0.18, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.set_goal_hint(Some([-1.8, 0.0, 0.5]));
    let g0 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let s0 = rec.step(Some(&g0.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert!(
        s0.cmd.vx >= 0.18,
        "expected +X step into front turning bay, got {:?}",
        s0.cmd
    );

    // Once inside the wide front bay, turn opens and recovery rotates toward the goal.
    let g1 = make_grid(&inf, &meas, sx, sy, sz, res, [0.65, 0.0, 0.5], 0.0);
    let s1 = rec.step(Some(&g1.view(bits)), [0.65, 0.0, 0.5], 0.0, 0.8, 3.0, 0.5);
    assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s1.phase, LT_RECOVERY_PHASE_ROTATE);
    assert!(s1.cmd.wz.abs() >= 0.35);
}

// Turn-blocked pure-yaw alignment escalates promptly (<= 0.6 s) without stalling 1.5 s.
#[test]
fn turn_block_fast_timeout() {
    let (sx, sy, sz, res) = (80, 80, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, sx, sy, sz, res, [-1.5, 0.18, 0.2], [1.5, 0.80, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [-1.5, -0.80, 0.2], [1.5, -0.18, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let grid = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let view = grid.view(bits);

    let mut gate = BlockageGate::default();
    let mut inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 1.5,
        recovery_check_step: 0.25,
        heading_error_threshold: 0.8,
        direction_error: PI,
        heading_error_rad: PI,
        robot_pos: [0.0, 0.0, 0.5],
        robot_yaw: 0.0,
        cmd_wz: 1.0,
        plan_status: LT_LOCAL_PLAN_STATUS_READY,
        plan_ready: 1,
        stair_ordinary: 1,
        execution_frozen: 1,
        ..LtNavBlockageGateInput::default()
    };
    let o0 = gate.step(&inp, Some(&view), Some(&view), &[]);
    assert_eq!(o0.action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);

    inp.timestamp_s = 1.65;
    let o1 = gate.step(&inp, Some(&view), Some(&view), &[]);
    assert_eq!(o1.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
}

// Confirmed turn-blocked stop never synthesizes yaw velocity and escalates within 0.6 s.
#[test]
fn turn_block_keeps_zero_wz() {
    let mut gate = BlockageGate::default();
    let mut inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 1.5,
        recovery_check_step: 0.25,
        heading_error_threshold: 0.785,
        direction_error: 1.0,
        heading_error_rad: 1.0,
        cmd_wz: 0.0,
        plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
        plan_ready: 0,
        local_plan_failed: 1,
        near_field_stop: 1,
        stair_ordinary: 1,
        ..LtNavBlockageGateInput::default()
    };
    let o0 = gate.step_turn_blocked(&inp);
    assert_eq!(o0.action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);
    assert_eq!(o0.align_turn_blocked, 1);
    assert_eq!(o0.cmd_wz, 0.0);

    inp.timestamp_s = 1.65;
    let o1 = gate.step_turn_blocked(&inp);
    assert_eq!(o1.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
    assert_eq!(o1.cmd_wz, 0.0);
}

// Front wall with open left/right turn space rotates in place toward the clearer side first.
#[test]
fn front_wall_rotates_first() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Front wall at x in [0.42, 0.90] (beyond pose_clear, within 0.48 m front probe).
    paint_box(&mut inf, sx, sy, sz, res, [0.42, -1.5, 0.2], [0.90, 1.5, 0.9]);
    // Closer wall on the left (+Y at y >= 0.65) leaves right (-Y) wider for turning/exit.
    paint_box(&mut inf, sx, sy, sz, res, [-1.5, 0.65, 0.2], [0.90, 1.5, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let grid = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.set_goal_hint(Some([3.0, 0.0, 0.5]));
    let s0 = rec.step(Some(&grid.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s0.phase, LT_RECOVERY_PHASE_ROTATE);
    assert_eq!(s0.cmd.vx, 0.0);
    assert_eq!(s0.cmd.vy, 0.0);
    assert!(s0.cmd.wz <= -0.35, "expected right turn into open -Y exit, got {}", s0.cmd.wz);
}

// Grazing a front-left obstacle margin sidesteps right instead of blindly reversing -X.
#[test]
fn margin_grazing_sidesteps() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Box overlaps front-left inflated boundary cell at (+0.23, 0.0), leaving -Y and -X departure clear.
    paint_box(&mut inf, sx, sy, sz, res, [0.18, 0.01, 0.2], [0.85, 0.85, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let grid = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.set_goal_hint(Some([3.0, 0.0, 0.5]));
    let s0 = rec.step(Some(&grid.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert!(s0.cmd.vy <= -0.12, "expected right sidestep (-Y), got {:?}", s0.cmd);
    assert!(s0.cmd.vx > -0.10, "expected no blind -X reverse, got {:?}", s0.cmd);
}

// One-sided narrow blockage caps linear backup at <= 0.70 m rather than reversing 3.0 m.
#[test]
fn open_side_caps_reverse() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    // Left wall only (y >= 0.18), right side (-Y) is open so robot is NOT in a bilateral slot.
    paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [2.0, 0.90, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.active = true;
    rec.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
    rec.start_time_s = 1.0;
    rec.phase_start_time_s = 1.0;
    rec.escape_start_pos = [0.0, 0.0, 0.5];
    rec.escape_world_dx = -1.0;
    rec.escape_world_dy = 0.0;
    rec.escape_target_dist_m = 0.35;
    rec.tried_escape_dirs[7] = true;

    // After 0.70 m of reverse, non-bilateral cap ends extension (transitions rather than extending to 3.0 m).
    let pos = [-0.72, 0.0, 0.5];
    let g = make_grid(&inf, &meas, sx, sy, sz, res, pos, 0.0);
    let s = rec.step(Some(&g.view(bits)), pos, 0.0, 0.8, 3.0, 0.5);
    assert_ne!(s.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE, "expected cap <= 0.70 m to stop linear reverse");
}

// Completing a full escape leg advances escape_shift rather than resetting retry rotation to index 0.
#[test]
fn retry_rotates_escape_dir() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    let g = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);

    rec.prior_escape_moved_m = 0.35;
    let done = rec.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
    assert_eq!(done.status, LT_RECOVERY_STATUS_DONE);
    assert_eq!(rec.escape_shift, 1);

    // Second attempt at the same pose picks a lateral/oblique direction rather than repeating 180-deg.
    let s1 = rec.step(Some(&g.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 2.0, 0.5);
    assert_eq!(s1.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    let first_dir = rec.last_escape_dir_idx;
    rec.prior_escape_moved_m = 0.35;
    let _ = rec.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
    assert_eq!(rec.escape_shift, 2);
    let s2 = rec.step(Some(&g.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 4.0, 0.5);
    assert_eq!(s2.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert_ne!(rec.last_escape_dir_idx, first_dir);
}

struct SimStats {
    status: i32,
    reason_code: i32,
    saw_escape: bool,
    saw_rotate: bool,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    final_pos: [f64; 3],
    final_yaw: f64,
    ticks: usize,
}

// Closed-loop kinematic simulator integrating Twist output tick-by-tick.
fn run_recovery_sim(
    inf: &[u8],
    meas: &[u8],
    dims: (i32, i32, i32, f64),
    start_pos: [f64; 3],
    start_yaw: f64,
    goal_hint: Option<[f64; 3]>,
    predictions: &[LtScanPrediction],
    max_ticks: usize,
) -> SimStats {
    let (sx, sy, sz, res) = dims;
    let bits = ScanBitmaps {
        inflated: inf,
        measured: meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.set_goal_hint(goal_hint);
    let mut pos = start_pos;
    let mut yaw = start_yaw;
    let dt = 0.10_f64;
    let mut t = 1.0_f64;
    let mut stats = SimStats {
        status: LT_RECOVERY_STATUS_IDLE,
        reason_code: LT_RECOVERY_REASON_IDLE,
        saw_escape: false,
        saw_rotate: false,
        min_x: pos[0],
        max_x: pos[0],
        min_y: pos[1],
        max_y: pos[1],
        final_pos: pos,
        final_yaw: yaw,
        ticks: 0,
    };

    for tick in 0..max_ticks {
        let g = make_grid_with_predictions(
            inf,
            meas,
            sx,
            sy,
            sz,
            res,
            pos,
            yaw,
            predictions.to_vec(),
        );
        let step = rec.step(Some(&g.view(bits)), pos, yaw, 0.8, t, 0.5);
        stats.ticks = tick + 1;
        stats.status = step.status;
        stats.reason_code = step.reason_code;
        if step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE {
            stats.saw_escape = true;
        }
        if step.phase == LT_RECOVERY_PHASE_ROTATE {
            stats.saw_rotate = true;
        }
        if step.status != LT_RECOVERY_STATUS_RUNNING {
            break;
        }
        let c = yaw.cos();
        let s = yaw.sin();
        pos[0] += (c * step.cmd.vx - s * step.cmd.vy) * dt;
        pos[1] += (s * step.cmd.vx + c * step.cmd.vy) * dt;
        yaw = wrap_angle(yaw + step.cmd.wz * dt);
        stats.min_x = stats.min_x.min(pos[0]);
        stats.max_x = stats.max_x.max(pos[0]);
        stats.min_y = stats.min_y.min(pos[1]);
        stats.max_y = stats.max_y.max(pos[1]);
        t += dt;
    }
    stats.final_pos = pos;
    stats.final_yaw = yaw;
    stats
}

// Closed-loop front wall + tighter left side rotates right via pure yaw without reversing.
#[test]
fn closed_loop_front_wall_turn() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [0.42, -1.5, 0.2], [0.90, 1.5, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.5, 0.65, 0.2], [0.90, 1.5, 0.9]);

    let st = run_recovery_sim(&inf, &meas, dims, [0.0, 0.0, 0.5], 0.0, Some([3.0, 0.0, 0.5]), &[], 80);
    assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
    assert_eq!(st.reason_code, LT_RECOVERY_REASON_ROTATE_DONE);
    assert!(st.saw_rotate && !st.saw_escape);
    assert!(st.min_x >= -0.01, "expected zero backup, min_x={}", st.min_x);
    assert!(st.final_yaw <= -0.55, "expected right turn into open -Y, yaw={}", st.final_yaw);
}

// Closed-loop wall graze sidesteps right (-Y), clears obstacle margin, rotates, and finishes.
#[test]
fn closed_loop_wall_graze_escape() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [0.18, 0.01, 0.2], [0.85, 0.85, 0.9]);

    let st = run_recovery_sim(&inf, &meas, dims, [0.0, 0.0, 0.5], 0.0, Some([3.0, 0.0, 0.5]), &[], 120);
    assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
    assert!(st.saw_escape && st.saw_rotate);
    assert!(st.min_y <= -0.15, "expected -Y or -45 deg sidestep, min_y={}", st.min_y);
    assert!(st.min_x >= -0.15, "expected minimal reverse, min_x={}", st.min_x);
}

// Closed-loop deep tight U-pocket backs straight out, then rotates cleanly once past the mouth.
#[test]
fn closed_loop_u_pocket_escape() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.10, 0.18, 0.2], [0.85, 0.80, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.10, -0.80, 0.2], [0.85, -0.18, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [0.35, -0.80, 0.2], [0.85, 0.80, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [-1.10, 0.50, 0.2], [0.85, 0.80, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [-1.10, -0.80, 0.2], [0.85, -0.50, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [0.67, -0.80, 0.2], [0.85, 0.80, 0.9]);

    let st = run_recovery_sim(&inf, &meas, dims, [0.0, 0.0, 0.5], 0.0, Some([2.0, 1.5, 0.5]), &[], 200);
    assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
    assert_eq!(st.reason_code, LT_RECOVERY_REASON_ESCAPED_DONE);
    assert!(st.saw_escape && st.saw_rotate);
    assert!(st.min_x <= -1.00, "expected full pocket backup, min_x={}", st.min_x);
    assert!(st.max_y.abs() <= 0.22 && st.min_y.abs() <= 0.22, "expected centered backup, y=[{}, {}]", st.min_y, st.max_y);
}

// Closed-loop narrow corridor with open front bay steps forward (+X) to turn instead of backing out.
#[test]
fn closed_loop_front_bay_turn() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-2.0, 0.18, 0.2], [0.25, 0.80, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-2.0, -0.80, 0.2], [0.25, -0.18, 0.9]);

    let st = run_recovery_sim(&inf, &meas, dims, [0.0, 0.0, 0.5], 0.0, Some([-1.8, 0.0, 0.5]), &[], 140);
    assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
    assert!(st.saw_escape && st.saw_rotate);
    assert!(st.max_x >= 0.35, "expected +X step into front bay, max_x={}", st.max_x);
    assert!(st.min_x >= -0.05, "expected no reverse down corridor, min_x={}", st.min_x);
}

// Dynamic predicted obstacle in right (-Y) aisle vetoes -Y sidestep away from a left wall.
#[test]
fn closed_loop_dynamic_veto() {
    let dims = (100, 100, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-2.0, 0.18, 0.2], [2.0, 0.80, 0.9]);
    let preds = [LtScanPrediction {
        start_x: 0.0,
        start_y: -0.35,
        end_x: 0.35,
        end_y: -0.35,
        radius: 0.35,
        min_z: 0.0,
        max_z: 1.2,
    }];
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let g = make_grid_with_predictions(&inf, &meas, dims.0, dims.1, dims.2, dims.3, [0.0, 0.0, 0.5], 0.0, preds.to_vec());
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.set_goal_hint(Some([2.0, 0.0, 0.5]));
    let s0 = rec.step(Some(&g.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
    assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
    assert!(s0.cmd.vy >= -0.05, "expected dynamic prediction to veto -Y sidestep, got {:?}", s0.cmd);
}

// Closed-loop front wall + left wall + rear drop-off hazard escapes right without backing off cliff.
#[test]
fn closed_loop_rear_cliff_veto() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [0.42, -1.5, 0.2], [0.90, 1.5, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-2.0, 0.18, 0.2], [0.90, 1.5, 0.9]);
    // Inflated rear hazard/cliff band behind robot (x in [-1.20, -0.38]).
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.20, -1.5, 0.2], [-0.38, 1.5, 0.9]);

    let st = run_recovery_sim(&inf, &meas, dims, [0.0, 0.0, 0.5], 0.0, Some([3.0, 0.0, 0.5]), &[], 120);
    assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
    assert!(st.min_x >= -0.05, "must never back toward rear hazard, min_x={}", st.min_x);
    assert!(st.min_y <= -0.18, "expected safe -Y sidestep, min_y={}", st.min_y);
}

// Off-center front-left goal hint with blocked left aisle still turns right into the open aisle.
#[test]
fn closed_loop_offcenter_wall_turn() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [0.42, -1.5, 0.2], [0.90, 1.5, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.5, 0.65, 0.2], [0.90, 1.5, 0.9]);

    let st = run_recovery_sim(&inf, &meas, dims, [0.0, 0.0, 0.5], 0.0, Some([2.5, 0.95, 0.5]), &[], 80);
    assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
    assert_eq!(st.reason_code, LT_RECOVERY_REASON_ROTATE_DONE);
    assert!(st.final_yaw <= -0.55, "expected right turn into only open exit (-Y), yaw={}", st.final_yaw);
}

// Hitting a side wall mid-rotation inside a tight slot transitions straight to
// linear escape instead of flipping dir=-dir and wagging into the opposite wall.
#[test]
fn mid_turn_blocked_skips_wag() {
    let (sx, sy, sz, res) = (100, 100, 20, 0.05);
    let bytes = ((sx * sy * sz) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    paint_box(&mut inf, sx, sy, sz, res, [-0.50, -0.50, 0.2], [0.85, -0.16, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [-0.50, 0.16, 0.2], [0.85, 0.50, 0.9]);
    paint_box(&mut inf, sx, sy, sz, res, [0.35, -0.50, 0.2], [0.85, 0.50, 0.9]);
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    rec.active = true;
    rec.phase = LT_RECOVERY_PHASE_ROTATE;
    rec.start_time_s = 1.0;
    rec.phase_start_time_s = 1.0;
    rec.last_yaw = 0.50;
    rec.accumulated_angle = 0.75;
    rec.dir = 1;
    rec.flipped = false;

    // At yaw=0.55: +0.25 (0.80) hits +0.16 wall, -0.25 (0.30) is clear (old code wagged back),
    // while -flip_probe (-0.85) hits -0.16 wall -> skips wag and backs out directly.
    let g = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.55);
    let step = rec.step(Some(&g.view(bits)), [0.0, 0.0, 0.5], 0.55, 0.8, 1.8, 0.5);
    assert_eq!(step.status, LT_RECOVERY_STATUS_RUNNING);
    assert_eq!(
        step.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
        "should skip pointless reverse wag and escape-translate directly, got {:?}",
        step
    );
    assert!(step.cmd.vx <= -0.18, "expected -X backup, got {:?}", step.cmd);
}

// Brief clear ticks during stationary alignment must not reset blocked_since_s indefinitely.
#[test]
fn turn_block_flicker_escalates() {
    let mut gate = BlockageGate::default();
    let mut inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 0.4,
        recovery_check_step: 0.25,
        heading_error_threshold: 0.8,
        plan_status: LT_LOCAL_PLAN_STATUS_READY,
        plan_ready: 1,
        stair_ordinary: 1,
        execution_frozen: 1,
        cmd_wz: 0.8,
        ..LtNavBlockageGateInput::default()
    };
    assert_eq!(gate.step_turn_blocked(&inp).action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);
    let dims = (60, 60, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let open_grid = make_grid(&inf, &meas, dims.0, dims.1, dims.2, dims.3, [0.0, 0.0, 0.5], 0.0);
    inp.robot_pos = [0.0, 0.0, 0.5];
    inp.timestamp_s = 1.25;
    assert_eq!(gate.step(&inp, Some(&open_grid.view(bits)), None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
    inp.timestamp_s = 1.45;
    assert_eq!(gate.step_turn_blocked(&inp).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
}

// Angled inside a U-pocket with forward goal must snake out (-X) instead of yo-yoing back +X.
#[test]
fn angled_pocket_no_yoyo() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.10, 0.25, 0.2], [0.85, 0.80, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.10, -0.80, 0.2], [0.85, -0.25, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [0.35, -0.80, 0.2], [0.85, 0.80, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [-1.10, 0.57, 0.2], [0.85, 0.80, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [-1.10, -0.80, 0.2], [0.85, -0.57, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [0.67, -0.80, 0.2], [0.85, 0.80, 0.9]);

    let st = run_recovery_sim(&inf, &meas, dims, [0.0, 0.0, 0.5], 0.45, Some([2.0, -1.8, 0.5]), &[], 220);
    assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
    assert!(st.min_x <= -1.00, "expected full angled pocket exit, min_x={}", st.min_x);
    assert!(st.max_x <= 0.10, "must not reverse +X back into dead-end, max_x={}", st.max_x);
}

// When both rotation sides have local clearance >= 2, choose the side with deeper open corridor exit.
#[test]
fn rotate_prefers_open_exit() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let mut inf = vec![0u8; bytes];
    let mut meas = vec![0u8; bytes];
    // Front wall at +x, dead wall on +y (left) at y=+1.10 m, open corridor on -y (right).
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [0.35, -0.50, 0.2], [0.80, 1.30, 0.9]);
    paint_box(&mut inf, dims.0, dims.1, dims.2, dims.3, [-1.20, 0.85, 0.2], [0.80, 1.30, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [0.65, -0.50, 0.2], [0.80, 1.30, 0.9]);
    paint_box(&mut meas, dims.0, dims.1, dims.2, dims.3, [-1.20, 1.15, 0.2], [0.80, 1.30, 0.9]);
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };
    let g = make_grid(&inf, &meas, dims.0, dims.1, dims.2, dims.3, [0.0, 0.0, 0.5], 0.0);
    let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
    // Goal straight ahead: left (+1) hits +y dead wall, right (-1) opens into -y corridor.
    rec.set_goal_hint(Some([3.0, 0.0, 0.5]));
    let step = rec.step(Some(&g.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.85, 1.0, 0.0);
    assert_eq!(step.status, LT_RECOVERY_STATUS_RUNNING);
    assert!(
        step.cmd.wz < 0.0,
        "expected right (-1) turn toward open -y corridor, got wz={:.3}",
        step.cmd.wz
    );
}

// Sustained local_plan_failed on a blocked staircase must escalate instead of deadlocking forever.
#[test]
fn stair_blockage_escalates_instead_of_deadlocking() {
    let mut gate = BlockageGate::default();
    let mut inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 1.5,
        plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
        plan_ready: 0,
        local_plan_failed: 1,
        near_field_stop: 1,
        has_stair_override: 1,
        stair_ordinary: 0,
        ..LtNavBlockageGateInput::default()
    };
    assert_eq!(gate.step(&inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
    inp.timestamp_s = 2.6;
    assert_eq!(gate.step(&inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
}

// Distant bystanders must not pause blockage timers; segment projection must catch mid-segment pedestrians.
#[test]
fn corridor_dynamic_vs_bystander() {
    let dims = (120, 120, 20, 0.05);
    let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
    let inf = vec![0u8; bytes];
    let meas = vec![0u8; bytes];
    let bits = ScanBitmaps { inflated: &inf, measured: &meas };

    // (a) Bystander 2.0 m off to the side must not pause static escalation or turn-blocked timer.
    let bystander = [LtScanPrediction {
        start_x: 1.0,
        start_y: 2.0,
        end_x: 1.5,
        end_y: 2.0,
        radius: 0.30,
        min_z: 0.0,
        max_z: 1.2,
    }];
    let g_side = make_grid_with_predictions(
        &inf, &meas, dims.0, dims.1, dims.2, dims.3, [0.0, 0.0, 0.5], 0.0, bystander.to_vec(),
    );
    let route_short = [0.0, 0.0, 0.5, 3.0, 0.0, 0.5];
    let mut gate = BlockageGate::default();
    let mut inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 0.4,
        plan_status: LT_LOCAL_PLAN_STATUS_BLOCKED,
        plan_ready: 0,
        local_plan_failed: 1,
        stair_ordinary: 1,
        prediction_count: 1,
        robot_pos: [0.0, 0.0, 0.5],
        ..LtNavBlockageGateInput::default()
    };
    assert_eq!(gate.step(&inp, None, Some(&g_side.view(bits)), &route_short).action, LT_BLOCKAGE_ACTION_CONTINUE);
    inp.timestamp_s = 1.5;
    assert_eq!(gate.step(&inp, None, Some(&g_side.view(bits)), &route_short).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);

    let mut turn_gate = BlockageGate::default();
    let mut turn_inp = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 0.4,
        plan_status: LT_LOCAL_PLAN_STATUS_READY,
        plan_ready: 1,
        stair_ordinary: 1,
        execution_frozen: 1,
        cmd_wz: 0.8,
        prediction_count: 1,
        robot_pos: [0.0, 0.0, 0.5],
        ..LtNavBlockageGateInput::default()
    };
    assert_eq!(
        turn_gate.step_turn_blocked_with_grid(&turn_inp, Some(&g_side.view(bits)), &route_short).action,
        LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP
    );
    turn_inp.timestamp_s = 1.5;
    assert_eq!(
        turn_gate.step_turn_blocked_with_grid(&turn_inp, Some(&g_side.view(bits)), &route_short).action,
        LT_BLOCKAGE_ACTION_REPLAN_STUCK
    );

    // (b) 2-point route [-2..4] with robot at x = 2.0 (closer to end vertex) and pedestrian ahead
    // at x = 2.8 must pause escalation via segment projection instead of skipping the final leg.
    let ahead_ped = [LtScanPrediction {
        start_x: 2.8,
        start_y: 0.0,
        end_x: 2.5,
        end_y: 0.0,
        radius: 0.35,
        min_z: 0.0,
        max_z: 1.2,
    }];
    let g_ahead = make_grid_with_predictions(
        &inf, &meas, dims.0, dims.1, dims.2, dims.3, [2.0, 0.0, 0.5], 0.0, ahead_ped.to_vec(),
    );
    let route_two_pt = [-2.0, 0.0, 0.5, 4.0, 0.0, 0.5];
    let mut gate2 = BlockageGate::default();
    let mut inp2 = LtNavBlockageGateInput {
        timestamp_s: 1.0,
        local_block_replan_timeout_s: 0.4,
        plan_status: LT_LOCAL_PLAN_STATUS_BLOCKED,
        plan_ready: 0,
        local_plan_failed: 1,
        stair_ordinary: 1,
        prediction_count: 1,
        robot_pos: [2.0, 0.0, 0.5],
        ..LtNavBlockageGateInput::default()
    };
    assert_eq!(gate2.step(&inp2, None, Some(&g_ahead.view(bits)), &route_two_pt).action, LT_BLOCKAGE_ACTION_CONTINUE);
    inp2.timestamp_s = 2.0;
    assert_eq!(
        gate2.step(&inp2, None, Some(&g_ahead.view(bits)), &route_two_pt).action,
        LT_BLOCKAGE_ACTION_CONTINUE,
        "pedestrian on remaining 2 m of 2-point route must pause static escalation"
    );
}
