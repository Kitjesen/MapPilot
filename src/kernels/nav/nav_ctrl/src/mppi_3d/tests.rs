use super::*;
use lingtu_nav_local::esdf_3d::LocalEsdf3dConfig;
use lingtu_nav_local::local_map::{LocalMapConfig, LocalObstacleMap};
use lingtu_nav_geom::scan_grid::{
    LtScanGridConfig, LtScanNoGoBox, LtScanPrediction, ScanBitmaps, ScanGrid,
};

struct SceneSpec {
    lm: LocalMapConfig,
    cyl_off: f64,
    cyl_rad: f64,
    clr_below: f64,
    clr_above: f64,
    esdf_cfg: Option<LocalEsdf3dConfig>,
}

impl Default for SceneSpec {
    fn default() -> Self {
        Self {
            lm: LocalMapConfig {
                resolution_m: 0.05,
                size_x: 160,
                size_y: 160,
                size_z: 40,
                max_ray_range_m: 5.0,
                min_range_m: 0.15,
                inflation_radius_m: 0.31,
                inflate_z_min_m: -0.80,
                inflate_z_max_m: 0.20,
                roll_slide_m: 0.20,
            },
            cyl_off: 0.17,
            cyl_rad: 0.31,
            clr_below: 0.20,
            clr_above: 0.80,
            esdf_cfg: None,
        }
    }
}

fn build_scan_cfg(
    spec: &SceneSpec,
    meta: &lingtu_nav_local::local_map::LocalMapMeta,
    robot_pos: [f64; 3],
    robot_yaw: f64,
    pred_horizon: f64,
) -> LtScanGridConfig {
    LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: spec.cyl_off,
        cylinder_radius: spec.cyl_rad,
        clearance_below: spec.clr_below,
        clearance_above: spec.clr_above,
        heading_align_threshold_rad: 0.9,
        max_departure_yaw_rate_rad_s: 1.2,
        heading_sweep_padding: 0.0,
        robot_yaw,
        robot_pos,
        prediction_age_s: 0.0,
        prediction_horizon_s: pred_horizon,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    }
}

#[allow(clippy::too_many_arguments)]
fn build_scene_spec(
    spec: &SceneSpec,
    obs_points: &[f32],
    map_center: [f64; 3],
    robot_pos: [f64; 3],
    robot_yaw: f64,
    no_go: Vec<LtScanNoGoBox>,
    preds: Vec<LtScanPrediction>,
    pred_horizon: f64,
) -> (ScanGrid, Vec<u8>, Vec<u8>, LocalEsdf3d) {
    let mut lm = LocalObstacleMap::new(spec.lm).unwrap();
    lm.update(map_center, obs_points);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);
    let cfg = build_scan_cfg(spec, &meta, robot_pos, robot_yaw, pred_horizon);
    let grid = ScanGrid::from_parts(&cfg, no_go, preds);
    let mut esdf = spec
        .esdf_cfg
        .map(LocalEsdf3d::new)
        .unwrap_or_default();
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    esdf.rebuild(&view, robot_pos, meta.generation, 0);
    (grid, inf, meas, esdf)
}

fn build_scene(
    obs_points: &[f32],
    robot_pos: [f64; 3],
    robot_yaw: f64,
    preds: Vec<LtScanPrediction>,
    pred_horizon: f64,
) -> (ScanGrid, Vec<u8>, Vec<u8>, LocalEsdf3d) {
    build_scene_spec(
        &SceneSpec::default(),
        obs_points,
        robot_pos,
        robot_pos,
        robot_yaw,
        Vec::new(),
        preds,
        pred_horizon,
    )
}

#[allow(clippy::too_many_arguments)]
fn make_rollout_ctx<'a>(
    ctrl: &Mppi3dController,
    view: &'a ScanGridView<'a>,
    esdf: &'a LocalEsdf3d,
    start_pos: [f64; 3],
    start_yaw: f64,
    start_s: f64,
    goal_xyz: [f64; 3],
    start_esdf: f64,
) -> RolloutCtx<'a> {
    let (start_sy, start_cy) = start_yaw.sin_cos();
    let target_s = (start_s + 1.4).min(ctrl.ref_total_s);
    RolloutCtx {
        start_pos,
        start_yaw,
        start_cy,
        start_sy,
        init_exec_u: [0.0; 3],
        inflight_u: [0.0; 3],
        delay_frac: 0.0,
        start_s,
        start_pitch_sin: 0.0,
        start_roll_abs: 0.0,
        start_supported: false,
        z_ref_offset: 0.0,
        step_z_bias: 0.0,
        target_s,
        target_pt: ctrl.sample_ref_at_s(target_s),
        goal_xyz,
        acc_rad: 0.25,
        goal_yaw_sc: None,
        align_terminal_yaw: false,
        v_max: 0.8,
        cyl_rad: 0.31,
        cyl_off: 0.17,
        rect_corner_guard: None,
        esdf_exact_rect: false,
        in_start_margin: false,
        on_slope: false,
        ref_blocked_ahead: false,
        reverse_yield: false,
        threat_hits_pos: false,
        start_esdf,
        departure_floor: (start_esdf - 0.04).max(0.15),
        esdf_valid: true,
        esdf_safe_shell: 0.31 + 0.75 * 0.10 + 0.05 + 0.02,
        esdf_hard_reject: (0.31_f64 - 0.10 - 0.02).max(0.05),
        eff_esdf_margin: 0.36,
        inv_margin: 1.0 / 0.36,
        crit_margin: 0.10,
        inv_crit: 10.0,
        esdf_soft_scale: 1.0,
        cvar_w: 0.0,
        wasserstein_eps: 0.15,
        cross_w: 4.2,
        inv_two_acc: 1.0 / 2.4,
        end_goal_s_thr: ctrl.ref_total_s - 0.35,
        v_bound_dt: 0.11,
        flat_plane: None,
        flat_z_slice: None,
        flat_occ_plane: None,
        flat_occ_z: None,
        actuator: ActuatorModel::quadruped_default(),
        act_gain_vx: 1.0,
        act_gain_wz: 1.0,
        act_bias_vy: 0.0,
        act_bias_vref: 0.50,
        grid: view,
        esdf,
    }
}

fn advance_pose(
    pos: &mut [f64; 3],
    yaw: &mut f64,
    vel: &mut LtNavTwist,
    cmd: LtNavTwist,
    dt: f64,
    tau: f64,
    vy_gain: f64,
) {
    let alpha = dt / tau;
    vel.vx += alpha * (cmd.vx - vel.vx);
    vel.vy += alpha * (vy_gain * cmd.vy - vel.vy);
    vel.wz += alpha * (cmd.wz - vel.wz);
    let (sy, cy) = yaw.sin_cos();
    pos[0] += (vel.vx * cy - vel.vy * sy) * dt;
    pos[1] += (vel.vx * sy + vel.vy * cy) * dt;
    *yaw = normalize_angle(*yaw + vel.wz * dt);
}

fn make_pred(sx: f64, sy: f64, ex: f64, ey: f64, radius: f64) -> LtScanPrediction {
    LtScanPrediction {
        start_x: sx,
        start_y: sy,
        end_x: ex,
        end_y: ey,
        radius,
        min_z: -0.5,
        max_z: 1.8,
    }
}

fn push_wall(pts: &mut Vec<f32>, x0: f32, y0: f32, x1: f32, y1: f32) {
    let len = (x1 - x0).hypot(y1 - y0);
    let steps = (len / 0.04).ceil().max(1.0) as usize;
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let x = x0 + t * (x1 - x0);
        let y = y0 + t * (y1 - y0);
        for iz in 0..10 {
            let z = 0.25 + iz as f32 * 0.08;
            pts.extend_from_slice(&[x, y, z, z]);
        }
    }
}

// Two fresh controllers produce identical commands on identical inputs (zero random drift).
#[test]
fn deterministic_open_corridor() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.55, 3.5, 0.55);
    push_wall(&mut pts, -0.5, -0.55, 3.5, -0.55);
    let (grid, inf, meas, esdf) = build_scene(&pts, [0.0, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let cfg = Mppi3dConfig::default();

    let mut c1 = Mppi3dController::new();
    let mut c2 = Mppi3dController::new();
    let o1 = c1.step(
        [0.0, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [3.0, 0.0, 0.45],
        None,
        false,
        0.02,
        &cfg,
        &view,
        &esdf,
    );
    let o2 = c2.step(
        [0.0, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [3.0, 0.0, 0.45],
        None,
        false,
        0.02,
        &cfg,
        &view,
        &esdf,
    );
    match (o1, o2) {
        (
            Mppi3dStepOutcome::Command { twist: t1, .. },
            Mppi3dStepOutcome::Command { twist: t2, .. },
        ) => {
            assert_eq!(t1.vx, t2.vx);
            assert_eq!(t1.vy, t2.vy);
            assert_eq!(t1.wz, t2.wz);
            assert!(t1.vx > 0.04, "should accelerate forward: {t1:?}");
        }
        other => panic!("expected Command, got {other:?}"),
    }
}

// The box fits the slot, but the configured twin cylinders do not.
#[test]
fn narrow_box_keeps_cylinders() {
    let mut pts = Vec::new();
    for side in [-1.0, 1.0] {
        push_wall(&mut pts, 0.8, side * 0.28, 3.4, side * 0.28);
    }
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let goal = [2.4, 0.0, 0.45];
    let path = [pos, goal];
    let (mut grid, inf, meas, _) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let mut esdf = LocalEsdf3d::new(lingtu_nav_local::esdf_3d::LocalEsdf3dConfig {
        resolution_m: 0.05,
        size_x: 112,
        size_y: 112,
        ..Default::default()
    });
    let cfg = Mppi3dConfig { rect_half_extents: Some([0.43, 0.205]), ..Default::default() };
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let dt = 0.02;
    for tick in 1..=160 {
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let v = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.update_if_needed(&v, pos, 1, 0);
        let t = tick as f64 * dt;
        let cmd = match ctrl.step(pos, yaw, vel, &path, goal, None, false, t, &cfg, &v, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
            Mppi3dStepOutcome::Reached => panic!("slot is narrower than the cylinders"),
        };
        let [x, y, w] = cfg.actuator.effective_twist([cmd.vx, cmd.vy, cmd.wz]);
        let a = cfg.actuator.lag_alpha(dt);
        vel.vx += a * (x - vel.vx);
        vel.vy += a * (y - vel.vy);
        vel.wz += a * (w - vel.wz);
        let (s, c) = (yaw + vel.wz * dt * 0.5).sin_cos();
        pos[0] += (vel.vx * c - vel.vy * s) * dt;
        pos[1] += (vel.vx * s + vel.vy * c) * dt;
        yaw += vel.wz * dt;
        assert_eq!(v.cylinder_occupancy(pos, yaw), 0, "t={t} pos={pos:?}");
    }
}

// Smooth closed-loop traversal of a 0.90 m 90-degree L-corridor with Thunder V4 footprint.
#[test]
fn narrow_l_corridor_reaches_smoothly() {
    let mut pts = Vec::new();
    // Horizontal leg y in [-0.45, +0.45] for x in [-0.4, 2.05]; vertical leg x in [1.15, 2.05] for y in [-0.45, 2.5].
    push_wall(&mut pts, -0.4, -0.45, 2.05, -0.45);
    push_wall(&mut pts, -0.4, 0.45, 1.15, 0.45);
    push_wall(&mut pts, 1.15, 0.45, 1.15, 2.5);
    push_wall(&mut pts, 2.05, -0.45, 2.05, 2.5);

    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let ref_path = [
        [0.0, 0.0, 0.45],
        [1.60, 0.0, 0.45],
        [1.60, 2.10, 0.45],
    ];
    let goal = [1.60, 2.10, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut reached = false;
    let mut wz_flips = 0usize;
    let mut prev_sign = 0i8;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;

    for tick in 1..=600 {
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(
            pos,
            yaw,
            vel,
            &ref_path,
            goal,
            None,
            false,
            tick as f64 * dt,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                // First-order actuator lag + quadruped weak lateral tracking.
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.10, 0.35);
                assert_eq!(
                    view.cylinder_occupancy(pos, yaw),
                    0,
                    "collision at tick {tick} pos={pos:?} yaw={yaw:.2}"
                );
                if twist.wz.abs() > 0.12 {
                    let s = if twist.wz > 0.0 { 1 } else { -1 };
                    if prev_sign != 0 && s != prev_sign {
                        wz_flips += 1;
                    }
                    prev_sign = s;
                }
            }
            Mppi3dStepOutcome::Blocked(reason) => {
                panic!("unexpectedly blocked at tick {tick} pos={pos:?}: {reason}");
            }
        }
    }
    assert!(reached, "L-corridor should reach goal cleanly, ended at {pos:?}");
    assert!(wz_flips <= 2, "excessive yaw oscillation in L-corridor: {wz_flips}");
}

// Sudden unmapped pillar centered directly on the reference path -> continuous dodge & rejoin.
#[test]
fn sudden_centered_pillar_dodged_without_replan() {
    let mut pts = Vec::new();
    // Wide hallway y in [-1.4, +1.4], with a 0.30m pillar dead-center at (1.5, 0.0).
    push_wall(&mut pts, -0.5, 1.4, 3.6, 1.4);
    push_wall(&mut pts, -0.5, -1.4, 3.6, -1.4);
    push_wall(&mut pts, 1.38, -0.14, 1.62, -0.14);
    push_wall(&mut pts, 1.38, 0.14, 1.62, 0.14);
    push_wall(&mut pts, 1.38, -0.14, 1.38, 0.14);
    push_wall(&mut pts, 1.62, -0.14, 1.62, 0.14);

    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    // Reference path goes straight through the unmapped pillar!
    let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let goal = [3.0, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut reached = false;
    let mut max_abs_y = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;

    for tick in 1..=500 {
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(
            pos,
            yaw,
            vel,
            &ref_path,
            goal,
            None,
            false,
            tick as f64 * dt,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.10, 0.35);
                max_abs_y = max_abs_y.max(pos[1].abs());
                assert_eq!(
                    view.cylinder_occupancy(pos, yaw),
                    0,
                    "hit pillar at tick {tick} pos={pos:?}"
                );
            }
            Mppi3dStepOutcome::Blocked(r) => {
                panic!("stalled instead of dodging pillar at tick {tick} pos={pos:?}: {r}");
            }
        }
    }
    assert!(reached, "should dodge centered pillar and reach goal, ended at {pos:?}");
    assert!(max_abs_y > 0.45, "should clearly steer around pillar: max_y={max_abs_y:.2}");
}

// Dynamic pedestrian crossing the path triggers smooth collision-free yield/detour.
#[test]
fn dynamic_pedestrian_crossing_avoided() {
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&[], pos, yaw, Vec::new(), 1.5);
    let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let goal = [3.0, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut reached = false;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;

    for tick in 1..=500 {
        let t = tick as f64 * dt;
        // Pedestrian walks across x = 1.4 from y = -1.2 to y = +1.8 at 0.75 m/s.
        let ped_x = 1.4;
        let ped_y = -1.2 + 0.75 * t;
        let pred = make_pred(ped_x, ped_y, ped_x, ped_y + 0.75 * 1.5, 0.25 + 0.31);
        grid.update_dynamic_state(pos, yaw, true, 0.0, 1.5, &[pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(
            pos,
            yaw,
            vel,
            &ref_path,
            goal,
            None,
            false,
            t,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.10, 0.35);
                let sep = (pos[0] - ped_x).hypot(pos[1] - ped_y);
                assert!(
                    sep > 0.50,
                    "violated pedestrian separation at t={t:.2}: sep={sep:.2} pos={pos:?} ped=({ped_x:.2},{ped_y:.2})"
                );
            }
            Mppi3dStepOutcome::Blocked(_) => {
                // Brief yield while pedestrian crosses directly in front is safe.
                vel = LtNavTwist::default();
            }
        }
    }
    assert!(reached, "should resume and reach goal after pedestrian crosses: {pos:?}");
}

// Enclosed box dead-end reports Blocked cleanly instead of oscillating.
#[test]
fn enclosed_box_reports_blocked() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 0.55, -0.60, 0.55, 0.60);
    push_wall(&mut pts, -0.55, -0.60, -0.55, 0.60);
    push_wall(&mut pts, -0.60, 0.55, 0.60, 0.55);
    push_wall(&mut pts, -0.60, -0.55, 0.60, -0.55);
    let pos = [0.0, 0.0, 0.45];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut ctrl = Mppi3dController::new();
    let out = ctrl.step(
        pos,
        0.0,
        LtNavTwist::default(),
        &[pos, [2.5, 0.0, 0.45]],
        [2.5, 0.0, 0.45],
        None,
        false,
        0.02,
        &Mppi3dConfig::default(),
        &view,
        &esdf,
    );
    assert!(
        matches!(out, Mppi3dStepOutcome::Blocked(_)),
        "enclosed box must report Blocked, got {out:?}"
    );
}

// 3D low overhang at z=0.85 blocks & steers around while high doorway lintel at z=1.60 passes straight under.
#[test]
fn overhang_avoided_and_high_lintel_passed() {
    let mut pts = Vec::new();
    // High doorway lintel across x = 1.0, y in [-0.6, 0.6], z in [1.55, 1.85] (above 0.45 + 0.80 = 1.25).
    let mut y = -0.60_f32;
    while y <= 0.61 {
        for iz in 0..4 {
            let z = 1.55 + iz as f32 * 0.08;
            pts.extend_from_slice(&[1.0_f32, y, z, z]);
        }
        y += 0.05;
    }
    // Low hanging beam at x = 2.0, y in [-0.15, 0.15], z in [0.85, 1.05] (inside [0.25, 1.25]).
    let mut y2 = -0.15_f32;
    while y2 <= 0.16 {
        for iz in 0..4 {
            let z = 0.85 + iz as f32 * 0.05;
            pts.extend_from_slice(&[2.0_f32, y2, z, z]);
        }
        y2 += 0.04;
    }

    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let ref_path = [[0.0, 0.0, 0.45], [3.2, 0.0, 0.45]];
    let goal = [3.2, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut reached = false;
    let mut y_at_lintel = 0.0_f64;
    let mut y_at_overhang = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;

    for tick in 1..=500 {
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(
            pos,
            yaw,
            vel,
            &ref_path,
            goal,
            None,
            false,
            tick as f64 * dt,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.10, 0.35);
                if (pos[0] - 1.0).abs() < 0.06 {
                    y_at_lintel = y_at_lintel.max(pos[1].abs());
                }
                if (pos[0] - 2.0).abs() < 0.06 {
                    y_at_overhang = y_at_overhang.max(pos[1].abs());
                }
                assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "hit overhang at {pos:?}");
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("unexpectedly blocked at {pos:?}: {r}"),
        }
    }
    assert!(reached, "should pass lintel and dodge low overhang, ended at {pos:?}");
    assert!(y_at_lintel < 0.35, "high lintel should pass cleanly: y={y_at_lintel:.2}");
    assert!(y_at_overhang > 0.42, "low overhang should be dodged: y={y_at_overhang:.2}");
}

// Starting slightly inside a wall's static inflation margin glides smoothly away without trapping.
#[test]
fn margin_departure_glides_out() {
    let mut pts = Vec::new();
    // Wall at y = 0.30 m; robot starts at y = 0.03 m (0.27 m to wall < 0.31 m cylinder_radius -> inside halo!).
    push_wall(&mut pts, -0.5, 0.30, 3.0, 0.30);
    let mut pos = [0.0, 0.03, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let ref_path = [[0.0, -0.35, 0.45], [2.5, -0.35, 0.45]];
    let goal = [2.5, -0.35, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut escaped = false;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;

    for tick in 1..=250 {
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        if tick == 1 {
            assert_ne!(view.cylinder_occupancy(pos, yaw), 0, "setup should start in margin");
        }
        match ctrl.step(
            pos,
            yaw,
            vel,
            &ref_path,
            goal,
            None,
            false,
            tick as f64 * dt,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.10, 0.35);
                if view.cylinder_occupancy(pos, yaw) == 0 {
                    escaped = true;
                    break;
                }
            }
            Mppi3dStepOutcome::Reached => {
                escaped = true;
                break;
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("trapped in start margin at {pos:?}: {r}"),
        }
    }
    assert!(escaped, "should glide cleanly out of start margin, ended at {pos:?}");
}

// Head-on oncoming pedestrian (0.85 m/s) in a 2.0 m hallway passes without collision or freeze.
#[test]
fn headon_pedestrian_passes() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 1.0, 4.5, 1.0);
    push_wall(&mut pts, -0.5, -1.0, 4.5, -1.0);
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 1.5);
    let ref_path = [[0.0, 0.0, 0.45], [3.6, 0.0, 0.45]];
    let goal = [3.6, 0.0, 0.45];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_accel_mps2 = 0.75;
    cfg.max_yaw_rate_rad_s = 1.0;
    cfg.max_yaw_accel_rad_s2 = 4.0;
    cfg.max_lateral_mps = 0.35;
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut min_sep = f64::INFINITY;
    let dt = 0.02;

    for tick in 1..=600 {
        let t = tick as f64 * dt;
        let px = 3.2 - 0.85 * t;
        let py = 0.05;
        min_sep = min_sep.min((pos[0] - px).hypot(pos[1] - py));
        let pred = make_pred(px, py, px - 0.85 * 1.5, py, 0.22 + 0.31);
        grid.update_dynamic_state(pos, yaw, true, 0.0, 1.5, &[pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.12, 0.35);
                assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "wall hit at {pos:?}");
            }
            Mppi3dStepOutcome::Blocked(_) => {
                vel = LtNavTwist::default();
            }
        }
    }
    assert!(reached, "should pass oncoming pedestrian and reach goal: {pos:?}");
    assert!(
        min_sep >= 0.53,
        "oncoming pedestrian separation below combined radius: {min_sep:.3} m"
    );
}

// Closed concave U-trap escalates Blocked via progress watchdog rather than pacing indefinitely.
#[test]
fn utrap_escalates_blocked() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.85, 1.75, 0.85);
    push_wall(&mut pts, -0.5, -0.85, 1.75, -0.85);
    push_wall(&mut pts, 1.70, -0.85, 1.70, 0.85);
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let ref_path = [[0.0, 0.0, 0.45], [3.5, 0.0, 0.45]];
    let goal = [3.5, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut first_blocked = None;
    let dt = 0.02;

    for tick in 1..=450 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => panic!("cannot reach goal behind closed wall"),
            Mppi3dStepOutcome::Blocked(_) => {
                if first_blocked.is_none() {
                    first_blocked = Some(t);
                }
                vel = LtNavTwist::default();
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.12, 0.35);
                assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "hit U-trap wall at {pos:?}");
            }
        }
    }
    assert!(
        first_blocked.is_some(),
        "concave U-trap must escalate Blocked within 9 s, ended at {pos:?}"
    );
}

fn stair_floor_z(x: f64) -> f64 {
    // 8-step 26.6 deg staircase: x in [0.60, 3.00] rises 0.00 -> 1.20 m (0.15 m rise / 0.30 m tread).
    if x <= 0.60 {
        0.0
    } else if x >= 3.00 {
        1.20
    } else {
        let step = ((x - 0.60) / 0.30).floor().clamp(0.0, 7.0);
        (step + 1.0) * 0.15
    }
}

fn build_stair_scene(
    obs_points: &[f32],
    center_pos: [f64; 3],
    robot_yaw: f64,
) -> (ScanGrid, Vec<u8>, Vec<u8>, LocalEsdf3d) {
    // Real Thunder V4 robot.yaml vertical band: support_height=0.39, clearance=[-0.05, +0.35].
    let mut spec = SceneSpec::default();
    spec.lm.size_z = 80;
    spec.lm.inflate_z_min_m = -0.35;
    spec.lm.inflate_z_max_m = 0.05;
    spec.clr_below = 0.05;
    spec.clr_above = 0.35;
    build_scene_spec(&spec, obs_points, center_pos, center_pos, robot_yaw, Vec::new(), Vec::new(), 0.0)
}

fn populate_stair_geometry(pts: &mut Vec<f32>, box_y_lo: f64, box_y_hi: f64) {
    // Stair treads (0.0 -> 1.20 m) and solid side walls at y = +-1.05 m.
    let mut x = -0.40_f64;
    while x <= 3.80 {
        let fz = stair_floor_z(x);
        let mut y = -1.00_f64;
        while y <= 1.00 {
            pts.extend_from_slice(&[x as f32, y as f32, fz as f32, fz as f32]);
            y += 0.08;
        }
        for side_y in [-1.05_f32, 1.05_f32] {
            for iz in 0..14 {
                let wz = fz as f32 + 0.15 + iz as f32 * 0.08;
                pts.extend_from_slice(&[x as f32, side_y, wz, wz]);
            }
        }
        x += 0.06;
    }
    // Mid-stair obstacle box occupying one side of steps 4..5 (x in [1.60, 1.95]).
    let mut bx = 1.60_f64;
    while bx <= 1.95 {
        let fz = stair_floor_z(bx);
        let mut by = box_y_lo;
        while by <= box_y_hi {
            for iz in 0..8 {
                let bz = (fz + 0.30 + iz as f64 * 0.07) as f32;
                pts.extend_from_slice(&[bx as f32, by as f32, bz, bz]);
            }
            by += 0.05;
        }
        bx += 0.05;
    }
}

fn stair_body_z(x: f64) -> f64 {
    // Quadruped body center sits above the midpoint of its front/rear feet (~0.44 m wheelbase).
    0.5 * (stair_floor_z(x + 0.22) + stair_floor_z(x - 0.22)) + 0.39
}

// Robot climbs an 8-step 26.6 deg staircase and dodges a mid-stair obstacle box collision-free.
#[test]
fn upstairs_obstacle_avoidance() {
    let mut pts = Vec::new();
    populate_stair_geometry(&mut pts, -0.05, 0.90);
    let mut ref_path = Vec::new();
    for i in 0..=34 {
        let x = i as f64 * 0.10;
        let z = stair_body_z(x);
        ref_path.push([x, 0.0, z]);
    }
    let mut pos = [0.0, 0.0, stair_body_z(0.0)];
    let mut yaw = 0.0_f64;
    let goal = [3.4, 0.0, stair_body_z(3.4)];
    let (mut grid, inf, meas, mut esdf) = build_stair_scene(&pts, [1.7, 0.0, 0.99], yaw);
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut min_y = 0.0_f64;
    let dt = 0.02;

    for tick in 1..=500 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                let alpha = dt / 0.12;
                vel.vx += alpha * (twist.vx - vel.vx);
                vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                vel.wz += alpha * (twist.wz - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                pos[2] = stair_body_z(pos[0]);
                yaw = normalize_angle(yaw + vel.wz * dt);
                min_y = min_y.min(pos[1]);
                let dz_half = 0.17 * ((stair_body_z(pos[0] + 0.15) - stair_body_z(pos[0] - 0.15)) / 0.30).clamp(-0.65, 0.65) * yaw.cos();
                assert_eq!(
                    view.cylinder_occupancy_pitched(pos, yaw, yaw.cos(), yaw.sin(), dz_half),
                    0,
                    "upstairs collision at {pos:?} yaw={yaw:.2}"
                );
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("unexpected upstairs block ({r}) at {pos:?}"),
        }
    }
    assert!(reached, "should reach upper stair landing: ended at {pos:?}");
    assert!(
        min_y < -0.25,
        "should dodge mid-stair box toward -y: min_y={min_y:.3}"
    );
}

// Robot descends an 8-step 26.6 deg staircase (-1.20 m drop) and dodges a mid-stair box collision-free.
#[test]
fn downstairs_obstacle_avoidance() {
    let mut pts = Vec::new();
    populate_stair_geometry(&mut pts, -0.90, 0.05);
    let mut ref_path = Vec::new();
    for i in 0..=34 {
        let x = 3.4 - i as f64 * 0.10;
        let z = stair_body_z(x);
        ref_path.push([x, 0.0, z]);
    }
    let mut pos = [3.4, 0.0, stair_body_z(3.4)];
    let mut yaw = PI;
    let goal = [0.0, 0.0, stair_body_z(0.0)];
    let (mut grid, inf, meas, mut esdf) = build_stair_scene(&pts, [1.7, 0.0, 0.99], yaw);
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut max_y = 0.0_f64;
    let dt = 0.02;

    for tick in 1..=500 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                let alpha = dt / 0.12;
                vel.vx += alpha * (twist.vx - vel.vx);
                vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                vel.wz += alpha * (twist.wz - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                pos[2] = stair_body_z(pos[0]);
                yaw = normalize_angle(yaw + vel.wz * dt);
                max_y = max_y.max(pos[1]);
                let dz_half = 0.17 * ((stair_body_z(pos[0] + 0.15) - stair_body_z(pos[0] - 0.15)) / 0.30).clamp(-0.65, 0.65) * yaw.cos();
                assert_eq!(
                    view.cylinder_occupancy_pitched(pos, yaw, yaw.cos(), yaw.sin(), dz_half),
                    0,
                    "downstairs collision at {pos:?} yaw={yaw:.2}"
                );
            }
            Mppi3dStepOutcome::Blocked(r) => {
                panic!("unexpected downstairs block ({r}) at {pos:?}")
            }
        }
    }
    assert!(reached, "should reach lower stair landing: ended at {pos:?}");
    assert!(
        max_y > 0.25,
        "should dodge mid-stair box toward +y: max_y={max_y:.3}"
    );
}

// Stacked multi-floor switchback path at identical XY stays locked to the robot's floor.
#[test]
fn multifloor_switchback_tracks_correct_floor() {
    let ref_path = [
        [0.0, 0.0, 0.45],
        [1.5, 0.0, 0.45],
        [3.0, 0.0, 0.45],
        [4.5, 0.0, 1.95],
        [3.0, 0.0, 3.45],
        [1.5, 0.0, 3.45],
        [0.0, 0.0, 3.45],
    ];
    let mut ctrl = Mppi3dController::new();
    // Force a global cursor search while on Floor 1 directly under Floor 2 (same XY = (1.5, 0.0)).
    ctrl.path_cursor = 5;
    let (start_s, _) = ctrl.extract_local_reference([1.5, 0.0, 0.45], &ref_path, [0.0, 0.0, 3.45]);
    assert!(
        (start_s - 1.5).abs() < 0.15,
        "should project onto Floor 1 (s~1.5), not overhead Floor 2: got s={start_s:.2}"
    );
    assert!(
        (ctrl.ref_local[0].pos[2] - 0.45).abs() < 0.05,
        "local reference must stay on Floor 1 z=0.45: got {:?}",
        ctrl.ref_local[0].pos
    );
}

// Non-finite or out-of-range Mppi3dConfig values are sanitized at entry into safe bounded commands.
#[test]
fn nan_config_sanitized() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, -1.0, 4.0, -1.0);
    push_wall(&mut pts, -1.0, 1.0, 4.0, 1.0);
    let (grid, inf, meas, esdf) = build_scene(&pts, [0.0, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let bad_cfg = Mppi3dConfig {
        max_speed_mps: f64::NAN,
        min_speed_mps: f64::NEG_INFINITY,
        max_lateral_mps: f64::INFINITY,
        max_accel_mps2: f64::NAN,
        max_yaw_rate_rad_s: -5.0,
        max_yaw_accel_rad_s2: f64::NAN,
        heading_align_enter_rad: f64::NAN,
        heading_align_exit_rad: f64::NAN,
        acceptance_radius_m: f64::NAN,
        height_tolerance_m: f64::NAN,
        esdf_margin_m: f64::NAN,
        temperature: f64::NAN,
        cvar_risk_weight: f64::NAN,
        loc_uncertainty_m: f64::NAN,
        rect_half_extents: Some([f64::NAN, f64::INFINITY]),
        support_height_m: f64::NAN,
        actuator: ActuatorModel {
            vx_deadband: f64::NAN,
            vy_deadband: f64::NAN,
            vy_gain: f64::NAN,
            wz_deadband: f64::NAN,
            tau_s: f64::NAN,
        },
    };
    let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let mut ctrl = Mppi3dController::new();
    match ctrl.step(
        [0.0, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [3.0, 0.0, 0.45],
        None,
        false,
        0.02,
        &bad_cfg,
        &view,
        &esdf,
    ) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(twist.vx.is_finite() && twist.vx >= 0.0 && twist.vx <= 0.85);
            assert!(twist.vy.is_finite() && twist.vy.abs() <= 0.30);
            assert!(twist.wz.is_finite() && twist.wz.abs() <= 1.25);
        }
        other => panic!("sanitized NaN config should emit safe command, got {other:?}"),
    }
}

// Large mid-corridor SLAM relocalization jump clears stale warm-start/detour state without crashing.
#[test]
fn slam_jump_recovers_cleanly() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, -0.80, 4.5, -0.80);
    push_wall(&mut pts, -1.0, 0.80, 4.5, 0.80);
    let (mut grid, inf, meas, mut esdf) =
        build_scene(&pts, [1.5, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let ref_path = [[0.0, 0.0, 0.45], [2.0, 0.0, 0.45], [3.6, 0.0, 0.45]];
    let goal = [3.6, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let dt = 0.02;
    let mut reached = false;

    for tick in 1..=350 {
        let t = tick as f64 * dt;
        if tick == 40 {
            // Simulate a 0.9 m SLAM relocalization jump while keeping detour bias latched beforehand.
            ctrl.detour_side = 1;
            ctrl.detour_hold_until_s = t + 0.50;
            pos[0] += 0.90;
            pos[1] -= 0.15;
        }
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
        esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                if tick == 40 {
                    assert_eq!(ctrl.detour_side(), 0, "SLAM jump must clear stale detour bias");
                }
                vel = twist;
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                yaw = normalize_angle(yaw + vel.wz * dt);
                assert_eq!(view.cylinder_occupancy(pos, yaw), 0);
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("unexpected block after SLAM jump ({r}) at {pos:?}"),
        }
    }
    assert!(reached, "controller should recover from SLAM jump and reach goal: ended at {pos:?}");
}

#[derive(Clone, Copy)]
struct TestPed {
    x: f64,
    y: f64,
    vx: f64,
    vy: f64,
    visible: bool,
}

// Closed-loop helper with 100 ms transport delay, 180 ms gait lag, and 0.35 lateral gain.
fn run_dynamic_case(
    half_width: f64,
    goal_x: f64,
    pred_age_s: f64,
    vel_noise: f64,
    pos_jitter: f64,
    ped_fn: impl Fn(f64) -> Vec<TestPed>,
) -> (bool, f64, usize) {
    use std::collections::VecDeque;

    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, half_width as f32, (goal_x + 1.0) as f32, half_width as f32);
    push_wall(&mut pts, -0.5, -half_width as f32, (goal_x + 1.0) as f32, -half_width as f32);
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) =
        build_scene(&pts, [goal_x * 0.5, 0.0, 0.45], 0.0, Vec::new(), 1.5);
    let ref_path = [[0.0, 0.0, 0.45], [goal_x * 0.5, 0.0, 0.45], [goal_x, 0.0, 0.45]];
    let goal = [goal_x, 0.0, 0.45];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.85;
    cfg.max_lateral_mps = 0.30;
    let mut ctrl = Mppi3dController::new();
    let mut delay_q: VecDeque<LtNavTwist> = VecDeque::from(vec![LtNavTwist::default(); 5]);
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut min_sep = f64::INFINITY;
    let mut wall_hits = 0usize;
    let mut rng = 0x9e37_79b9_7f4a_7c15_u64;
    let dt = 0.02;

    for tick in 1..=650 {
        let t = tick as f64 * dt;
        let true_peds = ped_fn(t);
        let obs_peds = ped_fn((t - pred_age_s).max(0.0));
        let mut preds = Vec::with_capacity(obs_peds.len());
        for p in &obs_peds {
            if !p.visible {
                continue;
            }
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            let u1 = ((rng & 0xffff) as f64 / 32768.0) - 1.0;
            let u2 = (((rng >> 16) & 0xffff) as f64 / 32768.0) - 1.0;
            let sx = p.x + u1 * pos_jitter;
            let sy = p.y + u2 * pos_jitter;
            let evx = p.vx + u2 * vel_noise;
            let evy = p.vy + u1 * vel_noise;
            preds.push(make_pred(sx, sy, sx + evx * 1.5, sy + evy * 1.5, 0.22 + 0.31));
        }
        grid.update_dynamic_state(pos, yaw, true, pred_age_s, 1.5, &preds);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
        esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
        let raw = match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
            Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
        };
        delay_q.push_back(raw);
        let delayed = delay_q.pop_front().unwrap_or_default();
        advance_pose(&mut pos, &mut yaw, &mut vel, delayed, dt, 0.18, 0.35);

        let (s, c) = yaw.sin_cos();
        if (pos[1] + 0.17 * s).abs() + 0.31 > half_width + 0.01
            || (pos[1] - 0.17 * s).abs() + 0.31 > half_width + 0.01
        {
            wall_hits += 1;
        }
        for p in &true_peds {
            if !p.visible {
                continue;
            }
            let fsep = (pos[0] + 0.17 * c - p.x).hypot(pos[1] + 0.17 * s - p.y);
            let rsep = (pos[0] - 0.17 * c - p.x).hypot(pos[1] - 0.17 * s - p.y);
            min_sep = min_sep.min(fsep.min(rsep));
        }
    }
    (reached, min_sep, wall_hits)
}

// Sudden 90 deg juke, abrupt centerline stop, and 1.1 m/s blind-corner pop-up all evade safely.
#[test]
fn juke_stop_and_popup_evaded() {
    let (r_juke, sep_juke, w_juke) = run_dynamic_case(1.20, 3.8, 0.06, 0.05, 0.02, |t| {
        if t < 1.6 {
            vec![TestPed { x: 3.2 - 0.70 * t, y: 0.05, vx: -0.70, vy: 0.0, visible: true }]
        } else {
            vec![TestPed {
                x: 3.2 - 0.70 * 1.6,
                y: 0.05 - 0.75 * (t - 1.6),
                vx: 0.0,
                vy: -0.75,
                visible: true,
            }]
        }
    });
    assert!(r_juke && w_juke == 0 && sep_juke >= 0.53, "juke failed: r={r_juke} sep={sep_juke:.3} w={w_juke}");

    let (r_stop, sep_stop, w_stop) = run_dynamic_case(1.15, 3.6, 0.06, 0.05, 0.02, |t| {
        if t < 1.5 {
            vec![TestPed { x: 1.7, y: -1.1 + 0.75 * t, vx: 0.0, vy: 0.75, visible: true }]
        } else {
            vec![TestPed { x: 1.7, y: -1.1 + 0.75 * 1.5, vx: 0.0, vy: 0.0, visible: true }]
        }
    });
    assert!(r_stop && w_stop == 0 && sep_stop >= 0.53, "stop failed: r={r_stop} sep={sep_stop:.3} w={w_stop}");

    let (r_pop, sep_pop, w_pop) = run_dynamic_case(1.20, 3.6, 0.06, 0.05, 0.02, |t| {
        let dt2 = (t - 1.2).max(0.0);
        vec![TestPed { x: 1.9, y: -0.95 + 1.10 * dt2, vx: 0.0, vy: 1.10, visible: t >= 1.2 }]
    });
    assert!(r_pop && w_pop == 0 && sep_pop >= 0.53, "popup failed: r={r_pop} sep={sep_pop:.3} w={w_pop}");
}

// 220 ms stale +/-0.25 m/s noisy tracker and 3-person multi-actor crowd pass collision-free.
#[test]
fn noisy_tracker_and_crowd_evaded() {
    let (r_noisy, sep_noisy, w_noisy) = run_dynamic_case(1.15, 3.6, 0.22, 0.25, 0.06, |t| {
        vec![TestPed { x: 3.2 - 0.80 * t, y: 0.05, vx: -0.80, vy: 0.0, visible: true }]
    });
    assert!(
        r_noisy && w_noisy == 0 && sep_noisy >= 0.53,
        "noisy stale tracker failed: r={r_noisy} sep={sep_noisy:.3} w={w_noisy}"
    );

    let (r_crowd, sep_crowd, w_crowd) = run_dynamic_case(1.35, 4.0, 0.06, 0.05, 0.02, |t| {
        vec![
            TestPed { x: 3.6 - 0.80 * t, y: 0.15, vx: -0.80, vy: 0.0, visible: true },
            TestPed { x: 1.5, y: -1.2 + 0.75 * t, vx: 0.0, vy: 0.75, visible: true },
            TestPed { x: 2.7, y: 1.2 - 0.70 * t, vx: 0.0, vy: -0.70, visible: true },
        ]
    });
    assert!(
        r_crowd && w_crowd == 0 && sep_crowd >= 0.53,
        "3-person crowd failed: r={r_crowd} sep={sep_crowd:.3} w={w_crowd}"
    );
}

// Narrow 1.15 m bottleneck yields cleanly without wall collision and resumes once clear.
#[test]
fn narrow_bottleneck_yields_cleanly() {
    let (reached, min_sep, wall_hits) = run_dynamic_case(0.575, 3.2, 0.06, 0.05, 0.02, |t| {
        let x = (2.6 - 0.70 * t).max(1.65);
        let vx = if t < 1.35 { -0.70 } else { 0.0 };
        vec![TestPed { x, y: 0.0, vx, vy: 0.0, visible: t < 2.6 }]
    });
    assert!(
        reached && wall_hits == 0 && min_sep >= 0.53,
        "narrow bottleneck yield failed: r={reached} sep={min_sep:.3} w={wall_hits}"
    );
}

// Point-blank actor (< 0.53 m ahead) never causes RELAXED_DYN to advance closer.
#[test]
fn point_blank_popup_never_advances() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, 1.2, 4.0, 1.2);
    push_wall(&mut pts, -1.0, -1.2, 4.0, -1.2);
    let pos = [0.0, 0.0, 0.45];
    let yaw = 0.0;
    let pred = make_pred(0.52, 0.0, 0.52 - 0.90 * 1.5, 0.0, 0.53);
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, vec![pred], 1.5);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
    let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let mut ctrl = Mppi3dController::new();
    let cfg = Mppi3dConfig::default();
    let vel = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    match ctrl.step(pos, yaw, vel, &ref_path, [3.0, 0.0, 0.45], None, false, 0.02, &cfg, &view, &esdf) {
        Mppi3dStepOutcome::Blocked(_) => {}
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(
                twist.vx <= 0.12 || twist.wz.abs() > 0.35,
                "point-blank actor must brake or pivot away, not charge forward: {twist:?}"
            );
        }
        Mppi3dStepOutcome::Reached => panic!("unexpected Reached"),
    }
}

// Impassable 1.15 m bottleneck with wide entrance bay: backs out to let non-yielding NPC pass,
// then resumes to goal; with a rear wall blocking retreat, stops safely without wall collision.
#[test]
fn narrow_bottleneck_reverse_yield_and_rear_wall_stop() {
    use std::collections::VecDeque;

    // 1. Wide entrance bay [-1.8, 0.6] (2.4 m wide) feeding into 1.15 m narrow choke [0.6, 3.0].
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.8, 1.20, 0.60, 1.20);
    push_wall(&mut pts, -1.8, -1.20, 0.60, -1.20);
    push_wall(&mut pts, 0.60, 0.575, 0.60, 1.20);
    push_wall(&mut pts, 0.60, -1.20, 0.60, -0.575);
    push_wall(&mut pts, 0.60, 0.575, 3.40, 0.575);
    push_wall(&mut pts, 0.60, -0.575, 3.40, -0.575);
    let (mut grid, inf, meas, mut esdf) =
        build_scene(&pts, [0.8, 0.0, 0.45], 0.0, Vec::new(), 1.5);
    let ref_path = [[-1.0, 0.0, 0.45], [0.6, 0.0, 0.45], [2.8, 0.0, 0.45]];
    let goal = [2.8, 0.0, 0.45];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.85;
    cfg.max_lateral_mps = 0.30;
    let mut ctrl = Mppi3dController::new();
    let mut pos = [0.95, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut delay_q: VecDeque<LtNavTwist> = VecDeque::from(vec![LtNavTwist::default(); 5]);
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut backed_up = false;
    let mut min_sep = f64::INFINITY;
    let mut wall_hits = 0usize;
    let dt = 0.02;

    for tick in 1..=750 {
        let t = tick as f64 * dt;
        let px = 2.95 - 0.65 * t;
        let py = 0.05;
        let vis = px > -1.5;
        let preds = if vis {
            vec![make_pred(px, py, px - 0.65 * 1.5, py, 0.53)]
        } else {
            Vec::new()
        };
        grid.update_dynamic_state(pos, yaw, true, 0.06, 1.5, &preds);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
        esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
        let raw = match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.vx < -0.10 {
                    backed_up = true;
                }
                twist
            }
            Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
        };
        delay_q.push_back(raw);
        let delayed = delay_q.pop_front().unwrap_or_default();
        advance_pose(&mut pos, &mut yaw, &mut vel, delayed, dt, 0.18, 0.35);
        if view.cylinder_occupancy(pos, yaw) != 0 {
            wall_hits += 1;
        }
        if vis {
            let (s, c) = yaw.sin_cos();
            let fsep = (pos[0] + 0.17 * c - px).hypot(pos[1] + 0.17 * s - py);
            let rsep = (pos[0] - 0.17 * c - px).hypot(pos[1] - 0.17 * s - py);
            min_sep = min_sep.min(fsep.min(rsep));
        }
    }
    assert!(backed_up, "should trigger controlled reverse-yield out of 1.15 m bottleneck");
    assert!(
        reached && wall_hits == 0 && min_sep >= 0.53,
        "bottleneck reverse-yield failed: reach={reached} wall={wall_hits} sep={min_sep:.3} pos={pos:?}"
    );

    // 2. Solid rear wall directly behind robot inside 1.15 m choke: must NEVER back into wall.
    let mut boxed = Vec::new();
    push_wall(&mut boxed, -0.55, 0.575, 3.0, 0.575);
    push_wall(&mut boxed, -0.55, -0.575, 3.0, -0.575);
    push_wall(&mut boxed, -0.55, -0.575, -0.55, 0.575);
    let p_close = make_pred(1.05, 0.0, 1.05 - 0.75 * 1.5, 0.0, 0.53);
    let (bgrid, binf, bmeas, besdf) =
        build_scene(&boxed, [0.0, 0.0, 0.45], 0.0, vec![p_close], 1.5);
    let bview = bgrid.view(ScanBitmaps { inflated: &binf, measured: &bmeas });
    let mut bctrl = Mppi3dController::new();
    let bref = [[0.0, 0.0, 0.45], [2.5, 0.0, 0.45]];
    match bctrl.step([0.0, 0.0, 0.45], 0.0, LtNavTwist::default(), &bref, [2.5, 0.0, 0.45], None, false, 0.02, &cfg, &bview, &besdf) {
        Mppi3dStepOutcome::Blocked(_) => {}
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(twist.vx >= -0.01, "must not reverse into rear wall: {twist:?}");
        }
        Mppi3dStepOutcome::Reached => panic!("unexpected Reached"),
    }
}

fn push_sloped_box(
    pts: &mut Vec<f32>,
    x0: f32,
    x1: f32,
    y0: f32,
    y1: f32,
    slope: f32,
    z_rel_lo: f32,
    z_rel_hi: f32,
) {
    let mut x = x0;
    while x <= x1 + 1e-4 {
        let z_base = 0.45 + x * slope;
        let mut y = y0;
        while y <= y1 + 1e-4 {
            let mut zr = z_rel_lo;
            while zr <= z_rel_hi + 1e-4 {
                pts.extend_from_slice(&[x, y, z_base + zr, z_base + zr]);
                zr += 0.08;
            }
            y += 0.05;
        }
        x += 0.05;
    }
}

// Steep 30 deg stair activates stair caps (v<=0.45, vy<=0.12, wz<=0.55) and avoids broadside turns.
#[test]
fn steep_stair_caps_speed_and_avoids_broadside() {
    let slope = 30.0_f32.to_radians().tan();
    let mut pts = Vec::new();
    push_sloped_box(&mut pts, -0.4, 2.2, 0.83, 0.88, slope, -0.05, 0.60);
    push_sloped_box(&mut pts, -0.4, 2.2, -0.88, -0.83, slope, -0.05, 0.60);
    // Partial side obstacle on the +Y half of the stairs.
    push_sloped_box(&mut pts, 0.85, 1.15, 0.22, 0.65, slope, -0.05, 0.60);

    let pos = [0.10, 0.0, 0.45 + 0.10 * slope as f64];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let ref_path = [
        [-0.4, 0.0, 0.45 - 0.4 * slope as f64],
        [0.9, 0.0, 0.45 + 0.9 * slope as f64],
        [2.0, 0.0, 0.45 + 2.0 * slope as f64],
    ];
    let goal = [2.0, 0.0, 0.45 + 2.0 * slope as f64];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.85;
    cfg.max_lateral_mps = 0.30;
    cfg.max_yaw_rate_rad_s = 1.20;
    let mut ctrl = Mppi3dController::new();
    let mut cur_pos = pos;
    let mut cur_yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    for step in 0..8 {
        let out = ctrl.step(
            cur_pos,
            cur_yaw,
            vel,
            &ref_path,
            goal,
            None,
            false,
            0.05 + step as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        );
        match out {
            Mppi3dStepOutcome::Command {
                twist,
                yaw_error_rad,
                ..
            } => {
                assert!(
                    twist.vx.hypot(twist.vy) <= 0.51,
                    "stair linear speed cap violated: {twist:?}"
                );
                assert!(twist.vy.abs() <= 0.23, "stair lateral cap violated: {twist:?}");
                assert!(twist.wz.abs() <= 0.86, "stair yaw cap violated: {twist:?}");
                assert!(
                    yaw_error_rad.abs() <= 0.93,
                    "must not turn broadside on steep stairs: yaw_err={yaw_error_rad:.3}"
                );
                cur_pos[0] += twist.vx * cur_yaw.cos() * 0.05;
                cur_pos[1] += twist.vx * cur_yaw.sin() * 0.05;
                cur_pos[2] = 0.45 + cur_pos[0] * slope as f64;
                cur_yaw = normalize_angle(cur_yaw + twist.wz * 0.05);
                vel = twist;
            }
            other => panic!("expected passable stair Command at step {step}, got {other:?}"),
        }
    }
}

// Statically blocked 1.35 m steep narrow stair executes controlled axial retreat instead of spinning.
#[test]
fn blocked_narrow_stair_retreats_axially() {
    let slope = 30.0_f32.to_radians().tan();
    let mut pts = Vec::new();
    push_sloped_box(&mut pts, -0.8, 2.0, 0.65, 0.70, slope, -0.05, 0.60);
    push_sloped_box(&mut pts, -0.8, 2.0, -0.70, -0.65, slope, -0.05, 0.60);
    // Full-width obstacle blocking the staircase ahead.
    push_sloped_box(&mut pts, 0.90, 1.15, -0.65, 0.65, slope, -0.05, 0.60);

    let pos = [0.20, 0.0, 0.45 + 0.20 * slope as f64];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let ref_path = [
        [-0.8, 0.0, 0.45 - 0.8 * slope as f64],
        [0.2, 0.0, 0.45 + 0.2 * slope as f64],
        [1.8, 0.0, 0.45 + 1.8 * slope as f64],
    ];
    let goal = [1.8, 0.0, 0.45 + 1.8 * slope as f64];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.65;
    let mut ctrl = Mppi3dController::new();
    let mut saw_retreat = false;
    let mut vel = LtNavTwist::default();
    let mut cur_pos = pos;
    for step in 0..10 {
        match ctrl.step(
            cur_pos,
            0.0,
            vel,
            &ref_path,
            goal,
            None,
            false,
            0.05 + step as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.wz.abs() <= 0.25, "must not spin on blocked stair: {twist:?}");
                if twist.vx < -0.04 {
                    saw_retreat = true;
                }
                cur_pos[0] += twist.vx * 0.05;
                cur_pos[2] = 0.45 + cur_pos[0] * slope as f64;
                vel = twist;
            }
            other => panic!("expected controlled retreat command on blocked stair, got {other:?}"),
        }
    }
    assert!(saw_retreat, "blocked narrow stair must trigger controlled axial retreat");
}

// Wide asymmetric low overhang (1.01 m open lane centered at y=+0.98) + full-width high lintel.
#[test]
fn wide_overhang_detour_and_lintel_pass() {
    let mut pts = Vec::new();
    // Corridor walls at y = +-1.48.
    let mut x = -1.0_f64;
    while x <= 6.2 {
        for &wy in &[-1.48_f32, 1.48_f32] {
            for iz in 0..14 {
                let wz = 0.10 + iz as f32 * 0.08;
                pts.extend_from_slice(&[x as f32, wy, wz, wz]);
            }
        }
        x += 0.06;
    }
    // Low cantilevered overhang beam: x in [1.82, 2.18], y in [-1.37, +0.47], z in [0.58, 0.88].
    let mut bx = 1.82_f64;
    while bx <= 2.18 {
        let mut by = -1.37_f64;
        while by <= 0.47 {
            let mut bz = 0.58_f64;
            while bz <= 0.88 {
                pts.extend_from_slice(&[bx as f32, by as f32, bz as f32, bz as f32]);
                bz += 0.05;
            }
            by += 0.05;
        }
        bx += 0.05;
    }
    // Full-width high door lintel: x in [3.84, 4.16], y in [-1.48, +1.48], z in [1.22, 1.54].
    let mut lx = 3.84_f64;
    while lx <= 4.16 {
        let mut ly = -1.48_f64;
        while ly <= 1.48 {
            let mut lz = 1.22_f64;
            while lz <= 1.54 {
                pts.extend_from_slice(&[lx as f32, ly as f32, lz as f32, lz as f32]);
                lz += 0.05;
            }
            ly += 0.06;
        }
        lx += 0.05;
    }

    let mut pos = [0.0, 0.0, 0.44];
    let mut yaw = 0.0_f64;
    let goal = [5.5, 0.0, 0.44];
    let ref_path = [[0.0, 0.0, 0.44], [5.5, 0.0, 0.44]];
    let mut spec = SceneSpec::default();
    spec.lm.size_x = 200;
    spec.lm.size_y = 200;
    spec.lm.size_z = 80;
    spec.lm.max_ray_range_m = 6.0;
    spec.lm.min_range_m = 0.22;
    spec.lm.inflate_z_min_m = -0.35;
    spec.lm.inflate_z_max_m = 0.07;
    spec.lm.roll_slide_m = 0.15;
    spec.clr_below = 0.07;
    spec.clr_above = 0.35;
    let (mut grid, inf, meas, mut esdf) =
        build_scene_spec(&spec, &pts, [2.5, 0.0, 0.44], pos, 0.0, Vec::new(), Vec::new(), 0.0);
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.78;
    cfg.max_lateral_mps = 0.273;
    cfg.max_yaw_rate_rad_s = 1.05;
    cfg.max_accel_mps2 = 1.0;
    cfg.max_yaw_accel_rad_s2 = 2.8;
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut max_y = 0.0_f64;
    let dt = 0.02;

    for tick in 1..=600 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.12, 0.35);
                max_y = max_y.max(pos[1]);
                assert_eq!(
                    view.cylinder_occupancy_pitched(pos, yaw, yaw.cos(), yaw.sin(), 0.0),
                    0,
                    "collision at {pos:?} yaw={yaw:.2}"
                );
            }
            Mppi3dStepOutcome::Blocked(r) => {
                panic!("unexpected overhang block ({r}) at t={t:.2} pos={pos:?} yaw={yaw:.2}");
            }
        }
    }
    assert!(reached, "must detour around low overhang and pass under high lintel; ended at {pos:?} max_y={max_y:.2}");
    assert!(max_y > 0.75, "must swing wide around overhang beam: max_y={max_y:.2}");
}

// Concave U-trap where robot slowly creeps along dead-end wall must escalate Blocked cleanly.
#[test]
fn utrap_creeping_stall_escalates_blocked() {
    let mut pts = Vec::new();
    // Side walls at y = +-1.10 and closed back wall at x = 2.60.
    let mut x = -0.6_f64;
    while x <= 2.65 {
        for &wy in &[-1.10_f32, 1.10_f32] {
            for iz in 0..10 {
                let wz = 0.12 + iz as f32 * 0.08;
                pts.extend_from_slice(&[x as f32, wy, wz, wz]);
            }
        }
        x += 0.06;
    }
    let mut y = -1.10_f64;
    while y <= 1.10 {
        for iz in 0..10 {
            let wz = 0.12 + iz as f32 * 0.08;
            pts.extend_from_slice(&[2.60_f32, y as f32, wz, wz]);
        }
        y += 0.06;
    }
    let mut pos = [1.55, 0.0, 0.44];
    let mut yaw = 0.0_f64;
    let goal = [4.8, 0.0, 0.44];
    let ref_path = [[0.0, 0.0, 0.44], [4.8, 0.0, 0.44]];
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, [1.5, 0.0, 0.44], 0.0, Vec::new(), 0.0);
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut blocked_at: Option<f64> = None;
    let dt = 0.02;

    for tick in 1..=350 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_at = Some(t);
                break;
            }
            Mppi3dStepOutcome::Reached => panic!("cannot reach goal through solid U-trap"),
            Mppi3dStepOutcome::Command { twist, .. } => {
                // Emulate slow RL policy drift/creep near dead-end boundary.
                vel.vx = 0.03 * twist.vx.signum();
                vel.vy = 0.02 * twist.vy.signum();
                vel.wz = 0.35 * twist.wz;
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                yaw = normalize_angle(yaw + vel.wz * dt);
                assert_eq!(
                    view.cylinder_occupancy_pitched(pos, yaw, yaw.cos(), yaw.sin(), 0.0),
                    0,
                    "U-trap collision at {pos:?}"
                );
            }
        }
    }
    let bt = blocked_at.expect("slow-creeping U-trap must escalate Blocked within 7 s");
    assert!(bt <= 6.5, "U-trap stall escalation took too long: {bt:.2} s");
}

// Terminal yaw alignment near 0.20 rad must stay above real quadruped RL in-place yaw deadband.
#[test]
fn terminal_yaw_align_clears_rl_deadband() {
    let (grid, inf, meas, esdf) = build_scene(&[], [0.0, 0.0, 0.44], 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, 0.44], [0.05, 0.0, 0.44]];
    let mut max_wz = 0.0_f64;
    for step in 1..=20 {
        let out = ctrl.step(
            [0.0, 0.0, 0.44],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [0.05, 0.0, 0.44],
            Some(0.20),
            true,
            step as f64 * 0.02,
            &cfg,
            &view,
            &esdf,
        );
        match out {
            Mppi3dStepOutcome::Command { twist, .. } => max_wz = max_wz.max(twist.wz),
            other => panic!("expected terminal yaw Command at step {step}, got {other:?}"),
        }
    }
    assert!(
        max_wz >= 0.39,
        "terminal yaw alignment fell inside RL deadband: max_wz={max_wz:.3}"
    );
}

// Robot sitting 0.32 m laterally off a dock with align_terminal_yaw=true must turn & reach goal
// instead of stalling on weak lateral crabbing outside acc_rad.
#[test]
fn lateral_offset_docking_reaches_goal() {
    let (mut grid, inf, meas, mut esdf) = build_scene(&[], [5.70, -0.15, 0.44], 0.0, Vec::new(), 0.0);
    let mut cfg = Mppi3dConfig::default();
    cfg.acceptance_radius_m = 0.32;
    cfg.max_speed_mps = 0.76;
    cfg.max_lateral_mps = 0.266;
    cfg.max_yaw_rate_rad_s = 1.05;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[5.67, -1.55, 0.44], [5.75, 0.00, 0.44]];
    let goal = [5.75, 0.00, 0.44];
    let mut pos = [5.67, -0.33, 0.44];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let dt = 0.02;

    for tick in 1..=250 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, Some(0.0), true, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                // Emulate real RL policy lateral deadband (< 0.20 m/s pure vy barely moves).
                let eff_vy = if twist.vy.abs() < 0.20 { 0.0 } else { 0.35 * twist.vy };
                let eff_wz = if twist.wz.abs() < 0.28 { 0.0 } else { twist.wz };
                let alpha = dt / 0.12;
                vel.vx += alpha * (twist.vx - vel.vx);
                vel.vy += alpha * (eff_vy - vel.vy);
                vel.wz += alpha * (eff_wz - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                yaw = normalize_angle(yaw + vel.wz * dt);
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("unexpected block ({r}) during docking at {pos:?}"),
        }
    }
    assert!(reached, "must reach & align dock without crab-deadband stall; ended at {pos:?} yaw={yaw:.2}");
}

// Terminal yaw alignment stays latched across 4 cm quadruped spin drift outside acc_rad.
#[test]
fn terminal_align_hysteresis_absorbs_spin_drift() {
    let (grid, inf, meas, esdf) = build_scene(&[], [2.0, 1.5, 0.44], 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut cfg = Mppi3dConfig::default();
    cfg.acceptance_radius_m = 0.28;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 1.55, 0.44], [2.0, 1.55, 0.44]];
    let goal = [2.0, 1.55, 0.44];
    // Tick 1 enters acc_rad (d = 0.25 m) and latches terminal alignment toward -pi/2.
    let out1 = ctrl.step(
        [1.82, 1.38, 0.44],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        Some(-0.5 * PI),
        true,
        0.02,
        &cfg,
        &view,
        &esdf,
    );
    assert!(matches!(
        out1,
        Mppi3dStepOutcome::Command {
            execution_frozen: true,
            ..
        }
    ));
    // Tick 2 drifts 4 cm outside acc_rad (d = 0.30 m > 0.28 m) during in-place stepping: must stay
    // in terminal yaw alignment (wz < 0, vx == 0) instead of chattering back to cruise.
    let out2 = ctrl.step(
        [1.79, 1.33, 0.44],
        -0.30,
        LtNavTwist::default(),
        &ref_path,
        goal,
        Some(-0.5 * PI),
        true,
        0.04,
        &cfg,
        &view,
        &esdf,
    );
    match out2 {
        Mppi3dStepOutcome::Command {
            twist,
            execution_frozen,
            ..
        } => {
            assert!(execution_frozen, "must stay latched in terminal alignment across 4 cm drift");
            assert_eq!(twist.vx, 0.0);
            assert!(twist.wz < -0.05, "must continue rotating toward -pi/2: {twist:?}");
        }
        other => panic!("expected latched terminal yaw Command, got {other:?}"),
    }
}

// Blocked poses right outside acc_rad (within 10% rim) and vertically stacked multi-floor goals
// must escalate Blocked instead of stalling indefinitely.
#[test]
fn near_goal_rim_stall_blocks() {
    let mut cfg = Mppi3dConfig::default();
    cfg.acceptance_radius_m = 0.50;
    cfg.height_tolerance_m = 0.40;

    // Case A: Dead-end box traps robot 3 cm outside acc_rad (d_goal_xy = 0.53 <= 1.1 * 0.50 = 0.55).
    let mut pts = Vec::new();
    push_wall(&mut pts, 0.52, -0.90, 0.52, 0.90);
    push_wall(&mut pts, -0.55, 0.45, 0.52, 0.45);
    push_wall(&mut pts, -0.55, -0.45, 0.52, -0.45);
    push_wall(&mut pts, -0.55, -0.45, -0.55, 0.45);
    let pos = [0.0, 0.0, 0.44];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut ctrl = Mppi3dController::new();
    let goal = [0.53, 0.0, 0.44];
    let ref_path = [pos, goal];
    let mut blocked_rim = false;
    for i in 1..=160 {
        let out = ctrl.step(
            pos,
            0.0,
            LtNavTwist::default(),
            &ref_path,
            goal,
            None,
            false,
            (i as f64) * 0.02,
            &cfg,
            &view,
            &esdf,
        );
        if matches!(out, Mppi3dStepOutcome::Blocked(_)) {
            blocked_rim = true;
            break;
        }
    }
    assert!(blocked_rim, "near-goal 3 cm rim stall must escalate Blocked");

    // Case B: Goal directly overhead on upper floor (d_goal_xy = 0.10 <= acc_rad, d_goal_z = 1.6 > h_tol)
    // while trapped in a closed box on the lower floor.
    let mut ctrl_z = Mppi3dController::new();
    let upper_goal = [0.10, 0.0, 2.04];
    let upper_ref = [pos, [2.0, 0.0, 0.44], [2.0, 0.0, 2.04], upper_goal];
    let mut blocked_col = false;
    for i in 1..=160 {
        let out = ctrl_z.step(
            pos,
            0.0,
            LtNavTwist::default(),
            &upper_ref,
            upper_goal,
            None,
            false,
            (i as f64) * 0.02,
            &cfg,
            &view,
            &esdf,
        );
        if matches!(out, Mppi3dStepOutcome::Blocked(_)) {
            blocked_col = true;
            break;
        }
    }
    assert!(blocked_col, "multi-floor vertical-column stall must escalate Blocked");
}

// Terminal yaw alignment with an asymmetric 3D body beside a side obstacle flips to the open
// opposite direction when |yaw_err| > 1.2 rad, and still fails fast in a tight bilateral slot.
#[test]
fn terminal_yaw_flips_around_wall() {
    use lingtu_nav_geom::body::ObbBox;

    let pos = [0.0, 0.0, 0.44];
    let mut cfg = Mppi3dConfig::default();
    cfg.acceptance_radius_m = 0.30;

    // Asymmetric 3D footprint with forward boom protruding to +x = 0.54 m.
    let obb = ObbBox {
        center: [0.18, 0.0, 0.0],
        half_size: [0.36, 0.10, 0.10],
    };
    let build_body_scene = |pts: &[f32]| {
        let mut spec = SceneSpec::default();
        spec.lm.inflation_radius_m = 0.14;
        spec.cyl_off = 0.05;
        spec.cyl_rad = 0.14;
        let (grid, inf, meas, _) =
            build_scene_spec(&spec, pts, pos, pos, 0.0, Vec::new(), Vec::new(), 0.0);
        let grid = grid.with_obb_box(Some(obb));
        let mut esdf = LocalEsdf3d::default();
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.rebuild(&view, pos, 1, 0);
        (grid, inf, meas, esdf)
    };

    // Pillar on front-left at (0.38, 0.22): yaw=0 is clear, CCW +0.25 clips the boom,
    // while rotating CW all the way to target_yaw = +2.2 rad keeps the boom far from the pillar.
    let mut pts = Vec::new();
    push_wall(&mut pts, 0.36, 0.22, 0.44, 0.22);
    let (grid, inf, meas, esdf) = build_body_scene(&pts);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert!(view.turn_clear(pos, 0.0, 0.0), "start pose must be clear");
    assert!(
        !view.turn_clear(pos, 0.0, 0.25),
        "test fixture must block CCW terminal step"
    );
    let mut ctrl = Mppi3dController::new();
    let goal = [0.05, 0.0, 0.44];
    let ref_path = [pos, goal];
    let target_yaw = 2.2;
    let mut yaw = 0.0;
    let mut flipped_cw = false;
    let mut reached = false;
    for i in 1..=500 {
        match ctrl.step(
            pos,
            yaw,
            LtNavTwist::default(),
            &ref_path,
            goal,
            Some(target_yaw),
            true,
            (i as f64) * 0.02,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.wz < -0.10 {
                    flipped_cw = true;
                }
                yaw = normalize_angle(yaw + twist.wz * 0.02);
            }
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Blocked(r) => {
                panic!("side-wall terminal turn should flip CW instead of blocking ({r}) at yaw={yaw:.2}");
            }
        }
    }
    assert!(flipped_cw, "must flip to CW opposite direction around left cabinet");
    assert!(reached, "must reach target_yaw={target_yaw} via open opposite turn (ended yaw={yaw:.2})");

    // Bilateral pillars blocking both CCW and CW sweeps must fail fast to RotateRecovery.
    push_wall(&mut pts, 0.36, -0.22, 0.44, -0.22);
    let (sgrid, sinf, smeas, sesdf) = build_body_scene(&pts);
    let sview = sgrid.view(ScanBitmaps {
        inflated: &sinf,
        measured: &smeas,
    });
    let mut sctrl = Mppi3dController::new();
    let out = sctrl.step(
        pos,
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        Some(target_yaw),
        true,
        0.02,
        &cfg,
        &sview,
        &sesdf,
    );
    assert!(
        matches!(out, Mppi3dStepOutcome::Blocked("terminal_yaw_blocked")),
        "bilateral slot must fail fast, got {out:?}"
    );
}

// Non-terminal pure in-place heading alignment stays above real quadruped RL yaw deadband (~0.35 rad/s).
#[test]
fn initial_align_clears_yaw_deadband() {
    let pos = [0.0, 0.0, 0.44];
    let (grid, inf, meas, esdf) = build_scene(&[], pos, PI, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let ref_path = [pos, [3.0, 0.0, 0.44]];
    let goal = [3.0, 0.0, 0.44];
    let mut yaw = PI - 0.15;
    let mut saw_frozen = false;
    let mut max_frozen_wz = 0.0_f64;
    for i in 1..=80 {
        match ctrl.step(
            pos,
            yaw,
            LtNavTwist::default(),
            &ref_path,
            goal,
            None,
            false,
            (i as f64) * 0.02,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command {
                twist,
                execution_frozen,
                ..
            } => {
                if execution_frozen {
                    saw_frozen = true;
                    max_frozen_wz = max_frozen_wz.max(twist.wz.abs());
                }
                yaw = normalize_angle(yaw + twist.wz * 0.02);
            }
            other => panic!("unexpected outcome during open initial align: {other:?}"),
        }
    }
    assert!(saw_frozen, "large initial heading error must enter execution_frozen");
    assert!(
        max_frozen_wz >= 0.38 - 1e-6,
        "pure in-place align must clear RL yaw deadband >= 0.38 rad/s, got {max_frozen_wz:.3}"
    );
}

// A full-width corridor barricade must escalate Blocked within ~2.2 s and hold Blocked
// continuously for >= 0.80 s (zero Blocked <-> Command flicker resetting BlockageGate).
#[test]
fn barricade_holds_blocked_steadily() {
    let mut pts = Vec::new();
    // 1.35 m wide north aisle sealed across its full width by a barricade at x = 3.45 m.
    push_wall(&mut pts, 1.0, 2.25, 3.6, 2.25);
    push_wall(&mut pts, 1.0, 0.90, 3.6, 0.90);
    push_wall(&mut pts, 3.45, 0.90, 3.45, 2.25);
    let mut pos = [2.62, 1.75, 0.44];
    let mut yaw = 0.35;
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.76;
    cfg.max_yaw_rate_rad_s = 1.05;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[2.0, 1.55, 0.44], [5.75, 1.55, 0.44], [5.75, 0.0, 0.44]];
    let goal = [5.75, 0.0, 0.44];

    let mut first_block_t: Option<f64> = None;
    let mut consec_blocked = 0u32;
    let mut max_consec_blocked = 0u32;
    for i in 1..=250 {
        let t = (i as f64) * 0.02;
        match ctrl.step(
            pos,
            yaw,
            LtNavTwist::default(),
            &ref_path,
            goal,
            Some(0.0),
            true,
            t,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Blocked(_) => {
                if first_block_t.is_none() {
                    first_block_t = Some(t);
                }
                consec_blocked += 1;
                max_consec_blocked = max_consec_blocked.max(consec_blocked);
                if consec_blocked >= 40 {
                    break;
                }
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                consec_blocked = 0;
                // Emulate RL deadband for tiny creep commands (< 0.10 m/s, < 0.35 rad/s).
                let evx = if twist.vx.abs() < 0.10 { 0.0 } else { 0.3 * twist.vx };
                let evy = if twist.vy.abs() < 0.20 { 0.0 } else { 0.3 * twist.vy };
                let ewz = if twist.wz.abs() < 0.35 { 0.0 } else { twist.wz };
                pos[0] += (evx * yaw.cos() - evy * yaw.sin()) * 0.02;
                pos[1] += (evx * yaw.sin() + evy * yaw.cos()) * 0.02;
                yaw = normalize_angle(yaw + ewz * 0.02);
            }
            Mppi3dStepOutcome::Reached => panic!("cannot reach goal through solid barricade"),
        }
    }
    let fb = first_block_t.expect("barricade must trigger Blocked");
    assert!(fb <= 2.5, "barricade must escalate within 2.5 s, got {fb:.2} s");
    assert!(
        max_consec_blocked >= 40,
        "Blocked must hold continuously >= 0.80 s (40 ticks) without flicker, max was {max_consec_blocked}"
    );
}

// A moving pedestrian 3.5 m behind the robot must NOT disable static barricade Blocked escalation.
#[test]
fn rear_pedestrian_does_not_block_barricade_stall() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 1.0, 2.25, 3.6, 2.25);
    push_wall(&mut pts, 1.0, 0.90, 3.6, 0.90);
    push_wall(&mut pts, 3.45, 0.90, 3.45, 2.25);
    let mut pos = [2.62, 1.75, 0.44];
    let mut yaw = 0.20;
    let (mut grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, Vec::new(), 1.5);
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.76;
    cfg.max_yaw_rate_rad_s = 1.05;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[2.0, 1.55, 0.44], [5.75, 1.55, 0.44], [5.75, 0.0, 0.44]];
    let goal = [5.75, 0.0, 0.44];

    let mut first_block_t: Option<f64> = None;
    let mut consec_blocked = 0u32;
    let mut max_consec_blocked = 0u32;
    for i in 1..=200 {
        let t = (i as f64) * 0.02;
        // Pedestrian continuously pacing 3.5 m behind the robot in the rear aisle.
        let ped_x = pos[0] - 3.5;
        let ped_y = 1.55 + 0.35 * (t * 1.4).sin();
        let rear_pred = make_pred(ped_x, ped_y, ped_x - 0.5, ped_y + 0.4 * (t * 1.4).cos(), 0.53);
        grid.update_dynamic_state(pos, yaw, true, 0.0, 1.5, &[rear_pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(view.grid.predictions().len(), 1);
        match ctrl.step(
            pos,
            yaw,
            LtNavTwist::default(),
            &ref_path,
            goal,
            Some(0.0),
            true,
            t,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Blocked(_) => {
                if first_block_t.is_none() {
                    first_block_t = Some(t);
                }
                consec_blocked += 1;
                max_consec_blocked = max_consec_blocked.max(consec_blocked);
                if consec_blocked >= 40 {
                    break;
                }
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                consec_blocked = 0;
                let eff = cfg.actuator.effective_twist([twist.vx, twist.vy, twist.wz]);
                pos[0] += (eff[0] * yaw.cos() - eff[1] * yaw.sin()) * 0.02;
                pos[1] += (eff[0] * yaw.sin() + eff[1] * yaw.cos()) * 0.02;
                yaw = normalize_angle(yaw + eff[2] * 0.02);
            }
            Mppi3dStepOutcome::Reached => panic!("cannot reach goal through solid barricade"),
        }
    }
    let fb = first_block_t.expect("barricade must trigger Blocked despite rear pedestrian");
    assert!(
        fb <= 1.8,
        "wall-to-wall barricade with rear pedestrian must escalate promptly <= 1.8 s, got {fb:.2} s"
    );
    assert!(
        max_consec_blocked >= 40,
        "Blocked must hold continuously >= 0.80 s without flicker, max was {max_consec_blocked}"
    );
}

// Stalled controller ignores a 1-tick clear flicker, then resumes cleanly once the corridor stays
// open for >= clear_hold_s (0.30 s) without requiring an external reset.
#[test]
fn stalled_resumes_after_clear_hold() {
    let mut blocked_pts = Vec::new();
    push_wall(&mut blocked_pts, -0.5, 0.85, 3.5, 0.85);
    push_wall(&mut blocked_pts, -0.5, -0.85, 3.5, -0.85);
    push_wall(&mut blocked_pts, 1.05, -0.85, 1.05, 0.85);

    let mut open_pts = Vec::new();
    push_wall(&mut open_pts, -0.5, 0.85, 3.5, 0.85);
    push_wall(&mut open_pts, -0.5, -0.85, 3.5, -0.85);

    let mut pos = [0.25, 0.0, 0.44];
    let mut yaw = 0.0_f64;
    let (bgrid, binf, bmeas, besdf) = build_scene(&blocked_pts, pos, yaw, Vec::new(), 0.0);
    let bview = bgrid.view(ScanBitmaps {
        inflated: &binf,
        measured: &bmeas,
    });
    let (mut ogrid, oinf, omeas, mut oesdf) = build_scene(&open_pts, pos, yaw, Vec::new(), 0.0);

    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, 0.44], [2.6, 0.0, 0.44]];
    let goal = [2.6, 0.0, 0.44];

    // Phase 1: stall against solid barricade until ProgressChecker latches Stalled.
    let mut t = 0.0_f64;
    let mut stalled = false;
    for _ in 0..80 {
        t += 0.02;
        if let Mppi3dStepOutcome::Blocked("mppi_local_minima_stall") = ctrl.step(
            pos,
            yaw,
            LtNavTwist::default(),
            &ref_path,
            goal,
            None,
            false,
            t,
            &cfg,
            &bview,
            &besdf,
        ) {
            stalled = true;
            break;
        }
    }
    assert!(stalled, "must latch mppi_local_minima_stall at barricade");

    // Phase 2: single 20 ms clear-corridor flicker must stay Blocked.
    t += 0.02;
    let oview0 = ogrid.view(ScanBitmaps {
        inflated: &oinf,
        measured: &omeas,
    });
    let flicker = ctrl.step(
        pos,
        yaw,
        LtNavTwist::default(),
        &ref_path,
        goal,
        None,
        false,
        t,
        &cfg,
        &oview0,
        &oesdf,
    );
    assert!(
        matches!(flicker, Mppi3dStepOutcome::Blocked("mppi_local_minima_stall")),
        "single-tick flicker must remain stalled, got {flicker:?}"
    );

    // Phase 3: return to barricade for 1 tick (resets debounce), then hold open corridor -> resume & reach.
    t += 0.02;
    let _ = ctrl.step(
        pos,
        yaw,
        LtNavTwist::default(),
        &ref_path,
        goal,
        None,
        false,
        t,
        &cfg,
        &bview,
        &besdf,
    );
    let mut vel = LtNavTwist::default();
    let mut resumed_t: Option<f64> = None;
    let mut reached = false;
    let open_start_t = t;
    for _ in 0..260 {
        t += 0.02;
        ogrid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let oview = ogrid.view(ScanBitmaps {
            inflated: &oinf,
            measured: &omeas,
        });
        oesdf.update_if_needed(&oview, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &oview, &oesdf) {
            Mppi3dStepOutcome::Blocked(_) => {
                vel = LtNavTwist::default();
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                if resumed_t.is_none() {
                    resumed_t = Some(t - open_start_t);
                }
                vel = twist;
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * 0.02;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * 0.02;
                yaw = normalize_angle(yaw + vel.wz * 0.02);
            }
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
        }
    }
    let dt_resume = resumed_t.expect("must resume after sustained clear opening");
    assert!(
        (0.30 - 1e-6..=0.45).contains(&dt_resume),
        "resume should wait ~0.30 s clear_hold_s, got {dt_resume:.2} s"
    );
    assert!(reached, "must reach goal after debounced resume, ended at {pos:?}");
}

// Reproduces `multifloor_patrol` Task 2: standing on the flat upper mezzanine (~0.7 m before the
// top downward step) facing 180 deg away from the stairs must turn smoothly with zero Blocked
// flicker and zero false stair-retreat commands before descending.
#[test]
fn flat_landing_before_stairs_turns_without_flicker() {
    let mezz_floor_z = |x: f64| -> f64 {
        if x >= 5.16 {
            0.72
        } else if x >= 3.00 {
            let step = ((x - 3.00) / 0.36).floor().clamp(0.0, 5.0);
            0.36 + 0.06 * (step + 1.0)
        } else {
            0.36
        }
    };

    let mut pts = Vec::new();
    // Upper landing + upper flight treads (x in [2.6, 7.1]) and side guard walls at y = +-1.48.
    let mut x = 2.60_f64;
    while x <= 7.10 {
        let fz = mezz_floor_z(x);
        let mut y = -1.40_f64;
        while y <= 1.40 {
            pts.extend_from_slice(&[x as f32, y as f32, fz as f32, fz as f32]);
            y += 0.12;
        }
        for side_y in [-1.48_f32, 1.48_f32] {
            for iz in 0..12 {
                let wz = fz as f32 + 0.15 + iz as f32 * 0.08;
                pts.extend_from_slice(&[x as f32, side_y, wz, wz]);
            }
        }
        x += 0.08;
    }
    // Mezzanine control panel cabinet behind the turnaround at x = 6.73 (in front of yaw=0).
    let mut py = -0.65_f64;
    while py <= 0.65 {
        for iz in 0..12 {
            let wz = 0.72 + 0.12 + iz as f64 * 0.08;
            pts.extend_from_slice(&[6.73_f32, py as f32, wz as f32, wz as f32]);
        }
        py += 0.06;
    }

    let support_h = 0.43;
    let mut down_ref = Vec::new();
    down_ref.push([6.05, 0.0, mezz_floor_z(6.05) + support_h]);
    for i in (10..=24).rev() {
        let rx = 0.25 * (i as f64);
        down_ref.push([rx, 0.0, mezz_floor_z(rx) + support_h]);
    }
    let goal = *down_ref.last().unwrap();

    let mut pos = [5.69, 0.0, mezz_floor_z(5.69) + support_h];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_stair_scene(&pts, [5.0, 0.0, 1.05], yaw);
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.52;
    cfg.max_yaw_rate_rad_s = 0.85;
    cfg.acceptance_radius_m = 0.35;
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut turned_at: Option<f64> = None;
    let mut descended = false;
    let dt = 0.02;

    for tick in 1..=350 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &down_ref, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                descended = true;
                break;
            }
            Mppi3dStepOutcome::Blocked(reason) => {
                panic!(
                    "mezzanine turnaround flickered Blocked({reason}) at t={t:.2} pos={pos:?} yaw={yaw:.2}"
                );
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(
                    twist.vx >= -0.01,
                    "flat landing must turn around instead of stair-retreat reversing: {twist:?} at pos={pos:?}"
                );
                let eff = cfg.actuator.effective_twist([twist.vx, twist.vy, twist.wz]);
                let alpha = cfg.actuator.lag_alpha(dt);
                vel.vx += alpha * (eff[0] - vel.vx);
                vel.vy += alpha * (eff[1] - vel.vy);
                vel.wz += alpha * (eff[2] - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                pos[2] = mezz_floor_z(pos[0]) + support_h;
                yaw = normalize_angle(yaw + vel.wz * dt);
                if turned_at.is_none() && normalize_angle(yaw - PI).abs() < 0.30 {
                    turned_at = Some(t);
                }
                if pos[0] < 4.50 {
                    descended = true;
                    break;
                }
            }
        }
    }
    let tt = turned_at.expect("must complete 180 deg turnaround on flat mezzanine");
    assert!(tt <= 5.0, "flat mezzanine 180 deg turnaround too slow: {tt:.2} s");
    assert!(descended, "must step onto upper stairs after turnaround, ended at {pos:?} yaw={yaw:.2}");
}

// Verifies safe zero-contact separation in a tight 1.55 m warehouse corner and forward pass
// without reverse in a genuinely wide (>= 2.05 m) corridor with >= 0.95 m passing gap.
#[test]
fn wide_aisle_corner_passes_without_false_reverse() {
    // Part 1: Tight `warehouse_escape` west-corridor corner (1.55 m main aisle with worker at
    // y=1.72 leaving only 0.63 m north gap < robot width + margin). Reverse-yield is permitted;
    // require safe zero-contact separation (`min_sep >= 0.51 m`) and goal reach.
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.86, 2.55, 4.80, 2.55);
    push_wall(&mut pts, -1.86, -0.50, -1.86, 2.55);
    push_wall(&mut pts, -0.17, 1.00, 3.60, 1.00);
    push_wall(&mut pts, -0.17, 0.52, -0.17, 1.00);

    let mut pos = [-1.10, 1.35, 0.44];
    let mut yaw = 1.35_f64;
    let ref_path = [
        [-1.10, 0.00, 0.44],
        [-1.10, 1.78, 0.44],
        [4.20, 1.78, 0.44],
    ];
    let goal = [4.20, 1.78, 0.44];
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, [1.20, 1.30, 0.44], yaw, Vec::new(), 1.5);
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.76;
    cfg.max_yaw_rate_rad_s = 1.05;
    cfg.acceptance_radius_m = 0.32;
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut min_sep = f64::INFINITY;
    let dt = 0.02;

    for tick in 1..=650 {
        let t = tick as f64 * dt;
        let wx = 2.80 - 0.72 * t;
        let wy = 1.72;
        let vis = wx > -0.40;
        let preds = if vis {
            vec![make_pred(wx, wy, wx - 0.72 * 1.5, wy, 0.20 + 0.31)]
        } else {
            Vec::new()
        };
        grid.update_dynamic_state(pos, yaw, true, 0.04, 1.5, &preds);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, Some(0.0), false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.12, 0.35);
                assert_eq!(
                    view.cylinder_occupancy(pos, yaw),
                    0,
                    "wall/rack hit at t={t:.2} pos={pos:?} yaw={yaw:.2}"
                );
                if vis {
                    let (s, c) = yaw.sin_cos();
                    let fsep = (pos[0] + 0.17 * c - wx).hypot(pos[1] + 0.17 * s - wy);
                    let rsep = (pos[0] - 0.17 * c - wx).hypot(pos[1] - 0.17 * s - wy);
                    min_sep = min_sep.min(fsep.min(rsep));
                }
            }
            Mppi3dStepOutcome::Blocked(_) => {
                vel = LtNavTwist::default();
            }
        }
    }
    assert!(
        min_sep >= 0.51,
        "violated worker separation at warehouse corner: min_sep={min_sep:.3} m"
    );
    assert!(reached, "should pass worker cleanly and reach aisle goal, ended at {pos:?}");

    // Part 2: Genuinely wide 2.15 m corridor (walls y=1.00..3.15, worker at y=1.65 leaving
    // 1.30 m net north gap >= 0.95 m beside worker) must pass forward without reverse.
    let mut pts2 = Vec::new();
    push_wall(&mut pts2, -1.86, 3.15, 4.80, 3.15);
    push_wall(&mut pts2, -1.86, -0.50, -1.86, 3.15);
    push_wall(&mut pts2, -0.17, 1.00, 3.60, 1.00);
    push_wall(&mut pts2, -0.17, 0.52, -0.17, 1.00);
    let mut pos2 = [-0.45, 2.05, 0.44];
    let mut yaw2 = 0.05_f64;
    let ref2 = [[-1.10, 0.20, 0.44], [-1.10, 2.15, 0.44], [4.20, 2.15, 0.44]];
    let goal2 = [4.20, 2.15, 0.44];
    let (mut g2, i2, m2, mut e2) = build_scene(&pts2, [1.50, 1.80, 0.44], yaw2, Vec::new(), 1.5);
    let mut ctrl2 = Mppi3dController::new();
    let mut vel2 = LtNavTwist::default();
    let mut reached2 = false;
    let mut min_vx2 = f64::INFINITY;
    let mut min_sep2 = f64::INFINITY;
    for tick in 1..=650 {
        let t = tick as f64 * dt;
        let wx = 2.40 - 0.72 * t;
        let wy = 1.65;
        let vis = wx > -1.30;
        let preds = if vis {
            vec![make_pred(wx, wy, wx - 0.72 * 1.5, wy, 0.20 + 0.31)]
        } else {
            Vec::new()
        };
        g2.update_dynamic_state(pos2, yaw2, true, 0.04, 1.5, &preds);
        let v2 = g2.view(ScanBitmaps { inflated: &i2, measured: &m2 });
        e2.update_if_needed(&v2, pos2, 1, 0);
        match ctrl2.step(pos2, yaw2, vel2, &ref2, goal2, Some(0.0), false, t, &cfg, &v2, &e2) {
            Mppi3dStepOutcome::Reached => {
                reached2 = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                min_vx2 = min_vx2.min(twist.vx);
                advance_pose(&mut pos2, &mut yaw2, &mut vel2, twist, dt, 0.12, 0.35);
                assert_eq!(v2.cylinder_occupancy(pos2, yaw2), 0, "hit rack/wall at {pos2:?}");
                if vis {
                    let (s, c) = yaw2.sin_cos();
                    let sep = (pos2[0] + 0.17 * c - wx)
                        .hypot(pos2[1] + 0.17 * s - wy)
                        .min((pos2[0] - 0.17 * c - wx).hypot(pos2[1] - 0.17 * s - wy));
                    min_sep2 = min_sep2.min(sep);
                }
            }
            Mppi3dStepOutcome::Blocked(_) => vel2 = LtNavTwist::default(),
        }
    }
    assert!(min_vx2 >= -0.02, "wide 2.15 m aisle must not false-reverse: min_vx={min_vx2:.3}");
    assert!(min_sep2 >= 0.50, "wide 2.15 m aisle pass violated separation: {min_sep2:.3} m");
    assert!(reached2, "wide 2.15 m aisle should reach goal, ended at {pos2:?}");
}

// Micro-benchmark across open corridor, cluttered detour, dynamic crossing, and sloped stairs.
#[test]
fn bench_mppi_3d_latency() {
    use std::time::Instant;

    let cfg = Mppi3dConfig::default();

    // 1. Open corridor (flat, steady cruise)
    let mut open_pts = Vec::new();
    push_wall(&mut open_pts, -0.5, 1.10, 4.5, 1.10);
    push_wall(&mut open_pts, -0.5, -1.10, 4.5, -1.10);
    let (og, oi, om, oesdf) = build_scene(&open_pts, [0.5, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let oview = og.view(ScanBitmaps { inflated: &oi, measured: &om });
    let oref = [[0.0, 0.0, 0.45], [2.0, 0.0, 0.45], [4.0, 0.0, 0.45]];
    let mut ctrl = Mppi3dController::new();
    let v_cruise = LtNavTwist { vx: 0.70, vy: 0.0, wz: 0.0 };
    for i in 0..10 {
        let _ = ctrl.step([0.5, 0.0, 0.45], 0.0, v_cruise, &oref, [4.0, 0.0, 0.45], None, false, (i + 1) as f64 * 0.02, &cfg, &oview, &oesdf);
    }
    let n_iters = 400usize;
    let t0 = Instant::now();
    for i in 0..n_iters {
        let _ = ctrl.step([0.5, 0.0, 0.45], 0.0, v_cruise, &oref, [4.0, 0.0, 0.45], None, false, 0.22 + i as f64 * 0.02, &cfg, &oview, &oesdf);
    }
    let open_us = t0.elapsed().as_secs_f64() * 1e6 / n_iters as f64;

    // 2. Cluttered detour (centered pillar obstructing centerline)
    let mut clut_pts = open_pts.clone();
    push_wall(&mut clut_pts, 1.38, -0.18, 1.62, -0.18);
    push_wall(&mut clut_pts, 1.38, 0.18, 1.62, 0.18);
    push_wall(&mut clut_pts, 1.38, -0.18, 1.38, 0.18);
    push_wall(&mut clut_pts, 1.62, -0.18, 1.62, 0.18);
    let (cg, ci, cm, cesdf) = build_scene(&clut_pts, [0.5, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let cview = cg.view(ScanBitmaps { inflated: &ci, measured: &cm });
    let mut cctrl = Mppi3dController::new();
    for i in 0..10 {
        let _ = cctrl.step([0.5, 0.0, 0.45], 0.0, v_cruise, &oref, [4.0, 0.0, 0.45], None, false, (i + 1) as f64 * 0.02, &cfg, &cview, &cesdf);
    }
    let t1 = Instant::now();
    for i in 0..n_iters {
        let _ = cctrl.step([0.5, 0.0, 0.45], 0.0, v_cruise, &oref, [4.0, 0.0, 0.45], None, false, 0.22 + i as f64 * 0.02, &cfg, &cview, &cesdf);
    }
    let clutter_us = t1.elapsed().as_secs_f64() * 1e6 / n_iters as f64;

    // 3. Dynamic crossing (2 active pedestrians)
    let preds = vec![
        LtScanPrediction { start_x: 2.3, start_y: 0.05, end_x: 1.1, end_y: 0.05, radius: 0.53, min_z: -0.5, max_z: 1.8 },
        LtScanPrediction { start_x: 1.8, start_y: -0.9, end_x: 1.8, end_y: 0.4, radius: 0.53, min_z: -0.5, max_z: 1.8 },
    ];
    let (dg, di, dm, desdf) = build_scene(&open_pts, [0.5, 0.0, 0.45], 0.0, preds, 1.5);
    let dview = dg.view(ScanBitmaps { inflated: &di, measured: &dm });
    let mut dctrl = Mppi3dController::new();
    for i in 0..10 {
        let _ = dctrl.step([0.5, 0.0, 0.45], 0.0, v_cruise, &oref, [4.0, 0.0, 0.45], None, false, (i + 1) as f64 * 0.02, &cfg, &dview, &desdf);
    }
    let t2 = Instant::now();
    for i in 0..n_iters {
        let _ = dctrl.step([0.5, 0.0, 0.45], 0.0, v_cruise, &oref, [4.0, 0.0, 0.45], None, false, 0.22 + i as f64 * 0.02, &cfg, &dview, &desdf);
    }
    let dyn_us = t2.elapsed().as_secs_f64() * 1e6 / n_iters as f64;

    // 4. 3D sloped staircase with obstacle box
    let mut s_pts = Vec::new();
    populate_stair_geometry(&mut s_pts, -0.05, 0.90);
    let mut s_ref = Vec::new();
    for i in 0..=34 {
        let x = i as f64 * 0.10;
        s_ref.push([x, 0.0, stair_body_z(x)]);
    }
    let s_pos = [1.0, 0.0, stair_body_z(1.0)];
    let (sg, si, sm, sesdf) = build_stair_scene(&s_pts, [1.7, 0.0, 0.99], 0.0);
    let sview = sg.view(ScanBitmaps { inflated: &si, measured: &sm });
    let mut sctrl = Mppi3dController::new();
    for i in 0..10 {
        let _ = sctrl.step(s_pos, 0.0, LtNavTwist { vx: 0.40, vy: 0.0, wz: 0.0 }, &s_ref, [3.4, 0.0, stair_body_z(3.4)], None, false, (i + 1) as f64 * 0.02, &cfg, &sview, &sesdf);
    }
    let t3 = Instant::now();
    for i in 0..n_iters {
        let _ = sctrl.step(s_pos, 0.0, LtNavTwist { vx: 0.40, vy: 0.0, wz: 0.0 }, &s_ref, [3.4, 0.0, stair_body_z(3.4)], None, false, 0.22 + i as f64 * 0.02, &cfg, &sview, &sesdf);
    }
    let stair_us = t3.elapsed().as_secs_f64() * 1e6 / n_iters as f64;

    eprintln!(
        "[mppi_3d bench] open={open_us:.1}us, clutter={clutter_us:.1}us, dynamic={dyn_us:.1}us, stair={stair_us:.1}us"
    );
}

// 1.65 m corridor (not narrow enough for `in_choke`) with a centered oncoming pedestrian must
// yield/reverse safely under strict collision checks rather than charging head-on via RELAXED_DYN.
#[test]
fn corridor_165cm_headon_yields_no_charge() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -2.0, 0.825, 4.0, 0.825);
    push_wall(&mut pts, -2.0, -0.825, 4.0, -0.825);
    let mut pos = [0.40, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, [1.0, 0.0, 0.45], yaw, Vec::new(), 1.5);
    let ref_path = [[-1.5, 0.0, 0.45], [0.40, 0.0, 0.45], [3.5, 0.0, 0.45]];
    let goal = [3.5, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut min_sep = f64::INFINITY;
    let mut saw_yield = false;
    let dt = 0.02;

    for tick in 1..=180 {
        let t = tick as f64 * dt;
        let px = 2.60 - 0.60 * t;
        let py = 0.0;
        let pred = make_pred(px, py, px - 0.60 * 1.5, py, 0.22 + 0.31);
        grid.update_dynamic_state(pos, yaw, true, 0.04, 1.5, &[pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.vx < -0.10 {
                    saw_yield = true;
                }
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.12, 0.35);
                assert_eq!(
                    view.cylinder_occupancy(pos, yaw),
                    0,
                    "wall hit in 1.65 m corridor at t={t:.2} pos={pos:?}"
                );
            }
            Mppi3dStepOutcome::Blocked(_) => {
                vel = LtNavTwist::default();
            }
            Mppi3dStepOutcome::Reached => break,
        }
        let (s, c) = yaw.sin_cos();
        let fsep = (pos[0] + 0.17 * c - px).hypot(pos[1] + 0.17 * s - py);
        let rsep = (pos[0] - 0.17 * c - px).hypot(pos[1] - 0.17 * s - py);
        min_sep = min_sep.min(fsep.min(rsep));
    }
    assert!(saw_yield, "1.65 m corridor head-on pedestrian must trigger controlled reverse yield");
    assert!(
        min_sep >= 0.52,
        "1.65 m corridor must not charge head-on into oncoming pedestrian: min_sep={min_sep:.3} m"
    );
}

// Descending pedestrian on stairs triggers axial stair retreat (small |wz|, aligned yaw) and
// clamps retreat elevation near the bottom landing instead of extrapolating underground.
#[test]
fn stair_descending_ped_retreats_axially_to_landing() {
    let mut pts = Vec::new();
    let mut x = -1.20_f64;
    while x <= 3.60 {
        let fz = stair_floor_z(x);
        let mut y = -0.68_f64;
        while y <= 0.68 {
            pts.extend_from_slice(&[x as f32, y as f32, fz as f32, fz as f32]);
            y += 0.08;
        }
        for side_y in [-0.72_f32, 0.72_f32] {
            for iz in 0..14 {
                let wz = fz as f32 + 0.15 + iz as f32 * 0.08;
                pts.extend_from_slice(&[x as f32, side_y, wz, wz]);
            }
        }
        x += 0.06;
    }

    let mut ref_path = Vec::new();
    for i in 0..=44 {
        let rx = -1.0 + i as f64 * 0.10;
        ref_path.push([rx, 0.0, stair_body_z(rx)]);
    }
    let landing_z = stair_body_z(0.0);
    let mut pos = [0.85, 0.0, stair_body_z(0.85)];
    let mut yaw = 0.0_f64;
    let goal = [3.4, 0.0, stair_body_z(3.4)];
    let (mut grid, inf, meas, mut esdf) = build_stair_scene(&pts, [1.2, 0.0, 0.99], yaw);
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut saw_retreat = false;
    let mut max_abs_wz = 0.0_f64;
    let mut max_abs_yaw = 0.0_f64;
    let mut min_local_z = f64::INFINITY;
    let mut min_sep = f64::INFINITY;
    let dt = 0.02;

    for tick in 1..=80 {
        let t = tick as f64 * dt;
        let px = 2.05 - 0.35 * t;
        let py = 0.0;
        let pred = LtScanPrediction {
            start_x: px,
            start_y: py,
            end_x: px - 0.35 * 1.5,
            end_y: py,
            radius: 0.22 + 0.31,
            min_z: -0.2,
            max_z: 2.6,
        };
        grid.update_dynamic_state(pos, yaw, true, 0.0, 1.5, &[pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
        esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command {
                twist, local_path, ..
            } => {
                if tick == 1 {
                    let back_z = ctrl
                        .sample_ref_back_z(1.20)
                        .expect("trailing stair reference must capture bottom landing Z");
                    assert!(
                        (back_z - landing_z).abs() < 0.03,
                        "retreat Z behind bottom step must clamp to landing Z ({landing_z:.3}), got {back_z:.3}"
                    );
                }
                if twist.vx < -0.08 {
                    saw_retreat = true;
                }
                max_abs_wz = max_abs_wz.max(twist.wz.abs());
                for p in &local_path {
                    min_local_z = min_local_z.min(p[2]);
                }
                let alpha = dt / 0.12;
                vel.vx += alpha * (twist.vx - vel.vx);
                vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                vel.wz += alpha * (twist.wz - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                pos[2] = stair_body_z(pos[0]);
                yaw = normalize_angle(yaw + vel.wz * dt);
                max_abs_yaw = max_abs_yaw.max(yaw.abs());
                let (s, c) = yaw.sin_cos();
                let dz_half = 0.17
                    * ((stair_body_z(pos[0] + 0.15) - stair_body_z(pos[0] - 0.15)) / 0.30)
                        .clamp(-0.65, 0.65)
                    * c;
                assert_eq!(
                    view.cylinder_occupancy_pitched(pos, yaw, c, s, dz_half),
                    0,
                    "stair collision at t={t:.2} pos={pos:?} yaw={yaw:.2}"
                );
                let fsep = (pos[0] + 0.17 * c - px).hypot(pos[1] + 0.17 * s - py);
                let rsep = (pos[0] - 0.17 * c - px).hypot(pos[1] - 0.17 * s - py);
                min_sep = min_sep.min(fsep.min(rsep));
            }
            Mppi3dStepOutcome::Blocked(r) => {
                panic!("unexpected block ({r}) during axial stair retreat at t={t:.2} pos={pos:?}");
            }
            Mppi3dStepOutcome::Reached => break,
        }
    }
    assert!(saw_retreat, "descending pedestrian on stairs must trigger axial stair retreat");
    assert!(
        max_abs_wz <= 0.46,
        "must not execute broadside S-park on stairs: max_abs_wz={max_abs_wz:.3}"
    );
    assert!(
        max_abs_yaw <= 0.30,
        "robot must stay axially aligned on stairs: max_abs_yaw={max_abs_yaw:.3}"
    );
    assert!(
        min_local_z >= landing_z - 0.03,
        "stair retreat local_path must not extrapolate underground: min_z={min_local_z:.3} < {landing_z:.3}"
    );
    assert!(
        min_sep >= 0.50,
        "stair retreat violated pedestrian separation: min_sep={min_sep:.3} m"
    );
}

// `detour_side` uses wall-clock hold expiry and clears cleanly on return to centerline even if
// the hold expired while off-centerline; frozen clock ticks do not inject extra slew acceleration.
#[test]
fn detour_side_clears_after_hold_and_frozen_dt_holds_slew() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 1.4, 4.5, 1.4);
    push_wall(&mut pts, -0.5, -1.4, 4.5, -1.4);
    let (grid, inf, meas, esdf) = build_scene(&pts, [1.0, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let ref_path = [[0.0, 0.0, 0.45], [4.0, 0.0, 0.45]];
    let goal = [4.0, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();

    // 1. Hold expires at t=0.60 while robot is off-centerline (y=0.20 >= 0.10), then robot returns
    //    to centerline (y=0.02 < 0.10): detour_side must clear to 0 (no permanent latch).
    let mut ctrl = Mppi3dController::new();
    ctrl.detour_side = 1;
    ctrl.detour_hold_until_s = 0.60;
    let _ = ctrl.step(
        [0.5, 0.20, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        None,
        false,
        0.65,
        &cfg,
        &view,
        &esdf,
    );
    assert_eq!(ctrl.detour_side(), 1, "off-centerline robot must keep detour_side until centered");
    let _ = ctrl.step(
        [1.2, 0.02, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        None,
        false,
        1.40,
        &cfg,
        &view,
        &esdf,
    );
    assert_eq!(
        ctrl.detour_side(),
        0,
        "detour_side must reset to 0 after hold expiry once robot returns to centerline"
    );

    // 2. Time-based hold does not prematurely expire at 100 Hz (50 ticks = 0.50 s < 1.00 s).
    let mut ctrl_hz = Mppi3dController::new();
    ctrl_hz.detour_side = -1;
    ctrl_hz.detour_hold_until_s = 1.00;
    for i in 1..=50 {
        let _ = ctrl_hz.step(
            [1.0, 0.0, 0.45],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            goal,
            None,
            false,
            i as f64 * 0.01,
            &cfg,
            &view,
            &esdf,
        );
    }
    assert_eq!(ctrl_hz.detour_side(), -1, "1.0 s hold must survive 50 ticks at 100 Hz (0.50 s)");
    let _ = ctrl_hz.step(
        [1.0, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        None,
        false,
        1.02,
        &cfg,
        &view,
        &esdf,
    );
    assert_eq!(ctrl_hz.detour_side(), 0, "detour_side must clear once now_s >= detour_hold_until_s");

    // 3. Frozen clock tick (now_s == prev) uses dt_ctrl = 0.0 and does not multiply slew accel.
    let mut ctrl_clk = Mppi3dController::new();
    let v1 = match ctrl_clk.step(
        [0.5, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        None,
        false,
        0.02,
        &cfg,
        &view,
        &esdf,
    ) {
        Mppi3dStepOutcome::Command { twist, .. } => twist.vx,
        other => panic!("expected Command on tick 1, got {other:?}"),
    };
    let v2 = match ctrl_clk.step(
        [0.5, 0.0, 0.45],
        0.0,
        LtNavTwist::default(),
        &ref_path,
        goal,
        None,
        false,
        0.02,
        &cfg,
        &view,
        &esdf,
    ) {
        Mppi3dStepOutcome::Command { twist, .. } => twist.vx,
        other => panic!("expected Command on frozen tick, got {other:?}"),
    };
    assert!(
        (v2 - v1).abs() < 1e-9,
        "frozen clock tick must not add spurious slew acceleration: v1={v1:.4} v2={v2:.4}"
    );
}

// A hairpin at a wall end used to alternate between a deadband command and Blocked.
// Hold odometry fixed to exercise both the launch ramp and the later physical stall.
#[test]
fn backout_at_wall_end() {
    let cfg = Mppi3dConfig {
        max_speed_mps: 1.0,
        min_speed_mps: 0.08,
        max_lateral_mps: 0.35,
        max_accel_mps2: 0.75,
        max_yaw_rate_rad_s: 1.0,
        max_yaw_accel_rad_s2: 4.0,
        heading_align_enter_rad: std::f64::consts::FRAC_PI_4,
        acceptance_radius_m: 0.15,
        rect_half_extents: Some([0.55, 0.35]),
        support_height_m: 0.45,
        ..Mppi3dConfig::default()
    };
    let goal = [6.5, 0.0, 0.45];
    for (pos, yaw, tx, ty) in [
        ([-0.524, 1.141, 0.45], 2.637, -0.639, 1.414_f64),
        ([-0.553, -1.126, 0.45], -2.266, -0.617, -1.445),
    ] {
        let side = ty.signum() as f32;
        let mut pts = Vec::new();
        push_wall(&mut pts, -0.475, 1.775 * side, 4.0, 1.775 * side);
        push_wall(&mut pts, -0.475, 1.775 * side, -0.475, 2.0 * side);
        let path = [
            [tx + 0.30, ty - 0.30 * ty.signum(), 0.45],
            [tx, ty, 0.45],
            [tx + 3.0, ty, 0.45],
            goal,
        ];
        let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
        let grid = grid.with_turn_box(cfg.rect_half_extents);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        let mut ctrl = Mppi3dController::new();
        let mut step = |t| {
            ctrl.step(pos, yaw, LtNavTwist::default(), &path, goal, None, false, t, &cfg, &view, &esdf)
        };
        let mut launched = false;
        for tick in 0..24 {
            let out = step(1.0 + tick as f64 * 0.01);
            let Mppi3dStepOutcome::Command { twist, .. } = out else {
                panic!("interrupted reverse launch at {pos:?}, tick {tick}: {out:?}");
            };
            launched |= cfg.actuator.effective_twist([twist.vx, twist.vy, twist.wz])[0] < -0.06;
        }
        assert!(launched, "reverse never cleared the actuator deadband");
        for tick in 0..45 {
            let out = step(5.05 + tick as f64 * 0.01);
            assert!(matches!(out, Mppi3dStepOutcome::Blocked(_)), "pinned at {pos:?}: {out:?}");
        }
    }
}

// Tight 1.12 m static bay where in-place spinning collides with side walls backs out via the
// static reverse-arc fallback and reaches the exit goal instead of returning immediate Blocked.
#[test]
fn static_tight_bay_backs_out_cleanly() {
    let mut pts = Vec::new();
    // 1.12 m tight bay: x in [-0.50, +0.62], y in [-0.56, +0.56], closed wall at x = +0.62.
    push_wall(&mut pts, -0.50, 0.56, 0.62, 0.56);
    push_wall(&mut pts, -0.50, -0.56, 0.62, -0.56);
    push_wall(&mut pts, 0.62, -0.56, 0.62, 0.56);
    // Wide open room outside bay: x in [-2.80, -0.50], y in [-1.50, +1.50].
    push_wall(&mut pts, -0.50, 0.56, -0.50, 1.50);
    push_wall(&mut pts, -0.50, -1.50, -0.50, -0.56);
    push_wall(&mut pts, -2.80, 1.50, -0.50, 1.50);
    push_wall(&mut pts, -2.80, -1.50, -0.50, -1.50);

    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut spec = SceneSpec::default();
    spec.lm.inflation_radius_m = 0.33;
    spec.cyl_off = 0.26;
    spec.cyl_rad = 0.33;
    let (mut grid, inf, meas, mut esdf) = build_scene_spec(
        &spec,
        &pts,
        [-0.80, 0.0, 0.45],
        pos,
        yaw,
        Vec::new(),
        Vec::new(),
        0.0,
    );
    let init_view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert_eq!(init_view.cylinder_occupancy(pos, 0.0), 0, "start pose in 1.12 m bay must be free");
    assert_ne!(
        init_view.cylinder_occupancy(pos, 0.5 * PI),
        0,
        "1.12 m bay fixture must prevent broadside in-place spin"
    );

    let ref_path = [[0.0, 0.0, 0.45], [-2.2, 0.0, 0.45]];
    let goal = [-2.2, 0.0, 0.45];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut saw_backout = false;
    let mut reached = false;
    let dt = 0.02;

    for tick in 1..=550 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.vx < -0.08 {
                    saw_backout = true;
                }
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.12, 0.35);
                assert_eq!(
                    view.cylinder_occupancy(pos, yaw),
                    0,
                    "wall collision during tight bay back-out at t={t:.2} pos={pos:?} yaw={yaw:.2}"
                );
            }
            Mppi3dStepOutcome::Blocked(r) => {
                panic!("tight 1.12 m bay should back out instead of Blocked({r}) at t={t:.2} pos={pos:?}");
            }
        }
    }
    assert!(saw_backout, "tight 1.12 m bay must engage static reverse-arc back-out");
    assert!(reached, "tight 1.12 m bay must back out, turn, and reach exit goal: ended at {pos:?}");
}

// FLAT_FAST with `in_start_margin` evaluates rotated `yaw` inside `no_go_pose` rather than
// leaving `yaw` frozen at `start_yaw`.
#[test]
fn flat_fast_start_margin_no_go_uses_rotated_yaw() {
    // Rear wall at x = -0.43 places robot at (0.0, 0.0, 0.45) inside start margin (`occ != 0`).
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.43, -1.0, -0.43, 1.0);
    let pos = [0.0, 0.0, 0.45];
    let yaw = 0.0_f64;
    let nogo = LtScanNoGoBox {
        min: [0.10, -0.42, 0.0],
        max: [0.20, -0.36, 1.0],
    };
    let (grid_plain, inf, meas, esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let (grid_nogo, _, _, _) = build_scene_spec(
        &SceneSpec::default(), &pts, pos, pos, yaw, vec![nogo], Vec::new(), 0.0,
    );
    let bits = ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    };
    let view_plain = grid_plain.view(bits);
    let view_nogo = grid_nogo.view(bits);

    // Verify setup: clear of no-go box at yaw=0 and yaw=+0.50, hits no-go box when rotated to -0.50.
    assert_ne!(view_plain.cylinder_occupancy(pos, 0.0), 0, "must start in rear wall margin");
    assert!(!grid_nogo.no_go_pose(pos, 0.0, 0.0));
    assert!(grid_nogo.no_go_pose(pos, -0.50, 0.0));
    assert!(!grid_nogo.no_go_pose(pos, 0.50, 0.0));

    let mut ctrl = Mppi3dController::new();
    let ref_path = [pos, [2.5, 0.0, 0.45]];
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_path, [2.5, 0.0, 0.45]);
    let start_esdf = esdf.twin_cylinder_distance_pitched(pos, 1.0, 0.0, 0.17, 0.0) as f64;
    let flat_plane = esdf.flat_plane(pos).expect("flat ESDF plane must be available");
    let flat_occ_plane = view_plain
        .flat_occ_plane(pos)
        .expect("flat occupancy plane must be available");
    let ctx = RolloutCtx {
        target_pt: [1.4, 0.0, 0.45],
        in_start_margin: true,
        departure_floor: (start_esdf - 0.04).max(0.31 * 0.50),
        esdf_safe_shell: 0.31 + 0.75 * 0.05 + 0.05 + 0.02,
        esdf_hard_reject: (0.31_f64 - 0.05 - 0.02).max(0.05),
        flat_plane: Some(flat_plane),
        flat_occ_plane: Some(flat_occ_plane),
        ..make_rollout_ctx(&ctrl, &view_nogo, &esdf, pos, yaw, start_s, [2.5, 0.0, 0.45], start_esdf)
    };

    // CW rotation while creeping forward swings front cylinder into no-go box while still in margin -> FLAT_FAST must reject.
    let seq_cw = [[0.08, 0.0, -0.45]; HORIZON_STEPS];
    let eval_cw = ctrl.evaluate_rollout_impl::<true, false, false, false>(
        &seq_cw,
        &ctx,
        INFEASIBLE_COST,
    );
    assert!(
        !eval_cw.feasible,
        "FLAT_FAST must reject CW rotation into no_go_box using true rotated yaw"
    );

    // Symmetric CCW arc keeps both cylinders clear of no-go box and escapes the rear wall margin.
    let seq_ccw = [[0.08, 0.0, 0.45]; HORIZON_STEPS];
    let eval_ccw = ctrl.evaluate_rollout_impl::<true, false, false, false>(
        &seq_ccw,
        &ctx,
        INFEASIBLE_COST,
    );
    assert!(
        eval_ccw.feasible,
        "FLAT_FAST CCW rotation away from no_go_box must remain feasible"
    );
}

// Narrow 1.32 m stair triggers immediate axial retreat against a descending actor, and stepping
// onto the flat lower landing unlocks oblique lateral pullout even when v_rev_max barely outruns it.
#[test]
fn stair_landing_oblique_yield() {
    let slope = 0.072_f32 / 0.34_f32;
    let stair_z = |x: f64| -> f64 {
        if x <= 0.0 {
            0.45
        } else if x >= 2.72 {
            0.45 + 2.72 * slope as f64
        } else {
            0.45 + x * slope as f64
        }
    };
    let mut pts = Vec::new();
    // Narrow 1.32 m stairwell walls for x in [0.02, 2.74].
    push_sloped_box(&mut pts, 0.02, 2.74, 0.66, 0.72, slope, -0.05, 0.65);
    push_sloped_box(&mut pts, 0.02, 2.74, -0.72, -0.66, slope, -0.05, 0.65);
    // Wing walls + wide lower landing bay walls (x in [-2.35, 0.02], y in [-1.75, 1.75]).
    for &wy in &[1.75_f32, -1.75_f32] {
        let mut x = -2.35_f32;
        while x <= 0.02 {
            for iz in 0..8 {
                let z = 0.15 + iz as f32 * 0.08;
                pts.extend_from_slice(&[x, wy, z, z]);
            }
            x += 0.06;
        }
    }
    let mut wy = -1.75_f32;
    while wy <= 1.75 {
        for iz in 0..8 {
            let z = 0.15 + iz as f32 * 0.08;
            pts.extend_from_slice(&[-2.35, wy, z, z]);
            if wy.abs() >= 0.66 {
                pts.extend_from_slice(&[0.02, wy, z, z]);
            }
        }
        wy += 0.06;
    }

    let ref_path: Vec<[f64; 3]> = (-4..=14)
        .map(|i| {
            let x = i as f64 * 0.25;
            [x, 0.0, stair_z(x)]
        })
        .collect();
    let goal = *ref_path.last().unwrap();
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.54;
    cfg.max_yaw_rate_rad_s = 0.85;

    // Part 1: mid-stair against descending actor at x=2.8 -> immediate axial stair retreat.
    let pos_stair = [1.0, 0.0, stair_z(1.0)];
    let pred_stair = vec![LtScanPrediction {
        start_x: 2.8,
        start_y: 0.0,
        end_x: 2.8 - 0.42 * 1.8,
        end_y: 0.0,
        radius: 0.34,
        min_z: stair_z(2.8) - 0.45,
        max_z: stair_z(2.8) + 1.1,
    }];
    let (g1, inf1, meas1, e1) = build_scene(&pts, pos_stair, 0.0, pred_stair, 1.8);
    let v1 = g1.view(ScanBitmaps {
        inflated: &inf1,
        measured: &meas1,
    });
    let mut ctrl1 = Mppi3dController::new();
    let mut min_stair_vx = 0.0_f64;
    let mut v_stair = LtNavTwist { vx: 0.40, vy: 0.0, wz: 0.0 };
    for step in 0..6 {
        match ctrl1.step(
            pos_stair,
            0.0,
            v_stair,
            &ref_path,
            goal,
            None,
            false,
            0.05 + step as f64 * 0.02,
            &cfg,
            &v1,
            &e1,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(
                    twist.wz.abs() <= 0.25,
                    "mid-stair axial retreat must not twist broadside, got {twist:?}"
                );
                min_stair_vx = min_stair_vx.min(twist.vx);
                v_stair = twist;
            }
            other => panic!("expected mid-stair retreat Command, got {other:?}"),
        }
    }
    assert!(
        min_stair_vx < -0.15,
        "mid-stair descending actor must ramp into axial retreat, got min_vx={min_stair_vx:.3}"
    );

    // Part 2: on flat lower landing (x=-0.45) with close oncoming actor (x=0.65, vx=-0.42) ->
    // oblique/diagonal bay pullout must engage instead of backing straight into the rear wall.
    let pos_land = [-0.45, 0.0, 0.45];
    let pred_land = vec![LtScanPrediction {
        start_x: 0.65,
        start_y: 0.0,
        end_x: 0.65 - 0.42 * 1.8,
        end_y: 0.0,
        radius: 0.34,
        min_z: 0.0,
        max_z: 1.5,
    }];
    let (g2, inf2, meas2, e2) = build_scene(&pts, pos_land, 0.0, pred_land, 1.8);
    let v2 = g2.view(ScanBitmaps {
        inflated: &inf2,
        measured: &meas2,
    });
    let mut ctrl2 = Mppi3dController::new();
    let mut cur_vel = LtNavTwist { vx: -0.40, vy: 0.0, wz: 0.0 };
    let mut saw_oblique = false;
    for step in 0..8 {
        match ctrl2.step(
            pos_land,
            0.0,
            cur_vel,
            &ref_path,
            goal,
            None,
            false,
            0.05 + step as f64 * 0.02,
            &cfg,
            &v2,
            &e2,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.vx < -0.25 && (twist.vy.abs() > 0.08 || twist.wz.abs() > 0.20) {
                    saw_oblique = true;
                }
                cur_vel = twist;
            }
            other => panic!("expected flat-landing reverse yield Command, got {other:?}"),
        }
    }
    assert!(
        saw_oblique,
        "flat lower landing must unlock oblique/diagonal bay pullout against close actor (last={cur_vel:?})"
    );
}

// The minimum launch speed cannot override the lateral limit or a turn in place.
#[test]
fn launch_respects_limits() {
    let raw = LtNavTwist {
        vx: 0.09,
        vy: 0.045,
        wz: 0.4,
    };
    for (limit, frozen) in [(0.0, false), (0.045, false), (0.045, true)] {
        let mut ctrl = Mppi3dController::new();
        let cmd = ctrl.shape_command(raw, 0.01, 0.0, 0.1, limit, 1.0, 0.08, 0.75, 4.0, frozen);
        assert!(cmd.vy.abs() <= limit, "{cmd:?}");
        if frozen {
            assert_eq!(cmd.vx.hypot(cmd.vy), 0.0);
        } else {
            assert!((cmd.vx.hypot(cmd.vy) - 0.08).abs() < 1e-9);
        }
    }
    let lateral = LtNavTwist { vx: 0.0, vy: 0.12, wz: 0.0 };
    let mut ctrl = Mppi3dController::new();
    let cmd = ctrl.shape_command(lateral, 0.01, 0.0, 0.1, 0.045, 1.0, 0.08, 0.75, 4.0, false);
    assert_eq!(cmd.vx.hypot(cmd.vy), 0.0);
}

// Command-delay history tracks actual elapsed dt so 50 Hz and 100 Hz cover the same 60 ms window.
#[test]
fn cmd_hist_window_matches_across_rates() {
    let mut ctrl_50 = Mppi3dController::new();
    let mut ctrl_100 = Mppi3dController::new();
    let raw = LtNavTwist {
        vx: 0.6,
        vy: 0.0,
        wz: 0.2,
    };
    for _ in 0..3 {
        ctrl_50.shape_command(raw, 0.02, 0.0, 0.8, 0.25, 1.0, 0.05, 5.0, 5.0, false);
    }
    for _ in 0..6 {
        ctrl_100.shape_command(raw, 0.01, 0.0, 0.8, 0.25, 1.0, 0.05, 5.0, 5.0, false);
    }
    let dt_50: f64 = ctrl_50.cmd_hist[..ctrl_50.cmd_hist_len as usize]
        .iter()
        .map(|(_, dt)| *dt)
        .sum();
    let dt_100: f64 = ctrl_100.cmd_hist[..ctrl_100.cmd_hist_len as usize]
        .iter()
        .map(|(_, dt)| *dt)
        .sum();
    assert!((dt_50 - 0.06).abs() < 1e-9);
    assert!((dt_100 - 0.06).abs() < 1e-9);
}

// Feedforward delay_frac and time-weighted average must stay invariant across 25/50/100 Hz.
#[test]
fn inflight_feedforward_rate_invariant() {
    let mut ctrl_100 = Mppi3dController::new();
    let mut ctrl_50 = Mppi3dController::new();
    let mut ctrl_25 = Mppi3dController::new();
    let raw = LtNavTwist {
        vx: 0.6,
        vy: 0.0,
        wz: 0.2,
    };
    // 3 ticks at 100 Hz cover 30 ms -> delay_frac = 0.30 (not 0.50 as a tick-count formula gave).
    for _ in 0..3 {
        ctrl_100.shape_command(raw, 0.01, 0.0, 0.8, 0.25, 1.0, 0.05, 100.0, 100.0, false);
    }
    let (u3, frac3) = ctrl_100.inflight_feedforward([0.0; 3]);
    assert!((frac3 - 0.30).abs() < 1e-9, "3 ticks @ 100 Hz must give 0.30, got {frac3}");
    assert!((u3[0] - 0.6).abs() < 1e-6);

    // 6 ticks at 100 Hz, 3 ticks at 50 Hz, and 2 ticks at 25 Hz all saturate the 60 ms window.
    for _ in 0..3 {
        ctrl_100.shape_command(raw, 0.01, 0.0, 0.8, 0.25, 1.0, 0.05, 100.0, 100.0, false);
        ctrl_50.shape_command(raw, 0.02, 0.0, 0.8, 0.25, 1.0, 0.05, 100.0, 100.0, false);
    }
    for _ in 0..2 {
        ctrl_25.shape_command(raw, 0.04, 0.0, 0.8, 0.25, 1.0, 0.05, 100.0, 100.0, false);
    }
    let (u100, f100) = ctrl_100.inflight_feedforward([0.0; 3]);
    let (u50, f50) = ctrl_50.inflight_feedforward([0.0; 3]);
    let (u25, f25) = ctrl_25.inflight_feedforward([0.0; 3]);
    assert!((f100 - 0.50).abs() < 1e-9 && (f50 - 0.50).abs() < 1e-9 && (f25 - 0.50).abs() < 1e-9);
    assert!((u100[0] - u50[0]).abs() < 1e-6 && (u25[0] - u50[0]).abs() < 1e-6);

    // 25 Hz: 20 ms of older command + 40 ms of newer command inside the 60 ms ZOH window.
    let raw2 = LtNavTwist { vx: 0.2, vy: 0.0, wz: -0.4 };
    ctrl_25.shape_command(raw2, 0.04, 0.0, 0.8, 0.25, 1.0, 0.05, 100.0, 100.0, false);
    let (u_mix, f_mix) = ctrl_25.inflight_feedforward([0.0; 3]);
    let expected_vx = (0.2 * 0.04 + 0.6 * 0.02) / 0.06;
    assert!((f_mix - 0.50).abs() < 1e-9);
    assert!(
        (u_mix[0] - expected_vx).abs() < 1e-6,
        "25 Hz ZOH average should be {expected_vx:.4}, got {:.4}",
        u_mix[0]
    );
}

// Dynamic oncoming pedestrian avoidance succeeds cleanly at both 50 Hz and 100 Hz tick rates.
#[test]
fn dynamic_evasion_parity_50hz_and_100hz() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, 1.6, 4.0, 1.6);
    push_wall(&mut pts, -1.0, -1.6, 4.0, -1.6);
    let ref_path = [[0.0, 0.0, 0.44], [3.2, 0.0, 0.44]];
    let goal = [3.2, 0.0, 0.44];
    let cfg = Mppi3dConfig::default();

    for dt in [0.02_f64, 0.01_f64] {
        let mut pos = [0.0, 0.0, 0.44];
        let mut yaw = 0.0_f64;
        let mut vel = LtNavTwist::default();
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, [1.5, 0.0, 0.44], 0.0, Vec::new(), 1.0);
        let mut ctrl = Mppi3dController::new();
        let steps = (10.0 / dt) as usize;
        let mut reached = false;
        let mut min_ped_dist = f64::INFINITY;
        for i in 1..=steps {
            let t = i as f64 * dt;
            let ped_x = 2.6 - 0.60 * t;
            let ped_y = 0.05;
            let dist = (pos[0] - ped_x).hypot(pos[1] - ped_y);
            min_ped_dist = min_ped_dist.min(dist);
            let pred = LtScanPrediction {
                start_x: ped_x,
                start_y: ped_y,
                end_x: ped_x - 0.60 * 1.0,
                end_y: ped_y,
                radius: 0.48,
                min_z: 0.0,
                max_z: 1.7,
            };
            grid.update_dynamic_state(pos, yaw, true, 0.0, 1.0, &[pred]);
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    pos[0] += (twist.vx * yaw.cos() - twist.vy * yaw.sin()) * dt;
                    pos[1] += (twist.vx * yaw.sin() + twist.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + twist.wz * dt);
                    vel = twist;
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    vel = LtNavTwist::default();
                }
            }
        }
        assert!(reached, "dt={dt}: should evade oncoming pedestrian and reach goal (pos={pos:?})");
        assert!(
            min_ped_dist > 0.45,
            "dt={dt}: minimum separation {min_ped_dist:.3} m too close to pedestrian"
        );
    }
}

// Once physically pinned in front of a blocked path for >= 1.5x stall_timeout (3.0 s) or
// stationary >= stall_timeout (2.0 s), follow-up ticks stay latched in Blocked instead of flapping.
#[test]
fn hard_stall_stays_latched() {
    let mut pts = Vec::new();
    // Obstacle directly on centerline at x = 1.15 m with narrow side gap that tempts bypass rollouts.
    push_wall(&mut pts, 1.15, -0.45, 1.15, 0.45);
    let pos = [0.0, 0.0, 0.44];
    let yaw = 0.0;
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let cfg = Mppi3dConfig::default();
    let ref_path = [[0.0, 0.0, 0.44], [3.5, 0.0, 0.44]];
    let goal = [3.5, 0.0, 0.44];

    // Case A: stationary measured velocity triggers and stays latched at >= 4.0 s.
    let mut ctrl = Mppi3dController::new();
    let _ = ctrl.step(pos, yaw, LtNavTwist::default(), &ref_path, goal, None, false, 1.0, &cfg, &view, &esdf);
    for k in 0..6 {
        let t = 5.05 + (k as f64) * 0.02;
        let out = ctrl.step(pos, yaw, LtNavTwist::default(), &ref_path, goal, None, false, t, &cfg, &view, &esdf);
        assert!(
            matches!(out, Mppi3dStepOutcome::Blocked("mppi_local_minima_stall")),
            "tick {k} at t={t:.2} should stay latched in stall, got {out:?}"
        );
    }

    // A plausible detour can launch once. If the vehicle does not move
    // through another stall timeout, the same guess cannot keep restarting.
    let mut starts = 0;
    let mut waiting = true;
    for i in 1..=140 {
        let t = 5.15 + i as f64 * 0.05;
        let out = ctrl.step(pos, yaw, LtNavTwist::default(), &ref_path, goal, None, false, t, &cfg, &view, &esdf);
        let moving = matches!(out, Mppi3dStepOutcome::Command { .. });
        if moving && waiting {
            starts += 1;
        }
        waiting = !moving;
    }
    assert_eq!(starts, 1);
    assert!(waiting);

    // Case B: non-zero vibration velocity without progress latches at >= 1.5x stall_timeout (6.0 s).
    let mut ctrl2 = Mppi3dController::new();
    let jitter_vel = LtNavTwist { vx: 0.12, vy: 0.0, wz: 0.0 };
    let _ = ctrl2.step(pos, yaw, jitter_vel, &ref_path, goal, None, false, 1.0, &cfg, &view, &esdf);
    for k in 0..6 {
        let t = 7.05 + (k as f64) * 0.02;
        let out = ctrl2.step(pos, yaw, jitter_vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf);
        assert!(
            matches!(out, Mppi3dStepOutcome::Blocked("mppi_local_minima_stall")),
            "hard-stall tick {k} at t={t:.2} should stay latched, got {out:?}"
        );
    }
}

// Margin-start robot pinned between tight parallel walls must not emit a non-escaping Command.
#[test]
fn margin_trapped_never_reports_escape() {
    let mut pts = Vec::new();
    // 0.62 m corridor (wall at y = +/- 0.31 m): robot starts in inflation margin with no exit.
    push_wall(&mut pts, -1.5, 0.31, 3.0, 0.31);
    push_wall(&mut pts, -1.5, -0.31, 3.0, -0.31);
    let pos = [0.0, 0.0, 0.44];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 1.5);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut ctrl = Mppi3dController::new();
    let cfg = Mppi3dConfig::default();
    let ref_path = [[0.0, 0.0, 0.44], [2.5, 0.0, 0.44]];
    let out = ctrl.step(
        pos,
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [2.5, 0.0, 0.44],
        None,
        false,
        0.02,
        &cfg,
        &view,
        &esdf,
    );
    assert!(
        matches!(out, Mppi3dStepOutcome::Blocked(_)),
        "pinned margin-start without free exit must block, got {out:?}"
    );
}

// A valid slow task can cap both the static escape and moving-actor seed speeds.
#[test]
fn slow_task_planning() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, 1.50, 4.0, 1.50);
    push_wall(&mut pts, -1.0, -1.50, 4.0, -1.50);
    let actor = LtScanPrediction {
        start_x: 1.5,
        start_y: 0.0,
        end_x: 0.5,
        end_y: 0.0,
        radius: 0.25,
        min_z: 0.0,
        max_z: 1.5,
    };
    let pos = [0.0, 0.0, 0.45];
    let goal = [3.0, 0.0, 0.45];
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.10,
        min_speed_mps: 0.02,
        ..Mppi3dConfig::default()
    };
    for preds in [vec![], vec![actor]] {
        let clear = preds.is_empty();
        let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, preds, 1.5);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        let out = Mppi3dController::new().step(
            pos, 0.0, LtNavTwist::default(), &[pos, goal], goal, None, false, 0.02, &cfg, &view, &esdf,
        );
        match out {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.vx.abs() <= cfg.max_speed_mps);
                if clear {
                    assert!(twist.vx > 0.0);
                }
            }
            Mppi3dStepOutcome::Blocked(_) if !clear => {}
            other => panic!("unexpected slow task outcome: {other:?}"),
        }
    }
}

// Low task speed cap (0.20 m/s) must bound reverse yield speed too instead of flooring at 0.30 m/s.
#[test]
fn low_speed_reverse_respects_cap() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -2.0, 0.65, 3.0, 0.65);
    push_wall(&mut pts, -2.0, -0.65, 3.0, -0.65);
    let ped = LtScanPrediction {
        start_x: 0.70,
        start_y: 0.0,
        end_x: -0.30,
        end_y: 0.0,
        radius: 0.35,
        min_z: 0.0,
        max_z: 1.5,
    };
    let pos = [0.0, 0.0, 0.44];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, vec![ped], 1.5);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.20;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, 0.44], [2.5, 0.0, 0.44]];
    let out = ctrl.step(
        pos,
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [2.5, 0.0, 0.44],
        None,
        false,
        0.02,
        &cfg,
        &view,
        &esdf,
    );
    if let Mppi3dStepOutcome::Command { twist, .. } = out {
        assert!(
            twist.vx >= -cfg.max_speed_mps - 1e-6 && twist.vx <= cfg.max_speed_mps + 1e-6,
            "low-speed cap violated during reverse yield: vx={:.3}",
            twist.vx
        );
    }
}

// Paired with margin_trapped_never_reports_escape: grazing a real-dimension 0.98 m doorway jamb
// must escape margin cleanly and transit the doorway without measured collision.
#[test]
fn narrow_doorway_margin_escape_passes() {
    let mut pts = Vec::new();
    // Doorway at x = 0.80 with 0.98 m opening (y in [-0.49, +0.49]) plus +Y entry wall.
    push_wall(&mut pts, 0.80, 0.49, 0.80, 2.20);
    push_wall(&mut pts, 0.80, -2.20, 0.80, -0.49);
    push_wall(&mut pts, -0.40, 0.49, 0.80, 0.49);

    let mut pos = [0.0, 0.25, 0.44];
    let mut yaw = 0.0_f64;
    let ref_path = [[0.0, 0.25, 0.44], [0.80, 0.0, 0.44], [2.20, 0.0, 0.44]];
    let goal = [2.20, 0.0, 0.44];
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, [0.80, 0.0, 0.44], 0.0, Vec::new(), 0.0);
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut saw_margin_escape = false;
    let mut cleared_margin = false;
    let dt = 0.02;

    for tick in 1..=260 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => break,
            Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => {
                if tick == 1 {
                    assert!(margin_escaping, "tick 1 grazing doorway jamb must enter margin escape");
                    saw_margin_escape = true;
                }
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.12, 0.45);
                let occ = view.inflated_occupancy(pos, yaw);
                if occ == 0 {
                    cleared_margin = true;
                } else if cleared_margin {
                    panic!("re-entered inflated obstacle after margin escape at {pos:?} yaw={yaw:.2}");
                }
                assert!(
                    esdf.distance_m(pos) >= 0.14,
                    "wall collision during narrow doorway escape at {pos:?} esdf={:.3}",
                    esdf.distance_m(pos)
                );
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("unexpected doorway block ({r}) at {pos:?}"),
        }
    }
    assert!(saw_margin_escape && cleared_margin, "expected margin escape into free space");
    assert!(pos[0] >= 1.7, "expected doorway transit past x=1.7, got {pos:?}");
}

// In an open hall with converging multi-actor threats, MPPI must execute a live escape velocity
// instead of freezing at zero speed or reporting a large yaw error that triggers safety-stop loops.
#[test]
fn open_hall_multi_threat_escapes_without_freeze() {
    let pts = Vec::new();
    let pos = [0.0, 0.0, 0.45];
    let yaw = 0.0;
    let preds = vec![
        LtScanPrediction {
            start_x: 1.4,
            start_y: 0.0,
            end_x: 0.1,
            end_y: 0.0,
            radius: 0.78,
            min_z: 0.0,
            max_z: 1.7,
        },
        LtScanPrediction {
            start_x: 1.3,
            start_y: 0.9,
            end_x: 0.2,
            end_y: 0.1,
            radius: 0.78,
            min_z: 0.0,
            max_z: 1.7,
        },
        LtScanPrediction {
            start_x: 1.2,
            start_y: -1.1,
            end_x: 0.4,
            end_y: -0.2,
            radius: 0.78,
            min_z: 0.0,
            max_z: 1.7,
        },
        LtScanPrediction {
            start_x: 2.0,
            start_y: 0.3,
            end_x: 0.5,
            end_y: -0.3,
            radius: 0.78,
            min_z: 0.0,
            max_z: 1.7,
        },
    ];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, preds, 1.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let ref_path = [[0.0, 0.0, 0.45], [5.0, 0.0, 0.45]];
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let outcome = ctrl.step(
        pos,
        yaw,
        LtNavTwist::default(),
        &ref_path,
        [5.0, 0.0, 0.45],
        None,
        false,
        0.10,
        &cfg,
        &view,
        &esdf,
    );
    match outcome {
        Mppi3dStepOutcome::Command {
            twist,
            execution_frozen,
            yaw_error_rad,
            ..
        } => {
            assert!(!execution_frozen, "open-hall multi-threat escape must not freeze");
            let motion = twist.vx.hypot(twist.vy) + twist.wz.abs();
            assert!(
                motion > 0.10,
                "expected active escape command, got ({:.3},{:.3},{:.3})",
                twist.vx,
                twist.vy,
                twist.wz
            );
            assert!(
                yaw_error_rad.abs() <= 1e-6,
                "active dynamic escape must suppress yaw-align safety stop (got {yaw_error_rad:.3})"
            );
        }
        other => panic!("expected live escape Command, got {other:?}"),
    }
}

// Static MLS-vs-odom Z offset on a 3D slope must not levitate rollouts over a low rock ledge.
#[test]
fn near_z_anchor_blocks_ledge_jump() {
    let slope = 0.05_f64;
    let mut pts = Vec::new();
    // Low protruding rock ledge sitting on the slope (z = 0.33 + x*slope, inflates +0.20 m to
    // 0.53 + x*slope: hits robot body at 0.45 + x*slope, but would be missed if rollouts jumped
    // +0.10 m/step toward an elevated MLS z_ref).
    let mut x = 1.00_f32;
    while x <= 1.35 {
        let lz = 0.33 + x * slope as f32;
        let mut y = -0.45_f32;
        while y <= 0.20 {
            pts.extend_from_slice(&[x, y, lz, lz]);
            y += 0.05;
        }
        x += 0.05;
    }
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let ref_path = [
        [0.0, 0.0, 0.61],
        [1.5, 0.0, 0.61 + 1.5 * slope],
        [3.0, 0.0, 0.61 + 3.0 * slope],
    ];
    let goal = [3.0, 0.0, 0.61 + 3.0 * slope];
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, [1.0, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let mut ctrl = Mppi3dController::new();
    let cfg = Mppi3dConfig::default();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut max_y = 0.0_f64;
    let dt = 0.02;

    for tick in 1..=500 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
        esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                let alpha = dt / 0.12;
                vel.vx += alpha * (twist.vx - vel.vx);
                vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                vel.wz += alpha * (twist.wz - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                pos[2] = 0.45 + pos[0] * slope;
                yaw = normalize_angle(yaw + vel.wz * dt);
                max_y = max_y.max(pos[1]);
                assert_eq!(
                    view.cylinder_occupancy(pos, yaw),
                    0,
                    "levitated into low rock ledge at {pos:?} yaw={yaw:.2}"
                );
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("unexpected block ({r}) at {pos:?}"),
        }
    }
    assert!(reached, "should detour around low ledge and reach goal: ended at {pos:?}");
    assert!(max_y > 0.35, "should detour toward +y around ledge: max_y={max_y:.3}");
}

// While starting inside inflated margin (`occ != 0`), rollouts for t>=1 must not ratchet below start_esdf.
#[test]
fn margin_escape_blocks_ratchet() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 0.45, -1.5, 0.45, 1.5);
    // Front cylinder center at x=0.17 is 0.28 m from wall x=0.45 (< 0.31 m radius -> occ != 0).
    let pos = [0.0, 0.0, 0.45];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    assert_ne!(view.cylinder_occupancy(pos, 0.0), 0);
    let start_esdf = esdf.twin_cylinder_distance_pitched(pos, 1.0, 0.0, 0.17, 0.0) as f64;
    let ref_path = [[0.0, 0.0, 0.45], [2.5, 0.0, 0.45]];
    let mut ctrl = Mppi3dController::new();
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_path, [2.5, 0.0, 0.45]);
    let ctx = RolloutCtx {
        target_pt: [1.4, 0.0, 0.45],
        in_start_margin: true,
        departure_floor: (start_esdf - 0.04).max(0.31 * 0.50),
        esdf_safe_shell: 0.31 + 0.75 * 0.05 + 0.05 + 0.02,
        esdf_hard_reject: (0.31_f64 - 0.05 - 0.02).max(0.05),
        ..make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, [2.5, 0.0, 0.45], start_esdf)
    };
    // Creep forward at 0.12 m/s toward the wall: t=0 moves within 4 cm slack,
    // t=1 moves deeper below start_esdf while still occ != 0 -> must be rejected.
    let creep_into_wall = [[0.12, 0.0, 0.0]; HORIZON_STEPS];
    let eval = ctrl.evaluate_rollout_impl::<false, false, false, true>(
        &creep_into_wall,
        &ctx,
        INFEASIBLE_COST,
    );
    assert!(
        !eval.feasible,
        "creeping deeper into wall from occ!=0 must be infeasible (cost={:.2})",
        eval.cost
    );
}

// 1.23 m/s head-on pedestrian in open lane dodges cleanly without collision or forward/reverse oscillation.
#[test]
fn fast_headon_no_oscillation() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 0.0, 3.0, 7.0, 3.0);
    push_wall(&mut pts, 0.0, -3.0, 7.0, -3.0);
    let mut pos = [1.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, [3.5, 0.0, 0.45], 0.0, Vec::new(), 1.0);
    let ref_path = [[1.0, 0.0, 0.45], [3.5, 0.0, 0.45], [6.0, 0.0, 0.45]];
    let goal = [6.0, 0.0, 0.45];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.30;
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    let mut min_sep = f64::INFINITY;
    let mut vx_flips = 0usize;
    let mut last_vx_sign = 0i8;
    let dt = 0.02;

    for tick in 1..=600 {
        let t = tick as f64 * dt;
        let px = 6.5 - 1.23 * t;
        let py = 0.0;
        let (s, c) = yaw.sin_cos();
        let fsep = (pos[0] + 0.17 * c - px).hypot(pos[1] + 0.17 * s - py);
        let rsep = (pos[0] - 0.17 * c - px).hypot(pos[1] - 0.17 * s - py);
        min_sep = min_sep.min(fsep.min(rsep));
        let pred = LtScanPrediction {
            start_x: px,
            start_y: py,
            end_x: px - 1.23 * 1.0,
            end_y: py,
            radius: 0.25 + 0.31,
            min_z: -0.5,
            max_z: 1.8,
        };
        grid.update_dynamic_state(pos, yaw, true, 0.05, 1.0, &[pred]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.vx.abs() > 0.12 {
                    let sg = if twist.vx > 0.0 { 1 } else { -1 };
                    if last_vx_sign != 0 && sg != last_vx_sign {
                        vx_flips += 1;
                    }
                    last_vx_sign = sg;
                }
                let alpha = dt / 0.14;
                vel.vx += alpha * (twist.vx - vel.vx);
                vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                vel.wz += alpha * (twist.wz - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                yaw = normalize_angle(yaw + vel.wz * dt);
                assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "wall hit at {pos:?}");
            }
            Mppi3dStepOutcome::Blocked(_) => vel = LtNavTwist::default(),
        }
    }
    assert!(reached, "must pass 1.23 m/s oncoming pedestrian and reach goal: {pos:?}");
    assert!(min_sep >= 0.54, "oncoming pedestrian clearance too small: {min_sep:.3} m");
    assert!(vx_flips <= 2, "must not oscillate forward/reverse: vx_flips={vx_flips}");
}

// Centered 0.90 m/s head-on actor sealing a 2.04 m corridor (just above cyl_rad + 0.65)
// must keep reverse-yield active instead of dropping into stationary strafe.
#[test]
fn sealed_2m_corridor_reverse_yields() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.5, 1.02, 5.5, 1.02);
    push_wall(&mut pts, -1.5, -1.02, 5.5, -1.02);
    let pos = [1.5, -0.05, 0.45];
    let yaw = 0.0_f64;
    let pred = LtScanPrediction {
        start_x: 2.65,
        start_y: 0.0,
        end_x: 1.75,
        end_y: 0.0,
        radius: 0.31 + 0.38,
        min_z: -0.5,
        max_z: 1.8,
    };
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, vec![pred], 1.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[-1.0, 0.0, 0.45], [5.0, 0.0, 0.45]];
    let mut last_vx = 0.0_f64;
    for tick in 0..8 {
        let out = ctrl.step(
            pos,
            yaw,
            LtNavTwist::default(),
            &ref_path,
            [5.0, 0.0, 0.45],
            None,
            false,
            1.0 + (tick as f64) * 0.05,
            &cfg,
            &view,
            &esdf,
        );
        match out {
            Mppi3dStepOutcome::Command { twist, .. } => last_vx = twist.vx,
            other => panic!("expected reverse-yield Command at tick {tick}, got {other:?}"),
        }
    }
    assert!(
        last_vx < -0.15,
        "sealed 2m corridor head-on must reverse-yield, got vx={last_vx:.3}"
    );
}

// Closed-loop 50 Hz 2.40 m corridor with cyl_rad=0.40, cyl_off=0.25 and a centered 0.90 m/s
// non-yielding pedestrian appearing 1.40 m ahead: robot must commit to one shoulder without
// side-flip oscillation, never drop into zero-vx strafe, clear the actor, and reach the goal.
#[test]
fn tight_headon_240cm_clean_pass() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 2.0, 1.20, 14.0, 1.20);
    push_wall(&mut pts, 2.0, -1.20, 14.0, -1.20);
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 240,
        size_y: 80,
        size_z: 36,
        max_ray_range_m: 8.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let map_center = [8.0, 0.0, 0.45];
    lm.update(map_center, &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);

    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[2.0, 0.0, 0.45], [13.5, 0.0, 0.45]];
    let goal = [13.5, 0.0, 0.45];

    let mut pos = [8.16, -0.08, 0.45];
    let mut yaw = -0.02_f64;
    let mut vel = LtNavTwist {
        vx: -0.20,
        vy: -0.20,
        wz: 0.0,
    };
    let mut ped_x = 9.56_f64;
    let ped_v = -0.90_f64;
    let dt = 0.02_f64;
    let mut esdf = LocalEsdf3d::default();
    let mut esdf_built = false;
    let mut min_sep = f64::INFINITY;
    let mut side_flips = 0usize;
    let mut rev_ticks = 0usize;
    let mut last_side: i8 = 0;
    let mut reached = false;
    // Track 5 Hz prediction snapshots with realistic 0..0.20 s age.
    let mut snap_ped_x = ped_x;
    let mut snap_t = 0.0_f64;

    for step in 0..750 {
        let now_s = step as f64 * dt;
        ped_x += ped_v * dt;
        if step % 10 == 0 {
            snap_ped_x = ped_x;
            snap_t = now_s;
        }
        let pred_age = (now_s - snap_t).max(0.0);
        let preds = if ped_x > pos[0] - 0.8 && ped_x < pos[0] + 4.0 {
            vec![LtScanPrediction {
                start_x: snap_ped_x,
                start_y: 0.0,
                end_x: snap_ped_x + ped_v * 1.0,
                end_y: 0.0,
                radius: 0.30 + 0.40,
                min_z: -0.5,
                max_z: 1.8,
            }]
        } else {
            Vec::new()
        };
        let gcfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: meta.resolution_m,
            cylinder_offset: 0.25,
            cylinder_radius: 0.40,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 1.0,
            max_departure_yaw_rate_rad_s: 0.8,
            heading_sweep_padding: 0.0,
            robot_yaw: yaw,
            robot_pos: pos,
            prediction_age_s: pred_age,
            prediction_horizon_s: 1.0,
            size_x: meta.size_x as i32,
            size_y: meta.size_y as i32,
            size_z: meta.size_z as i32,
            resolution: meta.resolution_m,
            aabb_min: meta.min_xyz,
            aabb_max: meta.max_xyz,
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        if !esdf_built {
            esdf.rebuild(&view, map_center, meta.generation, 0);
            esdf_built = true;
        }
        let d_ped = (pos[0] - ped_x).hypot(pos[1]);
        min_sep = min_sep.min(d_ped);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, now_s, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                if twist.vx < -0.05 {
                    rev_ticks += 1;
                }
                if let Some(lp_end) = local_path.last() {
                    if lp_end[1].abs() > 0.25 {
                        let s = if lp_end[1] > 0.0 { 1 } else { -1 };
                        if last_side != 0 && s != last_side && ped_x > pos[0] - 0.5 {
                            side_flips += 1;
                        }
                        last_side = s;
                    }
                }
                let eff = cfg.actuator.effective_twist([twist.vx, twist.vy, twist.wz]);
                let alpha = cfg.actuator.lag_alpha(dt);
                vel.vx += alpha * (eff[0] - vel.vx);
                vel.vy += alpha * (eff[1] - vel.vy);
                vel.wz += alpha * (eff[2] - vel.wz);
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                yaw = normalize_angle(yaw + vel.wz * dt);
                assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "wall hit at step {step}: {pos:?} yaw={yaw:.2}");
            }
            Mppi3dStepOutcome::Blocked(_) => vel = LtNavTwist::default(),
        }
    }
    assert!(reached, "must reach goal after passing ped: pos={pos:?} min_sep={min_sep:.3}");
    assert!(min_sep >= 0.62, "pedestrian clearance too small: min_sep={min_sep:.3} m");
    assert_eq!(side_flips, 0, "must not flip dodge side during pass: side_flips={side_flips}");
    assert!(
        rev_ticks <= 125,
        "2.40 m head-on pass should not reverse excessively: rev_ticks={rev_ticks}"
    );
}

// Once a closing actor enters `hard_r` during a tight-corridor reverse yield (`relaxed_dyn`),
// minimax peak-penetration must keep retreating onto the shoulder rather than stopping `vx=0`
// to shorten dwell time inside `hard_r`.
#[test]
fn relaxed_dyn_keeps_retreat_velocity() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 2.0, 1.20, 14.0, 1.20);
    push_wall(&mut pts, 2.0, -1.20, 14.0, -1.20);
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 240,
        size_y: 80,
        size_z: 36,
        max_ray_range_m: 8.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let map_center = [8.0, 0.0, 0.45];
    lm.update(map_center, &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);

    let pos = [8.06, -0.30, 0.45];
    let yaw = 0.31_f64;
    let preds = vec![LtScanPrediction {
        start_x: 8.93,
        start_y: 0.0,
        end_x: 8.03,
        end_y: 0.0,
        radius: 0.30 + 0.40,
        min_z: -0.5,
        max_z: 1.8,
    }];
    let gcfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: 0.25,
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 1.0,
        max_departure_yaw_rate_rad_s: 0.8,
        heading_sweep_padding: 0.0,
        robot_yaw: yaw,
        robot_pos: pos,
        prediction_age_s: 0.15,
        prediction_horizon_s: 1.0,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, map_center, meta.generation, 0);

    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[2.0, 0.0, 0.45], [13.5, 0.0, 0.45]];
    let mut twist = LtNavTwist {
        vx: -0.72,
        vy: -0.35,
        wz: 0.22,
    };
    ctrl.sync_last_cmd(twist);
    for tick in 0..5 {
        match ctrl.step(
            pos,
            yaw,
            twist,
            &ref_path,
            [13.5, 0.0, 0.45],
            None,
            false,
            1.0 + tick as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist: next, .. } => twist = next,
            other => panic!("expected Command on tick {tick}, got {other:?}"),
        }
    }
    assert!(
        twist.vx < -0.35,
        "relaxed_dyn must keep retreating onto shoulder, got vx={:.3} vy={:.3} wz={:.3}",
        twist.vx,
        twist.vy,
        twist.wz
    );
}

// After reverse-arcing out of a narrow U-trap mouth (`last_cmd = (-0.28, 0, +0.42)`),
// arriving at `yaw = +0.70` with a south exit route (`heading ≈ -2.02`, CW shorter than CCW)
// must latch CW (`wz < -0.25`) instead of spinning CCW through `±PI` and stalling.
#[test]
fn backout_exit_turns_shortest_way() {
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 100,
        size_y: 100,
        size_z: 30,
        max_ray_range_m: 8.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let pos = [5.89, -0.35, 0.46];
    let mut pts = Vec::<f32>::new();
    for ix in 65..=100 {
        let x = ix as f32 * 0.10;
        for iz in 2..=12 {
            let z = iz as f32 * 0.10;
            pts.extend_from_slice(&[x, 0.85, z, x, -0.85, z]);
        }
    }
    lm.update(pos, &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);

    let yaw = 0.70_f64;
    let gcfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: 0.25,
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.9,
        max_departure_yaw_rate_rad_s: 0.8,
        heading_sweep_padding: 0.0,
        robot_yaw: yaw,
        robot_pos: pos,
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, pos, meta.generation, 0);

    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut ctrl = Mppi3dController::new();
    // Simulate exiting `static_backing_out` with stale CCW alignment state and reverse-arc twist.
    ctrl.aligning_heading = true;
    ctrl.align_turn_dir = 1;
    let mut twist = LtNavTwist {
        vx: -0.28,
        vy: 0.0,
        wz: 0.42,
    };
    ctrl.sync_last_cmd(twist);
    let ref_path = [
        [6.45, -0.12, 0.46],
        [5.94, -0.20, 0.46],
        [5.66, -0.78, 0.46],
        [5.50, -2.10, 0.46],
        [14.28, -2.06, 0.46],
    ];
    let mut cur_yaw = yaw;
    for tick in 0..10 {
        match ctrl.step(
            pos,
            cur_yaw,
            twist,
            &ref_path,
            [18.0, 0.0, 0.46],
            None,
            false,
            24.25 + tick as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist: next, .. } => {
                twist = next;
                cur_yaw += twist.wz * 0.05;
            }
            other => panic!("expected Command on tick {tick}, got {other:?}"),
        }
    }
    assert!(
        twist.wz < -0.25 && cur_yaw < yaw,
        "must turn CW (shortest path) out of U-trap mouth, got wz={:.3} yaw={:.3}",
        twist.wz,
        cur_yaw
    );
}

// In a 3.40 m wide corridor (`y = ±1.70`), cruising forward on the shoulder when a single
// oncoming pedestrian prediction appears must keep forward shoulder clearance instead of
// slamming brakes into reverse.
#[test]
fn wide_corridor_single_ped_keeps_forward() {
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 100,
        size_y: 80,
        size_z: 30,
        max_ray_range_m: 8.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let pos = [8.20, -0.48, 0.46];
    let yaw = -0.22_f64;
    let mut pts = Vec::<f32>::new();
    for ix in 40..=130 {
        let x = ix as f32 * 0.10;
        for iz in 2..=12 {
            let z = iz as f32 * 0.10;
            pts.extend_from_slice(&[x, 1.70, z, x, -1.70, z]);
        }
    }
    lm.update(pos, &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);

    let preds = vec![LtScanPrediction {
        start_x: 9.20,
        start_y: 0.0,
        end_x: 8.30,
        end_y: 0.0,
        radius: 0.30 + 0.40,
        min_z: -0.5,
        max_z: 1.8,
    }];
    let gcfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: 0.25,
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 1.0,
        max_departure_yaw_rate_rad_s: 0.8,
        heading_sweep_padding: 0.0,
        robot_yaw: yaw,
        robot_pos: pos,
        prediction_age_s: 0.10,
        prediction_horizon_s: 1.0,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, pos, meta.generation, 0);

    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[2.0, 0.0, 0.46], [18.0, 0.0, 0.46]];
    let twist = LtNavTwist {
        vx: 0.95,
        vy: 0.0,
        wz: -0.15,
    };
    ctrl.sync_last_cmd(twist);
    match ctrl.step(
        pos,
        yaw,
        twist,
        &ref_path,
        [18.0, 0.0, 0.46],
        None,
        false,
        13.5,
        &cfg,
        &view,
        &esdf,
    ) {
        Mppi3dStepOutcome::Command { twist: next, .. } => {
            assert!(
                next.vx > 0.20,
                "single actor in 3.4 m corridor should pass forward on shoulder, got vx={:.3} vy={:.3} wz={:.3}",
                next.vx,
                next.vy,
                next.wz
            );
        }
        other => panic!("expected Command, got {other:?}"),
    }
}

fn build_go2_stair_scene(
    obs_points: &[f32],
    center_pos: [f64; 3],
    robot_yaw: f64,
) -> (ScanGrid, Vec<u8>, Vec<u8>, LocalEsdf3d) {
    // Real Go2 robot.yaml vertical band: support_height=0.35, clearance=[-0.10, +0.24].
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 160,
        size_y: 160,
        size_z: 80,
        max_ray_range_m: 5.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.24,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    lm.update(center_pos, obs_points);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);

    let cfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: 0.19,
        cylinder_radius: 0.25,
        clearance_below: 0.10,
        clearance_above: 0.24,
        heading_align_threshold_rad: 0.9,
        max_departure_yaw_rate_rad_s: 1.2,
        heading_sweep_padding: 0.0,
        robot_yaw,
        robot_pos: center_pos,
        prediction_age_s: 0.0,
        prediction_horizon_s: 0.0,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());
    let mut esdf = LocalEsdf3d::default();
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    esdf.rebuild(&view, center_pos, meta.generation, 0);
    (grid, inf, meas, esdf)
}

// Approaching a 23.4 deg Go2 staircase from 1.73 m away must advance straight onto unobstructed
// treads without false swerving, while a real tread box triggers avoidance instead of a straight hit.
#[test]
fn stair_approach_no_false_bypass() {
    let stair_x0 = 2.15_f64;
    let tread = 0.30_f64;
    let riser = 0.13_f64;
    let floor_z = |x: f64| -> f64 {
        if x <= stair_x0 {
            0.0
        } else {
            let step = ((x - stair_x0) / tread).floor().clamp(0.0, 7.0);
            (step + 1.0) * riser
        }
    };
    let mut pts = Vec::new();
    let mut x = -0.30_f64;
    while x <= 4.60 {
        let fz = floor_z(x);
        let mut y = -1.60_f64;
        while y <= 1.60 {
            pts.extend_from_slice(&[x as f32, y as f32, fz as f32, fz as f32]);
            y += 0.06;
        }
        x += 0.05;
    }

    // Tread-center linear MLS reference path: flat up to x=2.00, then sloped up the stairs.
    let ref_z = |rx: f64| -> f64 {
        0.35 + ((rx - stair_x0 + 0.5 * tread) * (riser / tread)).clamp(0.0, 8.0 * riser)
    };
    let mut ref_path = Vec::new();
    for i in 0..=45 {
        let rx = i as f64 * 0.10;
        ref_path.push([rx, 0.0, ref_z(rx)]);
    }
    // At x=0.27 the ds=2.05 probe lands at x=2.32 (x_front=2.51, touching step 3 at x=2.75,
    // inflated to z=0.49): unpitched z_half=0 collides (0.489 < 0.49), pitched clears (0.564).
    let pos = [0.27, 0.0, 0.35];
    let goal = *ref_path.last().unwrap();

    let (grid, inf, meas, esdf) = build_go2_stair_scene(&pts, [2.0, 0.0, 0.85], 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut ctrl = Mppi3dController::new();
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_path, goal);
    // Confirm the bug precondition: probing s=2.32 with z_half=0 falsely hits step 3.
    let p_stair = ctrl.sample_ref_at_s(start_s + 2.05);
    assert_ne!(
        view.cylinder_occupancy_pitched(p_stair, 0.0, 1.0, 0.0, 0.0),
        0,
        "unpitched probe at s=2.32 should hit step 3 (proving z_half pitch is required)"
    );
    let cfg = Mppi3dConfig::default();
    let mut last_twist = LtNavTwist::default();
    for tick in 0..6 {
        match ctrl.step(
            pos,
            0.0,
            last_twist,
            &ref_path,
            goal,
            None,
            false,
            1.0 + tick as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.vy.abs() < 0.08, "must not swerve off centerline, got vy={:.3}", twist.vy);
                assert!(twist.wz.abs() < 0.15, "must stay aligned with stairs, got wz={:.3}", twist.wz);
                last_twist = twist;
            }
            other => panic!("expected Command approaching stairs on tick {tick}, got {other:?}"),
        }
    }
    assert!(last_twist.vx > 0.15, "must advance toward stairs, got vx={:.3}", last_twist.vx);

    // Negative safety: a real 0.55 m obstacle box on the stair tread must induce lateral detour
    // or safe stop via step() rather than driving straight into [2.25, 2.55] x [-0.25, 0.25].
    let mut blocked_pts = pts;
    let mut bx = 2.25_f64;
    while bx <= 2.55 {
        let fz = floor_z(bx);
        let mut by = -0.25_f64;
        while by <= 0.25 {
            for iz in 0..8 {
                let bz = (fz + 0.15 + iz as f64 * 0.06) as f32;
                blocked_pts.extend_from_slice(&[bx as f32, by as f32, bz, bz]);
            }
            by += 0.05;
        }
        bx += 0.05;
    }
    let (bgrid, binf, bmeas, besdf) = build_go2_stair_scene(&blocked_pts, [2.0, 0.0, 0.85], 0.0);
    let bview = bgrid.view(ScanBitmaps {
        inflated: &binf,
        measured: &bmeas,
    });
    let mut bctrl = Mppi3dController::new();
    let mut bpos = [1.45, 0.0, 0.35];
    let mut byaw = 0.0_f64;
    let mut bvel = LtNavTwist::default();
    let mut max_abs_y = 0.0_f64;
    let mut saw_block = false;
    for tick in 0..45 {
        match bctrl.step(
            bpos,
            byaw,
            bvel,
            &ref_path,
            goal,
            None,
            false,
            1.0 + tick as f64 * 0.05,
            &cfg,
            &bview,
            &besdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut bpos, &mut byaw, &mut bvel, twist, 0.05, 0.12, 0.35);
                bpos[2] = ref_z(bpos[0]);
                max_abs_y = max_abs_y.max(bpos[1].abs());
            }
            Mppi3dStepOutcome::Blocked(_) => {
                saw_block = true;
                break;
            }
            Mppi3dStepOutcome::Reached => break,
        }
        assert!(
            !(bpos[0] >= 2.20 && bpos[0] <= 2.60 && bpos[1].abs() < 0.20),
            "must not drive straight through tread obstacle box: bpos={bpos:?}"
        );
    }
    assert!(
        max_abs_y > 0.25 || saw_block || bpos[0] < 2.15,
        "obstacle box on stair tread must trigger detour or stop: bpos={bpos:?} max_y={max_abs_y:.2}"
    );
}

// Mid-stair flat-tread MLS vertices and descending bottom crests must derive start_z_half across
// the wheelbase (including ref_back_z) rather than a 15 cm forward-only slope, while flat walls
// still block as start_in_collision.
#[test]
fn stair_entry_wheelbase_pitch() {
    let stair_x0 = 0.60_f64;
    let tread = 0.30_f64;
    let riser = 0.13_f64;
    let n_steps = 8;
    let stair_x1 = stair_x0 + n_steps as f64 * tread;
    let top_z = n_steps as f64 * riser;
    let floor_z = |x: f64| -> f64 {
        if x <= stair_x0 {
            0.0
        } else if x >= stair_x1 {
            top_z
        } else {
            let step = ((x - stair_x0) / tread).floor().clamp(0.0, (n_steps - 1) as f64);
            (step + 1.0) * riser
        }
    };
    let mut pts = Vec::new();
    let mut x = -0.20_f64;
    while x <= stair_x1 + 1.20 {
        let fz = floor_z(x);
        let mut y = -1.00_f64;
        while y <= 1.00 {
            pts.extend_from_slice(&[x as f32, y as f32, fz as f32, fz as f32]);
            y += 0.06;
        }
        x += 0.05;
    }

    // Tread-center MLS path (0.10 m spacing) with a 0.20 m horizontal single-tread plateau on
    // [1.03, 1.23] (mimicking two adjacent 0.20 m MLS cells landing on step 2): at x=1.08
    // ref_local[0..1] = [1.08, 1.23] share z=0.623 while the front cylinder reaches step 4
    // (x=1.50, z=0.52, inflated to 0.62). Wheelbase pitch bridges [0.89, 1.27] cleanly.
    let slope = riser / tread;
    let ramp_x0 = stair_x0 - 0.5 * tread;
    let nominal_z = |rx: f64| -> f64 { 0.35 + ((rx - ramp_x0) * slope).clamp(0.0, top_z) };
    let plateau_z = nominal_z(1.08);
    let mut ref_path = Vec::new();
    let n_pts = ((stair_x1 + 1.00) / 0.10).round() as usize;
    for i in 0..=n_pts {
        let rx = i as f64 * 0.10 + 0.03;
        let rz = if (1.02..=1.24).contains(&rx) {
            plateau_z
        } else {
            nominal_z(rx)
        };
        ref_path.push([rx, 0.0, rz]);
    }
    let goal = *ref_path.last().unwrap();
    let cfg = Mppi3dConfig::default();
    let (grid, inf, meas, esdf) = build_go2_stair_scene(&pts, [1.6, 0.0, 0.85], 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });

    // Ascent on flat-tread MLS plateau: confirm unpitched start_z_half=0 collides on step 4,
    // while wheelbase pitch (and symmetric ref_local[0] slope) clears start_margin and advances.
    let mid_pos = [1.08, 0.0, plateau_z];
    let mut ctrl = Mppi3dController::new();
    let (start_s, _) = ctrl.extract_local_reference(mid_pos, &ref_path, goal);
    assert!(
        (ctrl.ref_local[1].pos[2] - ctrl.ref_local[0].pos[2]).abs() < 1e-6,
        "expected flat ref_local[0..1] Z on single-tread plateau"
    );
    assert_ne!(
        view.cylinder_occupancy_pitched(mid_pos, 0.0, 1.0, 0.0, 0.0),
        0,
        "unpitched start_z_half=0 should collide on step 4 (proving wheelbase pitch is required)"
    );
    let wb_slope = ctrl.wheelbase_slope_sin(start_s, start_s, 0.0, 0.19);
    assert!(wb_slope > 0.20, "wheelbase slope must bridge flat tread plateau, got {wb_slope:.3}");
    let mut mid_twist = LtNavTwist::default();
    for tick in 0..6 {
        match ctrl.step(
            mid_pos,
            0.0,
            mid_twist,
            &ref_path,
            goal,
            None,
            false,
            1.0 + tick as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => {
                assert!(!margin_escaping, "wheelbase pitch must keep mid-stair pose out of start_margin");
                mid_twist = twist;
            }
            other => panic!("mid-stair flat tread must not block on tick {tick}, got {other:?}"),
        }
    }
    assert!(mid_twist.vx > 0.15, "mid-stair pose must advance, got vx={:.3}", mid_twist.vx);

    // Descent onto flat bottom landing: ref_local[0..1] are flat ahead while ref_back_z climbs
    // behind the robot; wheelbase pitch must derive negative slope and advance cleanly.
    let mut desc_path = Vec::new();
    let mut dx = stair_x1 + 0.60;
    while dx >= -0.001 {
        desc_path.push([dx, 0.0, nominal_z(dx)]);
        dx -= 0.05;
    }
    let desc_goal = *desc_path.last().unwrap();
    let desc_x = ramp_x0 - 0.04;
    let desc_pos = [desc_x, 0.0, 0.5 * (floor_z(desc_x - 0.22) + floor_z(desc_x + 0.22)) + 0.35];
    let mut ctrl2 = Mppi3dController::new();
    let (desc_s, _) = ctrl2.extract_local_reference(desc_pos, &desc_path, desc_goal);
    assert!(
        (ctrl2.ref_local[1].pos[2] - ctrl2.ref_local[0].pos[2]).abs() < 1e-6,
        "expected flat ref_local[0..1] Z past bottom landing crest"
    );
    let desc_slope = ctrl2.wheelbase_slope_sin(desc_s, desc_s, 0.0, 0.19);
    assert!(desc_slope < -0.15, "descending crest must use ref_back_z slope, got {desc_slope:.3}");
    let mut desc_twist = LtNavTwist::default();
    for tick in 0..6 {
        match ctrl2.step(
            desc_pos,
            PI,
            desc_twist,
            &desc_path,
            desc_goal,
            None,
            false,
            1.0 + tick as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => {
                assert!(!margin_escaping, "descending crest must stay out of start_margin");
                desc_twist = twist;
            }
            other => panic!("descending crest must not block on tick {tick}, got {other:?}"),
        }
    }
    assert!(desc_twist.vx > 0.15, "descending crest must advance onto landing, got vx={:.3}", desc_twist.vx);

    // Negative safety: a solid wall overlapping the robot on flat floor still triggers start_in_collision.
    let mut wall_pts = Vec::new();
    let mut wy = -1.0_f64;
    while wy <= 1.0 {
        for iz in 0..12 {
            wall_pts.extend_from_slice(&[0.25_f32, wy as f32, (0.05 + iz as f64 * 0.06) as f32, 0.0]);
        }
        wy += 0.05;
    }
    let flat_path: Vec<[f64; 3]> = (0..=20).map(|i| [i as f64 * 0.10, 0.0, 0.35]).collect();
    let (wgrid, winf, wmeas, wesdf) = build_go2_stair_scene(&wall_pts, [0.5, 0.0, 0.35], 0.0);
    let wview = wgrid.view(ScanBitmaps {
        inflated: &winf,
        measured: &wmeas,
    });
    let mut ctrl3 = Mppi3dController::new();
    assert!(
        matches!(
            ctrl3.step([0.0, 0.0, 0.35], 0.0, LtNavTwist::default(), &flat_path, [2.0, 0.0, 0.35], None, false, 1.0, &cfg, &wview, &wesdf),
            Mppi3dStepOutcome::Blocked("start_in_collision")
        ),
        "flat-floor wall overlapping front cylinder must still block as start_in_collision"
    );
}

// Stationary robot waiting in open space while an orthogonal pedestrian crosses safely outside
// `hard_r` (e.g. `hard_r + 0.10 m` ahead of nose) must not trigger unnecessary reverse pulses.
#[test]
fn crossing_clear_wait_no_reverse() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -3.0, 3.0, 5.0, 3.0);
    push_wall(&mut pts, -3.0, -3.0, 5.0, -3.0);
    // Robot at (0, 0) facing +X; front cylinder at x = +0.26. Pedestrian crosses at x = +1.05
    // (0.79 m ahead of front cylinder > hard_r = 0.68 m) walking in +Y at 1.0 m/s.
    let ped = LtScanPrediction {
        start_x: 1.05,
        start_y: -0.60,
        end_x: 1.05,
        end_y: 0.40,
        radius: 0.68,
        min_z: 0.0,
        max_z: 1.6,
    };
    let pos = [0.0, 0.0, 0.44];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, vec![ped], 1.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, 0.44], [3.5, 0.0, 0.44]];
    for tick in 0..5 {
        match ctrl.step(
            pos,
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [3.5, 0.0, 0.44],
            None,
            false,
            1.0 + tick as f64 * 0.05,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(
                    twist.vx >= -0.02,
                    "crossing pedestrian clearing outside hard_r must not trigger reverse at tick {tick}: vx={:.3}",
                    twist.vx
                );
            }
            other => panic!("unexpected outcome at tick {tick}: {other:?}"),
        }
    }
}

// Backing out of a 1.60 m U-trap must continue past the mouth until ESDF turn margin clears,
// then rotate cleanly without stalling into Blocked at the jamb.
#[test]
fn utrap_mouth_backs_clear_before_turn() {
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 100,
        size_y: 100,
        size_z: 30,
        max_ray_range_m: 8.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let mut pts = Vec::<f32>::new();
    for ix in 60..=95 {
        let x = ix as f32 * 0.10;
        for iz in 2..=12 {
            let z = iz as f32 * 0.10;
            pts.extend_from_slice(&[x, 0.80, z, x, -0.80, z]);
        }
    }
    for iy in -8..=8 {
        let y = iy as f32 * 0.10;
        for iz in 2..=12 {
            pts.extend_from_slice(&[9.5, y, iz as f32 * 0.10]);
        }
    }
    let mut pos = [6.07, -0.12, 0.45];
    let mut yaw = 0.08_f64;
    lm.update(pos, &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);

    let gcfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: 0.25,
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.9,
        max_departure_yaw_rate_rad_s: 0.8,
        heading_sweep_padding: 0.0,
        robot_yaw: yaw,
        robot_pos: pos,
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let mut grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
    let init_view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&init_view, pos, meta.generation, 0);

    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut ctrl = Mppi3dController::new();
    ctrl.aligning_heading = true;
    ctrl.last_static_backing_out = true;
    let mut vel = LtNavTwist {
        vx: -0.45,
        vy: 0.0,
        wz: 0.0,
    };
    ctrl.sync_last_cmd(vel);

    let ref_path = [
        [6.10, -0.10, 0.45],
        [5.40, -0.35, 0.45],
        [5.20, -2.00, 0.45],
    ];
    let goal = [5.20, -2.00, 0.45];
    let dt = 0.05;
    let mut min_x = pos[0];
    let mut reached = false;
    for tick in 1..=220 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                vel = twist;
                pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                yaw = normalize_angle(yaw + vel.wz * dt);
                min_x = min_x.min(pos[0]);
            }
            Mppi3dStepOutcome::Blocked(r) => {
                panic!("U-trap mouth back-out must not stall into Blocked({r}) at t={t:.2} pos={pos:?} yaw={yaw:.2}");
            }
        }
    }
    assert!(min_x < 5.95, "must back clear of x=6.00 mouth before turning: min_x={min_x:.3}");
    assert!(reached, "must complete clean turnaround and reach exit: pos={pos:?} yaw={yaw:.2}");
}

// Stationary wait for an orthogonal pedestrian sweeping left-to-right in open space must hold
// steady heading without alternating +/-w_max yaw wagging.
#[test]
fn crossing_wait_holds_steady_yaw() {
    let pts = Vec::new();
    let pos = [0.0, 0.0, 0.44];
    let mut yaw = 1.05_f64;
    let ref_path = [[0.0, 0.0, 0.44], [1.5, 3.2, 0.44]];
    let goal = [1.5, 3.2, 0.44];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut prev_wz_sign: i8 = 0;
    let mut wz_flips = 0usize;
    let dt = 0.10;

    for tick in 0..18 {
        let t = 1.0 + tick as f64 * dt;
        let px = -1.2 + 0.12 * tick as f64;
        let ped = LtScanPrediction {
            start_x: px,
            start_y: 1.25,
            end_x: px + 1.0,
            end_y: 1.25,
            radius: 0.70,
            min_z: 0.0,
            max_z: 1.7,
        };
        let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, vec![ped], 1.0);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.wz.abs() > 0.25 {
                    let s = if twist.wz > 0.0 { 1 } else { -1 };
                    if prev_wz_sign != 0 && s != prev_wz_sign {
                        wz_flips += 1;
                    }
                    prev_wz_sign = s;
                }
                vel = twist;
                yaw = normalize_angle(yaw + twist.wz * dt);
            }
            other => panic!("unexpected outcome at tick {tick}: {other:?}"),
        }
    }
    assert!(
        wz_flips <= 1,
        "crossing wait must not wag yaw back and forth: wz_flips={wz_flips}"
    );
}

// In a 2.40 m corridor, a centered pedestrian 2.40 m ahead holds vx >= 0.0 while pulling onto the shoulder instead of reversing immediately.
#[test]
fn corridor_far_ped_keeps_forward() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 2.0, 1.20, 14.0, 1.20);
    push_wall(&mut pts, 2.0, -1.20, 14.0, -1.20);
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 240,
        size_y: 80,
        size_z: 36,
        max_ray_range_m: 8.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let pos = [8.16, 0.0, 0.45];
    lm.update([8.0, 0.0, 0.45], &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);
    let preds = vec![LtScanPrediction {
        start_x: 10.56,
        start_y: 0.0,
        end_x: 9.66,
        end_y: 0.0,
        radius: 0.30 + 0.40,
        min_z: -0.5,
        max_z: 1.8,
    }];
    let gcfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: 0.25,
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 1.0,
        max_departure_yaw_rate_rad_s: 0.8,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: pos,
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, [8.0, 0.0, 0.45], meta.generation, 0);
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    cfg.max_yaw_rate_rad_s = 0.8;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[2.0, 0.0, 0.45], [13.5, 0.0, 0.45]];
    let mut vel = LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.0 };
    ctrl.sync_last_cmd(vel);
    let mut moved = false;
    for tick in 0..5 {
        match ctrl.step(pos, 0.0, vel, &ref_path, [13.5, 0.0, 0.45], None, false, 1.0 + tick as f64 * 0.05, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(
                    twist.vx >= -1e-6,
                    "2.4 m corridor ped 2.4 m ahead must not reverse-yield at tick {tick}, got vx={:.3}",
                    twist.vx
                );
                moved |= twist.vx > 0.05 || twist.vy.abs() > 0.05 || twist.wz.abs() > 0.10;
                vel = twist;
            }
            other => panic!("unexpected outcome at tick {tick}: {other:?}"),
        }
    }
    assert!(moved, "expected forward or lateral shoulder motion over 5 ticks");
}

// A pedestrian on another floor (min_z > robot z) must not trigger corridor reverse-yield.
#[test]
fn other_floor_ped_ignored() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.5, 1.02, 5.5, 1.02);
    push_wall(&mut pts, -1.5, -1.02, 5.5, -1.02);
    let pos = [1.5, 0.0, 0.45];
    let pred = LtScanPrediction {
        start_x: 2.65,
        start_y: 0.0,
        end_x: 1.75,
        end_y: 0.0,
        radius: 0.69,
        min_z: 2.5,
        max_z: 4.2,
    };
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, vec![pred], 1.0);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.0;
    cfg.max_lateral_mps = 0.35;
    let mut ctrl = Mppi3dController::new();
    let init_vel = LtNavTwist { vx: 0.5, vy: 0.0, wz: 0.0 };
    ctrl.sync_last_cmd(init_vel);
    let ref_path = [[-1.0, 0.0, 0.45], [5.0, 0.0, 0.45]];
    match ctrl.step(pos, 0.0, init_vel, &ref_path, [5.0, 0.0, 0.45], None, false, 1.0, &cfg, &view, &esdf) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(twist.vx > 0.15, "upper-floor ped must not trigger reverse-yield, got vx={:.3}", twist.vx);
        }
        other => panic!("unexpected outcome: {other:?}"),
    }
}

// Codex P1-1: moving obstacle (min_z=0.46 m) intersecting pitched front cylinder (~0.525 m)
// on a sloped reference when body center is 0.45 m must NOT be skipped by MPPI.
#[test]
fn pitched_front_dyn_obstacle() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.5, 0.65, 3.5, 0.65);
    push_wall(&mut pts, -1.5, -0.65, 3.5, -0.65);
    let pos = [0.0, 0.0, 0.45];
    let pred = LtScanPrediction {
        start_x: 0.75,
        start_y: 0.0,
        end_x: 0.15,
        end_y: 0.0,
        radius: 0.45,
        min_z: 0.46,
        max_z: 1.60,
    };
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, vec![pred], 1.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    // Steep stair reference passing through (0, 0, 0.45): slope_sin ~ 0.45 => front cyl z ~ 0.527 > 0.46.
    let ref_path = [
        [-1.0, 0.0, 0.0],
        [0.0, 0.0, 0.45],
        [1.0, 0.0, 0.90],
        [2.0, 0.0, 1.35],
    ];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.8;
    cfg.max_lateral_mps = 0.25;
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist { vx: 0.40, vy: 0.0, wz: 0.0 };
    ctrl.sync_last_cmd(vel);
    let mut reacted = false;
    for tick in 0..4 {
        let t = 1.0 + tick as f64 * 0.05;
        match ctrl.step(pos, 0.0, vel, &ref_path, [2.0, 0.0, 1.35], None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Blocked(_) => {
                reacted = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                if twist.vx < 0.20 || twist.vy.abs() > 0.05 || twist.wz.abs() > 0.10 {
                    reacted = true;
                    break;
                }
                vel = twist;
            }
            other => panic!("unexpected outcome at tick {tick}: {other:?}"),
        }
    }
    assert!(
        reacted,
        "MPPI must brake/evade moving obstacle hitting pitched front cylinder (min_z=0.46), final vel={vel:?}"
    );

    // Control check: an obstacle strictly above the entire stair flight (min_z=1.80) keeps cruising.
    let high_pred = LtScanPrediction {
        min_z: 1.80,
        max_z: 2.60,
        ..pred
    };
    let (hi_grid, hi_inf, hi_meas, hi_esdf) = build_scene(&pts, pos, 0.0, vec![high_pred], 1.0);
    let hi_view = hi_grid.view(ScanBitmaps {
        inflated: &hi_inf,
        measured: &hi_meas,
    });
    let mut hi_ctrl = Mppi3dController::new();
    let init_v = LtNavTwist { vx: 0.40, vy: 0.0, wz: 0.0 };
    hi_ctrl.sync_last_cmd(init_v);
    match hi_ctrl.step(pos, 0.0, init_v, &ref_path, [2.0, 0.0, 1.35], None, false, 1.0, &cfg, &hi_view, &hi_esdf) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(
                twist.vx >= 0.38,
                "obstacle strictly above stair flight (min_z=1.80) should not brake, got {twist:?}"
            );
        }
        other => panic!("unexpected high-pred outcome: {other:?}"),
    }
}

// Codex P2-2: 4 cm exit hysteresis (`cyl_rad + 0.10` vs `cyl_rad + 0.06`) stays in static
// back-out when `last_static_backing_out` was true, yet allows in-place turn when false.
#[test]
fn static_backout_exit_hysteresis() {
    let mut pts = Vec::new();
    // Side walls at y = +-0.73 with front wall at x = 0.72:
    // with cyl_rad = 0.40 and cyl_off = 0.25, 90-deg swing cylinder clearance to walls is ~0.48 m,
    // strictly inside (cyl_rad + 0.06 = 0.46, cyl_rad + 0.10 = 0.50).
    push_wall(&mut pts, -2.5, 0.73, 0.72, 0.73);
    push_wall(&mut pts, -2.5, -0.73, 0.72, -0.73);
    push_wall(&mut pts, 0.72, -0.73, 0.72, 0.73);
    let lm_cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 160,
        size_y: 80,
        size_z: 36,
        max_ray_range_m: 6.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
    let pos = [0.0, 0.0, 0.45];
    lm.update(pos, &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);
    let gcfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: meta.resolution_m,
        cylinder_offset: 0.25,
        cylinder_radius: 0.40,
        clearance_below: 0.25,
        clearance_above: 0.35,
        heading_align_threshold_rad: 0.9,
        max_departure_yaw_rate_rad_s: 0.8,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: pos,
        prediction_age_s: 0.0,
        prediction_horizon_s: 0.0,
        size_x: meta.size_x as i32,
        size_y: meta.size_y as i32,
        size_z: meta.size_z as i32,
        resolution: meta.resolution_m,
        aabb_min: meta.min_xyz,
        aabb_max: meta.max_xyz,
        grid_from_planning_translation: [0.0; 3],
        grid_from_planning_yaw: 0.0,
        grid_from_planning_cos: 1.0,
        grid_from_planning_sin: 0.0,
        inflated_bits: std::ptr::null(),
        inflated_bytes: 0,
        measured_bits: std::ptr::null(),
        measured_bytes: 0,
        body_headings: std::ptr::null(),
        body_headings_count: 0,
        no_go_boxes: std::ptr::null(),
        no_go_count: 0,
        predictions: std::ptr::null(),
        prediction_count: 0,
    };
    let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, pos, meta.generation, 0);
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.8;
    cfg.max_lateral_mps = 0.30;
    cfg.max_yaw_rate_rad_s = 0.8;
    let ref_path = [[0.0, 0.0, 0.45], [-2.0, 0.0, 0.45]];

    // Fresh entry (not backing out): 0.51 m > cyl_rad + 0.06 (0.46 m) -> turns in place, no back-out.
    let mut ctrl_fresh = Mppi3dController::new();
    ctrl_fresh.aligning_heading = true;
    ctrl_fresh.last_static_backing_out = false;
    match ctrl_fresh.step(
        pos,
        0.0,
        LtNavTwist::default(),
        &ref_path,
        [-2.0, 0.0, 0.45],
        None,
        false,
        1.0,
        &cfg,
        &view,
        &esdf,
    ) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(
                !ctrl_fresh.is_static_backing_out() && twist.vx >= -1e-6,
                "fresh entry above cyl_rad+0.06 should turn in place, got vx={:.3} backout={}",
                twist.vx,
                ctrl_fresh.is_static_backing_out()
            );
        }
        other => panic!("unexpected fresh outcome: {other:?}"),
    }

    // Active back-out: 0.51 m < cyl_rad + 0.14 (0.54 m) -> preserves 8 cm exit hysteresis and keeps backing out.
    let mut ctrl_back = Mppi3dController::new();
    ctrl_back.aligning_heading = true;
    ctrl_back.last_static_backing_out = true;
    let init_rev = LtNavTwist { vx: -0.35, vy: 0.0, wz: 0.0 };
    ctrl_back.sync_last_cmd(init_rev);
    match ctrl_back.step(
        pos,
        0.0,
        init_rev,
        &ref_path,
        [-2.0, 0.0, 0.45],
        None,
        false,
        1.0,
        &cfg,
        &view,
        &esdf,
    ) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(
                ctrl_back.is_static_backing_out() && twist.vx < -0.05,
                "active back-out below cyl_rad+0.14 must keep backing out, got vx={:.3} backout={}",
                twist.vx,
                ctrl_back.is_static_backing_out()
            );
        }
        other => panic!("unexpected back-out outcome: {other:?}"),
    }
}

// Low-speed lateral cap stays above quadruped vy_deadband and flat landing keeps rotation seeds.
#[test]
fn mppi_lateral_and_landing_turn() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, 2.0, 5.0, 2.0);
    push_wall(&mut pts, -1.0, -2.0, 5.0, -2.0);
    let pos = [0.0, 0.0, 0.45];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 1.0);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });

    // 1. Low v_max=0.35 with max_lateral_mps=0.24 keeps pursuit vy zero below 0.19 and
    //    active lateral motion above 0.19.
    let mut ctrl = Mppi3dController::new();
    let ref_lat = [[0.0, 0.25, 0.45], [2.0, 0.25, 0.45]];
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_lat, [2.0, 0.25, 0.45]);
    let seq_small = ctrl.build_pursuit_seed(pos, 1.0, 0.0, start_s, 2.0, 0.35, 0.24, 1.0, false);
    assert_eq!(seq_small[0][1], 0.0, "sub-deadband pursuit vy must be zeroed");

    // 2. Flat landing 0.40 m before a 26 deg stair facing opposite yaw turns in place rather
    //    than triggering axial stair retreat.
    let ref_stair = [
        [0.0, 0.0, 0.45],
        [0.40, 0.0, 0.45],
        [1.40, 0.0, 0.95],
        [2.40, 0.0, 1.45],
    ];
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.6;
    cfg.max_lateral_mps = 0.24;
    let mut ctrl_land = Mppi3dController::new();
    let mut last_twist = LtNavTwist::default();
    for k in 0..12 {
        match ctrl_land.step(
            pos,
            std::f64::consts::PI,
            last_twist,
            &ref_stair,
            [2.40, 0.0, 1.45],
            None,
            false,
            1.0 + 0.02 * (k as f64),
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.vx >= -1e-6, "flat landing must not trigger stair retreat: {twist:?}");
                last_twist = twist;
            }
            other => panic!("expected landing turn command, got {other:?}"),
        }
    }
    assert!(
        last_twist.wz.abs() >= 0.35 && last_twist.vx.abs() < 0.10,
        "flat landing before stairs must ramp in-place rotation, got {last_twist:?}"
    );
}

// Non-aligning back-out holds until wall clearance opens, and near-goal stall resumes cleanly.
#[test]
fn mppi_backout_hold_and_resume() {
    let mut pts = Vec::new();
    // Wall at x=0.84 -> from pos.x=0.25 with cyl_off=0.17, front clearance is 0.42 in (cyl_rad, cyl_rad+0.14).
    push_wall(&mut pts, 0.84, -1.5, 0.84, 1.5);
    let pos = [0.25, 0.0, 0.45];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 1.0);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 0.6;
    cfg.acceptance_radius_m = 0.25;

    // 1. Non-aligning active back-out close to front wall (start_esdf < cyl_rad + 0.14) holds.
    let mut ctrl = Mppi3dController::new();
    ctrl.aligning_heading = false;
    ctrl.last_static_backing_out = true;
    let init_rev = LtNavTwist { vx: -0.30, vy: 0.0, wz: 0.0 };
    ctrl.sync_last_cmd(init_rev);
    let ref_wall = [[0.25, 0.0, 0.45], [2.5, 0.0, 0.45]];
    match ctrl.step(pos, 0.0, init_rev, &ref_wall, [2.5, 0.0, 0.45], None, false, 1.0, &cfg, &view, &esdf) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(
                ctrl.is_static_backing_out() && twist.vx < -0.05,
                "non-aligning tight back-out must hold, got vx={:.3} backout={}",
                twist.vx,
                ctrl.is_static_backing_out()
            );
        }
        other => panic!("expected back-out hold command, got {other:?}"),
    }

    // 2. Near-goal stalled controller (0.28 m away, acc_rad=0.25) resumes once clear_hold elapses.
    let open_pts = Vec::new();
    let (g_open, inf_o, meas_o, esdf_o) = build_scene(&open_pts, [0.0, 0.0, 0.45], 0.0, Vec::new(), 1.0);
    let v_open = g_open.view(ScanBitmaps { inflated: &inf_o, measured: &meas_o });
    let mut ctrl_near = Mppi3dController::new();
    let ref_short = [[0.0, 0.0, 0.45], [0.28, 0.0, 0.45]];
    // Force stall at t=0..5.0, then verify clear_opening lets it resume after clear_hold_s.
    let _ = ctrl_near.progress_checker.update([0.0, 0.0, 0.45], 0.0, 0.0, 0.0, 0.0, false, false);
    assert!(ctrl_near.progress_checker.update([0.0, 0.0, 0.45], 0.0, 0.0, 0.0, 5.0, false, false).is_stalled());
    let mut resumed = false;
    for k in 1..=25 {
        let t = 5.0 + 0.05 * (k as f64);
        if matches!(
            ctrl_near.step(
                [0.0, 0.0, 0.45],
                0.0,
                LtNavTwist::default(),
                &ref_short,
                [0.28, 0.0, 0.45],
                None,
                false,
                t,
                &cfg,
                &v_open,
                &esdf_o,
            ),
            Mppi3dStepOutcome::Command { .. } | Mppi3dStepOutcome::Reached
        ) {
            resumed = true;
            break;
        }
    }
    assert!(resumed, "near-goal stalled MPPI must resume via clear_opening");
}

// 4-wide SoA SIMD flat-floor batch rollout must match scalar rollout bit-equivalently
// (feasibility, cost, arc progress, clearance, lateral bias) on both straight and curved paths.
#[test]
fn batch4_matches_scalar_rollout_exact() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.72, 4.5, 0.72);
    push_wall(&mut pts, -0.5, -0.72, 4.5, -0.72);
    push_wall(&mut pts, 1.55, -0.15, 1.75, 0.15);
    let pos = [0.2, 0.0, 0.45];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let fp = esdf.flat_plane(pos).expect("flat ESDF plane");
    let focc = view.flat_occ_plane(pos).expect("flat occ plane");
    let seqs: [[[f64; 3]; HORIZON_STEPS]; 4] = [
        [[0.70, 0.0, 0.0]; HORIZON_STEPS],   // straight into pillar (infeasible)
        [[0.65, 0.15, 0.35]; HORIZON_STEPS], // left dodge
        [[0.65, -0.15, -0.35]; HORIZON_STEPS], // right dodge
        [[0.40, 0.0, 0.85]; HORIZON_STEPS],  // sharp turn toward wall
    ];
    let paths: [&[[f64; 3]]; 2] = [
        &[[0.0, 0.0, 0.45], [4.0, 0.0, 0.45]],
        &[[0.0, 0.0, 0.45], [1.4, 0.0, 0.45], [2.4, 0.35, 0.45], [4.0, 0.35, 0.45]],
    ];
    for path in paths {
        let mut ctrl = Mppi3dController::new();
        let (start_s, _) = ctrl.extract_local_reference(pos, path, *path.last().unwrap());
        let start_esdf = esdf.twin_cylinder_distance_m(pos, 0.0, 0.17) as f64;
        let ctx = RolloutCtx {
            init_exec_u: [0.4, 0.0, 0.0],
            inflight_u: [0.4, 0.0, 0.0],
            cvar_w: 1.2,
            flat_plane: Some(fp),
            flat_occ_plane: Some(focc),
            ..make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, *path.last().unwrap(), start_esdf)
        };
        let batch = ctrl.eval_batch4_flat::<false>([&seqs[0], &seqs[1], &seqs[2], &seqs[3]], &ctx, 25.0);
        for l in 0..4 {
            let scalar = ctrl.evaluate_rollout_impl::<true, false, false, false>(
                &seqs[l], &ctx, 25.0,
            );
            assert_eq!(batch[l].feasible, scalar.feasible, "lane {l} feasibility mismatch");
            if scalar.feasible {
                assert!((batch[l].cost - scalar.cost).abs() < 1e-10, "lane {l} cost diff");
                assert!((batch[l].end_s - scalar.end_s).abs() < 1e-10, "lane {l} end_s diff");
                assert!(
                    (batch[l].min_clearance_m - scalar.min_clearance_m).abs() < 1e-10,
                    "lane {l} min_clr diff"
                );
                assert!(
                    (batch[l].lateral_bias - scalar.lateral_bias).abs() < 1e-10,
                    "lane {l} lat_bias diff"
                );
            }
        }
    }
}

#[test]
fn pursuit_seed_pre_shapes_speed_for_sharp_corner() {
    let mut ctrl = Mppi3dController::new();
    let straight = [[0.0, 0.0, 0.45], [5.0, 0.0, 0.45]];
    let (s0, _) = ctrl.extract_local_reference([0.5, 0.0, 0.45], &straight, [5.0, 0.0, 0.45]);
    let seq_straight = ctrl.build_pursuit_seed([0.5, 0.0, 0.45], 1.0, 0.0, s0, 4.5, 0.85, 0.28, 1.15, true);
    assert!(
        seq_straight[0][0] >= 0.80,
        "straight pursuit should stay near full cruise, got {:.3}",
        seq_straight[0][0]
    );

    let corner = [
        [0.0, 0.0, 0.45],
        [0.7, 0.0, 0.45],
        [1.1, 0.15, 0.45],
        [1.25, 0.55, 0.45],
        [1.25, 3.0, 0.45],
    ];
    let (s1, _) = ctrl.extract_local_reference([0.5, 0.0, 0.45], &corner, [1.25, 3.0, 0.45]);
    let seq_corner = ctrl.build_pursuit_seed([0.5, 0.0, 0.45], 1.0, 0.0, s1, 3.0, 0.85, 0.28, 1.15, true);
    assert!(
        seq_corner[0][0] < 0.72,
        "sharp 90-deg corner ahead must pre-shape pursuit speed below 0.72 m/s, got {:.3}",
        seq_corner[0][0]
    );
}

// 4-wide SoA dynamic batch rollout (with DRA-MPPI lateral fan + inflight delay) must match
// scalar `evaluate_rollout_impl::<true, true, false, false>` to `< 1e-10`.
#[test]
fn batch4_dynamic_matches_scalar_rollout_exact() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 1.15, 4.5, 1.15);
    push_wall(&mut pts, -0.5, -1.15, 4.5, -1.15);
    let pos = [0.2, 0.0, 0.45];
    let preds = vec![
        LtScanPrediction {
            start_x: 1.9,
            start_y: 0.05,
            end_x: 0.9,
            end_y: 0.05,
            radius: 0.26 + 0.31,
            min_z: -0.2,
            max_z: 1.6,
        },
        LtScanPrediction {
            start_x: 1.5,
            start_y: -0.75,
            end_x: 1.5,
            end_y: 0.35,
            radius: 0.24 + 0.31,
            min_z: -0.2,
            max_z: 1.6,
        },
    ];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, preds, 1.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let fp = esdf.flat_plane(pos).expect("flat ESDF plane");
    let focc = view.flat_occ_plane(pos).expect("flat occ plane");
    let path = [[0.0, 0.0, 0.45], [4.0, 0.0, 0.45]];
    let mut ctrl = Mppi3dController::new();
    let (start_s, _) = ctrl.extract_local_reference(pos, &path, path[1]);
    ctrl.prepare_pred_cache(&view, pos, 1.0, 0.0, 0.17, 0.14, 0.0);
    let start_esdf = esdf.twin_cylinder_distance_m(pos, 0.0, 0.17) as f64;
    let ctx = RolloutCtx {
        init_exec_u: [0.55, 0.0, 0.0],
        inflight_u: [0.65, 0.0, 0.0],
        delay_frac: 0.40,
        eff_esdf_margin: 0.20,
        inv_margin: 5.0,
        crit_margin: 0.05,
        inv_crit: 20.0,
        cvar_w: 0.35,
        cross_w: 1.4,
        v_bound_dt: 0.12,
        flat_plane: Some(fp),
        flat_occ_plane: Some(focc),
        ..make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, path[1], start_esdf)
    };
    let seqs: [[[f64; 3]; HORIZON_STEPS]; 4] = [
        [[0.70, 0.0, 0.0]; HORIZON_STEPS],     // straight into oncoming actor (infeasible)
        [[0.55, 0.22, 0.50]; HORIZON_STEPS],   // left evasive arc
        [[0.55, -0.22, -0.50]; HORIZON_STEPS], // right evasive arc
        [[0.25, 0.10, 0.30]; HORIZON_STEPS],   // slow brake + delay feedforward
    ];
    let batch = ctrl.eval_batch4_flat::<true>([&seqs[0], &seqs[1], &seqs[2], &seqs[3]], &ctx, 40.0);
    for l in 0..4 {
        let scalar = ctrl.evaluate_rollout_impl::<true, true, false, false>(
            &seqs[l], &ctx, 40.0,
        );
        assert_eq!(batch[l].feasible, scalar.feasible, "dyn lane {l} feasibility mismatch");
        if scalar.feasible {
            assert!((batch[l].cost - scalar.cost).abs() < 1e-10, "dyn lane {l} cost diff");
            assert!((batch[l].end_s - scalar.end_s).abs() < 1e-10, "dyn lane {l} end_s diff");
            assert!((batch[l].min_clearance_m - scalar.min_clearance_m).abs() < 1e-10);
            assert!((batch[l].lateral_bias - scalar.lateral_bias).abs() < 1e-10);
        }
    }
}

// 4-wide SoA 3D pitched stair rollout must match scalar `<false, false, false, false>` to `< 1e-10`.
#[test]
fn batch4_stair_matches_scalar_rollout_exact() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.85, 4.5, 0.85);
    push_wall(&mut pts, -0.5, -0.85, 4.5, -0.85);
    let pos = [0.2, 0.0, 0.45];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let stair_path = [
        [0.0, 0.0, 0.45],
        [1.0, 0.0, 0.80],
        [2.0, 0.0, 1.15],
        [3.0, 0.0, 1.50],
    ];
    let mut ctrl = Mppi3dController::new();
    let (start_s, _) = ctrl.extract_local_reference(pos, &stair_path, stair_path[3]);
    let start_esdf = esdf.twin_cylinder_distance_m(pos, 0.0, 0.17) as f64;
    let stair_target_s = (start_s + 1.2).min(ctrl.ref_total_s);
    let ctx = RolloutCtx {
        init_exec_u: [0.35, 0.0, 0.0],
        inflight_u: [0.35, 0.0, 0.0],
        z_ref_offset: 0.02,
        target_s: stair_target_s,
        target_pt: ctrl.sample_ref_at_s(stair_target_s),
        v_max: 0.50,
        on_slope: true,
        cvar_w: 0.35,
        wasserstein_eps: 0.40,
        cross_w: 5.0,
        v_bound_dt: 0.08,
        ..make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, stair_path[3], start_esdf)
    };
    let seqs: [[[f64; 3]; HORIZON_STEPS]; 4] = [
        [[0.45, 0.0, 0.0]; HORIZON_STEPS],
        [[0.40, 0.05, 0.12]; HORIZON_STEPS],
        [[0.40, -0.05, -0.12]; HORIZON_STEPS],
        [[0.35, 0.0, 0.80]; HORIZON_STEPS], // steep yaw on stair (smooth broadside penalty)
    ];
    let batch = ctrl.eval_batch4_3d([&seqs[0], &seqs[1], &seqs[2], &seqs[3]], &ctx, 30.0);
    for l in 0..4 {
        let scalar = ctrl.evaluate_rollout_impl::<false, false, false, false>(
            &seqs[l], &ctx, 30.0,
        );
        assert_eq!(batch[l].feasible, scalar.feasible, "stair lane {l} feasibility mismatch");
        if scalar.feasible {
            assert!((batch[l].cost - scalar.cost).abs() < 1e-10, "stair lane {l} cost diff");
            assert!((batch[l].end_s - scalar.end_s).abs() < 1e-10, "stair lane {l} end_s diff");
            assert!((batch[l].min_clearance_m - scalar.min_clearance_m).abs() < 1e-10);
        }
    }
}

// Stale detour_side from a previously passed obstacle must clear immediately when the nearest
// closing oncoming actor occupies that same side, while staying latched when the actor is opposite.
#[test]
fn stale_detour_side_clears_on_opposing_oncoming_actor() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.92, 8.0, 0.92);
    push_wall(&mut pts, -0.5, -0.92, 8.0, -0.92);
    let pos = [1.0, -0.25, 0.45];
    let path = [[0.0, 0.0, 0.45], [7.5, 0.0, 0.45]];
    let cfg = Mppi3dConfig::default();

    // Case 1: oncoming actor occupies the latched -Y side -> stale -1 hold must clear immediately.
    let same_side_pred = LtScanPrediction {
        start_x: 3.1,
        start_y: -0.42,
        end_x: 2.1,
        end_y: -0.42,
        radius: 0.50,
        min_z: 0.0,
        max_z: 1.8,
    };
    let (grid1, inf1, meas1, esdf1) = build_scene(&pts, pos, 0.0, vec![same_side_pred], 1.2);
    let view1 = grid1.view(ScanBitmaps { inflated: &inf1, measured: &meas1 });
    let mut ctrl1 = Mppi3dController::new();
    ctrl1.detour_side = -1;
    ctrl1.detour_hold_until_s = 10.0;
    let out1 = ctrl1.step(
        pos, 0.0, LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.0 },
        &path, path[1], None, false, 5.0, &cfg, &view1, &esdf1,
    );
    assert!(matches!(out1, Mppi3dStepOutcome::Command { .. }));
    assert_ne!(ctrl1.detour_side(), -1, "stale -1 detour side must clear when oncoming actor is on -Y");

    // Case 2: oncoming actor is on +Y (opposite of latched -1) -> hold must remain -1.
    let opp_side_pred = LtScanPrediction {
        start_x: 3.1,
        start_y: 0.42,
        end_x: 2.1,
        end_y: 0.42,
        radius: 0.50,
        min_z: 0.0,
        max_z: 1.8,
    };
    let (grid2, inf2, meas2, esdf2) = build_scene(&pts, pos, 0.0, vec![opp_side_pred], 1.2);
    let view2 = grid2.view(ScanBitmaps { inflated: &inf2, measured: &meas2 });
    let mut ctrl2 = Mppi3dController::new();
    ctrl2.detour_side = -1;
    ctrl2.detour_hold_until_s = 10.0;
    let out2 = ctrl2.step(
        pos, 0.0, LtNavTwist { vx: 0.4, vy: 0.0, wz: 0.0 },
        &path, path[1], None, false, 5.0, &cfg, &view2, &esdf2,
    );
    assert!(matches!(out2, Mppi3dStepOutcome::Command { .. }));
    assert_eq!(ctrl2.detour_side(), -1, "compatible -1 detour side must stay latched when actor is on +Y");
}

// DUCCT-MPPI (arXiv:2605.28330): nonzero localization uncertainty scales cruise speed down and
// widens dynamic soft/tube buffers while keeping t=0 physical hard_r unchanged.
#[test]
fn ducct_loc_uncertainty_caps_speed_and_expands_tube() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 1.20, 4.5, 1.20);
    push_wall(&mut pts, -0.5, -1.20, 4.5, -1.20);
    let pos = [0.2, 0.0, 0.45];
    let pred = LtScanPrediction {
        start_x: 2.5,
        start_y: 0.3,
        end_x: 1.5,
        end_y: 0.3,
        radius: 0.50,
        min_z: -0.2,
        max_z: 1.6,
    };
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, vec![pred], 1.0);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
    let mut c0 = Mppi3dController::new();
    let mut c1 = Mppi3dController::new();
    c0.prepare_pred_cache(&view, pos, 1.0, 0.0, 0.17, 0.12, 0.0);
    c1.prepare_pred_cache(&view, pos, 1.0, 0.0, 0.17, 0.12, 0.15);
    assert!((c1.pred_cache[0].hard_r - c0.pred_cache[0].hard_r).abs() < 1e-9);
    assert!(c1.pred_cache[0].dyn_buf >= c0.pred_cache[0].dyn_buf + 0.14);
    assert!(c1.pred_cache[0].tube_r >= c0.pred_cache[0].tube_r + 0.10);

    let (grid_s, inf_s, meas_s, esdf_s) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view_s = grid_s.view(ScanBitmaps { inflated: &inf_s, measured: &meas_s });
    let path = [[0.0, 0.0, 0.45], [4.0, 0.0, 0.45]];
    let cfg0 = Mppi3dConfig { max_speed_mps: 0.85, loc_uncertainty_m: 0.0, ..Mppi3dConfig::default() };
    let cfg1 = Mppi3dConfig { max_speed_mps: 0.85, loc_uncertainty_m: 0.18, ..Mppi3dConfig::default() };
    let mut m0 = Mppi3dController::new();
    let mut m1 = Mppi3dController::new();
    let mut v0 = 0.0;
    let mut v1 = 0.0;
    for i in 0..45 {
        let t = (i + 1) as f64 * 0.02;
        if let Mppi3dStepOutcome::Command { twist, .. } = m0.step(pos, 0.0, LtNavTwist { vx: v0, vy: 0.0, wz: 0.0 }, &path, path[1], None, false, t, &cfg0, &view_s, &esdf_s) {
            v0 = twist.vx;
        }
        if let Mppi3dStepOutcome::Command { twist, .. } = m1.step(pos, 0.0, LtNavTwist { vx: v1, vy: 0.0, wz: 0.0 }, &path, path[1], None, false, t, &cfg1, &view_s, &esdf_s) {
            v1 = twist.vx;
        }
    }
    let _ = esdf;
    assert!(v0 > 0.78 && v1 < v0 * 0.75, "degraded localization must cap cruise speed: v0={v0:.3}, v1={v1:.3}");
}

// Oriented-rectangle corner guard catches diagonal corner intrusion missed by twin-circles
// alone while keeping straight narrow corridors feasible and matching batch4/scalar exactly.
#[test]
fn rect_corner_guard_parity() {
    // Wall along y = 0.255 m (clearance 0.04 m outside a 0.43 m wide rectangle at yaw = 0,
    // but intruded by a 0.508 x 0.430 m chassis rotated to 35 deg).
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.255, 3.5, 0.255);
    push_wall(&mut pts, -0.5, -0.255, 3.5, -0.255);
    let pos = [0.5, 0.0, 0.45];
    let mut spec = SceneSpec::default();
    spec.lm.size_x = 120;
    spec.lm.size_y = 120;
    spec.lm.size_z = 16;
    spec.lm.max_ray_range_m = 6.0;
    spec.lm.min_range_m = 0.1;
    spec.lm.inflation_radius_m = 0.20;
    spec.lm.inflate_z_min_m = -0.4;
    spec.lm.roll_slide_m = 0.25;
    spec.cyl_off = 0.04;
    spec.cyl_rad = 0.215;
    spec.clr_above = 0.45;
    spec.esdf_cfg = Some(LocalEsdf3dConfig {
        resolution_m: 0.05,
        size_x: 96,
        size_y: 96,
        size_z: 8,
        z_min_offset_m: -0.30,
    });
    let (grid, inf, meas, mut esdf) =
        build_scene_spec(&spec, &pts, pos, pos, 0.0, Vec::new(), Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let fp = esdf.flat_plane(pos).expect("flat ESDF plane");
    let focc = view.flat_occ_plane(pos).expect("flat occ plane");
    let path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let mut ctrl = Mppi3dController::new();
    let (start_s, _) = ctrl.extract_local_reference(pos, &path, path[1]);
    let start_esdf = esdf.twin_cylinder_distance_m(pos, 0.0, 0.04) as f64;
    let hl = 0.254_f64;
    let hw = 0.215_f64;
    let min_d = 0.006_f64;
    let shell = min_d + hl.hypot(hw) + 0.05 + 0.02;
    let ctx = RolloutCtx {
        init_exec_u: [0.3, 0.0, 0.0],
        inflight_u: [0.3, 0.0, 0.0],
        v_max: 1.0,
        cyl_rad: 0.215,
        cyl_off: 0.04,
        rect_corner_guard: Some((hl, hw, min_d, shell)),
        esdf_exact_rect: true,
        departure_floor: 0.15,
        esdf_safe_shell: 0.215 + 0.75 * 0.05 + 0.05 + 0.02,
        esdf_hard_reject: 0.145,
        eff_esdf_margin: 0.30,
        inv_margin: 1.0 / 0.30,
        v_bound_dt: 0.12,
        flat_plane: Some(fp),
        flat_occ_plane: Some(focc),
        ..make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, path[1], start_esdf)
    };
    let seq_straight = [[0.45, 0.0, 0.0]; HORIZON_STEPS];
    let seq_spin = [[0.0, 0.0, 1.2]; HORIZON_STEPS]; // rotates corner into +/-0.255 m walls
    let seq_arc = [[0.35, 0.0, 0.5]; HORIZON_STEPS];
    let seq_stop = [[0.0, 0.0, 0.0]; HORIZON_STEPS];
    let batch = ctrl.eval_batch4_flat::<false>(
        [&seq_straight, &seq_spin, &seq_arc, &seq_stop],
        &ctx,
        INFEASIBLE_COST,
    );
    for (l, seq) in [&seq_straight, &seq_spin, &seq_arc, &seq_stop].iter().enumerate() {
        let scalar = ctrl.evaluate_rollout_impl::<true, false, false, false>(
            seq, &ctx, INFEASIBLE_COST,
        );
        assert_eq!(batch[l].feasible, scalar.feasible, "corner lane {l} feasibility mismatch");
        if scalar.feasible {
            assert!((batch[l].cost - scalar.cost).abs() < 1e-10, "corner lane {l} cost diff");
        }
    }
    assert!(batch[0].feasible, "straight pass through 0.51 m corridor must stay feasible");
    assert!(!batch[1].feasible, "in-place rotation must be rejected when rectangular corner hits wall");
    let _ = &mut esdf;
}

// Rollouts extending past a compact ESDF XY window must still run exact ScanGrid occupancy instead
// of trusting the out-of-window ESDF fallback distance.
#[test]
fn esdf_oob_falls_back_to_scan_occ() {
    let mut pts = Vec::new();
    push_wall(&mut pts, 1.45, -1.0, 1.45, 1.0);
    let pos = [0.0, 0.0, 0.45];
    let yaw = 0.0_f64;
    let mut spec = SceneSpec::default();
    spec.lm.size_z = 16;
    spec.lm.min_range_m = 0.12;
    spec.lm.inflation_radius_m = 0.28;
    spec.lm.inflate_z_min_m = -0.45;
    spec.lm.inflate_z_max_m = 0.30;
    spec.lm.roll_slide_m = 0.25;
    spec.cyl_off = 0.15;
    spec.cyl_rad = 0.28;
    spec.clr_above = 0.45;
    // Compact 1.60 m x 1.60 m ESDF (half-width 0.80 m) does NOT cover the wall at x = 1.45 m.
    spec.esdf_cfg = Some(LocalEsdf3dConfig {
        resolution_m: 0.05,
        size_x: 32,
        size_y: 32,
        size_z: 8,
        z_min_offset_m: -0.20,
    });
    let (grid, inf, meas, esdf) =
        build_scene_spec(&spec, &pts, pos, pos, yaw, Vec::new(), Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut ctrl = Mppi3dController::new();
    let path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let (start_s, _) = ctrl.extract_local_reference(pos, &path, path[1]);
    let fp = esdf.flat_plane(pos).unwrap();
    let focc = view.flat_occ_plane(pos).unwrap();
    let oob_target_s = (start_s + 1.8).min(ctrl.ref_total_s);
    let ctx = RolloutCtx {
        init_exec_u: [0.9, 0.0, 0.0],
        inflight_u: [0.9, 0.0, 0.0],
        target_s: oob_target_s,
        target_pt: ctrl.sample_ref_at_s(oob_target_s),
        v_max: 1.2,
        cyl_rad: 0.28,
        cyl_off: 0.15,
        ref_blocked_ahead: true,
        departure_floor: 0.15,
        esdf_safe_shell: 0.28 + 0.75 * 0.05 + 0.05 + 0.02,
        esdf_hard_reject: 0.21,
        eff_esdf_margin: 0.30,
        inv_margin: 1.0 / 0.30,
        v_bound_dt: 0.14,
        flat_plane: Some(fp),
        flat_occ_plane: Some(focc),
        ..make_rollout_ctx(&ctrl, &view, &esdf, pos, yaw, start_s, path[1], 0.80)
    };
    let seq_charge = [[1.1, 0.0, 0.0]; HORIZON_STEPS];
    let seq_stop = [[0.0, 0.0, 0.0]; HORIZON_STEPS];
    let batch = ctrl.eval_batch4_flat::<false>(
        [&seq_charge, &seq_stop, &seq_charge, &seq_stop],
        &ctx,
        INFEASIBLE_COST,
    );
    let scalar_charge = ctrl.evaluate_rollout_impl::<true, false, false, false>(
        &seq_charge,
        &ctx,
        INFEASIBLE_COST,
    );
    assert!(!batch[0].feasible, "SIMD rollout must reject wall outside ESDF XY window via ScanGrid");
    assert!(!scalar_charge.feasible, "scalar rollout must reject wall outside ESDF XY window");
    assert!(batch[1].feasible, "stationary rollout must stay feasible");
}

// A rectangular corner grazing an ESDF 0.0 voxel at t=0 must keep min_d >= 1e-4 so forward motion
// into the wall is rejected instead of vacuously bypassing `d < 0.0`.
#[test]
fn rect_zero_start_d_keeps_guard() {
    let mut pts = Vec::new();
    // Wall face at x = 0.25 m; robot at x = 0.0 with hl = 0.254 m touches x = 0.254 m (start_d = 0).
    push_wall(&mut pts, 0.275, -1.0, 0.275, 1.0);
    let pos = [0.0, 0.0, 0.45];
    let yaw = 0.0_f64;
    let mut spec = SceneSpec::default();
    spec.lm.size_z = 16;
    spec.lm.min_range_m = 0.12;
    spec.lm.inflation_radius_m = 0.215;
    spec.lm.inflate_z_min_m = -0.45;
    spec.lm.inflate_z_max_m = 0.30;
    spec.lm.roll_slide_m = 0.25;
    spec.cyl_off = 0.039;
    spec.cyl_rad = 0.215;
    spec.clr_above = 0.45;
    spec.esdf_cfg = Some(LocalEsdf3dConfig {
        resolution_m: 0.05,
        size_x: 96,
        size_y: 96,
        size_z: 8,
        z_min_offset_m: -0.20,
    });
    let (grid, inf, meas, esdf) =
        build_scene_spec(&spec, &pts, pos, pos, yaw, Vec::new(), Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut cfg = Mppi3dConfig::default();
    cfg.rect_half_extents = Some([0.254, 0.215]);
    cfg.max_lateral_mps = 0.0;
    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, 0.45], [2.5, 0.0, 0.45]];
    let out = ctrl.step(
        pos,
        yaw,
        LtNavTwist::default(),
        &ref_path,
        [2.5, 0.0, 0.45],
        None,
        false,
        0.05,
        &cfg,
        &view,
        &esdf,
    );
    if let Mppi3dStepOutcome::Command { twist, .. } = out {
        assert!(
            twist.vx <= 0.02,
            "corner grazing ESDF 0.0 wall must never lunge forward, got vx={:.3}",
            twist.vx
        );
    }
}

// Elongated chassis bumper centers `(+-hl, 0)` match between flat SIMD and 3D scalar paths, and
// midpoint rectangular guard catches a corner swing under `HAS_PREDS = true`.
#[test]
fn rect_bumper_parity_and_dyn_mid() {
    let mut pts = Vec::new();
    // Single-voxel pillar at `(0.50, 0.0)` caught by front bumper `(0.45, 0.0)` at `yaw = 0.0`,
    // while `yaw = +-0.40` endpoints stay >0.11 m away.
    for iz in 0..8 {
        let wz = 0.15 + iz as f32 * 0.08;
        pts.extend_from_slice(&[0.50_f32, 0.0_f32, wz, wz]);
    }
    let pos = [0.0, 0.0, 0.45];
    let pred = LtScanPrediction {
        start_x: 2.5,
        start_y: 1.8,
        end_x: 2.5,
        end_y: 1.8,
        radius: 0.25,
        min_z: 0.0,
        max_z: 1.0,
    };
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, -0.40, vec![pred], 1.5);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let fp = esdf.flat_plane(pos).expect("flat plane");
    let focc = view.flat_occ_plane(pos).expect("flat occ");
    let d_twin = fp.twin_cylinder_local(0.0, 0.0, 0.05, 0.0);
    let hl = 0.45_f64;
    let hw = 0.06_f64;
    let min_d = 0.08_f32;
    let flat_hit = rollout::rect_corners_blocked_flat(fp, 0.0, 0.0, 1.0, 0.0, hl, hw, min_d, d_twin);
    let scalar_hit = rollout::rect_corners_blocked_3d(&esdf, pos, 1.0, 0.0, 0.0, hl, hw, min_d);
    assert!(flat_hit, "flat 20-pt check must catch elongated bumper-center pillar");
    assert_eq!(flat_hit, scalar_hit, "flat and 3D 20-pt checks must match");
    // Endpoints at yaw = +-0.40 must be clear so ONLY the yaw = 0.0 midpoint catches the swing.
    let (c40, s40) = (0.40_f64.cos(), 0.40_f64.sin());
    assert!(!rollout::rect_corners_blocked_flat(fp, 0.0, 0.0, c40, -s40, hl, hw, min_d, d_twin));
    assert!(!rollout::rect_corners_blocked_flat(fp, 0.0, 0.0, c40, s40, hl, hw, min_d, d_twin));

    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_path, [3.0, 0.0, 0.45]);
    ctrl.prepare_pred_cache(&view, pos, c40, -s40, 0.05, 0.15, 0.0);
    assert!(ctrl.pred_cache_len > 0);
    let swing_target_s = (start_s + 1.8).min(ctrl.ref_total_s);
    let ctx = RolloutCtx {
        target_s: swing_target_s,
        target_pt: ctrl.sample_ref_at_s(swing_target_s),
        v_max: 1.2,
        cyl_rad: 0.06,
        cyl_off: 0.05,
        rect_corner_guard: Some((hl, hw, min_d as f64, 0.80)),
        esdf_exact_rect: true,
        ref_blocked_ahead: true,
        departure_floor: 0.05,
        esdf_safe_shell: 0.55,
        esdf_hard_reject: 0.04,
        eff_esdf_margin: 0.20,
        inv_margin: 5.0,
        crit_margin: 0.08,
        inv_crit: 12.5,
        wasserstein_eps: 0.10,
        cross_w: 4.0,
        inv_two_acc: 0.4,
        end_goal_s_thr: 2.6,
        v_bound_dt: 0.14,
        flat_plane: Some(fp),
        flat_occ_plane: Some(focc),
        actuator: ActuatorModel {
            vx_deadband: 0.0,
            vy_deadband: 0.0,
            vy_gain: 1.0,
            wz_deadband: 0.0,
            tau_s: 0.0,
        },
        ..make_rollout_ctx(&ctrl, &view, &esdf, pos, -0.40, start_s, [3.0, 0.0, 0.45], d_twin as f64)
    };
    let mut seq_swing = [[0.0, 0.0, 0.0]; HORIZON_STEPS];
    seq_swing[0][2] = 8.0; // -0.40 -> +0.40 in 0.10 s: midpoint passes through yaw = 0.0
    let seq_stop = [[0.0, 0.0, 0.0]; HORIZON_STEPS];
    let batch = ctrl.eval_batch4_flat::<true>(
        [&seq_swing, &seq_stop, &seq_swing, &seq_stop],
        &ctx,
        INFEASIBLE_COST,
    );
    let scalar = ctrl.evaluate_rollout_impl::<true, false, false, true>(
        &seq_swing,
        &ctx,
        INFEASIBLE_COST,
    );
    assert!(!batch[0].feasible, "HAS_PREDS SIMD must catch midpoint corner swing");
    assert!(!scalar.feasible, "HAS_PREDS scalar must catch midpoint corner swing");
    assert!(batch[1].feasible, "stationary rollout stays feasible");
}

// Diagonal approach into a 15 cm goal disc with a terminal yaw 2.2 rad away from the approach
// heading. The controller must finish the approach and turn in place, never stopping outside
// the disc with `mppi_no_progress` while open floor surrounds the goal.
#[test]
fn terminal_yaw_approach_no_stall() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, 3.0, 4.0, 3.0);
    let goal = [2.0, 0.0, 0.45];
    let ref_path: Vec<[f64; 3]> = (0..=20)
        .map(|i| {
            let t = i as f64 / 20.0;
            [2.0 * t, 1.2 * (1.0 - t), 0.45]
        })
        .collect();
    let mut pos = [0.0, 1.2, 0.45];
    let mut yaw = (-1.2_f64).atan2(2.0);
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let cfg = Mppi3dConfig {
        max_speed_mps: 1.0,
        min_speed_mps: 0.08,
        max_lateral_mps: 0.35,
        max_accel_mps2: 0.75,
        max_yaw_rate_rad_s: 1.0,
        max_yaw_accel_rad_s2: 4.0,
        heading_align_enter_rad: std::f64::consts::FRAC_PI_4,
        heading_align_exit_rad: 0.35,
        acceptance_radius_m: 0.15,
        height_tolerance_m: 0.35,
        ..Mppi3dConfig::default()
    };
    let mut ctrl = Mppi3dController::new();
    let mut vel = [0.0_f64; 3];
    let dt = 0.01;
    let mut reached = false;
    let mut outside_blocks = Vec::new();
    for tick in 0..3000 {
        let t = 1.0 + tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let (zlo, zhi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
        esdf.update_if_needed_for_z_range(&view, pos, zlo, zhi, 1, 0);
        let measured = LtNavTwist { vx: vel[0], vy: vel[1], wz: vel[2] };
        let cmd = match ctrl.step(
            pos,
            yaw,
            measured,
            &ref_path,
            goal,
            Some(std::f64::consts::FRAC_PI_2),
            true,
            t,
            &cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Blocked(why) => {
                let left = (pos[0] - goal[0]).hypot(pos[1] - goal[1]);
                if left > cfg.acceptance_radius_m {
                    outside_blocks.push((tick, left, why));
                }
                LtNavTwist::default()
            }
            Mppi3dStepOutcome::Command { twist, .. } => twist,
        };
        let desired = cfg.actuator.effective_twist([cmd.vx, cmd.vy, cmd.wz]);
        let alpha = cfg.actuator.lag_alpha(dt);
        for k in 0..3 {
            vel[k] += alpha * (desired[k] - vel[k]);
        }
        let (s, c) = (yaw + 0.5 * vel[2] * dt).sin_cos();
        pos[0] += (c * vel[0] - s * vel[1]) * dt;
        pos[1] += (s * vel[0] + c * vel[1]) * dt;
        yaw = normalize_angle(yaw + vel[2] * dt);
    }
    assert!(
        outside_blocks.is_empty(),
        "false blocks outside goal disc: {} first={:?}",
        outside_blocks.len(),
        outside_blocks.first()
    );
    assert!(reached, "should reach and align at goal, ended at {pos:?} yaw={yaw:.2}");
}

// High-speed narrow-gap clearance governor slows linear & angular velocity together without
// grazing corners on a tight doorway.
#[test]
fn narrow_gap_governor_keeps_arc() {
    let mut pts = Vec::new();
    // Narrow 0.64 m doorway at x = 1.2 m (robot half-width 0.215 m -> ~0.10 m wall clearance).
    push_wall(&mut pts, 1.20, 0.32, 1.20, 1.60);
    push_wall(&mut pts, 1.20, -1.60, 1.20, -0.32);
    let mut pos = [0.0, 0.06, 0.45];
    let mut yaw = -0.08_f64;
    let mut spec = SceneSpec::default();
    spec.lm.size_z = 16;
    spec.lm.min_range_m = 0.12;
    spec.lm.inflation_radius_m = 0.215;
    spec.lm.inflate_z_min_m = -0.45;
    spec.lm.inflate_z_max_m = 0.30;
    spec.lm.roll_slide_m = 0.25;
    spec.cyl_off = 0.039;
    spec.cyl_rad = 0.215;
    spec.clr_above = 0.45;
    let (mut grid, inf, meas, mut esdf) =
        build_scene_spec(&spec, &pts, pos, pos, yaw, Vec::new(), Vec::new(), 0.0);
    let mut cfg = Mppi3dConfig::default();
    cfg.max_speed_mps = 1.40;
    cfg.max_lateral_mps = 0.0;
    cfg.rect_half_extents = Some([0.254, 0.215]);
    let ref_path = [[0.0, 0.0, 0.45], [2.6, 0.0, 0.45]];
    let goal = [2.6, 0.0, 0.45];
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist { vx: 1.0, vy: 0.0, wz: 0.0 };
    let dt = 0.04;
    let mut reached = false;
    for tick in 1..=160 {
        let t = tick as f64 * dt;
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Command { twist, .. } => {
                vel = twist;
                pos[0] += vel.vx * yaw.cos() * dt;
                pos[1] += vel.vx * yaw.sin() * dt;
                yaw = normalize_angle(yaw + vel.wz * dt);
                let fp = esdf.flat_plane(pos).expect("flat plane");
                assert!(
                    !rollout::rect_corners_blocked_flat(fp, 0.0, 0.0, yaw.cos(), yaw.sin(), 0.254, 0.215, 0.005, 0.0),
                    "high-speed narrow doorway grazed corner at {pos:?} yaw={yaw:.3}"
                );
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("unexpected block ({r}) at {pos:?}"),
        }
    }
    assert!(reached, "high-speed robot should pass narrow doorway cleanly, ended at {pos:?}");
}

// A temporarily clearer scan during the forward leg must not start a spin against the wall.
#[test]
fn terminal_approach_flicker() {
    let pos = [0.0, 0.0, 0.44];
    let goal = [0.25, 0.0, 0.44];
    let cfg = Mppi3dConfig {
        support_height_m: 0.44,
        acceptance_radius_m: 0.27,
        ..Default::default()
    };
    let mut ctrl = Mppi3dController::new();
    for (t, y) in [(0.0, 0.625), (0.1, 0.725)] {
        let mut points = Vec::new();
        push_wall(&mut points, -1.0, y, 1.0, y);
        for ix in -4..=4 {
            for iy in -4..=4 {
                points.extend_from_slice(&[ix as f32 * 0.1, iy as f32 * 0.1, 0.0, 0.0]);
            }
        }
        let (grid, inf, meas, esdf) = build_scene(&points, pos, 0.0, vec![], 0.0);
        let grid = grid.with_turn_box(Some([0.55, 0.35]));
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        assert_eq!(view.turn_clear(pos, 0.0, PI / 2.0), t > 0.0);
        let out = ctrl.step(
            pos,
            0.0,
            LtNavTwist::default(),
            &[pos, goal],
            goal,
            Some(PI / 2.0),
            true,
            t,
            &cfg,
            &view,
            &esdf,
        );
        let Mppi3dStepOutcome::Command { twist, .. } = out else {
            panic!("expected a supported approach");
        };
        assert!(twist.vx > 0.0 && twist.wz == 0.0, "t={t}, cmd={twist:?}");
    }
}

// Turning near a side wall requires a supported pivot within the actual acceptance disc.
#[test]
fn terminal_pivot_clearance() {
    let pos = [0.0, 0.0, 0.44];
    let cfg = Mppi3dConfig {
        support_height_m: 0.44,
        acceptance_radius_m: 0.27,
        ..Default::default()
    };
    for side in [-1.0, 1.0] {
        let mut points = Vec::new();
        push_wall(&mut points, -1.0, side * 0.575, 1.0, side * 0.575);
        let mut floor = points.clone();
        for ix in -5..=5 {
            for iy in -5..=5 {
                floor.extend_from_slice(&[ix as f32 * 0.1, iy as f32 * 0.1, 0.0, 0.0]);
            }
        }
        for (support, mobile, dynamic) in [
            (true, true, false),
            (false, true, false),
            (true, false, false),
            (true, true, true),
        ] {
            let config = Mppi3dConfig {
                max_lateral_mps: if mobile { cfg.max_lateral_mps } else { 0.0 },
                ..cfg
            };
            let preds = if dynamic {
                vec![LtScanPrediction {
                    start_x: 2.0,
                    start_y: 0.0,
                    end_x: 1.8,
                    end_y: 0.0,
                    radius: 0.50,
                    min_z: 0.0,
                    max_z: 1.8,
                }]
            } else {
                Vec::new()
            };
            let (grid, inf, meas, esdf) =
                build_scene(if support { &floor } else { &points }, pos, 0.0, preds, 1.0);
            let grid = grid.with_turn_box(Some([0.55, 0.35]));
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let mut ctrl = Mppi3dController::new();
            let step = |ctrl: &mut Mppi3dController, t| {
                ctrl.step(
                    pos,
                    0.0,
                    LtNavTwist::default(),
                    &[pos, pos],
                    pos,
                    Some(PI / 2.0),
                    true,
                    t,
                    &config,
                    &view,
                    &esdf,
                )
            };
            let out = step(&mut ctrl, 0.0);
            if !support || !mobile || dynamic {
                match out {
                    Mppi3dStepOutcome::Command { twist, .. } => {
                        assert_eq!(twist.vx.hypot(twist.vy), 0.0);
                    }
                    Mppi3dStepOutcome::Blocked(_) => {}
                    Mppi3dStepOutcome::Reached => panic!("yaw still unresolved"),
                }
                continue;
            }
            let Mppi3dStepOutcome::Command {
                twist, local_path, ..
            } = out
            else {
                panic!("expected a supported change of pivot");
            };
            assert!(twist.vy * f64::from(side) < 0.0);
            assert_eq!(twist.wz, 0.0);
            let pivot = local_path[1];
            assert!(pivot[0].hypot(pivot[1]) <= cfg.acceptance_radius_m);
            assert!(view.turn_clear(pivot, 0.0, PI / 2.0));
            // An unresponsive base must eventually hand control back to recovery.
            assert!(matches!(
                step(&mut ctrl, 4.1),
                Mppi3dStepOutcome::Blocked(_)
            ));
        }
    }
}

// An unreachable local guide is still a completed search for this map snapshot.
#[test]
fn escape_search_refresh() {
    let pos = [0.0, 0.0, 0.45];
    let goal = [2.0, 0.0, 0.45];
    let mut pts = Vec::new();
    push_wall(&mut pts, 1.0, -3.0, 1.0, 3.0);
    let (grid, inf, meas, mut esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
    let mut ctrl = Mppi3dController::new();
    ctrl.extract_local_reference(pos, &[pos, goal], goal);
    let search = |ctrl: &mut Mppi3dController, map: &LocalEsdf3d, now| {
        let (_, found, _) = ctrl.append_local_escape_seeds(
            0, pos, 0.0, 0.0, 1.0, 0.0, 0.31, 0.17, 0.0, None, false, false,
            ActuatorModel::quadruped_default(), [0.0; 3],
            0.8, 0.3, 1.0, now, true, None, None, &view, map,
        );
        assert!(!found);
        ctrl.escape_searches()
    };
    assert_eq!(search(&mut ctrl, &esdf, 1.0), 1);
    assert_eq!(search(&mut ctrl, &esdf, 1.01), 1);
    esdf.rebuild(&view, pos, 2, 0);
    assert_eq!(search(&mut ctrl, &esdf, 1.02), 2);
    assert_eq!(search(&mut ctrl, &esdf, 1.25), 3);
    ctrl.on_new_path();
    assert_eq!(search(&mut ctrl, &esdf, 1.26), 4);
}

// Only the checked velocity reached the base. Future slew and delay
// compensation must both start from that velocity, even after an arc.
#[test]
fn shaper_tracks_output() {
    let mut ctrl = Mppi3dController::new();
    let fast = LtNavTwist { vx: 0.68, ..Default::default() };
    let checked = LtNavTwist { vx: 0.08, ..Default::default() };
    ctrl.shape_command(fast, 0.09, 0.0, 1.0, 0.35, 1.0, 0.08, 4.0, 4.0, false);
    ctrl.record_applied(checked);
    assert_eq!(ctrl.cmd_hist[0], (checked, 0.09));
    ctrl.reset_shaper();
    ctrl.record_applied(fast);
    let next = ctrl.shape_command(fast, 0.01, 0.0, 1.0, 0.35, 1.0, 0.08, 4.0, 4.0, false);
    assert_eq!(next, fast);
}

// At 100 Hz the braking step is smaller than the launch floor. Reapplying
// that floor to the old direction used to prevent a reversal indefinitely.
#[test]
fn shaper_crosses_zero() {
    for sign in [-1.0, 1.0] {
        let mut ctrl = Mppi3dController::default();
        ctrl.last_cmd.vx = sign * 0.08;
        let raw = LtNavTwist { vx: -sign * 0.17, ..Default::default() };
        let mut step = || {
            ctrl.shape_command(raw, 0.01, -0.3, 1.0, 0.35, 1.0, 0.08, 0.75, 4.0, false)
        };
        assert_eq!(step().vx, 0.0);
        assert!(sign * step().vx < 0.0);
    }
}

// Production 3D surface-layer parity and latency benchmark: verifies flat-with-surface batch4
// matches scalar rollout bit-for-bit and benchmarks column-indexed vs raw 3D surface rollouts.
#[test]
fn bench_mppi_3d_surface_layers() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};
    use std::time::Instant;

    let mut s_pts = Vec::new();
    populate_stair_geometry(&mut s_pts, -0.05, 0.90);
    let mut s_ref = Vec::new();
    for i in 0..=34 {
        let x = i as f64 * 0.10;
        s_ref.push([x, 0.0, stair_body_z(x)]);
    }
    let s_pos = [1.0, 0.0, stair_body_z(1.0)];
    let (sg, si, sm, sesdf) = build_stair_scene(&s_pts, [1.7, 0.0, 0.99], 0.0);
    let sg = sg.with_body_profile(BodyProfile3d::default());
    let (sx_i, sy_i, sz_i) = sg.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let nbytes = (plane * sz).div_ceil(8);
    let mut sup = vec![0u8; nbytes];
    let mut obs = vec![0u8; nbytes];
    let kf = vec![0u8; nbytes];
    let min_xyz = sg.aabb_min();
    let res = sg.resolution();
    let set_bit = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
        let lin = iz * plane + iy * sx + ix;
        buf[lin >> 3] |= 1u8 << (lin & 7);
    };
    for ix in 0..sx {
        let x = min_xyz[0] + (ix as f64 + 0.5) * res;
        let fz = stair_floor_z(x);
        let iz_f = ((fz - min_xyz[2]) / res).floor() as isize;
        if !(0..sz as isize).contains(&iz_f) {
            continue;
        }
        for iy in 0..sy {
            let y = min_xyz[1] + (iy as f64 + 0.5) * res;
            if y.abs() <= 0.85 {
                set_bit(&mut sup, ix, iy, iz_f as usize);
            } else {
                for dz in 2..12 {
                    let iz_w = iz_f as usize + dz;
                    if iz_w < sz {
                        set_bit(&mut obs, ix, iy, iz_w);
                    }
                }
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    let cfg = Mppi3dConfig::default();
    let sview_raw = sg
        .view(ScanBitmaps { inflated: &si, measured: &sm })
        .with_surface_layers(&sup, &obs, &kf);
    let sview_cols = sview_raw.with_surface_layer_cols(&sup_cols, &obs_cols);

    // 1. Flat landing with surface layers: verify eval_batch4::<false,false> matches scalar exactly.
    let mut flat_pts = Vec::new();
    push_wall(&mut flat_pts, -0.5, 1.10, 4.5, 1.10);
    push_wall(&mut flat_pts, -0.5, -1.10, 4.5, -1.10);
    let (fg, fi, fm, fesdf) = build_scene(&flat_pts, [0.5, 0.0, 0.45], 0.0, Vec::new(), 0.0);
    let fg = fg.with_body_profile(BodyProfile3d::default());
    let (fsx_i, fsy_i, fsz_i) = fg.dimensions();
    let (fsx, fsy, fsz) = (fsx_i as usize, fsy_i as usize, fsz_i as usize);
    let fplane = fsx * fsy;
    let fbytes = (fplane * fsz).div_ceil(8);
    let mut fsup = vec![0u8; fbytes];
    let fobs = fm.clone();
    let fkf = vec![0u8; fbytes];
    let iz0 = ((0.0 - fg.aabb_min()[2]) / fg.resolution()).floor().clamp(0.0, (fsz - 1) as f64) as usize;
    for xy in 0..fplane {
        let lin = iz0 * fplane + xy;
        fsup[lin >> 3] |= 1u8 << (lin & 7);
    }
    let mut fsup_cols = Vec::new();
    let mut fobs_cols = Vec::new();
    build_z_cols_u128(&fsup, fsx, fsy, fsz, &mut fsup_cols);
    build_z_cols_u128(&fobs, fsx, fsy, fsz, &mut fobs_cols);
    let fview_raw = fg
        .view(ScanBitmaps { inflated: &fi, measured: &fm })
        .with_surface_layers(&fsup, &fobs, &fkf);
    let fview_cols = fview_raw.with_surface_layer_cols(&fsup_cols, &fobs_cols);
    let fref = [[0.0, 0.0, 0.45], [2.0, 0.0, 0.45], [4.0, 0.0, 0.45]];
    let mut c_raw = Mppi3dController::new();
    let mut c_cols = Mppi3dController::new();
    let out_raw = c_raw.step(
        [0.5, 0.0, 0.45], 0.0, LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 },
        &fref, [4.0, 0.0, 0.45], None, false, 0.02, &cfg, &fview_raw, &fesdf,
    );
    let out_cols = c_cols.step(
        [0.5, 0.0, 0.45], 0.0, LtNavTwist { vx: 0.6, vy: 0.0, wz: 0.0 },
        &fref, [4.0, 0.0, 0.45], None, false, 0.02, &cfg, &fview_cols, &fesdf,
    );
    match (out_raw, out_cols) {
        (
            Mppi3dStepOutcome::Command { twist: tr, .. },
            Mppi3dStepOutcome::Command { twist: tc, .. },
        ) => {
            assert!((tr.vx - tc.vx).abs() < 1e-10 && (tr.wz - tc.wz).abs() < 1e-10);
        }
        other => panic!("expected command on flat surface layer, got {other:?}"),
    }

    let n_iters = 200usize;
    let bench_one = |view: &ScanGridView<'_>, pos: [f64; 3], r: &[[f64; 3]], g: [f64; 3], v: f64, e: &LocalEsdf3d| {
        let mut c = Mppi3dController::new();
        for i in 0..8 {
            let _ = c.step(pos, 0.0, LtNavTwist { vx: v, vy: 0.0, wz: 0.0 }, r, g, None, false, (i + 1) as f64 * 0.02, &cfg, view, e);
        }
        let t0 = Instant::now();
        for i in 0..n_iters {
            let _ = c.step(pos, 0.0, LtNavTwist { vx: v, vy: 0.0, wz: 0.0 }, r, g, None, false, 0.20 + i as f64 * 0.02, &cfg, view, e);
        }
        t0.elapsed().as_secs_f64() * 1e6 / n_iters as f64
    };
    let flat_raw_us = bench_one(&fview_raw, [0.5, 0.0, 0.45], &fref, [4.0, 0.0, 0.45], 0.65, &fesdf);
    let flat_cols_us = bench_one(&fview_cols, [0.5, 0.0, 0.45], &fref, [4.0, 0.0, 0.45], 0.65, &fesdf);
    let ramp_raw_us = bench_one(&sview_raw, s_pos, &s_ref, [3.4, 0.0, stair_body_z(3.4)], 0.40, &sesdf);
    let ramp_cols_us = bench_one(&sview_cols, s_pos, &s_ref, [3.4, 0.0, stair_body_z(3.4)], 0.40, &sesdf);
    eprintln!(
        "[mppi_3d 3d-surface bench] flat_raw={flat_raw_us:.1}us flat_cols={flat_cols_us:.1}us ramp_raw={ramp_raw_us:.1}us ramp_cols={ramp_cols_us:.1}us"
    );
}

// Verify eval_batch4::<false,false> matches scalar evaluate_rollout_impl::<false,false> exactly
// on flat-ref scenes with surface layers (including an unmapped step-up) and verify
// monotonic near-field penalty across hard_r.
#[test]
fn batch4_surface_layer_parity() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 1.15, 4.5, 1.15);
    push_wall(&mut pts, -0.5, -1.15, 4.5, -1.15);
    let pos = [0.5, 0.0, 0.45];
    let (g, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let g = g.with_body_profile(BodyProfile3d::default());
    let (sx_i, sy_i, sz_i) = g.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let mut sup = vec![0u8; bytes];
    let obs = meas.clone();
    let kf = vec![0u8; bytes];
    let res = g.resolution();
    let aabb_min = g.aabb_min();
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        // Include a 10 cm step-up at x >= 1.4 m while the reference path stays flat.
        let floor_z = if wx >= 1.4 { 0.10 } else { 0.0 };
        let iz = ((floor_z - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        for iy in 0..sy {
            let lin = iz * plane + iy * sx + ix;
            sup[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let view = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols);

    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, 0.45], [2.0, 0.0, 0.45], [4.0, 0.0, 0.45]];
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_path, [4.0, 0.0, 0.45]);
    let flat_plane = esdf.flat_plane(pos);
    assert!(flat_plane.is_some());
    let start_esdf = esdf.distance_m(pos) as f64;
    let mut ctx = make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, [4.0, 0.0, 0.45], start_esdf);
    ctx.flat_plane = flat_plane;
    ctx.flat_occ_plane = None;

    let s0 = [[0.65, 0.0, 0.0]; HORIZON_STEPS];
    let s1 = [[0.65, 0.12, 0.15]; HORIZON_STEPS];
    let s2 = [[0.65, -0.12, -0.15]; HORIZON_STEPS];
    let s3 = [[0.45, 0.0, 0.30]; HORIZON_STEPS];
    let seqs = [&s0, &s1, &s2, &s3];
    let batch = ctrl.eval_batch4_3d(seqs, &ctx, f64::INFINITY);
    for (i, seq) in seqs.iter().enumerate() {
        let scalar = ctrl.evaluate_rollout_impl::<false, false, false, false>(
            seq, &ctx, f64::INFINITY,
        );
        assert_eq!(batch[i].feasible, scalar.feasible, "lane {i} feasible mismatch");
        if scalar.feasible {
            assert!(
                (batch[i].cost - scalar.cost).abs() < 1e-6,
                "lane {i} cost mismatch: batch={} scalar={}",
                batch[i].cost, scalar.cost
            );
            assert!((batch[i].end_s - scalar.end_s).abs() < 1e-9);
        }
    }

    // Preserve monotonic near-field penalty across hard_r.
    let pred = LtScanPrediction {
        start_x: 2.0, start_y: 0.0, end_x: 2.0, end_y: 0.0,
        radius: 0.70, min_z: -0.5, max_z: 1.8,
    };
    let (pg, pi, pm, _) = build_scene(&[], [0.0, 0.0, 0.45], 0.0, vec![pred], 1.5);
    let pview = pg.view(ScanBitmaps { inflated: &pi, measured: &pm });
    let mut c = Mppi3dController::new();
    c.prepare_pred_cache(&pview, [0.0, 0.0, 0.45], 1.0, 0.0, 0.20, 0.15, 0.0);
    assert_eq!(c.pred_cache_len, 1);
    let p = &c.pred_cache[0];
    let eps = 1e-4;
    let d_out = p.hard_r + eps;
    let d_pen = (p.dyn_buf - d_out).max(0.0);
    let near_pen = ((p.near_r - d_out) * p.inv_near_span).max(0.0);
    let outer_rate = p.dyn_soft_scale * d_pen * d_pen + p.near_weight * near_pen * near_pen;
    assert!(
        outer_rate < 140.0,
        "cost inversion across hard_r: outer_rate={outer_rate:.1} >= 140.0"
    );
}

// Stress sweep across symmetric and offset head-on corridor encounters: verify zero NaNs,
// actuator-bounded output, collision-free passing, and bounded side/yaw wobble.
#[test]
fn dynamic_corridor_headon_wobble_stress() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.5, 1.20, 10.0, 1.20);
    push_wall(&mut pts, -1.5, -1.20, 10.0, -1.20);
    let path = [[0.0, 0.0, 0.45], [8.0, 0.0, 0.45]];
    let cfg = Mppi3dConfig { max_speed_mps: 0.75, ..Mppi3dConfig::default() };
    let dt = 0.04;
    let pred_horizon = 1.6;
    let actor_r = 0.22;

    for &(actor_y0, actor_vx) in &[(0.0_f64, -0.75_f64), (0.30, -0.80), (-0.30, -0.70)] {
        let mut ctrl = Mppi3dController::new();
        let mut pos = [0.5, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let mut vel = LtNavTwist::default();
        let mut ax = 5.2_f64;
        let mut prev_side = 0i8;
        let mut side_flips = 0usize;
        let mut rapid_wz_flips = 0usize;
        let mut prev_wz = 0.0_f64;
        let mut reached = false;
        let mut min_clr = f64::INFINITY;

        for step in 0..380 {
            let now_s = step as f64 * dt;
            ax += actor_vx * dt;
            let pred = LtScanPrediction {
                start_x: ax,
                start_y: actor_y0,
                end_x: ax + actor_vx * pred_horizon,
                end_y: actor_y0,
                radius: actor_r + 0.30,
                min_z: 0.0,
                max_z: 1.8,
            };
            let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, vec![pred], pred_horizon);
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            let out = ctrl.step(
                pos, yaw, vel, &path, path[1], None, false, now_s, &cfg, &view, &esdf,
            );
            match out {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    assert!(twist.vx.is_finite() && twist.vy.is_finite() && twist.wz.is_finite());
                    assert!(twist.vx.abs() <= cfg.max_speed_mps + 0.05);
                    assert!(twist.wz.abs() <= cfg.max_yaw_rate_rad_s + 0.05);
                    if prev_wz.abs() > 0.35 && twist.wz.abs() > 0.35 && prev_wz * twist.wz < 0.0 {
                        rapid_wz_flips += 1;
                    }
                    prev_wz = twist.wz;
                    let side = ctrl.detour_side();
                    if side != 0 && prev_side != 0 && side != prev_side {
                        side_flips += 1;
                    }
                    if side != 0 {
                        prev_side = side;
                    }
                    let (sy, cy) = yaw.sin_cos();
                    pos[0] += (cy * twist.vx - sy * twist.vy) * dt;
                    pos[1] += (sy * twist.vx + cy * twist.vy) * dt;
                    yaw = normalize_angle(yaw + twist.wz * dt);
                    vel = twist;
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    vel = LtNavTwist::default();
                }
            }
            let (sy, cy) = yaw.sin_cos();
            let d_front = (pos[0] + 0.20 * cy - ax).hypot(pos[1] + 0.20 * sy - actor_y0);
            let d_rear = (pos[0] - 0.20 * cy - ax).hypot(pos[1] - 0.20 * sy - actor_y0);
            min_clr = min_clr.min(d_front.min(d_rear) - (0.23 + actor_r));
            assert!(
                pos[1].abs() < 1.20 - 0.18,
                "wall contact at y={:.3} (actor_y0={actor_y0})",
                pos[1]
            );
        }
        assert!(reached, "head-on stress (y0={actor_y0}, vx={actor_vx}) failed to reach goal");
        assert!(
            min_clr > -0.02,
            "actor collision in head-on stress (y0={actor_y0}): min_clr={min_clr:.3}m"
        );
        assert!(
            side_flips <= 2 && rapid_wz_flips == 0,
            "wobble detected (y0={actor_y0}): side_flips={side_flips}, rapid_wz_flips={rapid_wz_flips}"
        );
    }
}

// Stress a 3.2 m corridor pinching to 1.85 m at an oncoming pedestrian encounter, plus
// alternating left/right oncoming actors with 200 ms tracker lag in a 2.0 m corridor.
#[test]
fn pinch_bottleneck_headon_stress() {
    let dt = 0.04;
    let pred_horizon = 1.6;
    let actor_r = 0.22;
    let cfg = Mppi3dConfig { max_speed_mps: 0.75, ..Mppi3dConfig::default() };

    // Case A: 3.2 m hallway pinching to 1.85 m over x in [3.5, 6.0] with an oncoming pedestrian.
    {
        let mut pts = Vec::new();
        for &side in &[1.0_f32, -1.0] {
            push_wall(&mut pts, -1.5, side * 1.60, 3.2, side * 1.60);
            push_wall(&mut pts, 3.2, side * 1.60, 3.6, side * 0.925);
            push_wall(&mut pts, 3.6, side * 0.925, 6.0, side * 0.925);
            push_wall(&mut pts, 6.0, side * 0.925, 6.4, side * 1.60);
            push_wall(&mut pts, 6.4, side * 1.60, 10.5, side * 1.60);
        }
        let path = [[0.0, 0.0, 0.45], [8.5, 0.0, 0.45]];
        let mut ctrl = Mppi3dController::new();
        let mut pos = [0.5, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let mut vel = LtNavTwist::default();
        let mut ax = 6.8_f64;
        let actor_vx = -0.75_f64;
        let mut prev_wz = 0.0_f64;
        let mut rapid_wz_flips = 0usize;
        let mut min_clr = f64::INFINITY;
        let mut reached = false;
        for step in 0..450 {
            let now_s = step as f64 * dt;
            ax += actor_vx * dt;
            let pred = LtScanPrediction {
                start_x: ax,
                start_y: 0.0,
                end_x: ax + actor_vx * pred_horizon,
                end_y: 0.0,
                radius: actor_r + 0.30,
                min_z: 0.0,
                max_z: 1.8,
            };
            let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, vec![pred], pred_horizon);
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            match ctrl.step(pos, yaw, vel, &path, path[1], None, false, now_s, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    if prev_wz.abs() > 0.35 && twist.wz.abs() > 0.35 && prev_wz * twist.wz < 0.0 {
                        rapid_wz_flips += 1;
                    }
                    prev_wz = twist.wz;
                    let (sy, cy) = yaw.sin_cos();
                    pos[0] += (cy * twist.vx - sy * twist.vy) * dt;
                    pos[1] += (sy * twist.vx + cy * twist.vy) * dt;
                    yaw = normalize_angle(yaw + twist.wz * dt);
                    vel = twist;
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    vel = LtNavTwist::default();
                }
            }
            let (sy, cy) = yaw.sin_cos();
            let d_front = (pos[0] + 0.20 * cy - ax).hypot(pos[1] + 0.20 * sy);
            let d_rear = (pos[0] - 0.20 * cy - ax).hypot(pos[1] - 0.20 * sy);
            min_clr = min_clr.min(d_front.min(d_rear) - (0.23 + actor_r));
        }
        assert!(reached, "pinch bottleneck head-on failed to reach goal (ended x={:.2})", pos[0]);
        assert!(min_clr > -0.02, "pinch bottleneck collision: min_clr={min_clr:.3}m");
        assert_eq!(rapid_wz_flips, 0, "pinch bottleneck rapid wz flips={rapid_wz_flips}");
    }

    // Case B: Alternating left/right oncoming pedestrians in a 2.0 m corridor with 200 ms tracker lag.
    {
        let mut pts = Vec::new();
        push_wall(&mut pts, -1.5, 1.00, 11.5, 1.00);
        push_wall(&mut pts, -1.5, -1.00, 11.5, -1.00);
        let path = [[0.0, 0.0, 0.45], [9.5, 0.0, 0.45]];
        let mut ctrl = Mppi3dController::new();
        let mut pos = [0.5, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let mut vel = LtNavTwist::default();
        let mut actors = [(4.2_f64, 0.36_f64, -0.70_f64), (7.6, -0.36, -0.70)];
        let lag_s = 0.20;
        let mut prev_wz = 0.0_f64;
        let mut rapid_wz_flips = 0usize;
        let mut min_clr = f64::INFINITY;
        let mut reached = false;
        for step in 0..500 {
            let now_s = step as f64 * dt;
            for a in &mut actors {
                a.0 += a.2 * dt;
            }
            let preds: Vec<LtScanPrediction> = actors
                .iter()
                .map(|&(ax, ay, vx)| {
                    let obs_x = ax - vx * lag_s;
                    LtScanPrediction {
                        start_x: obs_x,
                        start_y: ay,
                        end_x: obs_x + vx * pred_horizon,
                        end_y: ay,
                        radius: actor_r + 0.30,
                        min_z: 0.0,
                        max_z: 1.8,
                    }
                })
                .collect();
            let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, preds, pred_horizon);
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            match ctrl.step(pos, yaw, vel, &path, path[1], None, false, now_s, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    if prev_wz.abs() > 0.35 && twist.wz.abs() > 0.35 && prev_wz * twist.wz < 0.0 {
                        rapid_wz_flips += 1;
                    }
                    prev_wz = twist.wz;
                    let (sy, cy) = yaw.sin_cos();
                    pos[0] += (cy * twist.vx - sy * twist.vy) * dt;
                    pos[1] += (sy * twist.vx + cy * twist.vy) * dt;
                    yaw = normalize_angle(yaw + twist.wz * dt);
                    vel = twist;
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    vel = LtNavTwist::default();
                }
            }
            let (sy, cy) = yaw.sin_cos();
            for &(ax, ay, _) in &actors {
                let d_front = (pos[0] + 0.20 * cy - ax).hypot(pos[1] + 0.20 * sy - ay);
                let d_rear = (pos[0] - 0.20 * cy - ax).hypot(pos[1] - 0.20 * sy - ay);
                min_clr = min_clr.min(d_front.min(d_rear) - (0.23 + actor_r));
            }
            assert!(pos[1].abs() < 1.00 - 0.18, "corridor wall contact y={:.3}", pos[1]);
        }
        assert!(reached, "alternating crowd with 200ms lag failed to reach goal (x={:.2})", pos[0]);
        assert!(min_clr > -0.02, "alternating crowd collision: min_clr={min_clr:.3}m");
        assert_eq!(rapid_wz_flips, 0, "alternating crowd rapid wz flips={rapid_wz_flips}");
    }
}

// Verify unobserved-support caution: MPPI prefers observed ground over an equal-length
// unobserved void (both left and right mirrors + batch4/scalar parity), slows before blind
// entry into deep unobserved voids, and still launches smoothly from a near-body blind spot.
#[test]
fn mppi_unobs_void_caution() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let build_layers = |g: &ScanGrid, meas: &[u8], floor_fn: &dyn Fn(f64, f64) -> bool| {
        let (sx_i, sy_i, sz_i) = g.dimensions();
        let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let mut sup = vec![0u8; bytes];
        let obs = meas.to_vec();
        let kf = vec![0u8; bytes];
        let aabb_min = g.aabb_min();
        let res = g.resolution();
        let iz0 = ((0.0 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        for ix in 0..sx {
            let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
            for iy in 0..sy {
                let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
                if floor_fn(wx, wy) {
                    let lin = iz0 * plane + iy * sx + ix;
                    sup[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        (sup, obs, kf, sup_cols, obs_cols)
    };

    let ref_path = [[0.0, 0.0, 0.45], [3.4, 0.0, 0.45]];
    let goal = [3.4, 0.0, 0.45];
    let cfg = Mppi3dConfig { max_speed_mps: 0.85, ..Mppi3dConfig::default() };

    // 1. Symmetric obstacle split: observed ground on `obs_side` vs equal-length unobserved void.
    let mut split_pts = Vec::new();
    push_wall(&mut split_pts, -0.5, 2.0, 4.0, 2.0);
    push_wall(&mut split_pts, -0.5, -2.0, 4.0, -2.0);
    push_wall(&mut split_pts, 1.65, -0.15, 1.95, -0.15);
    push_wall(&mut split_pts, 1.65, 0.15, 1.95, 0.15);
    push_wall(&mut split_pts, 1.65, -0.15, 1.65, 0.15);
    push_wall(&mut split_pts, 1.95, -0.15, 1.95, 0.15);

    for obs_side in [1.0_f64, -1.0] {
        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (g0, inf, meas, mut esdf) = build_scene(&split_pts, pos, yaw, Vec::new(), 0.0);
        let mut g = g0.with_body_profile(BodyProfile3d::default());
        let (sup, obs, kf, sup_cols, obs_cols) =
            build_layers(&g, &meas, &|wx, wy| wx <= 0.60 || wy * obs_side >= 0.0);

        let mut ctrl = Mppi3dController::new();
        let mut vel = LtNavTwist { vx: 0.65, vy: 0.0, wz: 0.0 };
        ctrl.sync_last_cmd(vel);
        let dt = 0.02;
        for tick in 1..=70 {
            g.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = g
                .view(ScanBitmaps { inflated: &inf, measured: &meas })
                .with_surface_layers(&sup, &obs, &kf)
                .with_surface_layer_cols(&sup_cols, &obs_cols);
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, tick as f64 * dt, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Command { twist, .. } => {
                    advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.10, 0.35);
                }
                other => panic!("unexpected outcome on split scene (obs_side={obs_side}): {other:?}"),
            }
        }
        assert!(
            pos[1] * obs_side > 0.25,
            "MPPI must steer onto observed ground (obs_side={obs_side}), ended at pos={pos:?}"
        );
    }

    // 2. Open hall: verify SIMD/scalar parity on half-unobserved terrain and deep-void slowdown.
    let open_pos = [0.0, 0.0, 0.45];
    let mut hall_pts = Vec::new();
    push_wall(&mut hall_pts, -0.5, 2.0, 4.0, 2.0);
    push_wall(&mut hall_pts, -0.5, -2.0, 4.0, -2.0);
    let (og0, oinf, omeas, oesdf) = build_scene(&hall_pts, open_pos, 0.0, Vec::new(), 0.0);
    let og = og0.with_body_profile(BodyProfile3d::default());
    let (sup_half, obs_half, kf_half, sc_half, oc_half) =
        build_layers(&og, &omeas, &|wx, wy| wx <= 0.60 || wy >= 0.0);
    {
        let v_half = og
            .view(ScanBitmaps { inflated: &oinf, measured: &omeas })
            .with_surface_layers(&sup_half, &obs_half, &kf_half)
            .with_surface_layer_cols(&sc_half, &oc_half);
        let mut c0 = Mppi3dController::new();
        let (s0, _) = c0.extract_local_reference(open_pos, &ref_path, goal);
        let mut ctx = make_rollout_ctx(&c0, &v_half, &oesdf, open_pos, 0.0, s0, goal, oesdf.distance_m(open_pos) as f64);
        ctx.flat_plane = oesdf.flat_plane(open_pos);
        let s_obs = [[0.75, 0.0, 0.45]; HORIZON_STEPS];
        let s_void = [[0.75, 0.0, -0.45]; HORIZON_STEPS];
        let s_mid = [[0.45, 0.0, 0.30]; HORIZON_STEPS];
        let s_slow = [[0.35, 0.0, -0.30]; HORIZON_STEPS];
        let seqs = [&s_obs, &s_void, &s_mid, &s_slow];
        let batch = c0.eval_batch4_3d(seqs, &ctx, f64::INFINITY);
        for (i, seq) in seqs.iter().enumerate() {
            let sc = c0.evaluate_rollout_impl::<false, false, false, false>(
                seq, &ctx, f64::INFINITY,
            );
            assert_eq!(batch[i].feasible, sc.feasible, "lane {i} feasible mismatch");
            if sc.feasible {
                assert!((batch[i].cost - sc.cost).abs() < 1e-6, "lane {i} cost mismatch");
            }
        }
        assert!(batch[0].feasible && batch[1].feasible);
        assert_eq!(batch[0].unobs_cost, 0.0);
        assert!(
            batch[1].unobs_cost > 0.0 && batch[1].cost > batch[0].cost + 1.0,
            "unobserved arc must stay feasible with DimOS soft unseen cost: obs={:.2} void={:.2} unobs={:.2}",
            batch[0].cost, batch[1].cost, batch[1].unobs_cost
        );
        let ex_void = c0.eval_exact(&s_void, &ctx, false, false);
        assert!(ex_void.feasible && ex_void.unobs_cost > 0.0);
        // Short <= 0.35 m unobserved gap (front axle crosses [1.75, 2.05] at x in [1.35, 1.65],
        // past the 1.50 m near-field 2-wheel window) that re-grounds onto Supported remains
        // feasible with positive unobserved cost and exact SIMD/scalar parity.
        let (sup_gap, obs_gap, kf_gap, sc_gap, oc_gap) =
            build_layers(&og, &omeas, &|wx, _| !(1.75..=2.05).contains(&wx));
        let v_gap = og
            .view(ScanBitmaps { inflated: &oinf, measured: &omeas })
            .with_surface_layers(&sup_gap, &obs_gap, &kf_gap)
            .with_surface_layer_cols(&sc_gap, &oc_gap);
        let mut ctx_gap = make_rollout_ctx(
            &c0, &v_gap, &oesdf, open_pos, 0.0, s0, goal, oesdf.distance_m(open_pos) as f64,
        );
        ctx_gap.flat_plane = oesdf.flat_plane(open_pos);
        ctx_gap.init_exec_u = [0.95, 0.0, 0.0];
        let s_fwd = [[0.95, 0.0, 0.0]; HORIZON_STEPS];
        let gap_batch = c0.eval_batch4_3d([&s_fwd, &s_fwd, &s_obs, &s_mid], &ctx_gap, f64::INFINITY);
        let gap_sc = c0.evaluate_rollout_impl::<false, false, false, false>(
            &s_fwd, &ctx_gap, f64::INFINITY,
        );
        assert!(gap_batch[0].feasible && gap_sc.feasible);
        assert!((gap_batch[0].cost - gap_sc.cost).abs() < 1e-6);
        assert!(gap_batch[0].unobs_cost > 0.0);
    }
    let (sup_full, obs_full, kf_full, sc_full, oc_full) = build_layers(&og, &omeas, &|_, _| true);
    let (sup_void, obs_void, kf_void, sc_void, oc_void) =
        build_layers(&og, &omeas, &|wx, _| wx <= 0.20);
    let v_full = og
        .view(ScanBitmaps { inflated: &oinf, measured: &omeas })
        .with_surface_layers(&sup_full, &obs_full, &kf_full)
        .with_surface_layer_cols(&sc_full, &oc_full);
    let v_void = og
        .view(ScanBitmaps { inflated: &oinf, measured: &omeas })
        .with_surface_layers(&sup_void, &obs_void, &kf_void)
        .with_surface_layer_cols(&sc_void, &oc_void);

    let run_cruise = |view: &ScanGridView<'_>| -> f64 {
        let mut ctrl = Mppi3dController::new();
        let mut vel = LtNavTwist { vx: 0.80, vy: 0.0, wz: 0.0 };
        ctrl.sync_last_cmd(vel);
        for tick in 1..=20 {
            match ctrl.step(open_pos, 0.0, vel, &ref_path, goal, None, false, tick as f64 * 0.02, &cfg, view, &oesdf) {
                Mppi3dStepOutcome::Command { twist, .. } => vel = twist,
                other => panic!("unexpected cruise outcome: {other:?}"),
            }
        }
        vel.vx
    };
    let vx_full = run_cruise(&v_full);
    let vx_void = run_cruise(&v_void);
    assert!(
        vx_full > 0.72 && vx_void < 0.56 && vx_void < vx_full - 0.18,
        "deep unobserved void must slow blind entry: vx_full={vx_full:.3}, vx_void={vx_void:.3}"
    );

    // 3. Near-body LiDAR blind spot (r < 0.70 m unobserved) still launches smoothly from rest.
    let (sup_bl, obs_bl, kf_bl, sc_bl, oc_bl) =
        build_layers(&og, &omeas, &|wx, wy| wx.hypot(wy) >= 0.70);
    let mut bg = og;
    let mut bpos = open_pos;
    let mut byaw = 0.0_f64;
    let mut bvel = LtNavTwist::default();
    let mut bctrl = Mppi3dController::new();
    let mut besdf = oesdf;
    for tick in 1..=20 {
        bg.update_dynamic_state(bpos, byaw, true, 0.0, 0.0, &[]);
        let view = bg
            .view(ScanBitmaps { inflated: &oinf, measured: &omeas })
            .with_surface_layers(&sup_bl, &obs_bl, &kf_bl)
            .with_surface_layer_cols(&sc_bl, &oc_bl);
        besdf.update_if_needed(&view, bpos, 1, 0);
        match bctrl.step(bpos, byaw, bvel, &ref_path, goal, None, false, tick as f64 * 0.02, &cfg, &view, &besdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut bpos, &mut byaw, &mut bvel, twist, 0.02, 0.10, 0.35);
            }
            other => panic!("near-body blind spot launch must not block at tick {tick}: {other:?}"),
        }
    }
    assert!(
        bvel.vx > 0.25 && bpos[0] > 0.05,
        "near-body blind spot should launch smoothly: vx={:.3} x={:.3}",
        bvel.vx, bpos[0]
    );
}

// Steep 30 deg wet gravel (ATEC T3_wet30: v_meas/v_cmd = 0.04) triggers longitudinal
// traction-stall backoff, forward speed reduction, and oblique switchback preference while
// dry 30 deg climbing stays full speed and SIMD batch4 matches scalar rollout parity.
#[test]
fn steep_wet_traction_stall() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let slope = 30.0_f64.to_radians().tan();
    let support_h = BodyProfile3d::default().support_height_m;
    let floor_z = |x: f64| (x * slope).max(0.0);
    let mut ref_path = Vec::new();
    for i in 0..=36 {
        let x = i as f64 * 0.10;
        ref_path.push([x, 0.0, floor_z(x) + support_h]);
    }
    let goal = *ref_path.last().unwrap();
    let start_pos = [1.0, 0.0, floor_z(1.0) + support_h];

    let mut spec = SceneSpec::default();
    spec.lm.size_z = 96;
    let (g0, inf, meas, esdf) = build_scene_spec(
        &spec,
        &[],
        [1.5, 0.0, floor_z(1.5) + support_h],
        start_pos,
        0.0,
        Vec::new(),
        Vec::new(),
        0.0,
    );
    let g = g0.with_body_profile(BodyProfile3d::default());
    let (sx_i, sy_i, sz_i) = g.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let nbytes = (plane * sz).div_ceil(8);
    let mut sup = vec![0u8; nbytes];
    let obs = vec![0u8; nbytes];
    let kf = vec![0u8; nbytes];
    let min_xyz = g.aabb_min();
    let res = g.resolution();
    for ix in 0..sx {
        let wx = min_xyz[0] + (ix as f64 + 0.5) * res;
        let iz = ((floor_z(wx) - min_xyz[2]) / res).floor() as isize;
        if (0..sz as isize).contains(&iz) {
            for iy in 0..sy {
                let lin = (iz as usize) * plane + iy * sx + ix;
                sup[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
    let view = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols);

    let cfg = Mppi3dConfig::default();
    let dt = 0.02;

    // 1. Dry 30 deg climb (measured speed tracks command): zero backoff and full climb speed.
    let mut dry_ctrl = Mppi3dController::new();
    let mut dry_vel = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    dry_ctrl.sync_last_cmd(dry_vel);
    let mut dry_cmd = dry_vel;
    for tick in 1..=50 {
        let out = dry_ctrl.step(
            start_pos, 0.0, dry_vel, &ref_path, goal, None, false, tick as f64 * dt, &cfg, &view, &esdf,
        );
        match out {
            Mppi3dStepOutcome::Command { twist, .. } => {
                dry_cmd = twist;
                dry_vel = twist;
            }
            other => panic!("dry 30 deg climb blocked at tick {tick}: {other:?}"),
        }
    }
    assert!(
        dry_cmd.vx >= 0.42 && dry_cmd.wz.abs() < 0.08,
        "dry 30 deg climb must maintain crisp straight climb: {dry_cmd:?}"
    );

    // 2. Slow 30 deg climb (quadruped stair gait hesitation) must stay straight without injecting
    //    oblique switchback twisting, and SIMD eval_batch4_3d must match scalar rollout parity.
    let mut slow_ctrl = Mppi3dController::new();
    let seed_v = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
    slow_ctrl.sync_last_cmd(seed_v);
    let mut slow_cmd = seed_v;
    let mut slow_yaw = 0.0_f64;
    for tick in 1..=65 {
        let t = tick as f64 * dt;
        let slip_meas = LtNavTwist { vx: 0.05, vy: 0.0, wz: slow_cmd.wz };
        let out = slow_ctrl.step(
            start_pos, slow_yaw, slip_meas, &ref_path, goal, None, false, t, &cfg, &view, &esdf,
        );
        match out {
            Mppi3dStepOutcome::Command { twist, .. } => {
                slow_cmd = twist;
                slow_yaw = normalize_angle(slow_yaw + twist.wz * dt);
            }
            other => panic!("slow 30 deg climb unexpectedly blocked at tick {tick}: {other:?}"),
        }
    }
    assert!(
        slow_cmd.vx >= 0.25 && slow_yaw.abs() < 0.12,
        "slow steep climb must stay straight without oblique switchback twist: yaw={slow_yaw:.3} cmd={slow_cmd:?}"
    );

    let mut c0 = Mppi3dController::new();
    let (s0, _) = c0.extract_local_reference(start_pos, &ref_path, goal);
    let mut ctx = make_rollout_ctx(
        &c0, &view, &esdf, start_pos, 0.0, s0, goal, esdf.distance_m(start_pos) as f64,
    );
    ctx.cross_w = 5.0;
    ctx.v_max = 0.50;
    let q0 = [[0.24, 0.0, 0.0]; HORIZON_STEPS];
    let q1 = [[0.20, 0.21, 0.55]; HORIZON_STEPS];
    let q2 = [[0.20, -0.21, -0.55]; HORIZON_STEPS];
    let q3 = [[0.18, 0.0, 0.40]; HORIZON_STEPS];
    let seqs = [&q0, &q1, &q2, &q3];
    let batch = c0.eval_batch4_3d(seqs, &ctx, f64::INFINITY);
    for (i, seq) in seqs.iter().enumerate() {
        let sc = c0.evaluate_rollout_impl::<false, false, false, false>(
            seq, &ctx, f64::INFINITY,
        );
        assert_eq!(batch[i].feasible, sc.feasible, "climb parity lane {i} feasible mismatch");
        if sc.feasible {
            assert!(
                (batch[i].cost - sc.cost).abs() < 1e-6,
                "climb parity lane {i} cost mismatch: batch={} scalar={}",
                batch[i].cost, sc.cost
            );
        }
    }
}

// Confirmed drop-off cliffs (known_free rays piercing below floor -> SupportQuery::Blocked)
// must hard-stop before the edge, while purely unobserved shadows use DimOS soft unseen_cost
// (steering onto observed ground when available and creeping cautiously when walled).
#[test]
fn mppi_moving_blocks_unobs_cliff() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let build_layers = |g: &ScanGrid,
                        meas: &[u8],
                        floor_fn: &dyn Fn(f64, f64) -> bool,
                        dropoff_kf: bool| {
        let (sx_i, sy_i, sz_i) = g.dimensions();
        let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
        let plane = sx * sy;
        let bytes = (plane * sz).div_ceil(8);
        let mut sup = vec![0u8; bytes];
        let obs = meas.to_vec();
        let mut kf = vec![0u8; bytes];
        let aabb_min = g.aabb_min();
        let res = g.resolution();
        let iz0 = ((0.0 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        for ix in 0..sx {
            let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
            for iy in 0..sy {
                let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
                if floor_fn(wx, wy) {
                    let lin = iz0 * plane + iy * sx + ix;
                    sup[lin >> 3] |= 1u8 << (lin & 7);
                } else if dropoff_kf {
                    for iz in 0..iz0.saturating_sub(4) {
                        let lin = iz * plane + iy * sx + ix;
                        kf[lin >> 3] |= 1u8 << (lin & 7);
                    }
                }
            }
        }
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
        (sup, obs, kf, sup_cols, obs_cols)
    };

    let ref_path = [[0.0, 0.0, 0.45], [3.4, 0.0, 0.45]];
    let goal = [3.4, 0.0, 0.45];
    let cfg = Mppi3dConfig { max_speed_mps: 0.85, ..Mppi3dConfig::default() };

    let mut hall_pts = Vec::new();
    push_wall(&mut hall_pts, -1.0, 2.0, 4.0, 2.0);
    push_wall(&mut hall_pts, -1.0, -2.0, 4.0, -2.0);

    // Case A: Confirmed wall-to-wall cliff drop-off (known_free rays below floor for wx > 0.45)
    // must hard-reject forward marching and brake/stop before the edge.
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let mut spec = SceneSpec::default();
    spec.lm.size_z = 48;
    let (g0, inf, meas, mut esdf) = build_scene_spec(
        &spec, &hall_pts, [1.0, 0.0, 0.45], pos, yaw, Vec::new(), Vec::new(), 0.0,
    );
    let mut g = g0.with_body_profile(BodyProfile3d::default());
    let (sup, obs, kf, sc, oc) = build_layers(&g, &meas, &|wx, _| wx <= 0.45, true);

    {
        let view = g
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sc, &oc);
        let mut c = Mppi3dController::new();
        let (s0, _) = c.extract_local_reference([0.0, 0.0, 0.45], &ref_path, goal);
        let mut ctx = make_rollout_ctx(
            &c, &view, &esdf, [0.0, 0.0, 0.45], 0.0, s0, goal, esdf.distance_m([0.0, 0.0, 0.45]) as f64,
        );
        ctx.init_exec_u = [0.40, 0.0, 0.0];
        let march_40 = [[0.40, 0.0, 0.0]; HORIZON_STEPS];
        let creep_20 = [[0.20, 0.0, 0.0]; HORIZON_STEPS];
        let brake = [[0.0, 0.0, 0.0]; HORIZON_STEPS];
        assert!(!c.eval_exact(&march_40, &ctx, false, false).feasible);
        assert!(!c.eval_exact(&creep_20, &ctx, false, false).feasible);
        assert!(c.eval_exact(&brake, &ctx, false, false).feasible);
    }

    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist { vx: 0.40, vy: 0.0, wz: 0.0 };
    ctrl.sync_last_cmd(vel);
    let dt = 0.02;
    let mut blocked_or_stopped = false;
    for tick in 1..=160 {
        g.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = g
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sc, &oc);
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, tick as f64 * dt, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, dt, 0.10, 0.35);
            }
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_or_stopped = true;
                advance_pose(&mut pos, &mut yaw, &mut vel, LtNavTwist::default(), dt, 0.10, 0.35);
            }
            Mppi3dStepOutcome::Reached => panic!("must never reach goal across confirmed cliff"),
        }
        assert!(
            pos[0] < 0.65,
            "robot marched over confirmed cliff at tick {tick}: pos={pos:?} vel={vel:?}"
        );
    }
    assert!(
        blocked_or_stopped || vel.vx < 0.05 || yaw.abs() > 0.60,
        "robot must brake/stop or turn away from cliff: pos={pos:?} yaw={yaw:.2} vel={vel:?}"
    );

    // Case B: Unobserved void ahead on centerline & right (wx > 0.10 && wy < 0.25, kf == 0), with
    // observed ground on the left (wy >= 0.25) — DimOS soft unseen_cost steers onto observed left.
    let mut pos_b = [0.0, 0.0, 0.45];
    let mut yaw_b = 0.0_f64;
    let (gb0, inf_b, meas_b, mut esdf_b) = build_scene(&hall_pts, pos_b, yaw_b, Vec::new(), 0.0);
    let mut gb = gb0.with_body_profile(BodyProfile3d::default());
    let (sup_b, obs_b, kf_b, sc_b, oc_b) =
        build_layers(&gb, &meas_b, &|wx, wy| wx <= 0.10 || wy >= 0.25, false);
    let mut ctrl_b = Mppi3dController::new();
    let mut vel_b = LtNavTwist { vx: 0.40, vy: 0.0, wz: 0.0 };
    ctrl_b.sync_last_cmd(vel_b);
    for tick in 1..=100 {
        gb.update_dynamic_state(pos_b, yaw_b, true, 0.0, 0.0, &[]);
        let view = gb
            .view(ScanBitmaps { inflated: &inf_b, measured: &meas_b })
            .with_surface_layers(&sup_b, &obs_b, &kf_b)
            .with_surface_layer_cols(&sc_b, &oc_b);
        esdf_b.update_if_needed(&view, pos_b, 1, 0);
        match ctrl_b.step(pos_b, yaw_b, vel_b, &ref_path, goal, None, false, tick as f64 * dt, &cfg, &view, &esdf_b) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut pos_b, &mut yaw_b, &mut vel_b, twist, dt, 0.10, 0.35);
            }
            Mppi3dStepOutcome::Blocked(_) => {
                advance_pose(&mut pos_b, &mut yaw_b, &mut vel_b, LtNavTwist::default(), dt, 0.10, 0.35);
            }
            Mppi3dStepOutcome::Reached => break,
        }
        assert!(
            !(pos_b[0] > 0.65 && pos_b[1] < 0.05),
            "robot marched into right-hand cliff at tick {tick}: pos={pos_b:?} vel={vel_b:?}"
        );
    }
    assert!(
        pos_b[1] > 0.30 || pos_b[0] < 0.60,
        "robot must turn onto observed left ground or stop before cliff: pos={pos_b:?}"
    );
}

// Codex P2-02: Mixed-flat/3D batch in eval_batch4_3d must dispatch flat vs 3D ESDF per lane
// so a flat lane's cost and feasibility never depend on sibling lanes climbing a step.
#[test]
fn batch4_mixed_flat_3d_parity() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let support_h = BodyProfile3d::default().support_height_m;
    // LocalEsdf3d has 0.10 m z-centers at ..., 0.35, 0.45, 0.55, ...; pos.z=0.45 sits exactly on
    // slice z0=0.45 so flat_plane(pos) is Some even when z0 and z1=0.55 have distinct obstacles.
    let pos = [0.5, 0.0, 0.45];
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 1.35, 4.5, 1.35);
    push_wall(&mut pts, -0.5, -1.35, 4.5, -1.35);
    // Overhanging beam on +y at z = 1.33 m: above z0=0.45's band [0.25, 1.25] (invisible on
    // flat_plane -> c0 large), but inside z1=0.55's band [0.35, 1.35] (c1 small), so 3D ESDF at
    // flat_base_z=0.462 (tz=0.12) yields lin.min(c0) < c0 = d_flat.
    for ix in 0..=28 {
        let x = 1.05 + ix as f32 * 0.04;
        pts.extend_from_slice(&[x, 0.48, 1.33, 0.0]);
        pts.extend_from_slice(&[x, 0.58, 1.33, 0.0]);
    }
    let mut spec = SceneSpec::default();
    spec.lm.inflate_z_min_m = -0.02;
    spec.lm.inflate_z_max_m = 0.02;
    let (g0, inf, meas, esdf) =
        build_scene_spec(&spec, &pts, pos, pos, 0.0, Vec::new(), Vec::new(), 0.0);
    let g = g0.with_body_profile(BodyProfile3d::default());
    let (sx_i, sy_i, sz_i) = g.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let mut sup = vec![0u8; bytes];
    let obs = meas.clone();
    let kf = vec![0u8; bytes];
    let aabb_min = g.aabb_min();
    let res = g.resolution();
    let iz_for = |fz: f64| ((fz - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
    let iz_flat = iz_for(0.0);                 // base_z ~ 0.462 -> |0.462 - 0.50| = 0.038 <= 0.04 (flat)
    let iz_step = (iz_flat + 3).min(sz - 1);   // base_z ~ 0.612 -> |0.612 - 0.50| = 0.112 > 0.04 (3D)
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        for iy in 0..sy {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            let iz = if wx >= 0.85 && wy < -0.15 {
                iz_step
            } else {
                iz_flat
            };
            let lin = iz * plane + iy * sx + ix;
            sup[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sc = Vec::new();
    let mut oc = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sc);
    build_z_cols_u128(&obs, sx, sy, sz, &mut oc);
    let view = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sc, &oc);

    // Sanity check: confirm +y curb actually makes flat vs 3D ESDF differ at flat-lane base_z.
    let fp = esdf.flat_plane(pos).expect("flat plane");
    let flat_base_z = aabb_min[2] + (iz_flat as f64 + 0.5) * res + support_h;
    assert!((flat_base_z - pos[2]).abs() <= 0.04);
    let d_flat = fp.twin_cylinder_local((1.55 - pos[0]) as f32, 0.25, 0.17, 0.0);
    let d_3d = esdf.twin_cylinder_distance_pitched([1.55, 0.25, flat_base_z], 1.0, 0.0, 0.17, 0.0);
    assert!(
        (d_flat - d_3d).abs() > 1e-3,
        "test scene must separate flat vs 3D ESDF: d_flat={d_flat} d_3d={d_3d}"
    );

    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, pos[2]], [2.0, 0.0, pos[2]], [4.0, 0.0, pos[2]]];
    let goal = [4.0, 0.0, pos[2]];
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_path, goal);
    let mut ctx = make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, goal, esdf.distance_m(pos) as f64);
    ctx.flat_plane = Some(fp);
    ctx.flat_occ_plane = None;

    let lane_flat_arc = [[0.65, 0.16, 0.12]; HORIZON_STEPS]; // stays on +y (slight rise, flat slice)
    let lane_step_arc = [[0.65, -0.22, -0.20]; HORIZON_STEPS]; // climbs -y +0.15 m step (3D ESDF)
    let lane_flat_alt = [[0.55, 0.14, 0.08]; HORIZON_STEPS];
    let lane_step_alt = [[0.50, -0.20, -0.25]; HORIZON_STEPS];

    let pure_flat = ctrl.eval_batch4_3d(
        [&lane_flat_arc, &lane_flat_arc, &lane_flat_alt, &lane_flat_alt],
        &ctx,
        f64::INFINITY,
    );
    let mixed = ctrl.eval_batch4_3d(
        [&lane_flat_arc, &lane_step_arc, &lane_flat_alt, &lane_step_alt],
        &ctx,
        f64::INFINITY,
    );

    assert_eq!(pure_flat[0].feasible, mixed[0].feasible);
    assert!(mixed[0].feasible && mixed[1].feasible);
    assert!(
        (pure_flat[0].cost - mixed[0].cost).abs() < 1e-12,
        "flat lane cost changed when batched with 3D sibling: pure={} mixed={}",
        pure_flat[0].cost, mixed[0].cost
    );
    for (i, seq) in [&lane_flat_arc, &lane_step_arc, &lane_flat_alt, &lane_step_alt].iter().enumerate() {
        let sc_ev = ctrl.evaluate_rollout_impl::<false, false, false, false>(
            seq, &ctx, f64::INFINITY,
        );
        assert_eq!(mixed[i].feasible, sc_ev.feasible, "mixed lane {i} feasible mismatch");
        if sc_ev.feasible {
            assert!(
                (mixed[i].cost - sc_ev.cost).abs() < 1e-6,
                "mixed lane {i} cost mismatch: batch={} scalar={}",
                mixed[i].cost, sc_ev.cost
            );
        }
    }
}

// eval_cached_pred soft-zone penalty must increase monotonically toward hard_r
// without cost inversion across hard_r.
#[test]
fn dyn_cost_monotonic() {
    let dummy_brake = [[0.0_f64; 2]; 2];
    let pred = LtScanPrediction {
        start_x: 0.0, start_y: 0.0, end_x: 0.0, end_y: 0.0,
        radius: 0.70, min_z: -0.5, max_z: 1.8,
    };
    let (pg, pi, pm, _) = build_scene(&[], [0.0, 0.0, 0.45], 0.0, vec![pred], 1.6);
    let pview = pg.view(ScanBitmaps { inflated: &pi, measured: &pm });
    let mut c = Mppi3dController::new();
    c.prepare_pred_cache(&pview, [0.0, 0.0, 0.45], 1.0, 0.0, 0.0, 0.15, 0.0);
    assert_eq!(c.pred_cache_len, 1);
    let p = &c.pred_cache[0];
    let eval_at = |dist: f64| -> f64 {
        let x = -dist;
        let mut max_pen = 0.0;
        rollout::eval_cached_pred::<false>(
            p, 11, x, 0.0, x, 0.0, x, 0.0, x, 0.0, x, 0.0,
            true, true, true, true, 0.0, &dummy_brake, &dummy_brake, &mut max_pen,
        )
        .expect("t=11 must evaluate soft cost")
    };
    let c_in = eval_at(p.hard_r - 1e-4);
    let c_edge = eval_at(p.hard_r);
    let c_out = eval_at(p.hard_r + 1e-4);
    let c_near = eval_at(p.near_r);
    let c_buf = eval_at(p.dyn_buf - 1e-4);
    let c_clear = eval_at(p.dyn_buf + 0.05);
    assert!(
        c_in >= c_edge && c_edge > c_out && c_out > c_near && c_near > c_buf && c_buf > c_clear,
        "non-monotonic dyn cost: in={c_in:.4} edge={c_edge:.4} out={c_out:.4} near={c_near:.4} buf={c_buf:.4} clear={c_clear:.4}"
    );
    assert!(
        c_out < 140.0 * HORIZON_DT_S && c_edge >= 140.0 * HORIZON_DT_S - 1e-9,
        "cost inversion across hard_r: out={c_out:.4} edge={c_edge:.4}"
    );
}

// DimOS soft-unseen vs confirmed-cliff contract when support_bits is all-zero:
// 1) Purely unobserved ground (kf == 0) stays feasible with soft unseen cost + speed cap
//    (exact batch4/scalar parity) instead of deadlocking over sparse asphalt / Z drift.
// 2) Confirmed drop-off void (known_free rays below floor ahead) strictly hard-rejects
//    forward marching and brakes/stops cleanly in closed loop.
#[test]
fn mppi_zero_sup_blocks_forward() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let pos = [0.0, 0.0, 0.45];
    let ref_path = [[0.0, 0.0, 0.45], [3.2, 0.0, 0.45]];
    let goal = [3.2, 0.0, 0.45];
    let cfg = Mppi3dConfig { max_speed_mps: 0.85, ..Mppi3dConfig::default() };

    let mut wall_pts = Vec::new();
    push_wall(&mut wall_pts, -1.0, 2.0, 4.0, 2.0);
    push_wall(&mut wall_pts, -1.0, -2.0, 4.0, -2.0);

    let mut spec = SceneSpec::default();
    spec.lm.size_z = 48;
    let (g0, inf, meas, mut esdf) = build_scene_spec(
        &spec, &wall_pts, [1.0, 0.0, 0.45], pos, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let mut g = g0.with_body_profile(BodyProfile3d::default());
    let (sx_i, sy_i, sz_i) = g.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (sx * sy * sz).div_ceil(8);
    let sup = vec![0u8; bytes]; // All-zero support: bfs_reached == 0
    let obs = meas.clone();
    let kf_empty = vec![0u8; bytes];
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    // Part 1: Purely unobserved (kf == 0) applies soft unseen cost + speed cap with batch4 parity.
    {
        let view = g
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf_empty)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        assert!(view.has_surface_layers());
        esdf.rebuild(&view, pos, 2, 0);
        let mut c = Mppi3dController::new();
        let (s0, _) = c.extract_local_reference(pos, &ref_path, goal);
        let ctx = make_rollout_ctx(&c, &view, &esdf, pos, 0.0, s0, goal, esdf.distance_m(pos) as f64);
        let march_40 = [[0.40, 0.0, 0.0]; HORIZON_STEPS];
        let fast_80 = [[0.80, 0.0, 0.0]; HORIZON_STEPS];
        let ev_40 = c.eval_exact(&march_40, &ctx, false, false);
        let ev_80 = c.eval_exact(&fast_80, &ctx, false, false);
        assert!(ev_40.feasible && ev_40.unobs_cost > 0.0, "pure unobserved must stay feasible with soft cost");
        assert!(ev_80.unobs_cost > ev_40.unobs_cost, "overspeed over unobserved ground must incur extra soft cost");
        let batch = c.eval_batch4_3d([&march_40, &fast_80, &march_40, &fast_80], &ctx, f64::INFINITY);
        assert_eq!(batch[0].feasible, ev_40.feasible);
        assert!((batch[0].cost - ev_40.cost).abs() < 1e-6);
        assert!((batch[1].cost - ev_80.cost).abs() < 1e-6);
    }

    // Part 2: Confirmed open drop-off ahead (known_free rays below floor for wx > 0.45) must
    // strictly hard-reject forward marching in scalar/batch4 and stop in closed loop.
    let mut kf_void = vec![0u8; bytes];
    let aabb_min = g.aabb_min();
    let res = g.resolution();
    let iz0 = ((0.0 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        if wx <= 0.45 {
            continue;
        }
        for iy in 0..sy {
            for iz in 0..iz0.saturating_sub(4) {
                let lin = iz * plane + iy * sx + ix;
                kf_void[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
    }
    let view_void = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup, &obs, &kf_void)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    let mut c = Mppi3dController::new();
    let (s0, _) = c.extract_local_reference(pos, &ref_path, goal);
    let mut ctx = make_rollout_ctx(&c, &view_void, &esdf, pos, 0.0, s0, goal, esdf.distance_m(pos) as f64);
    ctx.init_exec_u = [0.35, 0.0, 0.0];
    let march_40 = [[0.40, 0.0, 0.0]; HORIZON_STEPS];
    let creep_20 = [[0.20, 0.0, 0.0]; HORIZON_STEPS];
    let brake = [[0.0, 0.0, 0.0]; HORIZON_STEPS];
    assert!(!c.eval_exact(&march_40, &ctx, false, false).feasible, "0.40 m/s march into confirmed void must be rejected");
    assert!(!c.eval_exact(&creep_20, &ctx, false, false).feasible, "0.20 m/s creep into confirmed void must be rejected");
    assert!(c.eval_exact(&brake, &ctx, false, false).feasible, "pure braking/stop before void must stay feasible");
    let batch = c.eval_batch4_3d([&march_40, &creep_20, &march_40, &brake], &ctx, f64::INFINITY);
    assert!(!batch[0].feasible && !batch[1].feasible);
    assert!(batch[3].feasible, "batch4 pure brake must stay feasible");

    let mut ctrl = Mppi3dController::new();
    let mut cur_pos = pos;
    let mut cur_yaw = 0.0_f64;
    let mut vel = LtNavTwist { vx: 0.35, vy: 0.0, wz: 0.0 };
    ctrl.sync_last_cmd(vel);
    let dt = 0.02;
    for tick in 1..=80 {
        g.update_dynamic_state(cur_pos, cur_yaw, true, 0.0, 0.0, &[]);
        let step_view = g
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf_void)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        match ctrl.step(cur_pos, cur_yaw, vel, &ref_path, goal, None, false, tick as f64 * dt, &cfg, &step_view, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut cur_pos, &mut cur_yaw, &mut vel, twist, dt, 0.10, 0.35);
            }
            Mppi3dStepOutcome::Blocked(_) => {
                advance_pose(&mut cur_pos, &mut cur_yaw, &mut vel, LtNavTwist::default(), dt, 0.10, 0.35);
            }
            Mppi3dStepOutcome::Reached => panic!("must never reach goal over confirmed void"),
        }
        assert!(
            cur_pos[0] < 0.65,
            "robot crept into confirmed void at tick {tick}: pos={cur_pos:?} vel={vel:?}"
        );
    }
    assert!(
        vel.vx < 0.05 || cur_yaw.abs() > 0.60,
        "robot must stop or turn away from confirmed void: pos={cur_pos:?} yaw={cur_yaw:.2} vel={vel:?}"
    );
}

// Bug 7c: eval_batch4_3d must match scalar evaluate_rollout_impl bit-accurately when
// `flat_plane == None && flat_z_slice.is_some()` (e.g. yaw-rotated grid on flat terrain).
#[test]
fn batch4_flat_z_slice_parity() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let pos = [0.0, 0.0, 0.50];
    let spec = SceneSpec::default();
    let mut lm = LocalObstacleMap::new(spec.lm).unwrap();
    let mut pts = Vec::new();
    push_wall(&mut pts, -1.0, 1.8, 3.5, 1.8);
    push_wall(&mut pts, -1.0, -1.8, 3.5, -1.8);
    lm.update([1.0, 0.0, 0.50], &pts);
    let meta = lm.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    lm.pack_inflated(&mut inf);
    lm.pack_measured(&mut meas);

    // Non-zero grid_from_planning_yaw forces `esdf.flat_plane(pos)` -> None while
    // `esdf.z_slice(pos[2])` -> Some(...).
    let mut scfg = build_scan_cfg(&spec, &meta, pos, 0.0, 0.0);
    let g_yaw = 0.35_f64;
    scfg.grid_from_planning_yaw = g_yaw;
    scfg.grid_from_planning_cos = g_yaw.cos();
    scfg.grid_from_planning_sin = g_yaw.sin();
    let g = ScanGrid::from_parts(&scfg, Vec::new(), Vec::new())
        .with_body_profile(BodyProfile3d::default());

    let (sx_i, sy_i, sz_i) = g.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let mut sup = vec![0u8; bytes];
    let obs = meas.clone();
    let kf = vec![0u8; bytes];
    let aabb_min = g.aabb_min();
    let res = g.resolution();
    let support_h = BodyProfile3d::default().support_height_m;
    let iz_flat = (((pos[2] - support_h) - aabb_min[2]) / res)
        .floor()
        .clamp(0.0, (sz - 1) as f64) as usize;
    let iz_step = (iz_flat + 3).min(sz - 1);
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        for iy in 0..sy {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            let iz = if wx >= 0.90 && wy < -0.10 {
                iz_step
            } else {
                iz_flat
            };
            let lin = iz * plane + iy * sx + ix;
            sup[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sc = Vec::new();
    let mut oc = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sc);
    build_z_cols_u128(&obs, sx, sy, sz, &mut oc);
    let view = g
        .view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        })
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sc, &oc);

    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, pos, 2, 0);
    assert!(esdf.flat_plane(pos).is_none(), "rotated grid must yield flat_plane == None");
    let z_slice = esdf.z_slice(pos[2]);

    let mut ctrl = Mppi3dController::new();
    let ref_path = [[0.0, 0.0, pos[2]], [2.0, 0.0, pos[2]], [3.5, 0.0, pos[2]]];
    let goal = [3.5, 0.0, pos[2]];
    let (start_s, _) = ctrl.extract_local_reference(pos, &ref_path, goal);
    let mut ctx = make_rollout_ctx(&ctrl, &view, &esdf, pos, 0.0, start_s, goal, esdf.distance_m(pos) as f64);
    ctx.flat_plane = None;
    ctx.flat_z_slice = Some(z_slice);
    ctx.flat_occ_plane = None;

    let seq0 = [[0.55, 0.0, 0.0]; HORIZON_STEPS];
    let seq1 = [[0.55, 0.14, 0.10]; HORIZON_STEPS];
    let seq2 = [[0.55, -0.18, -0.18]; HORIZON_STEPS];
    let seq3 = [[0.35, -0.10, -0.05]; HORIZON_STEPS];
    let batch = ctrl.eval_batch4_3d([&seq0, &seq1, &seq2, &seq3], &ctx, f64::INFINITY);
    for (i, seq) in [&seq0, &seq1, &seq2, &seq3].iter().enumerate() {
        let scalar = ctrl.evaluate_rollout_impl::<false, false, false, false>(seq, &ctx, f64::INFINITY);
        assert_eq!(batch[i].feasible, scalar.feasible, "lane {i} feasible mismatch");
        if scalar.feasible {
            assert!(
                (batch[i].cost - scalar.cost).abs() < 1e-6,
                "lane {i} cost mismatch: batch={} scalar={}",
                batch[i].cost,
                scalar.cost
            );
        }
    }
}

// Descending stair centerline obstacle triggers lateral bypass over occluded shadows via step(),
// while full-width soft-step curbs step straight over and isolated soft-step boxes detour laterally.
#[test]
fn descending_bypass_soft_curb() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let spec = SceneSpec::default();
    let pos = [0.0, 0.0, 1.00];
    let sh = BodyProfile3d::default().support_height_m;
    let cfg = Mppi3dConfig { support_height_m: sh, ..Mppi3dConfig::default() };

    // Part A: descending stair (slope_sin <= -0.25) with centerline obstacle at x in [0.75, 1.10]
    // and unobserved lateral treads (`sup == 0, kf == 0`) at |y| > 0.35.
    let mut obs_pts = Vec::new();
    let mut ox = 0.75_f32;
    while ox <= 1.10 {
        let mut oy = -0.25_f32;
        while oy <= 0.25 {
            let mut oz = 0.20_f32;
            while oz <= 1.30 {
                obs_pts.extend_from_slice(&[ox, oy, oz, oz]);
                oz += 0.06;
            }
            oy += 0.05;
        }
        ox += 0.05;
    }
    let (gd0, inf_d, meas_d, esdf_d) = build_scene_spec(
        &spec, &obs_pts, [1.0, 0.0, 1.00], pos, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let gd = gd0.with_body_profile(BodyProfile3d::default());
    let (sx_i, sy_i, sz_i) = gd.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let aabb_min = gd.aabb_min();
    let res = gd.resolution();

    let sup_empty = vec![0u8; bytes];
    let kf_empty = vec![0u8; bytes];
    let mut obs_desc = vec![0u8; bytes];
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        if !(0.75..=1.10).contains(&wx) {
            continue;
        }
        for iy in 0..sy {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            if wy.abs() > 0.25 {
                continue;
            }
            for iz in 0..sz {
                let wz = aabb_min[2] + (iz as f64 + 0.5) * res;
                if (0.20..=1.30).contains(&wz) {
                    let lin = iz * plane + iy * sx + ix;
                    obs_desc[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup_empty, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs_desc, sx, sy, sz, &mut obs_cols);
    let view_desc = gd
        .view(ScanBitmaps { inflated: &inf_d, measured: &meas_d })
        .with_surface_layers(&sup_empty, &obs_desc, &kf_empty)
        .with_surface_layer_cols(&sup_cols, &obs_cols);

    let mut ctrl = Mppi3dController::new();
    let desc_ref = [[0.0, 0.0, 1.00], [1.0, 0.0, 0.72], [2.0, 0.0, 0.44], [3.0, 0.0, 0.16]];
    let mut desc_pos = pos;
    let mut desc_yaw = 0.0_f64;
    let mut desc_twist = LtNavTwist::default();
    let mut max_lat_desc = 0.0_f64;
    for tick in 0..40 {
        match ctrl.step(
            desc_pos, desc_yaw, desc_twist, &desc_ref, [3.0, 0.0, 0.16], None, false,
            1.0 + tick as f64 * 0.05, &cfg, &view_desc, &esdf_d,
        ) {
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                advance_pose(&mut desc_pos, &mut desc_yaw, &mut desc_twist, twist, 0.05, 0.12, 0.35);
                desc_pos[2] = (1.00 - 0.28 * desc_pos[0].max(0.0)).max(0.16);
                max_lat_desc = max_lat_desc.max(desc_pos[1].abs());
                for p in &local_path {
                    max_lat_desc = max_lat_desc.max(p[1].abs());
                }
            }
            Mppi3dStepOutcome::Reached => break,
            other => panic!("descending stair obstacle bypass must emit Command on tick {tick}, got {other:?}"),
        }
    }
    assert!(
        max_lat_desc > 0.25,
        "descending stair mouth must plan lateral bypass over occluded shadows, got max_lat={max_lat_desc:.2} pos={desc_pos:?} twist={desc_twist:?}"
    );

    // Part B: flat floor with real 18 cm elevated full-width curb vs isolated 0.30 m x 0.40 m box.
    let (g0, inf, meas, esdf) = build_scene_spec(
        &spec, &[], [1.0, 0.0, 1.00], pos, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let g = g0.with_body_profile(BodyProfile3d::default());
    let mut sup_curb = vec![0u8; bytes];
    let mut sup_box = vec![0u8; bytes];
    let obs_empty = vec![0u8; bytes];
    let iz_f = (((pos[2] - sh) - aabb_min[2]) / res)
        .floor()
        .clamp(0.0, (sz - 1) as f64) as usize;
    let iz_elev = (((pos[2] - sh + 0.18) - aabb_min[2]) / res)
        .round()
        .clamp(0.0, (sz - 1) as f64) as usize;
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        let in_x = (0.85..=1.15).contains(&wx);
        for iy in 0..sy {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            let curb_z = if in_x { iz_elev } else { iz_f };
            let box_z = if in_x && wy.abs() <= 0.20 { iz_elev } else { iz_f };
            let curb_lin = curb_z * plane + iy * sx + ix;
            sup_curb[curb_lin >> 3] |= 1u8 << (curb_lin & 7);
            let box_lin = box_z * plane + iy * sx + ix;
            sup_box[box_lin >> 3] |= 1u8 << (box_lin & 7);
        }
    }
    let mut sup_curb_cols = Vec::new();
    let mut sup_box_cols = Vec::new();
    let mut obs_empty_cols = Vec::new();
    build_z_cols_u128(&sup_curb, sx, sy, sz, &mut sup_curb_cols);
    build_z_cols_u128(&sup_box, sx, sy, sz, &mut sup_box_cols);
    build_z_cols_u128(&obs_empty, sx, sy, sz, &mut obs_empty_cols);

    let flat_ref = [[0.0, 0.0, pos[2]], [3.0, 0.0, pos[2]]];
    let mut c_curb = Mppi3dController::new();
    let view_curb = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup_curb, &obs_empty, &kf_empty)
        .with_surface_layer_cols(&sup_curb_cols, &obs_empty_cols);
    let mut curb_twist = LtNavTwist::default();
    let mut max_lat_curb = 0.0_f64;
    for tick in 0..8 {
        match c_curb.step(
            pos, 0.0, curb_twist, &flat_ref, [3.0, 0.0, pos[2]], None, false,
            1.0 + tick as f64 * 0.05, &cfg, &view_curb, &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                curb_twist = twist;
                for p in &local_path {
                    max_lat_curb = max_lat_curb.max(p[1].abs());
                }
            }
            other => panic!("full-width 18 cm curb must remain passable on tick {tick}, got {other:?}"),
        }
    }
    assert!(
        curb_twist.vx > 0.15 && curb_twist.vy.abs() < 0.10 && max_lat_curb < 0.25,
        "full-width 18 cm curb must step straight forward: twist={curb_twist:?} max_lat={max_lat_curb:.2}"
    );

    let mut c_box = Mppi3dController::new();
    let view_box = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup_box, &obs_empty, &kf_empty)
        .with_surface_layer_cols(&sup_box_cols, &obs_empty_cols);
    let mut box_pos = [-0.45, 0.0, pos[2]];
    let mut box_yaw = 0.0_f64;
    let mut box_twist = LtNavTwist::default();
    let mut max_lat_box = 0.0_f64;
    let box_ref = [[-0.45, 0.0, pos[2]], [3.0, 0.0, pos[2]]];
    for tick in 0..30 {
        match c_box.step(
            box_pos, box_yaw, box_twist, &box_ref, [3.0, 0.0, pos[2]], None, false,
            1.0 + tick as f64 * 0.05, &cfg, &view_box, &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                advance_pose(&mut box_pos, &mut box_yaw, &mut box_twist, twist, 0.05, 0.12, 0.35);
                max_lat_box = max_lat_box.max(box_pos[1].abs());
                for p in &local_path {
                    max_lat_box = max_lat_box.max(p[1].abs());
                }
            }
            Mppi3dStepOutcome::Reached => break,
            other => panic!("isolated 18 cm box must emit Command on tick {tick}, got {other:?}"),
        }
    }
    assert!(
        max_lat_box > 0.25,
        "isolated 18 cm box must prefer flat lateral detour: pos={box_pos:?} twist={box_twist:?} max_lat={max_lat_box:.2}"
    );
}

// Open-lobby 24.4 deg staircase with flat observed floor beside it must climb straight up
// the stairs instead of veering sideways; a 63 deg misaligned stair entry must rotate into
// alignment rather than stalling in the old 53-77 deg dead-zone.
#[test]
fn open_lobby_stair_no_detour_and_align() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let spec = SceneSpec::default();
    let mut bp = BodyProfile3d::default();
    let sh = 0.35_f64;
    bp.support_height_m = sh;
    bp.lower_half_length_m = 0.44;
    bp.lower_half_width_m = 0.25;
    bp.wheelbase_half_m = 0.35;
    bp.track_half_m = 0.18;
    let pos = [0.0, 0.0, sh];
    let (g0, inf, meas, mut esdf) = build_scene_spec(
        &spec, &[], [1.5, 0.0, sh + 0.5], pos, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let g = g0.with_body_profile(bp);
    let (sx_i, sy_i, sz_i) = g.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let aabb_min = g.aabb_min();
    let res = g.resolution();

    let obs = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let mut sup = vec![0u8; bytes];

    // Open lobby flat floor everywhere for y.abs() > 0.75 or x < 0.80;
    // 24.4 deg staircase (15 cm x 33 cm, slope_sin ~ 0.41 < 0.42) in x >= 0.80, |y| <= 0.75.
    let fz = ((0.0 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        for iy in 0..sy {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            let iz = if wx >= 0.80 && wy.abs() <= 0.75 {
                let step = (((wx - 0.80) / 0.33).floor() as usize) + 1;
                let z = (step as f64) * 0.15;
                ((z - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize
            } else {
                fz
            };
            let lin = iz * plane + iy * sx + ix;
            sup[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

    let view = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup, &obs, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols);

    let mut ref_path = vec![[0.0, 0.0, sh], [0.80, 0.0, sh]];
    for s in 1..=8 {
        ref_path.push([0.80 + (s as f64 - 0.5) * 0.33, 0.0, (s as f64) * 0.15 + sh]);
    }
    let goal = *ref_path.last().unwrap();
    let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, g.cylinder_offset());
    esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);

    let mut cfg = Mppi3dConfig::default();
    cfg.support_height_m = sh;
    let mut ctrl = Mppi3dController::new();
    let mut last_twist = LtNavTwist::default();
    let mut max_lat = 0.0_f64;
    for tick in 0..8 {
        let t = 1.0 + tick as f64 * 0.05;
        match ctrl.step(pos, 0.0, last_twist, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command { twist, local_path, .. } => {
                last_twist = twist;
                for p in &local_path {
                    max_lat = max_lat.max(p[1].abs());
                }
            }
            other => panic!("open-lobby stair approach must emit forward command, got {other:?}"),
        }
    }
    assert!(
        last_twist.vx > 0.20 && last_twist.vy.abs() < 0.10 && last_twist.wz.abs() < 0.20,
        "open-lobby stair approach must advance straight onto stairs without sideways detour: {last_twist:?}"
    );
    assert!(
        max_lat < 0.25,
        "open-lobby stair rollout must not veer onto adjacent flat floor: max_lat={max_lat:.2}"
    );

    // Part B: 63 deg misaligned entry on the stairs (1.10 rad, inside old 53-77 deg dead-zone)
    // must rotate toward the staircase rather than returning Blocked.
    let stair_pos = [1.45, 0.0, 0.30 + sh];
    let mut ctrl_align = Mppi3dController::new();
    let mut align_twist = LtNavTwist::default();
    for tick in 0..5 {
        let t = 1.0 + tick as f64 * 0.05;
        match ctrl_align.step(
            stair_pos, -1.10, align_twist, &ref_path, goal, None, false, t, &cfg, &view, &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => align_twist = twist,
            other => panic!("63 deg misaligned stair pose must not stall/block, got {other:?}"),
        }
    }
    assert!(
        align_twist.wz > 0.15,
        "63 deg misaligned stair pose must rotate toward stair heading: {align_twist:?}"
    );
}

// P0-2C: Sparse outdoor ramps/slopes (hdl_campus roll ~0.36 rad + isolated pinhole, and
// stairs_and_ramp descending -0.42 rad pitch with sparse treads and 2D flat ref) must produce
// forward rollouts without false mppi_no_feasible_rollout stalls, while confirmed cliffs stay blocked.
#[test]
fn sparse_ramp_soft_cost() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let bp = BodyProfile3d::default();
    let sh = bp.support_height_m;
    let cfg = Mppi3dConfig { max_speed_mps: 0.75, ..Mppi3dConfig::default() };

    // Case A: hdl_campus-style side-tilted outdoor terrain (roll ~0.36 rad) with sparse
    // Unobserved patches AND one isolated single-voxel known_free pinhole at x = 0.50 m
    // followed immediately by solid ground -> forward Command (and SIMD/scalar parity).
    let pos_a = [0.0, 0.0, sh];
    let goal_a = [3.5, 0.0, sh];
    let ref_a = [pos_a, goal_a];
    let mut spec = SceneSpec::default();
    spec.lm.size_z = 80;
    let (g0, inf, meas, esdf) = build_scene_spec(
        &spec, &[], [1.0, 0.0, sh], pos_a, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let ga = g0.with_body_profile(bp);
    let (sx_i, sy_i, sz_i) = ga.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let aabb_min = ga.aabb_min();
    let res = ga.resolution();
    let mut sup_a = vec![0u8; bytes];
    let obs_empty = vec![0u8; bytes];
    let mut kf_a = vec![0u8; bytes];
    let roll_slope = 0.36_f64.tan();
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        let sparse_unobs = wx > 0.75 && ((ix / 2) % 2 == 1);
        let pinhole = (0.47..=0.52).contains(&wx);
        for iy in 0..sy {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            let fz = wy * roll_slope;
            let iz_f = ((fz - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            if pinhole {
                for iz in 0..iz_f.saturating_sub(4) {
                    let lin = iz * plane + iy * sx + ix;
                    kf_a[lin >> 3] |= 1u8 << (lin & 7);
                }
            } else if !sparse_unobs {
                let lin = iz_f * plane + iy * sx + ix;
                sup_a[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
    }
    let mut sc_a = Vec::new();
    let mut oc_empty = Vec::new();
    build_z_cols_u128(&sup_a, sx, sy, sz, &mut sc_a);
    build_z_cols_u128(&obs_empty, sx, sy, sz, &mut oc_empty);
    let view_a = ga
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup_a, &obs_empty, &kf_a)
        .with_surface_layer_cols(&sc_a, &oc_empty);

    let mut ctrl_a = Mppi3dController::new();
    match ctrl_a.step(pos_a, 0.0, LtNavTwist::default(), &ref_a, goal_a, None, false, 1.0, &cfg, &view_a, &esdf) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(
                twist.vx > 0.05 || twist.wz.abs() > 0.05,
                "sparse outdoor slope with pinhole must move forward, got {twist:?}"
            );
        }
        other => panic!("sparse outdoor slope falsely blocked: {other:?}"),
    }

    // Verify eval_batch4_3d matches scalar evaluate_rollout_impl on pinhole/sparse terrain.
    let (s0, _) = ctrl_a.extract_local_reference(pos_a, &ref_a, goal_a);
    let ctx_a = make_rollout_ctx(&ctrl_a, &view_a, &esdf, pos_a, 0.0, s0, goal_a, esdf.distance_m(pos_a) as f64);
    let q0 = [[0.50, 0.0, 0.0]; HORIZON_STEPS];
    let q1 = [[0.35, 0.0, 0.25]; HORIZON_STEPS];
    let q2 = [[0.35, 0.0, -0.25]; HORIZON_STEPS];
    let q3 = [[0.0, 0.0, 0.0]; HORIZON_STEPS];
    let seqs = [&q0, &q1, &q2, &q3];
    let batch = ctrl_a.eval_batch4_3d(seqs, &ctx_a, f64::INFINITY);
    for (i, seq) in seqs.iter().enumerate() {
        let sc = ctrl_a.evaluate_rollout_impl::<false, false, false, false>(seq, &ctx_a, f64::INFINITY);
        assert_eq!(batch[i].feasible, sc.feasible, "sparse parity lane {i} feasible mismatch");
        if sc.feasible {
            assert!(
                (batch[i].cost - sc.cost).abs() < 1e-6,
                "sparse parity lane {i} cost mismatch: batch={} scalar={}",
                batch[i].cost, sc.cost
            );
        }
    }

    // Case B: stairs_and_ramp descending -0.42 rad slope with sparse unobserved patches AND a
    // flat 2D reference path (z_ref mismatch) must propagate observed pitch without stalling.
    let pos_b = [0.0, 0.0, 1.20 + sh];
    let goal_b = [3.0, 0.0, 1.20 + sh];
    let ref_b = [pos_b, goal_b];
    let (g1, inf1, meas1, esdf1) = build_scene_spec(
        &spec, &[], [1.0, 0.0, 0.80], pos_b, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let gb = g1.with_body_profile(bp);
    let aabb_b = gb.aabb_min();
    let mut sup_b = vec![0u8; bytes];
    let kf_empty = vec![0u8; bytes];
    let desc_slope = (-0.42_f64).tan();
    for ix in 0..sx {
        let wx = aabb_b[0] + (ix as f64 + 0.5) * res;
        let sparse_gap = wx > 0.65 && (ix % 3 == 2);
        if sparse_gap {
            continue;
        }
        let fz = 1.20 + wx.max(-0.5) * desc_slope;
        let iz_f = ((fz - aabb_b[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        for iy in 0..sy {
            let lin = iz_f * plane + iy * sx + ix;
            sup_b[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sc_b = Vec::new();
    build_z_cols_u128(&sup_b, sx, sy, sz, &mut sc_b);
    let view_b = gb
        .view(ScanBitmaps { inflated: &inf1, measured: &meas1 })
        .with_surface_layers(&sup_b, &obs_empty, &kf_empty)
        .with_surface_layer_cols(&sc_b, &oc_empty);

    let mut ctrl_b = Mppi3dController::new();
    let mut vel_b = LtNavTwist { vx: 0.30, vy: 0.0, wz: 0.0 };
    ctrl_b.sync_last_cmd(vel_b);
    for tick in 1..=10 {
        match ctrl_b.step(pos_b, 0.0, vel_b, &ref_b, goal_b, None, false, tick as f64 * 0.05, &cfg, &view_b, &esdf1) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.vx >= 0.15, "descending sparse ramp stalled on tick {tick}: {twist:?}");
                vel_b = twist;
            }
            other => panic!("descending -0.42 rad sparse ramp falsely blocked on tick {tick}: {other:?}"),
        }
    }

    // Case C: Safety invariant — confirmed multi-step cliff (known_free below floor for wx >= 0.40)
    // must STILL hard-reject forward rollouts (pinhole bridge never bypasses real drop-offs).
    let mut sup_c = vec![0u8; bytes];
    let mut kf_c = vec![0u8; bytes];
    let iz0 = ((0.0 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
    for ix in 0..sx {
        let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
        for iy in 0..sy {
            if wx <= 0.38 {
                let lin = iz0 * plane + iy * sx + ix;
                sup_c[lin >> 3] |= 1u8 << (lin & 7);
            } else {
                for iz in 0..iz0.saturating_sub(4) {
                    let lin = iz * plane + iy * sx + ix;
                    kf_c[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
    }
    let mut sc_c = Vec::new();
    build_z_cols_u128(&sup_c, sx, sy, sz, &mut sc_c);
    let view_c = ga
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup_c, &obs_empty, &kf_c)
        .with_surface_layer_cols(&sc_c, &oc_empty);
    let mut ctrl_c = Mppi3dController::new();
    let (sc0, _) = ctrl_c.extract_local_reference(pos_a, &ref_a, goal_a);
    let ctx_c = make_rollout_ctx(&ctrl_c, &view_c, &esdf, pos_a, 0.0, sc0, goal_a, esdf.distance_m(pos_a) as f64);
    assert!(
        !ctrl_c.eval_exact(&[[0.45, 0.0, 0.0]; HORIZON_STEPS], &ctx_c, false, false).feasible,
        "confirmed multi-step cliff must remain strictly infeasible"
    );
}

// Regression tests for local_avoidance_ab_bench scenarios S1a, S2b, S2c, S7h, and S7h_phys.
mod ab_bench_regressions {
    use super::*;
    use lingtu_nav_local::motion_layer::{
        LtMotionLayerConfig, LtSensorOrigin, MotionLayer, DYNAMIC_PREDICTION_HORIZON_S,
    };

    const DT: f64 = 0.02;
    const CYL_RAD: f64 = 0.28;
    const CYL_OFF: f64 = 0.15;

    #[derive(Clone, Copy)]
    struct Box2d {
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
    }

    impl Box2d {
        fn dist_to_point(&self, x: f64, y: f64) -> f64 {
            let dx = if x < self.x0 { self.x0 - x } else if x > self.x1 { x - self.x1 } else { 0.0 };
            let dy = if y < self.y0 { self.y0 - y } else if y > self.y1 { y - self.y1 } else { 0.0 };
            dx.hypot(dy)
        }

        fn intersect_ray_2d(&self, ox: f64, oy: f64, dx: f64, dy: f64, max_r: f64) -> Option<f64> {
            let (mut tmin, mut tmax) = (0.0_f64, max_r);
            if dx.abs() < 1e-12 {
                if ox < self.x0 || ox > self.x1 { return None; }
            } else {
                let inv = 1.0 / dx;
                let (mut t1, mut t2) = ((self.x0 - ox) * inv, (self.x1 - ox) * inv);
                if t1 > t2 { std::mem::swap(&mut t1, &mut t2); }
                tmin = tmin.max(t1);
                tmax = tmax.min(t2);
                if tmin > tmax { return None; }
            }
            if dy.abs() < 1e-12 {
                if oy < self.y0 || oy > self.y1 { return None; }
            } else {
                let inv = 1.0 / dy;
                let (mut t1, mut t2) = ((self.y0 - oy) * inv, (self.y1 - oy) * inv);
                if t1 > t2 { std::mem::swap(&mut t1, &mut t2); }
                tmin = tmin.max(t1);
                tmax = tmax.min(t2);
                if tmin > tmax { return None; }
            }
            if tmin > 0.05 && tmin <= max_r { Some(tmin) } else { None }
        }
    }

    fn twin_cyl_clr(pos: [f64; 3], yaw: f64, boxes: &[Box2d]) -> f64 {
        let (sy, cy) = yaw.sin_cos();
        let (fx, fy) = (pos[0] + CYL_OFF * cy, pos[1] + CYL_OFF * sy);
        let (rx, ry) = (pos[0] - CYL_OFF * cy, pos[1] - CYL_OFF * sy);
        boxes.iter().fold(f64::INFINITY, |best, b| {
            best.min(b.dist_to_point(fx, fy).min(b.dist_to_point(rx, ry)) - CYL_RAD)
        })
    }

    fn actor_clr(pos: [f64; 3], yaw: f64, ax: f64, ay: f64, ar: f64) -> f64 {
        let (sy, cy) = yaw.sin_cos();
        let d = (pos[0] + CYL_OFF * cy - ax)
            .hypot(pos[1] + CYL_OFF * sy - ay)
            .min((pos[0] - CYL_OFF * cy - ax).hypot(pos[1] - CYL_OFF * sy - ay));
        d - CYL_RAD - ar
    }

    fn step_quad(pos: &mut [f64; 3], yaw: &mut f64, exec: &mut [f64; 3], cmd: LtNavTwist, act: &ActuatorModel) {
        let alpha = act.lag_alpha(DT);
        let eff = act.effective_twist([cmd.vx, cmd.vy, cmd.wz]);
        for i in 0..3 { exec[i] += alpha * (eff[i] - exec[i]); }
        let mid_yaw = *yaw + 0.5 * exec[2] * DT;
        let (ms, mc) = mid_yaw.sin_cos();
        pos[0] += (exec[0] * mc - exec[1] * ms) * DT;
        pos[1] += (exec[0] * ms + exec[1] * mc) * DT;
        *yaw += exec[2] * DT;
    }

    fn raycast(origin: [f64; 3], boxes: &[Box2d], actors: &[(f64, f64, f64)], n_beams: usize, max_r: f64, zs: &[f32]) -> Vec<f32> {
        let mut out = Vec::with_capacity(n_beams * zs.len() * 4);
        for bi in 0..n_beams {
            let ang = (bi as f64) * (2.0 * PI / n_beams as f64);
            let (dy, dx) = ang.sin_cos();
            let (mut best_t, mut hit) = (max_r, false);
            for b in boxes {
                if let Some(t) = b.intersect_ray_2d(origin[0], origin[1], dx, dy, best_t) {
                    best_t = t;
                    hit = true;
                }
            }
            for &(ax, ay, ar) in actors {
                let (rx, ry) = (origin[0] - ax, origin[1] - ay);
                let b_dot = rx * dx + ry * dy;
                let disc = b_dot * b_dot - (rx * rx + ry * ry - ar * ar);
                if disc >= 0.0 {
                    let t = -b_dot - disc.sqrt();
                    if t > 0.15 && t < best_t { best_t = t; hit = true; }
                }
            }
            if hit {
                let (hx, hy) = ((origin[0] + best_t * dx) as f32, (origin[1] + best_t * dy) as f32);
                for &z in zs { out.extend_from_slice(&[hx, hy, z, z]); }
            }
        }
        out
    }

    fn grid_cfg(meta: &lingtu_nav_local::local_map::LocalMapMeta, pos: [f64; 3], yaw: f64, age: f64, hor: f64) -> LtScanGridConfig {
        LtScanGridConfig {
            valid: 1, check_obstacle: 1, collision_valid: 1, allow_boundary_departure: 1,
            configured_resolution: meta.resolution_m, cylinder_offset: CYL_OFF, cylinder_radius: CYL_RAD,
            clearance_below: 0.20, clearance_above: 0.65, heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.2, heading_sweep_padding: 0.0, robot_yaw: yaw, robot_pos: pos,
            prediction_age_s: age, prediction_horizon_s: hor,
            size_x: meta.size_x as i32, size_y: meta.size_y as i32, size_z: meta.size_z as i32,
            resolution: meta.resolution_m, aabb_min: meta.min_xyz, aabb_max: meta.max_xyz,
            grid_from_planning_translation: [0.0; 3], grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0, grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(), inflated_bytes: 0,
            measured_bits: std::ptr::null(), measured_bytes: 0,
            body_headings: std::ptr::null(), body_headings_count: 0,
            no_go_boxes: std::ptr::null(), no_go_count: 0,
            predictions: std::ptr::null(), prediction_count: 0,
        }
    }

    // S1a tight slalom with final 0.70 m chicane gap: reaches goal with 0 collisions and 0 stalls.
    #[test]
    fn s1a_tight_slalom_passes() {
        let boxes = vec![
            Box2d { x0: -0.5, y0: 1.05, x1: 13.0, y1: 1.20 },
            Box2d { x0: -0.5, y0: -1.20, x1: 13.0, y1: -1.05 },
            Box2d { x0: 2.20, y0: -1.05, x1: 2.40, y1: 0.13 },
            Box2d { x0: 4.50, y0: -0.13, x1: 4.70, y1: 1.05 },
            Box2d { x0: 6.80, y0: -1.05, x1: 7.00, y1: 0.13 },
            Box2d { x0: 9.10, y0: -0.13, x1: 9.30, y1: 1.05 },
            Box2d { x0: 10.65, y0: -0.35, x1: 10.90, y1: 0.35 },
        ];
        let mut lm = LocalObstacleMap::new(LocalMapConfig {
            resolution_m: 0.05, size_x: 180, size_y: 120, size_z: 32,
            max_ray_range_m: 6.0, min_range_m: 0.15, inflation_radius_m: CYL_RAD,
            inflate_z_min_m: -0.65, inflate_z_max_m: 0.20, roll_slide_m: 0.25,
        }).unwrap();
        let mut esdf = LocalEsdf3d::default();
        let mut mppi = Mppi3dController::new();
        let cfg = Mppi3dConfig { max_speed_mps: 0.85, ..Mppi3dConfig::default() };
        let goal = [12.0, 0.0, 0.45];
        let ref_path = [
            [0.0, 0.0, 0.45], [2.3, 0.56, 0.45], [4.6, -0.56, 0.45],
            [6.9, 0.56, 0.45], [9.2, -0.56, 0.45], [10.8, 0.55, 0.45], goal,
        ];
        let (mut pos, mut yaw, mut exec) = ([0.2, 0.0, 0.45], 0.0, [0.0; 3]);
        let (mut inf, mut meas) = (Vec::new(), Vec::new());
        let (mut blocked, mut col, mut reached) = (0usize, 0usize, false);
        let mut min_clr = f64::INFINITY;
        for tick in 0..1800 {
            let now_s = tick as f64 * DT;
            if tick % 5 == 0 {
                let pts = raycast(pos, &boxes, &[], 240, 6.0, &[0.25, 0.45, 0.65]);
                let meta = lm.update(pos, &pts);
                inf.resize(meta.bitmap_bytes, 0);
                meas.resize(meta.bitmap_bytes, 0);
                lm.pack_inflated(&mut inf);
                lm.pack_measured(&mut meas);
            }
            let meta = lm.meta();
            let gcfg = grid_cfg(&meta, pos, yaw, 0.0, 0.0);
            let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            esdf.rebuild(&view, pos, meta.generation, 0);
            let cmd = match mppi.step(
                pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
            ) {
                Mppi3dStepOutcome::Reached => { reached = true; break; }
                Mppi3dStepOutcome::Command { twist, .. } => twist,
                Mppi3dStepOutcome::Blocked(_) => { blocked += 1; LtNavTwist::default() }
            };
            step_quad(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator);
            let clr = twin_cyl_clr(pos, yaw, &boxes);
            min_clr = min_clr.min(clr);
            if clr < 0.0 { col += 1; }
        }
        assert!(
            reached && col == 0 && blocked == 0,
            "S1a failed: reached={reached} end=({:.2},{:.2}) col={col} min_clr={min_clr:.3} blocked={blocked}",
            pos[0], pos[1]
        );
        assert!(
            mppi.escape_searches() < 150,
            "escape_grid cache must prevent per-tick A* storms, got {} searches",
            mppi.escape_searches()
        );
    }

    // S2c sudden juke cut-in: conformal uncertainty expansion + predicted cut-in side release
    // avoid both juking actors with zero collisions while reaching the goal.
    #[test]
    fn s2c_sudden_juke_avoided() {
        let boxes = vec![
            Box2d { x0: -0.5, y0: 1.55, x1: 14.0, y1: 1.75 },
            Box2d { x0: -0.5, y0: -1.75, x1: 14.0, y1: -1.55 },
            Box2d { x0: 13.8, y0: -1.75, x1: 14.0, y1: 1.75 },
        ];
        let mut lm = LocalObstacleMap::new(LocalMapConfig {
            resolution_m: 0.08, size_x: 150, size_y: 80, size_z: 24,
            max_ray_range_m: 6.0, min_range_m: 0.15, inflation_radius_m: CYL_RAD,
            inflate_z_min_m: -0.65, inflate_z_max_m: 0.20, roll_slide_m: 0.25,
        }).unwrap();
        let mut mcfg = LtMotionLayerConfig::default();
        mcfg.voxel_size_m = 0.08;
        mcfg.ray_clear_max_range_m = 6.0;
        mcfg.max_clearing_rays = 1024;
        let mut motion = MotionLayer::new(mcfg);
        let mut esdf = LocalEsdf3d::default();
        let mut mppi = Mppi3dController::new();
        let cfg = Mppi3dConfig { max_speed_mps: 0.85, ..Mppi3dConfig::default() };
        let goal = [11.0, 0.0, 0.45];
        let ref_path = [[0.0, 0.0, 0.45], goal];
        let (mut pos, mut yaw, mut exec) = ([0.2, 0.0, 0.45], 0.0, [0.0; 3]);
        let z_layers = [0.24_f32, 0.34, 0.44, 0.54, 0.64];
        let actor_r = 0.22_f64;
        for pi in 0..4 {
            let t = -0.8 + pi as f64 * 0.2;
            let pts = raycast(pos, &boxes, &[], 220, 6.0, &z_layers);
            motion.update_from_scan(LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 }, &pts, t, None);
            lm.update(pos, &pts);
        }
        let mut a1 = (4.8_f64, 0.60_f64, -0.90_f64, 0.0_f64);
        let mut a2 = (8.8_f64, -0.60_f64, -0.95_f64, 0.0_f64);
        let (mut a1_juked, mut a2_juked) = (false, false);
        let (mut inf, mut meas, mut preds) = (Vec::new(), Vec::new(), Vec::<LtScanPrediction>::new());
        let (mut last_pred_t, mut min_ac, mut actor_col, mut reached) = (0.0, f64::INFINITY, 0usize, false);
        for tick in 0..1400 {
            let now_s = tick as f64 * DT;
            let d1 = a1.0 - pos[0];
            if d1 < 2.6 && d1 > -0.4 { a1_juked = true; }
            a1.3 = if a1_juked { if d1 > 1.2 { -0.95 } else { 0.75 * (now_s * 4.5).sin() } } else { 0.35 * (now_s * 2.5).sin() };
            a1.0 += a1.2 * DT;
            a1.1 = (a1.1 + a1.3 * DT).clamp(-1.15, 1.15);
            let d2 = a2.0 - pos[0];
            if d2 < 2.6 && d2 > -0.4 { a2_juked = true; }
            a2.3 = if a2_juked { if d2 > 1.2 { 0.95 } else { -0.75 * (now_s * 4.5).sin() } } else { -0.35 * (now_s * 2.5).sin() };
            a2.0 += a2.2 * DT;
            a2.1 = (a2.1 + a2.3 * DT).clamp(-1.15, 1.15);
            let actors = [(a1.0, a1.1, actor_r), (a2.0, a2.1, actor_r)];
            if tick % 5 == 0 {
                let pts = raycast(pos, &boxes, &actors, 240, 6.0, &z_layers);
                motion.update_from_scan(LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 }, &pts, now_s, None);
                let _ = motion.prepare_predicted_volumes(now_s);
                preds.clear();
                for v in motion.predicted_volumes() {
                    preds.push(LtScanPrediction {
                        start_x: v.start[0], start_y: v.start[1], end_x: v.end[0], end_y: v.end[1],
                        radius: v.radius + CYL_RAD, min_z: v.min_z - 0.65, max_z: v.max_z + 0.20,
                    });
                }
                last_pred_t = now_s;
                let static_pts = raycast(pos, &boxes, &[], 240, 6.0, &z_layers);
                let meta = lm.update(pos, &static_pts);
                inf.resize(meta.bitmap_bytes, 0);
                meas.resize(meta.bitmap_bytes, 0);
                lm.pack_inflated(&mut inf);
                lm.pack_measured(&mut meas);
            }
            let meta = lm.meta();
            let pred_age = (now_s - last_pred_t).max(0.0);
            let pred_h = if preds.is_empty() { 0.0 } else { DYNAMIC_PREDICTION_HORIZON_S };
            let gcfg = grid_cfg(&meta, pos, yaw, pred_age, pred_h);
            let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds.clone());
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            esdf.rebuild(&view, pos, meta.generation, 0);
            let cmd = match mppi.step(
                pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
            ) {
                Mppi3dStepOutcome::Reached => { reached = true; break; }
                Mppi3dStepOutcome::Command { twist, .. } => twist,
                Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
            };
            step_quad(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator);
            for &(ax, ay, ar) in &actors {
                let ac = actor_clr(pos, yaw, ax, ay, ar);
                min_ac = min_ac.min(ac);
                if ac < 0.0 { actor_col += 1; }
            }
        }
        assert!(
            reached && actor_col == 0,
            "S2c failed: reached={reached} actor_col={actor_col} min_ac={min_ac:.3}"
        );
    }

    // S7h and S7h_phys slippery patch with 0.65x traction loss and cross-slope lateral slip:
    // online disturbance observer compensates slip in both coupled and separated actuator modes.
    #[test]
    fn s7h_slippery_patch_passes() {
        let boxes = vec![
            Box2d { x0: -0.5, y0: 1.15, x1: 9.6, y1: 1.35 },
            Box2d { x0: -0.5, y0: -1.35, x1: 9.6, y1: -1.15 },
            Box2d { x0: 9.4, y0: -1.35, x1: 9.6, y1: 1.35 },
            Box2d { x0: 4.1, y0: -1.15, x1: 4.55, y1: -0.30 },
            Box2d { x0: 6.4, y0: 0.30, x1: 6.85, y1: 1.15 },
        ];
        for separate_actuator in [false, true] {
            let mut lm = LocalObstacleMap::new(LocalMapConfig {
                resolution_m: 0.08, size_x: 130, size_y: 64, size_z: 24,
                max_ray_range_m: 5.5, min_range_m: 0.15, inflation_radius_m: CYL_RAD,
                inflate_z_min_m: -0.65, inflate_z_max_m: 0.20, roll_slide_m: 0.25,
            }).unwrap();
            let mut esdf = LocalEsdf3d::default();
            let mut mppi = Mppi3dController::new();
            let cfg = Mppi3dConfig { max_speed_mps: 0.80, ..Mppi3dConfig::default() };
            let goal = [8.5, 0.0, 0.45];
            let ref_path = [[0.0, 0.0, 0.45], [4.3, 0.25, 0.45], [6.6, -0.25, 0.45], goal];
            let (mut pos, mut yaw, mut exec, mut measured) = ([0.2, 0.0, 0.45], 0.0, [0.0; 3], [0.0; 3]);
            let (mut inf, mut meas) = (Vec::new(), Vec::new());
            let (mut col, mut min_clr, mut reached) = (0usize, f64::INFINITY, false);
            for tick in 0..1200 {
                let now_s = tick as f64 * DT;
                if tick % 5 == 0 {
                    let pts = raycast(pos, &boxes, &[], 220, 5.5, &[0.25, 0.45, 0.65]);
                    let meta = lm.update(pos, &pts);
                    inf.resize(meta.bitmap_bytes, 0);
                    meas.resize(meta.bitmap_bytes, 0);
                    lm.pack_inflated(&mut inf);
                    lm.pack_measured(&mut meas);
                }
                let meta = lm.meta();
                let gcfg = grid_cfg(&meta, pos, yaw, 0.0, 0.0);
                let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new());
                let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
                esdf.rebuild(&view, pos, meta.generation, 0);
                let cmd = match mppi.step(
                    pos, yaw, LtNavTwist { vx: measured[0], vy: measured[1], wz: measured[2] },
                    &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
                ) {
                    Mppi3dStepOutcome::Reached => { reached = true; break; }
                    Mppi3dStepOutcome::Command { twist, .. } => twist,
                    Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
                };
                let on_wet = pos[0] >= 2.0 && pos[0] <= 6.2;
                let eff_cmd = if on_wet {
                    LtNavTwist { vx: cmd.vx * 0.65, vy: cmd.vy, wz: cmd.wz * 0.72 }
                } else {
                    cmd
                };
                let prev_pos = pos;
                step_quad(&mut pos, &mut yaw, &mut exec, eff_cmd, &cfg.actuator);
                measured = exec;
                if on_wet && exec[0].abs() > 0.05 {
                    pos[1] += (-0.16 * exec[0].abs()) * DT;
                    let (wvx, wvy) = ((pos[0] - prev_pos[0]) / DT, (pos[1] - prev_pos[1]) / DT);
                    let (sy, cy) = yaw.sin_cos();
                    measured[0] = cy * wvx + sy * wvy;
                    measured[1] = -sy * wvx + cy * wvy;
                    if !separate_actuator {
                        exec[0] = measured[0];
                        exec[1] = measured[1];
                    }
                }
                let clr = twin_cyl_clr(pos, yaw, &boxes);
                min_clr = min_clr.min(clr);
                if clr < 0.0 { col += 1; }
            }
            assert!(
                reached && col == 0,
                "S7h (separate_actuator={separate_actuator}) failed: reached={reached} end=({:.2},{:.2}) col={col} min_clr={min_clr:.3}",
                pos[0], pos[1]
            );
        }
    }

    // S7b dense crowd in a tight 1.84 m corridor: 3 weaving oncoming pedestrians must pass
    // cleanly without conformal over-inflation stalling past 26 s or colliding.
    #[test]
    fn s7b_dense_crowd_passes() {
        let boxes = vec![
            Box2d { x0: -0.5, y0: 0.92, x1: 14.0, y1: 1.12 },
            Box2d { x0: -0.5, y0: -1.12, x1: 14.0, y1: -0.92 },
            Box2d { x0: 13.8, y0: -1.12, x1: 14.0, y1: 1.12 },
        ];
        let mut lm = LocalObstacleMap::new(LocalMapConfig {
            resolution_m: 0.08, size_x: 150, size_y: 80, size_z: 24,
            max_ray_range_m: 6.0, min_range_m: 0.15, inflation_radius_m: CYL_RAD,
            inflate_z_min_m: -0.65, inflate_z_max_m: 0.20, roll_slide_m: 0.25,
        }).unwrap();
        let mut mcfg = LtMotionLayerConfig::default();
        mcfg.voxel_size_m = 0.08;
        mcfg.ray_clear_max_range_m = 6.0;
        mcfg.max_clearing_rays = 1024;
        let mut motion = MotionLayer::new(mcfg);
        let mut esdf = LocalEsdf3d::default();
        let mut mppi = Mppi3dController::new();
        let cfg = Mppi3dConfig { max_speed_mps: 0.80, ..Mppi3dConfig::default() };
        let goal = [11.2, 0.0, 0.45];
        let ref_path = [[0.0, 0.0, 0.45], goal];
        let (mut pos, mut yaw, mut exec) = ([0.2, 0.0, 0.45], 0.0, [0.0; 3]);
        let z_layers = [0.24_f32, 0.34, 0.44, 0.54, 0.64];
        let actor_r = 0.21_f64;
        for pi in 0..4 {
            let t = -0.8 + pi as f64 * 0.2;
            let pts = raycast(pos, &boxes, &[], 220, 6.0, &z_layers);
            motion.update_from_scan(LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 }, &pts, t, None);
            lm.update(pos, &pts);
        }
        let mut a1 = (4.8_f64, 0.35_f64, -0.78_f64, 0.0_f64);
        let mut a2 = (8.2_f64, -0.35_f64, -0.75_f64, 0.0_f64);
        let mut a3 = (11.0_f64, 0.30_f64, -0.72_f64, 0.0_f64);
        let (mut inf, mut meas, mut preds) = (Vec::new(), Vec::new(), Vec::<LtScanPrediction>::new());
        let (mut last_pred_t, mut min_ac, mut actor_col, mut wall_col) = (0.0, f64::INFINITY, 0usize, 0usize);
        let (mut reached, mut time_s) = (false, 0.0_f64);
        for tick in 0..1400 {
            let now_s = tick as f64 * DT;
            a1.3 = 0.30 * (now_s * 2.2).sin();
            a2.3 = -0.32 * (now_s * 2.0 + 0.8).sin();
            a3.3 = 0.28 * (now_s * 2.4 + 1.5).sin();
            for a in [&mut a1, &mut a2, &mut a3] {
                a.0 += a.2 * DT;
                a.1 = (a.1 + a.3 * DT).clamp(-0.62, 0.62);
            }
            let actors = [(a1.0, a1.1, actor_r), (a2.0, a2.1, actor_r), (a3.0, a3.1, actor_r)];
            if tick % 5 == 0 {
                let pts = raycast(pos, &boxes, &actors, 240, 6.0, &z_layers);
                motion.update_from_scan(LtSensorOrigin { x: pos[0], y: pos[1], z: pos[2], valid: 1 }, &pts, now_s, None);
                let _ = motion.prepare_predicted_volumes(now_s);
                preds.clear();
                for v in motion.predicted_volumes() {
                    preds.push(LtScanPrediction {
                        start_x: v.start[0], start_y: v.start[1], end_x: v.end[0], end_y: v.end[1],
                        radius: v.radius + CYL_RAD, min_z: v.min_z - 0.65, max_z: v.max_z + 0.20,
                    });
                }
                last_pred_t = now_s;
                let static_pts = raycast(pos, &boxes, &[], 240, 6.0, &z_layers);
                let meta = lm.update(pos, &static_pts);
                inf.resize(meta.bitmap_bytes, 0);
                meas.resize(meta.bitmap_bytes, 0);
                lm.pack_inflated(&mut inf);
                lm.pack_measured(&mut meas);
            }
            let meta = lm.meta();
            let pred_age = (now_s - last_pred_t).max(0.0);
            let pred_h = if preds.is_empty() { 0.0 } else { DYNAMIC_PREDICTION_HORIZON_S };
            let gcfg = grid_cfg(&meta, pos, yaw, pred_age, pred_h);
            let grid = ScanGrid::from_parts(&gcfg, Vec::new(), preds.clone());
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            esdf.rebuild(&view, pos, meta.generation, 0);
            let cmd = match mppi.step(
                pos, yaw, LtNavTwist { vx: exec[0], vy: exec[1], wz: exec[2] },
                &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
            ) {
                Mppi3dStepOutcome::Reached => { reached = true; time_s = now_s; break; }
                Mppi3dStepOutcome::Command { twist, .. } => twist,
                Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
            };
            step_quad(&mut pos, &mut yaw, &mut exec, cmd, &cfg.actuator);
            for &(ax, ay, ar) in &actors {
                let ac = actor_clr(pos, yaw, ax, ay, ar);
                min_ac = min_ac.min(ac);
                if ac < 0.0 { actor_col += 1; }
            }
            if twin_cyl_clr(pos, yaw, &boxes) < 0.0 { wall_col += 1; }
            time_s = now_s;
        }
        assert!(
            reached && time_s < 26.0 && actor_col == 0 && wall_col == 0,
            "S7b failed: reached={reached} time={time_s:.2}s end=({:.2},{:.2}) actor_col={actor_col} wall_col={wall_col} min_ac={min_ac:.3}",
            pos[0], pos[1]
        );
    }
}

// Real 8 cm PCD stair/outdoor regression: 0.55 rad steep stair pitch (with esdf ~0.45 m
// handrails + sparse pinhole) and 0.38 rad uneven outdoor roll (with esdf ~0.70 m + 2 sparse
// pinholes) must both make forward progress without mppi_no_progress or mppi_no_feasible_rollout.
#[test]
fn steep_pitch_roll_sparse_progress() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let bp = BodyProfile3d {
        support_height_m: 0.35,
        upper_half_length_m: 0.38,
        upper_half_width_m: 0.18,
        upper_clearance_below_m: 0.10,
        upper_clearance_above_m: 0.24,
        lower_half_length_m: 0.38,
        lower_half_width_m: 0.16,
        wheel_ground_margin_m: 0.06,
        wheelbase_half_m: 0.25,
        track_half_m: 0.14,
        max_step_height_m: 0.25,
        max_climb_pitch_rad: 0.75,
    };
    let sh = bp.support_height_m;
    let mut spec = SceneSpec {
        lm: LocalMapConfig {
            resolution_m: 0.08,
            size_x: 112,
            size_y: 112,
            size_z: 56,
            max_ray_range_m: 5.0,
            min_range_m: 0.20,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.25,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.16,
        },
        cyl_off: 0.19,
        cyl_rad: 0.25,
        clr_below: 0.10,
        clr_above: 0.24,
        esdf_cfg: None,
    };
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        support_height_m: sh,
        ..Mppi3dConfig::default()
    };

    // Part A: 0.55 rad (31.5 deg) steep stair climb with side handrails (esdf ~0.50 m) and
    // two isolated sparse-PCD known_free pinholes at x=0.52 and x=1.08 m.
    let slope_a = 0.55_f64.tan();
    let mut rail_pts = Vec::new();
    for ix in -10..=45 {
        let wx = ix as f64 * 0.08;
        let fz = wx.max(0.0) * slope_a;
        for &wy in &[-0.58_f64, 0.58_f64] {
            for k in 0..8 {
                let wz = fz + 0.16 + k as f64 * 0.08;
                rail_pts.extend_from_slice(&[wx as f32, wy as f32, wz as f32, (wz - fz) as f32]);
            }
        }
    }
    let pos_a = [0.20, 0.0, 0.20 * slope_a + sh];
    let mut ref_a = Vec::new();
    for i in 0..=16 {
        let x = 0.20 + i as f64 * 0.18;
        ref_a.push([x, 0.0, x * slope_a + sh]);
    }
    let goal_a = *ref_a.last().unwrap();
    let (ga0, inf_a, meas_a, mut esdf_a) = build_scene_spec(
        &spec, &rail_pts, [1.2, 0.0, 1.0], pos_a, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let ga = ga0.with_body_profile(bp);
    let (sx_i, sy_i, sz_i) = ga.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let aabb_a = ga.aabb_min();
    let res = ga.resolution();
    let mut sup_a = vec![0u8; bytes];
    let mut kf_a = vec![0u8; bytes];
    for ix in 0..sx {
        let wx = aabb_a[0] + (ix as f64 + 0.5) * res;
        let fz = wx.max(-0.5) * slope_a;
        let iz_f = ((fz - aabb_a[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        let pinhole = (0.50..=0.56).contains(&wx) || (1.06..=1.12).contains(&wx);
        for iy in 0..sy {
            let wy = aabb_a[1] + (iy as f64 + 0.5) * res;
            if wy.abs() > 0.52 { continue; }
            if pinhole {
                for iz in 0..iz_f.saturating_sub(3) {
                    let lin = iz * plane + iy * sx + ix;
                    kf_a[lin >> 3] |= 1u8 << (lin & 7);
                }
            } else {
                let lin = iz_f * plane + iy * sx + ix;
                sup_a[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
    }
    let mut sc_a = Vec::new();
    let mut oc_a = Vec::new();
    build_z_cols_u128(&sup_a, sx, sy, sz, &mut sc_a);
    build_z_cols_u128(&meas_a, sx, sy, sz, &mut oc_a);
    let view_a = ga
        .view(ScanBitmaps { inflated: &inf_a, measured: &meas_a })
        .with_surface_layers(&sup_a, &meas_a, &kf_a)
        .with_surface_layer_cols(&sc_a, &oc_a);
    let (zlo, zhi) = Mppi3dController::local_z_bounds(pos_a, &ref_a, ga.cylinder_offset());
    esdf_a.update_if_needed_for_z_range(&view_a, pos_a, zlo, zhi, 2, 0);

    let mut ctrl_a = Mppi3dController::new();
    let mut vel_a = LtNavTwist::default();
    let mut p_a = pos_a;
    let mut yaw_a = 0.0_f64;
    for tick in 0..24 {
        match ctrl_a.step(p_a, yaw_a, vel_a, &ref_a, goal_a, None, false, 1.0 + tick as f64 * 0.05, &cfg, &view_a, &esdf_a) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                p_a[0] += twist.vx * yaw_a.cos() * 0.05;
                p_a[1] += twist.vx * yaw_a.sin() * 0.05;
                yaw_a += twist.wz * 0.05;
                p_a[2] = p_a[0] * slope_a + sh;
                vel_a = twist;
            }
            Mppi3dStepOutcome::Reached => break,
            other => panic!("0.55 rad stair with sparse pinhole blocked on tick {tick}: {other:?}"),
        }
    }
    assert!(
        p_a[0] > pos_a[0] + 0.30 && vel_a.vx > 0.15,
        "0.55 rad stair must climb forward cleanly: start_x={:.2} end_x={:.2} vel={vel_a:?}",
        pos_a[0], p_a[0]
    );

    // Part B: 0.38 rad outdoor uneven side-roll road with curbs at y=+-0.76 m (esdf ~0.70 m)
    // and two sparse-PCD known_free pinholes at x=0.45 and x=0.95 m.
    spec.lm.size_z = 56;
    let mut curb_pts = Vec::new();
    for ix in -10..=45 {
        let wx = ix as f64 * 0.08;
        for &wy in &[-0.76_f64, 0.76_f64] {
            for k in 0..8 {
                let wz = 0.15 + k as f64 * 0.08;
                curb_pts.extend_from_slice(&[wx as f32, wy as f32, wz as f32, wz as f32]);
            }
        }
    }
    let pos_b = [0.0, 0.0, sh];
    let goal_b = [3.2, 0.0, sh];
    let ref_b = [pos_b, goal_b];
    let (gb0, inf_b, meas_b, mut esdf_b) = build_scene_spec(
        &spec, &curb_pts, [1.0, 0.0, sh], pos_b, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let gb = gb0.with_body_profile(bp);
    let aabb_b = gb.aabb_min();
    let mut sup_b = vec![0u8; bytes];
    let mut kf_b = vec![0u8; bytes];
    let roll_slope = 0.38_f64.tan();
    for ix in 0..sx {
        let wx = aabb_b[0] + (ix as f64 + 0.5) * res;
        let pinhole = (0.43..=0.49).contains(&wx) || (0.93..=0.99).contains(&wx);
        for iy in 0..sy {
            let wy = aabb_b[1] + (iy as f64 + 0.5) * res;
            if wy.abs() > 0.70 { continue; }
            let fz = wy * roll_slope;
            let iz_f = ((fz - aabb_b[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            if pinhole {
                for iz in 0..iz_f.saturating_sub(3) {
                    let lin = iz * plane + iy * sx + ix;
                    kf_b[lin >> 3] |= 1u8 << (lin & 7);
                }
            } else {
                let lin = iz_f * plane + iy * sx + ix;
                sup_b[lin >> 3] |= 1u8 << (lin & 7);
            }
        }
    }
    let mut sc_b = Vec::new();
    let mut oc_b = Vec::new();
    build_z_cols_u128(&sup_b, sx, sy, sz, &mut sc_b);
    build_z_cols_u128(&meas_b, sx, sy, sz, &mut oc_b);
    let view_b = gb
        .view(ScanBitmaps { inflated: &inf_b, measured: &meas_b })
        .with_surface_layers(&sup_b, &meas_b, &kf_b)
        .with_surface_layer_cols(&sc_b, &oc_b);
    esdf_b.rebuild(&view_b, pos_b, 2, 0);

    let mut ctrl_b = Mppi3dController::new();
    let mut vel_b = LtNavTwist::default();
    let mut p_b = pos_b;
    let mut yaw_b = 0.0_f64;
    for tick in 0..24 {
        match ctrl_b.step(p_b, yaw_b, vel_b, &ref_b, goal_b, None, false, 1.0 + tick as f64 * 0.05, &cfg, &view_b, &esdf_b) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                p_b[0] += twist.vx * yaw_b.cos() * 0.05;
                p_b[1] += twist.vx * yaw_b.sin() * 0.05;
                yaw_b += twist.wz * 0.05;
                vel_b = twist;
            }
            Mppi3dStepOutcome::Reached => break,
            other => panic!("0.38 rad roll outdoor road blocked on tick {tick}: {other:?}"),
        }
    }
    assert!(
        p_b[0] > 0.35 && vel_b.vx > 0.20,
        "0.38 rad roll outdoor road must advance cleanly instead of stalling: end_x={:.2} vel={vel_b:?}",
        p_b[0]
    );
}

// P0 regression: zero physical displacement on a clear 3 m flat road at 50 Hz for 20 s
// allows 1 speculative resume (~4 s), then holds mppi_local_minima_stall continuously so
// BlockageGate escalates to REPLAN_STUCK well before 20 s; real displacement >= progress_dist_m
// clears stall_resume_anchor and restores normal cruising.
#[test]
fn zero_disp_stall_escalates() {
    use crate::recovery::{
        BlockageGate, LtNavBlockageGateInput, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
        LT_LOCAL_PLAN_STATUS_BLOCKED, LT_LOCAL_PLAN_STATUS_READY,
    };
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let sh = 0.39_f64;
    let bp = BodyProfile3d {
        support_height_m: sh,
        ..BodyProfile3d::default()
    };
    let pos0 = [0.0, 0.0, sh];
    let goal = [3.0, 0.0, sh];
    let ref_path = [pos0, goal];
    let route_xyz = [pos0[0], pos0[1], pos0[2], goal[0], goal[1], goal[2]];
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        support_height_m: sh,
        ..Mppi3dConfig::default()
    };

    let mut wall_pts = Vec::new();
    push_wall(&mut wall_pts, -1.0, 2.0, 4.0, 2.0);
    push_wall(&mut wall_pts, -1.0, -2.0, 4.0, -2.0);
    let (g0, inf, meas, mut esdf) = build_scene(&wall_pts, pos0, 0.0, Vec::new(), 0.0);
    let g = g0.with_body_profile(bp);
    let (sx_i, sy_i, sz_i) = g.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let aabb_min = g.aabb_min();
    let res = g.resolution();
    let mut sup = vec![0u8; bytes];
    let kf = vec![0u8; bytes];
    let iz_floor = ((0.0 - aabb_min[2]) / res)
        .floor()
        .clamp(0.0, (sz - 1) as f64) as usize;
    for iy in 0..sy {
        for ix in 0..sx {
            let lin = iz_floor * plane + iy * sx + ix;
            sup[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sup_cols = Vec::new();
    let mut obs_cols = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
    build_z_cols_u128(&meas, sx, sy, sz, &mut obs_cols);
    let view = g
        .view(ScanBitmaps { inflated: &inf, measured: &meas })
        .with_surface_layers(&sup, &meas, &kf)
        .with_surface_layer_cols(&sup_cols, &obs_cols);
    esdf.rebuild(&view, pos0, 2, 0);

    // Part 1: fixed pose, measured_speed = 0.0 at 50 Hz for 20 s (1,000 ticks).
    let mut ctrl = Mppi3dController::new();
    let mut gate = BlockageGate::default();
    let mut saw_stall = false;
    let mut prev_stalled = false;
    let mut resume_count = 0usize;
    let mut first_resume_s = None;
    let mut replan_stuck_s = None;
    let dt = 0.02;

    for tick in 1..=1000 {
        let now_s = tick as f64 * dt;
        let out = ctrl.step(
            pos0, 0.0, LtNavTwist::default(), &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let mut gin = LtNavBlockageGateInput {
            timestamp_s: now_s,
            local_block_replan_timeout_s: 1.50,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.90,
            robot_pos: pos0,
            robot_yaw: 0.0,
            voxel_resolution: res,
            body_velocity_valid: 1,
            ..LtNavBlockageGateInput::default()
        };
        match out {
            Mppi3dStepOutcome::Command { twist, execution_frozen, yaw_error_rad, .. } => {
                if prev_stalled {
                    resume_count += 1;
                    first_resume_s.get_or_insert(now_s);
                }
                prev_stalled = false;
                gin.plan_status = LT_LOCAL_PLAN_STATUS_READY;
                gin.plan_ready = 1;
                gin.cmd_vx = twist.vx;
                gin.cmd_vy = twist.vy;
                gin.cmd_wz = twist.wz;
                gin.execution_frozen = u8::from(execution_frozen);
                gin.heading_error_rad = yaw_error_rad;
            }
            Mppi3dStepOutcome::Blocked(reason) => {
                assert_eq!(reason, "mppi_local_minima_stall");
                saw_stall = true;
                prev_stalled = true;
                gin.plan_status = LT_LOCAL_PLAN_STATUS_BLOCKED;
                gin.local_plan_failed = 1;
            }
            Mppi3dStepOutcome::Reached => panic!("fixed pose at origin cannot reach 3 m goal"),
        }
        let gout = gate.step(&gin, Some(&view), Some(&view), &route_xyz);
        if gout.action == LT_BLOCKAGE_ACTION_REPLAN_STUCK && replan_stuck_s.is_none() {
            replan_stuck_s = Some(now_s);
        }
    }

    assert!(saw_stall, "stationary robot must trigger mppi_local_minima_stall");
    assert_eq!(
        resume_count, 1,
        "zero-displacement clear road must allow at most 1 speculative resume, got {resume_count}"
    );
    let t_res = first_resume_s.expect("first speculative resume timestamp");
    assert!(
        (3.8..=4.8).contains(&t_res),
        "first speculative resume expected around ~4.3 s, got {t_res:.2} s"
    );
    let t_replan = replan_stuck_s.expect("BlockageGate must trigger REPLAN_STUCK before 20 s");
    assert!(
        t_replan < 12.0,
        "REPLAN_STUCK must escalate promptly well before 20 s, got {t_replan:.2} s"
    );

    // Part 2 (positive control): moving >= progress_dist_m after 1st resume clears
    // stall_resume_anchor and restores normal cruising without false REPLAN_STUCK.
    let mut ctrl2 = Mppi3dController::new();
    let mut gate2 = BlockageGate::default();
    let mut pos2 = pos0;
    let mut yaw2 = 0.0_f64;
    let mut vel2 = LtNavTwist::default();
    let mut resumed_once = false;
    let mut was_stalled2 = false;
    for tick in 1..=320 {
        let now_s = tick as f64 * dt;
        let out = ctrl2.step(
            pos2, yaw2, vel2, &ref_path, goal, None, false, now_s, &cfg, &view, &esdf,
        );
        let mut gin = LtNavBlockageGateInput {
            timestamp_s: now_s,
            local_block_replan_timeout_s: 1.50,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.90,
            robot_pos: pos2,
            robot_yaw: yaw2,
            voxel_resolution: res,
            body_velocity_valid: 1,
            body_vx: vel2.vx,
            body_vy: vel2.vy,
            ..LtNavBlockageGateInput::default()
        };
        match out {
            Mppi3dStepOutcome::Command { twist, execution_frozen, yaw_error_rad, .. } => {
                if was_stalled2 {
                    resumed_once = true;
                }
                was_stalled2 = false;
                if resumed_once {
                    advance_pose(&mut pos2, &mut yaw2, &mut vel2, twist, dt, 0.12, 0.35);
                }
                gin.plan_status = LT_LOCAL_PLAN_STATUS_READY;
                gin.plan_ready = 1;
                gin.cmd_vx = twist.vx;
                gin.cmd_vy = twist.vy;
                gin.cmd_wz = twist.wz;
                gin.execution_frozen = u8::from(execution_frozen);
                gin.heading_error_rad = yaw_error_rad;
            }
            Mppi3dStepOutcome::Blocked("mppi_local_minima_stall") => {
                assert!(!resumed_once, "moving robot must not re-stall at tick {tick}");
                was_stalled2 = true;
                gin.plan_status = LT_LOCAL_PLAN_STATUS_BLOCKED;
                gin.local_plan_failed = 1;
            }
            other => panic!("unexpected outcome in positive control at tick {tick}: {other:?}"),
        }
        let gout = gate2.step(&gin, Some(&view), Some(&view), &route_xyz);
        assert_ne!(
            gout.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK,
            "moving positive control must never trigger REPLAN_STUCK at tick {tick}"
        );
    }
    assert!(resumed_once, "positive control must perform 1st speculative resume");
    assert!(
        pos2[0] > 0.50 && ctrl2.stall_resume_anchor.is_none(),
        "real displacement must clear stall_resume_anchor and resume cruise: x={:.2}, anchor={:?}",
        pos2[0], ctrl2.stall_resume_anchor
    );
}

// #11 + #13 regression: surface-layer wall graze (0.06 <= start_esdf < cyl_rad * 0.50) allows
// monotonic departure instead of freezing in start_in_collision, deep penetration (< 0.06) still
// blocks, and 3D stair escape cache reuses valid paths across climbing ticks.
#[test]
fn tight_stair_margin_and_cache() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    let bp = BodyProfile3d {
        support_height_m: 0.35,
        upper_half_length_m: 0.36,
        upper_half_width_m: 0.18,
        upper_clearance_below_m: 0.10,
        upper_clearance_above_m: 0.24,
        lower_half_length_m: 0.36,
        lower_half_width_m: 0.16,
        wheel_ground_margin_m: 0.06,
        wheelbase_half_m: 0.25,
        track_half_m: 0.14,
        max_step_height_m: 0.25,
        max_climb_pitch_rad: 0.75,
    };
    let sh = bp.support_height_m;
    let mut spec = SceneSpec {
        lm: LocalMapConfig {
            resolution_m: 0.08,
            size_x: 112,
            size_y: 112,
            size_z: 56,
            max_ray_range_m: 5.0,
            min_range_m: 0.20,
            inflation_radius_m: 0.30,
            inflate_z_min_m: -0.25,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.16,
        },
        cyl_off: 0.17,
        cyl_rad: 0.30, // cyl_rad * 0.50 = 0.15 m
        clr_below: 0.10,
        clr_above: 0.24,
        esdf_cfg: None,
    };
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.70,
        support_height_m: sh,
        ..Mppi3dConfig::default()
    };

    // Part A (#11): wall at y = -0.14 m gives start_esdf ~ 0.10 m (in [0.06, 0.15) m) while
    // +y side is wide open -> must depart toward +y instead of returning start_in_collision;
    // wall at y = -0.02 m gives start_esdf < 0.06 -> must hard-return start_in_collision.
    let mut wall_pts = Vec::new();
    push_wall(&mut wall_pts, -1.0, -0.14, 3.0, -0.14);
    let pos_g = [0.0, 0.0, sh];
    let goal_g = [2.8, 0.35, sh];
    let ref_g = [pos_g, goal_g];
    let (gg0, inf_g, meas_g, mut esdf_g) = build_scene_spec(
        &spec, &wall_pts, [0.8, 0.0, sh], pos_g, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let gg = gg0.with_body_profile(bp);
    let (sx_i, sy_i, sz_i) = gg.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let aabb_g = gg.aabb_min();
    let res = gg.resolution();
    let mut sup_g = vec![0u8; bytes];
    let kf_g = vec![0u8; bytes];
    let iz0 = ((0.0 - aabb_g[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
    for iy in 0..sy {
        for ix in 0..sx {
            let lin = iz0 * plane + iy * sx + ix;
            sup_g[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sc_g = Vec::new();
    let mut oc_g = Vec::new();
    build_z_cols_u128(&sup_g, sx, sy, sz, &mut sc_g);
    build_z_cols_u128(&meas_g, sx, sy, sz, &mut oc_g);
    let view_g = gg
        .view(ScanBitmaps { inflated: &inf_g, measured: &meas_g })
        .with_surface_layers(&sup_g, &meas_g, &kf_g)
        .with_surface_layer_cols(&sc_g, &oc_g);
    esdf_g.rebuild(&view_g, pos_g, 2, 0);
    let d_graze = esdf_g.twin_cylinder_distance_pitched(pos_g, 1.0, 0.0, 0.17, 0.0) as f64;
    assert!(
        (0.06..0.15).contains(&d_graze),
        "expected wall-graze start_esdf in [0.06, 0.15), got {d_graze:.3}"
    );

    let mut ctrl_g = Mppi3dController::new();
    match ctrl_g.step(pos_g, 0.0, LtNavTwist::default(), &ref_g, goal_g, None, false, 1.0, &cfg, &view_g, &esdf_g) {
        Mppi3dStepOutcome::Command { twist, .. } => {
            assert!(
                twist.vy > 0.0 || twist.wz > 0.0 || twist.vx > 0.0,
                "wall graze must emit departing command, got {twist:?}"
            );
        }
        other => panic!("surface-layer graze (esdf={d_graze:.3}) must not hard-block: {other:?}"),
    }

    // Deep penetration (start_esdf < 0.06) must still hard-block start_in_collision.
    let mut deep_pts = Vec::new();
    push_wall(&mut deep_pts, -1.0, 0.0, 3.0, 0.0);
    let (gd0, inf_d, meas_d, mut esdf_d) = build_scene_spec(
        &spec, &deep_pts, [0.8, 0.0, sh], pos_g, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let gd = gd0.with_body_profile(bp);
    let mut oc_d = Vec::new();
    build_z_cols_u128(&meas_d, sx, sy, sz, &mut oc_d);
    let view_d = gd
        .view(ScanBitmaps { inflated: &inf_d, measured: &meas_d })
        .with_surface_layers(&sup_g, &meas_d, &kf_g)
        .with_surface_layer_cols(&sc_g, &oc_d);
    esdf_d.rebuild(&view_d, pos_g, 2, 0);
    let mut ctrl_d = Mppi3dController::new();
    assert!(
        matches!(
            ctrl_d.step(pos_g, 0.0, LtNavTwist::default(), &ref_g, goal_g, None, false, 1.0, &cfg, &view_d, &esdf_d),
            Mppi3dStepOutcome::Blocked("start_in_collision")
        ),
        "deep penetration (< 0.06 m) must still hard-return start_in_collision"
    );

    // Part B (#13): 3D stair baffle escape path is cached and reused across climbing ticks.
    spec.cyl_rad = 0.25;
    let slope = 0.45_f64.tan();
    let mut stair_pts = Vec::new();
    // Center baffle at x = 0.90 m, y in [-0.40, 0.35] m with open +y bypass on a 25.8 deg stair.
    for iy in -5..=4 {
        let wy = iy as f64 * 0.08;
        let fz = 0.90 * slope;
        for k in 1..=7 {
            let wz = fz + k as f64 * 0.08;
            stair_pts.extend_from_slice(&[0.90, wy as f32, wz as f32, (wz - fz) as f32]);
        }
    }
    let pos_s = [0.0, 0.0, sh];
    let mut ref_s = Vec::new();
    for i in 0..=14 {
        let x = i as f64 * 0.20;
        ref_s.push([x, 0.0, x * slope + sh]);
    }
    let goal_s = *ref_s.last().unwrap();
    let (gs0, inf_s, meas_s, mut esdf_s) = build_scene_spec(
        &spec, &stair_pts, [1.2, 0.0, 0.8], pos_s, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let gs = gs0.with_body_profile(bp);
    let aabb_s = gs.aabb_min();
    let mut sup_s = vec![0u8; bytes];
    for ix in 0..sx {
        let wx = aabb_s[0] + (ix as f64 + 0.5) * res;
        let fz = wx.max(-0.5) * slope;
        let iz_f = ((fz - aabb_s[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
        for iy in 0..sy {
            let lin = iz_f * plane + iy * sx + ix;
            sup_s[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
    let mut sc_s = Vec::new();
    let mut oc_s = Vec::new();
    build_z_cols_u128(&sup_s, sx, sy, sz, &mut sc_s);
    build_z_cols_u128(&meas_s, sx, sy, sz, &mut oc_s);
    let view_s = gs
        .view(ScanBitmaps { inflated: &inf_s, measured: &meas_s })
        .with_surface_layers(&sup_s, &meas_s, &kf_g)
        .with_surface_layer_cols(&sc_s, &oc_s);
    let (zlo, zhi) = Mppi3dController::local_z_bounds(pos_s, &ref_s, gs.cylinder_offset());
    esdf_s.update_if_needed_for_z_range(&view_s, pos_s, zlo, zhi, 2, 0);

    let mut ctrl_s = Mppi3dController::new();
    ctrl_s.extract_local_reference(pos_s, &ref_s, goal_s);
    let (_, found0, _) = ctrl_s.append_local_escape_seeds(
        0, pos_s, 0.0, 0.0, 1.0, 0.0, 0.25, 0.17, 0.0, None, false, true,
        ActuatorModel::quadruped_default(), [0.0; 3], 0.50, 0.28, 0.85, 1.00, false,
        None, None, &view_s, &esdf_s,
    );
    assert!(found0, "3D stair baffle must find an escape path");
    assert_eq!(ctrl_s.escape_searches(), 1);
    for tick in 1..=5 {
        let p_t = [tick as f64 * 0.03, 0.0, tick as f64 * 0.03 * slope + sh];
        let (_, found_t, _) = ctrl_s.append_local_escape_seeds(
            0, p_t, 0.0, tick as f64 * 0.03, 1.0, 0.0, 0.25, 0.17, 0.0, None, false, true,
            ActuatorModel::quadruped_default(), [0.0; 3], 0.50, 0.28, 0.85, 1.00 + tick as f64 * 0.02, false,
            None, None, &view_s, &esdf_s,
        );
        assert!(found_t, "3D stair escape cache must remain valid on climbing tick {tick}");
        assert_eq!(ctrl_s.escape_searches(), 1, "climbing tick {tick} must hit 3D escape cache");
    }
}

// ZOH warm-start advances at exact 1x wall time (50 Hz dt=0.02, 10 Hz dt=0.10) and no-ops on dt=0.
#[test]
fn warm_start_zoh_shift() {
    let mut seq = [[0.0; 3]; HORIZON_STEPS];
    for (t, u) in seq.iter_mut().enumerate() {
        let f = t as f64;
        *u = [0.05 * f, -0.02 * f, 0.10 * (f - 5.0)];
    }

    // Frozen / non-positive / non-finite dt must be a strict no-op.
    let mut ctrl = Mppi3dController::new();
    ctrl.u_seq = seq;
    for dt in [0.0, -0.05, f64::NAN, f64::INFINITY] {
        ctrl.advance_warm_start(dt);
        assert_eq!(ctrl.u_seq, seq, "non-positive/non-finite dt={dt:?} must not shift u_seq");
    }

    // 50 Hz (dt=0.02 -> frac=0.20): exact ZOH blend 0.8*u[t] + 0.2*u[t+1], tail held.
    ctrl.advance_warm_start(0.02);
    for t in 0..(HORIZON_STEPS - 1) {
        for ax in 0..3 {
            let exp = 0.8 * seq[t][ax] + 0.2 * seq[t + 1][ax];
            assert!(
                (ctrl.u_seq[t][ax] - exp).abs() < 1e-12,
                "50 Hz shift mismatch at t={t} ax={ax}: got {}, exp {exp}",
                ctrl.u_seq[t][ax]
            );
        }
    }
    assert_eq!(ctrl.u_seq[HORIZON_STEPS - 1], seq[HORIZON_STEPS - 1]);

    // 10 Hz (dt=0.10 -> exact 1-slot shift matching legacy horizon step).
    ctrl.u_seq = seq;
    ctrl.advance_warm_start(HORIZON_DT_S);
    assert_eq!(&ctrl.u_seq[..(HORIZON_STEPS - 1)], &seq[1..HORIZON_STEPS]);
    assert_eq!(ctrl.u_seq[HORIZON_STEPS - 1], seq[HORIZON_STEPS - 1]);

    // Multi-slot + fractional shift (dt=0.15 -> whole=1, frac=0.5).
    ctrl.u_seq = seq;
    ctrl.advance_warm_start(0.15);
    for t in 0..(HORIZON_STEPS - 2) {
        for ax in 0..3 {
            let exp = 0.5 * seq[t + 1][ax] + 0.5 * seq[t + 2][ax];
            assert!((ctrl.u_seq[t][ax] - exp).abs() < 1e-12);
        }
    }
    assert_eq!(ctrl.u_seq[HORIZON_STEPS - 2], seq[HORIZON_STEPS - 1]);
    assert_eq!(ctrl.u_seq[HORIZON_STEPS - 1], seq[HORIZON_STEPS - 1]);
}
