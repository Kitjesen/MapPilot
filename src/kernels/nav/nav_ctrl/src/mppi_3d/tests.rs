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

// High-speed approach to a sudden static obstacle under 20 Hz first-order actuator lag must
// never have `shape_command` slew-clamp away an `eval_exact`-verified brake/evasion command.
#[test]
fn lag_braking_narrow_obstacle_safe() {
    let cfg = Mppi3dConfig {
        max_speed_mps: 0.80,
        max_accel_mps2: 0.80,
        ..Mppi3dConfig::default()
    };
    let alpha = cfg.actuator.lag_alpha(0.05);
    let pos0 = [0.0, 0.0, 0.45];
    let vel0 = LtNavTwist { vx: 0.70, vy: 0.0, wz: 0.0 };
    let ref_path = [pos0, [2.5, 0.0, 0.45]];
    let goal = [2.5, 0.0, 0.45];

    for &(label, x_obs, y_half, warm) in &[
        ("open_x062_cold", 0.62_f64, 0.10_f64, false),
        ("wall_x054_warm", 0.54_f64, 1.50_f64, true),
    ] {
        let mut pts = Vec::new();
        push_wall(&mut pts, x_obs as f32, (-y_half) as f32, (x_obs + 0.06) as f32, y_half as f32);
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos0, 0.0, Vec::new(), 0.0);
        let view0 = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        assert_eq!(view0.cylinder_occupancy(pos0, 0.0), 0, "{label}: must start non-overlapping");

        let mut ctrl = Mppi3dController::new();
        if warm {
            let (eg, einf, emeas, eesdf) = build_scene(&[], [-0.035, 0.0, 0.45], 0.0, Vec::new(), 0.0);
            let eview = eg.view(ScanBitmaps { inflated: &einf, measured: &emeas });
            let eref = [[-0.035, 0.0, 0.45], goal];
            ctrl.sync_last_cmd(vel0);
            let _ = ctrl.step([-0.035, 0.0, 0.45], 0.0, vel0, &eref, goal, None, false, 0.95, &cfg, &eview, &eesdf);
            ctrl.record_applied(vel0);
        } else {
            ctrl.sync_last_cmd(vel0);
        }

        let (mut pos, mut yaw, mut vel) = (pos0, 0.0_f64, vel0);
        for tick in 0..10 {
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            esdf.update_if_needed(&view, pos, 1, 0);
            let cmd = match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, 1.0 + tick as f64 * 0.05, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Command { twist, .. } => twist,
                Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
                Mppi3dStepOutcome::Reached => break,
            };
            let eff = cfg.actuator.effective_twist([cmd.vx, cmd.vy, cmd.wz]);
            vel.vx += alpha * (eff[0] - vel.vx);
            vel.vy += alpha * (eff[1] - vel.vy);
            vel.wz += alpha * (eff[2] - vel.wz);
            let (sy, cy) = yaw.sin_cos();
            pos[0] += (vel.vx * cy - vel.vy * sy) * 0.05;
            pos[1] += (vel.vx * sy + vel.vy * cy) * 0.05;
            yaw += vel.wz * 0.05;
            ctrl.record_applied(cmd);
            assert_eq!(
                view.cylinder_occupancy(pos, yaw),
                0,
                "{label}: actuator-lag collision at tick {tick} pos=({:.3},{:.3}) vel=({:.2},{:.2}) cmd=({:.2},{:.2})",
                pos[0], pos[1], vel.vx, vel.vy, cmd.vx, cmd.vy
            );
        }
    }
}

// Per-tick Xorshift64 noise refreshes across consecutive ticks while remaining deterministic
// across fresh controllers, and the ESS-floor softmax guard maintains healthy ESS (>= 6).
#[test]
fn per_tick_noise_and_ess() {
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.70, 4.0, 0.70);
    push_wall(&mut pts, -0.5, -0.70, 4.0, -0.70);
    let pos = [0.0, 0.0, 0.45];
    let goal = [3.2, 0.0, 0.45];
    let ref_path = [pos, goal];
    let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
    let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
    let cfg = Mppi3dConfig::default();

    // Direct noise draw refresh + determinism across controllers.
    let center = [[0.4, 0.0, 0.0]; HORIZON_STEPS];
    let mut a = Mppi3dController::new();
    let mut b = Mppi3dController::new();
    a.append_noise_candidates(0, 32, &center, -0.25, 0.8, 0.28, 1.2);
    let tick1_a = a.candidates[0];
    a.append_noise_candidates(0, 32, &center, -0.25, 0.8, 0.28, 1.2);
    let tick2_a = a.candidates[0];
    assert_ne!(tick1_a, tick2_a, "consecutive ticks must draw fresh noise trajectories");
    b.append_noise_candidates(0, 32, &center, -0.25, 0.8, 0.28, 1.2);
    assert_eq!(tick1_a, b.candidates[0], "fresh controllers must draw identical tick-1 noise");

    // Healthy ESS across closed-loop corridor ticks (avoids ESS ~ 1 discrete seed jumping).
    let mut ctrl = Mppi3dController::new();
    let mut min_ess = f64::INFINITY;
    for tick in 1..=10 {
        let out = ctrl.step(
            pos, 0.0, LtNavTwist { vx: 0.35, vy: 0.0, wz: 0.0 },
            &ref_path, goal, None, false, tick as f64 * 0.02, &cfg, &view, &esdf,
        );
        assert!(matches!(out, Mppi3dStepOutcome::Command { .. }), "tick {tick}: {out:?}");
        min_ess = min_ess.min(ctrl.last_ess());
    }
    assert!(min_ess >= 6.0, "expected healthy ESS >= 6.0 on open corridor, got min_ess={min_ess:.2}");
}

// Tight dead-end landing pocket (not in_start_margin, forward & in-place spin blocked by walls)
// must escape via bounded reverse micro-backout instead of deadlocking with mppi_no_feasible_rollout.
#[test]
fn tight_doorway_micro_backout() {
    let mut pts = Vec::new();
    // Narrow 0.86 m pocket ahead (x in [-0.4, 0.56], y in [-0.43, 0.43]) opening to a wide
    // cross-hallway for x < -0.45 where the chassis (length ~0.96 m) has room to turn around.
    push_wall(&mut pts, -0.45, 0.43, 0.56, 0.43);
    push_wall(&mut pts, -0.45, -0.43, 0.56, -0.43);
    push_wall(&mut pts, 0.56, -0.43, 0.56, 0.43);
    push_wall(&mut pts, -2.6, 1.50, -0.45, 1.50);
    push_wall(&mut pts, -2.6, -1.50, -0.45, -1.50);
    push_wall(&mut pts, -0.45, 0.43, -0.45, 1.50);
    push_wall(&mut pts, -0.45, -1.50, -0.45, -0.43);

    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let goal = [-1.8, 0.70, 0.45];
    let ref_path = [[0.0, 0.0, 0.45], [-0.95, 0.0, 0.45], goal];
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let cfg = Mppi3dConfig {
        max_lateral_mps: 0.0,
        rect_half_extents: Some([0.46, 0.28]),
        ..Mppi3dConfig::default()
    };
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let (mut saw_rev, mut backed_out, mut blocked_ticks) = (false, false, 0usize);
    for tick in 1..=250 {
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.update_if_needed(&view, pos, 1, 0);
        if tick == 1 {
            assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "must start clear (not in_start_margin)");
        }
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, tick as f64 * 0.02, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(
                    twist.vx >= -bounded_reverse_limit(cfg.max_speed_mps) - 1e-6,
                    "reverse vx={:.3} exceeded bounded limit",
                    twist.vx
                );
                saw_rev |= twist.vx < -0.02;
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, 0.02, 0.10, 0.0);
                assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "static collision at tick {tick} pos={pos:?}");
                if pos[0] < -0.55 {
                    backed_out = true;
                    break;
                }
            }
            Mppi3dStepOutcome::Reached => {
                backed_out = true;
                break;
            }
            Mppi3dStepOutcome::Blocked(_) => {
                blocked_ticks += 1;
            }
        }
    }
    assert!(
        saw_rev && backed_out && blocked_ticks == 0,
        "must escape tight pocket via bounded reverse micro-backout: saw_rev={saw_rev} backed_out={backed_out} blocked={blocked_ticks} end={pos:?}"
    );
}

// Open paths strongly prefer forward travel (zero unintended reversing), while a confirmed
// rear 3D cliff/drop blocks backing up over the edge.
#[test]
fn forward_pref_and_rear_cliff() {
    use lingtu_nav_geom::scan_grid::{build_z_cols_u128, BodyProfile3d};

    // Part A: open corridor must drive purely forward without unintended reverse ticks.
    let mut pts = Vec::new();
    push_wall(&mut pts, -0.5, 0.80, 4.0, 0.80);
    push_wall(&mut pts, -0.5, -0.80, 4.0, -0.80);
    let mut pos = [0.0, 0.0, 0.45];
    let mut yaw = 0.0_f64;
    let goal = [2.4, 0.0, 0.45];
    let ref_path = [pos, goal];
    let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
    let cfg = Mppi3dConfig::default();
    let mut ctrl = Mppi3dController::new();
    let mut vel = LtNavTwist::default();
    let mut reached = false;
    for tick in 1..=260 {
        grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        esdf.update_if_needed(&view, pos, 1, 0);
        match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, tick as f64 * 0.02, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.vx >= -1e-6, "open path must never reverse: tick={tick} {twist:?}");
                advance_pose(&mut pos, &mut yaw, &mut vel, twist, 0.02, 0.10, 0.45);
            }
            Mppi3dStepOutcome::Reached => {
                reached = true;
                break;
            }
            Mppi3dStepOutcome::Blocked(r) => panic!("open corridor blocked at tick {tick}: {r}"),
        }
    }
    assert!(reached, "open corridor must reach goal cleanly, end={pos:?}");

    // Part B: 3D surface layers with front barricade + side walls + confirmed rear cliff drop
    // (known_free below floor for x < -0.28 m) must reject reverse trajectories over the cliff.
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
    let spec = SceneSpec {
        lm: LocalMapConfig {
            resolution_m: 0.08,
            size_x: 80,
            size_y: 80,
            size_z: 40,
            max_ray_range_m: 5.0,
            min_range_m: 0.20,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.25,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.16,
        },
        cyl_off: 0.17,
        cyl_rad: 0.25,
        clr_below: 0.10,
        clr_above: 0.24,
        esdf_cfg: None,
    };
    let mut box_pts = Vec::new();
    push_wall(&mut box_pts, -0.45, 0.32, 0.55, 0.32);
    push_wall(&mut box_pts, -0.45, -0.32, 0.55, -0.32);
    push_wall(&mut box_pts, 0.45, -0.32, 0.45, 0.32);
    let cpos = [0.0, 0.0, sh];
    let cgoal = [-1.5, 0.0, sh];
    let cref = [cpos, cgoal];
    let (cg0, cinf, cmeas, mut cesdf) = build_scene_spec(
        &spec, &box_pts, [0.0, 0.0, sh], cpos, 0.0, Vec::new(), Vec::new(), 0.0,
    );
    let cg = cg0.with_body_profile(bp);
    let (sx_i, sy_i, sz_i) = cg.dimensions();
    let (sx, sy, sz) = (sx_i as usize, sy_i as usize, sz_i as usize);
    let plane = sx * sy;
    let bytes = (plane * sz).div_ceil(8);
    let aabb = cg.aabb_min();
    let res = cg.resolution();
    let iz_floor = ((0.0 - aabb[2]) / res).floor().clamp(4.0, (sz - 1) as f64) as usize;
    let mut sup = vec![0u8; bytes];
    let mut kf = vec![0u8; bytes];
    let cliff_x = -0.26;
    for ix in 0..sx {
        let wx = aabb[0] + (ix as f64 + 0.5) * res;
        for iy in 0..sy {
            if wx >= cliff_x {
                let lin = iz_floor * plane + iy * sx + ix;
                sup[lin >> 3] |= 1u8 << (lin & 7);
            } else {
                for iz in 0..iz_floor {
                    let lin = iz * plane + iy * sx + ix;
                    kf[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
    }
    let mut sc = Vec::new();
    let mut oc = Vec::new();
    build_z_cols_u128(&sup, sx, sy, sz, &mut sc);
    build_z_cols_u128(&cmeas, sx, sy, sz, &mut oc);
    let cview = cg
        .view(ScanBitmaps { inflated: &cinf, measured: &cmeas })
        .with_surface_layers(&sup, &cmeas, &kf)
        .with_surface_layer_cols(&sc, &oc);
    cesdf.rebuild(&cview, cpos, 2, 0);

    let ccfg = Mppi3dConfig {
        max_lateral_mps: 0.0,
        support_height_m: sh,
        ..Mppi3dConfig::default()
    };
    let mut cctrl = Mppi3dController::new();
    let mut rpos = cpos;
    let mut ryaw = 0.0_f64;
    let mut rvel = LtNavTwist::default();
    for tick in 1..=60 {
        match cctrl.step(rpos, ryaw, rvel, &cref, cgoal, None, false, tick as f64 * 0.02, &ccfg, &cview, &cesdf) {
            Mppi3dStepOutcome::Blocked(_) => break,
            Mppi3dStepOutcome::Command { twist, .. } => {
                advance_pose(&mut rpos, &mut ryaw, &mut rvel, twist, 0.02, 0.10, 0.0);
                let rear_wheel_x = rpos[0] - bp.wheelbase_half_m * ryaw.cos();
                assert!(
                    rear_wheel_x >= cliff_x - res,
                    "tick {tick}: must NEVER back rear wheels over cliff: rear_x={rear_wheel_x:.3} cliff_x={cliff_x:.3} {twist:?}"
                );
            }
            Mppi3dStepOutcome::Reached => panic!("must not report Reached across rear cliff"),
        }
    }
}
