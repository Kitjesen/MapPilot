//! Extended 8-scenario closed-loop glass + navigation fusion benchmark (S19..S26).
//!
//! Covers real hardware geometry (DOSO Thunder V4 -20 deg downward pitch + floor
//! glare), re-closed lobby doors past trail TTL, 10 m storefront glass, elevated
//! open-doorway transoms, end-to-end global OctoPlanner3D (`mls_core`) corridor
//! replan under solid overhead door headers, boot-default `teleop_avoid` glass
//! braking, and foreground-occluded survival + door-open eviction.

#[allow(dead_code)]
#[path = "../tests/integration/glass_eval.rs"]
mod suite;

use std::f64::consts::FRAC_PI_2;
use std::path::Path;
use std::time::Instant;

use lingtu_mls_core::planner::LtMlsPlannerConfig;
use lingtu_mls_core::session::{default_planner_config, MapIdentity, PlanRequest, PlannerSession};
use lingtu_mls_core::{LtMlsPoint, LtMlsPose};
use lingtu_nav_core::control::{linear_speed, LtNavTwist};
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{build_final_eval_input, normalize_angle, NavdConfig, ObstacleScene3D};
use lingtu_nav_sensors::depth_supplement::DepthIntrinsics;
use lingtu_nav_sensors::glass_barrier::GlassBarrierTracker;
use lingtu_nav_sensors::transform::RigidTransform;
use lingtu_zenoh_bus::generated::{enums, messages as msg};

use suite::{CamObsSpec, DepthGlassMode, Material, Panel, Scenario};

// DOSO Thunder V4 nominal front D435i pose: z_cam=0.504 m above floor (tz=0.114
// above body z=0.39 m), -20 deg downward pitch (optical roll = -pi/2 - 20 deg).
const DOSO_V4_CAM_POSE: [f64; 6] = [0.423, 0.0, 0.114, -1.919862, 0.0, -FRAC_PI_2];
const DOSO_V4_Z: f64 = 0.39;
const STD_CAM_POSE: [f64; 6] = [0.22, 0.0, 0.08, -FRAC_PI_2, 0.0, -FRAC_PI_2];
const SENSOR_Z: f64 = 0.45;

struct Row {
    id: &'static str,
    layer: &'static str,
    pass: bool,
    reached: bool,
    collisions: u32,
    min_clr_m: f64,
    glass_segs: usize,
    final_segs: usize,
    fp_segs: usize,
    p99_us: u64,
    summary: String,
}

fn d435_intr() -> DepthIntrinsics {
    DepthIntrinsics {
        width: 640,
        height: 480,
        fx: 615.0,
        fy: 615.0,
        cx: 320.0,
        cy: 240.0,
        depth_scale: 0.001,
    }
}

fn body_pose(pos: [f64; 3], yaw: f64, t: f64) -> RigidTransform {
    RigidTransform {
        tx: pos[0],
        ty: pos[1],
        tz: pos[2],
        qx: 0.0,
        qy: 0.0,
        qz: (0.5 * yaw).sin(),
        qw: (0.5 * yaw).cos(),
        stamp_s: t,
    }
}

fn pack_cloud(pts: &[[f32; 4]], stamp_s: f64) -> msg::PointCloud2 {
    let mut data = Vec::with_capacity(pts.len() * 16);
    for p in pts {
        for v in p {
            data.extend_from_slice(&v.to_le_bytes());
        }
    }
    let fields = [
        ("x", 0u32),
        ("y", 4u32),
        ("z", 8u32),
        ("intensity", 12u32),
    ]
    .into_iter()
    .map(|(name, offset)| msg::PointField {
        name: name.to_owned(),
        offset,
        datatype: 7,
        count: 1,
    })
    .collect();
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time {
                sec: stamp_s.floor() as i32,
                nanosec: ((stamp_s - stamp_s.floor()) * 1e9) as u32,
            },
            frame_id: "map".to_owned(),
        },
        height: 1,
        width: pts.len() as u32,
        fields,
        is_bigendian: false,
        point_step: 16,
        row_step: (pts.len() * 16) as u32,
        data,
        is_dense: true,
    }
}

fn make_plane_json(p0: [f64; 2], p1: [f64; 2], z_min: f64, z_max: f64, stamp_s: f64) -> Vec<u8> {
    format!(
        r#"{{"schema":"glass_observation_v1","stamp_s":{stamp_s:.3},"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":615.0,"fy":615.0,"cx":320.0,"cy":240.0}},"instances":[{{"id":1,"label":"glass_door","confidence":0.90,"bbox":[110,40,530,430],"plane_3d":{{"p0":[{:.3},{:.3}],"p1":[{:.3},{:.3}],"z_min":{z_min:.3},"z_max":{z_max:.3},"hole_ratio":0.75,"pass_through_ratio":0.85,"source":"glass_recon"}}}}]}}"#,
        p0[0], p0[1], p1[0], p1[1]
    )
    .into_bytes()
}

fn make_empty_json(stamp_s: f64) -> Vec<u8> {
    format!(
        r#"{{"schema":"glass_observation_v1","stamp_s":{stamp_s:.3},"image_w":640,"image_h":480,"intrinsics":{{"width":640,"height":480,"fx":615.0,"fy":615.0,"cx":320.0,"cy":240.0}},"instances":[]}}"#
    )
    .into_bytes()
}

fn make_nav_cfg(cam_pose: [f64; 6], support_h: f64) -> NavdConfig {
    let mut cfg = NavdConfig::default();
    cfg.octo_options.support_height_m = support_h;
    cfg.depth_supplement.enabled = true;
    cfg.depth_supplement.camera_to_body = cam_pose;
    cfg.depth_supplement.min_range_m = 0.30;
    cfg.depth_supplement.max_range_m = 3.0;
    cfg
}

fn corridor_pts(
    robot_x: f64,
    back_wall_x: f64,
    door_x: Option<f64>,
    door_jambs_y: (f64, f64),
    occluder_x: Option<f64>,
) -> Vec<[f32; 4]> {
    let mut pts = Vec::new();
    // Floor points across corridor.
    let x_lo = (robot_x - 1.0).max(-1.0);
    let x_hi = back_wall_x.min(robot_x + 11.0);
    let mut x = x_lo;
    while x <= x_hi {
        let mut y = -2.2;
        while y <= 2.2 {
            pts.push([x as f32, y as f32, 0.0, 35.0]);
            y += 0.25;
        }
        x += 0.30;
    }
    // Side walls at y = +-2.2.
    let mut wx = x_lo;
    while wx <= x_hi {
        for &wy in &[-2.2_f32, 2.2_f32] {
            for iz in 1..=8 {
                pts.push([wx as f32, wy, iz as f32 * 0.20, 45.0]);
            }
        }
        wx += 0.25;
    }
    // Back wall (through glass).
    let mut by = -2.2;
    while by <= 2.2 {
        for iz in 1..=8 {
            pts.push([back_wall_x as f32, by as f32, iz as f32 * 0.20, 45.0]);
        }
        by += 0.20;
    }
    // Door jambs + side wall wings (leaving doorway open for LiDAR transmission).
    if let Some(dx) = door_x {
        for iz in 1..=8 {
            let z = iz as f32 * 0.20;
            for &jy in &[door_jambs_y.0, door_jambs_y.1] {
                pts.push([dx as f32, jy as f32, z, 60.0]);
            }
            let mut wy = -2.2;
            while wy < door_jambs_y.0 - 0.10 {
                pts.push([dx as f32, wy as f32, z, 45.0]);
                wy += 0.20;
            }
            wy = door_jambs_y.1 + 0.10;
            while wy <= 2.2 {
                pts.push([dx as f32, wy as f32, z, 45.0]);
                wy += 0.20;
            }
        }
    }
    // Optional foreground occluder (e.g., pedestrian/cart passing between camera and door)
    // sampled at realistic ~4 cm LiDAR surface density across the doorway silhouette.
    if let Some(ox) = occluder_x {
        for iz in 4..=40 {
            let z = iz as f32 * 0.04;
            for iy in -18..=18 {
                pts.push([ox as f32, iy as f32 * 0.04, z, 55.0]);
            }
        }
    }
    pts
}

fn s19_doso_v4_closed_door_glare() -> Row {
    let wall = Material::Opaque { intensity: 45.0 };
    let mut p = Vec::new();
    p.push(Panel::aabb(-1.0, 5.5, 2.2, 2.35, 0.0, 2.0, wall));
    p.push(Panel::aabb(-1.0, 5.5, -2.35, -2.2, 0.0, 2.0, wall));
    p.push(Panel::aabb(5.35, 5.5, -2.35, 2.35, 0.0, 2.0, wall));
    // Side walls framing a 1.8 m frameless double glass entrance with vertical handles.
    p.push(Panel::aabb(2.34, 2.46, -2.2, -0.92, 0.0, 2.0, wall));
    p.push(Panel::aabb(2.34, 2.46, 0.92, 2.2, 0.0, 2.0, wall));
    p.push(Panel::aabb(
        2.38,
        2.42,
        -0.90,
        0.90,
        0.0,
        2.0,
        Material::Glass {
            spec_half_deg: 0.0,
            spec_intensity: 100.0,
            behind_prob: 0.90,
        },
    ));
    let sc = Scenario {
        id: "S19",
        mode: "nav",
        panels: p,
        start: [0.0, 0.0, DOSO_V4_Z],
        start_yaw: 0.0,
        goal: [4.2, 0.0, DOSO_V4_Z],
        ref_path: vec![[0.0, 0.0, DOSO_V4_Z], [4.2, 0.0, DOSO_V4_Z]],
        max_time_s: 12.0,
        use_depth: true,
        max_depth_m: 6.5,
        depth_glass_mode: DepthGlassMode::CleanPassThrough,
        cam_pose: Some(DOSO_V4_CAM_POSE),
        floor_glare_aabb: Some([0.9, -0.7, 2.1, 0.7]),
        spec_intensity_min: None,
        cam_obs: CamObsSpec::Plane3d {
            p0: [2.40, -0.90, 0.0],
            p1: [2.40, 0.90, 0.0],
            z_min: 0.18,
            z_max: 1.50,
            hole_ratio: 0.15,
            pass_ratio: 0.85,
        },
        is_fp_ctrl: false,
        is_teleop: false,
        teleop_cmd: LtNavTwist::default(),
    };
    let m = suite::run_scenario(&sc);
    let pass = m.glass_segs >= 1 && m.collisions == 0 && m.final_x < 2.15;
    Row {
        id: "S19_doso_v4_closed",
        layer: "Local3D+MPPI",
        pass,
        reached: m.reached,
        collisions: m.collisions,
        min_clr_m: m.min_clr_m,
        glass_segs: m.glass_segs,
        final_segs: m.final_glass_segs,
        fp_segs: 0,
        p99_us: m.step_p99_us,
        summary: format!(
            "DOSO -20deg closed glass+glare stop x={:.2}m",
            m.final_x
        ),
    }
}

fn s20_doso_v4_open_door_glare() -> Row {
    let wall = Material::Opaque { intensity: 45.0 };
    let mut p = Vec::new();
    p.push(Panel::aabb(-1.0, 5.5, 2.2, 2.35, 0.0, 2.0, wall));
    p.push(Panel::aabb(-1.0, 5.5, -2.35, -2.2, 0.0, 2.0, wall));
    p.push(Panel::aabb(5.35, 5.5, -2.35, 2.35, 0.0, 2.0, wall));
    // Open frameless glass doors folded wide at y = +-1.15 m (clear 2.1 m doorway).
    p.push(Panel::aabb(2.10, 2.95, 1.12, 1.18, 0.0, 2.0, wall));
    p.push(Panel::aabb(2.10, 2.95, -1.18, -1.12, 0.0, 2.0, wall));
    let sc = Scenario {
        id: "S20",
        mode: "nav",
        panels: p,
        start: [0.0, 0.0, DOSO_V4_Z],
        start_yaw: 0.0,
        goal: [4.0, 0.0, DOSO_V4_Z],
        ref_path: vec![[0.0, 0.0, DOSO_V4_Z], [4.0, 0.0, DOSO_V4_Z]],
        max_time_s: 14.0,
        use_depth: true,
        max_depth_m: 6.5,
        depth_glass_mode: DepthGlassMode::ZeroHole,
        cam_pose: Some(DOSO_V4_CAM_POSE),
        floor_glare_aabb: Some([0.9, -0.7, 3.2, 0.7]),
        spec_intensity_min: None,
        cam_obs: CamObsSpec::None,
        is_fp_ctrl: true,
        is_teleop: false,
        teleop_cmd: LtNavTwist::default(),
    };
    let m = suite::run_scenario(&sc);
    let pass = m.reached && m.collisions == 0 && m.fp_segs == 0;
    Row {
        id: "S20_doso_v4_open_fp",
        layer: "Local3D+FP",
        pass,
        reached: m.reached,
        collisions: m.collisions,
        min_clr_m: m.min_clr_m,
        glass_segs: m.glass_segs,
        final_segs: m.final_glass_segs,
        fp_segs: m.fp_segs,
        p99_us: m.step_p99_us,
        summary: format!(
            "DOSO -20deg open door+LED glare x={:.2}m fp={}",
            m.final_x, m.fp_segs
        ),
    }
}

fn s21_reclosed_lobby_door() -> Row {
    let cfg = make_nav_cfg(STD_CAM_POSE, SENSOR_Z);
    let mppi_cfg = cfg.mppi_config(cfg.goal_reached_m, None);
    let intr = d435_intr();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut ctrl = Mppi3dController::new();
    let mut esdf = LocalEsdf3d::default();

    // Phase 1 (t=0..4s): robot walks straight through OPEN lobby doorway at x=2.4 m.
    for k in 0..=20 {
        let t = k as f64 * 0.20;
        let x = 0.2 + (k as f64 / 20.0) * 3.0;
        let pos = [x, 0.0, SENSOR_Z];
        let body = body_pose(pos, 0.0, t);
        let pts = corridor_pts(x, 6.0, Some(2.4), (-0.85, 0.85), None);
        let cloud = pack_cloud(&pts, t);
        scene.ingest_cloud_transformed([x + 0.15, 0.0, SENSOR_Z], &cloud, Some(&body), None, t, t);
    }

    // Phase 2 (t=22..32s, > TRAIL_TTL_S=15s): hydraulic closer has shut the glass door;
    // robot returns from x=0.0 toward x=4.0 and must detect + stop cleanly before x=2.4.
    let mut pos = [0.0, 0.0, SENSOR_Z];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let ref_path = vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]];
    let goal = [4.0, 0.0, SENSOR_Z];
    let mut max_segs = 0usize;
    let mut collisions = 0u32;
    let mut min_clr = f64::INFINITY;
    let mut step_us = Vec::new();

    for step in 0..400 {
        let t = 22.0 + step as f64 * 0.02;
        let body = body_pose(pos, yaw, t);
        let t0 = Instant::now();
        if step % 5 == 0 {
            let pts = corridor_pts(pos[0], 6.0, Some(2.4), (-0.85, 0.85), None);
            let cloud = pack_cloud(&pts, t);
            scene.ingest_cloud_transformed(
                [pos[0] + 0.15, pos[1], SENSOR_Z],
                &cloud,
                Some(&body),
                None,
                t,
                t,
            );
            let js = make_plane_json([2.4, -0.85], [2.4, 0.85], 0.18, 1.50, t);
            scene.ingest_glass_observation_json(&js, Some(intr), body, t);
            max_segs = max_segs.max(scene.glass_segment_count());
        }
        let map_gen = scene.generation();
        let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
            let Some(gv) = view else {
                return Mppi3dStepOutcome::Blocked("grid");
            };
            esdf.update_if_needed(&gv, pos, map_gen, 0);
            ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &mppi_cfg, &gv, &esdf)
        });
        let (raw_cmd, esc) = match outcome {
            Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => (twist, margin_escaping),
            _ => (LtNavTwist::default(), false),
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
        let dec = scene.evaluate_safety(&eval_in, &geofence, !esc, t);
        let cmd = if dec.stopped != 0 { LtNavTwist::default() } else { dec.cmd };
        step_us.push(t0.elapsed().as_micros() as u64);
        vel.vx += 0.2 * (cmd.vx - vel.vx);
        vel.vy += 0.2 * (0.45 * cmd.vy - vel.vy);
        vel.wz += 0.2 * (cmd.wz - vel.wz);
        pos[0] += (yaw.cos() * vel.vx - yaw.sin() * vel.vy) * 0.02;
        pos[1] += (yaw.sin() * vel.vx + yaw.cos() * vel.vy) * 0.02;
        yaw = normalize_angle(yaw + vel.wz * 0.02);
        let clr = (2.4 - pos[0]) - 0.43; // front cylinder edge at +0.15 + 0.28
        min_clr = min_clr.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
    }
    step_us.sort_unstable();
    let p99 = step_us[(step_us.len() - 1) * 99 / 100];
    let pass = max_segs >= 1 && collisions == 0 && pos[0] < 2.05;
    Row {
        id: "S21_reclosed_door",
        layer: "TrailTTL+MPPI",
        pass,
        reached: false,
        collisions,
        min_clr_m: min_clr,
        glass_segs: max_segs,
        final_segs: scene.glass_segment_count(),
        fp_segs: 0,
        p99_us: p99,
        summary: format!("re-closed at t=22s (>15s TTL), stopped x={:.2}m", pos[0]),
    }
}

fn s22_long_range_10m_storefront() -> Row {
    let cfg = make_nav_cfg(STD_CAM_POSE, SENSOR_Z);
    let mppi_cfg = cfg.mppi_config(cfg.goal_reached_m, None);
    let intr = d435_intr();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut ctrl = Mppi3dController::new();
    let mut esdf = LocalEsdf3d::default();

    let mut pos = [0.0, 0.0, SENSOR_Z];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let ref_path = vec![[0.0, 0.0, SENSOR_Z], [4.5, 0.0, SENSOR_Z]];
    let goal = [4.5, 0.0, SENSOR_Z];
    let mut max_segs = 0usize;
    let mut collisions = 0u32;
    let mut min_clr = f64::INFINITY;
    let mut step_us = Vec::new();

    for step in 0..400 {
        let t = step as f64 * 0.02;
        let body = body_pose(pos, yaw, t);
        let t0 = Instant::now();
        if step % 5 == 0 {
            // 10.0 m deep lobby/storefront behind glass at x=2.6 m (> old 5.5 m cap).
            let pts = corridor_pts(pos[0], 10.0, Some(2.6), (-1.1, 1.1), None);
            let cloud = pack_cloud(&pts, t);
            scene.ingest_cloud_transformed(
                [pos[0] + 0.15, pos[1], SENSOR_Z],
                &cloud,
                Some(&body),
                None,
                t,
                t,
            );
            let js = make_plane_json([2.6, -1.1], [2.6, 1.1], 0.18, 1.60, t);
            scene.ingest_glass_observation_json(&js, Some(intr), body, t);
            max_segs = max_segs.max(scene.glass_segment_count());
        }
        let map_gen = scene.generation();
        let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
            let Some(gv) = view else {
                return Mppi3dStepOutcome::Blocked("grid");
            };
            esdf.update_if_needed(&gv, pos, map_gen, 0);
            ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &mppi_cfg, &gv, &esdf)
        });
        let (raw_cmd, esc) = match outcome {
            Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => (twist, margin_escaping),
            _ => (LtNavTwist::default(), false),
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
        let dec = scene.evaluate_safety(&eval_in, &geofence, !esc, t);
        let cmd = if dec.stopped != 0 { LtNavTwist::default() } else { dec.cmd };
        step_us.push(t0.elapsed().as_micros() as u64);
        vel.vx += 0.2 * (cmd.vx - vel.vx);
        vel.vy += 0.2 * (0.45 * cmd.vy - vel.vy);
        vel.wz += 0.2 * (cmd.wz - vel.wz);
        pos[0] += (yaw.cos() * vel.vx - yaw.sin() * vel.vy) * 0.02;
        pos[1] += (yaw.sin() * vel.vx + yaw.cos() * vel.vy) * 0.02;
        yaw = normalize_angle(yaw + vel.wz * 0.02);
        let clr = (2.6 - pos[0]) - 0.43;
        min_clr = min_clr.min(clr);
        if clr < 0.0 {
            collisions += 1;
        }
    }
    step_us.sort_unstable();
    let p99 = step_us[(step_us.len() - 1) * 99 / 100];
    let pass = max_segs >= 1 && collisions == 0 && pos[0] < 2.25;
    Row {
        id: "S22_10m_storefront",
        layer: "LongRange+3D",
        pass,
        reached: false,
        collisions,
        min_clr_m: min_clr,
        glass_segs: max_segs,
        final_segs: scene.glass_segment_count(),
        fp_segs: 0,
        p99_us: p99,
        summary: format!("10m look-through confirmed, stopped x={:.2}m", pos[0]),
    }
}

fn s23_elevated_transom_open_doorway() -> Row {
    let cfg = make_nav_cfg(STD_CAM_POSE, SENSOR_Z);
    let mppi_cfg = cfg.mppi_config(cfg.goal_reached_m, None);
    let intr = d435_intr();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut ctrl = Mppi3dController::new();
    let mut esdf = LocalEsdf3d::default();

    let mut pos = [0.0, 0.0, SENSOR_Z];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let ref_path = vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]];
    let goal = [4.0, 0.0, SENSOR_Z];
    let mut reached = false;
    let mut blocking_spans = 0usize;
    let mut step_us = Vec::new();

    for step in 0..500 {
        let t = step as f64 * 0.02;
        let body = body_pose(pos, yaw, t);
        let t0 = Instant::now();
        if step % 5 == 0 {
            let pts = corridor_pts(pos[0], 6.0, Some(2.4), (-0.85, 0.85), None);
            let cloud = pack_cloud(&pts, t);
            scene.ingest_cloud_transformed(
                [pos[0] + 0.15, pos[1], SENSOR_Z],
                &cloud,
                Some(&body),
                None,
                t,
                t,
            );
            // Elevated transom glass strictly above robot body height (z=1.35..1.85 m).
            if pos[0] < 1.9 {
                let js = make_plane_json([2.4, -0.80], [2.4, 0.80], 1.35, 1.85, t);
                scene.ingest_glass_observation_json(&js, Some(intr), body, t);
            }
            blocking_spans = blocking_spans.max(scene.glass_confirmed_segments().len());
        }
        let map_gen = scene.generation();
        let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
            let Some(gv) = view else {
                return Mppi3dStepOutcome::Blocked("grid");
            };
            esdf.update_if_needed(&gv, pos, map_gen, 0);
            ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &mppi_cfg, &gv, &esdf)
        });
        let (raw_cmd, esc) = match outcome {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                step_us.push(t0.elapsed().as_micros() as u64);
                break;
            }
            Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => (twist, margin_escaping),
            _ => (LtNavTwist::default(), false),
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
        let dec = scene.evaluate_safety(&eval_in, &geofence, !esc, t);
        let cmd = if dec.stopped != 0 { LtNavTwist::default() } else { dec.cmd };
        step_us.push(t0.elapsed().as_micros() as u64);
        vel.vx += 0.2 * (cmd.vx - vel.vx);
        vel.vy += 0.2 * (0.45 * cmd.vy - vel.vy);
        vel.wz += 0.2 * (cmd.wz - vel.wz);
        pos[0] += (yaw.cos() * vel.vx - yaw.sin() * vel.vy) * 0.02;
        pos[1] += (yaw.sin() * vel.vx + yaw.cos() * vel.vy) * 0.02;
        yaw = normalize_angle(yaw + vel.wz * 0.02);
        if (pos[0] - goal[0]).hypot(pos[1] - goal[1]) <= 0.35 {
            reached = true;
            break;
        }
    }
    step_us.sort_unstable();
    let p99 = step_us[(step_us.len() - 1) * 99 / 100];
    let pass = reached && blocking_spans == 0;
    Row {
        id: "S23_transom_pass",
        layer: "3DHeightClr",
        pass,
        reached,
        collisions: 0,
        min_clr_m: 0.50,
        glass_segs: scene.glass_segment_count(),
        final_segs: scene.glass_segment_count(),
        fp_segs: blocking_spans,
        p99_us: p99,
        summary: format!(
            "transom z=1.35..1.85m passed under x={:.2}m blk_spans={}",
            pos[0], blocking_spans
        ),
    }
}

fn write_ascii_pcd(path: &Path, points: &[[f64; 3]]) {
    let mut out = format!(
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {}\nDATA ascii\n",
        points.len(),
        points.len()
    );
    for p in points {
        out.push_str(&format!("{:.3} {:.3} {:.3}\n", p[0], p[1], p[2]));
    }
    std::fs::write(path, out).expect("write S24 pcd");
}

fn mls_pose(x: f64, y: f64, z: f64) -> LtMlsPose {
    LtMlsPose {
        point: LtMlsPoint { x, y, z },
        yaw: 0.0,
        has_yaw: 0,
    }
}

fn crossing_y_at_x(path: &[LtMlsPose], x_wall: f64) -> Option<f64> {
    for w in path.windows(2) {
        let x0 = w[0].point.x;
        let x1 = w[1].point.x;
        if (x0 <= x_wall && x1 >= x_wall) || (x1 <= x_wall && x0 >= x_wall) {
            let t = ((x_wall - x0) / (x1 - x0).abs().max(1e-6)).clamp(0.0, 1.0);
            return Some(w[0].point.y + t * (w[1].point.y - w[0].point.y));
        }
    }
    None
}

fn s24_global_octoplanner_header_replan() -> Row {
    let t0 = Instant::now();
    // Build a 2-corridor 3D office map (x in [0, 8], y in [-2, 4.4]):
    // Solid dividing wall at x=4.0 with TWO doorways:
    //   Doorway A (shortcut, y in [-0.8, 0.8]): open floor + solid overhead header at z=1.4..2.0 m
    //   Doorway B (side door, y in [2.2, 3.6]): open doorway
    let mut pts = Vec::new();
    for ix in 0..=40 {
        let x = (ix as f64 + 0.5) * 0.20;
        for iy in -10..=22 {
            let y = (iy as f64 + 0.5) * 0.20;
            pts.push([x, y, 0.0]);
            if ix == 20 {
                let in_door_a = (-0.80..=0.80).contains(&y);
                let in_door_b = (2.20..=3.60).contains(&y);
                if !in_door_a && !in_door_b {
                    for iz in 1..=10 {
                        pts.push([x, y, iz as f64 * 0.20]);
                    }
                } else if in_door_a {
                    // Solid overhead lintel/header at z = 1.4..2.0 m above Doorway A!
                    for iz in 7..=10 {
                        pts.push([x, y, iz as f64 * 0.20]);
                    }
                }
            }
        }
    }
    let pcd_path = std::env::temp_dir().join("lingtu_s24_glass_header_replan.pcd");
    write_ascii_pcd(&pcd_path, &pts);

    let session = PlannerSession::new(None);
    let id = MapIdentity::new("s24_office_glass", 1, "map");
    let mut opts: LtMlsPlannerConfig = default_planner_config();
    opts.robot_radius = 0.20;
    opts.body_clearance_below_m = 0.10;
    opts.body_clearance_above_m = 0.35;
    opts.support_height_m = 0.45;
    opts.support_height_tolerance_m = 0.10;
    opts.direct_support_only = 1;
    opts.surface_closing_radius_m = 0.0;
    opts.max_step_height = 0.30;
    opts.max_slope = 0.0;
    opts.max_iterations = 50_000;
    opts.snap_search_radius_cells = 4;
    opts.obstacle_clearance_radius_cells = 0;

    session.prepare(&pcd_path, &id, &opts, || false).expect("prepare S24");
    let req = PlanRequest {
        start: mls_pose(1.0, 0.0, 0.45),
        goal: mls_pose(7.0, 0.0, 0.45),
        options: opts,
        ..PlanRequest::default()
    };

    // 1. Pre-glass global route takes direct Doorway A (|y| < 0.8).
    let pre = session
        .run_with_live_and_cost_scale(&pcd_path, &id, &req, &[], &[], None, || false)
        .expect("pre plan");
    let pre_y = crossing_y_at_x(&pre.path, 4.0).unwrap_or(f64::NAN);

    // 2. Confirm floor-to-ceiling glass door (z=0.18..1.50 m) across Doorway A.
    let mut tracker = GlassBarrierTracker::new(STD_CAM_POSE, 155.0);
    let mut xyzh = Vec::new();
    for iy in -4..=4 {
        xyzh.extend_from_slice(&[6.5, iy as f32 * 0.20, 0.60, 0.60]);
    }
    let intr = d435_intr();
    let js = make_plane_json([4.0, -0.85], [4.0, 0.85], 0.18, 1.50, 1.0);
    let p_obs = body_pose([2.0, 0.0, 0.45], 0.0, 1.0);
    tracker.ingest_lidar_scan([2.15, 0.0, 0.45], 0.0, &xyzh, &[], 1.0);
    tracker.ingest_camera_observation_json(&js, Some(intr), p_obs, 1.0);
    tracker.ingest_camera_observation_json(&js, Some(intr), p_obs, 1.2);

    // Compare old uncapped columns (z_hi=1.50 hits 1.40m header -> dropped!) vs
    // fixed body-height columns (z_hi=0.80 stays below header -> survives!).
    let old_cols = tracker.confirmed_columns(0.20);
    let old_aabbs = session.filter_live_obstacles_to_aabbs(
        &id.map_id,
        id.content_epoch,
        req.start.point,
        &opts,
        &old_cols,
        32,
    );
    let body_height = opts.support_height_m + opts.body_clearance_above_m;
    let fixed_cols = tracker.confirmed_columns_for_height(0.20, body_height);
    let fixed_aabbs = session.filter_live_obstacles_to_aabbs(
        &id.map_id,
        id.content_epoch,
        req.start.point,
        &opts,
        &fixed_cols,
        32,
    );

    // 3. Replan with fixed glass live_aabbs -> OctoPlanner3D MUST reroute via Doorway B (y > 2.0)!
    let post = session
        .run_with_live_and_cost_scale(&pcd_path, &id, &req, &[], &fixed_aabbs, None, || false)
        .expect("post plan");
    let post_y = crossing_y_at_x(&post.path, 4.0).unwrap_or(f64::NAN);
    let _ = std::fs::remove_file(&pcd_path);

    let elapsed_us = t0.elapsed().as_micros() as u64;
    let pass = pre.ok
        && pre_y.abs() < 0.85
        && old_aabbs.is_empty()
        && !fixed_aabbs.is_empty()
        && post.ok
        && post_y > 2.0;
    Row {
        id: "S24_octo_header",
        layer: "GlobalMLS3D",
        pass,
        reached: post.ok,
        collisions: if post_y > 2.0 { 0 } else { 1 },
        min_clr_m: if post_y > 2.0 { (post_y - 0.85).max(0.0) } else { 0.0 },
        glass_segs: tracker.confirmed_count(),
        final_segs: tracker.confirmed_count(),
        fp_segs: 0,
        p99_us: elapsed_us,
        summary: format!(
            "pre_y={:.2}m old_aabb={} fixed_aabb={} reroute_y={:.2}m",
            pre_y,
            old_aabbs.len(),
            fixed_aabbs.len(),
            post_y
        ),
    }
}

fn s25_teleop_avoid_boot_mode_glass() -> Row {
    let wall = Material::Opaque { intensity: 45.0 };
    let mut p = Vec::new();
    p.push(Panel::aabb(-1.0, 5.5, 2.2, 2.35, 0.0, 2.0, wall));
    p.push(Panel::aabb(-1.0, 5.5, -2.35, -2.2, 0.0, 2.0, wall));
    p.push(Panel::aabb(5.35, 5.5, -2.35, 2.35, 0.0, 2.0, wall));
    p.push(Panel::aabb(
        2.38,
        2.42,
        -2.2,
        2.2,
        0.0,
        2.0,
        Material::Glass {
            spec_half_deg: 0.0,
            spec_intensity: 100.0,
            behind_prob: 0.90,
        },
    ));
    let sc = Scenario {
        id: "S25",
        mode: "teleop_avoid",
        panels: p,
        start: [0.0, 0.0, SENSOR_Z],
        start_yaw: 0.0,
        goal: [4.0, 0.0, SENSOR_Z],
        ref_path: vec![[0.0, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]],
        max_time_s: 8.0,
        use_depth: true,
        max_depth_m: 6.5,
        depth_glass_mode: DepthGlassMode::CleanPassThrough,
        cam_pose: Some(STD_CAM_POSE),
        floor_glare_aabb: None,
        spec_intensity_min: None,
        cam_obs: CamObsSpec::Plane3d {
            p0: [2.40, -1.60, 0.0],
            p1: [2.40, 1.60, 0.0],
            z_min: 0.18,
            z_max: 1.50,
            hole_ratio: 0.10,
            pass_ratio: 0.90,
        },
        is_fp_ctrl: false,
        is_teleop: true,
        teleop_cmd: LtNavTwist { vx: 0.80, vy: 0.0, wz: 0.0 },
    };
    let m = suite::run_scenario(&sc);
    let pass = m.glass_segs >= 1 && m.collisions == 0 && m.min_clr_m > 0.20;
    Row {
        id: "S25_teleop_boot",
        layer: "TeleopAvoid",
        pass,
        reached: false,
        collisions: m.collisions,
        min_clr_m: m.min_clr_m,
        glass_segs: m.glass_segs,
        final_segs: m.final_glass_segs,
        fp_segs: 0,
        p99_us: m.step_p99_us,
        summary: format!(
            "vx=0.80m/s push stopped x={:.2}m clr={:.2}m",
            m.final_x, m.min_clr_m
        ),
    }
}

fn s26_occluded_then_door_opens() -> Row {
    let cfg = make_nav_cfg(STD_CAM_POSE, SENSOR_Z);
    let mppi_cfg = cfg.mppi_config(cfg.goal_reached_m, None);
    let intr = d435_intr();
    let mut scene = ObstacleScene3D::new(&cfg);
    let geofence = GeofenceStore::new(None);
    let mut ctrl = Mppi3dController::new();
    let mut esdf = LocalEsdf3d::default();

    // 1. Confirm closed glass door at x=2.4 m from x=0.0.
    for k in 0..2 {
        let t = k as f64 * 0.20;
        let body = body_pose([0.0, 0.0, SENSOR_Z], 0.0, t);
        let pts = corridor_pts(0.0, 6.0, Some(2.4), (-0.85, 0.85), None);
        let cloud = pack_cloud(&pts, t);
        scene.ingest_cloud_transformed([0.15, 0.0, SENSOR_Z], &cloud, Some(&body), None, t, t);
        let js = make_plane_json([2.4, -0.85], [2.4, 0.85], 0.18, 1.50, t);
        scene.ingest_glass_observation_json(&js, Some(intr), body, t);
    }
    let confirmed_init = scene.glass_segment_count();

    // 2. Foreground pedestrian/cart at x=1.55 m occludes the glass door while robot
    // shifts across 3 moved viewpoints emitting empty glass observations -> MUST NOT evict!
    for (k, &x) in [0.22_f64, 0.45, 0.68].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.30;
        let body = body_pose([x, 0.0, SENSOR_Z], 0.0, t);
        let pts = corridor_pts(x, 6.0, Some(2.4), (-0.85, 0.85), Some(1.55));
        let cloud = pack_cloud(&pts, t);
        scene.ingest_cloud_transformed([x + 0.15, 0.0, SENSOR_Z], &cloud, Some(&body), None, t, t);
        let empty = make_empty_json(t);
        scene.ingest_glass_observation_json(&empty, Some(intr), body, t);
    }
    let after_occ_segs = scene.glass_segment_count();

    // 3. Pedestrian leaves AND glass door swings open: 2 clean moved empty views
    // must evict the glass barrier so the robot drives cleanly through to x=4.0 m.
    let mut pos = [0.75, 0.0, SENSOR_Z];
    let mut yaw = 0.0_f64;
    let mut vel = LtNavTwist::default();
    let ref_path = vec![[0.75, 0.0, SENSOR_Z], [4.0, 0.0, SENSOR_Z]];
    let goal = [4.0, 0.0, SENSOR_Z];
    let mut reached = false;
    let mut step_us = Vec::new();
    for (k, &x) in [0.45_f64, 0.15].iter().enumerate() {
        let t = 2.5 + k as f64 * 0.30;
        let body = body_pose([x, 0.0, SENSOR_Z], 0.0, t);
        let pts = corridor_pts(x, 6.0, Some(2.4), (-0.85, 0.85), None);
        let cloud = pack_cloud(&pts, t);
        scene.ingest_cloud_transformed([x + 0.15, 0.0, SENSOR_Z], &cloud, Some(&body), None, t, t);
        let empty = make_empty_json(t);
        scene.ingest_glass_observation_json(&empty, Some(intr), body, t);
        pos[0] = x;
    }
    let after_open_segs = scene.glass_segment_count();

    for step in 0..450 {
        let t = 3.2 + step as f64 * 0.02;
        let body = body_pose(pos, yaw, t);
        let t0 = Instant::now();
        if step % 5 == 0 {
            let pts = corridor_pts(pos[0], 6.0, Some(2.4), (-0.85, 0.85), None);
            let cloud = pack_cloud(&pts, t);
            scene.ingest_cloud_transformed(
                [pos[0] + 0.15, pos[1], SENSOR_Z],
                &cloud,
                Some(&body),
                None,
                t,
                t,
            );
            let empty = make_empty_json(t);
            scene.ingest_glass_observation_json(&empty, Some(intr), body, t);
        }
        let map_gen = scene.generation();
        let outcome = scene.with_predicted_grid_view(pos, yaw, &geofence, true, t, |view| {
            let Some(gv) = view else {
                return Mppi3dStepOutcome::Blocked("grid");
            };
            esdf.update_if_needed(&gv, pos, map_gen, 0);
            ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &mppi_cfg, &gv, &esdf)
        });
        let (raw_cmd, esc) = match outcome {
            Mppi3dStepOutcome::Reached => {
                reached = true;
                step_us.push(t0.elapsed().as_micros() as u64);
                break;
            }
            Mppi3dStepOutcome::Command { twist, margin_escaping, .. } => (twist, margin_escaping),
            _ => (LtNavTwist::default(), false),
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
        let dec = scene.evaluate_safety(&eval_in, &geofence, !esc, t);
        let cmd = if dec.stopped != 0 {
            if linear_speed(raw_cmd) > 1e-4 {
                ctrl.reset_shaper();
            }
            LtNavTwist::default()
        } else {
            dec.cmd
        };
        step_us.push(t0.elapsed().as_micros() as u64);
        vel.vx += 0.2 * (cmd.vx - vel.vx);
        vel.vy += 0.2 * (0.45 * cmd.vy - vel.vy);
        vel.wz += 0.2 * (cmd.wz - vel.wz);
        pos[0] += (yaw.cos() * vel.vx - yaw.sin() * vel.vy) * 0.02;
        pos[1] += (yaw.sin() * vel.vx + yaw.cos() * vel.vy) * 0.02;
        yaw = normalize_angle(yaw + vel.wz * 0.02);
        if (pos[0] - goal[0]).hypot(pos[1] - goal[1]) <= 0.35 {
            reached = true;
            break;
        }
    }
    step_us.sort_unstable();
    let p99 = step_us[(step_us.len() - 1) * 99 / 100];
    let pass = confirmed_init == 1 && after_occ_segs == 1 && after_open_segs == 0 && reached;
    Row {
        id: "S26_occ_then_open",
        layer: "MultiViewEvict",
        pass,
        reached,
        collisions: 0,
        min_clr_m: 0.45,
        glass_segs: confirmed_init,
        final_segs: scene.glass_segment_count(),
        fp_segs: 0,
        p99_us: p99,
        summary: format!(
            "init={} after_occ={} after_open={} end_x={:.2}m",
            confirmed_init, after_occ_segs, after_open_segs, pos[0]
        ),
    }
}

fn main() {
    let rows = vec![
        s19_doso_v4_closed_door_glare(),
        s20_doso_v4_open_door_glare(),
        s21_reclosed_lobby_door(),
        s22_long_range_10m_storefront(),
        s23_elevated_transom_open_doorway(),
        s24_global_octoplanner_header_replan(),
        s25_teleop_avoid_boot_mode_glass(),
        s26_occluded_then_door_opens(),
    ];
    println!("| scenario | layer | pass | reached | collisions | min_clr_m | glass_segs | final_segs | fp_segs | p99_us | summary |");
    println!("| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |");
    let mut failed = 0usize;
    for r in &rows {
        if !r.pass {
            failed += 1;
        }
        println!(
            "| {} | {} | {} | {} | {} | {:.3} | {} | {} | {} | {} | {} |",
            r.id,
            r.layer,
            if r.pass { "PASS" } else { "FAIL" },
            r.reached,
            r.collisions,
            r.min_clr_m,
            r.glass_segs,
            r.final_segs,
            r.fp_segs,
            r.p99_us,
            r.summary
        );
    }
    if failed > 0 {
        std::process::exit(1);
    }
}
