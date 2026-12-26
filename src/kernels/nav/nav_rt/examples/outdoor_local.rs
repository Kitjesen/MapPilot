//! Offline local planning probes. Run tools/bench/outdoor_local_frames.py before --kitti.
use lingtu_nav_core::control::LtNavTwist;
use lingtu_nav_core::esdf_3d::LocalEsdf3d;
use lingtu_nav_core::mppi_3d::{Mppi3dController, Mppi3dStepOutcome};
use lingtu_nav_core::scan_grid::{ScanGridView, SupportQuery};
use lingtu_nav_rt::geofence::GeofenceStore;
use lingtu_nav_rt::navd::{build_final_eval_input, NavdConfig, ObstacleScene3D};
use lingtu_nav_rt::transform::RigidTransform;
use lingtu_zenoh_bus::generated::{enums, messages as msg};
use serde_json::json;
use std::fs;

fn profile() -> NavdConfig {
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
        "0.08",
        "--live-obstacle-min-hits",
        "2",
        "--octo-support-height-m",
        "0.39",
        "--octo-max-step-height-m",
        "0.25",
        "--check-obstacle",
        "true",
        "--tick-hz",
        "50",
        "--max-speed-mps",
        "1.0",
        "--max-accel-mps2",
        "0.75",
        "--path-follower-max-yaw-rate-rad-s",
        "1.0",
        "--path-follower-max-yaw-accel-rad-s2",
        "4.0",
        "--path-follower-min-speed-mps",
        "0.08",
        "--goal-reached-m",
        "0.15",
    ]
    .map(String::from);
    let mut cfg = NavdConfig::parse_args(&args).unwrap().unwrap();
    cfg.heading_align_enter_rad = std::f64::consts::FRAC_PI_4;
    cfg.smoother_x_decel_mps2 = Some(4.0);
    cfg.smoother_y_decel_mps2 = Some(4.0);
    cfg.smoother_yaw_decel_rad_s2 = Some(4.0);
    cfg
}

fn scan(points: &[[f32; 4]], t: f64) -> msg::PointCloud2 {
    let n = points.len() as u32;
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time {
                sec: t.floor() as i32,
                nanosec: (t.fract() * 1e9).round() as u32,
            },
            frame_id: "map".into(),
        },
        height: 1,
        width: n,
        fields: ["x", "y", "z"]
            .iter()
            .enumerate()
            .map(|(i, name)| msg::PointField {
                name: name.to_string(),
                offset: i as u32 * 4,
                datatype: 7,
                count: 1,
            })
            .collect(),
        point_step: 12,
        row_step: 12 * n,
        data: points
            .iter()
            .flat_map(|p| p[..3].iter().flat_map(|v| v.to_le_bytes()))
            .collect(),
        is_dense: true,
        is_bigendian: false,
    }
}

fn bit(bits: &[u8], i: usize) -> bool {
    bits.get(i >> 3).is_some_and(|b| b & (1 << (i & 7)) != 0)
}

fn road_counts(v: &ScanGridView<'_>, pts: &[[f32; 4]], pos: [f64; 3]) -> [usize; 4] {
    let mut counts = [0; 4];
    let (sx, sy, sz) = v.grid.dimensions();
    let min = v.grid.aabb_min();
    let res = v.grid.resolution();
    for p in pts {
        if p[3] != 40.0 || (p[0] as f64 - pos[0]).hypot(p[1] as f64 - pos[1]) > 4.5 {
            continue;
        }
        let i = |j: usize| ((p[j] as f64 - min[j]) / res).floor() as i32;
        let (x, y, z) = (i(0), i(1), i(2));
        if !(0..sx).contains(&x) || !(0..sy).contains(&y) || !(0..sz).contains(&z) {
            continue;
        }
        let idx = ((z * sy + y) * sx + x) as usize;
        counts[0] += 1;
        if bit(v.bits.measured, idx) {
            counts[1] += 1;
            counts[2] += usize::from(bit(v.support_bits, idx));
            counts[3] += usize::from(bit(v.obstacle_bits, idx));
        }
    }
    counts
}

struct Frame {
    sensor: [f64; 3],
    pos: [f64; 3],
    yaw: f64,
    t: f64,
    pts: Vec<[f32; 4]>,
}

fn probe(
    cfg: &NavdConfig,
    scene: &mut ObstacleScene3D,
    frame: &Frame,
    repeats: usize,
) -> serde_json::Value {
    let Frame {
        pos,
        yaw,
        sensor,
        t,
        ..
    } = *frame;
    let fence = GeofenceStore::new(None);
    let tf = RigidTransform {
        tx: pos[0],
        ty: pos[1],
        tz: pos[2],
        qx: 0.0,
        qy: 0.0,
        qz: (yaw / 2.0).sin(),
        qw: (yaw / 2.0).cos(),
        stamp_s: t,
    };
    let fwd = |d: f64| [pos[0] + d * yaw.cos(), pos[1] + d * yaw.sin(), pos[2]];
    let path = [pos, fwd(3.0)];
    scene.set_stair_route(Some(&path));
    for n in 0..repeats {
        let ts = t - 0.1 * (repeats - 1 - n) as f64;
        scene.ingest_cloud_transformed(sensor, &scan(&frame.pts, ts), Some(&tf), None, ts, ts);
    }
    let blocked = scene.path_segment_blocked(pos, yaw, &path, 0, 3.0, &fence);
    let generation = scene.generation();
    let mut raw = LtNavTwist::default();
    let mut result = scene.with_predicted_grid_view(pos, yaw, &fence, true, t, |v| {
        let v = v.unwrap();
        let mut supports = String::new();
        let mut body_occ = String::new();
        let mut heights = Vec::new();
        for i in 0..=30 {
            let p = fwd(0.1 * i as f64);
            let (z, pitch, roll) =
                match v.query_4wheel_support_pitched([p[0], p[1]], yaw, p[2], 0.0) {
                    SupportQuery::Supported(sp) => {
                        supports.push('S');
                        (sp.base_z, sp.pitch, sp.roll)
                    }
                    SupportQuery::Blocked => {
                        supports.push('B');
                        (p[2], 0.0, 0.0)
                    }
                    SupportQuery::Unobserved => {
                        supports.push('U');
                        (p[2], 0.0, 0.0)
                    }
                };
            if repeats > 1 {
                heights.push(((z - pos[2]) * 100.0).round() as i32);
            }
            body_occ.push(
                match v.full_body_occupancy_3d([p[0], p[1], z], yaw, pitch, roll) {
                    0 => '.',
                    -1 => '?',
                    _ => 'X',
                },
            );
        }
        let mut mppi = Mppi3dController::new();
        let mut esdf = LocalEsdf3d::default();
        let (zlo, zhi) = Mppi3dController::local_z_bounds(pos, &path, v.grid.cylinder_offset());
        esdf.update_if_needed_for_z_range(&v, pos, zlo, zhi, generation, 0);
        let out = mppi.step(
            pos,
            yaw,
            LtNavTwist::default(),
            &path,
            path[1],
            None,
            false,
            t,
            &cfg.mppi_config(0.15, None),
            &v,
            &esdf,
        );
        let (status, preview) = match out {
            Mppi3dStepOutcome::Command {
                twist, local_path, ..
            } => {
                raw = twist;
                (
                    "cmd",
                    local_path
                        .last()
                        .map(|q| (q[0] - pos[0]) * yaw.cos() + (q[1] - pos[1]) * yaw.sin()),
                )
            }
            Mppi3dStepOutcome::Blocked(reason) => (reason, None),
            Mppi3dStepOutcome::Reached => ("reached", None),
        };
        let bit_count = |a: &[u8]| a.iter().map(|x| x.count_ones()).sum::<u32>();
        json!({"layers":v.has_surface_layers(),"support":supports,"occupancy":body_occ,
            "dz_cm":heights, "road":road_counts(&v, &frame.pts, pos),
            "hits":bit_count(v.bits.measured), "obstacles":bit_count(v.obstacle_bits),
            "segment_blocked":blocked,"mppi":status,"raw_vx":raw.vx,"preview_m":preview})
    });
    let input = build_final_eval_input(
        cfg,
        enums::NavigationControlMode::AUTONOMY,
        true,
        false,
        false,
        false,
        raw,
        LtNavTwist::default(),
        true,
        Some((pos, yaw)),
        None,
        false,
    );
    let decision = scene.evaluate_safety_pitched(
        &input,
        &fence,
        false,
        t,
        0.0,
        cfg.effective_support_height_m(),
    );
    result["final_vx"] = json!(decision.cmd.vx);
    result["final_vy"] = json!(decision.cmd.vy);
    result["final_wz"] = json!(decision.cmd.wz);
    result["safety"] = json!(decision.reason_code);
    result
}

fn main() {
    let cfg = profile();
    eprintln!(
        "global_step={} local_step={} chassis_step={} res={} min_hits={}",
        cfg.octo_options.max_step_height,
        cfg.local_surface_config().max_step_height_m,
        cfg.body_profile_3d().max_step_height_m,
        cfg.obstacle_voxel_size_m,
        cfg.live_obstacle_min_hits
    );
    if std::env::args().any(|a| a == "--kitti") {
        for seq in ["00", "08"] {
            let src = format!("build/outdoor-audit/local/{seq}");
            let mut history = ObstacleScene3D::new(&cfg);
            for row in fs::read_to_string(format!("{src}/poses.txt"))
                .unwrap()
                .lines()
            {
                let p: Vec<f64> = row.split_whitespace().map(|x| x.parse().unwrap()).collect();
                let idx = p[0] as usize;
                let data = fs::read(format!("{src}/{idx:06}.bin")).unwrap();
                let pts = data
                    .chunks_exact(16)
                    .map(|r| {
                        std::array::from_fn(|i| {
                            f32::from_le_bytes(r[i * 4..i * 4 + 4].try_into().unwrap())
                        })
                    })
                    .collect();
                // KITTI's vehicle-mounted lidar is 1.73 m above street level.
                let f = Frame {
                    sensor: [p[2], p[3], p[4]],
                    pos: [p[2], p[3], p[4] - 1.73 + 0.39],
                    yaw: p[5],
                    t: p[1],
                    pts,
                };
                for (kind, scene) in [
                    ("history", &mut history),
                    ("cold", &mut ObstacleScene3D::new(&cfg)),
                ] {
                    let mut result = probe(&cfg, scene, &f, 1);
                    result["seq"] = json!(seq);
                    result["idx"] = json!(idx);
                    result["kind"] = json!(kind);
                    println!("{result}");
                }
            }
        }
    } else {
        let edge_cm = std::env::args()
            .nth(1)
            .map(|s| s.parse::<u32>().unwrap())
            .unwrap_or(64);
        let edge = edge_cm as f32 * 0.01;
        for rise_cm in [0, 16, 24, 25, 26, 28, 30, 32, 34, 36, 40, 48] {
            for phase_cm in [1, 3, 5, 7] {
                let base = phase_cm as f64 * 0.01;
                let rise = rise_cm as f64 * 0.01;
                let mut pts = Vec::new();
                for y in -50..=50 {
                    let y = y as f32 * 0.04 + 0.01;
                    for x in -50..=95 {
                        let x = x as f32 * 0.04 + 0.01;
                        let z = if x >= edge { base + rise } else { base };
                        pts.push([x, y, z as f32, 0.0]);
                    }
                    for z in 1..=rise_cm / 4 {
                        pts.push([edge + 0.01, y, (base + z as f64 * 0.04) as f32, 0.0]);
                    }
                }
                let frame = Frame {
                    sensor: [0.402876, 0.0, base + 0.448202],
                    pos: [0.0, 0.0, base + 0.39],
                    yaw: 0.0,
                    t: 10.0,
                    pts,
                };
                let mut r = probe(&cfg, &mut ObstacleScene3D::new(&cfg), &frame, 3);
                r["rise_cm"] = json!(rise_cm);
                r["edge_cm"] = json!(edge_cm);
                r["phase_cm"] = json!(phase_cm);
                println!("{r}");
            }
        }
    }
}
