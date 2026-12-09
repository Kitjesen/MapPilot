//! End-to-end Zenoh pipeline latency, multi-pool contention p50/p95/p99, and RSS benchmark.
//!
//! Addresses the measurement blind spots of isolated single-crate median benches by reporting:
//! 1. Isolated p50/p95/p99/max for `LocalObstacleMap`, `RollingOccupancyGrid`, direct vs legacy
//!    exploration projection, and `explore_core::analyze_frontiers`.
//! 2. Concurrent multi-pool contention p50/p95/p99/max (running `nav_local`, `map_occ`, and
//!    `explore_core` simultaneously on real threads).
//! 3. End-to-end Zenoh IPC latency (`PointCloud2` 20k pts -> Zenoh SHM -> `LocalObstacleMap`
//!    -> `FinalVelocityCommand` -> Zenoh) with SHM/fallback counters and process RSS.

use std::env;
use std::fs;
use std::hint::black_box;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Barrier};
use std::thread;
use std::time::{Duration, Instant};

use lingtu_explore_core_rs::frontier::{
    analyze_frontiers, GridView, LtExplorePose2D, CELL_FREE, CELL_OCCUPIED, CELL_UNKNOWN,
};
use lingtu_map_core_rs::common::{CloudSlice, LT_MAP_CLOUD_XYZ_F32_SOA};
use lingtu_map_core_rs::exploration_projection::{
    project_exploration_grid_into, LtMapExplorationProjectionConfig, RollingSnapshotInput,
};
use lingtu_map_core_rs::rolling_occupancy::{
    LtMapRollingOccConfig, LtMapRollingOccFrameParams, RollingOccupancyGrid,
};
use lingtu_nav_core::local_map::{LocalMapConfig, LocalObstacleMap};
use lingtu_zenoh_bus::generated::messages as msg;
use lingtu_zenoh_bus::{process_rss_bytes, BusSession, QosProfile};
use serde_json::json;

#[derive(Clone, Copy, Debug)]
struct Percentiles {
    samples: usize,
    p50_ms: f64,
    p95_ms: f64,
    p99_ms: f64,
    max_ms: f64,
}

fn summarize_ms(mut vals: Vec<f64>) -> Percentiles {
    if vals.is_empty() {
        return Percentiles {
            samples: 0,
            p50_ms: 0.0,
            p95_ms: 0.0,
            p99_ms: 0.0,
            max_ms: 0.0,
        };
    }
    vals.sort_by(|a, b| a.total_cmp(b));
    let at = |q: f64| -> f64 {
        let idx = (((vals.len() - 1) as f64) * q).round() as usize;
        vals[idx.min(vals.len() - 1)]
    };
    Percentiles {
        samples: vals.len(),
        p50_ms: at(0.50),
        p95_ms: at(0.95),
        p99_ms: at(0.99),
        max_ms: *vals.last().unwrap_or(&0.0),
    }
}

fn pct_json(p: Percentiles) -> serde_json::Value {
    json!({
        "samples": p.samples,
        "p50_ms": (p.p50_ms * 1000.0).round() / 1000.0,
        "p95_ms": (p.p95_ms * 1000.0).round() / 1000.0,
        "p99_ms": (p.p99_ms * 1000.0).round() / 1000.0,
        "max_ms": (p.max_ms * 1000.0).round() / 1000.0,
    })
}

fn synth_scan(n_pts: usize) -> (Vec<f32>, Vec<f32>, Vec<f32>, Vec<f32>) {
    let mut xyzh = Vec::with_capacity(n_pts * 4);
    let mut xs = Vec::with_capacity(n_pts);
    let mut ys = Vec::with_capacity(n_pts);
    let mut zs = Vec::with_capacity(n_pts);
    let mut rng = 0xABCD_1234_5678_90EFu64;
    let mut next_f32 = || -> f32 {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };
    for i in 0..n_pts {
        let az = (i as f32) * (std::f32::consts::TAU / 1000.0) + next_f32() * 0.005;
        let el = -0.25 + ((i % 40) as f32 / 40.0) * 0.70;
        let r = 1.0 + (i % 9) as f32 * 0.45 + next_f32() * 0.1;
        let x = r * el.cos() * az.cos();
        let y = r * el.cos() * az.sin();
        let z = (0.35 + r * el.sin()).clamp(-0.02, 2.2);
        xyzh.extend_from_slice(&[x, y, z, 1.0]);
        xs.push(x);
        ys.push(y);
        zs.push(z);
    }
    (xyzh, xs, ys, zs)
}

fn make_rolling_occ() -> RollingOccupancyGrid {
    let log_odds = |p: f64| (p / (1.0 - p)).ln();
    RollingOccupancyGrid::new(LtMapRollingOccConfig {
        size_x: 128,
        size_y: 128,
        size_z: 32,
        roll_margin_x: 32,
        roll_margin_y: 32,
        roll_margin_z: 8,
        resolution_m: 0.15,
        max_ray_range_m: 12.0,
        hit_log_odds: log_odds(0.70),
        miss_log_odds: -log_odds(0.40),
        min_log_odds: log_odds(0.12),
        max_log_odds: log_odds(0.97),
        occupied_probability: 0.65,
        inflation_radius_m: 0.30,
        inflation_z_up_m: 0.35,
        inflation_z_down_m: 0.15,
        ground_height_m: 0.0,
        local_update_range_x_m: 9.6,
        local_update_range_y_m: 9.6,
        local_update_range_z_m: 2.4,
        decay_after_ns: 0,
        decay_factor: 1.0,
        auto_roll: 1,
        reject_out_of_order: 0,
        _pad: [0; 6],
    })
    .expect("valid rolling occ config")
}

fn synth_explore_grid(w: i32, h: i32) -> Vec<i8> {
    let mut cells = vec![CELL_UNKNOWN; (w * h) as usize];
    for r in 10..(h - 10) {
        for c in 10..(w - 10) {
            let dr = r - h / 2;
            let dc = c - w / 2;
            let dist2 = dr * dr + dc * dc;
            if dist2 < 5200 {
                let pillar = (r % 23 == 0 && c % 19 == 0) && dist2 > 200;
                cells[(r * w + c) as usize] = if pillar { CELL_OCCUPIED } else { CELL_FREE };
            }
        }
    }
    cells
}

fn make_cloud_msg(xs: &[f32], ys: &[f32], zs: &[f32], seq: u32) -> msg::PointCloud2 {
    let n = xs.len();
    let mut data = Vec::with_capacity(n * 12);
    for i in 0..n {
        let mut rec = [0u8; 12];
        rec[0..4].copy_from_slice(&xs[i].to_le_bytes());
        rec[4..8].copy_from_slice(&ys[i].to_le_bytes());
        rec[8..12].copy_from_slice(&zs[i].to_le_bytes());
        data.extend_from_slice(&rec);
    }
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time {
                sec: seq as i32,
                nanosec: 0,
            },
            frame_id: "map".into(),
        },
        height: 1,
        width: n as u32,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: (n * 12) as u32,
        data,
        is_dense: true,
    }
}

fn run_e2e_zenoh(
    domain_id: i32,
    frames: usize,
    xs: &[f32],
    ys: &[f32],
    zs: &[f32],
) -> Result<(Percentiles, u64, u64, u64), String> {
    let pub_sess = BusSession::open(domain_id, None)?;
    let sub_sess = BusSession::open(domain_id, None)?;

    let cloud_key = "rt/bench/e2e_cloud";
    let cmd_key = "rt/bench/e2e_cmd";
    let cloud_pub =
        pub_sess.declare_typed_publisher::<msg::PointCloud2>(cloud_key, QosProfile::LidarPointcloud)?;
    let cmd_sub = pub_sess
        .declare_typed_subscriber::<msg::FinalVelocityCommand>(cmd_key, QosProfile::FinalVelocityCommand)?;

    let cloud_sub =
        sub_sess.declare_typed_subscriber::<msg::PointCloud2>(cloud_key, QosProfile::LidarPointcloud)?;
    let cmd_pub = sub_sess
        .declare_typed_publisher::<msg::FinalVelocityCommand>(cmd_key, QosProfile::FinalVelocityCommand)?;

    let ready_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < ready_dl
        && (!cloud_pub.has_matching_subscribers() || !cmd_pub.has_matching_subscribers())
    {
        thread::sleep(Duration::from_millis(10));
    }
    if !cloud_pub.has_matching_subscribers() || !cmd_pub.has_matching_subscribers() {
        return Err("zenoh e2e peers did not match within 3s".into());
    }

    let stop = Arc::new(AtomicBool::new(false));
    let stop_w = Arc::clone(&stop);
    let worker = thread::spawn(move || {
        let mut lm = LocalObstacleMap::new(LocalMapConfig::default()).unwrap();
        let mut scratch_xyzh: Vec<f32> = Vec::with_capacity(20_000 * 4);
        while !stop_w.load(Ordering::Relaxed) {
            let Ok(Some((cloud, _))) = cloud_sub.wait_take(Duration::from_millis(20)) else {
                continue;
            };
            scratch_xyzh.clear();
            for c in cloud.data.chunks_exact(12) {
                let x = f32::from_le_bytes(c[0..4].try_into().unwrap());
                let y = f32::from_le_bytes(c[4..8].try_into().unwrap());
                let z = f32::from_le_bytes(c[8..12].try_into().unwrap());
                scratch_xyzh.extend_from_slice(&[x, y, z, 1.0]);
            }
            let meta = lm.update([0.0, 0.0, 0.35], &scratch_xyzh);
            let cmd = msg::FinalVelocityCommand {
                output_seq: cloud.header.stamp.sec as u64,
                twist: msg::Twist {
                    linear: msg::Vector3 {
                        x: if meta.occupied_cells > 0 { 0.4 } else { 0.0 },
                        y: 0.0,
                        z: 0.0,
                    },
                    angular: msg::Vector3::default(),
                },
                ..Default::default()
            };
            let _ = cmd_pub.publish(&cmd);
        }
        cmd_pub.stats()
    });

    let mut samples = Vec::with_capacity(frames);
    let warmup = 3usize;
    for i in 0..(frames + warmup) {
        let cloud = make_cloud_msg(xs, ys, zs, i as u32);
        let t0 = Instant::now();
        cloud_pub.publish(&cloud)?;
        let Ok(Some(_)) = cmd_sub.wait_take(Duration::from_secs(2)) else {
            stop.store(true, Ordering::Relaxed);
            let _ = worker.join();
            return Err(format!("e2e frame {i} timed out waiting for cmd_vel"));
        };
        let dt_ms = t0.elapsed().as_secs_f64() * 1e3;
        if i >= warmup {
            samples.push(dt_ms);
        }
    }

    stop.store(true, Ordering::Relaxed);
    let cmd_stats = worker.join().unwrap_or_default();
    let cloud_stats = cloud_pub.stats();
    Ok((
        summarize_ms(samples),
        cloud_stats.shm_published + cmd_stats.shm_published,
        cloud_stats.heap_fallback + cmd_stats.heap_fallback,
        cloud_stats.shm_alloc_failed + cmd_stats.shm_alloc_failed,
    ))
}

fn main() {
    let mut iters = 30usize;
    let mut skip_e2e = false;
    let mut json_out: Option<PathBuf> = None;
    let args: Vec<String> = env::args().collect();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--iters" if i + 1 < args.len() => {
                iters = args[i + 1].parse().unwrap_or(30).max(5);
                i += 2;
            }
            "--skip-e2e" => {
                skip_e2e = true;
                i += 1;
            }
            "--json-out" if i + 1 < args.len() => {
                json_out = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            }
            _ => i += 1,
        }
    }

    let (xyzh, xs, ys, zs) = synth_scan(20_000);
    let explore_cells = synth_explore_grid(200, 200);
    let explore_grid = GridView {
        width: 200,
        height: 200,
        resolution: 0.20,
        origin_x: -20.0,
        origin_y: -20.0,
        cells: &explore_cells,
    };

    // 1. Isolated kernel percentiles
    let iso_nav = {
        let mut lm = LocalObstacleMap::new(LocalMapConfig::default()).unwrap();
        let meta = lm.update([0.0, 0.0, 0.35], &xyzh);
        let mut inf_buf = vec![0u8; meta.bitmap_bytes];
        for _ in 0..3 {
            let _ = lm.update([0.0, 0.0, 0.35], &xyzh);
        }
        let mut vals = Vec::with_capacity(iters);
        for _ in 0..iters {
            let t0 = Instant::now();
            let m = lm.update([0.0, 0.0, 0.35], black_box(&xyzh));
            lm.pack_inflated(&mut inf_buf);
            black_box(m.occupied_cells);
            vals.push(t0.elapsed().as_secs_f64() * 1e3);
        }
        summarize_ms(vals)
    };

    let (iso_occ, iso_proj_direct, iso_proj_legacy) = {
        let mut occ = make_rolling_occ();
        let cloud = CloudSlice {
            layout: LT_MAP_CLOUD_XYZ_F32_SOA,
            point_count: xs.len(),
            interleaved: &[],
            x: &xs,
            y: &ys,
            z: &zs,
            precise_xyz: None,
        };
        let mut stamp = 100_000_000i64;
        for _ in 0..3 {
            let params = LtMapRollingOccFrameParams {
                stamp_ns: stamp,
                decay_stamp_ns: stamp,
                sensor_origin_x_m: 0.0,
                sensor_origin_y_m: 0.0,
                sensor_origin_z_m: 0.35,
            };
            occ.update(&cloud, "map", &params).unwrap();
            stamp += 100_000_000;
        }
        let mut occ_vals = Vec::with_capacity(iters);
        for _ in 0..iters {
            let params = LtMapRollingOccFrameParams {
                stamp_ns: stamp,
                decay_stamp_ns: stamp,
                sensor_origin_x_m: 0.0,
                sensor_origin_y_m: 0.0,
                sensor_origin_z_m: 0.35,
            };
            let t0 = Instant::now();
            let st = occ.update(black_box(&cloud), "map", &params).unwrap();
            black_box(st.free_updates);
            occ_vals.push(t0.elapsed().as_secs_f64() * 1e3);
            stamp += 100_000_000;
        }

        let proj_cfg = LtMapExplorationProjectionConfig {
            robot_z_m: 0.35,
            obstacle_min_z_m: 0.10,
            obstacle_max_z_m: 1.20,
            inflation_radius_m: 0.45,
        };
        let plane = 128 * 128;
        let mut data = vec![0.0f32; plane];
        let mut obs = vec![0u8; plane];
        let mut direct_vals = Vec::with_capacity(iters);
        for _ in 0..iters {
            let t0 = Instant::now();
            let s = occ
                .project_exploration_2d_into(&proj_cfg, &mut data, &mut obs)
                .unwrap();
            black_box(s.occupied_cells);
            direct_vals.push(t0.elapsed().as_secs_f64() * 1e3);
        }
        let mut legacy_vals = Vec::with_capacity(iters);
        for _ in 0..iters {
            let t0 = Instant::now();
            let snap = occ.snapshot();
            let s = project_exploration_grid_into(
                &RollingSnapshotInput {
                    resolution_m: snap.resolution_m,
                    size_x: snap.size_x,
                    size_y: snap.size_y,
                    size_z: snap.size_z,
                    origin_x_m: snap.origin_x_m,
                    origin_y_m: snap.origin_y_m,
                    origin_z_m: snap.origin_z_m,
                    state: &snap.state,
                },
                &proj_cfg,
                &mut data,
                &mut obs,
            )
            .unwrap();
            black_box(s.occupied_cells);
            legacy_vals.push(t0.elapsed().as_secs_f64() * 1e3);
        }
        (
            summarize_ms(occ_vals),
            summarize_ms(direct_vals),
            summarize_ms(legacy_vals),
        )
    };

    let iso_frontier = {
        let mut cancel = || false;
        for _ in 0..3 {
            let _ = analyze_frontiers(
                &explore_grid,
                LtExplorePose2D { x: 0.0, y: 0.0, yaw: 0.0 },
                3,
                50_000,
                256,
                &mut cancel,
            );
        }
        let mut vals = Vec::with_capacity(iters);
        for _ in 0..iters {
            let t0 = Instant::now();
            let res = analyze_frontiers(
                &explore_grid,
                LtExplorePose2D { x: 0.0, y: 0.0, yaw: 0.0 },
                3,
                50_000,
                256,
                &mut cancel,
            );
            black_box(res.clusters.len());
            vals.push(t0.elapsed().as_secs_f64() * 1e3);
        }
        summarize_ms(vals)
    };

    // 2. Multi-pool concurrent contention test (nav_local + map_occ + explore simultaneously)
    let barrier = Arc::new(Barrier::new(3));
    let (cont_nav, cont_occ, cont_frontier) = {
        let b1 = Arc::clone(&barrier);
        let b2 = Arc::clone(&barrier);
        let xyzh_c = xyzh.clone();
        let xs_c = xs.clone();
        let ys_c = ys.clone();
        let zs_c = zs.clone();
        let h_nav = thread::spawn(move || {
            let mut lm = LocalObstacleMap::new(LocalMapConfig::default()).unwrap();
            let _ = lm.update([0.0, 0.0, 0.35], &xyzh_c);
            b1.wait();
            let mut vals = Vec::with_capacity(iters);
            for _ in 0..iters {
                let t0 = Instant::now();
                let m = lm.update([0.0, 0.0, 0.35], black_box(&xyzh_c));
                black_box(m.occupied_cells);
                vals.push(t0.elapsed().as_secs_f64() * 1e3);
            }
            summarize_ms(vals)
        });
        let h_occ = thread::spawn(move || {
            let mut occ = make_rolling_occ();
            let cloud = CloudSlice {
                layout: LT_MAP_CLOUD_XYZ_F32_SOA,
                point_count: xs_c.len(),
                interleaved: &[],
                x: &xs_c,
                y: &ys_c,
                z: &zs_c,
                precise_xyz: None,
            };
            let mut stamp = 100_000_000i64;
            b2.wait();
            let mut vals = Vec::with_capacity(iters);
            for _ in 0..iters {
                let params = LtMapRollingOccFrameParams {
                    stamp_ns: stamp,
                    decay_stamp_ns: stamp,
                    sensor_origin_x_m: 0.0,
                    sensor_origin_y_m: 0.0,
                    sensor_origin_z_m: 0.35,
                };
                let t0 = Instant::now();
                let st = occ.update(black_box(&cloud), "map", &params).unwrap();
                black_box(st.free_updates);
                vals.push(t0.elapsed().as_secs_f64() * 1e3);
                stamp += 100_000_000;
            }
            summarize_ms(vals)
        });
        let mut cancel = || false;
        barrier.wait();
        let mut f_vals = Vec::with_capacity(iters);
        for _ in 0..iters {
            let t0 = Instant::now();
            let r = analyze_frontiers(
                &explore_grid,
                LtExplorePose2D { x: 0.0, y: 0.0, yaw: 0.0 },
                3,
                50_000,
                256,
                &mut cancel,
            );
            black_box(r.clusters.len());
            f_vals.push(t0.elapsed().as_secs_f64() * 1e3);
        }
        (
            h_nav.join().unwrap(),
            h_occ.join().unwrap(),
            summarize_ms(f_vals),
        )
    };

    // 3. End-to-end Zenoh SHM sensor -> LocalObstacleMap -> cmd_vel latency
    let e2e_json = if skip_e2e {
        json!({"skipped": true})
    } else {
        match run_e2e_zenoh(247, iters.min(25), &xs, &ys, &zs) {
            Ok((p, shm_pub, heap_fb, shm_fail)) => json!({
                "latency": pct_json(p),
                "shm_published": shm_pub,
                "heap_fallback": heap_fb,
                "shm_alloc_failed": shm_fail,
            }),
            Err(err) => json!({"error": err}),
        }
    };

    let rss_bytes = process_rss_bytes();
    let report = json!({
        "arch": std::env::consts::ARCH,
        "os": std::env::consts::OS,
        "hw_cores": std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1),
        "rss_bytes": rss_bytes,
        "rss_mib": rss_bytes.map(|b| ((b as f64) / (1024.0 * 1024.0) * 10.0).round() / 10.0),
        "isolated": {
            "nav_local_map_20k": pct_json(iso_nav),
            "map_occ_20k": pct_json(iso_occ),
            "explore_proj_direct_bitmap": pct_json(iso_proj_direct),
            "explore_proj_legacy_snapshot": pct_json(iso_proj_legacy),
            "explore_frontier_200x200": pct_json(iso_frontier),
        },
        "concurrent_contention": {
            "nav_local_map_20k": pct_json(cont_nav),
            "map_occ_20k": pct_json(cont_occ),
            "explore_frontier_200x200": pct_json(cont_frontier),
        },
        "zenoh_e2e_cloud20k_to_cmdvel": e2e_json,
    });

    let pretty = serde_json::to_string_pretty(&report).unwrap();
    println!("{pretty}");
    if let Some(path) = json_out {
        let _ = fs::write(path, format!("{pretty}\n"));
    }
}
