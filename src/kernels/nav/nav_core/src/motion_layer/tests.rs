use super::*;
use std::time::Instant;

#[test]
fn dynamic_cluster_confirmation_and_prediction_roundtrip() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.10;
    cfg.decay_s = 10.0;
    cfg.inflation_radius_m = 0.0;
    cfg.ray_clear_max_range_m = 4.0;
    cfg.ray_clearing_interval_s = 0.0;
    cfg.max_clearing_rays = 100;
    cfg.min_hits = 1;
    cfg.static_min_frames = 10;
    cfg.free_min_frames = 1;
    cfg.static_free_min_frames = 3;
    cfg.dynamic_min_cells = 3;
    cfg.dynamic_free_min_frames = 2;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_speed_mps = 0.2;
    cfg.dynamic_max_speed_mps = 2.0;

    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        valid: 1,
    };
    let mut free_rays = Vec::new();
    for &tx in &[1.0_f32, 1.1, 1.2, 1.3] {
        for i in 0..4 {
            let ty = 0.10 * (i as f32);
            free_rays.extend_from_slice(&[3.0, ty * 3.0 / tx, 0.0, 0.4]);
        }
    }
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &free_rays, s, None);
    }
    let make_cluster = |x: f32| -> [f32; 16] {
        [
            x, 0.00, 0.0, 0.4, x, 0.10, 0.0, 0.4, x, 0.20, 0.0, 0.4, x, 0.30, 0.0, 0.4,
        ]
    };
    layer.update_from_scan(origin, &make_cluster(1.0), 1.0, None);
    assert_eq!(layer.prepare_dynamic_clusters(8, 1.0), 0);
    layer.update_from_scan(origin, &make_cluster(1.1), 1.1, None);
    assert_eq!(layer.prepare_dynamic_clusters(8, 1.1), 0);
    layer.update_from_scan(origin, &make_cluster(1.2), 1.2, None);
    assert_eq!(layer.prepare_dynamic_clusters(8, 1.2), 1);
    assert!(layer.last_clusters_scratch[0].vx > 0.5);
    assert_eq!(layer.prepare_predicted_volumes(1.2), 1);
    assert_eq!(layer.prepare_snapshot_predicted_dynamic(7, 1.2), 7);
}

// Confirmed dynamic actor making a sudden 90 deg juke stays tracked and snaps velocity immediately.
#[test]
fn sharp_juke_keeps_track_confirmed() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.decay_s = 10.0;
    cfg.ray_clear_max_range_m = 4.0;
    cfg.max_clearing_rays = 256;
    cfg.dynamic_min_cells = 4;
    cfg.dynamic_free_min_frames = 2;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_speed_mps = 0.25;
    cfg.dynamic_max_speed_mps = 2.5;

    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.4, valid: 1 };
    let mut free_rays = Vec::new();
    for iy in -12..=12 {
        let y = iy as f32 * 0.08;
        for iz in 2..=6 {
            free_rays.extend_from_slice(&[3.5, y, iz as f32 * 0.08, iz as f32 * 0.08]);
        }
    }
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &free_rays, s, None);
    }
    let make_box = |cx: f32, cy: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for dx in [-0.08_f32, 0.0, 0.08] {
            for dy in [-0.08_f32, 0.0, 0.08] {
                pts.extend_from_slice(&[cx + dx, cy + dy, 0.32, 0.32]);
            }
        }
        pts
    };
    // Move -X for 3 frames to confirm track.
    for (k, x) in [2.4_f32, 2.3, 2.2].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.1;
        layer.update_from_scan(origin, &make_box(*x, 0.0), t, None);
        let _ = layer.prepare_dynamic_clusters(8, t);
    }
    assert_eq!(layer.dynamic_clusters().len(), 1, "should confirm before juke");

    // Sudden 90 deg juke along -Y: must NOT drop track for 0.4 s and must snap vy < -0.5.
    for (k, y) in [-0.10_f32, -0.20, -0.30, -0.40].iter().enumerate() {
        let t = 1.3 + k as f64 * 0.1;
        layer.update_from_scan(origin, &make_box(2.2, *y), t, None);
        let n = layer.prepare_dynamic_clusters(8, t);
        assert_eq!(n, 1, "90 deg juke dropped confirmed track at step {k}");
        let c = layer.dynamic_clusters()[0];
        assert!(
            c.vy < -0.5 && c.vx.abs() < 0.25,
            "velocity should snap to -Y at step {k}: vx={:.2} vy={:.2}",
            c.vx,
            c.vy
        );
        assert_eq!(layer.prepare_predicted_volumes(t), 1);
    }
}

#[test]
fn bench_20k_lidar_scan_pipeline() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.inflation_radius_m = 0.12;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin {
        x: 0.0,
        y: 0.0,
        z: 0.5,
        valid: 1,
    };
    let count = 20_000usize;
    let mut points = Vec::with_capacity(count * 4);
    for i in 0..count {
        let x = ((i % 160) as f32) * 0.08 - 6.4;
        let y = (((i / 160) % 160) as f32) * 0.08 - 6.4;
        let z = ((i / 25600) as f32) * 0.12 + 0.2;
        points.extend_from_slice(&[x, y, z, z]);
    }
    // Warmup 2 frames
    for f in 0..2 {
        let s = 1.0 + (f as f64) * 0.1;
        layer.update_from_scan(origin, &points, s, None);
        let _ = layer.prepare_dynamic_clusters(32, s);
        let _ = layer.prepare_snapshot(20_000, s);
        let _ = layer.prepare_snapshot_predicted_dynamic(MAX_DYNAMIC_PREDICTION_POINTS, s);
        let _ = layer.prepare_predicted_volumes(s);
    }
    let frames = 20usize;
    let t0 = Instant::now();
    for f in 0..frames {
        let s = 10.0 + (f as f64) * 0.1;
        layer.update_from_scan(origin, &points, s, None);
        let _ = layer.prepare_dynamic_clusters(32, s);
        let _ = layer.prepare_snapshot(20_000, s);
        let _ = layer.prepare_snapshot_predicted_dynamic(MAX_DYNAMIC_PREDICTION_POINTS, s);
        let _ = layer.prepare_predicted_volumes(s);
    }
    let ms_per_frame = t0.elapsed().as_secs_f64() * 1e3 / (frames as f64);
    println!(
        "[motion_layer bench] 20k LiDAR frame full pipeline: {ms_per_frame:.3} ms/frame \
         (cells={}, obstacles={}, rays={})",
        layer.stats().cells,
        layer.stats().obstacle_cells,
        layer.stats().raycast_rays
    );
    assert!(layer.size() > 0);
}

#[test]
fn bench_20k_mid360_motion_layer() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.ray_clear_max_range_m = 6.0;
    cfg.max_clearing_rays = 2048;
    let mut layer = MotionLayer::new(cfg);

    let make_scan = |rx: f64, ped_x: f64| -> Vec<f32> {
        let mut cloud = Vec::with_capacity(20_000 * 4);
        let push = |c: &mut Vec<f32>, x: f64, y: f64, z: f64| {
            c.push(x as f32);
            c.push(y as f32);
            c.push(z as f32);
            c.push(z.max(0.0) as f32);
        };
        for i in 0..10_000 {
            let ring = (i / 250) as f64;
            let az = ((i % 250) as f64) * (std::f64::consts::TAU / 250.0);
            let r = 0.65 + (ring / 40.0) * 5.2;
            let wx = rx + r * az.cos();
            let wy = (r * az.sin()).clamp(-2.35, 2.35);
            let px = (wx * 40.0).round() * 0.025 + ((i & 1) as f64) * 0.005;
            let py = (wy * 40.0).round() * 0.025 + (((i >> 1) & 1) as f64) * 0.005;
            push(&mut cloud, px, py, 0.01);
        }
        for i in 0..6_500 {
            let col = i / 25;
            let row = i % 25;
            let side = if col % 2 == 0 { 1.0 } else { -1.0 };
            let x_slot = ((rx / 0.08).floor() as i32) - 45 + (col / 2) as i32;
            let wx = x_slot as f64 * 0.08 + ((row & 1) as f64) * 0.01;
            let wy = side * 2.40 + ((row % 3) as f64) * 0.005;
            let wz = 0.12 + (row as f64) * 0.065;
            push(&mut cloud, wx, wy, wz);
        }
        for i in 0..2_500 {
            let az = ((i % 250) as f64) * (std::f64::consts::TAU / 250.0);
            let r = 6.4 + ((i / 250) as f64) * 0.25;
            let z = 0.25 + ((i / 250) as f64) * 0.15;
            push(&mut cloud, rx + r * az.cos(), r * az.sin(), z);
        }
        for i in 0..1_000 {
            let dx = ((i % 10) as f64 - 5.0) * 0.025;
            let dy = (((i / 10) % 10) as f64 - 5.0) * 0.025;
            let dz = 0.20 + ((i / 100) as f64) * 0.12;
            push(&mut cloud, ped_x + dx, 0.35 + dy, dz);
        }
        cloud
    };

    for f in 0..6 {
        let rx = f as f64 * 0.08;
        let s = 1.0 + f as f64 * 0.1;
        let cloud = make_scan(rx, 2.5 + f as f64 * 0.10);
        let origin = LtSensorOrigin { x: rx, y: 0.0, z: 0.55, valid: 1 };
        layer.update_from_scan(origin, &cloud, s, None);
        let _ = layer.prepare_predicted_volumes(s);
    }

    let frames = 20usize;
    let mut update_us = 0.0;
    let mut pred_us = 0.0;
    for f in 0..frames {
        let rx = (f + 6) as f64 * 0.08;
        let s = 2.0 + f as f64 * 0.1;
        let cloud = make_scan(rx, 3.1 + f as f64 * 0.10);
        let origin = LtSensorOrigin { x: rx, y: 0.0, z: 0.55, valid: 1 };
        let t0 = Instant::now();
        layer.update_from_scan(origin, &cloud, s, None);
        let t1 = Instant::now();
        let _ = layer.prepare_predicted_volumes(s);
        let t2 = Instant::now();
        update_us += (t1 - t0).as_secs_f64() * 1e6;
        pred_us += (t2 - t1).as_secs_f64() * 1e6;
    }
    let nf = frames as f64;
    eprintln!(
        "[motion_layer 20k 2048-rays] update={:.1}us pred_vols={:.1}us total={:.1}us | hit_cells={} (slots={}) free_cells={}",
        update_us / nf,
        pred_us / nf,
        (update_us + pred_us) / nf,
        layer.hit_cells.size(),
        layer.hit_cells.slots.len(),
        layer.free_cells.size(),
    );
}
