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
    let (mut t_upd, mut t_clu, mut t_snap, mut t_pred, mut t_vol) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for f in 0..frames {
        let s = 10.0 + (f as f64) * 0.1;
        let a = Instant::now();
        layer.update_from_scan(origin, &points, s, None);
        let b = Instant::now();
        let _ = layer.prepare_dynamic_clusters(32, s);
        let c = Instant::now();
        let _ = layer.prepare_snapshot(20_000, s);
        let d = Instant::now();
        let _ = layer.prepare_snapshot_predicted_dynamic(MAX_DYNAMIC_PREDICTION_POINTS, s);
        let e = Instant::now();
        let _ = layer.prepare_predicted_volumes(s);
        let g = Instant::now();
        t_upd += (b - a).as_secs_f64() * 1e3;
        t_clu += (c - b).as_secs_f64() * 1e3;
        t_snap += (d - c).as_secs_f64() * 1e3;
        t_pred += (e - d).as_secs_f64() * 1e3;
        t_vol += (g - e).as_secs_f64() * 1e3;
    }
    let nf = frames as f64;
    let ms_per_frame = (t_upd + t_clu + t_snap + t_pred + t_vol) / nf;
    println!(
        "[motion_layer bench] 20k LiDAR frame full pipeline: {ms_per_frame:.3} ms/frame \
         (upd={:.3}, clu={:.3}, snap={:.3}, pred={:.3}, vol={:.3} | cells={}, obstacles={}, rays={})",
        t_upd / nf,
        t_clu / nf,
        t_snap / nf,
        t_pred / nf,
        t_vol / nf,
        layer.stats().cells,
        layer.stats().obstacle_cells,
        layer.stats().raycast_rays
    );
    assert!(layer.size() > 0);
}

// Codex witness: ray (0,0,0)->(1.5,2.0,0) at voxel_size=0.125 must mark (3,5,0) and (6,7,0) free.
#[test]
fn ray_clear_preserves_exact_free_cells() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.125;
    cfg.ray_clearing_interval_s = 0.0;
    cfg.free_min_frames = 1;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        valid: 1,
    };
    let scan = [1.5_f32, 2.0, 0.0, 1.0];
    layer.update_from_scan(origin, &scan, 1.0, None);

    let q1 = layer.query(0.4375, 0.6875, 0.0625, 1.0); // cell (3,5,0)
    assert_eq!(q1.state, CellState::Free as i32, "(3,5,0) must be marked free");
    assert_eq!(q1.free_frames, 1);

    let q2 = layer.query(0.8125, 0.9375, 0.0625, 1.0); // cell (6,7,0)
    assert_eq!(q2.state, CellState::Free as i32, "(6,7,0) must be marked free");
    assert_eq!(q2.free_frames, 1);
}

// Codex witness: coarsening 8x8x8 block (512 cells) to max_points=64 must keep 64 (cbrt), not 27.
#[test]
fn coarsen_cbrt_keeps_full_64_coverage() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.125;
    cfg.inflation_radius_m = 0.01;
    cfg.min_hits = 1;
    cfg.ray_clear_max_range_m = 0.0;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        valid: 0,
    };
    let mut pts = Vec::with_capacity(512 * 4);
    for ix in 0..8 {
        for iy in 0..8 {
            for iz in 0..8 {
                let x = (ix as f32 + 0.5) * 0.125;
                let y = (iy as f32 + 0.5) * 0.125;
                let z = (iz as f32 + 0.5) * 0.125;
                pts.extend_from_slice(&[x, y, z, 0.5]);
            }
        }
    }
    layer.update_from_scan(origin, &pts, 1.0, None);
    let kept = layer.prepare_snapshot(64, 1.0);
    assert_eq!(kept, 64, "cbrt(512/64)=2 coarsening must retain all 64 representatives");
}
