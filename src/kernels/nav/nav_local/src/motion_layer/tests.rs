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
}

#[test]
fn sparse_hits_need_matching_track() {
    let mut layer = MotionLayer::new(LtMotionLayerConfig {
        voxel_size_m: 0.10,
        dynamic_min_cells: 8,
        ray_clearing_interval_s: 0.0,
        ..Default::default()
    });
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.35, valid: 1 };
    let mut rays = Vec::new();
    let mut hits = Vec::new();
    for i in 0..4 {
        let y = 0.05 + 0.10 * i as f32;
        rays.extend_from_slice(&[3.0, 2.0 * y, 0.35, 0.35]);
        hits.extend_from_slice(&[1.55, y, 0.35, 0.35]);
    }
    for time in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &rays, time, None);
    }
    // An unrelated confirmed track should only coast. It cannot enable a
    // new track or promote the tentative track next to these four hits.
    layer.cluster_tracks.push(ClusterTrack {
        id: 10, x: -3.0, confirmed: true, last_seen_s: 0.3, ..Default::default()
    });
    layer.cluster_tracks.push(ClusterTrack {
        id: 11, x: 1.45, y: 0.2, z: 0.35, last_seen_s: 0.3, ..Default::default()
    });
    layer.update_from_scan(origin, &hits, 0.4, None);
    layer.prepare_dynamic_clusters(8, 0.4);
    assert_eq!(layer.candidate_nodes_scratch.len(), 4);
    assert!(layer.candidate_nodes_scratch.iter().all(|n| n.strong_free));
    assert_eq!(layer.cluster_tracks.len(), 2);
    assert!(layer.cluster_tracks.iter().all(|t| t.last_seen_s == 0.3));
    assert!(layer.observed_dynamic_clusters().is_empty());
    assert_eq!(layer.current_dynamic_keys.size(), 0);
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
        let _ = layer.prepare_predicted_volumes(s);
    }
    let frames = 20usize;
    let (mut t_upd, mut t_clu, mut t_vol) = (0.0, 0.0, 0.0);
    for f in 0..frames {
        let s = 10.0 + (f as f64) * 0.1;
        let a = Instant::now();
        layer.update_from_scan(origin, &points, s, None);
        let b = Instant::now();
        let _ = layer.prepare_dynamic_clusters(32, s);
        let c = Instant::now();
        let _ = layer.prepare_predicted_volumes(s);
        let g = Instant::now();
        t_upd += (b - a).as_secs_f64() * 1e3;
        t_clu += (c - b).as_secs_f64() * 1e3;
        t_vol += (g - c).as_secs_f64() * 1e3;
    }
    let nf = frames as f64;
    let ms_per_frame = (t_upd + t_clu + t_vol) / nf;
    println!(
        "[motion_layer bench] 20k LiDAR frame pipeline: {ms_per_frame:.3} ms/frame \
         (upd={:.3}, clu={:.3}, vol={:.3} | cells={}, obstacles={}, rays={})",
        t_upd / nf,
        t_clu / nf,
        t_vol / nf,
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
        layer.hit_cells.slots_len(),
        layer.free_cells.size(),
    );
}

// Asymmetric Z-ring covers up to +3.76 m above sensor with zero HashMap overflow at z = +3.2 m.
#[test]
fn asymmetric_z_ring_no_overflow_at_high_z() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.decay_s = 10.0;
    cfg.ray_clear_max_range_m = 4.5;
    cfg.max_clearing_rays = 256;
    let mut layer = MotionLayer::new(cfg);

    let origin = LtSensorOrigin {
        x: 0.0,
        y: 0.0,
        z: 0.55,
        valid: 1,
    };
    let pts: [f32; 12] = [
        1.0, 0.0, 3.60, 3.05,
        1.2, 0.4, 3.60, 3.05,
        -1.0, -0.4, 3.60, 3.05,
    ];
    layer.update_from_scan(origin, &pts, 1.0, None);
    assert_eq!(
        layer.free_cells.overflow_len(),
        0,
        "upward rays at z=+3.2 m must stay inside asymmetric Z-ring with zero overflow"
    );
    let q = layer.query(0.90, 0.0, 3.24, 1.0);
    assert_eq!(q.state, CellState::Free as i32);

    // Roll upward by +0.50 m and verify asymmetric hysteresis keeps high rays in-ring.
    let origin_up = LtSensorOrigin {
        x: 0.0,
        y: 0.0,
        z: 1.05,
        valid: 1,
    };
    let pts_up: [f32; 4] = [1.0, 0.0, 4.10, 3.05];
    layer.update_from_scan(origin_up, &pts_up, 1.1, None);
    assert_eq!(layer.free_cells.overflow_len(), 0);
}

// FreeVoxelMap oldest_alive advances on prune and decay_s == 0 never wraps u16 stamp IDs.
#[test]
fn free_voxel_map_oldest_alive_and_no_u16_wrap() {
    let mut map = FreeVoxelMap::default();
    map.prepare_ring(VoxelKey { x: 0, y: 0, z: 0 }, 16, 16);
    for i in 1..=10 {
        map.mark_free(VoxelKey { x: i, y: 0, z: 0 }, i as f64);
    }
    assert_eq!(map.oldest_alive_id(), 1);
    map.prune(10.0, 3.5);
    assert_eq!(map.oldest_alive_id(), 7);
    assert!(map.find(VoxelKey { x: 1, y: 0, z: 0 }).is_none());
    assert!(map.find(VoxelKey { x: 8, y: 0, z: 0 }).is_some());

    // Simulate decay_s == 0.0 across >u16::MAX distinct frames: must spill to overflow, never wrap.
    let mut no_decay = FreeVoxelMap::default();
    no_decay.prepare_ring(VoxelKey { x: 0, y: 0, z: 0 }, 32, 16);
    let key_for = |i: usize| VoxelKey {
        x: (i % 64) as i32 - 32,
        y: ((i / 64) % 64) as i32 - 32,
        z: (i / 4096) as i32 - 8,
    };
    let total = (u16::MAX as usize) + 65;
    for i in 0..total {
        no_decay.mark_free(key_for(i), 1.0 + (i as f64) * 0.01);
    }
    assert!(
        no_decay.overflow_len() >= 65,
        "saturated stamp table must spill cleanly to overflow instead of wrapping u16"
    );
    assert_eq!(no_decay.size(), total);
    assert!(no_decay.find(key_for(0)).is_some());
    assert!(no_decay.find(key_for(total - 1)).is_some());

    // Updating an existing ring cell after saturation migrates it cleanly without double-counting.
    no_decay.mark_free(key_for(0), 10_000.0);
    assert_eq!(no_decay.size(), total);
    assert_eq!(no_decay.find(key_for(0)).unwrap().free_frames, 2);
}

// Abruptly-stopped actor de-confirms on frame 1; occluded/coasted track leaves observed clusters
// (preventing static wall carving) while staying in dynamic_clusters for safety prediction.
#[test]
fn abrupt_stop_and_coast_leave_observed_clusters() {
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
    cfg.dynamic_track_ttl_s = 0.60;

    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.4, valid: 1 };
    let mut free_rays = Vec::new();
    for iy in -10..=10 {
        let y = iy as f32 * 0.08;
        for iz in 2..=6 {
            free_rays.extend_from_slice(&[3.5, y, iz as f32 * 0.08, iz as f32 * 0.08]);
        }
    }
    let make_box = |cx: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for dx in [-0.08_f32, 0.0, 0.08] {
            for dy in [-0.08_f32, 0.0, 0.08] {
                pts.extend_from_slice(&[cx + dx, dy, 0.32, 0.32]);
            }
        }
        pts
    };
    let setup_confirmed = || -> MotionLayer {
        let mut layer = MotionLayer::new(cfg);
        for s in [0.1, 0.2, 0.3] {
            layer.update_from_scan(origin, &free_rays, s, None);
        }
        for (k, x) in [2.4_f32, 2.3, 2.2].iter().enumerate() {
            let t = 1.0 + k as f64 * 0.1;
            layer.update_from_scan(origin, &make_box(*x), t, None);
            let _ = layer.prepare_dynamic_clusters(8, t);
        }
        assert_eq!(layer.dynamic_clusters().len(), 1);
        assert_eq!(layer.observed_dynamic_clusters().len(), 1);
        layer
    };

    // Case 1: abrupt stop at x = 2.2 drops out immediately on frame 1 (no EMA coasting).
    let mut stop_layer = setup_confirmed();
    stop_layer.update_from_scan(origin, &make_box(2.2), 1.3, None);
    assert_eq!(stop_layer.prepare_dynamic_clusters(8, 1.3), 0);
    assert!(stop_layer.observed_dynamic_clusters().is_empty());
    assert!(stop_layer.dynamic_clusters().is_empty());

    // Case 2: unmatched/occluded actor coasts in dynamic_clusters but NOT observed_dynamic_clusters.
    let mut coast_layer = setup_confirmed();
    let bg_only: [f32; 4] = [3.5, 1.5, 0.4, 0.4];
    coast_layer.update_from_scan(origin, &bg_only, 1.3, None);
    assert_eq!(coast_layer.prepare_dynamic_clusters(8, 1.3), 1);
    assert_eq!(coast_layer.dynamic_clusters().len(), 1);
    assert!(
        coast_layer.observed_dynamic_clusters().is_empty(),
        "coasted unmatched track must not appear in observed_dynamic_clusters"
    );
}

// Blind-corner emerging pedestrian (trailing edge pinned at corner, leading edge entering
// prior-free corridor air) confirms promptly while an uncovered static wall stays rejected.
#[test]
fn blind_corner_emergence_confirms_promptly() {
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

    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.50, valid: 1 };
    let mut free_rays = Vec::new();
    for iy in -2..=14 {
        let y = iy as f32 * 0.08;
        for iz in 1..=10 {
            free_rays.extend_from_slice(&[3.5, y, iz as f32 * 0.08, iz as f32 * 0.08]);
        }
    }
    let make_emerging = |y_cols: i32| -> Vec<f32> {
        let mut pts = Vec::new();
        for iy in 0..=y_cols {
            let y = iy as f32 * 0.08;
            for iz in 4..=7 {
                let z = iz as f32 * 0.08;
                pts.extend_from_slice(&[2.0, y, z, z]);
            }
        }
        pts
    };

    let mut layer = MotionLayer::new(cfg);
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &free_rays, s, None);
    }
    // Trailing edge stays pinned at y = 0.0 while leading edge steps +Y by 0.16 m/frame.
    for (k, cols) in [2_i32, 4, 6].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.1;
        layer.update_from_scan(origin, &make_emerging(*cols), t, None);
        let _ = layer.prepare_dynamic_clusters(8, t);
    }
    assert_eq!(
        layer.observed_dynamic_clusters().len(),
        1,
        "blind-corner pedestrian must confirm on frame 3 even with pinned trailing edge"
    );
    assert!(layer.observed_dynamic_clusters()[0].vy > 0.4);

    // Same growing geometry uncovered from unknown/occluded space (no prior free air) must NOT confirm.
    let mut static_layer = MotionLayer::new(cfg);
    for (k, cols) in [2_i32, 4, 6].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.1;
        static_layer.update_from_scan(origin, &make_emerging(*cols), t, None);
        assert_eq!(static_layer.prepare_dynamic_clusters(8, t), 0);
    }
}

// FoV-edge phantom at -7 deg without observed trailing free rays is suppressed,
// while the exact same approaching motion inside normal FoV confirms.
#[test]
fn fov_edge_phantom_without_trailing_free_suppressed() {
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

    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.55, valid: 1 };
    let run_case = |z_band: f32| -> usize {
        let mut layer = MotionLayer::new(cfg);
        let mut free_rays = Vec::new();
        // Project rays from origin (0, 0, 0.55) through (2.5, y, z_band) to x = 3.5 so the
        // voxels at x = 2.4..2.6, z = z_band are pre-observed as known-free prior to motion.
        let z_far = 0.55_f32 + (3.5 / 2.5) * (z_band - 0.55);
        for iy in -6..=6 {
            let y = iy as f32 * 0.08;
            free_rays.extend_from_slice(&[3.5, y, z_far, 0.35]);
        }
        for s in [0.1, 0.2, 0.3] {
            layer.update_from_scan(origin, &free_rays, s, None);
        }
        let make_band = |cx: f32| -> Vec<f32> {
            let mut pts = Vec::new();
            for dx in [-0.08_f32, 0.0, 0.08] {
                for dy in [-0.08_f32, 0.0, 0.08] {
                    pts.extend_from_slice(&[cx + dx, dy, z_band, 0.35]);
                }
            }
            pts
        };
        for (k, x) in [2.6_f32, 2.5, 2.4].iter().enumerate() {
            let t = 1.0 + k as f64 * 0.1;
            layer.update_from_scan(origin, &make_band(*x), t, None);
            let _ = layer.prepare_dynamic_clusters(8, t);
        }
        layer.observed_dynamic_clusters().len()
    };

    // z = 0.27 at x = 2.5 from oz = 0.55 sits at atan2(-0.28, 2.5) = -6.39 deg with no trailing free rays.
    assert_eq!(
        run_case(0.27),
        0,
        "FoV-edge phantom at -7 deg without trailing free evidence must be suppressed"
    );
    // z = 0.55 sits at 0 deg (center of FoV) and confirms cleanly.
    assert_eq!(
        run_case(0.55),
        1,
        "approaching object inside normal FoV must confirm"
    );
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

// Downward-scanning multi-beam LiDAR adapts its vertical FoV envelope so mid-FoV actors at
// -5 deg confirm after entering persistent void (> decay_s), while wide flat road wafers do not.
#[test]
fn adaptive_fov_persistent_void_and_wafer_guard() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.12;
    cfg.decay_s = 0.65;
    cfg.ray_clear_max_range_m = 15.0;
    cfg.max_clearing_rays = 4096;
    cfg.dynamic_min_cells = 4;
    cfg.dynamic_free_min_frames = 2;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_speed_mps = 0.25;
    cfg.dynamic_max_speed_mps = 8.0;
    cfg.dynamic_match_distance_m = 1.5;

    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 1.73, valid: 1 };

    // Pre-clear air with multi-beam rays projected through x=6.6..7.2, z=0.55..1.45 (-10..+2 deg)
    // plus one steep downward ray (-22 deg) so observed FoV expands below Mid-360 -7 deg.
    let mut free_rays = Vec::new();
    for iy in -6..=6 {
        let y = iy as f32 * 0.12;
        for iz in 0..=16 {
            let z_mid = 0.48 + iz as f32 * 0.06;
            let z_far = 1.73_f32 + (12.0 / 6.9) * (z_mid - 1.73);
            free_rays.extend_from_slice(&[12.0, y * (12.0 / 6.9), z_far, 0.80]);
        }
    }
    free_rays.extend_from_slice(&[4.0, 0.0, 0.10, 0.10]);
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &free_rays, s, None);
    }
    assert_eq!(
        layer.free_cells.overflow_len(),
        0,
        "15m free-space ring must stay overflow-free"
    );

    // Wait 1.5 s (> decay_s = 0.65 s): persistent multi-frame void must still recall a moving actor
    // centered at elevation ~ -5.5 deg (which would fail a hardcoded Mid-360 -7 deg edge guard).
    let make_actor = |cx: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for dx in [-0.12_f32, 0.0, 0.12] {
            for dz in [0.60_f32, 0.72, 0.84, 0.96, 1.08, 1.20] {
                pts.extend_from_slice(&[cx + dx, 0.0, dz, dz]);
            }
        }
        pts
    };
    for (k, x) in [7.2_f32, 6.9, 6.6].iter().enumerate() {
        let t = 1.8 + k as f64 * 0.1;
        layer.update_from_scan(origin, &make_actor(*x), t, None);
        let _ = layer.prepare_dynamic_clusters(8, t);
    }
    assert_eq!(
        layer.observed_dynamic_clusters().len(),
        1,
        "actor at -5.5 deg in persistent void must confirm on downward-scanning LiDAR"
    );

    // Wide 1-voxel horizontal road wafer below sensor (r > 0.5 m, dz = 0.0 m) must be rejected.
    let mut wafer_layer = MotionLayer::new(cfg);
    for s in [0.1, 0.2, 0.3] {
        wafer_layer.update_from_scan(origin, &free_rays, s, None);
    }
    let make_wafer = |cx: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for ix in -4..=4 {
            for iy in -4..=4 {
                let x = cx + ix as f32 * 0.12;
                let y = iy as f32 * 0.12;
                pts.extend_from_slice(&[x, y, 0.30, 0.30]);
            }
        }
        pts
    };
    for (k, x) in [7.2_f32, 6.9, 6.6].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.1;
        wafer_layer.update_from_scan(origin, &make_wafer(*x), t, None);
        let _ = wafer_layer.prepare_dynamic_clusters(8, t);
    }
    assert_eq!(
        wafer_layer.observed_dynamic_clusters().len(),
        0,
        "wide 1-voxel horizontal ground wafer must be rejected"
    );
}

// Confirmed fast mover retains track association across a curved 0.1 s step exceeding the
// base match distance by modest curvature slack, while unconfirmed candidates stay strictly gated.
#[test]
fn confirmed_track_keeps_curved_match() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.ray_clear_max_range_m = 6.0;
    cfg.max_clearing_rays = 512;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_cells = 6;
    cfg.dynamic_match_distance_m = 0.20;
    cfg.dynamic_max_speed_mps = 3.5;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.8, valid: 1 };

    let mut clear_rays = Vec::new();
    for iy in -24..=0 {
        let y = iy as f32 * 0.08;
        for iz in [0.40_f32, 0.56, 0.72, 0.88] {
            clear_rays.extend_from_slice(&[5.5, y, iz, iz]);
        }
    }
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &clear_rays, s, None);
    }

    let make_box = |cx: f32, cy: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for dx in [-0.08_f32, 0.0, 0.08] {
            for dz in [0.40_f32, 0.56, 0.72, 0.88] {
                pts.extend_from_slice(&[cx + dx, cy, dz, dz]);
            }
        }
        pts
    };
    // Confirm at 1.6 m/s in +Y, then curve sideways by 0.22 m (> 0.20 m base gate, < 0.24 m confirmed slack).
    let path = [
        (3.0_f32, -1.20_f32),
        (3.0, -1.04),
        (3.0, -0.88),
        (3.0, -0.72),
        (3.22, -0.56),
    ];
    let mut confirmed_id = None;
    for (k, &(x, y)) in path.iter().enumerate() {
        let t = 0.4 + k as f64 * 0.1;
        layer.update_from_scan(origin, &make_box(x, y), t, None);
        let _ = layer.prepare_dynamic_clusters(8, t);
        if k == 3 {
            let cs = layer.observed_dynamic_clusters();
            assert_eq!(cs.len(), 1);
            confirmed_id = Some(cs[0].id);
        }
    }
    let clusters = layer.observed_dynamic_clusters();
    assert_eq!(clusters.len(), 1, "confirmed curving mover must keep its track");
    assert_eq!(
        Some(clusters[0].id),
        confirmed_id,
        "confirmed continuity gate must preserve track ID across modest curve drift"
    );
}

// A vertical column with two Z-separated segments bridged through a neighbor column must
// emit each voxel exactly once (no double-counting when the second segment consumes `col_z`).
#[test]
fn split_column_no_double_emit() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.10;
    cfg.ray_clear_max_range_m = 6.0;
    cfg.max_clearing_rays = 512;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_cells = 6;
    cfg.dynamic_match_distance_m = 0.40;
    cfg.dynamic_max_speed_mps = 3.5;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.8, valid: 1 };

    // Clear the volume the C-shaped actor will traverse.
    let mut clear_rays = Vec::new();
    for iy in -12..=12 {
        let y = iy as f32 * 0.10 + 0.05;
        for iz in 2..=12 {
            let z = iz as f32 * 0.10 + 0.05;
            clear_rays.extend_from_slice(&[5.5, y, z, z]);
        }
    }
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &clear_rays, s, None);
    }

    // Build a 10-voxel C-shape: column x=cx has two Z-separated segments (z=3..=4 and z=9..=10)
    // linked through neighbor column x=cx+0.10 (z=5..=8), all in the same 5x5x5 component.
    let make_c = |cx: f32, cy: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for iz in [3, 4, 9, 10] {
            let z = iz as f32 * 0.10 + 0.05;
            pts.extend_from_slice(&[cx, cy, z, z]);
            pts.extend_from_slice(&[cx, cy + 0.10, z, z]);
        }
        for iz in [5, 6, 7, 8] {
            let z = iz as f32 * 0.10 + 0.05;
            pts.extend_from_slice(&[cx + 0.10, cy, z, z]);
        }
        pts
    };

    for (k, &y) in [-0.60_f32, -0.45, -0.30, -0.15].iter().enumerate() {
        let t = 0.4 + k as f64 * 0.1;
        layer.update_from_scan(origin, &make_c(2.55, y), t, None);
        let _ = layer.prepare_dynamic_clusters(8, t);
    }
    let cs = layer.observed_dynamic_clusters();
    assert_eq!(cs.len(), 1, "C-shaped moving actor should confirm as 1 cluster");
    assert_eq!(
        cs[0].cells,
        layer.stats().dynamic_cells,
        "split-column BFS must not double-emit voxels (cluster.cells={} vs unique dynamic_cells={})",
        cs[0].cells,
        layer.stats().dynamic_cells
    );
}

// Online conformal prediction quantile stays near zero on a steady linear walker and rises
// boundedly when the actor executes an abrupt lateral juke perpendicular to its prior heading.
#[test]
fn conformal_quantile_tracks_juke() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.ray_clear_max_range_m = 6.0;
    cfg.max_clearing_rays = 1024;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_cells = 6;
    cfg.dynamic_match_distance_m = 0.55;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.6, valid: 1 };

    let mut clear_rays = Vec::new();
    for iy in -18..=18 {
        let y = iy as f32 * 0.12;
        for iz in 2..=8 {
            let z = iz as f32 * 0.10;
            clear_rays.extend_from_slice(&[5.8, y, z, z]);
        }
    }
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &clear_rays, s, None);
    }

    let make_box = |cx: f32, cy: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for dx in [-0.08_f32, 0.0, 0.08] {
            for dy in [-0.08_f32, 0.0, 0.08] {
                for dz in [0.30_f32, 0.46, 0.62] {
                    pts.extend_from_slice(&[cx + dx, cy + dy, dz, dz]);
                }
            }
        }
        pts
    };

    // Phase 1: steady linear motion along -X over 12 frames (x = 4.6 -> 3.5 m).
    let mut t = 0.4;
    for k in 0..12 {
        let x = 4.6 - k as f32 * 0.10;
        layer.update_from_scan(origin, &make_box(x, 0.0), t, None);
        let _ = layer.prepare_predicted_volumes(t);
        t += 0.1;
    }
    let linear_q = layer.conformal_quantile_m();
    assert!(
        linear_q <= 0.02,
        "steady linear actor should keep conformal quantile near 0 (got {linear_q:.3}m)"
    );

    // Phase 2: sharp lateral juke (+Y at 1.2 m/s while continuing -X) over 8 frames.
    let mut x = 3.5_f32;
    let mut y = 0.0_f32;
    for _ in 0..8 {
        x -= 0.08;
        y += 0.12;
        layer.update_from_scan(origin, &make_box(x, y), t, None);
        let _ = layer.prepare_predicted_volumes(t);
        t += 0.1;
    }
    let juke_q = layer.conformal_quantile_m();
    assert!(
        (0.08..=0.24).contains(&juke_q),
        "abrupt lateral juke must raise bounded conformal quantile (got {juke_q:.3}m)"
    );

    // Once dynamic tracks vanish for > 8 s, stale conformal inflation must reset cleanly to 0.
    let quiet_t = t + 10.0;
    layer.update_from_scan(origin, &[], quiet_t, None);
    let _ = layer.prepare_predicted_volumes(quiet_t);
    assert_eq!(
        layer.conformal_quantile_m(),
        0.0,
        "stale conformal quantile must expire after > 8 s without dynamic tracks"
    );

    layer.set_conformal_max_pad_m(0.0);
    assert_eq!(layer.conformal_quantile_m(), 0.0);
}

// Transitioning a voxel to `Cleared` must reset `hit_frames` so later pedestrians traversing the
// same corridor cell are not promoted straight to `Static` on frame 1.
#[test]
fn cleared_cell_resets_hit_frames() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.10;
    cfg.static_min_frames = 3;
    cfg.static_free_min_frames = 2;
    cfg.decay_s = 10.0;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.5, valid: 1 };
    let hit = [2.05_f32, 0.05, 0.55, 0.55];
    let pass_through = [4.05_f32, 0.05, 0.55, 0.55];

    for k in 0..3 {
        layer.update_from_scan(origin, &hit, 1.0 + k as f64 * 0.1, None);
    }
    assert_eq!(layer.query(2.05, 0.05, 0.55, 1.2).state, 3, "3 hits must reach Static");

    for k in 0..2 {
        layer.update_from_scan(origin, &pass_through, 1.4 + k as f64 * 0.1, None);
    }
    let cleared = layer.query(2.05, 0.05, 0.55, 1.5);
    assert_eq!(cleared.state, 4, "ray clear must reach Cleared");
    assert_eq!(cleared.hit_frames, 0, "Cleared cell must reset hit_frames");

    layer.update_from_scan(origin, &hit, 1.7, None);
    assert_eq!(
        layer.query(2.05, 0.05, 0.55, 1.7).state,
        2,
        "first re-hit after Cleared must be Occupied, not immediately Static"
    );
}

// Stale conformal inflation must expire after > 8 s even when a stopped/unconfirmed bystander
// remains visible in `cluster_tracks`.
#[test]
fn conformal_expires_with_stopped_actor() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.ray_clear_max_range_m = 6.0;
    cfg.max_clearing_rays = 2048;
    let mut layer = MotionLayer::new(cfg);
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.6, valid: 1 };
    let mut clear_rays = Vec::new();
    for iy in -14..=14 {
        for iz in 2..=8 {
            clear_rays.extend_from_slice(&[5.8, iy as f32 * 0.12, iz as f32 * 0.10, iz as f32 * 0.10]);
        }
    }
    for s in [0.1, 0.2, 0.3] {
        layer.update_from_scan(origin, &clear_rays, s, None);
    }
    let make_box = |cx: f32, cy: f32| -> Vec<f32> {
        let mut pts = Vec::new();
        for dx in [-0.08_f32, 0.0, 0.08] {
            for dy in [-0.08_f32, 0.0, 0.08] {
                for dz in [0.30_f32, 0.46, 0.62] {
                    pts.extend_from_slice(&[cx + dx, cy + dy, dz, dz]);
                }
            }
        }
        pts
    };
    let mut t = 0.4;
    for k in 0..10 {
        layer.update_from_scan(origin, &make_box(4.6 - k as f32 * 0.10, 0.0), t, None);
        let _ = layer.prepare_predicted_volumes(t);
        t += 0.1;
    }
    let (mut x, mut y) = (3.6_f32, 0.0_f32);
    for _ in 0..8 {
        x -= 0.08;
        y += 0.12;
        layer.update_from_scan(origin, &make_box(x, y), t, None);
        let _ = layer.prepare_predicted_volumes(t);
        t += 0.1;
    }
    assert!(layer.conformal_quantile_m() > 0.05);
    // Actor now stands still for 10 s (unconfirmed track stays alive on every scan).
    for _ in 0..20 {
        t += 0.5;
        layer.update_from_scan(origin, &make_box(x, y), t, None);
        let _ = layer.prepare_predicted_volumes(t);
    }
    assert_eq!(
        layer.conformal_quantile_m(),
        0.0,
        "stale conformal quantile must expire when only stopped unconfirmed tracks remain"
    );
}

// Thin wall-boundary noise skin sliding along a static corridor wall is rejected, while a real
// volumetric pedestrian walking parallel to that same wall still confirms cleanly.
#[test]
fn static_wall_skin_rejected_near_wall_mover_kept() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.decay_s = 10.0;
    cfg.ray_clear_max_range_m = 5.0;
    cfg.max_clearing_rays = 1024;
    cfg.dynamic_min_cells = 8;
    cfg.dynamic_free_min_frames = 2;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_speed_mps = 0.25;
    cfg.dynamic_max_speed_mps = 2.5;

    let origin = LtSensorOrigin { x: 0.0, y: 0.60, z: 0.50, valid: 1 };

    // Pre-clear corridor air in y = [0.08, 0.56] alongside a solid static wall at y = 0.02.
    let mut warmup = Vec::new();
    for ix in 8..=48 {
        let x = ix as f32 * 0.08;
        for iz in 2..=10 {
            let z = iz as f32 * 0.08;
            // Solid static wall (never seen as free) at y = 0.02 (iy = 0).
            warmup.extend_from_slice(&[x, 0.02, z, z]);
        }
    }
    for iy in 1..=7 {
        let y = iy as f32 * 0.08 + 0.04;
        for iz in 2..=10 {
            let z = iz as f32 * 0.08;
            warmup.extend_from_slice(&[4.2, y, z, z]);
        }
    }

    // Case 1: 1-voxel-thick noise skin at y = 0.10 (iy = 1, flush against iy = 0 static wall)
    // sliding +X along the wall must NOT confirm.
    let mut wall_layer = MotionLayer::new(cfg);
    for s in [0.1, 0.2, 0.3] {
        wall_layer.update_from_scan(origin, &warmup, s, None);
    }
    for (k, x0) in [1.2_f32, 1.4, 1.6, 1.8].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.2;
        let mut scan = warmup.clone();
        for dx in 0..8 {
            let x = x0 + dx as f32 * 0.08;
            for iz in 3..=7 {
                let z = iz as f32 * 0.08;
                scan.extend_from_slice(&[x, 0.10, z, z]);
            }
        }
        wall_layer.update_from_scan(origin, &scan, t, None);
        let n = wall_layer.prepare_dynamic_clusters(8, t);
        assert_eq!(n, 0, "sliding static-wall noise skin must not confirm at frame {k}");
    }

    // Case 2: Volumetric pedestrian (0.40 m wide) walking +X parallel to the same wall confirms.
    let mut ped_layer = MotionLayer::new(cfg);
    for s in [0.1, 0.2, 0.3] {
        ped_layer.update_from_scan(origin, &warmup, s, None);
    }
    for (k, x0) in [1.2_f32, 1.4, 1.6].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.2;
        let mut scan = warmup.clone();
        for dx in -1..=1 {
            let x = x0 + dx as f32 * 0.08;
            for dy in 0..=4 {
                let y = 0.18 + dy as f32 * 0.08;
                for iz in 3..=8 {
                    let z = iz as f32 * 0.08;
                    scan.extend_from_slice(&[x, y, z, z]);
                }
            }
        }
        ped_layer.update_from_scan(origin, &scan, t, None);
        let _ = ped_layer.prepare_dynamic_clusters(8, t);
    }
    assert_eq!(
        ped_layer.observed_dynamic_clusters().len(),
        1,
        "volumetric pedestrian walking parallel to static wall must still confirm"
    );
}

// Lower strip of a static wall whose own z-slice was ray-cleared (e.g. grazing/multipath/ground
// rays) is still rejected when solid multi-frame Static wall voxels sit directly above it.
#[test]
fn cleared_lower_wall_band_rejected() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.decay_s = 10.0;
    cfg.ray_clear_max_range_m = 5.0;
    cfg.max_clearing_rays = 1024;
    cfg.dynamic_min_cells = 8;
    cfg.dynamic_free_min_frames = 2;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_speed_mps = 0.25;
    cfg.dynamic_max_speed_mps = 2.5;

    let origin = LtSensorOrigin { x: 0.0, y: 0.65, z: 0.50, valid: 1 };
    let mut warmup = Vec::new();
    for ix in 8..=48 {
        let x = ix as f32 * 0.08;
        // Solid upper wall at y = 0.02, z = 0.40..0.96 (never cleared).
        for iz in 5..=12 {
            let z = iz as f32 * 0.08;
            warmup.extend_from_slice(&[x, 0.02, z, z]);
        }
        // Rays to ground behind the wall clear the lower wall band (z = 0.16..0.32).
        warmup.extend_from_slice(&[x, -0.60, 0.0, 0.0]);
        warmup.extend_from_slice(&[x, -0.30, 0.0, 0.0]);
    }
    let mut layer = MotionLayer::new(cfg);
    for s in [0.1, 0.2, 0.3, 0.4] {
        layer.update_from_scan(origin, &warmup, s, None);
    }
    for (k, x0) in [1.0_f32, 1.2, 1.4, 1.6].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.2;
        let mut scan = warmup.clone();
        for dx in 0..10 {
            let x = x0 + dx as f32 * 0.08;
            for iz in 2..=4 {
                let z = iz as f32 * 0.08;
                scan.extend_from_slice(&[x, 0.02, z, z]);
            }
        }
        layer.update_from_scan(origin, &scan, t, None);
        let n = layer.prepare_dynamic_clusters(8, t);
        assert_eq!(n, 0, "cleared lower wall band under Static upper wall must not confirm at frame {k}");
    }
}

// Curved cylindrical barrel with a ray-cleared lower band under its Static upper body is
// rejected by structure check, and a low static curb (nothing above) is rejected by persistent
// static occupancy while a standing-then-walking pedestrian advancing into free air still confirms.
#[test]
fn static_barrel_and_low_curb_rejected_walker_kept() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.08;
    cfg.decay_s = 10.0;
    cfg.ray_clear_max_range_m = 5.0;
    cfg.max_clearing_rays = 1024;
    cfg.dynamic_min_cells = 8;
    cfg.dynamic_free_min_frames = 2;
    cfg.dynamic_confirm_frames = 3;
    cfg.dynamic_min_speed_mps = 0.25;
    cfg.dynamic_max_speed_mps = 2.5;

    // Case 1: Static cylindrical barrel (r = 0.32 m, h = 1.0 m) at (2.0, 0.8) whose curved
    // lower band (z = 0.16..0.32) is ray-cleared while upper cylinder (z = 0.40..0.96) is Static.
    let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.55, valid: 1 };
    let barrel_arc = |ang_lo: f32, ang_hi: f32, z_lo: i32, z_hi: i32| -> Vec<f32> {
        let mut pts = Vec::new();
        for step in 0..=14 {
            let a = ang_lo + (ang_hi - ang_lo) * (step as f32 / 14.0);
            let x = 2.0 + 0.32 * a.cos();
            let y = 0.8 + 0.32 * a.sin();
            for iz in z_lo..=z_hi {
                let z = iz as f32 * 0.08;
                pts.extend_from_slice(&[x, y, z, z]);
            }
        }
        pts
    };
    let mut warmup = barrel_arc(-2.6, -0.5, 5, 11);
    // Rays aimed at fake ground behind barrel clear its lower band.
    for ix in 0..10 {
        let gx = 1.8 + ix as f32 * 0.12;
        warmup.extend_from_slice(&[gx, 1.50, 0.0, 0.0]);
        warmup.extend_from_slice(&[gx, 1.70, 0.0, 0.0]);
    }
    let mut barrel_layer = MotionLayer::new(cfg);
    for s in [0.1, 0.2, 0.3, 0.4] {
        barrel_layer.update_from_scan(origin, &warmup, s, None);
    }
    // Visible lower arc shifts along +X as viewer passes by.
    for (k, (a0, a1)) in [(-2.5_f32, -1.5_f32), (-2.1, -1.1), (-1.7, -0.7), (-1.3, -0.3)]
        .iter()
        .enumerate()
    {
        let t = 1.0 + k as f64 * 0.2;
        let mut scan = warmup.clone();
        scan.extend(barrel_arc(*a0, *a1, 2, 4));
        barrel_layer.update_from_scan(origin, &scan, t, None);
        assert_eq!(
            barrel_layer.prepare_dynamic_clusters(8, t),
            0,
            "static cylinder lower arc under Static upper body must not confirm at frame {k}"
        );
    }

    // Case 2: Low static curb (z = 0.16..0.32, nothing above) rejected when persistent static
    // map marks the curb footprint saturated, whereas a pedestrian walking out of a previously
    // static standing spot into free air still confirms cleanly.
    let mut curb_layer = MotionLayer::new(cfg);
    let mut clear_rays = Vec::new();
    for iy in -4..=10 {
        let y = iy as f32 * 0.08;
        for iz in 2..=8 {
            clear_rays.extend_from_slice(&[4.2, y, iz as f32 * 0.08, iz as f32 * 0.08]);
        }
    }
    for s in [0.1, 0.2, 0.3] {
        curb_layer.update_from_scan(origin, &clear_rays, s, None);
    }
    let make_block = |cx: f32, cy: f32, z_hi: i32| -> Vec<f32> {
        let mut pts = Vec::new();
        for dx in -1..=1 {
            for dy in -1..=1 {
                for iz in 2..=z_hi {
                    let z = iz as f32 * 0.08;
                    pts.extend_from_slice(&[cx + dx as f32 * 0.08, cy + dy as f32 * 0.08, z, z]);
                }
            }
        }
        pts
    };
    let curb_static = |x: f64, y: f64, z: f64| -> bool {
        (1.0..=2.2).contains(&x) && (-0.20..=0.20).contains(&y) && (0.10..=0.40).contains(&z)
    };
    for (k, cx) in [1.2_f32, 1.4, 1.6, 1.8].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.2;
        curb_layer.update_from_scan(origin, &make_block(*cx, 0.0, 4), t, None);
        let n = curb_layer.prepare_dynamic_clusters_with_static(8, t, curb_static);
        assert_eq!(n, 0, "low static curb phantom must be rejected by persistent static map at {k}");
    }

    // Standing-then-walking pedestrian: old standing spot at x in [0.9, 1.3] is saturated static,
    // pedestrian walks +X into free air (x = 1.2 -> 1.4 -> 1.6 -> 1.8) and must confirm.
    let mut walk_layer = MotionLayer::new(cfg);
    for s in [0.1, 0.2, 0.3] {
        walk_layer.update_from_scan(origin, &clear_rays, s, None);
    }
    let standing_spot = |x: f64, y: f64, z: f64| -> bool {
        (0.9..=1.3).contains(&x) && (-0.20..=0.20).contains(&y) && (0.10..=0.80).contains(&z)
    };
    for (k, cx) in [1.2_f32, 1.4, 1.6, 1.8].iter().enumerate() {
        let t = 1.0 + k as f64 * 0.2;
        walk_layer.update_from_scan(origin, &make_block(*cx, 0.0, 7), t, None);
        let _ = walk_layer.prepare_dynamic_clusters_with_static(8, t, standing_spot);
    }
    assert_eq!(
        walk_layer.observed_dynamic_clusters().len(),
        1,
        "standing-then-walking pedestrian advancing into free air must confirm"
    );
}
