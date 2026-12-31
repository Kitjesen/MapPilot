use super::*;

#[test]
fn dynamic_cluster_confirmation_and_prediction_roundtrip() {
    let mut cfg = LtMotionLayerConfig::default();
    cfg.voxel_size_m = 0.10;
    cfg.decay_s = 10.0;
    cfg.ray_clear_max_range_m = 4.0;
    cfg.ray_clearing_interval_s = 0.0;
    cfg.max_clearing_rays = 100;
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
