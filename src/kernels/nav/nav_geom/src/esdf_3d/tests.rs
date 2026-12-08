use super::rebuild::edt_1d_u16_to_dist;
use super::*;
use crate::scan_grid::{LtScanGridConfig, LtScanNoGoBox, ScanBitmaps, ScanGrid};

fn set_voxel(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
    let idx = (z * sy + y) * sx + x;
    buf[idx >> 3] |= 1u8 << (idx & 7);
}

fn make_grid(sx: i32, sy: i32, sz: i32, res: f64, no_go: Vec<LtScanNoGoBox>) -> ScanGrid {
    let cfg = LtScanGridConfig {
        valid: 1,
        check_obstacle: 1,
        collision_valid: 1,
        allow_boundary_departure: 1,
        configured_resolution: res,
        cylinder_offset: 0.15,
        cylinder_radius: 0.28,
        clearance_below: 0.20,
        clearance_above: 0.80,
        heading_align_threshold_rad: 0.9,
        max_departure_yaw_rate_rad_s: 1.2,
        heading_sweep_padding: 0.0,
        robot_yaw: 0.0,
        robot_pos: [0.0, 0.0, 0.45],
        prediction_age_s: 0.0,
        prediction_horizon_s: 1.0,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        resolution: res,
        aabb_min: [-3.0, -3.0, 0.0],
        aabb_max: [
            -3.0 + (sx as f64) * res,
            -3.0 + (sy as f64) * res,
            (sz as f64) * res,
        ],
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
    ScanGrid::from_parts(&cfg, Vec::new(), no_go, Vec::new(), None, None)
}

// Exact 1D Felzenszwalb-Huttenlocher integer-squared EDT matches brute force.
#[test]
fn edt_1d_matches_bruteforce() {
    let f = [INF_SQ_U16, INF_SQ_U16, 0, INF_SQ_U16, INF_SQ_U16, INF_SQ_U16, 0, INF_SQ_U16];
    let mut out = [0.0_f32; 8];
    let mut v = [0u16; 8];
    let mut z = [0.0_f32; 9];
    let inv_2d = build_inv_2d();
    let lut: Vec<f32> = (0..=64).map(|sq| sq as f32).collect();
    edt_1d_u16_to_dist(&f, &mut v, &mut z, &inv_2d, &lut, 64.0, &mut out, 0, 1);
    let expected = [4.0, 1.0, 0.0, 1.0, 4.0, 1.0, 0.0, 1.0];
    for i in 0..8 {
        assert!((out[i] - expected[i]).abs() < 1e-5, "idx {i}: {} != {}", out[i], expected[i]);
    }
}

// Floor below clearance_below does not reduce clearance; low overhang blocks; high lintel stays free.
#[test]
fn floor_excluded_and_overhang_detected() {
    let (sx, sy, sz) = (120usize, 120usize, 40usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let mut meas = vec![0u8; bytes];
    let inf = vec![0u8; bytes];

    // Fill flat floor at z = 0.025 (gz = 0).
    for gy in 0..sy {
        for gx in 0..sx {
            set_voxel(&mut meas, sx, sy, gx, gy, 0);
        }
    }
    // High lintel at x = 1.0 m, z = 1.625 m (gz = 32, above 0.45 + 0.80 = 1.25 m).
    let gx_lintel = ((1.0 - (-3.0)) / res) as usize;
    for gy in 40..80 {
        set_voxel(&mut meas, sx, sy, gx_lintel, gy, 32);
    }
    // Low overhang at x = -1.0 m, z = 0.925 m (gz = 18, inside [0.25, 1.25]).
    let gx_overhang = ((-1.0 - (-3.0)) / res) as usize;
    for gy in 40..80 {
        set_voxel(&mut meas, sx, sy, gx_overhang, gy, 18);
    }

    let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, [0.0, 0.0, 0.45], 1, 0);

    // At origin (x = 0, z = 0.45): only the low overhang at x = -1.0 matters (~0.95..1.05 m).
    let (d_origin, grad_origin) = esdf.distance_and_grad([0.0, 0.0, 0.45]);
    assert!(
        (d_origin - 0.98).abs() <= 0.12,
        "origin distance should reflect overhang ~1.0m, not floor: got {d_origin}"
    );
    assert!(
        grad_origin[0] > 0.7,
        "gradient at origin should point +x away from overhang at x=-1: {:?}",
        grad_origin
    );

    // Directly under the high lintel (x = 1.0, z = 0.45): distance to overhang is ~2.0 m.
    let d_under_lintel = esdf.distance_m([1.0, 0.0, 0.45]);
    assert!(
        d_under_lintel > 1.80,
        "high lintel at z=1.625 must not block z=0.45: got {d_under_lintel}"
    );

    // Directly under the low overhang (x = -1.0, z = 0.45): distance is ~0.
    let d_under_overhang = esdf.distance_m([-1.0, 0.0, 0.45]);
    assert!(
        d_under_overhang <= 0.06,
        "low overhang at z=0.925 must block z=0.45: got {d_under_overhang}"
    );
}

// Distinct multi-level surfaces at the same XY retain independent obstacle clearance.
#[test]
fn multilevel_xy_stays_distinct() {
    let (sx, sy, sz) = (120usize, 120usize, 44usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let mut meas = vec![0u8; bytes];
    let inf = vec![0u8; bytes];

    // Pillar ONLY on upper deck: z in [1.40, 1.80] at (x=0.5, y=0.0).
    let gx = ((0.5 - (-3.0)) / res) as usize;
    let gy = ((0.0 - (-3.0)) / res) as usize;
    for gz in 28..36 {
        set_voxel(&mut meas, sx, sy, gx, gy, gz);
    }

    let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, [0.0, 0.0, 0.85], 1, 0);

    // Lower deck (z = 0.45, clearance_above = 0.80 -> top 1.25 < 1.40) stays free.
    let d_lower = esdf.distance_m([0.525, 0.025, 0.45]);
    assert!(
        d_lower > 3.0,
        "upper-deck pillar must not block lower deck: got {d_lower}"
    );
    // Upper deck (z = 1.45) is blocked right at the pillar center (0.525, 0.025).
    let d_upper = esdf.distance_m([0.525, 0.025, 1.45]);
    assert!(
        d_upper <= 0.05,
        "upper-deck pillar must block upper deck: got {d_upper}"
    );
}

// No-go boxes stamp into the 3D ESDF and incremental cache avoids redundant rebuilds.
#[test]
fn nogo_box_and_rebuild_hysteresis() {
    let (sx, sy, sz) = (80usize, 80usize, 30usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let meas = vec![0u8; bytes];
    let inf = vec![0u8; bytes];
    let nogo = vec![LtScanNoGoBox {
        min: [0.8, -0.5, 0.0],
        max: [1.2, 0.5, 1.0],
    }];
    let grid = make_grid(sx as i32, sy as i32, sz as i32, res, nogo);
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    assert!(esdf.update_if_needed(&view, [0.0, 0.0, 0.45], 1, 1));
    assert!(!esdf.update_if_needed(&view, [0.10, 0.0, 0.45], 1, 1));
    assert_eq!(esdf.rebuild_count(), 1);
    assert!(esdf.update_if_needed(&view, [0.35, 0.0, 0.45], 1, 1));
    assert_eq!(esdf.rebuild_count(), 2);

    let d_center = esdf.distance_m([1.0, 0.0, 0.45]);
    assert!(d_center <= 0.05, "inside no-go box should be 0: {d_center}");
    let d_front = esdf.distance_m([0.0, 0.0, 0.45]);
    assert!(
        (d_front - 0.80).abs() <= 0.12,
        "distance to no-go box edge at x=0.8 should be ~0.80m: got {d_front}"
    );
}

// Symmetric [-1.0, +1.0] m Z window resolves distinct obstacles 0.9 m below (downstairs) and above.
#[test]
fn symmetric_z_window_covers_downstairs() {
    let (sx, sy, sz) = (120usize, 120usize, 64usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let mut meas = vec![0u8; bytes];
    let inf = vec![0u8; bytes];

    // Lower-stair obstacle ONLY around z in [0.70, 0.90] (gz = 14..18) at (x=1.0, y=0.0).
    let gx_low = ((1.0 - (-3.0)) / res) as usize;
    let gy_mid = ((0.0 - (-3.0)) / res) as usize;
    for gz in 14..18 {
        set_voxel(&mut meas, sx, sy, gx_low, gy_mid, gz);
    }

    let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, [0.0, 0.0, 1.65], 1, 0);

    // At z = 1.65 (upper landing): lower-stair obstacle (< 1.45) must not block.
    let d_upper = esdf.distance_m([1.025, 0.025, 1.65]);
    assert!(
        d_upper > 2.5,
        "lower-stair obstacle must not block upper landing z=1.65: got {d_upper}"
    );
    // At z = 0.75 (-0.90 m below robot): inside symmetric Z window -> detected accurately.
    let d_lower_hit = esdf.distance_m([1.025, 0.025, 0.75]);
    assert!(
        d_lower_hit <= 0.06,
        "lower-stair obstacle at z=0.75 (-0.90 m) must be detected: got {d_lower_hit}"
    );
    let d_lower_approach = esdf.distance_m([0.225, 0.025, 0.75]);
    assert!(
        (d_lower_approach - 0.80).abs() <= 0.14,
        "approach distance at z=0.75 should be ~0.80 m: got {d_lower_approach}"
    );
}

// Lazy Z-band ESDF matches full 20-layer rebuild bit-for-bit on flat floors and expands cleanly to stairs.
#[test]
fn z_band_matches_full_rebuild() {
    let (sx, sy, sz) = (120usize, 120usize, 44usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let mut meas = vec![0u8; bytes];
    let inf = vec![0u8; bytes];

    // Floor + lower wall + upper-deck-only pillar.
    for gy in 0..sy {
        for gx in 0..sx {
            set_voxel(&mut meas, sx, sy, gx, gy, 0);
        }
    }
    let gx_wall = ((0.9 - (-3.0)) / res) as usize;
    for gy in 30..90 {
        for gz in 4..24 {
            set_voxel(&mut meas, sx, sy, gx_wall, gy, gz);
        }
    }
    let gx_up = ((-0.6 - (-3.0)) / res) as usize;
    let gy_up = ((0.2 - (-3.0)) / res) as usize;
    for gz in 28..38 {
        set_voxel(&mut meas, sx, sy, gx_up, gy_up, gz);
    }

    let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let center = [0.0, 0.0, 0.85];
    let mut full = LocalEsdf3d::default();
    full.rebuild(&view, center, 1, 0);

    let mut band = LocalEsdf3d::default();
    assert!(band.update_if_needed_for_z_range(&view, center, 0.45, 0.45, 1, 0));
    // Repeated call within already-solved band is a zero-cost cache hit.
    assert!(!band.update_if_needed_for_z_range(&view, center, 0.45, 0.45, 1, 0));

    for ix in -10..=10 {
        for iy in -10..=10 {
            let p = [ix as f64 * 0.17, iy as f64 * 0.17, 0.45];
            let d_full = full.distance_m(p);
            let d_band = band.distance_m(p);
            assert!(
                (d_full - d_band).abs() <= 1e-6,
                "flat Z-band mismatch at {p:?}: full={d_full}, band={d_band}"
            );
        }
    }

    // Incremental expansion on the SAME map_generation when path climbs to z = 1.45.
    assert!(band.update_if_needed_for_z_range(&view, center, 0.45, 1.45, 1, 0));
    for ix in -8..=8 {
        for iy in -8..=8 {
            for &z in &[0.45_f64, 0.95, 1.45] {
                let p = [ix as f64 * 0.19, iy as f64 * 0.19, z];
                let d_full = full.distance_m(p);
                let d_band = band.distance_m(p);
                assert!(
                    (d_full - d_band).abs() <= 1e-6,
                    "expanded Z-band mismatch at {p:?}: full={d_full}, band={d_band}"
                );
            }
        }
    }
}

// Steep descent dynamically shifts the 20-layer Z window downward to cover pos[2] - 1.35 m
// without allocating extra vertical slices.
#[test]
fn steep_descent_shifts_z_window() {
    let (sx, sy, sz) = (120usize, 120usize, 64usize);
    let res = 0.05;
    let bytes = (sx * sy * sz + 7) / 8;
    let mut meas = vec![0u8; bytes];
    let inf = vec![0u8; bytes];

    // Post at (x=1.20, y=0.0, z=0.60..0.80), which is 1.35 m below robot pos[2]=2.00 m.
    let gx_obs = ((1.20 - (-3.0)) / res) as usize;
    let gy_mid = ((0.0 - (-3.0)) / res) as usize;
    for gz in 12..16 {
        set_voxel(&mut meas, sx, sy, gx_obs, gy_mid, gz);
    }
    let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    assert!(esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 2.00], 0.65, 2.00, 1, 0));
    // Repeated steep-descent query is cached cleanly without thrashing.
    assert!(!esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 2.00], 0.65, 2.00, 1, 0));

    let d_hit = esdf.distance_m([1.225, 0.025, 0.65]);
    assert!(
        d_hit <= 0.06,
        "obstacle at pos[2]-1.35 m must be resolved by shifted Z window: got {d_hit}"
    );
    let d_approach = esdf.distance_m([0.425, 0.025, 0.65]);
    assert!(
        (d_approach - 0.80).abs() <= 0.14,
        "approach distance at z=0.65 should be ~0.80 m: got {d_approach}"
    );
}

// Querying inside a solid ledge slice near an open neighbor slice must not average out to ghost clearance.
#[test]
fn ledge_z_cap_blocks_ghost_clearance() {
    let (sx, sy, sz) = (120usize, 120usize, 40usize);
    let res = 0.05;
    let bytes = (sx * sy * sz).div_ceil(8);
    let mut meas = vec![0u8; bytes];
    let inf = vec![0u8; bytes];

    // Low rock ledge at x=0.50, y=0.0, z in [0.35, 0.40) (gz=7); with clearance_below=0.20,
    // ESDF slice z=0.55 is occupied (0.0 m) while neighbor slice z=0.65 is open (~max_dist).
    let gx = ((0.50 - (-3.0)) / res) as usize;
    let gy = ((0.0 - (-3.0)) / res) as usize;
    set_voxel(&mut meas, sx, sy, gx, gy, 7);

    let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
    let view = grid.view(ScanBitmaps {
        inflated: &inf,
        measured: &meas,
    });
    let mut esdf = LocalEsdf3d::default();
    esdf.rebuild(&view, [0.0, 0.0, 0.55], 1, 0);

    // At z=0.58 (tz=0.30 between occupied z=0.55 and free z=0.65), distance must stay <= 0.05 m
    // rather than linearly interpolating 0.30 * max_dist (~2.4 m) over the solid ledge.
    let d_edge = esdf.distance_m([0.525, 0.025, 0.58]);
    assert!(
        d_edge <= 0.05,
        "solid ledge slice must not average with open slice above: got {d_edge}"
    );
}
