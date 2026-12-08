use super::*;
use lingtu_nav_geom::body::LtNavVec3;
use std::time::Instant;

fn ground_mode_config() -> LocalMapConfig {
    LocalMapConfig {
        resolution_m: 0.05,
        size_x: 200,
        size_y: 200,
        size_z: 100,
        max_ray_range_m: 5.0,
        min_range_m: 0.20,
        inflation_radius_m: 0.40,
        inflate_z_min_m: -0.80,
        inflate_z_max_m: -0.20,
        roll_slide_m: 0.20,
    }
}

fn push_pt(cloud: &mut Vec<f32>, x: f64, y: f64, z: f64) {
    cloud.push(x as f32);
    cloud.push(y as f32);
    cloud.push(z as f32);
    cloud.push(0.0);
}

fn verify_exact_inflation_invariant(map: &LocalObstacleMap) {
    let total = map.sx * map.sy * map.sz;
    let mut expected_3d = vec![0u32; total];
    let mut occ_cells = 0usize;
    for lz in 0..map.sz {
        for ly in 0..map.sy {
            for lx in 0..map.sx {
                if !test_bit(&map.occupied_bits, map.phys_index(lx, ly, lz)) {
                    continue;
                }
                occ_cells += 1;
                let z0 = (lz as i32 + map.dz_min).max(0);
                let z1 = (lz as i32 + map.dz_max).min(map.sz as i32 - 1);
                for span in &map.spans {
                    let ny = ly as i32 + span.dy;
                    if ny < 0 || ny >= map.sy as i32 {
                        continue;
                    }
                    let x0 = (lx as i32 + span.x_min).max(0);
                    let x1 = (lx as i32 + span.x_max).min(map.sx as i32 - 1);
                    for nz in z0..=z1 {
                        for nx in x0..=x1 {
                            let lin = map.logical_index(nx as usize, ny as usize, nz as usize);
                            expected_3d[lin] += 1;
                        }
                    }
                }
            }
        }
    }
    assert_eq!(occ_cells, map.occupied_count);
    let mut exp_inf = 0usize;
    for lz in 0..map.sz {
        for ly in 0..map.sy {
            for lx in 0..map.sx {
                let lin = map.logical_index(lx, ly, lz);
                let bit = test_bit(&map.inflated_bits, lin);
                assert_eq!(
                    bit,
                    expected_3d[lin] > 0,
                    "3D inflation mismatch at ({lx},{ly},{lz}) lin={lin}"
                );
                if bit {
                    exp_inf += 1;
                }
            }
        }
    }
    assert_eq!(exp_inf, map.inflated_count);
}

#[test]
fn flat_floor_retained_in_measured_but_never_collides_at_ground_z() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let mut cloud = Vec::new();
    for ix in -20..=20 {
        for iy in -20..=20 {
            let x = ix as f64 * 0.15;
            let y = iy as f64 * 0.15;
            push_pt(&mut cloud, x, y, 0.01);
        }
    }
    let meta = map.update([0.0, 0.0, 0.50], &cloud);
    assert!(meta.occupied_cells > 500, "raw floor evidence must be preserved");
    // Ground-level queries across the floor must be 100% collision-free!
    for ix in -10..=10 {
        for iy in -10..=10 {
            let x = ix as f64 * 0.2;
            let y = iy as f64 * 0.2;
            assert!(
                !map.is_inflated_at(x, y, 0.02),
                "floor must not collide at ground_z ({x}, {y})"
            );
        }
    }
    assert!(map.is_measured_at(1.5, 0.0, 0.01));
}

#[test]
fn stairs_pass_while_crate_overhang_block_and_ceiling_clears() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let mut cloud = Vec::new();
    // Flat floor + 16 cm stair step at x = 1.5 m (below 0.20 m step_clearance)
    push_pt(&mut cloud, 1.5, 0.0, 0.16);
    // 25 cm crate at x = 2.5 m (above 0.20 m step_clearance)
    push_pt(&mut cloud, 2.5, 0.0, 0.25);
    // 75 cm low overhang beam at y = 2.0 m (below 0.80 m body_height)
    push_pt(&mut cloud, 0.0, 2.0, 0.75);
    // 2.20 m high ceiling at y = -2.0 m (well above 0.80 m body_height)
    push_pt(&mut cloud, 0.0, -2.0, 2.20);

    map.update([0.0, 0.0, 0.50], &cloud);

    assert!(
        !map.is_inflated_at(1.5, 0.0, 0.01),
        "16 cm stair tread must not block ground_z = 0"
    );
    assert!(
        map.is_inflated_at(2.5, 0.0, 0.01),
        "25 cm crate must block ground_z = 0"
    );
    assert!(
        map.is_inflated_at(0.0, 2.0, 0.01),
        "75 cm low overhang must block ground_z = 0"
    );
    assert!(
        !map.is_inflated_at(0.0, -2.0, 0.01),
        "2.2 m ceiling must not block ground_z = 0"
    );
}

#[test]
fn pedestrian_blocked_then_ray_cleared_by_background_floor_rays() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    // Frame 1: pedestrian standing inside voxels around (2.025, 0.025, 0.275..0.975)
    let mut frame1 = Vec::new();
    for iz in 0..8 {
        push_pt(&mut frame1, 2.025, 0.025, 0.275 + iz as f64 * 0.10);
    }
    map.update([0.025, 0.025, 0.525], &frame1);
    assert!(map.is_inflated_at(2.025, 0.025, 0.025));

    // Frames 2..4: pedestrian walked away; rays from sensor through voxel centers to wall at x=4.525
    let mut clear_frame = Vec::new();
    for iz in 0..8 {
        let z = 0.275 + iz as f64 * 0.10;
        let z_far = 0.525 + (z - 0.525) * ((4.525 - 0.025) / (2.025 - 0.025));
        push_pt(&mut clear_frame, 4.525, 0.025, z_far);
    }
    for _ in 0..3 {
        map.update([0.025, 0.025, 0.525], &clear_frame);
    }
    assert!(
        !map.is_inflated_at(2.025, 0.025, 0.025),
        "moving pedestrian must clear after background rays pass through"
    );
}

#[test]
fn free_cell_blocks_on_first_hit_survives_unrelated_scan_and_clears_on_first_ray() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    // Saturate (2.025, 0.025, 0.525) to L_MIN via repeated background hits at x = 4.525.
    let mut bg = Vec::new();
    push_pt(&mut bg, 4.525, 0.025, 0.525);
    for _ in 0..5 {
        map.update(origin, &bg);
    }
    assert!(!map.is_measured_at(2.025, 0.025, 0.525));

    // First hit on a dynamic obstacle entering that previously-free cell must block immediately.
    let mut ped = Vec::new();
    push_pt(&mut ped, 2.025, 0.025, 0.525);
    map.update(origin, &ped);
    assert!(
        map.is_measured_at(2.025, 0.025, 0.525),
        "first hit in free space must block immediately"
    );
    assert!(map.is_inflated_at(2.025, 0.025, 0.025));

    // An unrelated scan looking in another direction must NOT expire the unresolved hit.
    let mut sideways = Vec::new();
    push_pt(&mut sideways, 0.025, 3.025, 0.525);
    map.update(origin, &sideways);
    assert!(
        map.is_measured_at(2.025, 0.025, 0.525),
        "unrelated scan must retain unresolved hit"
    );

    // One clearing ray passing through resolves the single hit immediately.
    map.update(origin, &bg);
    assert!(
        !map.is_measured_at(2.025, 0.025, 0.525),
        "single ray through previously-free single-hit cell must clear it"
    );
    assert!(!map.is_inflated_at(2.025, 0.025, 0.025));
}

#[test]
fn body_center_mode_allows_standing_height_and_blocks_body_overlap() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 120,
        size_y: 120,
        size_z: 80,
        max_ray_range_m: 4.0,
        min_range_m: 0.20,
        inflation_radius_m: 0.35,
        // Transitional body-center mode (Phase 1B): robot body center at z=0.45 m.
        // Floor at z=0.01 inflates up to 0.01 + 0.25 = 0.26 m (safely below 0.45 m).
        // Obstacle at z=0.45 inflates across [0.10, 0.70] (blocks z=0.45 m).
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.20,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::new();
    for ix in -10..=10 {
        push_pt(&mut cloud, ix as f64 * 0.2, 0.0, 0.01);
    }
    push_pt(&mut cloud, 2.0, 0.0, 0.45);
    map.update([0.0, 0.0, 0.45], &cloud);

    assert!(!map.is_inflated_at(1.0, 0.0, 0.45));
    assert!(map.is_inflated_at(2.0, 0.0, 0.45));
}

#[test]
fn roll_preserves_exact_inflation_invariant_and_packed_bitmap() {
    let cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 32,
        size_y: 32,
        size_z: 24,
        max_ray_range_m: 3.0,
        min_range_m: 0.10,
        inflation_radius_m: 0.30,
        inflate_z_min_m: -0.60,
        inflate_z_max_m: -0.20,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::new();
    for &(x, y, z) in &[
        (1.15, 0.25, 0.35),
        (-1.25, -0.85, 0.55),
        (0.05, 1.35, 0.45),
        (0.85, -1.15, 0.75),
        (-0.95, 0.95, 0.25),
    ] {
        push_pt(&mut cloud, x, y, z);
    }
    map.update([0.0, 0.0, 0.50], &cloud);
    verify_exact_inflation_invariant(&map);

    // Roll across +X, -Y, +Z, -X, +Y, -Z
    for origin in [
        [0.35, 0.0, 0.50],
        [0.35, -0.45, 0.50],
        [0.35, -0.45, 0.85],
        [-0.25, 0.25, 0.25],
        [0.15, 0.55, 0.65],
    ] {
        map.update(origin, &[]);
        verify_exact_inflation_invariant(&map);
    }

    // Verify pack_inflated matches logical cell queries bit-for-bit
    let mut packed = vec![0u8; map.meta().bitmap_bytes];
    map.pack_inflated(&mut packed);
    let meta = map.meta();
    for lz in 0..map.sz {
        for ly in 0..map.sy {
            for lx in 0..map.sx {
                let lin = map.logical_index(lx, ly, lz);
                let packed_bit = (packed[lin >> 3] & (1u8 << (lin & 7))) != 0;
                let logical_bit = test_bit(&map.inflated_bits, lin);
                assert_eq!(packed_bit, logical_bit, "pack mismatch at ({lx},{ly},{lz})");
                let wx = meta.min_xyz[0] + (lx as f64 + 0.5) * meta.resolution_m;
                let wy = meta.min_xyz[1] + (ly as f64 + 0.5) * meta.resolution_m;
                let wz = meta.min_xyz[2] + (lz as f64 + 0.5) * meta.resolution_m;
                assert_eq!(packed_bit, map.is_inflated_at(wx, wy, wz));
            }
        }
    }
}

#[test]
fn four_thousand_point_scan_performance_smoke() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let mut cloud = Vec::with_capacity(4000 * 4);
    for i in 0..4000 {
        let angle = (i as f64) * 0.0174533;
        let ring = (i % 16) as f64;
        let r = 1.0 + (ring / 15.0) * 4.0;
        let z = if i % 5 == 0 { 0.35 + (i % 7) as f64 * 0.1 } else { 0.01 };
        push_pt(&mut cloud, r * angle.cos(), r * angle.sin(), z);
    }
    let mut inf = vec![0u8; map.meta().bitmap_bytes];
    let mut meas = vec![0u8; map.meta().bitmap_bytes];
    let mut free = vec![0u8; map.meta().bitmap_bytes];
    // Warmup
    map.update([0.0, 0.0, 0.50], &cloud);
    let iters = 10;
    let mut update_ms = 0.0;
    let mut pack_inf_ms = 0.0;
    let mut pack_meas_ms = 0.0;
    let mut pack_free_ms = 0.0;
    for step in 0..iters {
        let x = step as f64 * 0.08;
        let t0 = Instant::now();
        map.update([x, 0.0, 0.50], &cloud);
        let t1 = Instant::now();
        map.pack_inflated(&mut inf);
        let t2 = Instant::now();
        map.pack_measured(&mut meas);
        let t3 = Instant::now();
        map.pack_known_free(&mut free);
        let t4 = Instant::now();
        update_ms += (t1 - t0).as_secs_f64() * 1000.0;
        pack_inf_ms += (t2 - t1).as_secs_f64() * 1000.0;
        pack_meas_ms += (t3 - t2).as_secs_f64() * 1000.0;
        pack_free_ms += (t4 - t3).as_secs_f64() * 1000.0;
    }
    eprintln!(
        "nav_core 4000-pt avg: update={:.2}ms pack_inf={:.2}ms pack_meas={:.2}ms pack_free={:.2}ms total={:.2}ms (occ={}, inf={})",
        update_ms / iters as f64,
        pack_inf_ms / iters as f64,
        pack_meas_ms / iters as f64,
        pack_free_ms / iters as f64,
        (update_ms + pack_inf_ms + pack_meas_ms + pack_free_ms) / iters as f64,
        map.occupied_count,
        map.inflated_count
    );
}

#[test]
fn clear_occupied_box_clears_open_sky_dynamic_ghosts_preserving_floor_and_invariants() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut cloud = Vec::new();
    // Flat floor plus open-sky pedestrian torso hits (no background wall beyond x=2.0).
    for ix in -10..=15 {
        push_pt(&mut cloud, ix as f64 * 0.2, 0.025, 0.01);
    }
    for iz in 0..10 {
        push_pt(&mut cloud, 2.025, 0.025, 0.675 + iz as f64 * 0.10);
    }
    map.update(origin, &cloud);
    assert!(map.is_measured_at(2.025, 0.025, 1.075));
    assert!(map.is_measured_at(2.025, 0.025, 0.01));
    assert!(map.is_inflated_at(2.025, 0.025, 0.025));

    let cleared = map.clear_occupied_box([1.70, -0.30, 0.20], [2.30, 0.30, 1.80]);
    assert!(cleared > 0);
    verify_exact_inflation_invariant(&map);
    assert!(
        !map.is_measured_at(2.025, 0.025, 1.075),
        "upper-torso voxels inside clear box must be cleared without sky rays"
    );
    assert!(
        !map.is_inflated_at(2.025, 0.025, 0.025),
        "cleared torso ghost must remove ground-level inflation"
    );
    assert!(
        map.is_measured_at(2.025, 0.025, 0.01),
        "floor hits below clear box z_min must stay intact"
    );

    // Live obstacle at shifted position immediately blocks after clearing its wake.
    let mut next_cloud = Vec::new();
    push_pt(&mut next_cloud, 2.025, 0.025, 0.01);
    push_pt(&mut next_cloud, 2.425, 0.025, 0.775);
    map.clear_occupied_box([1.70, -0.30, 0.20], [2.70, 0.30, 1.80]);
    map.update(origin, &next_cloud);
    verify_exact_inflation_invariant(&map);
    assert!(!map.is_measured_at(2.025, 0.025, 1.075));
    assert!(map.is_measured_at(2.425, 0.025, 0.775));
    assert!(map.is_inflated_at(2.425, 0.025, 0.025));
}

#[test]
fn world_to_logical_and_clear_box_match_grid_axis_division_at_boundary() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 60,
        size_y: 60,
        size_z: 40,
        max_ray_range_m: 3.0,
        min_range_m: 0.10,
        inflation_radius_m: 0.0,
        inflate_z_min_m: 0.0,
        inflate_z_max_m: 0.0,
        roll_slide_m: 0.20,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    // At res=0.05, x/res differs from x*(1/res) at 0.15, 0.30, 0.35, 0.60, 0.70.
    // Sensor origin at (0.15, 1.025, 0.35) must derive origin_cell using x/res.
    let origin = [0.15, 1.025, 0.35];
    let mut cloud = Vec::new();
    let boundary_cases = [
        (0.125_f64, 0.15_f64, 0.175_f64),
        (0.275_f64, 0.30_f64, 0.325_f64),
        (0.575_f64, 0.60_f64, 0.625_f64),
        (0.675_f64, 0.70_f64, 0.725_f64),
    ];
    for &(hit_x, _, _) in &boundary_cases {
        push_pt(&mut cloud, hit_x, 0.025, 0.525);
    }
    let meta = map.update(origin, &cloud);
    assert_eq!(
        map.origin_cell[0],
        (origin[0] / cfg.resolution_m).floor() as i32 - (cfg.size_x as i32) / 2
    );
    assert_eq!(
        map.origin_cell[2],
        (origin[2] / cfg.resolution_m).floor() as i32 - (cfg.size_z as i32) / 2
    );

    let mut packed = vec![0u8; meta.bitmap_bytes];
    map.pack_measured(&mut packed);
    for &(hit_x, boundary_x, next_x) in &boundary_cases {
        assert!(map.is_measured_at(hit_x, 0.025, 0.525));
        assert!(
            map.is_measured_at(boundary_x, 0.025, 0.525),
            "boundary x={boundary_x} must map to the same floor(x/res) cell as GridAxis"
        );
        assert!(!map.is_measured_at(next_x, 0.025, 0.525));

        // Cross-check packed bit position using SCAN's GridAxis arithmetic.
        let gx = (boundary_x / cfg.resolution_m).floor() as i32 - map.origin_cell[0];
        let gy = (0.025_f64 / cfg.resolution_m).floor() as i32 - map.origin_cell[1];
        let gz = (0.525_f64 / cfg.resolution_m).floor() as i32 - map.origin_cell[2];
        let lin = map.logical_index(gx as usize, gy as usize, gz as usize);
        assert_ne!(packed[lin >> 3] & (1u8 << (lin & 7)), 0);
    }

    // clear_occupied_box at [0.15, ...] must clear the floor(0.15 / 0.05) = 2 cell.
    let cleared = map.clear_occupied_box([0.15, 0.0, 0.50], [0.15, 0.04, 0.54]);
    assert_eq!(cleared, 1);
    assert!(!map.is_measured_at(0.125, 0.025, 0.525));
    assert!(map.is_measured_at(0.275, 0.025, 0.525));
}

#[test]
fn diagonal_ray_clearing_preserves_corner_adjacent_obstacles() {
    // Case 1: exact symmetric 45-degree diagonal at res = 0.05 (t_max_x == t_max_y).
    {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 40,
            size_y: 40,
            size_z: 20,
            max_ray_range_m: 3.0,
            min_range_m: 0.05,
            inflation_radius_m: 0.0,
            inflate_z_min_m: 0.0,
            inflate_z_max_m: 0.0,
            roll_slide_m: 1.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let seed_origin = [0.025, 0.025, 0.725];
        let mut seed = Vec::new();
        for step in 1..=3 {
            let d = 0.025 + step as f64 * 0.05;
            push_pt(&mut seed, d, d, 0.525);
            push_pt(&mut seed, d, d - 0.05, 0.525);
            push_pt(&mut seed, d - 0.05, d, 0.525);
        }
        map.update(seed_origin, &seed);

        let mut clear_ray = Vec::new();
        push_pt(&mut clear_ray, 0.225, 0.225, 0.525);
        for _ in 0..3 {
            map.update([0.025, 0.025, 0.525], &clear_ray);
        }
        for step in 1..=3 {
            let d = 0.025 + step as f64 * 0.05;
            assert!(
                !map.is_measured_at(d, d, 0.525),
                "diagonal cell ({d}, {d}) must clear"
            );
            assert!(
                map.is_measured_at(d, d - 0.05, 0.525),
                "corner-adjacent obstacle ({d}, {}) must survive diagonal ray",
                d - 0.05
            );
            assert!(
                map.is_measured_at(d - 0.05, d, 0.525),
                "corner-adjacent obstacle ({}, {d}) must survive diagonal ray",
                d - 0.05
            );
        }
    }

    // Case 2: offset 45-degree diagonal at res = 0.15 where f32 endpoints are exact
    // yet (gx0, gy0) produces a 1-ULP difference between t_max_x and t_max_y.
    {
        let cfg = LocalMapConfig {
            resolution_m: 0.15,
            size_x: 32,
            size_y: 32,
            size_z: 16,
            max_ray_range_m: 4.0,
            min_range_m: 0.05,
            inflation_radius_m: 0.0,
            inflate_z_min_m: 0.0,
            inflate_z_max_m: 0.0,
            roll_slide_m: 2.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let ox = 0.03125_f64;
        let oy = 0.78125_f64; // ox + 5 * 0.15
        let ex = 0.78125_f64; // ox + 5 * 0.15
        let ey = 1.53125_f64; // oy + 5 * 0.15
        let z = 0.525_f64;

        let mut seed = Vec::new();
        for step in 1..=4 {
            let cx = (step as f64 + 0.5) * 0.15;
            let cy = ((step + 5) as f64 + 0.5) * 0.15;
            push_pt(&mut seed, cx, cy, z);
            push_pt(&mut seed, cx, cy - 0.15, z);
            push_pt(&mut seed, cx - 0.15, cy, z);
        }
        map.update([ox, oy, z + 0.45], &seed);

        let mut clear_ray = Vec::new();
        push_pt(&mut clear_ray, ex, ey, z);
        for _ in 0..3 {
            map.update([ox, oy, z], &clear_ray);
        }
        for step in 1..=4 {
            let cx = (step as f64 + 0.5) * 0.15;
            let cy = ((step + 5) as f64 + 0.5) * 0.15;
            assert!(!map.is_measured_at(cx, cy, z), "diagonal step {step} must clear");
            assert!(
                map.is_measured_at(cx, cy - 0.15, z),
                "corner obstacle (x={cx}, y={}) must not clear under 1-ULP tie",
                cy - 0.15
            );
            assert!(
                map.is_measured_at(cx - 0.15, cy, z),
                "corner obstacle (x={}, y={cy}) must not clear under 1-ULP tie",
                cx - 0.15
            );
        }
    }
}

// Stress separable Z-then-XY inflation across vertical walls, multi-axis rolls,
// clear_occupied_box, negative/mixed/positive Z kernels, and tall Z spans > 255.
#[test]
fn separable_inflation_stress_walls_rolls_and_clear_box() {
    for &(dz_min_m, dz_max_m) in &[(-0.60, -0.20), (-0.40, 0.30), (0.10, 0.50)] {
        let cfg = LocalMapConfig {
            resolution_m: 0.10,
            size_x: 24,
            size_y: 24,
            size_z: 20,
            max_ray_range_m: 3.0,
            min_range_m: 0.10,
            inflation_radius_m: 0.30,
            inflate_z_min_m: dz_min_m,
            inflate_z_max_m: dz_max_m,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        // Dense vertical walls so z_inflated_counts exceeds 1 in every column.
        for iz in 0..14 {
            let z = -0.35 + iz as f64 * 0.10;
            for iy in -5..=5 {
                push_pt(&mut cloud, 0.85, iy as f64 * 0.10 + 0.05, z);
            }
            push_pt(&mut cloud, -0.75, 0.55, z);
            push_pt(&mut cloud, 0.25, -0.85, z);
        }
        map.update([0.05, 0.05, 0.35], &cloud);
        verify_exact_inflation_invariant(&map);

        // Multi-axis rolls wrapping all three ring indices across boundaries.
        for origin in [
            [0.45, 0.05, 0.35],
            [0.45, -0.55, 0.35],
            [0.45, -0.55, 0.85],
            [-0.35, 0.45, -0.15],
            [0.95, 0.85, 0.55],
            [-0.15, -0.25, 0.25],
        ] {
            map.update(origin, &[]);
            verify_exact_inflation_invariant(&map);
        }

        // Clear a partial slice through the vertical wall and re-verify.
        map.clear_occupied_box([0.50, -0.60, -0.10], [1.10, 0.60, 0.50]);
        verify_exact_inflation_invariant(&map);

        // Re-insert hits, roll again, and clear again.
        map.update([0.05, 0.05, 0.35], &cloud);
        verify_exact_inflation_invariant(&map);
        map.update([0.55, -0.45, 0.75], &[]);
        verify_exact_inflation_invariant(&map);
        map.clear();
        verify_exact_inflation_invariant(&map);
    }

    // Verify u16 z_inflated_counts never overflows when Z kernel height > 255.
    let tall_cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 8,
        size_y: 8,
        size_z: 270,
        max_ray_range_m: 50.0,
        min_range_m: 0.05,
        inflation_radius_m: 0.10,
        inflate_z_min_m: -14.0,
        inflate_z_max_m: 14.0,
        roll_slide_m: 0.0,
    };
    let mut tall = LocalObstacleMap::new(tall_cfg).unwrap();
    let mut col = Vec::new();
    for iz in 0..265 {
        push_pt(&mut col, 0.25, 0.05, (iz as f64 + 0.5) * 0.10 - 13.4);
    }
    tall.update([0.05, 0.05, 0.05], &col);
    verify_exact_inflation_invariant(&tall);
    assert!(tall.is_inflated_at(0.25, 0.05, 0.05));
    tall.clear_occupied_box([0.20, 0.0, -14.0], [0.30, 0.10, 14.0]);
    verify_exact_inflation_invariant(&tall);
    assert_eq!(tall.inflated_count, 0);
}

// Verify pack_bitset overwrites every byte (and zeroes tail bits) across all ring alignments.
#[test]
fn pack_bitset_overwrites_dirty_buffer_across_alignments() {
    let verify_pack_all = |map: &LocalObstacleMap| {
        let meta = map.meta();
        let total_cells = map.sx * map.sy * map.sz;
        let mut inf = vec![0xFFu8; meta.bitmap_bytes];
        let mut meas = vec![0xA5u8; meta.bitmap_bytes];
        let mut free = vec![0x5Au8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        map.pack_known_free(&mut free);

        for lz in 0..map.sz {
            for ly in 0..map.sy {
                for lx in 0..map.sx {
                    let lin = map.logical_index(lx, ly, lz);
                    let p = map.phys_index(lx, ly, lz);
                    let bit = 1u8 << (lin & 7);
                    assert_eq!(
                        (inf[lin >> 3] & bit) != 0,
                        test_bit(&map.inflated_bits, lin),
                        "inf mismatch at ({lx},{ly},{lz}) ring={:?}",
                        map.ring
                    );
                    assert_eq!(
                        (meas[lin >> 3] & bit) != 0,
                        test_bit(&map.occupied_bits, p),
                        "meas mismatch at ({lx},{ly},{lz}) ring={:?}",
                        map.ring
                    );
                    assert_eq!(
                        (free[lin >> 3] & bit) != 0,
                        test_bit(&map.known_free_bits, p),
                        "free mismatch at ({lx},{ly},{lz}) ring={:?}",
                        map.ring
                    );
                }
            }
        }
        let rem = total_cells & 7;
        if rem != 0 {
            let tail_mask = !((1u8 << rem) - 1);
            let last = meta.bitmap_bytes - 1;
            assert_eq!(inf[last] & tail_mask, 0, "inf tail bits must be zeroed");
            assert_eq!(meas[last] & tail_mask, 0, "meas tail bits must be zeroed");
            assert_eq!(free[last] & tail_mask, 0, "free tail bits must be zeroed");
        }
    };

    // Case 1: sx % 8 == 0 exercising rx == 0 (ry == 0 & ry > 0), rx % 8 == 0, and rx % 8 != 0.
    let cfg_aligned = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 80,
        size_y: 24,
        size_z: 10,
        max_ray_range_m: 4.0,
        min_range_m: 0.10,
        inflation_radius_m: 0.20,
        inflate_z_min_m: -0.20,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg_aligned).unwrap();
    let mut cloud = Vec::new();
    for i in 0..20 {
        push_pt(
            &mut cloud,
            -3.5 + i as f64 * 0.35,
            -0.8 + (i % 5) as f64 * 0.35,
            0.05 + (i % 4) as f64 * 0.15,
        );
    }
    map.update([0.05, 0.05, 0.25], &cloud);
    verify_pack_all(&map); // rx=0, ry=0, rz=0
    for origin in [
        [0.05, 0.35, 0.45],  // rx=0, ry=3, rz=2
        [0.85, 0.35, 0.45],  // rx=8 (byte-aligned), ry=3, rz=2
        [1.25, 0.35, 0.45],  // rx=12 (unaligned)
        [1.35, 0.65, 0.55],  // rx=13 (unaligned odd)
        [1.25, 0.65, 0.55],  // rx=12
        [-0.05, 0.65, 0.55], // rx=79 (first_x=1)
    ] {
        map.update(origin, &[]);
        verify_pack_all(&map);
    }

    // Case 2: sx % 8 != 0 and total_cells % 8 != 0 (13 * 7 * 5 = 455 -> 1 unused tail bit).
    let cfg_odd = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 13,
        size_y: 7,
        size_z: 5,
        max_ray_range_m: 2.0,
        min_range_m: 0.05,
        inflation_radius_m: 0.10,
        inflate_z_min_m: -0.10,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.0,
    };
    let mut odd = LocalObstacleMap::new(cfg_odd).unwrap();
    let mut odd_cloud = Vec::new();
    push_pt(&mut odd_cloud, 0.35, 0.15, 0.15);
    push_pt(&mut odd_cloud, -0.25, -0.15, 0.05);
    odd.update([0.05, 0.05, 0.05], &odd_cloud);
    verify_pack_all(&odd);
    odd.update([0.25, -0.15, 0.15], &[]);
    verify_pack_all(&odd);
}

// Sub-ground rays over a pit trigger negative obstacles while unknown space
// and flat ground never produce false positives.
#[test]
fn negative_obstacle_blacklist() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 80,
        size_y: 80,
        size_z: 60,
        max_ray_range_m: 4.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::new();
    // Flat floor on the left (x in [-1.5, 0.5]) and deep pit at x in [0.8, 1.4], y in [-0.4, 0.4].
    for ix in -20..=10 {
        for iy in -10..=10 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    // Rays punching down to pit bottom z = -0.90 m (no floor at z = 0).
    for ix in 16..=28 {
        for iy in -8..=8 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.90);
        }
    }
    let meta = map.update([0.0, 0.0, 0.55], &cloud);
    let mut inflated = vec![0u8; meta.bitmap_bytes];
    let mut measured = vec![0u8; meta.bitmap_bytes];
    let mut known_free = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inflated);
    map.pack_measured(&mut measured);
    map.pack_known_free(&mut known_free);

    let confirmed = map.overlay_negative_obstacles(
        0.0,
        [0.0, 0.0],
        &mut inflated,
        &mut measured,
        &known_free,
    );
    assert!(confirmed > 10, "expected pit columns flagged, got {confirmed}");

    let bit_at = |buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
        let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
        let lin = (lz * map.sy + ly) * map.sx + lx;
        (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
    };
    // Pit center at body height is blocked in both measured and inflated bitmaps.
    assert!(bit_at(&measured, 1.05, 0.0, 0.35));
    assert!(bit_at(&inflated, 1.05, 0.0, 0.35));
    // Flat observed floor has zero false negative-obstacle barrier.
    assert!(!bit_at(&measured, -0.50, 0.0, 0.35));
    // Completely unobserved area behind robot (unknown space) stays unblocked.
    assert!(!bit_at(&measured, -1.60, 1.60, 0.35));
    assert!(!bit_at(&inflated, -1.60, 1.60, 0.35));

    // Elevated deck with 0.10 m sparse floor hits over under-slab void rays must stay clear.
    let mut deck_cloud = Vec::new();
    for ix in -6..=30 {
        for iy in -10..=10 {
            if ix % 2 == 0 && iy % 2 == 0 {
                push_pt(&mut deck_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
    }
    for ix in 12..=28 {
        for iy in -6..=6 {
            push_pt(&mut deck_cloud, ix as f64 * 0.05, iy as f64 * 0.05, -1.10);
        }
    }
    let mut deck_map = LocalObstacleMap::new(cfg).unwrap();
    let dmeta = deck_map.update([0.0, 0.0, 0.55], &deck_cloud);
    let mut d_inf = vec![0u8; dmeta.bitmap_bytes];
    let mut d_meas = vec![0u8; dmeta.bitmap_bytes];
    let mut d_free = vec![0u8; dmeta.bitmap_bytes];
    deck_map.pack_inflated(&mut d_inf);
    deck_map.pack_measured(&mut d_meas);
    deck_map.pack_known_free(&mut d_free);
    let deck_fp = deck_map.overlay_negative_obstacles(
        0.0,
        [0.0, 0.0],
        &mut d_inf,
        &mut d_meas,
        &d_free,
    );
    assert_eq!(deck_fp, 0, "sparse floor on elevated deck must not false-block");

    // Zero-copy build_terrain matches hit_bounds count and fits the flat floor.
    let terrain = map.build_terrain().expect("terrain from local map");
    let surf = terrain
        .fit_surface(LtNavVec3 { x: 0.0, y: 0.0, z: 0.0 }, 0.15, 0.40, false)
        .expect("flat floor surface");
    assert!(surf.offset_m.abs() < 0.05);
}

// Smoke benchmark for 200x200x100 negative-obstacle overlay and zero-copy terrain build.
#[test]
fn neg_overlay_and_terrain_perf() {
    let cfg = LocalMapConfig::default();
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::with_capacity(4000 * 4);
    // Simulate cliffside walkway: floor on right (x >= 0), deep void on left (x < 0).
    for ix in 0..80 {
        for iy in -40..=40 {
            if (ix + iy) % 2 == 0 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
    }
    for ix in -60..-4 {
        for iy in -30..=30 {
            if (ix + iy) % 3 == 0 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -2.0);
            }
        }
    }
    let meta = map.update([0.5, 0.0, 0.50], &cloud);
    let mut inflated = vec![0u8; meta.bitmap_bytes];
    let mut measured = vec![0u8; meta.bitmap_bytes];
    let mut known_free = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inflated);
    map.pack_measured(&mut measured);
    map.pack_known_free(&mut known_free);

    // Warm up scratch buffers once, then time 10 iterations.
    let confirmed = map.overlay_negative_obstacles(
        0.0,
        [0.5, 0.0],
        &mut inflated,
        &mut measured,
        &known_free,
    );
    assert!(confirmed > 500, "expected cliff cells, got {confirmed}");

    let t0 = std::time::Instant::now();
    for _ in 0..10 {
        map.pack_inflated(&mut inflated);
        map.pack_measured(&mut measured);
        let c = map.overlay_negative_obstacles(
            0.0,
            [0.5, 0.0],
            &mut inflated,
            &mut measured,
            &known_free,
        );
        assert_eq!(c, confirmed);
    }
    let neg_ms = t0.elapsed().as_secs_f64() * 100.0;

    let t1 = std::time::Instant::now();
    for _ in 0..10 {
        let terrain = map.build_terrain().expect("terrain");
        assert!(terrain.resolution() > 0.0);
    }
    let ter_ms = t1.elapsed().as_secs_f64() * 100.0;
    eprintln!(
        "[perf] 200x200x100 pack+neg_overlay={neg_ms:.3} ms (confirmed={confirmed}), build_terrain={ter_ms:.3} ms (hits={})",
        meta.hit_bounds_count
    );
}

// Stale speckle adjacent to live rays clears while unseen blind-spot obstacles stay intact.
#[test]
fn prune_ghosts_keeps_blind_wall() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut init = Vec::new();
    // Transient ghost at x=1.525, y=0.025, z=0.525 and blind-spot wall behind robot at x=-2.025.
    push_pt(&mut init, 1.525, 0.025, 0.525);
    push_pt(&mut init, -2.025, 0.025, 0.525);
    // Floor point below min_z_world must never be pruned.
    push_pt(&mut init, 1.525, 0.025, 0.025);
    map.update(origin, &init);
    assert!(map.is_measured_at(1.525, 0.025, 0.525));
    assert!(map.is_measured_at(-2.025, 0.025, 0.525));

    // 10 scans shoot rays right past the ghost (y=+/-0.05) without hitting it or the rear wall.
    let mut sweep = Vec::new();
    push_pt(&mut sweep, 2.825, 0.075, 0.525);
    push_pt(&mut sweep, 2.825, -0.025, 0.525);
    push_pt(&mut sweep, 2.825, 0.025, 0.575);
    for _ in 0..10 {
        map.update(origin, &sweep);
    }

    let pruned = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
    assert!(pruned >= 1, "expected ghost speckle pruned, got {pruned}");
    verify_exact_inflation_invariant(&map);
    assert!(!map.is_measured_at(1.525, 0.025, 0.525));
    assert!(map.is_measured_at(1.525, 0.025, 0.025), "floor must stay");
    assert!(
        map.is_measured_at(-2.025, 0.025, 0.525),
        "unseen blind-spot wall must stay"
    );
}

// Blind-spot wall/corner with prior front known-free neighbors never erodes or cascades,
// while a genuine ghost surrounded by post-hit free rays (even in L_MIN air) still prunes.
#[test]
fn blind_wall_never_erodes() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];

    // Pre-saturate air around the future ghost at (1.525, 0.025, 0.525) to L_MIN.
    let mut pre_sweep = Vec::new();
    push_pt(&mut pre_sweep, 2.825, 0.075, 0.525);
    push_pt(&mut pre_sweep, 2.825, -0.025, 0.525);
    push_pt(&mut pre_sweep, 2.825, 0.025, 0.575);
    for _ in 0..4 {
        map.update(origin, &pre_sweep);
    }

    // Scan hits a real corner wall at (-1.525, 0.025..0.125, 0.525) plus adjacent wall cells
    // so the corner cell gets >=2 orthogonal known-free neighbors from the same scan's rays,
    // and also hits a transient ghost at (1.525, 0.025, 0.525).
    let mut init = Vec::new();
    // Front-viewed L-corner behind/beside robot: rays to (-1.525, 0.025) and (-1.575, 0.075)
    // mark air in front (+X) and beside (-Y) of the corner known-free on this scan.
    push_pt(&mut init, -1.525, 0.025, 0.525);
    push_pt(&mut init, -1.575, 0.025, 0.525);
    push_pt(&mut init, -1.525, 0.075, 0.525);
    push_pt(&mut init, -1.575, 0.075, 0.525);
    push_pt(&mut init, -2.025, -0.025, 0.525); // ray passes (-1.525, -0.025) adjacent to corner
    // Ghost in front (plus an adjacent un-swept voxel that must not cascade-erode).
    push_pt(&mut init, 1.525, 0.025, 0.525);
    map.update(origin, &init);
    assert!(map.is_measured_at(-1.525, 0.025, 0.525));
    assert!(map.is_measured_at(1.525, 0.025, 0.525));

    // 20 subsequent scans only sweep in front (+X); the rear corner sits in a LiDAR blind spot.
    for i in 0..20 {
        map.update(origin, &pre_sweep);
        if i % 2 == 1 {
            let _ = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
        }
    }
    verify_exact_inflation_invariant(&map);
    // Genuine ghost in L_MIN air swept by newer rays must be pruned, and NOT marked known-free.
    assert!(!map.is_measured_at(1.525, 0.025, 0.525));
    let (glx, gly, glz) = map.world_to_logical(1.525, 0.025, 0.525).unwrap();
    let gp = map.phys_index(glx, gly, glz);
    assert!(
        !test_bit(&map.known_free_bits, gp),
        "pruned ghost must not become known_free and cascade"
    );
    // All 4 corner/wall voxels in the blind spot must remain completely intact.
    for &(wx, wy) in &[
        (-1.525, 0.025),
        (-1.575, 0.025),
        (-1.525, 0.075),
        (-1.575, 0.075),
    ] {
        assert!(
            map.is_measured_at(wx, wy, 0.525),
            "blind-spot corner/wall voxel ({wx}, {wy}) must never erode"
        );
    }
}

// Ray-cleared column emits clear entry; column with a live obstacle is skipped.
#[test]
fn extract_clear_columns_respects_live_obs() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut cloud = Vec::new();
    // Shoot rays across x in [0.4..2.4], y in [-0.2..0.2], z in [0.25..0.75] hitting a wall at x=3.0.
    for iy in -4..=4 {
        for iz in 4..=14 {
            push_pt(&mut cloud, 3.025, iy as f64 * 0.05 + 0.025, iz as f64 * 0.05 + 0.025);
        }
        for ix in 8..=36 {
            push_pt(&mut cloud, ix as f64 * 0.05 + 0.025, iy as f64 * 0.05 + 0.025, 0.025);
        }
    }
    // Live obstacle inside column gx=7, gy=0 (center (1.50, +0.10), y in [0.0, 0.20)).
    push_pt(&mut cloud, 1.50, 0.08, 0.45);
    map.update(origin, &cloud);

    let cols = map.extract_observed_clear_columns(0.20, origin, 4.0, 0.0, 0.65);
    assert!(
        cols.iter().any(|c| (c[0] - 1.1).abs() <= 0.15 && (c[1] - 0.1).abs() <= 0.05 && c[2].is_finite()),
        "expected open column around (1.1, 0.1) with observed floor"
    );
    assert!(
        !cols.iter().any(|c| (c[0] - 1.5).abs() <= 0.05 && (c[1] - 0.1).abs() <= 0.05),
        "column (1.5, 0.1) containing live obstacle must not be emitted as clear"
    );
}

// Fresh live obstacle columns are emitted while stale unrefreshed trails are skipped from
// global pre-blocking yet remain measured in LocalObstacleMap.
#[test]
fn extract_live_cols_skips_stale() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut init = Vec::new();
    // 3 obstacle hits in column (1.50, 0.10) at z=0.40..0.50.
    push_pt(&mut init, 1.48, 0.08, 0.42);
    push_pt(&mut init, 1.52, 0.08, 0.47);
    push_pt(&mut init, 1.52, 0.12, 0.52);
    map.update(origin, &init);

    let fresh = map.extract_live_obstacle_columns(0.20, origin, 4.0, 0.0, 0.75);
    assert_eq!(fresh.len(), 1, "fresh live obstacle column must be emitted");

    // Advance 31 scans looking elsewhere so the old obstacle is never re-hit (not ray-cleared).
    let mut other = Vec::new();
    push_pt(&mut other, -1.50, 0.08, 0.42);
    push_pt(&mut other, -1.52, 0.08, 0.47);
    for _ in 0..31 {
        map.update(origin, &other);
    }
    assert!(
        map.is_measured_at(1.48, 0.08, 0.42),
        "LocalObstacleMap must still retain blind-spot cell for local collision safety"
    );
    let after = map.extract_live_obstacle_columns(0.20, origin, 4.0, 0.0, 0.75);
    assert!(
        !after.iter().any(|c| (c[0] - 1.50).abs() <= 0.15 && (c[1] - 0.10).abs() <= 0.15),
        "stale unrefreshed obstacle must be excluded from global live overlay: {after:?}"
    );
    assert!(
        after.iter().any(|c| (c[0] - (-1.50)).abs() <= 0.15),
        "actively observed obstacle must still be emitted: {after:?}"
    );
}

// Fresh wall-boundary hit survives 1 grazing ray miss (no 10 Hz edge flicker)
// and clears cleanly on the 2nd consecutive clearing ray.
#[test]
fn wall_edge_survives_single_miss() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut wall = Vec::new();
    push_pt(&mut wall, 2.025, 0.025, 0.525);
    map.update(origin, &wall);
    assert!(map.is_measured_at(2.025, 0.025, 0.525));

    let mut bg = Vec::new();
    push_pt(&mut bg, 4.525, 0.025, 0.525);
    map.update(origin, &bg);
    assert!(
        map.is_measured_at(2.025, 0.025, 0.525),
        "fresh wall boundary cell must survive 1 grazing miss"
    );
    map.update(origin, &bg);
    assert!(
        !map.is_measured_at(2.025, 0.025, 0.525),
        "cell must clear on the 2nd consecutive clearing ray"
    );
}

// Steep ~31 deg downhill stairs (17 cm rise x 28 cm tread with riser shadows) remain clear
// along step-connected treads while unguarded side drop-offs still raise cliff barriers.
#[test]
fn negative_obstacle_steep_stairs_and_side_cliff() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 120,
        size_y: 80,
        size_z: 80,
        max_ray_range_m: 5.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::new();
    for ix in -12..=6 {
        for iy in -13..=13 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    // 8 descending steps with 0.10 m leading riser shadow omitted per step.
    for s in 1..=8 {
        let x_start = 0.30 + (s as f64 - 1.0) * 0.28 + 0.10;
        let x_end = 0.30 + (s as f64) * 0.28;
        let z = -(s as f64) * 0.17;
        let mut wx = x_start;
        while wx <= x_end + 1e-4 {
            for iy in -13..=13 {
                push_pt(&mut cloud, wx, iy as f64 * 0.05, z);
            }
            wx += 0.05;
        }
    }
    // Deep unguarded floor on both sides of the narrow stair stringer.
    for ix in -10..=50 {
        for iy in 16..=36 {
            let wx = ix as f64 * 0.05;
            let wy = iy as f64 * 0.05;
            push_pt(&mut cloud, wx, wy, -1.60);
            push_pt(&mut cloud, wx, -wy, -1.60);
        }
    }

    let meta = map.update([0.0, 0.0, 0.45], &cloud);
    let mut inflated = vec![0u8; meta.bitmap_bytes];
    let mut measured = vec![0u8; meta.bitmap_bytes];
    let mut known_free = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inflated);
    map.pack_measured(&mut measured);
    map.pack_known_free(&mut known_free);

    let confirmed = map.overlay_negative_obstacles(
        0.0,
        [0.0, 0.0],
        &mut inflated,
        &mut measured,
        &known_free,
    );
    assert!(confirmed > 20, "side cliffs should still raise negative obstacles, got {confirmed}");

    let bit_at = |buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
        let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
        let lin = (lz * map.sy + ly) * map.sx + lx;
        (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
    };
    for ix in 7..=43 {
        let wx = ix as f64 * 0.05;
        for &wy in &[-0.30, 0.0, 0.30] {
            assert!(
                !bit_at(&measured, wx, wy, 0.35) && !bit_at(&inflated, wx, wy, 0.35),
                "steep descending stair blocked at ({wx:.2}, {wy:.2})"
            );
        }
    }
    assert!(bit_at(&measured, 1.00, 0.90, 0.35), "left cliff missing");
    assert!(bit_at(&measured, 1.00, -0.90, 0.35), "right cliff missing");
}

// A narrow flat-floor trench must still be flagged as a negative obstacle (never bridged).
#[test]
fn negative_obstacle_flat_trench_blocks() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 80,
        size_y: 80,
        size_z: 60,
        max_ray_range_m: 4.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::new();
    for ix in -16..=14 {
        for iy in -16..=16 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    for ix in 21..=45 {
        for iy in -16..=16 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    for ix in 15..=20 {
        for iy in -10..=10 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.80);
        }
    }
    let meta = map.update([0.0, 0.0, 0.45], &cloud);
    let mut inflated = vec![0u8; meta.bitmap_bytes];
    let mut measured = vec![0u8; meta.bitmap_bytes];
    let mut known_free = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inflated);
    map.pack_measured(&mut measured);
    map.pack_known_free(&mut known_free);

    let confirmed = map.overlay_negative_obstacles(
        0.0,
        [0.0, 0.0],
        &mut inflated,
        &mut measured,
        &known_free,
    );
    assert!(confirmed > 5, "flat trench must trigger negative obstacle");
    let (lx, ly, lz) = map.world_to_logical(0.875, 0.0, 0.35).unwrap();
    let lin = (lz * map.sy + ly) * map.sx + lx;
    assert_ne!(measured[lin >> 3] & (1u8 << (lin & 7)), 0);
}

// Blind-zone rays on 29.74 deg descent stay clear along mapped stair path while keeping -Y cliff and real pits blocked.
#[test]
fn negative_obstacle_blind_steep_descent_with_mapped_path() {
    let mut cfg = LocalMapConfig::default();
    cfg.resolution_m = 0.05;
    cfg.size_x = 160;
    cfg.size_y = 120;
    cfg.size_z = 80;
    cfg.inflation_radius_m = 0.31;
    cfg.inflate_z_min_m = -0.35;
    cfg.inflate_z_max_m = 0.05;
    let mut map = LocalObstacleMap::new(cfg).unwrap();

    let mut cloud = Vec::new();
    let push_pt = |c: &mut Vec<f32>, x: f64, y: f64, z: f64| {
        c.push(x as f32);
        c.push(y as f32);
        c.push(z as f32);
        c.push(1.0);
    };
    // Step 5 tread right under robot (x in [1.14, 1.42], y in [-0.675, 0.675], z = 0.80),
    // Steps 4..1 missing due to -7 deg Mid360 blind zone, and lower landing (z = 0.0) seen ahead.
    for ix in 23..=28 {
        for iy in -13..=13 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.80);
        }
    }
    for ix in -16..=0 {
        for iy in -13..=13 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    // Open -Y drop-off floor visible at y <= -0.80, z = 0.0.
    for ix in -4..=28 {
        for iy in -32..=-16 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }

    let meta = map.update([1.26, 0.0, 1.22], &cloud);
    let mut inflated = vec![0u8; meta.bitmap_bytes];
    let mut measured = vec![0u8; meta.bitmap_bytes];
    let mut known_free = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inflated);
    map.pack_measured(&mut measured);
    map.pack_known_free(&mut known_free);

    let mapped_path = [
        [1.60, 0.0, 1.35],
        [1.26, 0.0, 1.21],
        [0.86, 0.0, 0.99],
        [0.30, 0.0, 0.67],
        [0.02, 0.0, 0.51],
        [-0.80, 0.0, 0.43],
    ];
    let confirmed = map.overlay_negative_obstacles_with_path(
        0.80,
        [1.26, 0.0],
        &mapped_path,
        0.39,
        &mut inflated,
        &mut measured,
        &known_free,
    );
    assert!(confirmed > 10, "expected -Y open cliff to still raise barrier, got {confirmed}");

    let bit_at = |buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
        let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
        let lin = (lz * map.sy + ly) * map.sx + lx;
        (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
    };
    for &cx in &[0.30, 0.60, 0.90] {
        assert!(
            !bit_at(&inflated, cx, 0.0, 1.15),
            "blind-zone stair centerline at x={cx} must stay clear"
        );
    }
    assert!(
        bit_at(&measured, 0.60, -0.90, 1.15) || bit_at(&inflated, 0.60, -0.68, 1.15),
        "expected open -Y cliff edge to stay blocked"
    );

    // An unmapped -0.60 m pit below z_map on the stair itself must still raise a barrier.
    let mut pit_cloud = cloud.clone();
    for ix in 8..=13 {
        for iy in -4..=4 {
            push_pt(&mut pit_cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.20);
        }
    }
    let mut pit_map = LocalObstacleMap::new(cfg).unwrap();
    let pmeta = pit_map.update([1.26, 0.0, 1.22], &pit_cloud);
    let mut pinf = vec![0u8; pmeta.bitmap_bytes];
    let mut pmeas = vec![0u8; pmeta.bitmap_bytes];
    let mut pfree = vec![0u8; pmeta.bitmap_bytes];
    pit_map.pack_inflated(&mut pinf);
    pit_map.pack_measured(&mut pmeas);
    pit_map.pack_known_free(&mut pfree);
    let pit_cnt = pit_map.overlay_negative_obstacles_with_path(
        0.80,
        [1.26, 0.0],
        &mapped_path,
        0.39,
        &mut pinf,
        &mut pmeas,
        &pfree,
    );
    assert!(pit_cnt > 0 && bit_at(&pinf, 0.55, 0.0, 1.15), "deep unmapped pit on stair must block");
}

// A sudden -0.60 m pit at 2.0 m distance with pit-floor hits must not be exempted as a ramp.
#[test]
fn pit_dropoff_not_exempt_by_ramp() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 120,
        size_y: 80,
        size_z: 60,
        max_ray_range_m: 4.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.25,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::new();
    for ix in -10..=28 {
        for iy in -10..=10 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    // Abrupt vertical drop to z = -0.60 m at x in [1.75, 2.35] (formerly inside ramp_min_z = -0.67).
    for ix in 35..=47 {
        for iy in -8..=8 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, -0.60);
        }
    }
    let meta = map.update([0.0, 0.0, 0.50], &cloud);
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    let mut free = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inf);
    map.pack_measured(&mut meas);
    map.pack_known_free(&mut free);
    let confirmed = map.overlay_negative_obstacles(0.0, [0.0, 0.0], &mut inf, &mut meas, &free);
    assert!(confirmed > 10, "expected 0.60 m vertical pit flagged, got {confirmed}");
}

// Passing rays on both sides of a multi-voxel thin vertical pole must not erase the pole.
#[test]
fn thin_pole_survives_side_rays() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut init = Vec::new();
    for iz in 0..=8 {
        push_pt(&mut init, 1.525, 0.025, 0.225 + iz as f64 * 0.05);
    }
    map.update(origin, &init);
    let mut sweep = Vec::new();
    push_pt(&mut sweep, 2.825, 0.075, 0.425);
    push_pt(&mut sweep, 2.825, -0.025, 0.425);
    for _ in 0..12 {
        map.update(origin, &sweep);
    }
    let _ = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
    assert!(
        map.is_measured_at(1.525, 0.025, 0.425),
        "connected thin pole voxel must not be pruned by adjacent rays"
    );
}

// Rays sweeping only under an overhang must report only the observed lower Z band.
#[test]
fn clear_columns_bound_z_to_rays() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.30];
    let mut cloud = Vec::new();
    for iy in -4..=4 {
        for iz in 0..=2 {
            push_pt(&mut cloud, 2.5, iy as f64 * 0.05, 0.25 + iz as f64 * 0.05);
        }
    }
    map.update(origin, &cloud);
    let cols = map.extract_observed_clear_columns(0.20, origin, 2.2, 0.0, 0.60);
    assert!(!cols.is_empty(), "expected lower-band clear columns");
    for c in &cols {
        assert!(
            c[4] <= 0.45,
            "clear_max_z={} exceeded ray-covered lower band (unobserved overhang risk)",
            c[4]
        );
    }
}

// Paired mapped-stair check: intact downhill steps stay clear while removing one tread
// with deep void rays through the gap raises a barrier back-traced to the upper step lip.
#[test]
fn mapped_stair_intact_vs_missing_tread() {
    let mut cfg = LocalMapConfig::default();
    cfg.resolution_m = 0.05;
    cfg.size_x = 120;
    cfg.size_y = 80;
    cfg.size_z = 80;
    cfg.max_ray_range_m = 5.0;
    cfg.inflation_radius_m = 0.25;
    cfg.inflate_z_min_m = -0.35;
    cfg.inflate_z_max_m = 0.25;
    cfg.roll_slide_m = 0.0;

    let build_stair = |omit_step: Option<usize>| -> Vec<f32> {
        let mut cloud = Vec::new();
        for ix in -12..=6 {
            for iy in -13..=13 {
                push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
            }
        }
        for s in 1..=6usize {
            let x_start = 0.30 + (s as f64 - 1.0) * 0.28 + 0.10;
            let x_end = 0.30 + (s as f64) * 0.28;
            let z = -(s as f64) * 0.17;
            let mut wx = x_start;
            while wx <= x_end + 1e-4 {
                for iy in -13..=13 {
                    if omit_step == Some(s) {
                        // Missing tread: rays pass through the open gap to deep void below.
                        if wx >= x_start + 0.06 {
                            push_pt(&mut cloud, wx, iy as f64 * 0.05, z - 0.65);
                        }
                    } else {
                        push_pt(&mut cloud, wx, iy as f64 * 0.05, z);
                    }
                }
                wx += 0.05;
            }
        }
        cloud
    };

    // Mapped global path descending the same 6-step staircase (body origin 0.45 m above treads).
    let mut mapped_path = vec![[-0.30, 0.0, 0.45], [0.30, 0.0, 0.45]];
    for s in 1..=6usize {
        let x_mid = 0.30 + (s as f64 - 0.5) * 0.28;
        let z_body = -(s as f64) * 0.17 + 0.45;
        mapped_path.push([x_mid, 0.0, z_body]);
    }

    let run_case = |omit_step: Option<usize>| -> (LocalObstacleMap, Vec<u8>, Vec<u8>, usize) {
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let cloud = build_stair(omit_step);
        let meta = map.update([0.0, 0.0, 0.45], &cloud);
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        let mut free = vec![0u8; meta.bitmap_bytes];
        map.pack_inflated(&mut inf);
        map.pack_measured(&mut meas);
        map.pack_known_free(&mut free);
        let n = map.overlay_negative_obstacles_with_path(
            0.0,
            [0.0, 0.0],
            &mapped_path,
            0.45,
            &mut inf,
            &mut meas,
            &free,
        );
        (map, inf, meas, n)
    };

    let bit_at = |map: &LocalObstacleMap, buf: &[u8], wx: f64, wy: f64, wz: f64| -> bool {
        let (lx, ly, lz) = map.world_to_logical(wx, wy, wz).unwrap();
        let lin = (lz * map.sy + ly) * map.sx + lx;
        (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
    };

    // (a) Intact mapped staircase remains completely clear along centerline.
    let (intact_map, intact_inf, intact_meas, _) = run_case(None);
    for ix in 7..=36 {
        let wx = ix as f64 * 0.05;
        assert!(
            !bit_at(&intact_map, &intact_meas, wx, 0.0, 0.35)
                && !bit_at(&intact_map, &intact_inf, wx, 0.0, 0.35),
            "intact mapped stair should stay clear at x={wx:.2}"
        );
    }

    // (b) Same mapped staircase with step 3 (x in [0.86, 1.14]) removed — even with a shallow
    // -0.25 m pit below z_map (0.42 m drop from step 2) — must block at both gap & lip shadow.
    let (broken_map, broken_inf, broken_meas, broken_cnt) = run_case(Some(3));
    assert!(broken_cnt > 5, "missing stair tread must raise negative obstacle, got {broken_cnt}");
    assert!(
        bit_at(&broken_map, &broken_meas, 1.05, 0.0, 0.35)
            && bit_at(&broken_map, &broken_inf, 0.90, 0.0, 0.35),
        "missing tread must block both gap (x=1.05) and back-traced lip shadow (x=0.90)"
    );

    // (c) Shallow broken-tread pit (0.25 m below z_map = -0.51 -> z = -0.76) must not be missed.
    let mut shallow_cloud = Vec::new();
    for ix in -12..=6 {
        for iy in -13..=13 {
            push_pt(&mut shallow_cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    for s in 1..=6usize {
        let x_start = 0.30 + (s as f64 - 1.0) * 0.28 + 0.10;
        let x_end = 0.30 + (s as f64) * 0.28;
        let z = -(s as f64) * 0.17;
        let mut wx = x_start;
        while wx <= x_end + 1e-4 {
            for iy in -13..=13 {
                if s == 3 {
                    if wx >= x_start + 0.06 {
                        push_pt(&mut shallow_cloud, wx, iy as f64 * 0.05, z - 0.26);
                    }
                } else {
                    push_pt(&mut shallow_cloud, wx, iy as f64 * 0.05, z);
                }
            }
            wx += 0.05;
        }
    }
    let mut smap = LocalObstacleMap::new(cfg).unwrap();
    let smeta = smap.update([0.0, 0.0, 0.45], &shallow_cloud);
    let mut sinf = vec![0u8; smeta.bitmap_bytes];
    let mut smeas = vec![0u8; smeta.bitmap_bytes];
    let mut sfree = vec![0u8; smeta.bitmap_bytes];
    smap.pack_inflated(&mut sinf);
    smap.pack_measured(&mut smeas);
    smap.pack_known_free(&mut sfree);
    let scnt = smap.overlay_negative_obstacles_with_path(
        0.0, [0.0, 0.0], &mapped_path, 0.45, &mut sinf, &mut smeas, &sfree,
    );
    assert!(
        scnt > 5 && bit_at(&smap, &sinf, 0.90, 0.0, 0.35),
        "shallow -0.26 m missing-tread pit below z_map must still block lip (cnt={scnt})"
    );
}

#[test]
fn overlay_points_matches_inflation() {
    let mut cfg = ground_mode_config();
    cfg.roll_slide_m = 0.05;
    let mut direct_map = LocalObstacleMap::new(cfg).unwrap();
    let mut direct_cloud = Vec::new();
    push_pt(&mut direct_cloud, 1.23, -0.47, 0.32);
    let direct_meta = direct_map.update([0.0, 0.0, 0.45], &direct_cloud);
    let mut expected_inf = vec![0u8; direct_meta.bitmap_bytes];
    let mut expected_meas = vec![0u8; direct_meta.bitmap_bytes];
    direct_map.pack_inflated(&mut expected_inf);
    direct_map.pack_measured(&mut expected_meas);

    let mut base_map = LocalObstacleMap::new(cfg).unwrap();
    let base_meta = base_map.update([0.0, 0.0, 0.45], &[]);
    let log_odds_before = base_map.log_odds.clone();
    let known_free_before = base_map.known_free_bits.clone();
    let occ_before = base_map.occupied_count;

    let mut overlay_inf = vec![0u8; base_meta.bitmap_bytes];
    let mut overlay_meas = vec![0u8; base_meta.bitmap_bytes];
    base_map.pack_inflated(&mut overlay_inf);
    base_map.pack_measured(&mut overlay_meas);

    let added = base_map.overlay_points(
        &[[1.23, -0.47, 0.32], [f64::NAN, 0.0, 0.3]],
        &mut overlay_inf,
        &mut overlay_meas,
    );
    assert_eq!(added, 1);
    assert_eq!(overlay_meas, expected_meas);
    assert_eq!(overlay_inf, expected_inf);
    assert_eq!(base_map.occupied_count, occ_before);
    assert_eq!(base_map.log_odds, log_odds_before);
    assert_eq!(base_map.known_free_bits, known_free_before);
}

// Codex witness: exact (22, 2, 0) diagonal corner must not mark untraversed (11, 0, 0) free.
#[test]
fn dda_exact_corner_no_false_free() {
    let cfg = LocalMapConfig {
        resolution_m: 0.0625,
        size_x: 64,
        size_y: 32,
        size_z: 16,
        max_ray_range_m: 4.0,
        min_range_m: 0.0,
        inflation_radius_m: 0.0,
        inflate_z_min_m: 0.0,
        inflate_z_max_m: 0.0,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let cloud = [1.375_f32, 0.125, 0.0, 0.0];
    map.update([0.0, 0.0, 0.0], &cloud);
    let is_free = |ix: i32, iy: i32, iz: i32| {
        let (lx, ly, lz) = map
            .world_to_logical(
                (ix as f64 + 0.5) * 0.0625,
                (iy as f64 + 0.5) * 0.0625,
                (iz as f64 + 0.5) * 0.0625,
            )
            .unwrap();
        test_bit(&map.known_free_bits, map.phys_index(lx, ly, lz))
    };
    assert!(is_free(10, 0, 0), "(10,0,0) should be free");
    assert!(is_free(11, 1, 0), "(11,1,0) should be free");
    assert!(!is_free(11, 0, 0), "(11,0,0) must not be marked free on exact corner");
}

// Codex witness: near-corner ray (0, 2^-48, 0) -> (1, 1, 0) at res=0.5 must visit (0, 1, 0).
#[test]
fn dda_near_corner_visits_distinct_cell() {
    let cfg = LocalMapConfig {
        resolution_m: 0.5,
        size_x: 16,
        size_y: 16,
        size_z: 8,
        max_ray_range_m: 4.0,
        min_range_m: 0.0,
        inflation_radius_m: 0.0,
        inflate_z_min_m: 0.0,
        inflate_z_max_m: 0.0,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let cloud = [1.0_f32, 1.0, 0.0, 0.0];
    map.update([0.0, 2.0_f64.powi(-48), 0.0], &cloud);
    let (lx, ly, lz) = map.world_to_logical(0.25, 0.75, 0.25).unwrap();
    assert!(
        test_bit(&map.known_free_bits, map.phys_index(lx, ly, lz)),
        "(0,1,0) must be marked free when Y crosses before X by > 4*eps"
    );
}

// Codex witness: ghost pruning must collect all 6 neighbor directions even after X bits set.
#[test]
fn ghost_prune_collects_y_after_x_cleared() {
    let cfg = LocalMapConfig {
        resolution_m: 0.125,
        size_x: 32,
        size_y: 32,
        size_z: 32,
        max_ray_range_m: 4.0,
        min_range_m: 0.0,
        inflation_radius_m: 0.0,
        inflate_z_min_m: 0.0,
        inflate_z_max_m: 0.0,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let c = [0.0625, 0.0625, 0.0625];
    // Scan 1: place occupied cell C.
    map.update([0.0625, 0.0625, 0.5625], &[c[0] as f32, c[1] as f32, c[2] as f32, 0.0]);
    assert!(map.is_measured_at(c[0], c[1], c[2]));
    // Scans 2-3: vertical rays through -X and +X neighbors mark their X bits in adj_free_mask.
    map.update([-0.0625, 0.0625, 0.0625], &[-0.0625, 0.0625, 0.5625, 0.0]);
    map.update([0.1875, 0.0625, 0.0625], &[0.1875, 0.0625, 0.5625, 0.0]);
    // Hit -X and +X, then clear each back to unknown so neither X neighbor is known-free anymore.
    map.update(
        [0.0625, 0.0625, 0.5625],
        &[-0.0625, 0.0625, 0.0625, 0.0, 0.1875, 0.0625, 0.0625, 0.0],
    );
    map.clear_occupied_box([-0.0625, 0.0625, 0.0625], [-0.0625, 0.0625, 0.0625]);
    map.clear_occupied_box([0.1875, 0.0625, 0.0625], [0.1875, 0.0625, 0.0625]);
    // Now sweep vertical rays through -Y and +Y neighbors: must still record Y bits!
    map.update([0.0625, -0.0625, 0.0625], &[0.0625, -0.0625, 0.5625, 0.0]);
    map.update([0.0625, 0.1875, 0.0625], &[0.0625, 0.1875, 0.5625, 0.0]);

    let pruned = map.prune_ray_adjacent_ghosts(1, 0.0, 2.0, c);
    assert_eq!(pruned, 1, "C must be pruned using live -Y/+Y free neighbors");
    assert!(!map.is_measured_at(c[0], c[1], c[2]));
}

// Exhaustive bit-exact parity proof: 8x8x4 empty-space brick skipping vs full cell-by-cell DDA
// across 16 multi-angle scans, saturated bricks, dynamic obstacles, ring rolls, and ghost pruning.
#[test]
fn brick_skip_matches_full_dda_exact() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 96,
        size_y: 96,
        size_z: 48,
        max_ray_range_m: 3.5,
        min_range_m: 0.15,
        inflation_radius_m: 0.20,
        inflate_z_min_m: -0.10,
        inflate_z_max_m: 0.20,
        roll_slide_m: 0.25,
    };
    let mut fast = LocalObstacleMap::new(cfg).unwrap();
    let mut exact = LocalObstacleMap::new(cfg).unwrap();
    exact.force_disable_brick_skip = true;

    let mut rng = 0x5EED_CAFE_BABE_1234u64;
    let mut next_f = || -> f32 {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };
    // Build a dense 3D dome of rays that saturates interior 8x8x4 air bricks within ~4 scans.
    let mut base_pts = Vec::with_capacity(4800 * 4);
    for ia in 0..160 {
        let az = (ia as f32) * (std::f32::consts::TAU / 160.0);
        for ie in 0..30 {
            let el = -0.20 + (ie as f32 / 29.0) * 0.65;
            let r = 2.0 + ((ia + ie) % 3) as f32 * 0.25;
            let x = r * el.cos() * az.cos();
            let y = r * el.cos() * az.sin();
            let z = 0.35 + r * el.sin();
            base_pts.extend_from_slice(&[x, y, z, 1.0]);
        }
    }

    for frame in 0..16usize {
        // First 10 frames stationary to guarantee saturated bricks activate; last 6 roll + move obstacle.
        let ox = if frame < 10 { 0.0 } else { (frame - 9) as f64 * 0.10 };
        let oy = if frame < 12 { 0.0 } else { (frame - 11) as f64 * 0.08 };
        let origin = [ox, oy, 0.35];
        let mut pts = base_pts.clone();
        if frame == 6 || frame == 7 {
            // Dynamic obstacle inserted directly inside a saturated air brick!
            for k in 0..12 {
                pts.extend_from_slice(&[
                    (ox as f32) + 0.90 + (k as f32) * 0.02,
                    (oy as f32) + 0.20 + next_f() * 0.02,
                    0.45 + (k % 3) as f32 * 0.05,
                    1.0,
                ]);
            }
        }
        let mf = fast.update(origin, &pts);
        let me = exact.update(origin, &pts);
        assert_eq!(mf.occupied_cells, me.occupied_cells, "frame {frame}: occ count");
        assert_eq!(mf.inflated_cells, me.inflated_cells, "frame {frame}: inf count");
        assert_eq!(mf.known_free_cells, me.known_free_cells, "frame {frame}: free count");
        if frame == 9 {
            assert!(
                fast.sat_block_total > 0,
                "expected saturated 8x8x4 bricks to activate by frame 9"
            );
            let pf = fast.prune_ray_adjacent_ghosts(1, 0.0, 3.0, origin);
            let pe = exact.prune_ray_adjacent_ghosts(1, 0.0, 3.0, origin);
            assert_eq!(pf, pe, "ghost prune count mismatch on frame 9");
        }
        assert_eq!(fast.log_odds, exact.log_odds, "frame {frame}: log_odds mismatch");
        assert_eq!(fast.occupied_bits, exact.occupied_bits, "frame {frame}: occ_bits");
        assert_eq!(fast.known_free_bits, exact.known_free_bits, "frame {frame}: free_bits");
        assert_eq!(fast.inflated_bits, exact.inflated_bits, "frame {frame}: inf_bits");
        assert_eq!(fast.hit_bounds.len(), exact.hit_bounds.len(), "frame {frame}: hit_bounds len");
    }
}

#[test]
fn internal_negative_overlay_matches_packed() {
    // Prove zero-copy internal known_free reading matches packed known_free bit-for-bit across
    // non-zero (rx, ry, rz) ring rolls and a real cliff/drop-off scene.
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 96,
        size_y: 88,
        size_z: 64,
        max_ray_range_m: 4.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.75,
        inflate_z_max_m: -0.15,
        roll_slide_m: 0.05,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    // Roll ring along X, Y, Z to non-zero, non-byte-aligned offsets.
    let _ = map.update([0.0, 0.0, 0.45], &[]);
    let mut cloud = Vec::new();
    let ox = 0.65;
    let oy = -0.35;
    let oz = 0.70;
    let ground_z = 0.25;
    for ix in -10..=10 {
        for iy in -12..=12 {
            push_pt(&mut cloud, ox + ix as f64 * 0.05, oy + iy as f64 * 0.05, ground_z);
        }
    }
    // Deep cliff ahead (x in [ox+0.80, ox+1.80]): rays pass down to ground_z - 0.90.
    for ix in 16..=36 {
        for iy in -10..=10 {
            push_pt(
                &mut cloud,
                ox + ix as f64 * 0.05,
                oy + iy as f64 * 0.05,
                ground_z - 0.90,
            );
        }
    }
    let meta = map.update([ox, oy, oz], &cloud);
    assert!(map.ring[0] != 0 && map.ring[1] != 0 && map.ring[2] != 0);
    assert!((map.ring[0] & 7) != 0, "exercise non-byte-aligned rx wrap");

    let mut inf_packed = vec![0u8; meta.bitmap_bytes];
    let mut meas_packed = vec![0u8; meta.bitmap_bytes];
    let mut kf_packed = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inf_packed);
    map.pack_measured(&mut meas_packed);
    map.pack_known_free(&mut kf_packed);

    let mut inf_internal = inf_packed.clone();
    let mut meas_internal = meas_packed.clone();

    let n_packed = map.overlay_negative_obstacles_with_path(
        ground_z,
        [ox, oy],
        &[],
        0.45,
        &mut inf_packed,
        &mut meas_packed,
        &kf_packed,
    );
    let n_internal = map.overlay_negative_obstacles_with_path_internal(
        ground_z,
        [ox, oy],
        &[],
        0.45,
        &mut inf_internal,
        &mut meas_internal,
    );
    assert!(n_packed > 5, "expected real cliff detections, got {n_packed}");
    assert_eq!(n_internal, n_packed);
    assert_eq!(inf_internal, inf_packed);
    assert_eq!(meas_internal, meas_packed);
}

#[test]
fn inverted_adj_free_and_occ_blocks_exact() {
    // Prove occ_block_count/occ_block_bits stay exact across hits, misses, rolls, clear_box, and
    // ghost pruning, and that inverted 64-bit adj_free_mask matches the brute-force 6-neighbor scan.
    for (sx, sy, sz) in [(64usize, 64usize, 16usize), (73usize, 69usize, 19usize)] {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            max_ray_range_m: 2.5,
            min_range_m: 0.10,
            inflation_radius_m: 0.15,
            inflate_z_min_m: -0.25,
            inflate_z_max_m: -0.05,
            roll_slide_m: 0.05,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut rng = 0x1357_9BDF_2468_ACE0u64;
        let mut next_f = || -> f32 {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 40) as f32) / ((1u32 << 24) as f32)
        };
        for frame in 0..10usize {
            let ox = (frame as f64) * 0.13;
            let oy = -(frame as f64) * 0.11;
            let oz = 0.35 + (frame as f64) * 0.04;
            let mut pts = Vec::with_capacity(600 * 4);
            for _ in 0..600 {
                let az = next_f() * std::f32::consts::TAU;
                let el = -0.35 + next_f() * 0.75;
                let r = 0.4 + next_f() * 1.4;
                pts.extend_from_slice(&[
                    ox as f32 + r * el.cos() * az.cos(),
                    oy as f32 + r * el.cos() * az.sin(),
                    oz as f32 + r * el.sin(),
                    1.0,
                ]);
            }
            let _ = map.update([ox, oy, oz], &pts);
            if frame == 5 {
                let _ = map.clear_occupied_box([ox + 0.2, oy - 0.2, oz - 0.1], [ox + 0.5, oy + 0.2, oz + 0.2]);
            }
            if frame == 7 {
                let _ = map.prune_ray_adjacent_ghosts(1, -1.0, 2.0, [ox, oy, oz]);
            }
            // Verify occ_block_count and occ_block_bits match occupied_bits exactly.
            let [bx_cnt, by_cnt, bz_cnt] = map.brick_dims;
            let mut ref_occ_cnt = vec![0u16; bx_cnt * by_cnt * bz_cnt];
            for pz in 0..sz {
                for py in 0..sy {
                    for px in 0..sx {
                        let p = (pz * sy + py) * sx + px;
                        if test_bit(&map.occupied_bits, p) {
                            let bx = px >> 3;
                            let by = py >> 3;
                            let bz = pz >> 2;
                            if bx < bx_cnt && by < by_cnt && bz < bz_cnt {
                                ref_occ_cnt[(bz * by_cnt + by) * bx_cnt + bx] += 1;
                            }
                        }
                    }
                }
            }
            assert_eq!(map.occ_block_count, ref_occ_cnt, "({sx},{sy},{sz}) frame {frame}: occ_block_count");
            for (bi, &cnt) in ref_occ_cnt.iter().enumerate() {
                assert_eq!(
                    test_bit(&map.occ_block_bits, bi),
                    cnt > 0,
                    "({sx},{sy},{sz}) frame {frame}: occ_block_bits[{bi}]"
                );
            }
        }
    }

    // Zero-circularity direct parity check of `update_stale_adj_free_from_rays` against the
    // brute-force 6-neighbor loop across aligned, row-seam-crossing, and non-aligned grids.
    for (sx, sy, sz) in [(64usize, 16usize, 8usize), (130usize, 18usize, 8usize), (37usize, 13usize, 7usize)] {
        let cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            ..LocalMapConfig::default()
        };
        let total = sx * sy * sz;
        let plane = sx * sy;
        let mut rng = 0xCAFE_BABE_9876_5432u64;
        let mut next_u64 = || -> u64 {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            rng
        };
        for &(rx, ry, rz) in &[(0, 0, 0), (1, 1, 1), (sx - 1, sy - 1, sz - 1), (sx / 2, sy / 2, sz / 2)] {
            let mut map = LocalObstacleMap::new(cfg).unwrap();
            map.ring = [rx, ry, rz];
            map.initialized = true;
            for p in 0..total {
                let r = next_u64();
                if (r & 7) == 0 {
                    set_bit(&mut map.occupied_bits, p);
                    let init_mask = ((r >> 4) & 0x3F) as u8;
                    for d in 0..6 {
                        if (init_mask & (1u8 << d)) != 0 {
                            set_bit(&mut map.adj_free_bits[d], p);
                        }
                    }
                    map.hit_bounds.insert(
                        p as u32,
                        HitCell {
                            bounds: [0.0; 6],
                            last_scan: if (r & 8) == 0 { 1 } else { 5 },
                        },
                    );
                }
                if ((r >> 12) & 3) == 0 {
                    set_bit(&mut map.ray_seen_mask, p);
                }
                if ((r >> 16) & 1) == 0 {
                    set_bit(&mut map.known_free_bits, p);
                }
            }
            for wi in 0..map.ray_seen_mask.len() {
                if map.ray_seen_mask[wi] != 0 {
                    map.dirty_ray_words.push(wi as u32);
                }
            }
            // Compute exact brute-force reference 6-bit mask per cell in `hit_bounds`.
            let next_scan = 5u32;
            let mut ref_masks = std::collections::HashMap::with_capacity(map.hit_bounds.len());
            for (&phys_u32, cell) in &map.hit_bounds {
                let p = phys_u32 as usize;
                let mut adj = 0u8;
                for d in 0..6 {
                    if test_bit(&map.adj_free_bits[d], p) {
                        adj |= 1u8 << d;
                    }
                }
                if cell.last_scan >= next_scan {
                    adj = 0;
                } else if test_bit(&map.occupied_bits, p) {
                    let pz = p / plane;
                    let rem = p - pz * plane;
                    let py = rem / sx;
                    let px = rem - py * sx;
                    let lx = unwrap_sub(px, rx, sx);
                    let ly = unwrap_sub(py, ry, sy);
                    let lz = unwrap_sub(pz, rz, sz);
                    let nbs = [
                        (lx > 0, (pz * sy + py) * sx + if px == 0 { sx - 1 } else { px - 1 }, 1u8),
                        (lx + 1 < sx, (pz * sy + py) * sx + if px + 1 == sx { 0 } else { px + 1 }, 2u8),
                        (ly > 0, (pz * sy + if py == 0 { sy - 1 } else { py - 1 }) * sx + px, 4u8),
                        (ly + 1 < sy, (pz * sy + if py + 1 == sy { 0 } else { py + 1 }) * sx + px, 8u8),
                        (lz > 0, ((if pz == 0 { sz - 1 } else { pz - 1 }) * sy + py) * sx + px, 16u8),
                        (lz + 1 < sz, ((if pz + 1 == sz { 0 } else { pz + 1 }) * sy + py) * sx + px, 32u8),
                    ];
                    for (ok, np, bit) in nbs {
                        if ok && test_bit(&map.ray_seen_mask, np) && test_bit(&map.known_free_bits, np) {
                            adj |= bit;
                        }
                    }
                }
                ref_masks.insert(phys_u32, adj);
            }
            map.update_stale_adj_free_from_rays();
            // Simulate current-scan hit clear (runs right after Phase 2 in `update`).
            let cur_hits: Vec<usize> = map
                .hit_bounds
                .iter()
                .filter_map(|(&p, c)| (c.last_scan >= next_scan).then_some(p as usize))
                .collect();
            for p in cur_hits {
                for d in 0..6 {
                    clear_bit(&mut map.adj_free_bits[d], p);
                }
            }
            for &phys_u32 in map.hit_bounds.keys() {
                let p = phys_u32 as usize;
                let mut got = 0u8;
                for d in 0..6 {
                    if test_bit(&map.adj_free_bits[d], p) {
                        got |= 1u8 << d;
                    }
                }
                assert_eq!(
                    got, ref_masks[&phys_u32],
                    "adj_free_bits mismatch on ({sx},{sy},{sz}) ring=({rx},{ry},{rz}) p={phys_u32}"
                );
            }
        }
    }
}
