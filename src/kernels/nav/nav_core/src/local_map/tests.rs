use super::*;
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
    let mut expected_z = vec![0u16; total];
    let mut expected_xy = vec![0u16; total];
    let mut expected_3d = vec![0u16; total];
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
                for nz in z0..=z1 {
                    let p_z = map.phys_index(lx, ly, nz as usize);
                    expected_z[p_z] += 1;
                }
                for span in &map.spans {
                    let ny = ly as i32 + span.dy;
                    if ny < 0 || ny >= map.sy as i32 {
                        continue;
                    }
                    let x0 = (lx as i32 + span.x_min).max(0);
                    let x1 = (lx as i32 + span.x_max).min(map.sx as i32 - 1);
                    for nz in z0..=z1 {
                        for nx in x0..=x1 {
                            let p = map.phys_index(nx as usize, ny as usize, nz as usize);
                            expected_3d[p] += 1;
                        }
                    }
                }
            }
        }
    }
    assert_eq!(occ_cells, map.occupied_count);
    let mut exp_z_inf = 0usize;
    for lz in 0..map.sz {
        for ly in 0..map.sy {
            for lx in 0..map.sx {
                let p_z = map.phys_index(lx, ly, lz);
                assert_eq!(
                    map.z_inflated_counts[p_z], expected_z[p_z],
                    "z_inflated_counts mismatch at ({lx},{ly},{lz}) phys={p_z}"
                );
                assert_eq!(
                    test_bit(&map.z_inflated_bits, p_z),
                    expected_z[p_z] > 0,
                    "z_inflated_bits mismatch at ({lx},{ly},{lz}) phys={p_z}"
                );
                if expected_z[p_z] == 0 {
                    continue;
                }
                exp_z_inf += 1;
                for span in &map.spans {
                    let ny = ly as i32 + span.dy;
                    if ny < 0 || ny >= map.sy as i32 {
                        continue;
                    }
                    let x0 = (lx as i32 + span.x_min).max(0);
                    let x1 = (lx as i32 + span.x_max).min(map.sx as i32 - 1);
                    for nx in x0..=x1 {
                        let p = map.phys_index(nx as usize, ny as usize, lz);
                        expected_xy[p] += 1;
                    }
                }
            }
        }
    }
    assert_eq!(exp_z_inf, map.z_inflated_count);
    let mut exp_inf = 0usize;
    for p in 0..total {
        assert_eq!(map.inflated_counts[p], expected_xy[p], "xy count mismatch at phys={p}");
        let bit = test_bit(&map.inflated_bits, p);
        assert_eq!(bit, expected_xy[p] > 0, "xy bit mismatch at phys={p}");
        assert_eq!(bit, expected_3d[p] > 0, "3D equivalence bit mismatch at phys={p}");
        if bit {
            exp_inf += 1;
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
                let phys_bit = test_bit(&map.inflated_bits, map.phys_index(lx, ly, lz));
                assert_eq!(packed_bit, phys_bit, "pack mismatch at ({lx},{ly},{lz})");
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
    let (mid_lx, mid_ly, _) = tall.world_to_logical(0.25, 0.05, 0.05).unwrap();
    let p_mid = tall.phys_index(mid_lx, mid_ly, 135);
    assert!(
        tall.z_inflated_counts[p_mid] > 255,
        "z_inflated_counts={} must exceed u8::MAX cleanly",
        tall.z_inflated_counts[p_mid]
    );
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
                        test_bit(&map.inflated_bits, p),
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
