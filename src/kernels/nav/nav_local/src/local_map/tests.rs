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

fn raw_cfg(res: f64, sx: usize, sy: usize, sz: usize) -> LocalMapConfig {
    LocalMapConfig {
        resolution_m: res,
        size_x: sx,
        size_y: sy,
        size_z: sz,
        max_ray_range_m: 4.0,
        min_range_m: 0.0,
        inflation_radius_m: 0.0,
        inflate_z_min_m: 0.0,
        inflate_z_max_m: 0.0,
        roll_slide_m: 0.0,
    }
}

fn verify_exact_inflation_invariant(map: &LocalObstacleMap) {
    let mut cache = map.render_cache.lock().unwrap_or_else(|e| e.into_inner());
    map.flush_inflation_locked(&mut cache);
    let total = map.sx * map.sy * map.sz;
    let mut expected_3d = vec![false; total];
    let mut occ_cells = 0usize;
    let mut expected_z_occ = vec![0u32; map.sz];
    for lz in 0..map.sz {
        let pz = wrap_add(map.ring[2], lz, map.sz);
        for ly in 0..map.sy {
            for lx in 0..map.sx {
                let is_occ = test_bit(&map.occupied_bits, map.phys_index(lx, ly, lz));
                let row_bit = (cache.measured_row_bits
                    [lz * map.plane_words_padded + ly * map.row_words + (lx >> 6)]
                    & (1u64 << (lx & 63)))
                    != 0;
                assert_eq!(row_bit, is_occ, "measured_row_bits mismatch at ({lx},{ly},{lz})");
                if !is_occ {
                    continue;
                }
                occ_cells += 1;
                expected_z_occ[pz] += 1;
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
                            expected_3d[lin] = true;
                        }
                    }
                }
            }
        }
    }
    assert_eq!(occ_cells, map.occupied_count);
    assert_eq!(expected_z_occ, map.z_occ_counts);
    let mut exp_inf = 0usize;
    for lz in 0..map.sz {
        let mut slice_inf = 0u32;
        for ly in 0..map.sy {
            for lx in 0..map.sx {
                let lin = map.logical_index(lx, ly, lz);
                let off = lz * map.plane_words_padded + ly * map.row_words + (lx >> 6);
                let bit = (cache.inflated_row_bits[off] & (1u64 << (lx & 63))) != 0;
                assert_eq!(
                    bit, expected_3d[lin],
                    "3D inflation bit mismatch at ({lx},{ly},{lz})"
                );
                if bit {
                    exp_inf += 1;
                    slice_inf += 1;
                }
            }
        }
        assert_eq!(slice_inf, cache.z_inf_counts[lz], "z_inf_counts mismatch at lz={lz}");
    }
    assert_eq!(exp_inf, cache.inflated_count);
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
                let log_bit = map.logical_inflated_bit(lx, ly, lz);
                assert_eq!(packed_bit, log_bit, "pack mismatch at ({lx},{ly},{lz})");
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
        map.meta().inflated_cells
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
        min_range_m: 0.10,
        max_ray_range_m: 3.0,
        roll_slide_m: 0.20,
        ..raw_cfg(0.05, 60, 60, 40)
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
            max_ray_range_m: 3.0,
            min_range_m: 0.05,
            roll_slide_m: 1.0,
            ..raw_cfg(0.05, 40, 40, 20)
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
            min_range_m: 0.05,
            roll_slide_m: 2.0,
            ..raw_cfg(0.15, 32, 32, 16)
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

    // Verify tall Z kernels (> 255 slices) stay exact and clear cleanly to zero.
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
    assert!(
        tall.logical_inflated_bit(mid_lx, mid_ly, 135),
        "mid-column slice must be inflated cleanly across 265-cell Z kernel"
    );
    tall.clear_occupied_box([0.20, 0.0, -14.0], [0.30, 0.10, 14.0]);
    verify_exact_inflation_invariant(&tall);
    assert_eq!(tall.meta().inflated_cells, 0);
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
                        map.logical_inflated_bit(lx, ly, lz),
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
    // Include downward drop rays (> 0.25 m below origin.z=0.25) so drop-evidence kf is non-empty.
    push_pt(&mut cloud, 0.45, 0.05, -0.25);
    push_pt(&mut cloud, -0.45, 0.25, -0.25);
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

// Zero-copy build_terrain preserves sub-voxel hit bounds for flat floor cells.
#[test]
fn build_terrain_preserves_sub_voxel_hit_bounds() {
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
    for ix in -10..=10 {
        for iy in -10..=10 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.0);
        }
    }
    map.update([0.0, 0.0, 0.55], &cloud);
    let terrain = map.build_terrain().expect("terrain from local map");
    let floor_voxel = LtNavAabb {
        center: LtNavVec3 { x: 0.025, y: 0.025, z: 0.025 },
        half_size: LtNavVec3 { x: 0.025, y: 0.025, z: 0.025 },
    };
    let aabb_overlaps = |c: [f64; 3], h: [f64; 3], b: &LtNavAabb| {
        (b.center.x - c[0]).abs() <= b.half_size.x + h[0]
            && (b.center.y - c[1]).abs() <= b.half_size.y + h[1]
            && (b.center.z - c[2]).abs() <= b.half_size.z + h[2]
    };
    assert!(terrain.hit_bounds_clear_by(&floor_voxel, |b| aabb_overlaps([0.025, 0.025, 0.04], [0.02, 0.02, 0.02], b)));
    assert!(!terrain.hit_bounds_clear_by(&floor_voxel, |b| aabb_overlaps([0.0, 0.0, 0.0], [0.02, 0.02, 0.02], b)));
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
        !test_bit(&map.ray_free_bits, gp) && !test_bit(&map.known_free_bits, gp),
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

    let fresh = map.extract_live_obstacle_columns_masked(0.20, origin, 4.0, 0.0, 0.75, None);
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
    let after = map.extract_live_obstacle_columns_masked(0.20, origin, 4.0, 0.0, 0.75, None);
    assert!(
        !after.iter().any(|c| (c[0] - 1.50).abs() <= 0.15 && (c[1] - 0.10).abs() <= 0.15),
        "stale unrefreshed obstacle must be excluded from global live overlay: {after:?}"
    );
    assert!(
        after.iter().any(|c| (c[0] - (-1.50)).abs() <= 0.15),
        "actively observed obstacle must still be emitted: {after:?}"
    );
}

// Saturated static walls (`L_MAX`, observed across multiple scans) stay in live global
// columns after sliding behind a forward LiDAR FoV for >30 scans, until ray-cleared.
#[test]
fn extract_live_cols_keeps_saturated_wall() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut wall = Vec::new();
    push_pt(&mut wall, 1.48, 0.08, 0.42);
    push_pt(&mut wall, 1.52, 0.08, 0.47);
    push_pt(&mut wall, 1.52, 0.12, 0.52);
    for _ in 0..10 {
        map.update(origin, &wall);
    }

    let mut other = Vec::new();
    push_pt(&mut other, -1.50, 0.08, 0.42);
    push_pt(&mut other, -1.52, 0.08, 0.47);
    for _ in 0..45 {
        map.update(origin, &other);
    }
    let after = map.extract_live_obstacle_columns_masked(0.20, origin, 4.0, 0.0, 0.75, None);
    assert!(
        after.iter().any(|c| (c[0] - 1.50).abs() <= 0.15 && (c[1] - 0.10).abs() <= 0.15),
        "saturated static wall behind FoV must remain in global live columns: {after:?}"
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

#[test]
fn bench_20k_mid360_local_map() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 200,
        size_y: 200,
        size_z: 80,
        max_ray_range_m: 6.0,
        min_range_m: 0.22,
        inflation_radius_m: 0.35,
        inflate_z_min_m: -0.35,
        inflate_z_max_m: 0.15,
        roll_slide_m: 0.15,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let make_scan = |rx: f64, ped_x: f64| -> Vec<f32> {
        let mut cloud = Vec::with_capacity(20_000 * 4);
        // Realistic Mid-360 20,000-pt scan of a world-fixed warehouse corridor (y=+-2.4m,
        // floor z=0.0, racks/pillars at fixed world coords, open far end >6m, moving actor).
        // 1) 10,000 floor points quantized near world-fixed floor rays (2-3 pts/voxel).
        for i in 0..10_000 {
            let ring = (i / 250) as f64;
            let az = ((i % 250) as f64) * (std::f64::consts::TAU / 250.0);
            let r = 0.65 + (ring / 40.0) * 5.2;
            let wx = rx + r * az.cos();
            let wy = (r * az.sin()).clamp(-2.35, 2.35);
            // Snap slightly to world floor grid so adjacent rays hit consistent voxels
            let px = (wx * 40.0).round() * 0.025 + ((i & 1) as f64) * 0.005;
            let py = (wy * 40.0).round() * 0.025 + (((i >> 1) & 1) as f64) * 0.005;
            push_pt(&mut cloud, px, py, 0.01);
        }
        // 2) 6,500 world-fixed wall & rack points (consecutive points along vertical columns)
        for i in 0..6_500 {
            let col = i / 25;
            let row = i % 25;
            let side = if col % 2 == 0 { 1.0 } else { -1.0 };
            let x_slot = ((rx / 0.08).floor() as i32) - 45 + (col / 2) as i32;
            let wx = x_slot as f64 * 0.08 + ((row & 1) as f64) * 0.01;
            let wy = side * 2.40 + ((row % 3) as f64) * 0.005;
            let wz = 0.12 + (row as f64) * 0.065;
            push_pt(&mut cloud, wx, wy, wz);
        }
        // 3) 2,500 far corridor returns (>6m) exercising far_targets clipping & dedup
        for i in 0..2_500 {
            let az = ((i % 250) as f64) * (std::f64::consts::TAU / 250.0);
            let r = 6.4 + ((i / 250) as f64) * 0.25;
            let z = 0.25 + ((i / 250) as f64) * 0.15;
            push_pt(&mut cloud, rx + r * az.cos(), r * az.sin(), z);
        }
        // 4) 1,000 points on a moving pedestrian box
        for i in 0..1_000 {
            let dx = ((i % 10) as f64 - 5.0) * 0.025;
            let dy = (((i / 10) % 10) as f64 - 5.0) * 0.025;
            let dz = 0.20 + ((i / 100) as f64) * 0.12;
            push_pt(&mut cloud, ped_x + dx, 0.35 + dy, dz);
        }
        cloud
    };

    let mut inf = vec![0u8; map.meta().bitmap_bytes];
    let mut meas = vec![0u8; map.meta().bitmap_bytes];
    let mut free = vec![0u8; map.meta().bitmap_bytes];

    for f in 0..5 {
        let rx = f as f64 * 0.08;
        let cloud = make_scan(rx, 2.5 + f as f64 * 0.10);
        map.update([rx, 0.0, 0.55], &cloud);
    }

    let frames = 20usize;
    let mut update_us = 0.0;
    let mut prune_us = 0.0;
    let mut pack_inf_us = 0.0;
    let mut pack_meas_us = 0.0;
    let mut pack_free_us = 0.0;
    for f in 0..frames {
        let rx = (f + 5) as f64 * 0.08;
        let ped_x = 3.0 + f as f64 * 0.10;
        let cloud = make_scan(rx, ped_x);
        let origin = [rx, 0.0, 0.55];
        let t0 = Instant::now();
        map.update(origin, &cloud);
        let t1 = Instant::now();
        if f % 2 == 0 {
            let _ = map.prune_ray_adjacent_ghosts(10, 0.14, 6.0, origin);
        }
        let t2 = Instant::now();
        map.pack_inflated(&mut inf);
        let t3 = Instant::now();
        map.pack_measured(&mut meas);
        let t4 = Instant::now();
        map.pack_known_free(&mut free);
        let t5 = Instant::now();
        update_us += (t1 - t0).as_secs_f64() * 1e6;
        prune_us += (t2 - t1).as_secs_f64() * 1e6;
        pack_inf_us += (t3 - t2).as_secs_f64() * 1e6;
        pack_meas_us += (t4 - t3).as_secs_f64() * 1e6;
        pack_free_us += (t5 - t4).as_secs_f64() * 1e6;
    }
    let nf = frames as f64;
    eprintln!(
        "[local_map 20k 200x200x80] update={:.1}us prune/2={:.1}us pack_inf={:.1}us pack_meas={:.1}us pack_free={:.1}us | occ={} inf={} free={}",
        update_us / nf,
        prune_us / nf,
        pack_inf_us / nf,
        pack_meas_us / nf,
        pack_free_us / nf,
        map.occupied_count,
        map.meta().inflated_cells,
        map.known_free_count,
    );
    // Nearest-endpoint dedup + grazing pullback + ~0.9 s static lock-in preserve real
    // floor/wall structure while letting transient moving-pedestrian wakes clear.
    assert!(map.occupied_count > 10_000, "expected dense floor/wall occupancy, got {}", map.occupied_count);
    assert!(map.meta().inflated_cells > 100_000, "expected inflated cells > 100k");
}

// clear_occupied_box must zero negative log_odds (-5) on cleared occupied cells so rolling
// eviction never leaks non-zero log_odds into newly wrapped space.
#[test]
fn clear_occupied_box_resets_negative_log_odds_invariant() {
    let cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 24,
        size_y: 24,
        size_z: 16,
        max_ray_range_m: 3.0,
        min_range_m: 0.10,
        inflation_radius_m: 0.10,
        inflate_z_min_m: -0.20,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let origin = [0.05, 0.05, 0.45];
    let mut bg = Vec::new();
    push_pt(&mut bg, 1.05, 0.05, 0.45);
    for _ in 0..5 {
        map.update(origin, &bg);
    }
    let mut hit = Vec::new();
    push_pt(&mut hit, 0.55, 0.05, 0.45);
    map.update(origin, &hit);
    let (lx, ly, lz) = map.world_to_logical(0.55, 0.05, 0.45).unwrap();
    let p = map.phys_index(lx, ly, lz);
    assert_eq!(map.log_odds[p], L_MIN + L_HIT);
    assert!(map.is_measured_at(0.55, 0.05, 0.45));

    let cleared = map.clear_occupied_box([0.50, 0.0, 0.40], [0.60, 0.10, 0.50]);
    assert_eq!(cleared, 1);
    assert!(!map.is_measured_at(0.55, 0.05, 0.45));
    assert_eq!(map.log_odds[p], 0, "cleared -5 occupied cell must reset log_odds to 0");

    // Roll across wrap and verify the eviction invariant holds everywhere.
    for step in 1..=6 {
        map.update([0.05 + step as f64 * 0.40, 0.05, 0.45], &[]);
        for idx in 0..map.log_odds.len() {
            if map.log_odds[idx] != 0 {
                assert!(
                    test_bit(&map.occupied_bits, idx) || test_bit(&map.ray_free_bits, idx),
                    "eviction invariant broken at phys={idx} log_odds={}",
                    map.log_odds[idx]
                );
            }
        }
    }
    verify_exact_inflation_invariant(&map);
}

// Thin vertical poles with vertical occupancy support stay intact during ghost pruning,
// while isolated speckles and 1-hit free-air dynamic wakes still prune cleanly.
#[test]
fn prune_ghosts_preserves_thin_vertical_pole() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];

    // Pre-saturate air around the future dynamic wake at (1.525, -0.525) to L_MIN.
    let mut pre = Vec::new();
    for iz in 0..4 {
        let tz = 0.425 + iz as f64 * 0.05;
        push_pt(
            &mut pre,
            origin[0] + 2.0 * (1.525 - origin[0]),
            origin[1] + 2.0 * (-0.525 - origin[1]),
            origin[2] + 2.0 * (tz - origin[2]),
        );
    }
    for _ in 0..4 {
        map.update(origin, &pre);
    }

    // Hit a thin 1-voxel vertical pole at (1.525, 0.025), an isolated speckle at (1.525, 0.525),
    // and a 1-hit vertical dynamic wake in known-free air at (1.525, -0.525).
    let mut pole_scan = Vec::new();
    for iz in 0..6 {
        push_pt(&mut pole_scan, 1.525, 0.025, 0.375 + iz as f64 * 0.05);
    }
    map.update(origin, &pole_scan);
    let mut full_scan = pole_scan;
    push_pt(&mut full_scan, 1.525, 0.525, 0.525);
    for iz in 0..3 {
        push_pt(&mut full_scan, 1.525, -0.525, 0.475 + iz as f64 * 0.05);
    }
    map.update(origin, &full_scan);

    // Shoot rays past all three on both Y sides for 10 scans without hitting them.
    let mut sweep = Vec::new();
    for &y_base in &[0.025_f64, 0.525, -0.525] {
        for &dy in &[-0.05_f64, 0.05] {
            for iz in 0..6 {
                let tz = 0.375 + iz as f64 * 0.05;
                push_pt(
                    &mut sweep,
                    origin[0] + 2.0 * (1.525 - origin[0]),
                    origin[1] + 2.0 * (y_base + dy - origin[1]),
                    origin[2] + 2.0 * (tz - origin[2]),
                );
            }
        }
    }
    for _ in 0..10 {
        map.update(origin, &sweep);
    }

    let pruned = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
    assert!(pruned >= 2, "speckle and 1-hit wake should prune, got {pruned}");
    verify_exact_inflation_invariant(&map);
    assert!(
        map.is_measured_at(1.525, 0.025, 0.525),
        "thin vertical pole must be protected from ghost pruning"
    );
    assert!(
        !map.is_measured_at(1.525, 0.525, 0.525),
        "isolated floating speckle must still prune"
    );
    assert!(
        !map.is_measured_at(1.525, -0.525, 0.525),
        "1-hit free-air dynamic wake must still prune"
    );

    // A 1-hit vertical smear into unvisited space (log_odds == L_HIT) must also prune.
    let mut smear_map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let mut smear_scan = Vec::new();
    for iz in 0..4 {
        push_pt(&mut smear_scan, 1.525, 0.025, 0.425 + iz as f64 * 0.05);
    }
    smear_map.update(origin, &smear_scan);
    assert!(smear_map.is_measured_at(1.525, 0.025, 0.475));
    for _ in 0..10 {
        smear_map.update(origin, &sweep);
    }
    let smear_pruned = smear_map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
    assert!(smear_pruned >= 2, "1-hit unvisited vertical smear should prune, got {smear_pruned}");
    assert!(!smear_map.is_measured_at(1.525, 0.025, 0.475));
}

// Ascending stairs ahead are suppressed from live obstacle columns while a >=0.25 m box stays.
#[test]
fn extract_live_cols_skips_ascending_stairs_keeps_box() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let mut cloud = Vec::new();
    for ix in 8..=16 {
        for iy in -4..=4 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.02);
        }
    }
    for step in 1..=4 {
        let x0 = 0.80 + (step - 1) as f64 * 0.30;
        let z = step as f64 * 0.17;
        for ix in 0..6 {
            for iy in -4..=4 {
                push_pt(&mut cloud, x0 + ix as f64 * 0.05, iy as f64 * 0.05, z);
            }
        }
    }
    // Real 0.35 m tall box sitting beside the stairs at x in [1.0, 1.3], y in [0.8, 1.1].
    for ix in 20..=26 {
        for iy in 16..=22 {
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.02);
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.27);
            push_pt(&mut cloud, ix as f64 * 0.05, iy as f64 * 0.05, 0.37);
        }
    }
    map.update(origin, &cloud);
    let cols = map.extract_live_obstacle_columns_masked(0.20, origin, 4.0, 0.0, 0.85, None);
    assert!(
        !cols.iter().any(|c| c[1].abs() <= 0.35),
        "ascending stair treads must not be reported as blocking obstacle columns: {cols:?}"
    );
    assert!(
        cols.iter().any(|c| (c[0] - 1.10).abs() <= 0.25 && (c[1] - 0.90).abs() <= 0.25),
        "real 0.35 m box must still be reported: {cols:?}"
    );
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

// Exact (22, 2, 0) diagonal corner must not mark untraversed (11, 0, 0) free.
#[test]
fn dda_exact_corner_no_false_free() {
    let mut map = LocalObstacleMap::new(raw_cfg(0.0625, 64, 32, 16)).unwrap();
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
        test_bit(&map.ray_free_bits, map.phys_index(lx, ly, lz))
    };
    assert!(is_free(10, 0, 0), "(10,0,0) should be free");
    assert!(is_free(11, 1, 0), "(11,1,0) should be free");
    assert!(!is_free(11, 0, 0), "(11,0,0) must not be marked free on exact corner");
}

// Near-corner ray (0, 2^-48, 0) -> (1, 1, 0) at res=0.5 must visit (0, 1, 0).
#[test]
fn dda_near_corner_visits_distinct_cell() {
    let mut map = LocalObstacleMap::new(raw_cfg(0.5, 16, 16, 8)).unwrap();
    let cloud = [1.0_f32, 1.0, 0.0, 0.0];
    map.update([0.0, 2.0_f64.powi(-48), 0.0], &cloud);
    let (lx, ly, lz) = map.world_to_logical(0.25, 0.75, 0.25).unwrap();
    assert!(
        test_bit(&map.ray_free_bits, map.phys_index(lx, ly, lz)),
        "(0,1,0) must be marked free when Y crosses before X by > 4*eps"
    );
}

// Ghost pruning must collect all 6 neighbor directions even after X bits set.
#[test]
fn ghost_prune_collects_y_after_x_cleared() {
    let mut map = LocalObstacleMap::new(raw_cfg(0.125, 32, 32, 32)).unwrap();
    let c = [0.0625, 0.0625, 0.0625];
    map.update([0.0625, 0.0625, 0.5625], &[c[0] as f32, c[1] as f32, c[2] as f32, 0.0]);
    assert!(map.is_measured_at(c[0], c[1], c[2]));
    map.update([-0.0625, 0.0625, 0.0625], &[-0.0625, 0.0625, 0.5625, 0.0]);
    map.update([0.1875, 0.0625, 0.0625], &[0.1875, 0.0625, 0.5625, 0.0]);
    map.update(
        [0.0625, 0.0625, 0.5625],
        &[-0.0625, 0.0625, 0.0625, 0.0, 0.1875, 0.0625, 0.0625, 0.0],
    );
    map.clear_occupied_box([-0.0625, 0.0625, 0.0625], [-0.0625, 0.0625, 0.0625]);
    map.clear_occupied_box([0.1875, 0.0625, 0.0625], [0.1875, 0.0625, 0.0625]);
    map.update([0.0625, -0.0625, 0.0625], &[0.0625, -0.0625, 0.5625, 0.0]);
    map.update([0.0625, 0.1875, 0.0625], &[0.0625, 0.1875, 0.5625, 0.0]);

    let pruned = map.prune_ray_adjacent_ghosts(1, 0.0, 2.0, c);
    assert_eq!(pruned, 1, "C must be pruned using live -Y/+Y free neighbors");
    assert!(!map.is_measured_at(c[0], c[1], c[2]));
}

// Transient dynamic wake clearing removes single-hit ghosts while preserving saturated walls.
#[test]
fn transient_clear_keeps_walls() {
    let cfg = LocalMapConfig {
        resolution_m: 0.10,
        size_x: 40,
        size_y: 40,
        size_z: 24,
        max_ray_range_m: 4.0,
        min_range_m: 0.0,
        inflation_radius_m: 0.0,
        inflate_z_min_m: 0.0,
        inflate_z_max_m: 0.0,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let wall = [1.05_f32, 0.55, 0.45, 0.0];
    let ghost = [1.05_f32, 0.25, 0.45, 0.0];
    // Confirm static wall to L_MAX over ~1.0 s (10 scans at 10 Hz).
    for _ in 0..10 {
        map.update([0.0, 0.0, 0.45], &wall);
    }
    // Single-hit transient pedestrian cell adjacent to wall.
    map.update([0.0, 0.0, 0.45], &ghost);
    assert!(map.is_measured_at(1.05, 0.55, 0.45));
    assert!(map.is_measured_at(1.05, 0.25, 0.45));

    let cleared = map.clear_transient_occupied_box_deferred([0.95, 0.15, 0.35], [1.15, 0.65, 0.55]);
    assert_eq!(cleared, 1, "only transient ghost cell should clear");
    assert!(map.is_measured_at(1.05, 0.55, 0.45), "saturated static wall must survive wake clear");
    assert!(!map.is_measured_at(1.05, 0.25, 0.45), "transient ghost must be cleared");
}

// Verify 224-wide 4-word ring pack/unpack across non-byte-aligned shifts + batched overlay_points.
#[test]
fn pack_224_and_overlay_exact() {
    let cfg = LocalMapConfig {
        resolution_m: 0.05,
        size_x: 224,
        size_y: 224,
        size_z: 32,
        max_ray_range_m: 4.0,
        min_range_m: 0.15,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.15,
        inflate_z_max_m: 0.15,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    // Roll across multiple unaligned rx/ry offsets (1, 3, 7, 13, 33, 67 cells).
    let pts_scan: Vec<f32> = vec![
        1.22, 0.13, 0.42, 0.0,
        -0.83, 1.44, 0.37, 0.0,
        2.11, -0.77, 0.52, 0.0,
    ];
    for step in 0..8 {
        let ox = step as f64 * 0.15 + 0.05 * (step % 3) as f64;
        let oy = step as f64 * 0.10;
        map.update([ox, oy, 0.40], &pts_scan);
    }
    let meta = map.meta();
    let mut inf = vec![0u8; meta.bitmap_bytes];
    let mut meas = vec![0u8; meta.bitmap_bytes];
    let mut kf = vec![0u8; meta.bitmap_bytes];
    map.pack_inflated(&mut inf);
    map.pack_measured(&mut meas);
    map.pack_known_free(&mut kf);
    let bit_at = |buf: &[u8], lx: usize, ly: usize, lz: usize| -> bool {
        let lin = (lz * 224 + ly) * 224 + lx;
        (buf[lin >> 3] & (1u8 << (lin & 7))) != 0
    };
    for p in pts_scan.chunks_exact(4) {
        if let Some((lx, ly, lz)) = map.world_to_logical(p[0] as f64, p[1] as f64, p[2] as f64) {
            assert_eq!(bit_at(&meas, lx, ly, lz), map.is_measured_at(p[0] as f64, p[1] as f64, p[2] as f64));
            assert!(bit_at(&inf, lx, ly, lz), "occupied voxel must be inflated in 224-wide pack");
        }
    }
    // Verify batched SWAR overlay_points (>= 8 pts) matches single-point scalar overlay bit-for-bit.
    let ov_pts: Vec<[f64; 3]> = (0..40)
        .map(|i| [1.5 + (i % 10) as f64 * 0.07, -0.3 + (i / 10) as f64 * 0.14, 0.25 + (i % 5) as f64 * 0.10])
        .collect();
    let mut inf_batch = inf.clone();
    let mut meas_batch = meas.clone();
    let added_batch = map.overlay_points(&ov_pts, &mut inf_batch, &mut meas_batch);
    let mut inf_ref = inf.clone();
    let mut meas_ref = meas.clone();
    let mut added_ref = 0usize;
    for p in &ov_pts {
        added_ref += map.overlay_points(&[*p], &mut inf_ref, &mut meas_ref);
    }
    assert_eq!(added_batch, added_ref);
    assert_eq!(meas_batch, meas_ref, "batched overlay measured bitmap mismatch");
    assert_eq!(inf_batch, inf_ref, "batched overlay inflated bitmap mismatch");

    // Compare 220x220x60 vs 224x224x60 across repeated rolling stair updates + negative overlay.
    let mut stair_pts = Vec::new();
    let floor_z = |x: f64| -> f64 {
        if x < 0.80 {
            0.0
        } else if x >= 2.20 {
            6.0 * 0.16
        } else {
            (((x - 0.80) / 0.28).floor() as usize + 1) as f64 * 0.16
        }
    };
    let mut prev_z = 0.0_f64;
    for ix in -12..=72 {
        let x = ix as f64 * 0.05;
        let z = floor_z(x);
        for iy in -24..=24 {
            let y = iy as f64 * 0.05;
            stair_pts.extend_from_slice(&[x as f32, y as f32, z as f32, 0.0]);
            if z > prev_z + 0.01 {
                let mut rz = prev_z;
                while rz < z {
                    stair_pts.extend_from_slice(&[x as f32, y as f32, rz as f32, 0.0]);
                    rz += 0.05;
                }
            }
        }
        prev_z = z;
    }
    let mk = |sxy: usize| {
        LocalObstacleMap::new(LocalMapConfig {
            resolution_m: 0.05,
            size_x: sxy,
            size_y: sxy,
            size_z: 60,
            max_ray_range_m: 5.0,
            min_range_m: 0.20,
            inflation_radius_m: 0.25,
            inflate_z_min_m: -0.25,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.15,
        })
        .unwrap()
    };
    let mut m220 = mk(220);
    let mut m224 = mk(224);
    for step in (0..=30).step_by(5) {
        let x = 0.20 + step as f64 * 0.045;
        let z = 0.5 * (floor_z(x + 0.19) + floor_z(x - 0.19)) + 0.35;
        m220.update([x, 0.0, z], &stair_pts);
        m224.update([x, 0.0, z], &stair_pts);
    }
    let meta220 = m220.meta();
    let meta224 = m224.meta();
    let mut inf220 = vec![0u8; meta220.bitmap_bytes];
    let mut meas220 = vec![0u8; meta220.bitmap_bytes];
    let mut inf224 = vec![0u8; meta224.bitmap_bytes];
    let mut meas224 = vec![0u8; meta224.bitmap_bytes];
    m220.pack_inflated(&mut inf220);
    m220.pack_measured(&mut meas220);
    m224.pack_inflated(&mut inf224);
    m224.pack_measured(&mut meas224);
    // Check packed bits of m224 match internal bitsets identically.
    let mut raw_mismatch = 0usize;
    for lz in 0..60 {
        for ly in 0..224 {
            for lx in 0..224 {
                let lin = (lz * 224 + ly) * 224 + lx;
                let p = m224.phys_index(lx, ly, lz);
                let pm = (meas224[lin >> 3] & (1u8 << (lin & 7))) != 0;
                let rm = test_bit(&m224.occupied_bits, p);
                if pm != rm {
                    raw_mismatch += 1;
                }
            }
        }
    }
    assert_eq!(raw_mismatch, 0, "m224 pack_measured diverged from occupied_bits");
    // Check world-coord equivalence between 220 and 224 BEFORE negative overlay.
    let mut pre_meas_diff = 0usize;
    let mut pre_inf_diff = 0usize;
    for iz in -10..=36 {
        let wz = iz as f64 * 0.05 + 0.025;
        for iy in -30..=30 {
            let wy = iy as f64 * 0.05 + 0.025;
            for ix in -20..=80 {
                let wx = ix as f64 * 0.05 + 0.025;
                let (l20, l24) = (
                    m220.world_to_logical(wx, wy, wz).unwrap(),
                    m224.world_to_logical(wx, wy, wz).unwrap(),
                );
                let lin20 = (l20.2 * 220 + l20.1) * 220 + l20.0;
                let lin24 = (l24.2 * 224 + l24.1) * 224 + l24.0;
                let a_m = (meas220[lin20 >> 3] & (1u8 << (lin20 & 7))) != 0;
                let b_m = (meas224[lin24 >> 3] & (1u8 << (lin24 & 7))) != 0;
                let a_i = (inf220[lin20 >> 3] & (1u8 << (lin20 & 7))) != 0;
                let b_i = (inf224[lin24 >> 3] & (1u8 << (lin24 & 7))) != 0;
                if a_m != b_m {
                    pre_meas_diff += 1;
                }
                if a_i != b_i {
                    pre_inf_diff += 1;
                }
            }
        }
    }
    assert_eq!(
        (pre_meas_diff, pre_inf_diff),
        (0, 0),
        "220 vs 224 diverged BEFORE negative overlay: meas={pre_meas_diff} inf={pre_inf_diff}"
    );
    // Verify batched SWAR overlay_points matches scalar overlay on sx=220 (half-byte rows) too.
    let mut inf220_b = inf220.clone();
    let mut meas220_b = meas220.clone();
    let mut inf220_s = inf220.clone();
    let mut meas220_s = meas220.clone();
    let add220_b = m220.overlay_points(&ov_pts, &mut inf220_b, &mut meas220_b);
    let mut add220_s = 0usize;
    for p in &ov_pts {
        add220_s += m220.overlay_points(&[*p], &mut inf220_s, &mut meas220_s);
    }
    assert_eq!(add220_b, add220_s);
    assert_eq!(meas220_b, meas220_s, "sx=220 batched overlay measured mismatch");
    assert_eq!(inf220_b, inf220_s, "sx=220 batched overlay inflated mismatch");

    // Deferred box clear flushes cleanly on next update() and maintains exact inflation invariants.
    let mut dmap = LocalObstacleMap::new(raw_cfg(0.10, 40, 40, 24)).unwrap();
    let wall = [1.05_f32, 0.55, 0.45, 0.0];
    let ghost = [1.05_f32, 0.25, 0.45, 0.0];
    for _ in 0..10 {
        dmap.update([0.0, 0.0, 0.45], &wall);
    }
    dmap.update([0.0, 0.0, 0.45], &ghost);
    assert_eq!(dmap.clear_transient_occupied_box_deferred([0.95, 0.15, 0.35], [1.15, 0.65, 0.55]), 1);
    dmap.update([0.0, 0.0, 0.45], &[]);
    verify_exact_inflation_invariant(&dmap);
    assert!(dmap.is_measured_at(1.05, 0.55, 0.45));
    assert!(!dmap.is_measured_at(1.05, 0.25, 0.45));
    assert_eq!(dmap.clear_occupied_box_deferred([0.95, 0.45, 0.35], [1.15, 0.65, 0.55]), 1);
    dmap.update([0.0, 0.0, 0.45], &[]);
    verify_exact_inflation_invariant(&dmap);
    assert!(!dmap.is_measured_at(1.05, 0.55, 0.45));
}

// With min_hits=2, an isolated 1-voxel glint waits for a 2nd hit while adjacent solid
// voxels confirm immediately on frame 1.
#[test]
fn min_hits_defers_isolated_glint() {
    let mut map = LocalObstacleMap::new(raw_cfg(0.05, 80, 80, 40)).unwrap();
    map.set_min_hits(2);
    // Frame 1: isolated glint at (1.52, 0.02, 0.42) + 2-voxel wall at (1.52, 0.52..0.57, 0.42)
    // + diagonal uphill slope/stair pair above sensor_z at (1.52..1.57, -0.52, 0.62..0.67).
    let frame1 = [
        1.52_f32, 0.02, 0.42, 0.0,
        1.52, 0.52, 0.42, 0.0,
        1.52, 0.57, 0.42, 0.0,
        1.52, -0.52, 0.62, 0.0,
        1.57, -0.52, 0.67, 0.0,
    ];
    map.update([0.0, 0.0, 0.42], &frame1);
    assert!(!map.is_measured_at(1.52, 0.02, 0.42), "isolated 1-hit glint must defer");
    assert!(map.is_measured_at(1.52, 0.52, 0.42), "multi-voxel obstacle must confirm on frame 1");
    assert!(map.is_measured_at(1.52, 0.57, 0.42), "multi-voxel obstacle must confirm on frame 1");
    assert!(map.is_measured_at(1.52, -0.52, 0.62), "diagonal uphill tread must confirm on frame 1");
    assert!(map.is_measured_at(1.57, -0.52, 0.67), "diagonal uphill tread must confirm on frame 1");
    verify_exact_inflation_invariant(&map);

    // Frame 2: same isolated voxel hit a 2nd time confirms immediately.
    let frame2 = [1.52_f32, 0.02, 0.42, 0.0];
    map.update([0.0, 0.0, 0.42], &frame2);
    assert!(map.is_measured_at(1.52, 0.02, 0.42), "2nd hit must confirm isolated voxel");
    verify_exact_inflation_invariant(&map);
}

// Parallel ring eviction must clear deferred 1-hit log_odds on slices with !has_occ && !has_kf.
#[test]
fn parallel_evict_clears_deferred() {
    let cfg = LocalMapConfig {
        min_range_m: 0.10,
        max_ray_range_m: 3.0,
        roll_slide_m: 0.05,
        ..raw_cfg(0.05, 64, 64, 32)
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    map.set_min_hits(2);
    // Vertical ray puts a deferred 1-hit on an upper Z-slice that has zero occ and zero kf.
    let origin = [0.025, 0.025, 0.025];
    let pt = [0.025_f32, 0.025, 0.425, 0.0];
    map.update(origin, &pt);
    let (lx, ly, lz) = map.world_to_logical(0.025, 0.025, 0.425).unwrap();
    let pz = wrap_add(map.ring[2], lz, map.sz);
    let p = map.phys_index(lx, ly, lz);
    assert_eq!(map.z_occ_counts[pz], 0);
    assert!(!map.z_has_kf[pz]);
    assert!(map.log_odds[p] > 0, "expected deferred 1-hit log_odds > 0");

    // Exercise evict_slices_parallel directly (immune to test-runner pool contention).
    let sx = map.sx;
    let px_evict = wrap_add(map.ring[0], lx, sx);
    let sy = map.sy;
    map.evict_slices_parallel(
        true,
        |lo_s, occ_s, kf_s, sat_s, z_base, has_occ, has_kf, shards, occ_dec, kf_dec| {
            for py in 0..sy {
                evict_slice_range(
                    lo_s, occ_s, kf_s, sat_s, py * sx + px_evict, 1, z_base, has_occ, has_kf,
                    true, shards, occ_dec, kf_dec,
                );
            }
        },
    );
    assert_eq!(map.log_odds[p], 0, "parallel eviction leaked deferred 1-hit log_odds");

    // Also verify full roll_axis_x wrap leaves wrapped physical voxel clean.
    map.update(origin, &pt);
    assert!(map.log_odds[p] > 0);
    map.update([origin[0] + 2.0, origin[1], origin[2]], &[]);
    assert_eq!(map.log_odds[p], 0, "roll_axis_x leaked deferred 1-hit log_odds");
    verify_exact_inflation_invariant(&map);
}

// Masked live obstacle extraction preserves uphill/downhill >=10 deg ramp obstacles.
#[test]
fn masked_cols_keep_ramp_obstacles() {
    let cfg = LocalMapConfig {
        min_range_m: 0.10,
        max_ray_range_m: 5.0,
        roll_slide_m: 0.50,
        ..raw_cfg(0.08, 80, 80, 64)
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let origin = [0.0, 0.0, 0.40];
    let mut cloud = Vec::new();
    // Uphill ramp obstacle at x=2.0, z=1.10..1.42 (+1.1 m above ground_z=0.0)
    // and downhill ramp obstacle at x=-2.0, z=-1.30..-0.98 (-1.1 m below ground_z=0.0).
    for k in 0..5 {
        push_pt(&mut cloud, 2.04, 0.04, 1.08 + k as f64 * 0.08);
        push_pt(&mut cloud, -2.04, 0.04, -1.32 + k as f64 * 0.08);
    }
    let meta = map.update(origin, &cloud);
    let mut obs_mask = vec![0u8; meta.bitmap_bytes];
    map.pack_measured(&mut obs_mask);

    let unmasked = map.extract_live_obstacle_columns_masked(0.20, origin, 4.0, 0.0, 0.75, None);
    assert!(unmasked.is_empty(), "flat unmasked band should exclude +-1.2 m ramp obstacles");

    let masked = map.extract_live_obstacle_columns_masked(
        0.20, origin, 4.0, 0.0, 0.75, Some(&obs_mask),
    );
    assert!(masked.iter().any(|c| c[0] > 1.8 && c[2] > 0.9), "missing uphill ramp obstacle: {masked:?}");
    assert!(masked.iter().any(|c| c[0] < -1.8 && c[3] < -0.9), "missing downhill ramp obstacle: {masked:?}");
}

// At large +-500 m coordinates and 8 cm resolution, ingest, lookup, and box-clear agree on exact voxels.
#[test]
fn cell_floor_matches_at_500m() {
    let cfg = LocalMapConfig {
        min_range_m: 0.10,
        max_ray_range_m: 4.0,
        roll_slide_m: 0.40,
        ..raw_cfg(0.08, 64, 64, 32)
    };
    for target_x in [500.0_f64, -500.0_f64] {
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let origin = [target_x - 1.0, 0.04, 0.44];
        let mut cloud = Vec::new();
        push_pt(&mut cloud, target_x, 0.04, 0.44);
        map.update(origin, &cloud);
        assert!(
            map.is_measured_at(target_x, 0.04, 0.44),
            "ingest and world_to_logical disagreed at x={target_x}"
        );
        let cleared = map.clear_occupied_box(
            [target_x, 0.04, 0.44],
            [target_x, 0.04, 0.44],
        );
        assert_eq!(cleared, 1, "clear_occupied_box missed voxel at x={target_x}");
        assert!(!map.is_measured_at(target_x, 0.04, 0.44));
    }
}

// Verify `pack_z_cols_u128` matches `pack_measured`/`pack_known_free` + `build_z_cols_u128`
// bit-for-bit across fast-path widths (200/220/224), generic widths (80), and odd widths (13)
// including after multi-axis ring rolling, while keeping inflation lazy until read.
#[test]
fn pack_z_cols_u128_parity_and_lazy_inflation() {
    use lingtu_nav_geom::scan_grid::build_z_cols_u128;

    let cases = [
        (200usize, 40usize, 32usize, 0.08_f64),
        (220, 32, 24, 0.08),
        (224, 32, 24, 0.08),
        (80, 24, 20, 0.10),
        (13, 7, 12, 0.10),
    ];
    for (sx, sy, sz, res) in cases {
        let cfg = LocalMapConfig {
            resolution_m: res,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            max_ray_range_m: 4.0,
            min_range_m: 0.05,
            inflation_radius_m: 0.20,
            inflate_z_min_m: -0.20,
            inflate_z_max_m: 0.10,
            roll_slide_m: 0.0,
        };
        let mut map = LocalObstacleMap::new(cfg).unwrap();
        let mut cloud = Vec::new();
        for i in 0..30 {
            let fx = -0.45 + (i % 10) as f64 * 0.13;
            let fy = -0.25 + (i / 10) as f64 * 0.21;
            let fz = 0.05 + (i % 5) as f64 * 0.12;
            push_pt(&mut cloud, fx, fy, fz);
        }
        // Add steep downward hits so drop-evidence kf_cols is populated during parity checks.
        push_pt(&mut cloud, 0.35, 0.05, -0.35);
        push_pt(&mut cloud, -0.35, 0.15, -0.35);
        let meta0 = map.update([0.05, 0.05, 0.25], &cloud);
        // Lazy inflation: update() alone must NOT run 2D SWAR disk dilation yet.
        assert_eq!(meta0.inflated_cells, 0, "update() must defer 2D inflation lazily");

        let mut meas_cols = Vec::new();
        let mut kf_cols = Vec::new();
        let mut ref_meas_cols = Vec::new();
        let mut ref_kf_cols = Vec::new();
        let mut meas_buf = vec![0u8; meta0.bitmap_bytes];
        let mut kf_buf = vec![0u8; meta0.bitmap_bytes];

        // Verify parity before rolling AND after multi-axis rolls (non-zero rx, ry, rz).
        for origin in [
            [0.05, 0.05, 0.25],
            [0.05 + 3.0 * res, 0.05 + 2.0 * res, 0.25 + 1.0 * res],
            [0.05 + 11.0 * res, 0.05 - 3.0 * res, 0.25 + 3.0 * res],
            [0.05 - 1.0 * res, 0.05 + 4.0 * res, 0.25 - 1.0 * res],
        ] {
            map.update(origin, &cloud);
            map.pack_z_cols_u128(&mut meas_cols, &mut kf_cols);
            // Neither update() nor pack_z_cols_u128() nor pack_measured() flushes inflation.
            map.pack_measured(&mut meas_buf);
            assert_eq!(
                map.meta().inflated_cells,
                0,
                "pack_z_cols_u128/pack_measured must not trigger 2D inflation"
            );
            map.pack_known_free(&mut kf_buf);
            build_z_cols_u128(&meas_buf, sx, sy, sz, &mut ref_meas_cols);
            build_z_cols_u128(&kf_buf, sx, sy, sz, &mut ref_kf_cols);
            assert_eq!(
                meas_cols, ref_meas_cols,
                "meas_cols parity mismatch for {sx}x{sy}x{sz} ring={:?}",
                map.ring
            );
            assert_eq!(
                kf_cols, ref_kf_cols,
                "kf_cols parity mismatch for {sx}x{sy}x{sz} ring={:?}",
                map.ring
            );
        }

        // First pack_inflated() lazily flushes all accumulated dirty slices accurately.
        let mut inf_buf = vec![0u8; meta0.bitmap_bytes];
        map.pack_inflated(&mut inf_buf);
        assert!(map.meta().inflated_cells > 0, "pack_inflated must flush lazily");
        verify_exact_inflation_invariant(&map);
    }
}

// Verify `hit_z_bounds_m` tracks exact sub-voxel (min_z, max_z) across ring rolls and clearing.
#[test]
fn hit_z_bounds_roll_and_clear() {
    let cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 32,
        size_y: 32,
        size_z: 24,
        max_ray_range_m: 4.0,
        min_range_m: 0.10,
        inflation_radius_m: 0.16,
        inflate_z_min_m: -0.20,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.0,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let mut cloud = Vec::new();
    push_pt(&mut cloud, 0.50, 0.02, 0.015);
    push_pt(&mut cloud, 0.51, 0.02, 0.062);
    let meta = map.update([0.0, 0.0, 0.40], &cloud);
    let lx = ((0.50 - meta.min_xyz[0]) / meta.resolution_m).floor() as usize;
    let ly = ((0.02 - meta.min_xyz[1]) / meta.resolution_m).floor() as usize;
    let lz = ((0.015 - meta.min_xyz[2]) / meta.resolution_m).floor() as usize;
    let (lo, hi) = map.hit_z_bounds_m(lx, ly, lz).expect("occupied voxel must have z bounds");
    assert!((lo - 0.015).abs() < 1e-4 && (hi - 0.062).abs() < 1e-4);
    assert_eq!(map.hit_z_bounds_m(lx, ly, lz + 1), None);

    // Roll origin and re-verify lookup translates ring coordinates accurately.
    let meta2 = map.update([0.24, 0.16, 0.48], &[]);
    let lx2 = ((0.50 - meta2.min_xyz[0]) / meta2.resolution_m).floor() as usize;
    let ly2 = ((0.02 - meta2.min_xyz[1]) / meta2.resolution_m).floor() as usize;
    let lz2 = ((0.015 - meta2.min_xyz[2]) / meta2.resolution_m).floor() as usize;
    let (lo2, hi2) = map.hit_z_bounds_m(lx2, ly2, lz2).expect("rolled voxel retains z bounds");
    assert!((lo2 - 0.015).abs() < 1e-4 && (hi2 - 0.062).abs() < 1e-4);

    // Clearing box removes bounds.
    map.clear_occupied_box([0.40, -0.10, -0.10], [0.60, 0.10, 0.20]);
    assert_eq!(map.hit_z_bounds_m(lx2, ly2, lz2), None);
}

// Upward (+45 deg), shallow grazing, and max-range truncated rays must never write
// drop-evidence `known_free_bits`, while genuine downward drop rays write strictly
// > max_step above their hit endpoint and decay after unrefreshed epochs.
#[test]
fn upward_far_rays_clean_and_drop_decays() {
    let cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 64,
        size_y: 64,
        size_z: 48,
        max_ray_range_m: 3.5,
        min_range_m: 0.15,
        inflation_radius_m: 0.20,
        inflate_z_min_m: -0.20,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.16,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let origin = [0.04, 0.04, 0.84];
    let mut non_drop = Vec::new();
    // +45 deg upward ray toward upper stair/ceiling.
    push_pt(&mut non_drop, 1.54, 0.04, 2.34);
    // Shallow downward grazing ray (-5 deg, uz ~ -0.087 > -sin(10 deg)).
    push_pt(&mut non_drop, 2.54, 0.54, 0.62);
    // Max-range truncated downward ray (r = 6.0 m > max_ray_range_m = 3.5 m).
    push_pt(&mut non_drop, 5.24, -0.54, -2.16);
    // Downward ray dropping only 0.20 m (<= 0.25 m max_step, e.g. legal descending stair).
    push_pt(&mut non_drop, 0.64, -0.04, 0.64);
    let meta = map.update(origin, &non_drop);
    assert_eq!(
        meta.known_free_cells, 0,
        "upward, shallow, truncated, and <=max_step rays must write zero drop known_free"
    );

    // Genuine steep downward ray into a cliff drop (oz=0.84 -> ez=-0.12, drop=0.96 m).
    let mut drop_scan = Vec::new();
    push_pt(&mut drop_scan, 1.24, 0.04, -0.12);
    let meta_drop = map.update(origin, &drop_scan);
    assert!(meta_drop.known_free_cells > 0, "steep cliff drop ray must mark drop known_free");

    // Mid-ray voxel at z=0.44 (> -0.12 + 0.25 = 0.13) must be marked; voxel at z=0.04
    // (<= 0.13, within max_step of hit endpoint) must NOT be marked.
    let mut kf_buf = vec![0u8; meta_drop.bitmap_bytes];
    map.pack_known_free(&mut kf_buf);
    let kf_at = |x: f64, y: f64, z: f64| -> bool {
        let (lx, ly, lz) = map.world_to_logical(x, y, z).unwrap();
        let lin = map.logical_index(lx, ly, lz);
        (kf_buf[lin >> 3] & (1u8 << (lin & 7))) != 0
    };
    assert!(kf_at(0.54, 0.04, 0.44), "voxel > max_step above drop hit must be marked in kf");
    assert!(!kf_at(1.04, 0.04, 0.04), "voxel <= max_step above drop hit must not be marked");

    // Without re-observing the drop, stale known_free_bits decay cleanly after 2 epochs.
    for _ in 0..(2 * DROP_FREE_DECAY_STRIDE) {
        map.update(origin, &non_drop);
    }
    assert_eq!(
        map.meta().known_free_cells,
        0,
        "stale drop known_free must decay to 0 so historical rays cannot poison stairs"
    );
}

// Coarse-bucket dedup keeps the NEAREST endpoint so a farther riser return in the same
// 2x2x2 bucket never pierces/clears the front stair tread edge.
#[test]
fn dedup_nearest_keeps_front_tread() {
    let cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 64,
        size_y: 64,
        size_z: 32,
        max_ray_range_m: 4.5,
        min_range_m: 0.15,
        inflation_radius_m: 0.16,
        inflate_z_min_m: -0.20,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.40,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let origin = [0.04, 0.04, 0.44];
    // Seed front stair tread edge at x=1.00 (lx in even cell of 2x2x2 bucket).
    let tread_pt = [1.00_f32, 0.04, 0.20, 0.0];
    map.update(origin, &tread_pt);
    assert!(map.is_measured_at(1.00, 0.04, 0.20));

    // Build a dense >1500-ray scan triggering coarse dedup, containing BOTH the near tread
    // edge (x=1.00) and a farther riser hit (x=1.08) in the SAME 2x2x2 bucket, then repeat
    // with only filler + riser on a second bucket sharing the same ray line.
    let mut dense = Vec::with_capacity(2000 * 4);
    // Filler points spread around to cross the >1500 unique-ray dedup threshold.
    for iy in -20..=20 {
        for ix in -20..=20 {
            if iy == 0 && ix >= 10 {
                continue;
            }
            push_pt(&mut dense, ix as f64 * 0.09, iy as f64 * 0.09, -0.20);
        }
    }
    // Directly test dedup_rays_by_coarse_bucket selects nearest target in same 2x2x2 bucket.
    let near_t = RayTarget { p: 1, ex: 1.00, ey: 0.04, ez: 0.20, lx: 20, ly: 20, lz: 10 };
    let far_t = RayTarget { p: 2, ex: 1.08, ey: 0.04, ez: 0.20, lx: 21, ly: 20, lz: 10 };
    let mut slots = Vec::new();
    let mut gen = 0u16;
    let mut out = Vec::new();
    let mut dists = Vec::new();
    dedup_rays_by_coarse_bucket(
        origin[0], origin[1], origin[2], &[far_t, near_t], &mut slots, &mut gen, &mut out, &mut dists,
    );
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].p, near_t.p, "coarse bucket dedup must keep nearest endpoint");

    // Also run full dense update with the front tread + behind riser: front tread survives.
    push_pt(&mut dense, 1.08, 0.04, 0.20);
    push_pt(&mut dense, 1.00, 0.04, 0.20);
    for _ in 0..3 {
        map.update(origin, &dense);
    }
    assert!(map.is_measured_at(1.00, 0.04, 0.20), "front stair tread edge must stay occupied");
}

// Slow-moving pedestrian (hit for 2-5 frames = 0.2-0.5 s) blocks immediately on frame 1
// without saturating static L_MAX, so MotionLayer/wake clear removes it cleanly; only
// ~1.0 s (9-10 frames) of static hits locks L_MAX.
#[test]
fn slow_mover_avoids_early_static_lock() {
    let mut map = LocalObstacleMap::new(ground_mode_config()).unwrap();
    let origin = [0.025, 0.025, 0.525];
    let ped = [1.525_f32, 0.025, 0.525, 0.0];

    // Frame 1: immediate obstacle visibility for local safety.
    map.update(origin, &ped);
    assert!(map.is_measured_at(1.525, 0.025, 0.525), "frame 1 must block immediately");
    assert!(map.is_inflated_at(1.525, 0.025, 0.025), "frame 1 must inflate immediately");
    assert!(!map.is_saturated_static_near(1.525, 0.025, 0.525));

    // Frames 2..=5 (0.2-0.5 s, past MotionLayer frame-4 confirmation): still NOT L_MAX.
    for frame in 2..=5 {
        map.update(origin, &ped);
        assert!(
            !map.is_saturated_static_near(1.525, 0.025, 0.525),
            "slow mover must not lock L_MAX static wall at frame {frame}"
        );
    }
    // Transient wake clearing removes the slow mover cleanly before 1.0 s lock-in.
    let cleared = map.clear_transient_occupied_box_deferred([1.40, -0.10, 0.40], [1.65, 0.15, 0.65]);
    assert_eq!(cleared, 1, "transient clear must remove slow mover wake");
    assert!(!map.is_measured_at(1.525, 0.025, 0.525));

    // Genuine static wall observed for 10 frames (~1.0 s) locks L_MAX and resists wake clear.
    let wall = [1.525_f32, 0.525, 0.525, 0.0];
    for _ in 0..10 {
        map.update(origin, &wall);
    }
    assert!(map.is_saturated_static_near(1.525, 0.525, 0.525), "static wall must lock at ~1.0 s");
    assert_eq!(map.clear_transient_occupied_box_deferred([1.40, 0.40, 0.40], [1.65, 0.65, 0.65]), 0);
    assert!(map.is_measured_at(1.525, 0.525, 0.525));
}

// Ghost pruning protects ascending stair treads above scalar `ground_z + 0.14` while still
// pruning floating downhill ghosts below the robot's ground plane.
#[test]
fn prune_ghosts_keeps_stairs_prunes_downhill() {
    let cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 64,
        size_y: 64,
        size_z: 48,
        max_ray_range_m: 4.5,
        min_range_m: 0.15,
        inflation_radius_m: 0.16,
        inflate_z_min_m: -0.20,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.40,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let origin = [0.04, 0.04, 0.44];
    let mut init = Vec::new();
    // Ascending stair tread at z = 0.52 m (well above min_z_world = 0.14 m), 4x5 voxels.
    for ix in 0..4 {
        for iy in -2..=2 {
            push_pt(&mut init, 1.24 + ix as f64 * 0.08, 0.04 + iy as f64 * 0.08, 0.52);
        }
    }
    // Downhill lower floor at z = -0.84 m + floating downhill ghost at z = -0.36 m
    // (below min_z_world = 0.14 m, yet 0.48 m above the local downhill surface).
    for ix in 0..4 {
        for iy in -2..=2 {
            push_pt(&mut init, -1.24 - ix as f64 * 0.08, 0.04 + iy as f64 * 0.08, -0.84);
        }
    }
    push_pt(&mut init, -1.32, 0.04, -0.36);
    map.update(origin, &init);
    assert!(map.is_measured_at(1.32, 0.04, 0.52));
    assert!(map.is_measured_at(-1.32, 0.04, -0.36));

    // 12 scans shoot rays past BOTH the ascending tread (+Z & -X air) and downhill ghost
    // (+-Y neighbor columns without passing through the ghost voxel itself).
    let mut sweep = Vec::new();
    // Rays skimming above and in front of the ascending tread (strictly inside grid).
    push_pt(&mut sweep, 2.20, 0.04, 0.72);
    push_pt(&mut sweep, 1.16, 0.04, 0.52);
    // Rays passing strictly through +-Y neighbors (-1.32, +0.12/-0.04, -0.36) of ghost.
    push_pt(&mut sweep, -2.136, 0.168, -0.84);
    push_pt(&mut sweep, -2.136, -0.088, -0.84);
    for _ in 0..12 {
        map.update(origin, &sweep);
    }
    assert!(
        map.is_measured_at(-1.32, 0.04, -0.36),
        "test setup: downhill ghost must survive side-ray sweep until prune runs"
    );

    let pruned = map.prune_ray_adjacent_ghosts(10, 0.14, 4.5, origin);
    assert!(pruned >= 1, "downhill floating ghost must prune, got {pruned}");
    assert!(
        map.is_measured_at(1.32, 0.04, 0.52),
        "ascending stair tread above min_z_world must never be pruned"
    );
    assert!(
        !map.is_measured_at(-1.32, 0.04, -0.36),
        "floating downhill ghost above lower tread must prune even below scalar min_z_world"
    );
}

// Production 0.08 m voxel grid sampled at 0.10 m columns (Thunder 0.74 m & Go2 0.59 m)
// must emit 100% of ray-cleared columns (including 1x1 XY columns) with finite floor_z,
// and coarser voxels (res > col_res_m) must fall back to column center cells cleanly.
#[test]
fn clear_cols_008m_voxel_010m_grid() {
    let cfg = LocalMapConfig {
        resolution_m: 0.08,
        size_x: 136,
        size_y: 136,
        size_z: 48,
        max_ray_range_m: 5.0,
        min_range_m: 0.20,
        inflation_radius_m: 0.25,
        inflate_z_min_m: -0.25,
        inflate_z_max_m: 0.10,
        roll_slide_m: 0.16,
    };
    let mut map = LocalObstacleMap::new(cfg).unwrap();
    let origin = [0.04, 0.20, 0.52];
    let mut cloud = Vec::new();
    // 1-voxel-thick flat floor at z = 0.02 m (iz = 0, center = 0.04 m).
    for ix in 8..=22 {
        for iy in -2..=7 {
            push_pt(&mut cloud, (ix as f64 + 0.5) * 0.08, (iy as f64 + 0.5) * 0.08, 0.02);
        }
    }
    // Dense back wall at x = 2.44 m sweeping rays across x in [0.80, 1.60), y in [0.00, 0.40).
    for wy_i in 0..=20 {
        let wy = -0.60 + wy_i as f64 * 0.08;
        for wz_i in 0..=22 {
            let wz = 0.12 + wz_i as f64 * 0.08;
            push_pt(&mut cloud, 2.44, wy, wz);
        }
    }
    map.update(origin, &cloud);

    for (label, body_height) in [("thunder", 0.74_f64), ("go2", 0.59_f64)] {
        let cols = map.extract_observed_clear_columns(0.10, origin, 4.0, 0.0, body_height);
        for gx in 8..=15 {
            let wx = (gx as f64 + 0.5) * 0.10;
            for gy in 0..=3 {
                let wy = (gy as f64 + 0.5) * 0.10;
                let col = cols
                    .iter()
                    .find(|c| (c[0] - wx).abs() < 1e-6 && (c[1] - wy).abs() < 1e-6)
                    .unwrap_or_else(|| {
                        panic!(
                            "{label}: missing ray-cleared column ({wx:.2}, {wy:.2}); emitted={}",
                            cols.len()
                        )
                    });
                assert!(
                    col[2].is_finite() && (col[2] - 0.04).abs() < 0.05,
                    "{label}: expected finite floor_z near 0.04 at ({wx:.2}, {wy:.2}), got {}",
                    col[2]
                );
                assert!(col[4] > col[3], "{label}: invalid clear Z span at ({wx:.2}, {wy:.2})");
            }
        }
    }

    // Coarser voxel (res = 0.12 m > col_res_m = 0.10 m) resolves center cell when lx0 > lx1.
    let cfg12 = LocalMapConfig {
        resolution_m: 0.12,
        size_x: 96,
        size_y: 96,
        size_z: 40,
        ..cfg
    };
    let mut map12 = LocalObstacleMap::new(cfg12).unwrap();
    let origin12 = [0.06, 0.20, 0.52];
    let mut cloud12 = Vec::new();
    for ix in 6..=15 {
        for iy in -2..=5 {
            push_pt(&mut cloud12, (ix as f64 + 0.5) * 0.12, (iy as f64 + 0.5) * 0.12, 0.02);
        }
    }
    for wy_i in 0..=20 {
        let wy = -0.60 + wy_i as f64 * 0.08;
        for wz_i in 0..=22 {
            let wz = 0.12 + wz_i as f64 * 0.08;
            push_pt(&mut cloud12, 2.44, wy, wz);
        }
    }
    map12.update(origin12, &cloud12);
    let cols12 = map12.extract_observed_clear_columns(0.10, origin12, 4.0, 0.0, 0.74);
    for gx in 8..=15 {
        let wx = (gx as f64 + 0.5) * 0.10;
        for gy in 0..=3 {
            let wy = (gy as f64 + 0.5) * 0.10;
            let col = cols12
                .iter()
                .find(|c| (c[0] - wx).abs() < 1e-6 && (c[1] - wy).abs() < 1e-6)
                .unwrap_or_else(|| {
                    panic!("res=0.12: missing center-mapped column ({wx:.2}, {wy:.2})")
                });
            assert!(col[2].is_finite() && (col[2] - 0.06).abs() < 0.07);
        }
    }
}

// Dynablox ever-free protection: a pedestrian stopping in a previously-clear aisle stays
// occupied while present but never locks L_MAX, whereas a never-free wall locks L_MAX.
#[test]
fn ever_free_aisle_never_locks_lmax() {
    let mut map = LocalObstacleMap::new(LocalMapConfig {
        resolution_m: 0.05,
        size_x: 128,
        size_y: 128,
        size_z: 48,
        max_ray_range_m: 5.0,
        min_range_m: 0.2,
        inflation_radius_m: 0.20,
        inflate_z_min_m: -0.60,
        inflate_z_max_m: 0.15,
        roll_slide_m: 0.5,
    })
    .unwrap();
    let origin = [0.025, 0.025, 0.525];
    // 6 scans clear aisle at (1.525, 0.025, 0.525) down to L_MIN -> sets ever_free_bits.
    let back_wall = [3.525_f32, 0.025, 0.525, 0.0];
    for _ in 0..6 {
        map.update(origin, &back_wall);
    }
    assert!(map.is_ever_free_at(1.525, 0.025, 0.525));

    // Pedestrian stops in the cleared aisle for 20 scans (~2.0 s) while a fresh side wall
    // (never saturated-free) is observed simultaneously.
    let ped_and_wall = [
        1.525_f32, 0.025, 0.525, 0.0,
        1.525_f32, 1.025, 0.525, 0.0,
    ];
    for _ in 0..20 {
        map.update(origin, &ped_and_wall);
    }
    assert!(
        map.is_measured_at(1.525, 0.025, 0.525),
        "stopped pedestrian must block while present"
    );
    assert!(
        !map.is_saturated_static_near(1.525, 0.025, 0.525),
        "ever-free aisle cell must never lock L_MAX static wall"
    );
    assert!(
        map.is_saturated_static_near(1.525, 1.025, 0.525),
        "never-free side wall must still lock L_MAX"
    );
    // Transient wake clear removes the stopped pedestrian while leaving the L_MAX wall intact.
    let cleared = map.clear_transient_occupied_box_deferred([1.40, -0.10, 0.40], [1.65, 1.15, 0.65]);
    assert_eq!(cleared, 1);
    assert!(!map.is_measured_at(1.525, 0.025, 0.525));
    assert!(map.is_measured_at(1.525, 1.025, 0.525));
}

// STVL/M-detector FOV open-sky decay: clears a departed open-sky pedestrian with zero
// background wall while preserving blind-sector walls, occluded obstacles, and stair treads.
#[test]
fn fov_open_sky_clears_ghost_keeps_blind_and_occluded() {
    let mut map = LocalObstacleMap::new(LocalMapConfig {
        resolution_m: 0.05,
        size_x: 128,
        size_y: 128,
        size_z: 48,
        max_ray_range_m: 6.0,
        min_range_m: 0.2,
        inflation_radius_m: 0.20,
        inflate_z_min_m: -0.60,
        inflate_z_max_m: 0.15,
        roll_slide_m: 0.5,
    })
    .unwrap();
    let origin = [0.025, 0.025, 0.425];
    // Frame 1..3: open-sky ghost at (+2.0, 0.0, 0.72), rear blind-sector wall at (-2.0, 0.0, 0.72),
    // occluded chair at (0.0, +2.5, 0.72), foreground occluder at (0.0, +1.5, 0.72),
    // plus ground hits in +X and +Y active sectors (never in -X blind sector).
    let mut init_pts = Vec::new();
    // Open-sky multi-voxel pedestrian torso (3x3x5, no wall behind +X)
    for dx in -1..=1 {
        for dy in -1..=1 {
            for iz in 0..=4 {
                init_pts.extend_from_slice(&[
                    2.025_f32 + dx as f32 * 0.05,
                    0.025 + dy as f32 * 0.05,
                    0.525 + iz as f32 * 0.05,
                    0.0,
                ]);
            }
        }
    }
    // Blind-sector wall in -X (only visible during setup, later absent from front-only sensor)
    init_pts.extend_from_slice(&[-2.025_f32, 0.025, 0.725, 0.0]);
    // Occluded chair in +Y at z=0.725 (ray passes z=0.605 at y=1.525) behind a vertical pole.
    init_pts.extend_from_slice(&[0.025_f32, 2.525, 0.725, 0.0]);
    for iz in 0..=8 {
        init_pts.extend_from_slice(&[0.025_f32, 1.525, 0.475 + iz as f32 * 0.05, 0.0]);
    }
    // Stair tread patch in +X/+Y (3x3 coplanar slab)
    for ix in 0..=2 {
        for iy in 0..=2 {
            init_pts.extend_from_slice(&[
                1.525 + ix as f32 * 0.05,
                1.525 + iy as f32 * 0.05,
                0.725,
                0.0,
            ]);
        }
    }
    for _ in 0..3 {
        map.update(origin, &init_pts);
    }

    // Next 25 scans: front/right ground points + foreground vertical pole at y=1.525 only;
    // open-sky ghost at (+2.0, 0, 0.72) is gone with NO wall behind it; -X sector has NO rays.
    let mut open_sky_scan = Vec::new();
    open_sky_scan.extend_from_slice(&[2.025_f32, 0.025, 0.025, 0.0]); // ground in +X azimuth
    open_sky_scan.extend_from_slice(&[1.625_f32, 1.625, 0.025, 0.0]); // ground in +X/+Y azimuth
    for iz in 0..=8 {
        open_sky_scan.extend_from_slice(&[0.025_f32, 1.525, 0.475 + iz as f32 * 0.05, 0.0]);
    }
    for _ in 0..25 {
        map.update(origin, &open_sky_scan);
        let _ = map.prune_fov_open_sky_ghosts(14, 0.16, 6.0, origin);
    }

    assert!(
        !map.is_measured_at(2.025, 0.025, 0.725),
        "departed open-sky ghost must dissolve even without background wall"
    );
    assert!(
        !map.is_ever_free_at(2.025, 0.025, 0.725),
        "open-sky decay must return to unknown, never fabricate ray-free evidence"
    );
    assert!(
        map.is_measured_at(-2.025, 0.025, 0.725),
        "blind-sector wall with no returns in its azimuth must stay intact"
    );
    assert!(
        map.is_measured_at(0.025, 2.525, 0.725),
        "obstacle occluded behind closer pole must stay intact"
    );
    assert!(
        map.is_measured_at(1.575, 1.575, 0.725),
        "continuous horizontal stair tread slab must stay intact"
    );
}

