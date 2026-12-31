use super::*;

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
    let high_box = lingtu_nav_geom::body::ObbBox {
        center: [0.0, 0.0, 0.04],
        half_size: [0.02, 0.02, 0.02],
    };
    assert!(terrain.hit_bounds_clear_obb(&high_box, [0.025, 0.025, 0.0], 1.0, 0.0, 0.0, &floor_voxel));
    let touching_box = lingtu_nav_geom::body::ObbBox {
        center: [0.0, 0.0, 0.0],
        half_size: [0.02, 0.02, 0.02],
    };
    assert!(!terrain.hit_bounds_clear_obb(&touching_box, [0.0, 0.0, 0.0], 1.0, 0.0, 0.0, &floor_voxel));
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

