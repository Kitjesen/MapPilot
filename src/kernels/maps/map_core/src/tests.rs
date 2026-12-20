use std::time::Instant;

use crate::block_grid::{LtMapBlockGridConfig, PersistentBlockGrid};
use crate::common::{self, CloudSlice, LtMapBounds, LtMapPointXyz};
use crate::grids::{self, LtMapGridMeta};
use crate::no_go::{self, LtMapNoGoBox, NoGoRegion};
use crate::pcd;
use crate::rolling_occupancy::{
    self, LtMapRollingOccConfig, LtMapRollingOccFrameParams, RollingOccupancyGrid,
};
use crate::spatial_chunks;
use crate::stairs::{
    self, LtMapStairRecognitionOptions, StairAnnotation, StairPoint,
};
use crate::voxel::{LtMapVoxelConfig, LtMapVoxelFrameParams, VoxelLayer};

#[test]
fn test_no_go_geometry_and_json_roundtrip() {
    let region = LtMapNoGoBox {
        min: [1.0, 1.0, 0.0],
        max: [2.0, 2.0, 2.0],
    };
    assert!(no_go::intersects_aabb(&region, [1.5, 1.5, 0.5], [2.5, 2.5, 1.5]));
    assert!(!no_go::intersects_aabb(&region, [2.1, 1.5, 0.5], [3.0, 2.5, 1.5]));
    assert!(no_go::segment_intersects(&region, [0.0, 1.5, 1.0], [3.0, 1.5, 1.0], [0.0; 3]));
    assert!(!no_go::segment_intersects(&region, [0.0, 0.5, 1.0], [3.0, 0.5, 1.0], [0.0; 3]));
    assert!(no_go::swept_cylinder_intersects(
        &region,
        [0.0, 0.7, 1.0],
        [3.0, 0.7, 1.0],
        0.35,
        0.2,
        0.5
    ));
    assert!(!no_go::swept_cylinder_intersects(
        &region,
        [0.0, 0.5, 1.0],
        [3.0, 0.5, 1.0],
        0.35,
        0.2,
        0.5
    ));
    assert!(!no_go::swept_cylinder_intersects(
        &region,
        [0.0, 1.5, 3.0],
        [3.0, 1.5, 3.0],
        0.35,
        0.2,
        0.5
    ));

    let regions = vec![NoGoRegion {
        id: "glass_wall-1".to_string(),
        min: [1.0, -2.5, 0.0],
        max: [2.0, 2.5, 2.2],
        label: "Lobby \"Glass\"".to_string(),
        kind: "glass".to_string(),
        polygon: Vec::new(),
    }];
    let json = no_go::serialize_no_go_regions_json(&regions);
    let parsed = no_go::parse_no_go_regions_json(&json).expect("parse roundtrip");
    assert_eq!(parsed, regions);
    assert!(no_go::validate_no_go_region("bad id!", "", "no_go", [0.0; 3], [1.0; 3]).is_err());
}

#[test]
fn test_stair_recognition_and_tsv() {
    let mut cloud = Vec::new();
    fn add_surface(cloud: &mut Vec<LtMapPointXyz>, begin: f64, end: f64, z: f64) {
        let mut ix = 0;
        while begin + (ix as f64) * 0.025 <= end + 1e-6 {
            let x = begin + (ix as f64) * 0.025;
            let mut iy = 0;
            while -0.5 + (iy as f64) * 0.025 <= 0.5 + 1e-6 {
                cloud.push(LtMapPointXyz {
                    x: x as f32,
                    y: (-0.5 + (iy as f64) * 0.025) as f32,
                    z: z as f32,
                });
                iy += 1;
            }
            ix += 1;
        }
    }
    add_surface(&mut cloud, -0.6, -0.025, 0.0);
    for step in 0..5 {
        add_surface(
            &mut cloud,
            step as f64 * 0.3,
            step as f64 * 0.3 + 0.275,
            (step + 1) as f64 * 0.15,
        );
        for iz in 0..=6 {
            for iy in -20..=20 {
                cloud.push(LtMapPointXyz {
                    x: step as f32 * 0.3,
                    y: iy as f32 * 0.025,
                    z: step as f32 * 0.15 + iz as f32 * 0.025,
                });
            }
        }
    }
    add_surface(&mut cloud, 1.5, 2.1, 0.9);

    let geom = stairs::recognize_stair_geometry(
        &cloud,
        &LtMapBounds::default(),
        LtMapPointXyz { x: -0.3, y: 0.0, z: 0.0 },
        LtMapPointXyz { x: 1.8, y: 0.0, z: 0.9 },
        &LtMapStairRecognitionOptions::default(),
    );
    assert!(geom.recognized);
    assert_eq!(geom.surfaces.len(), 7);
    assert!((geom.mean_rise_m - 0.15).abs() < 0.01);

    let annot = StairAnnotation {
        id: "s1".to_string(),
        name: "Main Stair".to_string(),
        frame_id: "map".to_string(),
        content_epoch: 1,
        minimum: StairPoint { x: -1.0, y: -1.0, z: -0.1 },
        maximum: StairPoint { x: 3.0, y: 1.0, z: 1.2 },
        lower: StairPoint { x: -0.3, y: 0.0, z: 0.0 },
        upper: StairPoint { x: 1.8, y: 0.0, z: 0.9 },
        geometry: geom,
    };
    let stair_json = stairs::serialize_stair_json(&annot);
    let tsv = format!(
        "stair:s1\tmap\t0\t0\t0\t0\t1\t{{\"schema_version\":\"lingtu.stair.v1\",\"stair\":{stair_json}}}\n"
    );
    let loaded = stairs::parse_stair_tsv(&tsv).expect("parse stair tsv");
    assert_eq!(loaded.len(), 1);
    assert_eq!(loaded[0].id, "s1");
    assert!(loaded[0].geometry.recognized);
    assert_eq!(loaded[0].geometry.surfaces.len(), 7);
}

#[test]
fn test_voxel_and_block_grid_core() {
    let vcfg = LtMapVoxelConfig {
        voxel_size_m: 0.1,
        max_range_m: 5.0,
        min_z_m: -1.0,
        max_z_m: 3.0,
        decay_rate: 0.5,
        prune_below_count: 1.0,
        max_voxels: 10_000,
        column_carving: 1,
        _pad: [0; 7],
    };
    let mut vl = VoxelLayer::new(vcfg).unwrap();
    let pts = [0.01_f32, 0.01, 0.01, 0.02, 0.02, 0.02, 0.15, 0.05, 0.01];
    let cs = CloudSlice {
        point_count: 3,
        layout: common::LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
        interleaved: &pts,
        x: &[],
        y: &[],
        z: &[],
        precise_xyz: None,
    };
    let st = vl.update(&cs, "map", &LtMapVoxelFrameParams::default(), None).unwrap();
    assert_eq!(st.input_voxels, 2);
    assert_eq!(vl.voxel_count(), 2);

    let bcfg = LtMapBlockGridConfig {
        cell_size_m: 0.5,
        block_size: 4,
        hit_log_odds: 1.0,
        miss_log_odds: 1.0,
        min_log_odds: -4.0,
        max_log_odds: 4.0,
        occupied_threshold: 0.6,
        prune_abs_log_odds_below: 0.05,
        max_runtime_cells: 100_000,
        max_runtime_blocks: 10_000,
        max_persisted_cells: 100_000,
    };
    let mut bg = PersistentBlockGrid::new(bcfg).unwrap();
    bg.set_frame("map");
    bg.set_stamp_ns(42);
    let hits = [3.2_f32, 0.1, 0.1];
    let bs = bg.insert_rays(None, Some([0.0, 0.0, 0.0]), &hits, 1, 0.0).unwrap();
    assert_eq!(bs.hit_updates, 1);
    assert!(bs.free_updates >= 5);
    assert!(bg.contains(3.2, 0.1, 0.1));
    assert!(bg.occupancy_probability(0.1, 0.0, 0.0) < 0.5);

    let encoded = bg.encode_binary().unwrap();
    let decoded = PersistentBlockGrid::decode_binary(&encoded, &bcfg).unwrap();
    assert_eq!(decoded.cell_count(), bg.cell_count());
    assert!(decoded.contains(3.2, 0.1, 0.1));
}

#[test]
fn test_rolling_occupancy_and_clear_free() {
    let cfg = LtMapRollingOccConfig {
        size_x: 16,
        size_y: 16,
        size_z: 8,
        roll_margin_x: 4,
        roll_margin_y: 4,
        roll_margin_z: 2,
        resolution_m: 0.25,
        max_ray_range_m: 10.0,
        hit_log_odds: 4.0,
        miss_log_odds: 2.0,
        min_log_odds: -4.0,
        max_log_odds: 4.0,
        occupied_probability: 0.8,
        inflation_radius_m: 0.25,
        inflation_z_up_m: 0.0,
        inflation_z_down_m: 0.0,
        ground_height_m: 0.0,
        local_update_range_x_m: 0.0,
        local_update_range_y_m: 0.0,
        local_update_range_z_m: 0.0,
        decay_after_ns: 100,
        decay_factor: 0.0,
        auto_roll: 0,
        reject_out_of_order: 1,
        _pad: [0; 6],
    };
    let mut occ = RollingOccupancyGrid::new(cfg).unwrap();
    occ.reset("map", 0.0, 0.0, 0.0, 1).unwrap();
    let pts = [1.375_f32, 0.125, 0.125];
    let cs = CloudSlice {
        point_count: 1,
        layout: common::LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
        interleaved: &pts,
        x: &[],
        y: &[],
        z: &[],
        precise_xyz: None,
    };
    let params = LtMapRollingOccFrameParams {
        stamp_ns: 10,
        decay_stamp_ns: 10,
        sensor_origin_x_m: 0.125,
        sensor_origin_y_m: 0.125,
        sensor_origin_z_m: 0.125,
    };
    let st = occ.update(&cs, "map", &params).unwrap();
    assert_eq!(st.hit_updates, 1);
    assert!(st.free_updates >= 4);
    assert!(occ.contains(1.375, 0.125, 0.125));
    assert_eq!(occ.state_at(0.625, 0.125, 0.125), rolling_occupancy::OCCUPANCY_FREE);

    let proj = occ.project_2d(-0.5, 0.5).unwrap();
    assert_eq!(proj.rows, 16);
    assert_eq!(proj.cols, 16);
    assert!(proj.data.contains(&100.0));
    assert!(proj.data.contains(&0.0));
}

#[test]
fn pcd_chunked_file() {
    let path = std::env::temp_dir().join(format!("lingtu-pcd-chunk-{}.pcd", std::process::id()));
    let points: Vec<_> = (0..100_001)
        .map(|i| LtMapPointXyz { x: i as f32 * 0.001, y: -0.0, z: 1.25 })
        .collect();
    for sample in [&points[..], &points[..0]] {
        pcd::write_binary_xyz_pcd_file(&path, sample).unwrap();
        assert!(std::fs::read(&path).unwrap() == pcd::encode_binary_xyz_pcd(sample));
        assert!(pcd::load_pcd_file(&path).unwrap() == sample);
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn test_pcd_grids_and_spatial_chunks() {
    assert_eq!(grids::crc32(b"123456789"), 0xcbf4_3926);
    let occ_meta = LtMapGridMeta {
        rows: 5,
        cols: 5,
        resolution: 0.25,
        origin_x: -1.0,
        origin_y: -2.0,
    };
    let mut grid = vec![0i8; 25];
    grid[0] = 100;
    grid[12] = -1;
    let npz = grids::encode_occupancy_npz(&grid, &occ_meta).unwrap();
    let decoded = grids::decode_occupancy_npz(&npz).unwrap();
    assert_eq!(decoded.meta, occ_meta);
    assert_eq!(decoded.grid, grid);

    let cost = grids::occupancy_to_cost_2d(&grid);
    let (dist, gx, gy) = grids::compute_esdf_2d(&cost, 5, 5, 0.25, 50.0).unwrap();
    assert!(dist[0] < 0.0);
    assert!(dist[24] > 0.0);
    assert_eq!(gx.len(), 25);
    assert_eq!(gy.len(), 25);

    let pts: Vec<LtMapPointXyz> = (0..1000)
        .map(|i| LtMapPointXyz {
            x: -25.0 + (i % 25) as f32 * 3.0,
            y: -20.0 + ((i / 25) % 20) as f32 * 3.0,
            z: 0.5,
        })
        .collect();
    let encoded_pcd = pcd::encode_binary_xyz_pcd(&pts);
    let parsed_pcd = pcd::parse_pcd_bytes(&encoded_pcd).unwrap();
    assert_eq!(parsed_pcd, pts);

    let plan = spatial_chunks::build_spatial_chunk_plan(&pts, 20.0, 500, 12345, 999);
    assert!(plan.should_write);
    assert!(plan.tiles.len() > 1);
    assert_eq!(plan.manifest_bytes.len(), 72 + plan.tiles.len() * 16);
}

#[test]
fn bench_rolling_occ_50k_pcd_100k_and_no_go_swept() {
    let cfg = LtMapRollingOccConfig {
        size_x: 160,
        size_y: 160,
        size_z: 48,
        roll_margin_x: 40,
        roll_margin_y: 40,
        roll_margin_z: 12,
        resolution_m: 0.10,
        max_ray_range_m: 8.0,
        hit_log_odds: 1.7346,
        miss_log_odds: 0.8473,
        min_log_odds: -1.9924,
        max_log_odds: 3.8918,
        occupied_probability: 0.80,
        inflation_radius_m: 0.30,
        inflation_z_up_m: 0.20,
        inflation_z_down_m: 0.20,
        ground_height_m: 0.0,
        local_update_range_x_m: 0.0,
        local_update_range_y_m: 0.0,
        local_update_range_z_m: 0.0,
        decay_after_ns: 0,
        decay_factor: 0.90,
        auto_roll: 0,
        reject_out_of_order: 1,
        _pad: [0; 6],
    };
    let mut occ = RollingOccupancyGrid::new(cfg).unwrap();
    occ.reset("map", 0.0, 0.0, 0.0, 1).unwrap();
    let n_ray = 50_000usize;
    let mut xyz = Vec::with_capacity(n_ray * 3);
    for i in 0..n_ray {
        let az = (i % 1000) as f32 * (std::f32::consts::TAU / 1000.0);
        let el = -0.3 + ((i / 1000) as f32 / 50.0) * 0.6;
        let r = 3.0 + (i % 5) as f32 * 0.8;
        xyz.push(r * el.cos() * az.cos());
        xyz.push(r * el.cos() * az.sin());
        xyz.push(r * el.sin());
    }
    let cs = CloudSlice {
        point_count: n_ray,
        layout: common::LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
        interleaved: &xyz,
        x: &[],
        y: &[],
        z: &[],
        precise_xyz: None,
    };
    let params = LtMapRollingOccFrameParams {
        stamp_ns: 100_000_000,
        decay_stamp_ns: 100_000_000,
        sensor_origin_x_m: 0.0,
        sensor_origin_y_m: 0.0,
        sensor_origin_z_m: 0.0,
    };
    let t0 = Instant::now();
    let st = occ.update(&cs, "map", &params).unwrap();
    let occ_ms = t0.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(st.accepted_points, n_ray);

    let n_pcd = 100_000usize;
    let pcd_pts: Vec<LtMapPointXyz> = (0..n_pcd)
        .map(|i| LtMapPointXyz {
            x: (i % 500) as f32 * 0.05,
            y: ((i / 500) % 200) as f32 * 0.05,
            z: (i % 30) as f32 * 0.04,
        })
        .collect();
    let t1 = Instant::now();
    let encoded = pcd::encode_binary_xyz_pcd(&pcd_pts);
    let encode_ms = t1.elapsed().as_secs_f64() * 1000.0;
    let t2 = Instant::now();
    let parsed = pcd::parse_pcd_bytes(&encoded).unwrap();
    let parse_ms = t2.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(parsed.len(), n_pcd);

    let boxes: Vec<LtMapNoGoBox> = (0..16)
        .map(|i| LtMapNoGoBox {
            min: [2.0 + i as f64 * 3.0, -1.0, 0.0],
            max: [3.0 + i as f64 * 3.0, 1.0, 2.0],
        })
        .collect();
    let t3 = Instant::now();
    let mut hits = 0usize;
    for i in 0..100_000usize {
        let y = -3.0 + (i % 600) as f64 * 0.01;
        if no_go::any_swept_cylinder_intersects(
            &boxes,
            [0.0, y, 0.5],
            [50.0, y, 0.5],
            0.35,
            0.2,
            0.6,
        ) {
            hits += 1;
        }
    }
    let nogo_ms = t3.elapsed().as_secs_f64() * 1000.0;
    assert!(hits > 0);

    println!(
        "[BENCH lingtu_map_core_rs] rolling_occ_50k={:.2}ms (unique_rays={}, free={}, hit={}) | pcd_100k_encode={:.2}ms pcd_100k_parse={:.2}ms | no_go_100kx16_swept={:.2}ms (hits={})",
        occ_ms, st.unique_rays, st.free_updates, st.hit_updates, encode_ms, parse_ms, nogo_ms, hits
    );
}

#[test]
#[ignore]
fn bench_w6_map_core() {
    use std::hint::black_box;
    use crate::dufo::{DufoMap, LtMapDufoConfig, LtMapDufoPointXyzi, LtMapDufoPose};
    use crate::surface::{LtMapSurfaceBuildOptions, SurfaceIndex};

    fn median_us<F: FnMut()>(warmup: usize, samples: usize, inner_iters: usize, mut f: F) -> f64 {
        for _ in 0..warmup {
            f();
        }
        let mut times = Vec::with_capacity(samples);
        for _ in 0..samples {
            let t0 = Instant::now();
            for _ in 0..inner_iters {
                f();
            }
            times.push(t0.elapsed().as_secs_f64() * 1e6 / (inner_iters as f64));
        }
        times.sort_by(|a, b| a.total_cmp(b));
        times[samples / 2]
    }

    const N_SCAN: usize = 20_000;
    let mut xyz = Vec::with_capacity(N_SCAN * 3);
    let mut dufo_pts = Vec::with_capacity(N_SCAN);
    let mut rng = 0xDEAD_BEEF_CAFE_0001u64;
    let mut next_f32 = || -> f32 {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };
    for i in 0..N_SCAN {
        let az = (i % 1000) as f32 * (std::f32::consts::TAU / 1000.0) + next_f32() * 0.004;
        let el = -0.3 + ((i / 1000) as f32 / 20.0) * 0.6;
        let r = 2.0 + (i % 7) as f32 * 0.65 + next_f32() * 0.08;
        let x = r * el.cos() * az.cos();
        let y = r * el.cos() * az.sin();
        let z = 0.35 + r * el.sin();
        xyz.extend_from_slice(&[x, y, z]);
        dufo_pts.push(LtMapDufoPointXyzi {
            x,
            y,
            z,
            intensity: 1.0,
        });
    }
    let cs = CloudSlice {
        point_count: N_SCAN,
        layout: common::LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
        interleaved: &xyz,
        x: &[],
        y: &[],
        z: &[],
        precise_xyz: None,
    };

    // 1. VoxelLayer 20k update with column carving
    let mut vlayer = VoxelLayer::new(LtMapVoxelConfig {
        voxel_size_m: 0.10,
        max_range_m: 12.0,
        min_z_m: -1.0,
        max_z_m: 3.0,
        decay_rate: 0.0,
        prune_below_count: 0.0,
        max_voxels: 200_000,
        column_carving: 1,
        _pad: [0; 7],
    })
    .unwrap();
    let vparams = LtMapVoxelFrameParams {
        stamp_ns: 100_000_000,
        sensor_origin_x_m: 0.0,
        sensor_origin_y_m: 0.0,
        sensor_origin_z_m: 0.35,
        column_carving_min_z_m: -0.5,
        column_carving_max_z_m: 2.5,
        column_carving_z_range_enabled: 1,
        _pad: [0; 7],
    };
    let vox_us = median_us(2, 7, 5, || {
        let st = vlayer.update(black_box(&cs), "map", &vparams, None).unwrap();
        black_box(st.total_voxels);
    });

    // 2. RollingOccupancyGrid 20k update
    let rcfg = LtMapRollingOccConfig {
        size_x: 160,
        size_y: 160,
        size_z: 48,
        roll_margin_x: 40,
        roll_margin_y: 40,
        roll_margin_z: 12,
        resolution_m: 0.10,
        max_ray_range_m: 8.0,
        hit_log_odds: 1.7346,
        miss_log_odds: 0.8473,
        min_log_odds: -1.9924,
        max_log_odds: 3.8918,
        occupied_probability: 0.80,
        inflation_radius_m: 0.30,
        inflation_z_up_m: 0.20,
        inflation_z_down_m: 0.20,
        ground_height_m: 0.0,
        local_update_range_x_m: 0.0,
        local_update_range_y_m: 0.0,
        local_update_range_z_m: 0.0,
        decay_after_ns: 0,
        decay_factor: 0.90,
        auto_roll: 0,
        reject_out_of_order: 0,
        _pad: [0; 6],
    };
    let mut rocc = RollingOccupancyGrid::new(rcfg).unwrap();
    rocc.reset("map", 0.0, 0.0, 0.0, 1).unwrap();
    let rparams = LtMapRollingOccFrameParams {
        stamp_ns: 100_000_000,
        decay_stamp_ns: 100_000_000,
        sensor_origin_x_m: 0.0,
        sensor_origin_y_m: 0.0,
        sensor_origin_z_m: 0.35,
    };
    let rocc_us = median_us(2, 7, 3, || {
        let st = rocc.update(black_box(&cs), "map", &rparams).unwrap();
        black_box(st.free_updates);
    });

    // 3. SurfaceIndex build_from_points on 100k room points
    let mut surf_pts = Vec::with_capacity(100_000);
    for i in 0..100_000usize {
        let x = (i % 250) as f32 * 0.08 - 10.0;
        let y = ((i / 250) % 250) as f32 * 0.08 - 10.0;
        let z = if i % 5 == 0 { ((i % 20) as f32) * 0.1 } else { 0.02 };
        surf_pts.push(LtMapPointXyz { x, y, z });
    }
    let sopt = LtMapSurfaceBuildOptions {
        resolution: 0.20,
        headroom: 0.80,
        radius: 0.30,
        max_hole_area_m2: 1.5,
        max_slope: 0.6,
    };
    let surf_us = median_us(1, 5, 2, || {
        let si = SurfaceIndex::build_from_points(black_box(&surf_pts), &sopt).unwrap();
        black_box(si.stats().observed_surfaces);
    });

    // 4. DufoMap integrate single 20k scan
    let dcfg = LtMapDufoConfig {
        resolution_m: 0.10,
        num_threads: 1,
        ..LtMapDufoConfig::default()
    };
    let mut dufo = DufoMap::new(dcfg).unwrap();
    let dpose = LtMapDufoPose::default();
    let dufo_us = median_us(1, 5, 2, || {
        dufo.observe(black_box(&dufo_pts), &dpose, [0.0, 0.0, 0.35]).unwrap();
        black_box(dufo.seen_free(1.0, 0.0, 0.35));
    });

    println!(
        "[W6_BENCH map_core] voxel_layer_20k={vox_us:.1}us | rolling_occ_20k={rocc_us:.1}us | surface_build_100k={surf_us:.1}us | dufo_integrate_20k={dufo_us:.1}us"
    );
}

// Adversarial moving-robot benchmark for RollingOccupancyGrid with auto_roll and decay enabled.
#[test]
#[ignore]
fn bench_falsify_moving_map_core() {
    use std::hint::black_box;
    use std::time::Instant;

    const N_PTS: usize = 20_000;
    let mut base_rel = Vec::with_capacity(N_PTS);
    let mut rng = 0x1234_5678_9ABC_DEF0u64;
    let mut next_f32 = || -> f32 {
        rng = rng
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((rng >> 40) as f32) / ((1u32 << 24) as f32)
    };
    for i in 0..N_PTS {
        let az = (i as f32) * (std::f32::consts::TAU / 1000.0) + next_f32() * 0.005;
        let el = -0.20 + ((i % 40) as f32 / 40.0) * 0.65;
        let r = 1.2 + (i % 10) as f32 * 0.5 + next_f32() * 0.1;
        let x = r * el.cos() * az.cos();
        let y = r * el.cos() * az.sin();
        let z = (0.35 + r * el.sin()).clamp(0.0, 2.5);
        base_rel.push([x, y, z]);
    }

    let rcfg = LtMapRollingOccConfig {
        size_x: 160,
        size_y: 160,
        size_z: 48,
        roll_margin_x: 40,
        roll_margin_y: 40,
        roll_margin_z: 12,
        resolution_m: 0.10,
        max_ray_range_m: 8.0,
        hit_log_odds: 1.7346,
        miss_log_odds: 0.8473,
        min_log_odds: -1.9924,
        max_log_odds: 3.8918,
        occupied_probability: 0.80,
        inflation_radius_m: 0.30,
        inflation_z_up_m: 0.20,
        inflation_z_down_m: 0.20,
        ground_height_m: 0.0,
        local_update_range_x_m: 0.0,
        local_update_range_y_m: 0.0,
        local_update_range_z_m: 0.0,
        decay_after_ns: 2_000_000_000,
        decay_factor: 0.90,
        auto_roll: 1,
        reject_out_of_order: 0,
        _pad: [0; 6],
    };
    let mut rocc = RollingOccupancyGrid::new(rcfg).unwrap();
    rocc.reset("map", 0.0, 0.0, 0.0, 1).unwrap();
    let mut xyz = vec![0.0f32; N_PTS * 3];
    let mut step = 0usize;
    let mut total_rolls = 0u64;
    let mut last_free = 0usize;

    let mut run_one = || {
        step += 1;
        let rx = step as f32 * 0.25;
        let jitter = ((step % 7) as f32 - 3.0) * 0.08;
        for (i, &[bx, by, bz]) in base_rel.iter().enumerate() {
            xyz[i * 3] = rx + bx + if i % 17 == 0 { jitter } else { 0.0 };
            xyz[i * 3 + 1] = by + if i % 29 == 0 { jitter } else { 0.0 };
            xyz[i * 3 + 2] = bz;
        }
        let cs = CloudSlice {
            point_count: N_PTS,
            layout: common::LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
            interleaved: &xyz,
            x: &[],
            y: &[],
            z: &[],
            precise_xyz: None,
        };
        let rparams = LtMapRollingOccFrameParams {
            stamp_ns: 100_000_000 + step as i64 * 100_000_000,
            decay_stamp_ns: 100_000_000 + step as i64 * 100_000_000,
            sensor_origin_x_m: rx as f64,
            sensor_origin_y_m: 0.0,
            sensor_origin_z_m: 0.35,
        };
        let st = rocc.update(black_box(&cs), "map", &rparams).unwrap();
        if st.rolled != 0 {
            total_rolls += 1;
        }
        last_free = st.free_updates;
        black_box(st.free_updates);
    };

    for _ in 0..2 {
        run_one();
    }
    let mut times = Vec::with_capacity(7);
    for _ in 0..7 {
        let t0 = Instant::now();
        for _ in 0..3 {
            run_one();
        }
        times.push(t0.elapsed().as_secs_f64() * 1e6 / 3.0);
    }
    times.sort_by(|a, b| a.total_cmp(b));
    println!(
        "[FALSIFY_MOVING map_core] moving_rolling_occ_20k={:.1}us | rolls={total_rolls} | last_free_updates={last_free}",
        times[times.len() / 2]
    );
}

// Binary PCD reader streams payloads > 64 KiB across chunks and filters non-finite points.
#[test]
fn pcd_binary_streams_across_multiple_chunks() {
    use std::io::Write;

    let tmp = std::env::temp_dir().join(format!(
        "lingtu_pcd_stream_test_{}.pcd",
        std::process::id()
    ));
    let total_points = 6_000usize; // 6000 * 16 bytes = 96,000 bytes (> 64 KiB chunk)
    let mut bytes = format!(
        "# .PCD v0.7 - Point Cloud Data file format\n\
         VERSION 0.7\n\
         FIELDS x y z intensity\n\
         SIZE 4 4 4 4\n\
         TYPE F F F F\n\
         COUNT 1 1 1 1\n\
         WIDTH {total_points}\n\
         HEIGHT 1\n\
         VIEWPOINT 0 0 0 1 0 0 0\n\
         POINTS {total_points}\n\
         DATA binary\n"
    )
    .into_bytes();
    for i in 0..total_points {
        let x = if i == 4_500 { f32::NAN } else { i as f32 * 0.01 };
        bytes.extend_from_slice(&x.to_le_bytes());
        bytes.extend_from_slice(&(i as f32 * 0.02).to_le_bytes());
        bytes.extend_from_slice(&(i as f32 * 0.005).to_le_bytes());
        bytes.extend_from_slice(&42.0_f32.to_le_bytes());
    }
    let mut f = std::fs::File::create(&tmp).unwrap();
    f.write_all(&bytes).unwrap();
    f.flush().unwrap();

    let pts = pcd::load_pcd_file(&tmp).unwrap();
    let _ = std::fs::remove_file(&tmp);
    assert_eq!(pts.len(), total_points - 1);
    assert!((pts[0].x - 0.0).abs() < 1e-6);
    let last = pts.last().unwrap();
    assert!((last.x - ((total_points - 1) as f32 * 0.01)).abs() < 1e-3);
}

// Codex witnesses: rolling DDA must anchor to world_to_cell_fast and preserve exact corners.
#[test]
fn rolling_occ_dda_anchor_and_exact_corner() {
    use crate::rolling_occupancy::{OCCUPANCY_FREE, OCCUPANCY_UNKNOWN};

    let base_cfg = |res: f64, sx: i32, sy: i32, sz: i32| LtMapRollingOccConfig {
        size_x: sx,
        size_y: sy,
        size_z: sz,
        roll_margin_x: 4,
        roll_margin_y: 4,
        roll_margin_z: 2,
        resolution_m: res,
        max_ray_range_m: 8.0,
        hit_log_odds: 1.7346,
        miss_log_odds: 0.8473,
        min_log_odds: -1.9924,
        max_log_odds: 3.8918,
        occupied_probability: 0.80,
        inflation_radius_m: 0.0,
        inflation_z_up_m: 0.0,
        inflation_z_down_m: 0.0,
        ground_height_m: 0.0,
        local_update_range_x_m: 0.0,
        local_update_range_y_m: 0.0,
        local_update_range_z_m: 0.0,
        decay_after_ns: 0,
        decay_factor: 0.90,
        auto_roll: 0,
        reject_out_of_order: 0,
        _pad: [0; 6],
    };
    fn make_cloud(pts: &[f32]) -> CloudSlice<'_> {
        CloudSlice {
            point_count: pts.len() / 3,
            layout: common::LT_MAP_CLOUD_XYZ_F32_INTERLEAVED,
            interleaved: pts,
            x: &[],
            y: &[],
            z: &[],
            precise_xyz: None,
        }
    }

    // Witness A: res=0.07, interior non-wrapping ray, endpoint=(1.75, 0, 0), sensor=(1.76, 0.14, 0).
    let mut g1 = RollingOccupancyGrid::new(base_cfg(0.07, 80, 40, 16)).unwrap();
    g1.reset("map", 0.0, 0.0, 0.0, 1).unwrap();
    let pts1 = [1.75_f32, 0.0, 0.0];
    let cs1 = make_cloud(&pts1);
    let p1 = LtMapRollingOccFrameParams {
        stamp_ns: 1,
        decay_stamp_ns: 1,
        sensor_origin_x_m: 1.76,
        sensor_origin_y_m: 0.14,
        sensor_origin_z_m: 0.0,
    };
    let s1 = g1.update(&cs1, "map", &p1).unwrap();
    assert_eq!(s1.accepted_points, 1);
    let st1 = |ix: i32, iy: i32| g1.state_at((ix as f64 + 0.5) * 0.07, (iy as f64 + 0.5) * 0.07, 0.035);
    assert_eq!(st1(25, 0), OCCUPANCY_FREE, "(25,0,0) must be carved free");
    assert_eq!(st1(25, 1), OCCUPANCY_FREE, "(25,1,0) must be carved free");
    assert_eq!(st1(24, 1), OCCUPANCY_UNKNOWN, "(24,1,0) must stay unknown");
    assert_eq!(st1(24, 2), OCCUPANCY_UNKNOWN, "(24,2,0) must stay unknown");

    // Witness B: res=0.0625, reverse ray from (0,0,0) to sensor (1.375, 0.125, 0) crosses exact corner.
    let mut g2 = RollingOccupancyGrid::new(base_cfg(0.0625, 64, 32, 16)).unwrap();
    g2.reset("map", 0.0, 0.0, 0.0, 1).unwrap();
    let pts2 = [0.0_f32, 0.0, 0.0];
    let cs2 = make_cloud(&pts2);
    let p2 = LtMapRollingOccFrameParams {
        stamp_ns: 1,
        decay_stamp_ns: 1,
        sensor_origin_x_m: 1.375,
        sensor_origin_y_m: 0.125,
        sensor_origin_z_m: 0.0,
    };
    let s2 = g2.update(&cs2, "map", &p2).unwrap();
    assert_eq!(s2.accepted_points, 1);
    let st2 = |ix: i32, iy: i32| g2.state_at((ix as f64 + 0.5) * 0.0625, (iy as f64 + 0.5) * 0.0625, 0.03125);
    assert_eq!(st2(10, 0), OCCUPANCY_FREE, "(10,0,0) must be carved free");
    assert_eq!(st2(11, 1), OCCUPANCY_FREE, "(11,1,0) must be carved free");
    assert_eq!(st2(11, 0), OCCUPANCY_UNKNOWN, "(11,0,0) must stay unknown at exact corner");
}
