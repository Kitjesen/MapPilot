use lingtu_map_io::common::LtMapPointXyz;

use super::*;
use lingtu_map_io::common::{parse_json, LT_MAP_ERR_FORMAT, LT_MAP_ERR_INVALID_ARG};

fn voxel_center(x: i32, y: i32, z: i32, res: f64) -> LtMapPointXyz {
    LtMapPointXyz {
        x: ((x as f64 + 0.5) * res) as f32,
        y: ((y as f64 + 0.5) * res) as f32,
        z: ((z as f64 + 0.5) * res) as f32,
    }
}

fn flat_floor_points(res: f64, hole_half: i32, half_extent: i32) -> Vec<LtMapPointXyz> {
    let mut pts = Vec::new();
    for x in -half_extent..=half_extent {
        for y in -half_extent..=half_extent {
            if x.abs() > hole_half || y.abs() > hole_half {
                pts.push(voxel_center(x, y, -1, res));
            }
        }
    }
    pts
}

fn default_opts(resolution: f64, radius: f64) -> LtMapSurfaceBuildOptions {
    LtMapSurfaceBuildOptions {
        resolution,
        headroom: 0.6,
        radius,
        max_hole_area_m2: 0.25,
        max_slope: 0.6,
    }
}

#[test]
fn flat_hole_completion_and_queries() {
    let pts = flat_floor_points(0.05, 1, 12);
    let raw = SurfaceIndex::build_from_points(&pts, &default_opts(0.05, 0.0)).unwrap();
    let filled = SurfaceIndex::build_from_points(&pts, &default_opts(0.05, 0.2)).unwrap();

    assert_eq!(raw.observed_surfaces(), 616);
    assert_eq!(raw.inferred_surfaces(), 0);
    assert_eq!(filled.observed_surfaces(), 616);
    assert_eq!(filled.inferred_surfaces(), 9);
    assert!(filled.inferred(0, 0, -1, -1));
    assert!(!filled.occupied(0, 0, -1, -1));
    assert!(!filled.inferred(13, 0, -1, -1));
    assert_eq!(filled.height([0.025, 0.025, 0.0], 0.05).unwrap(), Some(0.0));
    assert_eq!(raw.height([0.025, 0.025, 0.0], 0.05).unwrap(), None);
    assert_eq!(filled.below(2, 2, 0), Some(-1));
    assert_eq!(filled.below(2, 2, -1), None);
    assert!(filled.region_occupied(-2, -2, 2, 2, -1, -1));
    assert!(!filled.region_occupied(-1, -1, 1, 1, -1, -1));
    assert_eq!(filled.surfaces(0.6).unwrap().len(), 625);
    assert_eq!(filled.inferred_points().len(), 9);
}

#[test]
fn open_slot_area_and_radius_limits() {
    // Open gap connected to outer boundary must never be filled.
    let mut open_pts = Vec::new();
    for x in -12i32..=12 {
        for y in -12i32..=12 {
            if (x.abs() <= 1 && y <= 1) || (x.abs() <= 1 && y.abs() <= 1) {
                continue;
            }
            open_pts.push(voxel_center(x, y, -1, 0.05));
        }
    }
    let open = SurfaceIndex::build_from_points(&open_pts, &default_opts(0.05, 0.2)).unwrap();
    assert!(!open.inferred(0, 0, -1, -1));

    // Area and radius caps reject oversized holes.
    let flat = flat_floor_points(0.1, 1, 12);
    let area_capped = SurfaceIndex::build_from_points(
        &flat,
        &LtMapSurfaceBuildOptions {
            resolution: 0.1,
            headroom: 0.6,
            radius: 0.3,
            max_hole_area_m2: 0.04,
            max_slope: 0.6,
        },
    )
    .unwrap();
    assert_eq!(area_capped.inferred_surfaces(), 0);

    let radius_capped = SurfaceIndex::build_from_points(
        &flat,
        &LtMapSurfaceBuildOptions {
            resolution: 0.1,
            headroom: 0.6,
            radius: 0.05,
            max_hole_area_m2: 0.16,
            max_slope: 0.6,
        },
    )
    .unwrap();
    assert_eq!(radius_capped.inferred_surfaces(), 0);
}

#[test]
fn multi_level_surfaces_slope_and_step() {
    let mut stacked = flat_floor_points(0.05, 1, 12);
    for x in -12i32..=12 {
        for y in -12i32..=12 {
            if x.abs() > 1 || y.abs() > 1 {
                stacked.push(voxel_center(x, y, 39, 0.05));
            }
        }
    }
    let layers = SurfaceIndex::build_from_points(&stacked, &default_opts(0.05, 0.2)).unwrap();
    assert!(layers.inferred(0, 0, -1, -1));
    assert!(layers.inferred(0, 0, 39, 39));
    assert!(!layers.inferred(0, 0, 10, 30));

    // Sloped ramp crossing multiple Z bins.
    let mut ramp_pts = Vec::new();
    for x in -12i32..=12 {
        for y in -12i32..=12 {
            if x.abs() <= 1 && y.abs() <= 1 {
                continue;
            }
            let z = ((1.0 + 0.3 * (x as f64 + 0.5) * 0.05 + 0.15 * (y as f64 + 0.5) * 0.05)
                / 0.05)
                .floor() as i32;
            ramp_pts.push(voxel_center(x, y, z, 0.05));
        }
    }
    let ramp = SurfaceIndex::build_from_points(&ramp_pts, &default_opts(0.05, 0.2)).unwrap();
    let h = ramp.height([0.025, 0.025, 1.02], 0.06).unwrap();
    assert!(h.is_some() && (h.unwrap() - 1.02).abs() < 0.06);
    assert!(ramp.inferred_surfaces() > 0);

    // Step discontinuity must not be bridged.
    let mut step_pts = Vec::new();
    for x in -10i32..=10 {
        for y in -10i32..=10 {
            if x.abs() <= 1 && y.abs() <= 1 {
                continue;
            }
            step_pts.push(voxel_center(x, y, if x < 0 { -1 } else { 3 }, 0.1));
        }
    }
    let step = SurfaceIndex::build_from_points(&step_pts, &default_opts(0.1, 0.3)).unwrap();
    assert_eq!(step.inferred_surfaces(), 0);
}

#[test]
fn known_free_evidence_coarse_spans_and_headroom() {
    let mut occ = Vec::new();
    for x in -12i32..=12 {
        for y in -12i32..=12 {
            if x.abs() > 1 || y.abs() > 1 {
                occ.push(LtMapSurfaceVoxelSpan { x0: x, y0: y, z0: -1, span: 1 });
                occ.push(LtMapSurfaceVoxelSpan { x0: x, y0: y, z0: 39, span: 1 });
            }
        }
    }
    // Free air above ground does not suppress ground; free voxel at upper floor suppresses only upper floor.
    let free = vec![
        LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 4, span: 1 },
        LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 38, span: 2 }, // aligned coarse span covering z=38,39
    ];
    let idx = SurfaceIndex::build_from_voxels(&occ, &free, &default_opts(0.05, 0.2)).unwrap();
    assert!(idx.inferred(0, 0, -1, -1));
    assert!(!idx.inferred(0, 0, 39, 39));
    assert!(idx.stats().free_rejected > 0);

    // Occupied headroom above (0, 0, -1) blocks inference at lower floor.
    let mut blocked_occ = occ;
    blocked_occ.push(LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 5, span: 1 });
    let blocked =
        SurfaceIndex::build_from_voxels(&blocked_occ, &[], &default_opts(0.05, 0.2)).unwrap();
    assert!(!blocked.inferred(0, 0, -1, -1));

    // Coarse occupied span expands every constituent cell.
    let coarse = SurfaceIndex::build_from_voxels(
        &[LtMapSurfaceVoxelSpan { x0: -2, y0: -2, z0: -2, span: 2 }],
        &[],
        &default_opts(0.1, 0.0),
    )
    .unwrap();
    assert!(coarse.occupied(-2, -2, -2, -2));
    assert!(coarse.occupied(-1, -1, -1, -1));
    assert!(!coarse.occupied(0, 0, -1, -1));
    assert!(coarse.region_occupied(-1, -1, -1, -1, -1, -1));
}

#[test]
fn large_hole_edt_diagonal_threshold() {
    let make_two_floor = |pillar: Option<(i32, i32)>| {
        let mut pts = Vec::new();
        for x in -14i32..=14 {
            for y in -14i32..=14 {
                if x.abs() <= 4 && y.abs() <= 4 && pillar != Some((x, y)) {
                    continue;
                }
                pts.push(voxel_center(x, y, -1, 0.05));
                pts.push(voxel_center(x, y, 119, 0.05));
            }
        }
        pts
    };

    let square = make_two_floor(None);
    let opts = |r: f64| LtMapSurfaceBuildOptions {
        resolution: 0.05,
        headroom: 0.6,
        radius: r,
        max_hole_area_m2: 1.0,
        max_slope: 0.6,
    };
    let full = SurfaceIndex::build_from_points(&square, &opts(0.25)).unwrap();
    assert!(full.inferred(0, 0, -1, -1) && full.inferred(0, 0, 119, 119));
    assert!(!full.inferred(0, 0, 10, 100));
    assert_eq!(full.inferred_surfaces(), 162);

    let tight = SurfaceIndex::build_from_points(&square, &opts(0.23)).unwrap();
    assert!(!tight.inferred(0, 0, -1, -1) && tight.inferred(1, 0, -1, -1));
    assert_eq!(tight.inferred_surfaces(), 160);

    // sqrt(4^2 + 2^2) * 0.05 = 0.2236 <= 0.225; sqrt(4^2 + 3^2) * 0.05 = 0.25 > 0.225.
    let diag_in = SurfaceIndex::build_from_points(&make_two_floor(Some((4, 2))), &opts(0.225))
        .unwrap();
    assert!(diag_in.inferred(0, 0, -1, -1) && diag_in.inferred(0, 0, 119, 119));
    assert_eq!(diag_in.inferred_surfaces(), 160);

    let diag_out =
        SurfaceIndex::build_from_points(&make_two_floor(Some((4, 3))), &opts(0.225)).unwrap();
    assert!(!diag_out.inferred(0, 0, -1, -1) && !diag_out.inferred(0, 0, 119, 119));
    assert_eq!(diag_out.inferred_surfaces(), 158);
}

#[test]
fn binary_roundtrip_and_corrupt_rejection() {
    let pts = flat_floor_points(0.05, 1, 8);
    let original = SurfaceIndex::build_from_points(&pts, &default_opts(0.05, 0.2)).unwrap();
    let bytes = original.encode_binary();
    let decoded = SurfaceIndex::decode_binary(&bytes).unwrap();

    assert_eq!(decoded.stats(), original.stats());
    assert_eq!(decoded.surfaces(0.6).unwrap(), original.surfaces(0.6).unwrap());
    assert_eq!(decoded.inferred_points(), original.inferred_points());
    assert_eq!(
        decoded.height([0.025, 0.025, 0.0], 0.05).unwrap(),
        original.height([0.025, 0.025, 0.0], 0.05).unwrap()
    );
    assert!(decoded.region_occupied(-3, -3, 3, 3, -1, -1));

    // Truncated payload and invalid resolution must fail cleanly.
    assert_eq!(
        SurfaceIndex::decode_binary(&bytes[..16]).unwrap_err().code,
        LT_MAP_ERR_FORMAT
    );
    let mut bad_res = bytes.clone();
    bad_res[..8].copy_from_slice(&(-1.0f64).to_le_bytes());
    assert_eq!(
        SurfaceIndex::decode_binary(&bad_res).unwrap_err().code,
        LT_MAP_ERR_FORMAT
    );
}

#[test]
fn preview_json_output_and_sampling() {
    let mut pts = Vec::new();
    for z in [-1, 19] {
        for x in -5..=5 {
            for y in -5..=5 {
                if x != 0 || y != 0 {
                    pts.push(voxel_center(x, y, z, 0.1));
                }
            }
        }
    }
    let idx = SurfaceIndex::build_from_points(&pts, &default_opts(0.1, 0.2)).unwrap();
    let preview_opts = LtMapSurfacePreviewOptions {
        headroom_m: 0.6,
        radius_m: 0.2,
        max_hole_area_m2: 0.25,
        max_slope: 0.6,
        content_epoch: 42,
        max_points: 100,
    };
    let json = idx
        .preview_json("room\"903", "pcd", "map", &preview_opts)
        .unwrap();
    let parsed = parse_json(&json).unwrap();
    let obj = parsed.as_object("root").unwrap();
    assert_eq!(obj["success"].as_bool("success").unwrap(), true);
    assert_eq!(obj["schema"].as_str("schema").unwrap(), "lingtu.surface_map.v1");
    assert_eq!(obj["map_id"].as_str("map_id").unwrap(), "room\"903");
    assert_eq!(obj["content_epoch"].as_u64("epoch").unwrap(), 42);
    assert_eq!(obj["observed_count"].as_u64("obs").unwrap(), 240);
    assert_eq!(obj["inferred_count"].as_u64("inf").unwrap(), 2);
    assert_eq!(obj["sampled"].as_bool("sampled").unwrap(), true);
    assert_eq!(obj["observed_xyz"].as_array("obs_xyz").unwrap().len(), 300);
    assert_eq!(obj["inferred_xyz"].as_array("inf_xyz").unwrap().len(), 6);
}

#[test]
fn invalid_input_rejection_and_empty_cloud() {
    let bad_res = default_opts(0.0, 0.2);
    assert_eq!(
        SurfaceIndex::build_from_points(&[], &bad_res).unwrap_err().code,
        LT_MAP_ERR_INVALID_ARG
    );
    let mut nan_opts = default_opts(0.1, f64::NAN);
    assert_eq!(
        SurfaceIndex::build_from_points(&[], &nan_opts).unwrap_err().code,
        LT_MAP_ERR_INVALID_ARG
    );
    nan_opts.radius = 0.2;
    nan_opts.max_slope = -0.1;
    assert_eq!(
        SurfaceIndex::build_from_points(&[], &nan_opts).unwrap_err().code,
        LT_MAP_ERR_INVALID_ARG
    );
    assert_eq!(
        SurfaceIndex::build_from_voxels(
            &[LtMapSurfaceVoxelSpan { x0: 0, y0: 0, z0: 0, span: 0 }],
            &[],
            &default_opts(0.1, 0.2),
        )
        .unwrap_err()
        .code,
        LT_MAP_ERR_INVALID_ARG
    );

    // Empty cloud and non-finite points produce a valid empty index.
    let pts = [LtMapPointXyz {
        x: f32::NAN,
        y: f32::INFINITY,
        z: 0.0,
    }];
    let empty = SurfaceIndex::build_from_points(&pts, &default_opts(0.1, 0.2)).unwrap();
    assert_eq!(empty.observed_surfaces(), 0);
    assert_eq!(empty.inferred_surfaces(), 0);
    assert_eq!(empty.height([0.0, 0.0, 0.0], 0.1).unwrap(), None);
    assert!(empty.height([0.0, 0.0, 0.0], -0.1).is_err());
    assert!(empty.surfaces(-0.1).is_err());
    assert!(!empty.region_occupied(5, 5, 1, 1, 0, 1));
}
