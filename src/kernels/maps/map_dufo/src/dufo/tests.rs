use super::bitblock::*;
use super::pcd_io::*;
use super::pipeline::*;
use super::types::*;
use super::*;
use std::fs::{self, File};
use std::io::Write;
use std::path::PathBuf;

fn pt(x: f32, y: f32, z: f32) -> LtMapDufoPointXyzi {
    LtMapDufoPointXyzi {
        x,
        y,
        z,
        intensity: 1.0,
    }
}

fn make_wall_plane(x: f32) -> Vec<LtMapDufoPointXyzi> {
    let mut plane = Vec::new();
    for iy in -20..=20 {
        for iz in -20..=20 {
            plane.push(pt(x, 0.05 * iy as f32, 0.05 * iz as f32));
        }
    }
    plane
}

#[test]
fn test_coordinate_roundtrip_signed_cells() {
    let res = 0.05;
    let origin = to_key(res, 0.0, 0.0, 0.0).unwrap();
    assert_eq!(origin, [DUFO_HALF_MAX_VALUE; 3]);
    for axis in 0..3 {
        for cell in [-81i32, -21, -2, -1, 0, 1, 20, 80] {
            let mut p = [0.025_f32; 3];
            p[axis] = (cell as f32 + 0.5_f32) * 0.05_f32;
            let key = to_key(res, p[0], p[1], p[2]).unwrap();
            let expected = (origin[axis] as i64 + cell as i64) as u32;
            assert_eq!(key[axis], expected);
            let back = to_coord(res, key[0], key[1], key[2]).unwrap();
            assert_eq!(to_key(res, back[0], back[1], back[2]).unwrap(), key);
            assert!((back[axis] - p[axis]).abs() <= 1e-5_f32);
        }
    }
}

#[test]
fn test_bitwise_erode_3x3x3_matches_naive() {
    // Deterministic pseudo-random test across 27 4x4x4 bitboards.
    let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
    let mut next_u64 = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        // Bias towards high density (~90% 1s) so erosion produces mixed 0/1 outputs.
        let a = seed;
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        let b = seed;
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        a | b | seed
    };

    for _ in 0..64 {
        let mut g = [0u64; 27];
        for item in &mut g {
            *item = next_u64();
        }
        let fast = erode_3x3x3_word(&g);
        let mut naive = 0u64;
        for lz in 0i32..4 {
            for ly in 0i32..4 {
                for lx in 0i32..4 {
                    let mut all_set = true;
                    'nbr: for dz in -1..=1 {
                        for dy in -1..=1 {
                            for dx in -1..=1 {
                                let nx = lx + dx;
                                let ny = ly + dy;
                                let nz = lz + dz;
                                let (bx, cx) = if nx < 0 {
                                    (0, 3)
                                } else if nx >= 4 {
                                    (2, 0)
                                } else {
                                    (1, nx)
                                };
                                let (by, cy) = if ny < 0 {
                                    (0, 3)
                                } else if ny >= 4 {
                                    (2, 0)
                                } else {
                                    (1, ny)
                                };
                                let (bz, cz) = if nz < 0 {
                                    (0, 3)
                                } else if nz >= 4 {
                                    (2, 0)
                                } else {
                                    (1, nz)
                                };
                                let word = g[(bz * 9 + by * 3 + bx) as usize];
                                let bit = ((cz << 4) | (cy << 2) | cx) as u32;
                                if (word & (1u64 << bit)) == 0 {
                                    all_set = false;
                                    break 'nbr;
                                }
                            }
                        }
                    }
                    if all_set {
                        let bit = ((lz << 4) | (ly << 2) | lx) as u32;
                        naive |= 1u64 << bit;
                    }
                }
            }
        }
        assert_eq!(fast, naive);
    }
}

#[test]
fn test_static_vs_dynamic_classification() {
    let mut map = DufoMap::with_resolution(0.05, -1.0).unwrap();
    let ghost = pt(2.025, 0.025, 0.025);
    let wall = pt(4.0, 0.0, 0.0);
    let unseen = pt(10.0, 10.0, 10.0);
    let id_pose = LtMapDufoPose::default();

    map.observe(&[ghost, wall], &id_pose, [0.0, 0.0, 0.0]).unwrap();
    let plane = make_wall_plane(4.0);
    for _ in 0..4 {
        map.observe(&plane, &id_pose, [0.0, 0.0, 0.0]).unwrap();
    }

    let mask = map.remove_mask(&[ghost, wall, unseen]);
    assert_eq!(mask, vec![1, 0, 0]);
    assert!(map.seen_free(ghost.x, ghost.y, ghost.z));
    assert!(!map.seen_free(wall.x, wall.y, wall.z));
    assert!(!map.seen_free(unseen.x, unseen.y, unseen.z));
}

#[test]
fn test_max_range_limits_clearing() {
    let ghost = pt(2.025, 0.025, 0.025);
    let wall = pt(4.0, 0.0, 0.0);
    let plane = make_wall_plane(4.0);
    let id_pose = LtMapDufoPose::default();

    // max_range = 1.5 m stops rays before reaching the ghost at x = 2.025 m.
    let mut short_map = DufoMap::with_resolution(0.05, 1.5).unwrap();
    short_map.observe(&plane, &id_pose, [0.0, 0.0, 0.0]).unwrap();
    assert_eq!(short_map.remove_mask(&[ghost, wall]), vec![0, 0]);

    // max_range = 3.0 m clears the ghost at 2.025 m while keeping the wall at 4.0 m.
    let mut mid_map = DufoMap::with_resolution(0.05, 3.0).unwrap();
    mid_map.observe(&plane, &id_pose, [0.0, 0.0, 0.0]).unwrap();
    assert_eq!(mid_map.remove_mask(&[ghost, wall]), vec![1, 0]);
}

#[test]
fn test_keyframe_step_selection() {
    let make_scan = |i: usize, tx: f64, yaw: f64| MatchedScan {
        path: PathBuf::from(format!("s{i}.pcd")),
        name: format!("s{i}.pcd"),
        pose: LtMapDufoPose {
            tx,
            ty: 0.0,
            tz: 0.0,
            qw: (yaw * 0.5).cos(),
            qx: 0.0,
            qy: 0.0,
            qz: (yaw * 0.5).sin(),
        },
    };
    let scans = vec![
        make_scan(0, 0.0, 0.0),
        make_scan(1, 0.1, 0.0),  // skipped: < 0.5m and < 0.25 rad
        make_scan(2, 0.6, 0.0),  // kept: translation >= 0.5m
        make_scan(3, 0.65, 0.4), // kept: rotation >= 0.25 rad
        make_scan(4, 0.7, 0.4),  // kept: always keep last scan
    ];
    let kept = select_keyframes(scans, 0.5);
    let names: Vec<&str> = kept.iter().map(|s| s.name.as_str()).collect();
    assert_eq!(names, vec!["s0.pcd", "s2.pcd", "s3.pcd", "s4.pcd"]);
}

#[test]
fn test_invalid_parameters_and_empty_clouds() {
    assert!(DufoMap::with_resolution(0.0, -1.0).is_err());
    assert!(DufoMap::with_resolution(f64::NAN, -1.0).is_err());
    assert!(DufoMap::new(LtMapDufoConfig {
        resolution_m: 0.05,
        max_range_m: 0.0,
        ..LtMapDufoConfig::default()
    })
    .is_err());

    let mut map = DufoMap::with_resolution(0.05, -1.0).unwrap();
    let id = LtMapDufoPose::default();
    assert!(map.observe(&[], &id, [0.0, 0.0, 0.0]).is_ok());
    assert!(map.remove_mask(&[]).is_empty());
    assert_eq!(map.remove_mask(&[pt(1.0, 0.0, 0.0)]), vec![0]);

    // Non-finite scan point is rejected.
    assert!(map
        .observe(&[pt(f32::NAN, 0.0, 0.0)], &id, [0.0, 0.0, 0.0])
        .is_err());

    // Invalid clean_static_map options fail with exact reason codes.
    let r_nan = clean_static_map(&CleanStaticOptions {
        map_dir: PathBuf::from("nonexistent"),
        voxel_size_m: f64::NAN,
        ..CleanStaticOptions::default()
    });
    assert_eq!(r_nan.stats.success, 0);
    assert_eq!(r_nan.reason_code, "bad_voxel_size");

    let r_conflict = clean_static_map(&CleanStaticOptions {
        map_dir: PathBuf::from("nonexistent"),
        dry_run: true,
        apply_to_map: true,
        ..CleanStaticOptions::default()
    });
    assert_eq!(r_conflict.reason_code, "conflicting_mode");
}

#[test]
fn test_clean_static_map_end_to_end_and_lzf_pcd() {
    let root = std::env::temp_dir().join(format!(
        "lt_dufo_rs_test_{}_{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    let patches = root.join("patches");
    fs::create_dir_all(&patches).unwrap();

    let ghost = pt(2.025, 0.025, 0.025);
    let wall = pt(4.0, 0.0, 0.0);
    let unseen = pt(10.0, 10.0, 10.0);
    write_pcd_xyzi(&root.join("map.pcd"), &[ghost, wall, unseen]).unwrap();
    write_pcd_xyzi(&patches.join("a.pcd"), &[ghost, wall]).unwrap();
    let plane = make_wall_plane(4.0);
    for name in ["b.pcd", "c.pcd", "d.pcd", "e.pcd"] {
        write_pcd_xyzi(&patches.join(name), &plane).unwrap();
    }
    write_pcd_xyzi(&patches.join("unmatched.pcd"), &[unseen]).unwrap();
    fs::write(
        root.join("poses.txt"),
        "a.pcd 0 0 0 1 0 0 0\nb.pcd 0 0 0 1 0 0 0\nc.pcd 0 0 0 1 0 0 0\nd.pcd 0 0 0 1 0 0 0\ne.pcd 0 0 0 1 0 0 0\n",
    )
    .unwrap();
    fs::write(root.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();

    let res = clean_static_map(&CleanStaticOptions {
        map_dir: root.clone(),
        apply_to_map: true,
        overwrite: true,
        ..CleanStaticOptions::default()
    });
    assert_eq!(res.stats.success, 1, "{}", res.message);
    assert_eq!(res.stats.applied, 1);
    assert_eq!(res.stats.source_points, 3);
    assert_eq!(res.stats.kept_points, 2);
    assert_eq!(res.stats.removed_points, 1);
    assert_eq!(res.stats.patch_count, 5);
    assert_eq!(res.stats.unmatched_patch_count, 1);
    assert!(root.join("map.before_clean.pcd").exists());
    assert_eq!(read_pcd_xyzi(&root.join("map.pcd")).unwrap().len(), 2);
    assert!(res.to_json().contains("dufomap."));

    // Verify LZF binary_compressed PCD reading via lingtu_map_io::pcd::lzf_decompress.
    // Construct a 1-point planar binary_compressed PCD using a single LZF literal run.
    let mut raw_planar = Vec::with_capacity(16);
    raw_planar.extend_from_slice(&1.5_f32.to_le_bytes());
    raw_planar.extend_from_slice(&(-2.25_f32).to_le_bytes());
    raw_planar.extend_from_slice(&3.75_f32.to_le_bytes());
    raw_planar.extend_from_slice(&42.0_f32.to_le_bytes());
    let mut lzf_blob = vec![(raw_planar.len() - 1) as u8];
    lzf_blob.extend_from_slice(&raw_planar);
    let lzf_path = root.join("lzf_sample.pcd");
    {
        let mut f = File::create(&lzf_path).unwrap();
        write!(
            f,
            "VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary_compressed\n"
        )
        .unwrap();
        f.write_all(&(lzf_blob.len() as u32).to_le_bytes()).unwrap();
        f.write_all(&(raw_planar.len() as u32).to_le_bytes()).unwrap();
        f.write_all(&lzf_blob).unwrap();
    }
    let decoded = read_pcd_xyzi(&lzf_path).unwrap();
    assert_eq!(
        decoded,
        vec![LtMapDufoPointXyzi {
            x: 1.5,
            y: -2.25,
            z: 3.75,
            intensity: 42.0,
        }]
    );

    let _ = fs::remove_dir_all(&root);
}

// --keyframe-step > 0 skips intermediate patches in DUFOMap, exercising the
// fallback span-loading path so under_floor still evaluates all frames.
#[test]
fn keyframe_step_under_floor_spans() {
    let root = std::env::temp_dir().join(format!(
        "lt_dufo_kf_uf_{}_{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    let patches = root.join("patches");
    fs::create_dir_all(&patches).unwrap();

    let sensor_z = 0.55_f32;
    let mut poses_txt = String::new();
    let mut map_pts = Vec::new();
    // 8 frames spaced by 0.15 m: keyframe_step=0.5 skips frames 1,2,3,5,6 in DUFOMap.
    for k in 0..8usize {
        let tx = k as f64 * 0.15;
        let pose = LtMapDufoPose {
            tx,
            ..LtMapDufoPose::default()
        };
        let xf = PoseTransform::from_pose(&pose);
        let mut local = Vec::new();
        // Dense local floor ring (0.7..3.8 m, 8 cm spacing) at z = 0 in body/world frame.
        for ix in -48..=48 {
            for iy in -48..=48 {
                let x = ix as f32 * 0.08;
                let y = iy as f32 * 0.08;
                let d = x.hypot(y);
                if d > 0.7 && d < 3.8 {
                    local.push(pt(x, y, 0.0));
                }
            }
        }
        // Inject mirror ghost on skipped frame k=2 (ray crosses solid floor at x~2.6 m).
        if k == 2 {
            let e = -12.0_f64.to_radians();
            let len = (sensor_z as f64) / (-e.sin()) + 2.5;
            local.push(pt(
                (len * e.cos()) as f32,
                0.0,
                (sensor_z as f64 + len * e.sin()) as f32,
            ));
        }
        let name = format!("f{k:02}.pcd");
        write_pcd_xyzi(&patches.join(&name), &local).unwrap();
        for p in &local {
            let w = xf.apply_xyz(p.x, p.y, p.z);
            map_pts.push(pt(w[0], w[1], w[2]));
        }
        poses_txt.push_str(&format!("{name} {tx:.4} 0 0 1 0 0 0\n"));
    }
    write_pcd_xyzi(&root.join("map.pcd"), &map_pts).unwrap();
    fs::write(root.join("poses.txt"), poses_txt).unwrap();
    fs::write(
        root.join("scan_origin.txt"),
        format!("lidar_origin_in_patch 0 0 {sensor_z}\n"),
    )
    .unwrap();

    let res_step = clean_static_map(&CleanStaticOptions {
        map_dir: root.clone(),
        keyframe_step_m: 0.5,
        dry_run: true,
        remove_under_floor: true,
        ..CleanStaticOptions::default()
    });
    assert_eq!(res_step.stats.success, 1, "{}", res_step.message);
    assert!(res_step.under_floor.evaluated, "{}", res_step.under_floor.skip_reason);
    assert_eq!(res_step.under_floor.frames, 8);
    assert_eq!(res_step.under_floor.floor_frames, 8);
    assert_eq!(res_step.under_floor.removed, 1);

    // Guard: non-finite sensor_height_m serializes to valid JSON (0.0000, not NaN).
    let mut res_nan = res_step.clone();
    res_nan.under_floor.sensor_height_m = f64::NAN;
    let json = res_nan.to_json();
    assert!(json.contains("\"sensor_height_m\": 0.0000"), "{json}");

    let _ = fs::remove_dir_all(&root);
}
