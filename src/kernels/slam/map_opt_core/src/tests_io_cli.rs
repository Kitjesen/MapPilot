use std::ffi::OsString;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use crate::cli::{run_loop_cli, run_pgo_cli};
use crate::cloud_io::{
    read_point_cloud, read_poses, sorted_point_cloud_files, write_pcd_binary, Keyframe,
};
use crate::constraints::{read_constraints, write_pose_graph_constraints_atomic};
use crate::loop_icp::LtMapOptLoopOptions;
use crate::map::{check, files, json_escape, path_is_within, read_patch_bundle_manifest};
use crate::pgo::{LtMapOptEdge, LT_MAP_OPT_KERNEL_L2};
use crate::pipeline::{
    assemble_pose_graph_constraints, generate_loop_constraints_for_map, pgo,
    write_loop_constraints_report,
};
use crate::pose_math::{compose_pose, gravity_preserving_alignment, pose_rpy, pose_with_rpy};
use crate::se3::{LtMapOptPoint, LtMapOptPose};

static TEST_COUNTER: AtomicU64 = AtomicU64::new(0);

fn temp_test_dir(tag: &str) -> PathBuf {
    let id = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "lingtu-rs-map-opt-{tag}-{}-{id}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn identity_info(weight: f64) -> [f64; 21] {
    let mut u = [0.0; 21];
    for idx in [0usize, 6, 11, 15, 18, 20] {
        u[idx] = weight;
    }
    u
}

fn scene_pattern(body_x: f64, amplitude: f32, phase: f32) -> Vec<LtMapOptPoint> {
    let mut pts = Vec::with_capacity(25 * 25 * 3);
    for a in -12..=12 {
        for b in -12..=12 {
            let u = (a as f32) * 0.20;
            let v = (b as f32) * 0.20;
            let noise = amplitude * (0.7 * u + 0.3 * v + phase).sin();
            let bx = body_x as f32;
            pts.push(LtMapOptPoint {
                x: u - bx,
                y: v,
                z: noise,
                intensity: 1.0,
            });
            pts.push(LtMapOptPoint {
                x: u - bx,
                y: -2.2 + noise,
                z: v,
                intensity: 1.0,
            });
            pts.push(LtMapOptPoint {
                x: 2.4 + noise - bx,
                y: u,
                z: v,
                intensity: 1.0,
            });
        }
    }
    pts
}

fn write_closed_map(map_dir: &Path, with_manifest: bool) -> usize {
    fs::create_dir_all(map_dir.join("patches")).unwrap();
    let mut positions = Vec::new();
    for x in 0..=12 {
        positions.push(x as f64);
    }
    for x in (0..=11).rev() {
        positions.push(x as f64);
    }
    let mut poses_txt = String::new();
    for (idx, &pos) in positions.iter().enumerate() {
        let name = format!("{idx}.pcd");
        let est_x = pos + 0.005 * (idx as f64);
        poses_txt.push_str(&format!("{name} {est_x} 0 0 1 0 0 0\n"));
        write_pcd_binary(
            &map_dir.join("patches").join(&name),
            &scene_pattern(pos, 0.006, (idx as f32) * 0.37),
        )
        .unwrap();
    }
    fs::write(map_dir.join("poses.txt"), poses_txt).unwrap();
    write_pcd_binary(&map_dir.join("map.pcd"), &scene_pattern(0.0, 0.0, 0.0)).unwrap();
    if with_manifest {
        fs::write(
            map_dir.join("patch_bundle.manifest"),
            format!(
                "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\n\
                 last_sequence {}\npatch_count {}\n",
                positions.len() - 1,
                positions.len()
            ),
        )
        .unwrap();
    }
    positions.len()
}

#[test]
fn test_cloud_io_binary_ascii_poses_and_truncation() {
    let dir = temp_test_dir("cloud-io");

    // Binary PCD round-trip.
    let bin_path = dir.join("scan.pcd");
    let expected = vec![
        LtMapOptPoint {
            x: 1.25,
            y: -2.5,
            z: 0.75,
            intensity: 42.0,
        },
        LtMapOptPoint {
            x: -3.0,
            y: 4.0,
            z: 5.0,
            intensity: 7.0,
        },
    ];
    write_pcd_binary(&bin_path, &expected).unwrap();
    let read_bin = read_point_cloud(&bin_path).unwrap();
    assert_eq!(read_bin, expected);

    // Truncated binary PCD fails cleanly.
    let trunc_path = dir.join("truncated.pcd");
    {
        let mut f = fs::File::create(&trunc_path).unwrap();
        f.write_all(
            b"VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n\
              TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\n\
              POINTS 2\nDATA binary\n",
        )
        .unwrap();
        for v in [1.0f32, 2.0, 3.0, 4.0] {
            f.write_all(&v.to_le_bytes()).unwrap();
        }
    }
    assert!(read_point_cloud(&trunc_path).is_err());

    // ASCII PCD with reordered fields.
    let ascii_path = dir.join("ascii.pcd");
    fs::write(
        &ascii_path,
        "VERSION 0.7\nFIELDS intensity z x y\nSIZE 4 4 4 4\n\
         TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\n\
         POINTS 2\nDATA ascii\n\
         9.5 3.25 1.5 -2.0\n\
         1.0 -0.5 4.0 5.5\n",
    )
    .unwrap();
    let read_ascii = read_point_cloud(&ascii_path).unwrap();
    assert_eq!(read_ascii.len(), 2);
    assert_eq!(read_ascii[0].x, 1.5);
    assert_eq!(read_ascii[0].y, -2.0);
    assert_eq!(read_ascii[0].z, 3.25);
    assert_eq!(read_ascii[0].intensity, 9.5);
    assert_eq!(read_ascii[1].x, 4.0);

    // Sorted patch listing excludes non-PCD files.
    fs::write(dir.join("notes.txt"), "ignore").unwrap();
    let listed = sorted_point_cloud_files(&dir);
    assert_eq!(listed.len(), 3);
    assert!(listed[0] < listed[1] && listed[1] < listed[2]);

    // Pose reader preserves patch order, comments, and quaternion normalization.
    let poses_path = dir.join("poses.raw.txt");
    fs::write(
        &poses_path,
        "# patch_name x y z qw qx qy qz\n\
         scan_2.pcd 1 2 3 0.8 0.6 0 0\n\
         scan_1.pcd -4 5 6 1 0 0 0\n",
    )
    .unwrap();
    let poses = read_poses(&poses_path).unwrap();
    assert_eq!(poses.len(), 2);
    assert_eq!(poses[0].patch_name, "scan_2.pcd");
    assert_eq!(poses[0].pose.qw, 0.8);
    assert_eq!(poses[0].pose.qx, 0.6);
    assert_eq!(poses[1].patch_name, "scan_1.pcd");

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn test_map_helpers_manifest_and_constraints_roundtrip() {
    let dir = temp_test_dir("map-constraints");
    let map_dir = dir.join("map");
    fs::create_dir_all(map_dir.join("patches")).unwrap();

    let artifacts = files(&map_dir, None);
    assert_eq!(check(&artifacts).code, "map_pcd_missing");

    assert!(path_is_within(&map_dir.join("sub"), &map_dir).unwrap());
    assert!(path_is_within(&map_dir, &map_dir).unwrap());
    assert!(!path_is_within(&dir.join("map_other"), &map_dir).unwrap());
    assert_eq!(json_escape("a\"b\\c\nd"), "a\\\"b\\\\c\\nd");

    // Manifest check.
    let manifest_path = map_dir.join("patch_bundle.manifest");
    assert_eq!(
        read_patch_bundle_manifest(&manifest_path).unwrap_err(),
        "patch_bundle_manifest_missing"
    );
    fs::write(
        &manifest_path,
        "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\n\
         first_sequence 0\nlast_sequence 2\npatch_count 3\n",
    )
    .unwrap();
    let m = read_patch_bundle_manifest(&manifest_path).unwrap();
    assert!(m.complete && m.patch_count == 3 && m.last_sequence == 2);

    // Constraints round-trip.
    let edge = LtMapOptEdge {
        from_index: 0,
        to_index: 2,
        pose_from_to: LtMapOptPose {
            x: 2.0,
            ..LtMapOptPose::identity()
        },
        information_upper: identity_info(10.0),
        robust_kernel: LT_MAP_OPT_KERNEL_L2,
        _pad: 0,
        robust_delta: 0.0,
    };
    let cpath = dir.join("pose_graph.constraints");
    write_pose_graph_constraints_atomic(&cpath, &[edge]).unwrap();
    let parsed = read_constraints(&cpath).unwrap();
    assert_eq!(parsed.len(), 1);
    assert_eq!(parsed[0].from_index, 0);
    assert_eq!(parsed[0].to_index, 2);
    assert_eq!(parsed[0].information_upper[20], 10.0);

    // Pose math parity check.
    let src = pose_with_rpy(
        LtMapOptPose {
            x: 10.0,
            y: 4.0,
            z: 0.7,
            ..LtMapOptPose::identity()
        },
        0.2,
        -0.15,
        0.8,
    );
    let tgt = pose_with_rpy(
        LtMapOptPose {
            x: 9.0,
            y: 3.0,
            z: 0.8,
            ..LtMapOptPose::identity()
        },
        0.22,
        -0.14,
        1.1,
    );
    let align = gravity_preserving_alignment(tgt, src);
    let aligned = compose_pose(align, src);
    assert!((pose_rpy(aligned)[0] - 0.2).abs() < 1e-10);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn test_pgo_and_loop_cli_help_auto_and_shadow_report() {
    let dir = temp_test_dir("cli-e2e");

    // --help exits 0 for both CLIs.
    let mut pgo_help = Vec::new();
    assert_eq!(run_pgo_cli(&[OsString::from("--help")], &mut pgo_help), 0);
    let pgo_help_str = String::from_utf8(pgo_help).unwrap();
    assert!(pgo_help_str.contains("usage: lt_pgo"));

    let mut loop_help = Vec::new();
    let mut loop_err = Vec::new();
    assert_eq!(
        run_loop_cli(&[OsString::from("--help")], &mut loop_help, &mut loop_err),
        0
    );
    assert!(String::from_utf8(loop_help)
        .unwrap()
        .contains("usage: lt_loop_verify"));
    assert!(loop_err.is_empty());

    // Build closed-trajectory fixture and run assembly + lt_pgo + lt_loop_verify.
    let map_dir = dir.join("closed-map");
    let count = write_closed_map(&map_dir, true);

    let assembly = assemble_pose_graph_constraints(
        &files(&map_dir, None),
        &LtMapOptLoopOptions::default(),
    );
    assert!(assembly.ready, "assembly failed: {} {}", assembly.code, assembly.message);
    assert_eq!(assembly.sequential_count, count - 1);
    assert!(assembly.loop_count >= 1);

    // Run lt_pgo --auto-constraints.
    let out_dir = dir.join("optimized-out");
    let mut pgo_stdout = Vec::new();
    let rc = run_pgo_cli(
        &[
            OsString::from("--map"),
            map_dir.as_os_str().to_os_string(),
            OsString::from("--out"),
            out_dir.as_os_str().to_os_string(),
            OsString::from("--auto-constraints"),
        ],
        &mut pgo_stdout,
    );
    let pgo_json = String::from_utf8(pgo_stdout).unwrap();
    assert_eq!(rc, 0, "lt_pgo failed: {pgo_json}");
    assert!(pgo_json.contains("\"ok\":true"));
    assert!(pgo_json.contains("\"performed\":true"));
    assert!(pgo_json.contains("\"code\":\"optimized\""));
    assert!(out_dir.join("map_optimization.json").is_file());
    assert!(out_dir.join("map.pcd").is_file());
    assert!(out_dir.join("poses.txt").is_file());
    assert!(!out_dir.join("pose_graph.constraints").exists());

    // Run lt_loop_verify in shadow mode.
    let report_path = dir.join("loop-audit.json");
    let mut loop_stdout = Vec::new();
    let mut loop_stderr = Vec::new();
    let lrc = run_loop_cli(
        &[
            OsString::from("--map"),
            map_dir.as_os_str().to_os_string(),
            OsString::from("--report"),
            report_path.as_os_str().to_os_string(),
        ],
        &mut loop_stdout,
        &mut loop_stderr,
    );
    let loop_json = String::from_utf8(loop_stdout).unwrap();
    assert_eq!(lrc, 0, "lt_loop_verify failed: {loop_json}");
    assert!(loop_json.contains("\"ok\":true"));
    assert!(loop_json.contains("\"mode\":\"shadow\""));
    assert!(report_path.is_file());
    let report_body = fs::read_to_string(&report_path).unwrap();
    assert!(report_body.contains("\"schema_version\":\"lingtu.loop_constraints.v4\""));

    // Direct library loop verification + atomic report refusal to overwrite existing file.
    let kfs: Vec<Keyframe> = read_poses(&map_dir.join("poses.txt")).unwrap();
    let loop_res = generate_loop_constraints_for_map(
        &files(&map_dir, None),
        &kfs,
        &LtMapOptLoopOptions::default(),
    );
    assert!(loop_res.ok);
    assert!(write_loop_constraints_report(&report_path, &loop_res).is_err());

    // Direct library pgo skip on empty constraints.
    let skip_out = dir.join("skip-out");
    let skip_res = pgo(&files(&map_dir, Some(&skip_out)), Vec::new());
    assert!(skip_res.ok && !skip_res.changed && skip_res.code == "skipped_no_independent_constraints");
    assert!(!skip_out.exists());

    let _ = fs::remove_dir_all(&dir);
}
