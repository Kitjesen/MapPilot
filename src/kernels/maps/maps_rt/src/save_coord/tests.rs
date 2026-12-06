use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::pcd::{load_pcd_file, write_binary_xyz_pcd_file};
use lingtu_zenoh_bus::generated::messages as msg;
use serde_json::Value;

use crate::store::{atomic_commit_dir, MapStore};

use super::commit::commit_captured_map_inner;
use super::pgo::write_synthetic_manifest;
use super::*;
use lingtu_map_core_rs::pcd::read_pcd_declared_point_count;
use lingtu_map_core_rs::spatial_chunks::{MANIFEST_MAGIC, MANIFEST_VERSION};
use lingtu_map_opt_core::cloud_io::{
    read_poses, write_pcd_binary, write_poses, write_transformed_map_pcd, Keyframe,
};
use lingtu_map_opt_core::se3::{LtMapOptPoint, LtMapOptPose};

static SAVE_TEST_SEQ: AtomicU64 = AtomicU64::new(1);

fn temp_root(tag: &str) -> PathBuf {
    let seq = SAVE_TEST_SEQ.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "lingtu_maps_save_{tag}_{}_{}_{seq}",
        std::process::id(),
        now_unix_ms()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("create test root");
    dir
}

fn assert_no_temp_dirs(root: &Path) {
    let leftovers: Vec<String> = fs::read_dir(root)
        .expect("read store root")
        .flatten()
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|n| {
            n.starts_with(".save_staging_")
                || n.starts_with(".save_backup_")
                || n.starts_with(".save_work_")
        })
        .collect();
    assert!(
        leftovers.is_empty(),
        "leftover temp directories in {}: {:?}",
        root.display(),
        leftovers
    );
}

fn seed_existing_map(store: &MapStore, map_id: &str) -> PathBuf {
    let dir = store.map_path(map_id).unwrap();
    fs::create_dir_all(&dir).unwrap();
    let seed_pts = vec![
        LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 },
        LtMapPointXyz { x: 1.0, y: 0.0, z: 0.5 },
        LtMapPointXyz { x: 0.0, y: 1.0, z: 0.5 },
    ];
    write_binary_xyz_pcd_file(&dir.join("map.pcd"), &seed_pts).unwrap();
    fs::write(dir.join(".content_epoch"), "42\n").unwrap();
    fs::write(
        dir.join("metadata.json"),
        r#"{"frame_id":"map","data_source":"seed","source_profile":"seed"}"#,
    )
    .unwrap();
    fs::write(
        dir.join("no_go.json"),
        r#"{"schema":"lingtu.no_go.v1","regions":[{"id":"z1","min":[0,0,0],"max":[1,1,1],"label":"Keep","kind":"no_go"}]}"#,
    )
    .unwrap();
    fs::write(dir.join("pois.tsv"), "dock\tmap\t1\t2\t0\t1\t0.5\t{}\n").unwrap();
    fs::write(dir.join("stairs.json"), r#"{"stairs":[{"id":"s1"}]}"#).unwrap();
    fs::write(dir.join("semantic_map.bin"), b"SEMANTIC_PAYLOAD_V1").unwrap();
    dir
}

fn dense_scene_patch(body_x: f64, amplitude: f32, phase: f32, with_ghost: bool) -> Vec<LtMapOptPoint> {
    let mut pts = Vec::with_capacity(47 * 47 * 3 + 21 * 21 + 4);
    let bx = body_x as f32;
    for a in -23..=23 {
        for b in -23..=23 {
            let u = (a as f32) * 0.105;
            let v = (b as f32) * 0.105;
            let noise = amplitude * (0.7 * u + 0.3 * v + phase).sin();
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
    // Dense 0.05m wall patch at world x = 2.4 so DUFO rays clear the ghost voxel cleanly.
    for iy in -10..=10 {
        for iz in -10..=10 {
            pts.push(LtMapOptPoint {
                x: 2.4 - bx,
                y: (iy as f32) * 0.05,
                z: (iz as f32) * 0.05,
                intensity: 1.0,
            });
        }
    }
    if with_ghost {
        pts.push(LtMapOptPoint {
            x: 1.225 - bx,
            y: 0.025,
            z: 0.025,
            intensity: 1.0,
        });
    }
    pts
}

fn small_scene_patch(body_x: f64, phase: f32) -> Vec<LtMapOptPoint> {
    let mut pts = Vec::with_capacity(11 * 11 * 3);
    let bx = body_x as f32;
    for a in -5..=5 {
        for b in -5..=5 {
            let u = (a as f32) * 0.3;
            let v = (b as f32) * 0.3;
            let noise = 0.005 * (0.7 * u + 0.3 * v + phase).sin();
            pts.push(LtMapOptPoint { x: u - bx, y: v, z: noise, intensity: 1.0 });
            pts.push(LtMapOptPoint { x: u - bx, y: -2.2 + noise, z: v, intensity: 1.0 });
            pts.push(LtMapOptPoint { x: 2.4 + noise - bx, y: u, z: v, intensity: 1.0 });
        }
    }
    pts
}

// Verifies atomic overwrite preserves annotations and failed commits leave existing map untouched.
#[test]
fn atomic_overwrite_and_rollback() {
    let tmp = temp_root("atomic_rollback");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let existing_dir = seed_existing_map(&store, "site_a");

    let orig_pcd = fs::read(existing_dir.join("map.pcd")).unwrap();
    let orig_epoch = fs::read_to_string(existing_dir.join(".content_epoch")).unwrap();
    let orig_nogo = fs::read_to_string(existing_dir.join("no_go.json")).unwrap();
    let orig_pois = fs::read_to_string(existing_dir.join("pois.tsv")).unwrap();
    let orig_stairs = fs::read_to_string(existing_dir.join("stairs.json")).unwrap();
    let orig_sem = fs::read(existing_dir.join("semantic_map.bin")).unwrap();

    let check_untouched = || {
        assert_eq!(fs::read(existing_dir.join("map.pcd")).unwrap(), orig_pcd);
        assert_eq!(fs::read_to_string(existing_dir.join(".content_epoch")).unwrap(), orig_epoch);
        assert_eq!(fs::read_to_string(existing_dir.join("no_go.json")).unwrap(), orig_nogo);
        assert_eq!(fs::read_to_string(existing_dir.join("pois.tsv")).unwrap(), orig_pois);
        assert_eq!(fs::read_to_string(existing_dir.join("stairs.json")).unwrap(), orig_stairs);
        assert_eq!(fs::read(existing_dir.join("semantic_map.bin")).unwrap(), orig_sem);
        assert_no_temp_dirs(store.root_dir());
    };

    // 1. Corrupt source PCD fails without modifying existing map.
    let bad_cap = tmp.join("cap_bad");
    fs::create_dir_all(&bad_cap).unwrap();
    fs::write(bad_cap.join("map.pcd"), b"not a valid pcd").unwrap();
    assert!(commit_captured_map(&store, "site_a", &bad_cap, &bad_cap.join("map.pcd"), "map").is_err());
    check_untouched();

    // 2. Empty (0-point) PCD fails mid-pipeline without modifying existing map.
    let empty_cap = tmp.join("cap_empty");
    fs::create_dir_all(&empty_cap).unwrap();
    write_binary_xyz_pcd_file(&empty_cap.join("map.pcd"), &[]).unwrap();
    assert!(commit_captured_map(&store, "site_a", &empty_cap, &empty_cap.join("map.pcd"), "map").is_err());
    check_untouched();

    // 3. Corrupt poses.txt fails PGO cleanly without modifying existing map.
    let corrupt_cap = tmp.join("cap_corrupt_poses");
    fs::create_dir_all(corrupt_cap.join("patches")).unwrap();
    write_binary_xyz_pcd_file(
        &corrupt_cap.join("map.pcd"),
        &[LtMapPointXyz { x: 1.0, y: 2.0, z: 0.0 }],
    )
    .unwrap();
    write_pcd_binary(&corrupt_cap.join("patches").join("0.pcd"), &small_scene_patch(0.0, 0.0)).unwrap();
    fs::write(corrupt_cap.join("poses.txt"), "0.pcd nan 0 0 1 0 0 0\n").unwrap();
    assert!(commit_captured_map(&store, "site_a", &corrupt_cap, &corrupt_cap.join("map.pcd"), "map").is_err());
    check_untouched();

    // 4. Direct atomic_commit_dir failure restores backup cleanly when staging rename fails.
    let missing_staging = crate::store::TempDirGuard::new(store.root_dir().join(".save_staging_nonexistent"));
    assert!(atomic_commit_dir(store.root_dir(), "site_a", missing_staging, &existing_dir, true).is_err());
    check_untouched();

    // 5. Valid overwrite commits new map and preserves all existing user annotations.
    let good_cap = tmp.join("cap_good");
    fs::create_dir_all(&good_cap).unwrap();
    let new_pts: Vec<LtMapPointXyz> = (0..64)
        .map(|i| LtMapPointXyz {
            x: (i % 8) as f32 * 0.2,
            y: (i / 8) as f32 * 0.2,
            z: if i % 5 == 0 { 0.6 } else { 0.0 },
        })
        .collect();
    write_binary_xyz_pcd_file(&good_cap.join("map.pcd"), &new_pts).unwrap();
    let (new_epoch, new_count) =
        commit_captured_map(&store, "site_a", &good_cap, &good_cap.join("map.pcd"), "map")
            .expect("valid overwrite commit");
    assert!(new_epoch > 42);
    assert_eq!(new_count, new_pts.len() as u64);
    assert_eq!(fs::read_to_string(existing_dir.join("no_go.json")).unwrap(), orig_nogo);
    assert_eq!(fs::read_to_string(existing_dir.join("pois.tsv")).unwrap(), orig_pois);
    assert_eq!(fs::read_to_string(existing_dir.join("stairs.json")).unwrap(), orig_stairs);
    assert_eq!(fs::read(existing_dir.join("semantic_map.bin")).unwrap(), orig_sem);
    assert!(existing_dir.join("occupancy.npz").is_file());
    assert!(existing_dir.join("esdf.npz").is_file());
    assert!(existing_dir.join("traversability.npz").is_file());
    assert_no_temp_dirs(store.root_dir());

    let _ = fs::remove_dir_all(&tmp);
}

// End-to-end SaveMap commit with closed-loop patches/ + poses.txt verifying PGO, DUFO clean,
// >150k preview.pcd, .chunks/, 2D grids, metadata, content_epoch, and zero leftover temp dirs.
#[test]
fn commit_pgo_dufo_and_artifacts() {
    let tmp = temp_root("pgo_dufo_e2e");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let capture_dir = tmp.join("capture");
    let patches_dir = capture_dir.join("patches");
    fs::create_dir_all(&patches_dir).unwrap();

    let mut positions = Vec::new();
    for x in 0..=12 {
        positions.push(x as f64);
    }
    for x in (0..=11).rev() {
        positions.push(x as f64);
    }
    let mut poses_txt = String::new();
    let mut ts_txt = String::new();
    for (idx, &pos) in positions.iter().enumerate() {
        let name = format!("{idx}.pcd");
        let est_x = pos + 0.005 * (idx as f64);
        poses_txt.push_str(&format!("{name} {est_x} 0 0 1 0 0 0\n"));
        ts_txt.push_str(&format!("{name} {:.9}\n", 1000.0 + idx as f64));
        let patch = dense_scene_patch(pos, 0.006, (idx as f32) * 0.37, idx == 0);
        write_pcd_binary(&patches_dir.join(&name), &patch).unwrap();
    }
    fs::write(capture_dir.join("poses.txt"), &poses_txt).unwrap();
    fs::write(capture_dir.join("keyframes.timestamps.txt"), &ts_txt).unwrap();
    fs::write(capture_dir.join("scan_origin.txt"), "lidar_origin_in_patch 0 0 0\n").unwrap();
    write_pcd_binary(
        &capture_dir.join("map.pcd"),
        &dense_scene_patch(0.0, 0.0, 0.0, true),
    )
    .unwrap();

    let (epoch, committed_pts) = commit_captured_map(
        &store,
        "loop_site",
        &capture_dir,
        &capture_dir.join("map.pcd"),
        "map",
    )
    .expect("commit closed-loop capture");
    assert!(epoch > 0);
    assert!(
        committed_pts > PREVIEW_MAX_POINTS as u64,
        "expected >150k committed points, got {committed_pts}"
    );

    let map_dir = store.map_path("loop_site").unwrap();
    // Raw capture directory must remain pristine.
    assert_eq!(fs::read_to_string(capture_dir.join("poses.txt")).unwrap(), poses_txt);

    // PGO executed and reduced drift on the closed trajectory.
    let opt_report: Value = serde_json::from_str(
        &fs::read_to_string(map_dir.join("map_optimization.json")).unwrap(),
    )
    .unwrap();
    assert_eq!(opt_report["success"], true);
    assert_eq!(opt_report["performed"], true);
    assert_eq!(opt_report["code"], "optimized");
    assert_eq!(opt_report["converged"], true);
    let raw_kfs = read_poses(&capture_dir.join("poses.txt")).unwrap();
    let opt_kfs = read_poses(&map_dir.join("poses.txt")).unwrap();
    assert_eq!(opt_kfs.len(), raw_kfs.len());
    let raw_end_err = raw_kfs.last().unwrap().pose.x.abs();
    let opt_end_err = opt_kfs.last().unwrap().pose.x.abs();
    assert!(
        opt_end_err < raw_end_err,
        "expected PGO to reduce loop drift: raw={raw_end_err}, opt={opt_end_err}"
    );

    // DUFO dynamic cleaning ran after PGO and preserved backup/removed PCDs.
    assert!(map_dir.join("map.before_clean.pcd").is_file());
    assert!(map_dir.join("map.removed.pcd").is_file());
    let preclean_cnt = read_pcd_declared_point_count(&map_dir.join("map.before_clean.pcd")).unwrap();
    assert!(
        committed_pts < preclean_cnt,
        "expected DUFO to remove ghost point: before={preclean_cnt}, after={committed_pts}"
    );

    // Core, preview, spatial chunks, 2D grids, metadata, and epoch all exist & match.
    let pcd_path = map_dir.join("map.pcd");
    assert!(pcd_path.is_file());
    assert!(map_dir.join("preview.pcd").is_file());
    assert_eq!(
        read_pcd_declared_point_count(&map_dir.join("preview.pcd")).unwrap(),
        PREVIEW_MAX_POINTS as u64
    );
    let manifest_bytes = fs::read(map_dir.join(".chunks").join("manifest.bin")).unwrap();
    assert!(manifest_bytes.len() >= 72);
    assert_eq!(&manifest_bytes[0..8], &MANIFEST_MAGIC);
    assert_eq!(u32::from_le_bytes(manifest_bytes[8..12].try_into().unwrap()), MANIFEST_VERSION);
    let stored_size = u64::from_le_bytes(manifest_bytes[16..24].try_into().unwrap());
    let stored_pts = u64::from_le_bytes(manifest_bytes[32..40].try_into().unwrap());
    assert_eq!(stored_size, fs::metadata(&pcd_path).unwrap().len());
    assert_eq!(stored_pts, committed_pts);

    for name in [
        "occupancy.npz",
        "map.pgm",
        "map.yaml",
        "esdf.npz",
        "traversability.npz",
        "trajectory.txt",
        "metadata.json",
        ".content_epoch",
    ] {
        let p = map_dir.join(name);
        assert!(
            fs::metadata(&p).map(|m| m.is_file() && m.len() > 0).unwrap_or(false),
            "missing or empty artifact: {name}"
        );
    }
    let meta: Value =
        serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
            .unwrap();
    assert_eq!(meta["frame_id"], "map");
    assert_eq!(meta["pgo"]["performed"], true);
    assert_eq!(meta["dynamic_clean"]["applied"], true);
    assert!(meta["dynamic_clean"]["removed_points"].as_u64().unwrap() >= 1);
    assert_eq!(
        fs::read_to_string(map_dir.join(".content_epoch")).unwrap().trim(),
        epoch.to_string()
    );
    assert_no_temp_dirs(store.root_dir());

    let _ = fs::remove_dir_all(&tmp);
}

// Verifies non-fatal PGO skips for online ISAM2, <2 patches, no-loop open trajectory, and incomplete manifest.
#[test]
fn pgo_skip_policies() {
    let tmp = temp_root("pgo_skips");
    let store = MapStore::new(tmp.join("store")).unwrap();

    // 1. Online LIO-SAM ISAM2 marker skips redundant PGO and preserves report.
    let isam_cap = tmp.join("cap_isam");
    fs::create_dir_all(isam_cap.join("patches")).unwrap();
    let patch0 = small_scene_patch(0.0, 0.0);
    write_pcd_binary(&isam_cap.join("map.pcd"), &patch0).unwrap();
    write_pcd_binary(&isam_cap.join("patches").join("0.pcd"), &patch0).unwrap();
    fs::write(isam_cap.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
    fs::write(
        isam_cap.join("patch_bundle.manifest"),
        "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\nlast_sequence 0\npatch_count 1\n",
    )
    .unwrap();
    let online_rep = r#"{"schema":"lingtu.map_optimization.v1","backend":"lio_sam_isam2","success":true,"performed":true,"code":"online_graph_snapshot","pose_count":1,"loop_count":1}"#;
    fs::write(isam_cap.join("map_optimization.json"), online_rep).unwrap();
    commit_captured_map(&store, "isam_map", &isam_cap, &isam_cap.join("map.pcd"), "map")
        .expect("online ISAM2 commit");
    let kept_rep: Value = serde_json::from_str(
        &fs::read_to_string(store.map_path("isam_map").unwrap().join("map_optimization.json"))
            .unwrap(),
    )
    .unwrap();
    assert_eq!(kept_rep["backend"], "lio_sam_isam2");

    // Conflicting explicit constraints alongside online ISAM2 fails cleanly.
    fs::write(isam_cap.join("pose_graph.constraints"), "LINGTU_PGO_CONSTRAINTS_V1\n").unwrap();
    assert!(commit_captured_map(&store, "isam_conflict", &isam_cap, &isam_cap.join("map.pcd"), "map").is_err());

    // 2. Single patch (<2) skips PGO cleanly.
    let one_cap = tmp.join("cap_one");
    fs::create_dir_all(one_cap.join("patches")).unwrap();
    write_pcd_binary(&one_cap.join("map.pcd"), &patch0).unwrap();
    write_pcd_binary(&one_cap.join("patches").join("0.pcd"), &patch0).unwrap();
    fs::write(one_cap.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
    commit_captured_map(&store, "one_patch", &one_cap, &one_cap.join("map.pcd"), "map")
        .expect("single patch commit");
    let one_rep: Value = serde_json::from_str(
        &fs::read_to_string(store.map_path("one_patch").unwrap().join("map_optimization.json"))
            .unwrap(),
    )
    .unwrap();
    assert_eq!(one_rep["performed"], false);
    assert_eq!(one_rep["code"], "insufficient_keyframes");

    // 3. Open trajectory with no loop constraints skips PGO cleanly.
    let open_cap = tmp.join("cap_open");
    fs::create_dir_all(open_cap.join("patches")).unwrap();
    write_pcd_binary(&open_cap.join("map.pcd"), &patch0).unwrap();
    let mut open_poses = String::new();
    for idx in 0..3 {
        let x = idx as f64;
        let name = format!("{idx}.pcd");
        open_poses.push_str(&format!("{name} {x} 0 0 1 0 0 0\n"));
        write_pcd_binary(
            &open_cap.join("patches").join(&name),
            &small_scene_patch(x, idx as f32 * 0.2),
        )
        .unwrap();
    }
    fs::write(open_cap.join("poses.txt"), open_poses).unwrap();
    commit_captured_map(&store, "open_traj", &open_cap, &open_cap.join("map.pcd"), "map")
        .expect("open trajectory commit");
    let open_rep: Value = serde_json::from_str(
        &fs::read_to_string(store.map_path("open_traj").unwrap().join("map_optimization.json"))
            .unwrap(),
    )
    .unwrap();
    assert_eq!(open_rep["performed"], false);
    assert!(
        matches!(
            open_rep["code"].as_str(),
            Some("no_verified_loops" | "sequential_chain_incomplete")
        ),
        "unexpected skip code: {open_rep}"
    );

    // 4. Incomplete patch_bundle.manifest skips PGO cleanly.
    let trunc_cap = tmp.join("cap_trunc");
    fs::create_dir_all(trunc_cap.join("patches")).unwrap();
    write_pcd_binary(&trunc_cap.join("map.pcd"), &patch0).unwrap();
    write_pcd_binary(&trunc_cap.join("patches").join("0.pcd"), &patch0).unwrap();
    write_pcd_binary(&trunc_cap.join("patches").join("1.pcd"), &small_scene_patch(1.0, 0.2)).unwrap();
    fs::write(
        trunc_cap.join("poses.txt"),
        "0.pcd 0 0 0 1 0 0 0\n1.pcd 1 0 0 1 0 0 0\n",
    )
    .unwrap();
    fs::write(
        trunc_cap.join("patch_bundle.manifest"),
        "LINGTU_PATCH_BUNDLE_V1\ncomplete 0\ndropped_count 2\nfirst_sequence 2\nlast_sequence 3\npatch_count 2\n",
    )
    .unwrap();
    commit_captured_map(&store, "trunc_map", &trunc_cap, &trunc_cap.join("map.pcd"), "map")
        .expect("truncated manifest commit");
    let trunc_rep: Value = serde_json::from_str(
        &fs::read_to_string(store.map_path("trunc_map").unwrap().join("map_optimization.json"))
            .unwrap(),
    )
    .unwrap();
    assert_eq!(trunc_rep["performed"], false);
    assert_eq!(trunc_rep["code"], "patch_bundle_incomplete");
    assert_no_temp_dirs(store.root_dir());

    let _ = fs::remove_dir_all(&tmp);
}

// Ensures async SaveMap snapshot handling unlocks SaveCoordinator during map commit.
#[test]
fn async_ack_commit_round_trip() {
    let tmp = temp_root("async_ack_commit");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let mut sc = SaveCoordinator::new(store.clone(), SaveCoordinatorConfig::default());
    let saved: Value =
        serde_json::from_str(&sc.save_map_json("req-async-1", "park", true)).unwrap();
    assert_eq!(saved["accepted"], true);
    let job_id = saved["status"]["job_id"].as_str().unwrap().to_owned();
    let req = sc.drain_outbound_requests().pop().unwrap();
    let cap = PathBuf::from(&req.output_path);
    fs::create_dir_all(cap.parent().unwrap()).unwrap();
    write_pcd_binary(&cap, &small_scene_patch(0.0, 0.0)).unwrap();
    let ack = msg::SlamMapSnapshotAck {
        request_id: req.request_id,
        map_id: req.map_id,
        success: true,
        output_path: req.output_path,
        product_session_id: req.product_session_id,
        point_count: 1,
        ..Default::default()
    };
    let work = sc.handle_snapshot_ack_async(&ack).expect("commit work");
    let st_running: Value = serde_json::from_str(&sc.get_status_json(&job_id)).unwrap();
    assert_eq!(st_running["status"]["state"], "RUNNING");
    assert_eq!(st_running["status"]["phase"], "VALIDATE");
    assert_eq!(st_running["status"]["source_saved"], true);
    let mut phases = Vec::new();
    let res = run_commit_work_with_progress(&work, |phase, progress, msg| {
        phases.push(phase.to_owned());
        sc.update_job_phase(&work.job_id, phase, progress, msg);
    });
    assert_eq!(
        phases,
        vec![
            "VALIDATE",
            "OPTIMIZE_SOURCE",
            "PROCESS_SOURCE",
            "BUILD_ARTIFACTS",
            "BUILD_ARTIFACTS",
            "VERIFY",
            "COMMIT",
        ]
    );
    sc.finish_commit_job(&job_id, res).expect("finish commit");
    let st_done: Value = serde_json::from_str(&sc.get_status_json(&job_id)).unwrap();
    assert_eq!(st_done["status"]["state"], "SUCCEEDED");
    assert_eq!(st_done["status"]["phase"], "DONE");
    assert_eq!(st_done["status"]["progress"], 1.0);
    assert!(st_done["status"]["completed_at_ns"].as_u64().unwrap_or(0) > 0);
    assert!(st_done["status"]["source_report"]["optimization"].is_object());
    assert!(st_done["status"]["source_report"]["dynamic_filter"].is_object());
    let _ = fs::remove_dir_all(&tmp);
}

// End-to-end commit_captured_map_inner test: verifies under_floor removes injected
// mirror ghosts while keeping real floor, walls, and pit/overhang returns, and records
// exact counts without skipping in metadata.json and source_report.
#[test]
fn commit_under_floor_e2e() {
    let tmp = temp_root("under_floor_e2e");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let capture_dir = tmp.join("capture");
    let patches_dir = capture_dir.join("patches");
    fs::create_dir_all(&patches_dir).unwrap();

    let sensor_origin = [0.24_f64, 0.0, 0.55];
    let in_pit = |x: f64, y: f64| x > 2.0 && x < 4.5 && y > 0.7 && y < 2.5;
    let in_pit_inner = |x: f64, y: f64| x > 2.25 && x < 4.25 && y > 0.95 && y < 2.25;

    let mut keyframes = Vec::new();
    let mut expected_ghosts = 0usize;
    let mut expected_pit = 0usize;
    let mut expected_walls = 0usize;
    let mut expected_floor = 0usize;

    for idx in 0..7usize {
        let rx = (idx as f64) * 0.5;
        let sx = rx + sensor_origin[0];
        let sz = sensor_origin[2];
        let mut body_pts = Vec::new();

        // 1. Real floor (z = 0) with an open pit cut-out on +y.
        let mut ix = -20i32;
        while ix <= 40 {
            let wx = rx + (ix as f64) * 0.09;
            let mut iy = -46i32;
            while iy <= 34 {
                let wy = (iy as f64) * 0.09;
                if !in_pit(wx, wy) {
                    body_pts.push(LtMapOptPoint {
                        x: (wx - rx) as f32,
                        y: wy as f32,
                        z: 0.0,
                        intensity: 10.0,
                    });
                    expected_floor += 1;
                }
                iy += 1;
            }
            ix += 1;
        }

        // 2. Real static wall at x = -1.8, z in [0.3, 1.5].
        for wy_i in -10..=10 {
            for wz_i in 0..=6 {
                body_pts.push(LtMapOptPoint {
                    x: (-1.8 - rx) as f32,
                    y: (wy_i as f32) * 0.2,
                    z: 0.3 + (wz_i as f32) * 0.2,
                    intensity: 20.0,
                });
                expected_walls += 1;
            }
        }

        // 3. Real below-floor pit + under-overhang returns visible through the pit opening.
        for px_i in 0..=14 {
            let px = 2.2 + (px_i as f64) * 0.15;
            for py_i in 0..=8 {
                let py = 1.6 + (py_i as f64) * 0.15; // reaches y = 2.8 (under floor overhang)
                let pz = -0.55;
                let cross = |z_plane: f64| {
                    let t = (sz - z_plane) / (sz - pz);
                    (sx + t * (px - sx), t * py)
                };
                let (f0x, f0y) = cross(0.0);
                let (f1x, f1y) = cross(-0.10);
                if in_pit_inner(f0x, f0y) && in_pit_inner(f1x, f1y) {
                    body_pts.push(LtMapOptPoint {
                        x: (px - rx) as f32,
                        y: py as f32,
                        z: pz as f32,
                        intensity: 15.0,
                    });
                    expected_pit += 1;
                }
            }
        }

        // 4. Injected mirror ghosts (both grazing -10 deg and steep -22 deg) behind solid -y floor.
        for (el_deg, horiz_dist) in [(10.0_f64, 5.2_f64), (22.0_f64, 2.5_f64)] {
            let slope = el_deg.to_radians().tan();
            for az_deg in [-80.0_f64, -90.0, -100.0] {
                let az = az_deg.to_radians();
                let gx = sx + horiz_dist * az.cos();
                let gy = horiz_dist * az.sin();
                let gz = sz - horiz_dist * slope;
                body_pts.push(LtMapOptPoint {
                    x: (gx - rx) as f32,
                    y: gy as f32,
                    z: gz as f32,
                    intensity: 30.0,
                });
                expected_ghosts += 1;
            }
        }

        let patch_name = format!("patch_{idx:06}.pcd");
        write_pcd_binary(&patches_dir.join(&patch_name), &body_pts).unwrap();
        keyframes.push(Keyframe {
            patch_name,
            pose: LtMapOptPose {
                x: rx,
                ..LtMapOptPose::identity()
            },
        });
    }

    assert!(expected_ghosts == 42);
    assert!(expected_pit >= 50, "expected >= 50 real pit/overhang points, got {expected_pit}");

    write_poses(&capture_dir.join("poses.txt"), &keyframes).unwrap();
    write_transformed_map_pcd(&capture_dir.join("map.pcd"), &patches_dir, &keyframes).unwrap();
    write_synthetic_manifest(&capture_dir, keyframes.len()).unwrap();
    fs::write(
        capture_dir.join("scan_origin.txt"),
        format!(
            "lidar_origin_in_patch {} {} {}\n",
            sensor_origin[0], sensor_origin[1], sensor_origin[2]
        ),
    )
    .unwrap();

    let summary = commit_captured_map_inner(
        &store,
        "hall_e2e",
        &capture_dir,
        &capture_dir.join("map.pcd"),
        "map",
        false,
        |_, _, _| {},
    )
    .expect("commit under_floor e2e bundle");

    let df = &summary.source_report["dynamic_filter"];
    assert_eq!(df["performed"], true);
    assert_eq!(df["success"], true);
    assert_eq!(df["under_floor_evaluated"], true);
    assert!(
        df["under_floor_skip_reason"].is_null(),
        "unexpected skip_reason in source_report: {df}"
    );
    assert_eq!(df["under_floor_removed_points"], expected_ghosts as u64);

    let map_dir = store.map_path("hall_e2e").unwrap();
    let meta: Value =
        serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
            .unwrap();
    let dc = &meta["dynamic_clean"];
    assert_eq!(dc["applied"], true);
    assert_eq!(dc["under_floor_evaluated"], true);
    assert!(
        dc["under_floor_skip_reason"].is_null(),
        "unexpected skip_reason in metadata.json: {dc}"
    );
    assert_eq!(dc["under_floor_removed_points"], expected_ghosts as u64);

    let cleaned = load_pcd_file(&map_dir.join("map.pcd")).unwrap();
    let remaining_ghosts = cleaned
        .iter()
        .filter(|p| p.y < -0.5 && p.z < -0.25)
        .count();
    let kept_pit = cleaned.iter().filter(|p| p.y > 0.7 && p.z < -0.4).count();
    let kept_walls = cleaned.iter().filter(|p| p.z >= 0.25).count();
    let kept_floor = cleaned.iter().filter(|p| p.z.abs() < 0.05).count();
    assert_eq!(remaining_ghosts, 0, "mirror ghosts leaked into published map.pcd");
    assert_eq!(kept_pit, expected_pit, "real below-floor pit/overhang points were clipped");
    assert_eq!(kept_walls, expected_walls, "real wall points were clipped");
    assert_eq!(kept_floor, expected_floor, "real floor points were clipped");
    assert_eq!(
        read_pcd_declared_point_count(&map_dir.join("map.removed.pcd")).unwrap(),
        df["removed_points"].as_u64().unwrap()
    );
    assert_no_temp_dirs(store.root_dir());
    let _ = fs::remove_dir_all(&tmp);
}

// Verifies map/patch mismatch surfaces under_floor_skip_reason in metadata and source_report.
#[test]
fn under_floor_skip_reported() {
    let tmp = temp_root("under_floor_skip");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let capture_dir = tmp.join("capture");
    let patches_dir = capture_dir.join("patches");
    fs::create_dir_all(&patches_dir).unwrap();

    let patch0 = small_scene_patch(0.0, 0.0);
    write_pcd_binary(&patches_dir.join("0.pcd"), &patch0).unwrap();
    let mut diverged_map = patch0.clone();
    diverged_map.push(LtMapOptPoint {
        x: 10.0,
        y: 10.0,
        z: 0.5,
        intensity: 1.0,
    });
    write_pcd_binary(&capture_dir.join("map.pcd"), &diverged_map).unwrap();
    fs::write(capture_dir.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();
    fs::write(
        capture_dir.join("scan_origin.txt"),
        "lidar_origin_in_patch 0 0 0.55\n",
    )
    .unwrap();

    let summary = commit_captured_map_inner(
        &store,
        "skip_site",
        &capture_dir,
        &capture_dir.join("map.pcd"),
        "map",
        false,
        |_, _, _| {},
    )
    .expect("commit diverged bundle");

    let df = &summary.source_report["dynamic_filter"];
    assert_eq!(df["performed"], true);
    assert_eq!(df["under_floor_evaluated"], false);
    assert_eq!(df["under_floor_skip_reason"], "map_patch_mismatch");
    assert_eq!(df["under_floor_removed_points"], 0);

    let map_dir = store.map_path("skip_site").unwrap();
    let meta: Value =
        serde_json::from_str(&fs::read_to_string(map_dir.join("metadata.json")).unwrap())
            .unwrap();
    let dc = &meta["dynamic_clean"];
    assert_eq!(dc["applied"], true);
    assert_eq!(dc["under_floor_evaluated"], false);
    assert_eq!(dc["under_floor_skip_reason"], "map_patch_mismatch");
    assert_eq!(dc["under_floor_removed_points"], 0);
    assert_no_temp_dirs(store.root_dir());
    let _ = fs::remove_dir_all(&tmp);
}

// Large legacy map without preview.pcd gets backfilled once and skipped on repeat calls.
#[test]
fn ensure_preview_pcd_backfills_once() {
    let tmp = std::env::temp_dir().join(format!(
        "lingtu_ensure_preview_{}_{}",
        std::process::id(),
        SAVE_JOB_SEQ.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = fs::remove_dir_all(&tmp);
    fs::create_dir_all(&tmp).unwrap();

    let count = PREVIEW_MAX_POINTS + 500;
    let pts: Vec<LtMapPointXyz> = (0..count)
        .map(|i| LtMapPointXyz {
            x: (i % 400) as f32 * 0.05,
            y: (i / 400) as f32 * 0.05,
            z: 0.1,
        })
        .collect();
    write_binary_xyz_pcd_file(&tmp.join("map.pcd"), &pts).unwrap();
    assert!(!tmp.join("preview.pcd").exists());

    assert_eq!(ensure_preview_pcd(&tmp).unwrap(), true);
    assert!(tmp.join("preview.pcd").is_file());
    let preview_count = read_pcd_declared_point_count(&tmp.join("preview.pcd")).unwrap() as usize;
    assert!(preview_count > 0 && preview_count <= PREVIEW_MAX_POINTS && preview_count < count);
    // Second call sees fresh preview.pcd and skips work.
    assert_eq!(ensure_preview_pcd(&tmp).unwrap(), false);
    let _ = fs::remove_dir_all(&tmp);
}

// Cancelling a running SaveMap commit keeps state RUNNING until finish_commit_job and
// preserves any existing map on disk; dispatch failure fails WAITING_SNAPSHOT immediately.
#[test]
fn cancel_running_preserves_target_and_dispatch_fail_marks_failed() {
    let tmp = temp_root("cancel_and_dispatch_fail");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let existing_dir = tmp.join("store").join("site");
    fs::create_dir_all(&existing_dir).unwrap();
    let sentinel = [LtMapPointXyz { x: 9.0, y: 8.0, z: 7.0 }];
    write_binary_xyz_pcd_file(&existing_dir.join("map.pcd"), &sentinel).unwrap();

    let mut coord = SaveCoordinator::new(store.clone(), SaveCoordinatorConfig::default());

    // 1. Outbound snapshot publish failure fails the WAITING_SNAPSHOT job cleanly.
    let r1: Value =
        serde_json::from_str(&coord.save_map_json("req-fail", "site", true)).unwrap();
    let j1 = r1["status"]["job_id"].as_str().unwrap().to_owned();
    let outbound = coord.drain_outbound_requests();
    assert_eq!(outbound.len(), 1);
    coord.fail_outbound_request(&outbound[0].request_id, "zenoh publish down");
    let s1: Value = serde_json::from_str(&coord.get_status_json(&j1)).unwrap();
    assert_eq!(s1["status"]["state"], "FAILED");
    assert_eq!(s1["status"]["reason_code"], "snapshot_dispatch_failed");

    // 2. Cancelling while RUNNING keeps job RUNNING until finish_commit_job, then transitions
    //    to CANCELLED without overwriting existing map on disk.
    let r2: Value =
        serde_json::from_str(&coord.save_map_json("req-cancel", "site", true)).unwrap();
    let j2 = r2["status"]["job_id"].as_str().unwrap().to_owned();
    let outbound2 = coord.drain_outbound_requests();
    let capture_pcd = PathBuf::from(r2["status"]["capture_dir"].as_str().unwrap()).join("map.pcd");
    write_binary_xyz_pcd_file(
        &capture_pcd,
        &[LtMapPointXyz { x: 1.0, y: 2.0, z: 0.5 }],
    )
    .unwrap();
    let work = coord
        .handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
            request_id: outbound2[0].request_id.clone(),
            map_id: "site".into(),
            product_session_id: "persistent".into(),
            output_path: capture_pcd.to_string_lossy().into_owned(),
            success: true,
            frame_id: "map".into(),
            point_count: 1,
            ..Default::default()
        })
        .expect("SaveCommitWork");

    let cancel_resp: Value = serde_json::from_str(&coord.cancel_save_map_json(&j2)).unwrap();
    assert_eq!(cancel_resp["accepted"], true);
    assert_eq!(cancel_resp["status"]["state"], "RUNNING");
    assert_eq!(cancel_resp["status"]["message"], "cancelling");
    assert!(work.cancel.load(Ordering::SeqCst));

    let res = run_commit_work(&work);
    assert!(res.is_err());
    let fin = coord.finish_commit_job(&j2, res);
    assert!(fin.is_err());
    let s2: Value = serde_json::from_str(&coord.get_status_json(&j2)).unwrap();
    assert_eq!(s2["status"]["state"], "CANCELLED");

    let loaded = load_pcd_file(&existing_dir.join("map.pcd")).unwrap();
    assert_eq!(loaded.len(), 1);
    assert!((loaded[0].x - 9.0).abs() < 1e-5);
    let _ = fs::remove_dir_all(&tmp);
}

// Expired WAITING_SNAPSHOT jobs fail with snapshot_timeout and ignore late ACKs.
#[test]
fn snapshot_timeout_fails_orphaned_job_and_ignores_late_ack() {
    let tmp = temp_root("snapshot_timeout");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let mut coord = SaveCoordinator::new(
        store,
        SaveCoordinatorConfig {
            snapshot_timeout_ms: 5_000,
            ..SaveCoordinatorConfig::default()
        },
    );

    let resp: Value =
        serde_json::from_str(&coord.save_map_json("req-timeout", "site", true)).unwrap();
    let job_id = resp["status"]["job_id"].as_str().unwrap().to_owned();
    let outbound = coord.drain_outbound_requests();
    assert_eq!(outbound.len(), 1);

    let initial: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
    let created_at_ms = initial["status"]["created_at_ms"].as_u64().unwrap();
    assert_eq!(initial["status"]["state"], "WAITING_SNAPSHOT");

    assert_eq!(coord.expire_timed_out_snapshots_at(created_at_ms + 4_999), 0);
    let before: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
    assert_eq!(before["status"]["state"], "WAITING_SNAPSHOT");

    assert_eq!(coord.expire_timed_out_snapshots_at(created_at_ms + 5_000), 1);
    let timed_out: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
    assert_eq!(timed_out["status"]["state"], "FAILED");
    assert_eq!(timed_out["status"]["reason_code"], "snapshot_timeout");

    let capture_pcd = PathBuf::from(resp["status"]["capture_dir"].as_str().unwrap()).join("map.pcd");
    write_binary_xyz_pcd_file(
        &capture_pcd,
        &[LtMapPointXyz { x: 1.0, y: 2.0, z: 0.5 }],
    )
    .unwrap();
    let late = coord.handle_snapshot_ack_async(&msg::SlamMapSnapshotAck {
        request_id: outbound[0].request_id.clone(),
        map_id: "site".into(),
        product_session_id: "persistent".into(),
        output_path: capture_pcd.to_string_lossy().into_owned(),
        success: true,
        frame_id: "map".into(),
        point_count: 1,
        ..Default::default()
    });
    assert!(late.is_none());
    let after: Value = serde_json::from_str(&coord.get_status_json(&job_id)).unwrap();
    assert_eq!(after["status"]["state"], "FAILED");
    assert_eq!(after["status"]["reason_code"], "snapshot_timeout");
    let _ = fs::remove_dir_all(&tmp);
}
