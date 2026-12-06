use super::*;
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;
use lingtu_map_core_rs::spatial_chunks::{MANIFEST_MAGIC, MANIFEST_VERSION};

use crate::save_coord::{
    commit_captured_map, prewarm_spatial_chunks_with_options, write_map_pcd_with_preview,
    SaveCoordinator, PREVIEW_MAX_POINTS,
};

static TEST_SEQ: AtomicU64 = AtomicU64::new(1);

fn temp_dir(tag: &str) -> PathBuf {
    let seq = TEST_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!(
        "lingtu_maps_rt_svc_{tag}_{}_{seq}_{nanos}",
        std::process::id()
    ));
    fs::create_dir_all(&dir).expect("mkdir temp_dir");
    dir
}

fn make_cloud(count: usize) -> Vec<LtMapPointXyz> {
    let mut pts = Vec::with_capacity(count);
    for i in 0..count {
        let jitter = ((i / 500) % 250) as f32 * 0.01;
        pts.push(LtMapPointXyz {
            x: -25.0 + (i % 25) as f32 * 3.0 + jitter,
            y: -22.0 + ((i / 25) % 20) as f32 * 3.0 + jitter,
            z: -0.5 + (i % 30) as f32 * 0.1,
        });
    }
    pts
}

fn verify_chunks_manifest(pcd_path: &Path, expected_points: u64, expected_chunk_size: f32) {
    let chunks_dir = pcd_path.parent().unwrap().join(".chunks");
    let manifest_path = chunks_dir.join("manifest.bin");
    assert!(manifest_path.is_file(), "manifest.bin missing");
    for entry in fs::read_dir(&chunks_dir).unwrap().flatten() {
        assert_ne!(
            entry.path().extension().and_then(|s| s.to_str()),
            Some("tmp"),
            "stray .tmp file in .chunks/"
        );
    }
    let bytes = fs::read(&manifest_path).unwrap();
    assert!(bytes.len() >= 72);
    assert_eq!(&bytes[0..8], &MANIFEST_MAGIC);
    let version = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    let tile_count = u32::from_le_bytes(bytes[12..16].try_into().unwrap());
    let stored_size = u64::from_le_bytes(bytes[16..24].try_into().unwrap());
    let stored_mtime = i64::from_le_bytes(bytes[24..32].try_into().unwrap());
    let total_points = u64::from_le_bytes(bytes[32..40].try_into().unwrap());
    let chunk_size = f32::from_le_bytes(bytes[40..44].try_into().unwrap());
    assert_eq!(version, MANIFEST_VERSION);
    assert!(tile_count > 1);
    assert_eq!(total_points, expected_points);
    assert!((chunk_size - expected_chunk_size).abs() < 1e-4);
    assert_eq!(bytes.len(), 72 + tile_count as usize * 16);

    let meta = fs::metadata(pcd_path).unwrap();
    assert_eq!(stored_size, meta.len());
    let disk_mtime = meta
        .modified()
        .unwrap()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos()
        .min(i64::MAX as u128) as i64;
    assert_eq!(stored_mtime, disk_mtime);

    let mut tile_sum = 0u64;
    for idx in 0..tile_count as usize {
        let off = 72 + idx * 16;
        let cx = i32::from_le_bytes(bytes[off..off + 4].try_into().unwrap());
        let cy = i32::from_le_bytes(bytes[off + 4..off + 8].try_into().unwrap());
        let cnt = u32::from_le_bytes(bytes[off + 8..off + 12].try_into().unwrap());
        let tile_path = chunks_dir.join(format!("c_{cx}_{cy}.bin"));
        assert!(tile_path.is_file(), "missing tile {}", tile_path.display());
        assert_eq!(fs::metadata(&tile_path).unwrap().len(), cnt as u64 * 16);
        tile_sum += cnt as u64;
    }
    assert_eq!(tile_sum, expected_points);
}

#[test]
fn preview_and_chunks_helper_roundtrip() {
    let dir = temp_dir("preview_chunks");
    let small = make_cloud(500);
    write_map_pcd_with_preview(&dir, &small).unwrap();
    assert!(dir.join("map.pcd").is_file());
    assert!(!dir.join("preview.pcd").exists());
    assert!(!prewarm_spatial_chunks_with_options(&dir.join("map.pcd"), &small, 20.0, 120_000)
        .unwrap());
    assert!(!dir.join(".chunks").exists());
    assert!(
        prewarm_spatial_chunks_with_options(&dir.join("map.pcd"), &small, 10.0, 100).unwrap()
    );
    verify_chunks_manifest(&dir.join("map.pcd"), 500, 10.0);

    // Below-threshold rewrite removes stale .chunks/.
    assert!(!prewarm_spatial_chunks_with_options(&dir.join("map.pcd"), &small, 20.0, 120_000)
        .unwrap());
    assert!(!dir.join(".chunks").exists());

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn import_crop_edit_and_save_parity_large_cloud() {
    let tmp = temp_dir("large_parity");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let svc = MapsService::new(store.clone());

    let count = 160_000usize;
    let pts = make_cloud(count);
    let src_pcd = tmp.join("source_large.pcd");
    write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

    // 1. import_pcd via dispatch on >150k points generates preview.pcd and .chunks/.
    let imp_req = json!({
        "action": "import_pcd",
        "map_id": "imported_large",
        "source_path": src_pcd.to_string_lossy(),
        "voxel_size": 0.0,
        "has_bounds": false,
    });
    let imp_resp: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &imp_req.to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(imp_resp["action"], "import_pcd");
    assert_eq!(imp_resp["success"], true, "imp_resp={imp_resp}");
    assert_eq!(imp_resp["status"], "ready");
    assert_eq!(imp_resp["point_count"], count);
    assert_eq!(imp_resp["activation_ready"], true);
    assert!(imp_resp["content_epoch"].as_i64().unwrap() > 0);
    assert!(imp_resp["build_id"].as_str().unwrap().starts_with("SOURCE_MAP_IMPORT_"));

    let map_dir = store.map_path("imported_large").unwrap();
    assert!(map_dir.join("map.pcd").is_file());
    assert!(map_dir.join("preview.pcd").is_file());
    assert_eq!(
        read_pcd_declared_point_count(&map_dir.join("preview.pcd")).unwrap(),
        PREVIEW_MAX_POINTS as u64
    );
    verify_chunks_manifest(&map_dir.join("map.pcd"), count as u64, 20.0);

    // get_map_points uses preview.pcd and reports full source count.
    let pts_resp: Value =
        serde_json::from_str(&svc.get_map_points_json("imported_large", 1000)).unwrap();
    assert_eq!(pts_resp["success"], true);
    assert_eq!(pts_resp["point_count"], count);
    assert_eq!(pts_resp["returned"], 1000);

    // 2. save_edited_source preserves preview.pcd + .chunks/ above threshold and drops below.
    let edit_large: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "save_edited_source",
            "map_id": "imported_large",
            "new_map_id": "edited_large",
            "operations": []
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(edit_large["success"], true, "edit_large={edit_large}");
    let edited_large_dir = store.map_path("edited_large").unwrap();
    assert!(edited_large_dir.join("preview.pcd").is_file());
    verify_chunks_manifest(&edited_large_dir.join("map.pcd"), count as u64, 20.0);

    // 3. crop_pcd below threshold removes stale preview.pcd and .chunks/.
    let crop_resp: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "crop_pcd",
            "map_id": "imported_large",
            "has_bounds": true,
            "min_x": -26.0, "min_y": -23.0, "min_z": -1.0,
            "max_x": -10.0, "max_y": -10.0, "max_z": 3.0,
            "invert": false,
            "voxel_size": 0.0
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(crop_resp["success"], true, "crop_resp={crop_resp}");
    assert!(crop_resp["after_points"].as_u64().unwrap() < 120_000);
    assert!(!map_dir.join("preview.pcd").exists());
    assert!(!map_dir.join(".chunks").exists());

    // 4. commit_captured_map on >150k points generates preview.pcd and .chunks/.
    let cap_dir = tmp.join("capture");
    fs::create_dir_all(&cap_dir).unwrap();
    let cap_pcd = cap_dir.join("map.pcd");
    fs::copy(&src_pcd, &cap_pcd).unwrap();
    let (_ep, committed_pts) =
        commit_captured_map(&store, "captured_large", &cap_dir, &cap_pcd, "map").unwrap();
    assert_eq!(committed_pts, count as u64);
    let cap_target = store.map_path("captured_large").unwrap();
    assert!(cap_target.join("preview.pcd").is_file());
    verify_chunks_manifest(&cap_target.join("map.pcd"), count as u64, 20.0);

    // 5. import_pcd with voxel_size, bounds, and error cases.
    let filtered_resp: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "import_pcd",
            "map_id": "imported_filtered",
            "source_path": src_pcd.to_string_lossy(),
            "voxel_size": 2.0,
            "has_bounds": true,
            "min_x": -26.0, "min_y": -23.0, "min_z": -1.0,
            "max_x": 0.0, "max_y": 0.0, "max_z": 3.0,
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(filtered_resp["success"], true);
    let filtered_cnt = filtered_resp["point_count"].as_u64().unwrap();
    assert!(filtered_cnt > 0 && filtered_cnt < 5000);

    let empty_resp: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "import_pcd",
            "map_id": "imported_empty",
            "source_path": src_pcd.to_string_lossy(),
            "has_bounds": true,
            "min_x": 900.0, "min_y": 900.0, "min_z": 900.0,
            "max_x": 901.0, "max_y": 901.0, "max_z": 901.0,
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(empty_resp["success"], false);
    assert_eq!(empty_resp["reason_code"], "empty_after_filter");

    let missing_resp: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "import_pcd",
            "map_id": "imported_missing",
            "source_path": tmp.join("does_not_exist.pcd").to_string_lossy(),
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(missing_resp["success"], false);
    assert_eq!(missing_resp["reason_code"], "source_pcd_not_found");

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn import_pcd_supports_optional_outlier_cleanup() {
    let tmp = temp_dir("import_cleanup");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let svc = MapsService::new(store);

    // Tight cluster of 40 points near origin plus 1 far outlier at (50, 50, 50).
    let mut pts = Vec::new();
    for ix in 0..8 {
        for iy in 0..5 {
            pts.push(LtMapPointXyz {
                x: ix as f32 * 0.05,
                y: iy as f32 * 0.05,
                z: 0.0,
            });
        }
    }
    pts.push(LtMapPointXyz {
        x: 50.0,
        y: 50.0,
        z: 50.0,
    });
    let src_pcd = tmp.join("noisy.pcd");
    write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

    let resp: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "import_pcd",
            "map_id": "cleaned_import",
            "source_path": src_pcd.to_string_lossy(),
            "voxel_size": 0.0,
            "operations": [
                {"operation": "statistical", "neighbors": 10, "std_ratio": 1.5}
            ]
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(resp["success"], true, "resp={resp}");
    assert_eq!(resp["point_count"], 40);
    assert_eq!(resp["activation_ready"], true);

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn rpc_parity_bundle_artifact_nogo_stairs_octomap_and_edits() {
    let tmp = temp_dir("rpc_parity");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let svc = MapsService::new(store.clone());

    let pts = make_cloud(400);
    let src_pcd = tmp.join("seed.pcd");
    write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

    // Import yields PCD-native activation-ready map with READY state.
    let imp: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "import_pcd",
            "map_id": "site_a",
            "source_path": src_pcd.to_string_lossy(),
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(imp["success"], true, "imp={imp}");
    assert_eq!(imp["activation_ready"], true);
    let rec: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({"action": "get_record", "map_id": "site_a"}).to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(rec["record"]["state"], "READY");

    // get_bundle & open_artifact emit full identity metadata.
    let bundle: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({"action": "get_bundle", "map_id": "site_a", "capability": "source_pointcloud"})
            .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(bundle["success"], true, "bundle={bundle}");
    assert_eq!(bundle["schema_version"], "map.bundle");
    assert_eq!(bundle["artifact"]["type"], "POINTCLOUD");

    let miss_bundle: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({"action": "get_bundle", "map_id": "site_a", "capability": "navigation_safety_3d"})
            .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(miss_bundle["success"], false);
    assert_eq!(miss_bundle["reason_code"], "missing_capability");

    let art: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({"action": "open_artifact", "map_id": "site_a", "capability": "source_pointcloud"})
            .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(art["success"], true, "art={art}");
    assert_eq!(art["schema_version"], "mapd.artifact.v1");
    assert_eq!(art["map_id"], "site_a");
    assert_eq!(art["frame_id"], "map");
    assert!(art["content_epoch"].as_i64().unwrap() > 0);
    assert_eq!(art["artifact"]["type"], "POINTCLOUD");

    let miss_src: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({"action": "open_artifact", "job_id": "missing_job"}).to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(miss_src["success"], false);
    assert_eq!(miss_src["reason_code"], "saved_source_missing");

    // build_octomap_artifact runs PCD-native metadata refresh and reports built.
    let octo: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "build_octomap_artifact",
            "map_id": "site_a",
            "octomap_resolution": 0.15,
            "octomap_frame_id": "map",
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(octo["success"], true, "octo={octo}");
    assert_eq!(octo["mode"], "pcd_native");
    assert_eq!(octo["activation_ready"], true);
    assert_eq!(octo["octomap_result"]["report"]["resolution"], 0.15);
    let epoch1 = octo["content_epoch"].as_u64().unwrap();

    // no_go writes canonical no_go.json and enforces expected_content_epoch.
    let nogo_bad: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "set_no_go_region",
            "map_id": "site_a",
            "expected_content_epoch": epoch1 + 999,
            "region_id": "z1",
            "min_x": 0.0, "min_y": 0.0, "min_z": -1.0,
            "max_x": 2.0, "max_y": 2.0, "max_z": 2.0,
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(nogo_bad["success"], false);
    assert_eq!(nogo_bad["reason_code"], "source_epoch_mismatch");

    let nogo_ok: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "set_no_go_region",
            "map_id": "site_a",
            "expected_content_epoch": epoch1,
            "region_id": "z1",
            "region_label": "Drop",
            "min_x": 0.0, "min_y": 0.0, "min_z": -1.0,
            "max_x": 2.0, "max_y": 2.0, "max_z": 2.0,
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(nogo_ok["success"], true, "nogo_ok={nogo_ok}");
    assert!(store.map_path("site_a").unwrap().join("no_go.json").is_file());
    let epoch2 = nogo_ok["content_epoch"].as_u64().unwrap();
    assert!(epoch2 > epoch1);

    // POI + stairs coexist in pois.tsv with conflict and epoch checks.
    let poi_set: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "set_poi",
            "map_id": "site_a",
            "name": "dock",
            "x_m": 1.0, "y_m": 2.0, "z_m": 0.0,
            "has_yaw": true, "yaw_rad": 0.5,
            "frame_id": "map",
            "tags_json": "{\"kind\":\"charger\"}"
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(poi_set["success"], true, "poi_set={poi_set}");
    assert!(store.map_path("site_a").unwrap().join("pois.tsv").is_file());

    let stair_ann = json!({
        "name": "North Stairs",
        "content_epoch": epoch2,
        "frame_id": "map",
        "bounds": {"min": {"x": 0.0, "y": 0.0, "z": -0.5}, "max": {"x": 3.0, "y": 2.0, "z": 2.5}},
        "lower": {"x": 0.2, "y": 1.0, "z": 0.0},
        "upper": {"x": 2.8, "y": 1.0, "z": 2.0}
    });
    let stair_set: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "set_stair",
            "map_id": "site_a",
            "stair_id": "north_1",
            "annotation_json": stair_ann.to_string(),
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(stair_set["success"], true, "stair_set={stair_set}");
    assert_eq!(stair_set["stairs"].as_array().unwrap().len(), 1);
    assert_eq!(stair_set["stairs"][0]["id"], "north_1");

    // list_poi excludes stair rows; list_stairs returns stair rows.
    let poi_list: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({"action": "list_poi", "map_id": "site_a"}).to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(poi_list["pois"].as_object().unwrap().len(), 1);
    assert!(poi_list["pois"].get("dock").is_some());

    let stair_del: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "delete_stair",
            "map_id": "site_a",
            "stair_id": "north_1",
            "content_epoch": epoch2,
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(stair_del["success"], true, "stair_del={stair_del}");
    assert!(stair_del["stairs"].as_array().unwrap().is_empty());

    // preview_source_edits returns Gateway preview fields; voxel edits report PCD-native status.
    let prev: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "preview_source_edits",
            "map_id": "site_a",
            "expected_source_content_epoch": epoch2,
            "operations": [{"operation": "voxel", "voxel_size": 2.0}],
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(prev["success"], true, "prev={prev}");
    assert_eq!(prev["source_content_epoch"], epoch2);
    assert!(prev["preview_points"].is_array());
    assert!(prev["preview_removed"].is_array());
    assert!(prev["preview_sample"].is_object());

    let vox_list: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({"action": "get_voxel_edits", "map_id": "site_a"}).to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(vox_list["success"], true);
    assert_eq!(vox_list["count"], 0);

    let vox_edit: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "edit_octomap_voxels",
            "map_id": "site_a",
            "state": "occupied",
            "shape": "sphere",
            "x_m": 0.0, "y_m": 0.0, "z_m": 0.0, "radius_m": 0.5
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(vox_edit["success"], false);
    assert_eq!(vox_edit["reason_code"], "octomap_missing");

    let _ = fs::remove_dir_all(&tmp);
}

// Verifies import_pcd and save_edited_source stage atomically, preserve annotations, and leave no partial dirs.
#[test]
fn import_and_edit_atomic_staging() {
    let tmp = temp_dir("import_edit_atomic");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let svc = MapsService::new(store.clone());

    let pts = make_cloud(200);
    let src_pcd = tmp.join("source.pcd");
    write_binary_xyz_pcd_file(&src_pcd, &pts).unwrap();

    let first: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "import_pcd",
            "map_id": "staged_a",
            "source_path": src_pcd.to_string_lossy(),
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(first["success"], true, "first={first}");

    // Attach annotations to staged_a, then overwrite via import_pcd.
    let map_dir = store.map_path("staged_a").unwrap();
    fs::write(map_dir.join("no_go.json"), r#"{"regions":[]}"#).unwrap();
    fs::write(map_dir.join("pois.tsv"), "home\tmap\t0\t0\t0\t0\t0\t{}\n").unwrap();

    let second: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "import_pcd",
            "map_id": "staged_a",
            "source_path": src_pcd.to_string_lossy(),
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(second["success"], true, "second={second}");
    assert!(second["content_epoch"].as_i64().unwrap() > first["content_epoch"].as_i64().unwrap());
    assert_eq!(fs::read_to_string(map_dir.join("no_go.json")).unwrap(), r#"{"regions":[]}"#);
    assert_eq!(
        fs::read_to_string(map_dir.join("pois.tsv")).unwrap(),
        "home\tmap\t0\t0\t0\t0\t0\t{}\n"
    );

    // Failed save_edited_source (empty after edit) leaves no partial target directory.
    let empty_edit: Value = serde_json::from_str(&dispatch_query_json(
        &svc,
        None,
        &json!({
            "action": "save_edited_source",
            "map_id": "staged_a",
            "new_map_id": "staged_empty",
            "operations": [{
                "operation": "keep_inside",
                "bounds": {
                    "min_x": 900.0, "min_y": 900.0, "min_z": 900.0,
                    "max_x": 901.0, "max_y": 901.0, "max_z": 901.0
                }
            }]
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(empty_edit["success"], false);
    assert!(!store.map_path("staged_empty").unwrap().exists());

    // Zero stray staging/backup directories in map root.
    let stray: Vec<String> = fs::read_dir(store.root_dir())
        .unwrap()
        .flatten()
        .filter_map(|e| e.file_name().into_string().ok())
        .filter(|n| n.starts_with(".save_staging_") || n.starts_with(".save_backup_"))
        .collect();
    assert!(stray.is_empty(), "stray temp dirs: {stray:?}");

    let _ = fs::remove_dir_all(&tmp);
}

// Verify dispatch_query_json_shared never locks SaveCoordinator on non-save RPCs
// and enqueues process/reoptimize/retry commits asynchronously without holding the Mutex.
#[test]
fn shared_query_lock_decoupled() {
    use lingtu_zenoh_bus::generated::messages as msg;

    use crate::save_coord::{
        run_commit_work_with_progress, SaveCoordinatorConfig,
    };

    let tmp = temp_dir("lock_decoupled");
    let store = MapStore::new(tmp.join("store")).unwrap();
    let svc = MapsService::new(store.clone());
    let sc = Mutex::new(SaveCoordinator::new(
        store.clone(),
        SaveCoordinatorConfig::default(),
    ));

    let src_pcd = tmp.join("src.pcd");
    write_binary_xyz_pcd_file(&src_pcd, &make_cloud(600)).unwrap();

    // 1. Holding SaveCoordinator lock must not block non-save RPCs like list_maps / import_pcd.
    {
        let _held = sc.lock().unwrap();
        let listed: Value = serde_json::from_str(&dispatch_query_json_shared(
            &svc,
            Some(&sc),
            r#"{"action":"list_maps"}"#,
            None,
        ))
        .unwrap();
        assert_eq!(listed["success"], true);

        let imp: Value = serde_json::from_str(&dispatch_query_json_shared(
            &svc,
            Some(&sc),
            &json!({
                "action": "import_pcd",
                "map_id": "unlocked_import",
                "source_path": src_pcd.to_string_lossy(),
            })
            .to_string(),
            None,
        ))
        .unwrap();
        assert_eq!(imp["success"], true, "import_pcd failed: {imp}");
    }

    // 2. Capture a SaveMap job with auto_process=false so process/reoptimize/retry can run.
    let saved: Value = serde_json::from_str(&dispatch_query_json_shared(
        &svc,
        Some(&sc),
        &json!({
            "action": "save_map",
            "request_id": "req-lock-1",
            "map_id": "async_site",
            "auto_process": false,
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(saved["accepted"], true);
    let job_id = saved["status"]["job_id"].as_str().unwrap().to_owned();

    let req = sc.lock().unwrap().drain_outbound_requests().pop().unwrap();
    let cap_pcd = PathBuf::from(&req.output_path);
    let cap_dir = cap_pcd.parent().unwrap().to_path_buf();
    fs::create_dir_all(cap_dir.join("patches")).unwrap();
    write_binary_xyz_pcd_file(&cap_pcd, &make_cloud(400)).unwrap();
    write_binary_xyz_pcd_file(&cap_dir.join("patches").join("0.pcd"), &make_cloud(400)).unwrap();
    fs::write(cap_dir.join("poses.txt"), "0.pcd 0 0 0 1 0 0 0\n").unwrap();

    let ack = msg::SlamMapSnapshotAck {
        request_id: req.request_id,
        map_id: req.map_id,
        success: true,
        output_path: req.output_path,
        product_session_id: req.product_session_id,
        point_count: 400,
        ..Default::default()
    };
    assert!(sc.lock().unwrap().handle_snapshot_ack_async(&ack).is_none());

    // 3. process_save_map returns RUNNING immediately and enqueues commit work off-lock.
    let proc_resp: Value = serde_json::from_str(&dispatch_query_json_shared(
        &svc,
        Some(&sc),
        &json!({"action": "process_save_map", "job_id": job_id}).to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(proc_resp["accepted"], true);
    assert_eq!(proc_resp["status"]["state"], "RUNNING");
    let work = sc.lock().unwrap().drain_pending_commits().pop().expect("process work");
    let res = run_commit_work_with_progress(&work, |_, _, _| {});
    sc.lock().unwrap().finish_commit_job(&work.job_id, res).unwrap();

    // 4. reoptimize_save_map returns RUNNING immediately without cloning/committing under lock.
    let reopt_resp: Value = serde_json::from_str(&dispatch_query_json_shared(
        &svc,
        Some(&sc),
        &json!({
            "action": "reoptimize_save_map",
            "job_id": job_id,
            "request_id": "reopt_lock_1",
        })
        .to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(reopt_resp["accepted"], true, "reopt={reopt_resp}");
    assert_eq!(reopt_resp["status"]["state"], "RUNNING");
    let reopt_work = sc.lock().unwrap().drain_pending_commits().pop().expect("reopt work");
    assert!(reopt_work.clone_from_dir.is_some());
    assert!(!reopt_work.capture_dir.exists(), "capture dir must clone off-lock");
    let res = run_commit_work_with_progress(&reopt_work, |_, _, _| {});
    assert!(reopt_work.capture_dir.is_dir(), "capture dir should be cloned by worker");
    assert!(res.is_err(), "single-keyframe force_reoptimize should fail cleanly");
    assert!(sc.lock().unwrap().finish_commit_job(&reopt_work.job_id, res).is_err());
    let st_reopt: Value = serde_json::from_str(&dispatch_query_json_shared(
        &svc,
        Some(&sc),
        &json!({"action": "get_save_map_status", "job_id": "reopt_lock_1"}).to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(st_reopt["status"]["state"], "FAILED");
    assert_eq!(st_reopt["status"]["reason_code"], "save_commit_failed");

    // 5. retry_save_map with cached PCD returns RUNNING and enqueues commit work off-lock.
    let retry_resp: Value = serde_json::from_str(&dispatch_query_json_shared(
        &svc,
        Some(&sc),
        &json!({"action": "retry_save_map", "job_id": job_id}).to_string(),
        None,
    ))
    .unwrap();
    assert_eq!(retry_resp["accepted"], true, "retry={retry_resp}");
    assert_eq!(retry_resp["status"]["state"], "RUNNING");
    let retry_work = sc.lock().unwrap().drain_pending_commits().pop().expect("retry work");
    let res = run_commit_work_with_progress(&retry_work, |_, _, _| {});
    sc.lock().unwrap().finish_commit_job(&retry_work.job_id, res).unwrap();

    let _ = fs::remove_dir_all(&tmp);
}
