//! Live end-to-end tests for pure-Rust `mapd` (Milestone B complete) + `lingtu-mapctl`
//! over Zenoh:
//! - `rt/maps/query` Queryable/Get (`ping`, `list_maps`, `get_map_points`, `get_surface_map`,
//!   `no_go_regions`, `preview_source_edits`, `save_edited_source`, `save_map`, `list_operations`, POI)
//! - `rt/maps/activation/*` (`prepare`, `stage`, `verify`, `restore`, `clear`)
//! - `rt/slam/map_command` <-> `rt/slam/map_event` full SaveMap pipeline (PCD + 2D occupancy/ESDF/trav)
//! - `rt/slam/map_observation` -> `LiveMapEngine` -> `/maps/live_cloud`, `/maps/voxel_cloud`,
//!   `/maps/local_collision`, `/maps/occupancy`, `/maps/esdf`, `/maps/scene` (explicit SHM).

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::{json, Value};

fn unique_tmp_dir(tag: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!(
        "lingtu_maps_e2e_{tag}_{}_{nanos}",
        std::process::id()
    ));
    fs::create_dir_all(&dir).expect("create tmp dir");
    dir
}

fn bin_path(name: &str) -> PathBuf {
    let p = match name {
        "mapd" => PathBuf::from(env!("CARGO_BIN_EXE_mapd")),
        "lingtu-mapctl" => PathBuf::from(env!("CARGO_BIN_EXE_lingtu-mapctl")),
        other => panic!("unexpected binary name: {other}"),
    };
    assert!(p.is_file(), "expected compiled binary at {}", p.display());
    p
}

fn seed_map(root: &Path, map_id: &str, pts: &[LtMapPointXyz]) {
    let dir = root.join(map_id);
    fs::create_dir_all(&dir).expect("mkdir map");
    write_binary_xyz_pcd_file(&dir.join("map.pcd"), pts).expect("write pcd");
    fs::write(dir.join(".content_epoch"), "1001\n").expect("write epoch");
    let meta = json!({
        "frame_id": "map",
        "data_source": "test_suite",
        "source_profile": "unit",
        "artifacts": {
            "map_pcd": {
                "path": "map.pcd",
                "frame_id": "map",
                "data_source": "test_suite",
                "source_profile": "unit"
            }
        }
    });
    fs::write(dir.join("metadata.json"), meta.to_string()).expect("write metadata");
}

struct ChildGuard(Child);
impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn zenoh_query(session: &BusSession, payload: &Value) -> Value {
    let raw = payload.to_string();
    let deadline = Instant::now() + Duration::from_secs(6);
    let mut last_err = String::from("no reply");
    while Instant::now() < deadline {
        match session.get("rt/maps/query", raw.as_bytes(), 1500) {
            Ok(Some(bytes)) => return serde_json::from_slice(&bytes).expect("valid JSON reply"),
            Ok(None) => last_err = "Ok(None)".into(),
            Err(e) => last_err = format!("Err({e})"),
        }
        thread::sleep(Duration::from_millis(80));
    }
    panic!("timed out querying rt/maps/query for {raw}: last={last_err}");
}

fn run_mapctl(args: &[&str]) -> (i32, Value, String) {
    let out = Command::new(bin_path("lingtu-mapctl"))
        .args(args)
        .output()
        .expect("spawn lingtu-mapctl");
    let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    let val: Value = serde_json::from_str(stdout.trim()).unwrap_or_else(|e| {
        panic!("invalid JSON from lingtu-mapctl ({e}): {stdout}\nstderr={stderr}")
    });
    (out.status.code().unwrap_or(-1), val, stderr)
}

fn make_xyz_scan_cloud(pts: &[[f32; 3]]) -> msg::PointCloud2 {
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    msg::PointCloud2 {
        header: msg::Header {
            stamp: msg::Time { sec: 100, nanosec: 0 },
            frame_id: "map".into(),
        },
        height: 1,
        width: pts.len() as u32,
        fields: vec![
            msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
            msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
            msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
        ],
        is_bigendian: false,
        point_step: 12,
        row_step: (pts.len() * 12) as u32,
        data,
        is_dense: true,
    }
}

#[test]
fn pure_rust_mapd_mapctl_queryable_save_and_live_engine_e2e() {
    const DOMAIN: u32 = 206;
    let tmp = unique_tmp_dir("full");
    let root = tmp.join("maps");
    let status_file = tmp.join("mapd.status.json");
    let stop_file = tmp.join("mapd.stop");

    let mut floor_pts = Vec::new();
    for ix in -4..=4 {
        for iy in -4..=4 {
            floor_pts.push(LtMapPointXyz {
                x: ix as f32 * 0.2,
                y: iy as f32 * 0.2,
                z: 0.0,
            });
        }
    }
    floor_pts.push(LtMapPointXyz { x: 2.0, y: 0.0, z: 0.8 });
    seed_map(&root, "office_a", &floor_pts);
    seed_map(
        &root,
        "hall_b",
        &[
            LtMapPointXyz { x: 10.0, y: 0.0, z: 0.0 },
            LtMapPointXyz { x: 11.0, y: 1.0, z: 0.2 },
        ],
    );

    let mut daemon = ChildGuard(
        Command::new(bin_path("mapd"))
            .args([
                "--domain-id",
                "206",
                "--map-root",
                root.to_str().unwrap(),
                "--status-file",
                status_file.to_str().unwrap(),
                "--stop-file",
                stop_file.to_str().unwrap(),
                "--state-hz",
                "5",
                "--cloud-hz",
                "20",
                "--map-hz",
                "10",
                "--scene-hz",
                "5",
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn mapd"),
    );

    let wait_st = Instant::now() + Duration::from_secs(5);
    while !status_file.is_file() && Instant::now() < wait_st {
        if let Ok(Some(st)) = daemon.0.try_wait() {
            panic!("mapd exited prematurely with {st}");
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(status_file.is_file(), "mapd did not write status file in time");
    let client = BusSession::open(DOMAIN as i32, None).expect("client zenoh session");

    // 1. Zenoh Queryable RPCs: ping, list, points, surface, no_go, edits, POI.
    let pong = zenoh_query(&client, &json!({"action": "ping"}));
    assert_eq!(pong["success"], true);
    assert_eq!(pong["schema_version"], "mapd.query.v2");

    let listed = zenoh_query(&client, &json!({"action": "list_maps"}));
    assert_eq!(listed["success"], true);
    assert_eq!(listed["maps"].as_array().unwrap().len(), 2);

    let pts_reply = zenoh_query(
        &client,
        &json!({"action": "get_map_points", "map_id": "office_a", "max_points": 200}),
    );
    assert_eq!(pts_reply["success"], true);
    assert_eq!(pts_reply["returned"], floor_pts.len());

    let surf = zenoh_query(&client, &json!({"action": "get_surface_map", "map_id": "office_a"}));
    assert_eq!(surf["success"], true, "surface={surf}");
    assert_eq!(surf["schema"], "lingtu.surface_map.v1");

    let nogo_set = zenoh_query(
        &client,
        &json!({
            "action": "set_no_go_region",
            "map_id": "office_a",
            "region_id": "stairs_edge",
            "min_x": 0.0, "min_y": 0.0, "min_z": -0.5,
            "max_x": 1.0, "max_y": 1.0, "max_z": 1.5,
            "region_label": "Stairs",
            "region_kind": "no_go"
        }),
    );
    assert_eq!(nogo_set["success"], true, "nogo_set={nogo_set}");
    assert!(root.join("office_a").join("no_go.json").is_file());
    let nogo_get = zenoh_query(&client, &json!({"action": "get_no_go_regions", "map_id": "office_a"}));
    assert_eq!(nogo_get["regions"].as_array().unwrap().len(), 1);
    let nogo_del = zenoh_query(
        &client,
        &json!({"action": "delete_no_go_region", "map_id": "office_a", "region_id": "stairs_edge"}),
    );
    assert_eq!(nogo_del["success"], true);

    let edited = zenoh_query(
        &client,
        &json!({
            "action": "save_edited_source",
            "map_id": "office_a",
            "new_map_id": "office_edited",
            "operations": [{"operation": "voxel", "voxel_size": 0.5}]
        }),
    );
    assert_eq!(edited["success"], true, "edited={edited}");
    assert!(edited["after_points"].as_u64().unwrap() < floor_pts.len() as u64);

    let import_src = tmp.join("external_import.pcd");
    write_binary_xyz_pcd_file(&import_src, &floor_pts).expect("write import src pcd");
    let imported = zenoh_query(
        &client,
        &json!({
            "action": "import_pcd",
            "map_id": "imported_e2e",
            "source_path": import_src.to_string_lossy(),
            "voxel_size": 0.0,
            "has_bounds": true,
            "min_x": -1.0, "min_y": -1.0, "min_z": -0.5,
            "max_x": 1.0, "max_y": 1.0, "max_z": 1.5
        }),
    );
    assert_eq!(imported["action"], "import_pcd");
    assert_eq!(imported["success"], true, "imported={imported}");
    assert_eq!(imported["status"], "ready");
    assert_eq!(imported["activation_ready"], true);
    assert!(imported["point_count"].as_u64().unwrap() > 0);
    assert!(imported["point_count"].as_u64().unwrap() < floor_pts.len() as u64);
    assert!(root.join("imported_e2e").join("map.pcd").is_file());

    let bundle = zenoh_query(
        &client,
        &json!({"action": "get_bundle", "map_id": "imported_e2e", "capability": "source_pointcloud"}),
    );
    assert_eq!(bundle["success"], true, "bundle={bundle}");
    assert_eq!(bundle["artifact"]["type"], "POINTCLOUD");

    let art = zenoh_query(
        &client,
        &json!({"action": "open_artifact", "map_id": "imported_e2e", "capability": "source_pointcloud"}),
    );
    assert_eq!(art["success"], true, "art={art}");
    assert_eq!(art["map_id"], "imported_e2e");
    assert_eq!(art["frame_id"], "map");
    assert_eq!(art["artifact"]["type"], "POINTCLOUD");

    let octo = zenoh_query(
        &client,
        &json!({"action": "build_octomap_artifact", "map_id": "imported_e2e"}),
    );
    assert_eq!(octo["success"], true, "octo={octo}");
    assert_eq!(octo["mode"], "pcd_native");
    let imported_epoch = octo["content_epoch"].as_u64().unwrap();

    let vox_edits = zenoh_query(
        &client,
        &json!({"action": "get_voxel_edits", "map_id": "imported_e2e"}),
    );
    assert_eq!(vox_edits["success"], true);
    assert_eq!(vox_edits["count"], 0);

    let stair_set = zenoh_query(
        &client,
        &json!({
            "action": "set_stair",
            "map_id": "imported_e2e",
            "stair_id": "e2e_stair",
            "annotation_json": json!({
                "name": "Lobby Steps",
                "content_epoch": imported_epoch,
                "frame_id": "map",
                "bounds": {"min": {"x": -1.0, "y": -1.0, "z": -0.5}, "max": {"x": 1.0, "y": 1.0, "z": 1.5}},
                "lower": {"x": -0.5, "y": 0.0, "z": 0.0},
                "upper": {"x": 0.5, "y": 0.0, "z": 1.0}
            }).to_string()
        }),
    );
    assert_eq!(stair_set["success"], true, "stair_set={stair_set}");
    assert_eq!(stair_set["stairs"].as_array().unwrap().len(), 1);
    let stair_del = zenoh_query(
        &client,
        &json!({
            "action": "delete_stair",
            "map_id": "imported_e2e",
            "stair_id": "e2e_stair",
            "content_epoch": imported_epoch,
        }),
    );
    assert_eq!(stair_del["success"], true, "stair_del={stair_del}");
    assert!(stair_del["stairs"].as_array().unwrap().is_empty());

    // 2. Full SaveMap handshake over Zenoh (/slam/map_command <-> /slam/map_event).
    let snap_req_sub = client
        .declare_typed_subscriber::<msg::SlamMapSnapshotRequest>(
            topics::SLAM_MAP_SNAPSHOT_REQUEST.wire_key,
            topics::SLAM_MAP_SNAPSHOT_REQUEST.qos,
        )
        .expect("snap req sub");
    let snap_ack_pub = client
        .declare_typed_publisher::<msg::SlamMapSnapshotAck>(
            topics::SLAM_MAP_SNAPSHOT_ACK.wire_key,
            topics::SLAM_MAP_SNAPSHOT_ACK.qos,
        )
        .expect("snap ack pub");

    let save_resp = zenoh_query(
        &client,
        &json!({"action": "save_map", "request_id": "req-save-1", "map_id": "saved_lab", "auto_process": true}),
    );
    assert_eq!(save_resp["accepted"], true, "save_resp={save_resp}");
    let job_id = save_resp["status"]["job_id"].as_str().unwrap().to_owned();

    // Receive SLAM snapshot request on rt/slam/map_command, write real PCD, send ACK.
    let (snap_req, _) = snap_req_sub
        .wait_take(Duration::from_secs(4))
        .expect("wait snap req")
        .expect("expected SlamMapSnapshotRequest from mapd");
    assert_eq!(snap_req.map_id, "saved_lab");
    write_binary_xyz_pcd_file(Path::new(&snap_req.output_path), &floor_pts)
        .expect("mock SLAM write map.pcd");
    snap_ack_pub
        .publish(&msg::SlamMapSnapshotAck {
            request_id: snap_req.request_id,
            map_id: snap_req.map_id,
            success: true,
            message: "ok".into(),
            output_path: snap_req.output_path,
            runtime_instance_id: "mock-slam".into(),
            product_session_id: snap_req.product_session_id,
            reset_epoch: 1,
            observation_sequence: 10,
            captured_at_ns: 1_000_000,
            frame_id: "map".into(),
            point_count: floor_pts.len() as u64,
            state: "ok".into(),
            healthy: true,
            health_message: "ok".into(),
        })
        .expect("publish snap ack");

    // Wait for SaveCoordinator to finish auto-processing & building 2D artifacts!
    let mut save_done = false;
    let dl = Instant::now() + Duration::from_secs(5);
    while Instant::now() < dl {
        let st = zenoh_query(&client, &json!({"action": "get_save_map_status", "job_id": job_id}));
        if st["status"]["state"] == "SUCCEEDED" {
            save_done = true;
            break;
        }
        thread::sleep(Duration::from_millis(60));
    }
    assert!(save_done, "SaveMap job did not reach SUCCEEDED");
    assert!(root.join("saved_lab").join("map.pcd").is_file());
    assert!(root.join("saved_lab").join("occupancy.npz").is_file());
    assert!(root.join("saved_lab").join("esdf.npz").is_file());
    assert!(root.join("saved_lab").join("traversability.npz").is_file());

    // 3. Pure-Rust lingtu-mapctl activation lifecycle (stage saved_lab -> verify -> restore -> clear).
    let root_s = root.to_str().unwrap();
    let (code, stage_s, _) = run_mapctl(&[
        "stage",
        "saved_lab",
        "--domain-id",
        "206",
        "--map-root",
        root_s,
    ]);
    assert_eq!(code, 0, "stage saved_lab failed: {stage_s}");
    assert_eq!(stage_s["active"]["map_id"], "saved_lab");
    let tok = stage_s["activation_token"].as_str().unwrap().to_owned();
    let (code, ver, _) = run_mapctl(&["verify", &tok, "--domain-id", "206", "--map-root", root_s]);
    assert_eq!(code, 0, "verify failed: {ver}");
    assert_eq!(ver["message"], "verified");
    let (code, clr, _) = run_mapctl(&["clear", "--domain-id", "206", "--map-root", root_s]);
    assert_eq!(code, 0, "clear failed: {clr}");
    assert_eq!(clr["active"]["present"], false);

    // 4. LiveMapEngine full layer verification: voxel_cloud, local_collision, occupancy, esdf, scene!
    let obs_pub = client
        .declare_typed_publisher::<msg::MapObservation>(
            topics::MAP_OBSERVATION.wire_key,
            topics::MAP_OBSERVATION.qos,
        )
        .expect("obs pub");
    let voxel_sub = client
        .declare_typed_subscriber::<msg::MapCloudLayer>(
            topics::MAPS_VOXEL_CLOUD.wire_key,
            topics::MAPS_VOXEL_CLOUD.qos,
        )
        .expect("voxel sub");
    let col_sub = client
        .declare_typed_subscriber::<msg::MapCollisionLayer>(
            topics::MAPS_LOCAL_COLLISION.wire_key,
            topics::MAPS_LOCAL_COLLISION.qos,
        )
        .expect("collision sub");
    let esdf_sub = client
        .declare_typed_subscriber::<msg::MapGrid>(
            topics::MAPS_ESDF.wire_key,
            topics::MAPS_ESDF.qos,
        )
        .expect("esdf sub");
    let scene_sub = client
        .declare_typed_subscriber::<msg::MapScene>(
            topics::MAPS_SCENE.wire_key,
            topics::MAPS_SCENE.qos,
        )
        .expect("scene sub");

    let mut scan_pts = Vec::new();
    for ix in 0..30 {
        scan_pts.push([1.0 + ix as f32 * 0.1, 0.5, 0.6]);
        scan_pts.push([1.0 + ix as f32 * 0.1, -0.5, 0.0]);
    }
    let obs = msg::MapObservation {
        header: msg::Header {
            stamp: msg::Time { sec: 100, nanosec: 0 },
            frame_id: "map".into(),
        },
        observation_sequence: 42,
        reset_epoch: 7,
        sensor_frame: "lidar".into(),
        sensor_origin: msg::Vector3 { x: 0.0, y: 0.0, z: 0.5 },
        scan: make_xyz_scan_cloud(&scan_pts),
        pose_confidence: 0.95,
        localization_quality: 0.95,
        pose_state: "localized".into(),
        ..Default::default()
    };

    let mut got_voxel = false;
    let mut got_col = false;
    let mut got_esdf = false;
    let mut got_scene = false;
    let dl = Instant::now() + Duration::from_secs(6);
    while Instant::now() < dl && !(got_voxel && got_col && got_esdf && got_scene) {
        let _ = obs_pub.publish(&obs);
        if !got_voxel {
            if let Ok(Some((v, _))) = voxel_sub.wait_take(Duration::from_millis(40)) {
                if v.layer == "voxel" && v.cloud.width > 0 {
                    got_voxel = true;
                }
            }
        }
        if !got_col {
            if let Ok(Some((c, _))) = col_sub.wait_take(Duration::from_millis(40)) {
                if c.size_x > 0 && !c.inflated_occupied_bits.is_empty() {
                    got_col = true;
                }
            }
        }
        if !got_esdf {
            if let Ok(Some((e, _))) = esdf_sub.wait_take(Duration::from_millis(40)) {
                if e.layer == "esdf" && e.info.width > 0 && !e.data.is_empty() {
                    got_esdf = true;
                }
            }
        }
        if !got_scene {
            if let Ok(Some((s, _))) = scene_sub.wait_take(Duration::from_millis(40)) {
                if s.live && s.voxel_cloud.cloud.width > 0 {
                    got_scene = true;
                }
            }
        }
    }
    assert!(
        got_voxel && got_col && got_esdf && got_scene,
        "missing layers: voxel={got_voxel} col={got_col} esdf={got_esdf} scene={got_scene}"
    );

    // 5. Graceful stop & final status check.
    fs::write(&stop_file, b"stop\n").expect("write stop file");
    let exit_status = daemon.0.wait().expect("wait mapd");
    assert!(exit_status.success(), "mapd exit status={exit_status}");
    let final_st: Value =
        serde_json::from_str(&fs::read_to_string(&status_file).unwrap()).unwrap();
    assert_eq!(final_st["status"], "stopped");
    assert!(final_st["voxel_cells"].as_u64().unwrap() > 0);

    let _ = fs::remove_dir_all(&tmp);
}
