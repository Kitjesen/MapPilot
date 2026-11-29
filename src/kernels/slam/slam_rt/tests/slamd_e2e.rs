#![forbid(unsafe_code)]

//! Live multi-process Zenoh E2E tests spawning the compiled pure-Rust `slamd`
//! and `slamctl` binaries with default SHM enabled.
//!
//! Verifies:
//! - CLI `--help` / invalid-backend exit code 2 contracts
//! - Atomic `slam.status.json` readiness snapshot & schema parity
//! - Live `/imu/raw` (including frame rejection) + `/lidar/raw_frame` ingestion
//! - Live `/slam/odometry`, `/tf`, `/slam/registered_cloud`, `/slam/map_observation`,
//!   `/slam/localization_health`, `/slam/localization_quality` publication
//! - Live `/slam/map_command` -> `/slam/map_event` async map snapshot save
//! - Live `slamctl` RPCs: `status`, `start-odometry`, `start-mapping`,
//!   `start-localization`, `load-map`, manual seeded `relocalize`, and
//!   pure-Rust BBS3D `global-relocalize` (`bbs3d_gicp`)!

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_slam_core::math::quat_wxyz_to_rot;
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::Value;

static E2E_SEQ: AtomicUsize = AtomicUsize::new(0);

fn temp_dir(prefix: &str) -> PathBuf {
    let seq = E2E_SEQ.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}-{seq}", std::process::id()));
    fs::create_dir_all(&dir).expect("create temp e2e dir");
    dir
}

fn test_domain(slot: i32) -> i32 {
    // Keep domain IDs disjoint from slamctl_zenoh_e2e (300..465).
    470 + (((std::process::id() as i32) * 5) % 25) + slot
}

struct SlamdProcess {
    child: Child,
    stop_file: PathBuf,
}

impl SlamdProcess {
    fn spawn(args: &[String], stop_file: PathBuf) -> Self {
        let child = Command::new(env!("CARGO_BIN_EXE_slamd"))
            .args(args)
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn slamd binary");
        Self { child, stop_file }
    }

    fn stop_gracefully(mut self) -> i32 {
        let _ = fs::write(&self.stop_file, b"stop\n");
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            if let Ok(Some(status)) = self.child.try_wait() {
                return status.code().unwrap_or(-1);
            }
            thread::sleep(Duration::from_millis(20));
        }
        let _ = self.child.kill();
        self.child
            .wait()
            .ok()
            .and_then(|s| s.code())
            .unwrap_or(-1)
    }
}

impl Drop for SlamdProcess {
    fn drop(&mut self) {
        let _ = fs::write(&self.stop_file, b"stop\n");
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if matches!(self.child.try_wait(), Ok(Some(_))) {
                return;
            }
            thread::sleep(Duration::from_millis(15));
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn run_slamctl(args: &[&str]) -> (i32, Value, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_slamctl"))
        .args(args)
        .output()
        .expect("run slamctl");
    let code = output.status.code().unwrap_or(-1);
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    let json = serde_json::from_str::<Value>(stdout.trim()).unwrap_or_else(|e| {
        panic!("slamctl {args:?} invalid json (code={code}): {e}\nstdout={stdout}\nstderr={stderr}")
    });
    (code, json, stderr)
}

fn wait_for_status<F>(status_path: &Path, timeout: Duration, predicate: F) -> Value
where
    F: Fn(&Value) -> bool,
{
    let deadline = Instant::now() + timeout;
    let mut last_seen: Option<Value> = None;
    while Instant::now() < deadline {
        if let Ok(text) = fs::read_to_string(status_path) {
            if let Ok(val) = serde_json::from_str::<Value>(text.trim()) {
                if predicate(&val) {
                    return val;
                }
                last_seen = Some(val);
            }
        }
        thread::sleep(Duration::from_millis(25));
    }
    panic!(
        "timed out waiting for status snapshot at {}; last={last_seen:?}",
        status_path.display()
    );
}

fn build_synthetic_room_world() -> Vec<[f64; 3]> {
    let mut pts = Vec::new();
    let step = 0.25_f64;

    // Floor (z = -0.5) and ceiling (z = 2.5)
    let mut x = -3.5;
    while x <= 3.5 + 1e-6 {
        let mut y = -3.0;
        while y <= 3.0 + 1e-6 {
            pts.push([x, y, -0.5]);
            pts.push([x, y, 2.5]);
            y += step;
        }
        x += step;
    }
    // Front/back walls (x = -3.5, +3.5)
    let mut y = -3.0;
    while y <= 3.0 + 1e-6 {
        let mut z = -0.5;
        while z <= 2.5 + 1e-6 {
            pts.push([-3.5, y, z]);
            pts.push([3.5, y, z]);
            z += step;
        }
        y += step;
    }
    // Left/right walls (y = -3.0, +3.0)
    let mut x = -3.5;
    while x <= 3.5 + 1e-6 {
        let mut z = -0.5;
        while z <= 2.5 + 1e-6 {
            pts.push([x, -3.0, z]);
            pts.push([x, 3.0, z]);
            z += step;
        }
        x += step;
    }
    // Off-center interior L-pillar to break rotational symmetry across 360 deg yaw.
    let mut z = -0.5;
    while z <= 2.5 + 1e-6 {
        let mut px = 1.4;
        while px <= 2.2 + 1e-6 {
            pts.push([px, 0.9, z]);
            pts.push([px, 1.7, z]);
            px += 0.2;
        }
        let mut py = 0.9;
        while py <= 1.7 + 1e-6 {
            pts.push([1.4, py, z]);
            pts.push([2.2, py, z]);
            py += 0.2;
        }
        let mut bx = -2.2;
        while bx <= -1.2 + 1e-6 {
            pts.push([bx, -1.6, z]);
            bx += 0.2;
        }
        z += 0.2;
    }
    pts
}

fn make_time(stamp_s: f64) -> msg::Time {
    let sec = stamp_s.floor() as i32;
    let nanosec = ((stamp_s - sec as f64).max(0.0) * 1.0e9) as u32;
    msg::Time { sec, nanosec }
}

fn make_imu_msg(stamp_s: f64, frame_id: &str, az: f64) -> msg::Imu {
    msg::Imu {
        header: msg::Header {
            stamp: make_time(stamp_s),
            frame_id: frame_id.to_owned(),
        },
        orientation: msg::Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        },
        linear_acceleration: msg::Vector3 {
            x: 0.0,
            y: 0.0,
            z: az,
        },
        ..msg::Imu::default()
    }
}

fn make_livox_frame(
    world_pts: &[[f64; 3]],
    x: f64,
    y: f64,
    z: f64,
    yaw: f64,
    stamp_s: f64,
) -> msg::LivoxFrame {
    let half = 0.5 * yaw;
    let r_wb = quat_wxyz_to_rot([half.cos(), 0.0, 0.0, half.sin()]).expect("valid quat");
    let mut points = Vec::with_capacity(world_pts.len() + 1);
    // Point 0 is skipped by default Livox intake (`skip_first = true`).
    points.push(msg::LivoxPoint {
        offset_time: 0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
        reflectivity: 0,
        tag: 0,
        line: 0,
    });
    for (idx, w) in world_pts.iter().enumerate() {
        let dx = w[0] - x;
        let dy = w[1] - y;
        let dz = w[2] - z;
        let bx = r_wb[0][0] * dx + r_wb[1][0] * dy + r_wb[2][0] * dz;
        let by = r_wb[0][1] * dx + r_wb[1][1] * dy + r_wb[2][1] * dz;
        let bz = r_wb[0][2] * dx + r_wb[1][2] * dy + r_wb[2][2] * dz;
        points.push(msg::LivoxPoint {
            offset_time: 0,
            x: bx as f32,
            y: by as f32,
            z: bz as f32,
            reflectivity: 42,
            tag: 0x00,
            line: (idx % 6) as u8,
        });
    }
    let point_num = points.len() as u32;
    msg::LivoxFrame {
        header: msg::Header {
            stamp: make_time(stamp_s),
            frame_id: "livox_frame".to_owned(),
        },
        timebase: (stamp_s * 1.0e9) as u64,
        point_num,
        lidar_id: 1,
        rsvd: [0; 3],
        points,
    }
}

fn feed_scans_over_zenoh(
    imu_pub: &lingtu_zenoh_bus::TypedPublisher<msg::Imu>,
    lidar_pub: &lingtu_zenoh_bus::TypedPublisher<msg::LivoxFrame>,
    world_pts: &[[f64; 3]],
    start_t: f64,
    poses: &[(f64, f64, f64, f64)],
) -> f64 {
    let g = 9.80665;
    let mut t = start_t;
    // Initial static IMU burst so ESKF initializes cleanly.
    for _ in 0..30 {
        imu_pub
            .publish(&make_imu_msg(t, "imu_link", g))
            .expect("publish init imu");
        t += 0.005;
    }
    thread::sleep(Duration::from_millis(60));

    for &(px, py, pz, yaw) in poses {
        // Continuous 200 Hz IMU covering scan_end_s (no synthetic IMU gap or uncovered tail scan).
        for _ in 0..20 {
            imu_pub
                .publish(&make_imu_msg(t, "imu_link", g))
                .expect("publish step imu");
            t += 0.005;
        }
        let scan_t = t - 0.005;
        let frame = make_livox_frame(world_pts, px, py, pz, yaw, scan_t);
        lidar_pub.publish(&frame).expect("publish lidar frame");
        // Give slamd's 50 Hz loop time to ingest each scan in order even under CPU load.
        thread::sleep(Duration::from_millis(100));
    }
    t
}

#[test]
fn slamd_cli_help_and_invalid_backend_exit_2() {
    let help = Command::new(env!("CARGO_BIN_EXE_slamd"))
        .arg("--help")
        .output()
        .expect("spawn slamd --help");
    assert_eq!(help.status.code(), Some(2));
    assert!(
        String::from_utf8_lossy(&help.stderr).contains("usage: slamd "),
        "stderr={}",
        String::from_utf8_lossy(&help.stderr)
    );

    let bad_backend = Command::new(env!("CARGO_BIN_EXE_slamd"))
        .args(["--backend", "fastlio"])
        .output()
        .expect("spawn slamd --backend fastlio");
    assert_eq!(bad_backend.status.code(), Some(2));
    assert!(
        String::from_utf8_lossy(&bad_backend.stderr).contains("unsupported SLAM backend"),
        "stderr={}",
        String::from_utf8_lossy(&bad_backend.stderr)
    );
}

#[test]
fn slamd_live_zenoh_mapping_snapshot_localization_and_bbs3d_e2e() {
    let dir = temp_dir("lingtu-slamd-e2e");
    let domain_id = test_domain(1);
    let domain_str = domain_id.to_string();
    let status_path = dir.join("slam.status.json");
    let stop_file = dir.join("slamd.stop");
    let config_path = dir.join("test_ltlio.yaml");
    let saved_map_dir = dir.join("captured_room");
    let saved_map_pcd = saved_map_dir.join("map.pcd");

    fs::write(
        &config_path,
        "\
imu_init_num: 20
acc_scale: 1.0
blind: 0.2
max_range: 30.0
point_filter_num: 1
scan_resolution: 0.2
map_resolution: 0.2
relocalization_max_fitness: 0.25
relocalization_min_inliers: 30
relocalization_min_evaluated_points: 30
online_mapping:
  enabled: true
  keyframe_distance_m: 0.10
  keyframe_angle_rad: 0.10
",
    )
    .expect("write test config");

    let slamd_args = vec![
        "--backend".to_owned(),
        "ltlio".to_owned(),
        "--mode".to_owned(),
        "mapping".to_owned(),
        "--config".to_owned(),
        config_path.to_string_lossy().into_owned(),
        "--domain-id".to_owned(),
        domain_str.clone(),
        "--status-json".to_owned(),
        status_path.to_string_lossy().into_owned(),
        "--status-json-hz".to_owned(),
        "20".to_owned(),
        "--tick-hz".to_owned(),
        "50".to_owned(),
        "--log-status-s".to_owned(),
        "0".to_owned(),
        "--track-against-map-period-s".to_owned(),
        "0".to_owned(),
        "--stop-file".to_owned(),
        stop_file.to_string_lossy().into_owned(),
    ];
    let slamd = SlamdProcess::spawn(&slamd_args, stop_file);

    // 1. Wait for atomic slam.status.json readiness snapshot.
    let boot_status = wait_for_status(&status_path, Duration::from_secs(10), |v| {
        v.get("alive").and_then(Value::as_bool) == Some(true)
    });
    assert_eq!(
        boot_status["schema_version"],
        "lingtu.slam.status_snapshot.v1"
    );
    assert_eq!(boot_status["source"], "cpp_cyclone_slam");
    assert_eq!(boot_status["backend"], "ltlio");
    assert_eq!(boot_status["mode"], "mapping");

    // 2. Open live Zenoh session (default SHM ON) and connect publishers & subscribers.
    let session = BusSession::open(domain_id, None).expect("open test zenoh session");
    let imu_pub = session
        .declare_typed_publisher::<msg::Imu>(topics::IMU.wire_key, topics::IMU.qos)
        .expect("declare imu pub");
    let lidar_pub = session
        .declare_typed_publisher::<msg::LivoxFrame>(
            topics::LIDAR_SCAN.wire_key,
            topics::LIDAR_SCAN.qos,
        )
        .expect("declare lidar pub");
    let snap_req_pub = session
        .declare_typed_publisher::<msg::SlamMapSnapshotRequest>(
            topics::SLAM_MAP_SNAPSHOT_REQUEST.wire_key,
            topics::SLAM_MAP_SNAPSHOT_REQUEST.qos,
        )
        .expect("declare map snapshot req pub");

    let odom_sub = session
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .expect("declare odom sub");
    let tf_sub = session
        .declare_typed_subscriber::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)
        .expect("declare tf sub");
    let reg_sub = session
        .declare_typed_subscriber::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .expect("declare registered cloud sub");
    let obs_sub = session
        .declare_typed_subscriber::<msg::MapObservation>(
            topics::MAP_OBSERVATION.wire_key,
            topics::MAP_OBSERVATION.qos,
        )
        .expect("declare map obs sub");
    let health_sub = session
        .declare_typed_subscriber::<msg::Text>(
            topics::LOCALIZATION_HEALTH.wire_key,
            topics::LOCALIZATION_HEALTH.qos,
        )
        .expect("declare health sub");
    let snap_ack_sub = session
        .declare_typed_subscriber::<msg::SlamMapSnapshotAck>(
            topics::SLAM_MAP_SNAPSHOT_ACK.wire_key,
            topics::SLAM_MAP_SNAPSHOT_ACK.qos,
        )
        .expect("declare map snapshot ack sub");

    let discover_deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < discover_deadline {
        if imu_pub.matched_subscribers() > 0
            && lidar_pub.matched_subscribers() > 0
            && snap_req_pub.matched_subscribers() > 0
            && odom_sub.matched_publishers() > 0
            && health_sub.matched_publishers() > 0
        {
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    assert!(imu_pub.matched_subscribers() > 0, "slamd imu sub not discovered");
    assert!(
        lidar_pub.matched_subscribers() > 0,
        "slamd lidar sub not discovered"
    );

    // 3. Publish one wrong-frame IMU message (must be rejected), then valid 3D room scans.
    imu_pub
        .publish(&make_imu_msg(1.0, "wrong_frame", 9.80665))
        .expect("publish bad-frame imu");
    thread::sleep(Duration::from_millis(40));

    let world_pts = build_synthetic_room_world();
    let mapping_poses = [
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        (0.06, 0.0, 0.0, 0.0),
        (0.12, 0.0, 0.0, 0.0),
        (0.18, 0.0, 0.0, 0.0),
        (0.24, 0.0, 0.0, 0.0),
    ];
    let mut t = feed_scans_over_zenoh(&imu_pub, &lidar_pub, &world_pts, 10.0, &mapping_poses);

    // 4. Verify live Zenoh outputs & slam.status.json.
    let map_status = wait_for_status(&status_path, Duration::from_secs(5), |v| {
        v.get("state").and_then(Value::as_str) == Some("TRACKING")
            && v.get("localization_quality").and_then(Value::as_f64).unwrap_or(0.0) > 0.0
            && v.get("registered_points").and_then(Value::as_u64).unwrap_or(0) > 50
            && v["global_mapping"]["keyframes"].as_u64().unwrap_or(0) >= 1
    });
    assert_eq!(map_status["has_odom"], true);
    assert!(
        map_status["imu_input"]["rejected_mismatch"]
            .as_u64()
            .unwrap_or(0)
            >= 1
    );
    assert!(
        map_status["imu_input"]["accepted_frames"]
            .as_u64()
            .unwrap_or(0)
            >= 30
    );

    let (odom_msg, _) = odom_sub
        .wait_take(Duration::from_secs(2))
        .expect("take odom")
        .expect("received /slam/odometry");
    assert_eq!(odom_msg.header.frame_id, "odom");
    assert_eq!(odom_msg.child_frame_id, "body");
    assert!(odom_msg.pose.pose.position.x.is_finite());

    let (tf_msg, _) = tf_sub
        .wait_take(Duration::from_secs(2))
        .expect("take tf")
        .expect("received /tf");
    assert!(!tf_msg.transforms.is_empty());
    assert_eq!(tf_msg.transforms[0].header.frame_id, "map");
    assert_eq!(tf_msg.transforms[0].child_frame_id, "odom");

    let (reg_msg, _) = reg_sub
        .wait_take(Duration::from_secs(2))
        .expect("take registered cloud")
        .expect("received /slam/registered_cloud");
    assert!(reg_msg.width > 50);

    let (obs_msg, _) = obs_sub
        .wait_take(Duration::from_secs(2))
        .expect("take map obs")
        .expect("received /slam/map_observation");
    assert!(obs_msg.observation_sequence > 0);
    assert!(obs_msg.scan.width > 50);
    assert_eq!(obs_msg.pose_state, "MAPPING");

    let mut latest_health = None;
    while let Ok(Some((h, _))) = health_sub.take() {
        latest_health = Some(h);
    }
    let health_msg = latest_health.unwrap_or_else(|| {
        health_sub
            .wait_take(Duration::from_secs(2))
            .expect("take health")
            .expect("received /slam/localization_health")
            .0
    });
    let health_json: Value = serde_json::from_str(&health_msg.data).expect("valid health json");
    assert_eq!(health_json["backend"], "cpp_cyclone_slam");
    assert_eq!(health_json["state"], "TRACKING");

    // 5. Live slamctl status RPC.
    let (code, status_rpc, _) = run_slamctl(&["status", "--domain-id", &domain_str, "--timeout-s", "5"]);
    assert_eq!(code, 0);
    assert_eq!(status_rpc["success"], true);
    assert_eq!(status_rpc["action"], "query_status");
    assert_eq!(status_rpc["relocalization_state"], "TRACKING");

    // 6. Live async SlamMapSnapshotRequest -> SlamMapSnapshotAck.
    let snap_req = msg::SlamMapSnapshotRequest {
        request_id: "e2e-snap-1".to_owned(),
        map_id: "captured_room".to_owned(),
        product_session_id: String::new(),
        output_path: saved_map_pcd.to_string_lossy().into_owned(),
        save_patches: true,
    };
    snap_req_pub
        .publish(&snap_req)
        .expect("publish map snapshot request");

    let snap_ack = {
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut got = None;
        while Instant::now() < deadline {
            if let Some((ack, _)) = snap_ack_sub
                .wait_take(Duration::from_millis(100))
                .expect("wait snapshot ack")
            {
                if ack.request_id == "e2e-snap-1" {
                    got = Some(ack);
                    break;
                }
            }
        }
        got.expect("received SlamMapSnapshotAck")
    };
    assert!(snap_ack.success, "snapshot ack failed: {}", snap_ack.message);
    assert!(snap_ack.healthy, "snapshot unhealthy: {}", snap_ack.health_message);
    assert!(snap_ack.point_count > 0);
    assert!(saved_map_pcd.is_file());
    assert!(saved_map_dir.join("poses.txt").is_file());
    assert!(saved_map_dir.join("patches").join("patch_000000.pcd").is_file());

    // 7. Mode switches via live slamctl: start-odometry -> start-mapping -> start-localization.
    let (code, odom_rpc, _) =
        run_slamctl(&["start-odometry", "--domain-id", &domain_str, "--timeout-s", "5"]);
    assert_eq!(code, 0);
    assert_eq!(odom_rpc["success"], true);
    wait_for_status(&status_path, Duration::from_secs(5), |v| {
        v.get("mode").and_then(Value::as_str) == Some("odometry")
    });

    let (code, map_rpc, _) =
        run_slamctl(&["start-mapping", "--domain-id", &domain_str, "--timeout-s", "5"]);
    assert_eq!(code, 0);
    assert_eq!(map_rpc["success"], true);
    wait_for_status(&status_path, Duration::from_secs(5), |v| {
        v.get("mode").and_then(Value::as_str) == Some("mapping")
    });

    let map_pcd_str = saved_map_pcd.to_string_lossy().into_owned();
    let (code, loc_rpc, _) = run_slamctl(&[
        "start-localization",
        &map_pcd_str,
        "--domain-id",
        &domain_str,
        "--timeout-s",
        "10",
    ]);
    assert_eq!(code, 0);
    assert_eq!(loc_rpc["success"], true);
    assert_eq!(loc_rpc["map_loaded"], true);
    wait_for_status(&status_path, Duration::from_secs(5), |v| {
        v.get("mode").and_then(Value::as_str) == Some("localization")
            && v.get("map_loaded").and_then(Value::as_bool) == Some(true)
    });

    // 8. Manual seeded relocalization at (0.35, 0.20, 0.0, yaw=0.15) with perturbed seed.
    let manual_pose = (0.35, 0.20, 0.0, 0.15);
    t = feed_scans_over_zenoh(
        &imu_pub,
        &lidar_pub,
        &world_pts,
        t + 1.0,
        &[manual_pose; 7],
    );
    wait_for_status(&status_path, Duration::from_secs(5), |v| {
        v.get("registered_points").and_then(Value::as_u64).unwrap_or(0) > 50
    });

    let (code, seeded_rpc, _) = run_slamctl(&[
        "relocalize",
        "--x",
        "0.50",
        "--y",
        "0.08",
        "--z",
        "0.0",
        "--yaw",
        "0.22",
        "--domain-id",
        &domain_str,
        "--timeout-s",
        "15",
    ]);
    assert_eq!(code, 0, "seeded relocalize failed: {seeded_rpc}");
    assert_eq!(seeded_rpc["success"], true);
    assert_eq!(seeded_rpc["engine"], "seeded_gicp");
    let sx = seeded_rpc["relocalization_map_body"]["x"].as_f64().unwrap();
    let sy = seeded_rpc["relocalization_map_body"]["y"].as_f64().unwrap();
    assert!(
        (sx - manual_pose.0).hypot(sy - manual_pose.1) < 0.20,
        "seeded relocalize residual too high: ({sx}, {sy}) vs ({}, {})",
        manual_pose.0,
        manual_pose.1
    );

    // 9. Cold-start kidnapped-robot pure-Rust BBS3D global relocalization (`bbs3d_gicp`)!
    // Reset frontend via start-odometry -> start-localization so odom starts fresh at (0,0,0)
    // while the robot physically stands far away & rotated 95 deg from all saved poses.
    let (code, _, _) =
        run_slamctl(&["start-odometry", "--domain-id", &domain_str, "--timeout-s", "5"]);
    assert_eq!(code, 0);
    let (code, load_rpc, _) = run_slamctl(&[
        "load-map",
        &map_pcd_str,
        "--domain-id",
        &domain_str,
        "--timeout-s",
        "10",
    ]);
    assert_eq!(code, 0);
    assert_eq!(load_rpc["success"], true);
    assert_eq!(load_rpc["map_loaded"], true);
    let (code, _, _) = run_slamctl(&[
        "start-localization",
        &map_pcd_str,
        "--domain-id",
        &domain_str,
        "--timeout-s",
        "10",
    ]);
    assert_eq!(code, 0);

    let global_pose = (-1.10, 0.75, 0.0, 1.65);
    let _ = feed_scans_over_zenoh(
        &imu_pub,
        &lidar_pub,
        &world_pts,
        t + 2.0,
        &[global_pose; 7],
    );
    wait_for_status(&status_path, Duration::from_secs(5), |v| {
        v.get("registered_points").and_then(Value::as_u64).unwrap_or(0) > 50
            && v.get("mode").and_then(Value::as_str) == Some("localization")
    });

    let (code, global_rpc, _) = run_slamctl(&[
        "global-relocalize",
        "--domain-id",
        &domain_str,
        "--timeout-s",
        "25",
    ]);
    assert_eq!(code, 0, "global BBS3D relocalize failed: {global_rpc}");
    assert_eq!(global_rpc["success"], true);
    assert_eq!(global_rpc["engine"], "bbs3d_gicp");
    let gx = global_rpc["relocalization_map_body"]["x"].as_f64().unwrap();
    let gy = global_rpc["relocalization_map_body"]["y"].as_f64().unwrap();
    assert!(
        (gx - global_pose.0).hypot(gy - global_pose.1) < 0.25,
        "BBS3D global relocalize residual too high: ({gx}, {gy}) vs ({}, {})",
        global_pose.0,
        global_pose.1
    );

    // 10. Graceful shutdown returns exit code 0.
    let exit_code = slamd.stop_gracefully();
    assert_eq!(exit_code, 0, "slamd did not exit cleanly");

    let _ = fs::remove_dir_all(&dir);
}
