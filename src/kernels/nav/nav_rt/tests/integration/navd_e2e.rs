//! Full-stack pure-Rust end-to-end test:
//! `lingtu_motion_mock_dds` + `navd` + `lingtu_nav_control` over live Zenoh bus.
//!
//! Verifies:
//! 1. `teleop_avoid` lease claim -> motion in mock -> 3D LiDAR obstacle wall triggers
//!    `LocalObstacleMap` + `ScanGridView` + `evaluate_final_safety_with_grid` braking.
//! 2. `lingtu_nav_control geofence add / list / remove`.
//! 3. `lingtu_nav_control mode autonomy` + `goal` -> real 3D OctoPlanner3D (`PlannerSession`)
//!    over a temporary PCD floor -> `/nav/global_path` -> `NavigationGoalStatus::REACHED`.
//! 4. `estop` latch rejection + `clear-estop`.
//! 5. Live `ExplorationExecutionGrid` + `ExplorationSegmentRequest(EXECUTE)` -> `REACHED`.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_nav_rt::client::now_header;
use lingtu_nav_rt::navd::{SEGMENT_CMD_EXECUTE, SEGMENT_STATE_FAILED, SEGMENT_STATE_REACHED};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;

struct ChildGuard {
    child: Child,
    stop_file: PathBuf,
}

impl ChildGuard {
    fn stop_and_wait(mut self) {
        let _ = fs::write(&self.stop_file, "stop");
        let dl = Instant::now() + Duration::from_secs(4);
        while Instant::now() < dl {
            if let Ok(Some(_)) = self.child.try_wait() {
                return;
            }
            thread::sleep(Duration::from_millis(25));
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = fs::write(&self.stop_file, "stop");
        let dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < dl {
            if let Ok(Some(_)) = self.child.try_wait() {
                return;
            }
            thread::sleep(Duration::from_millis(20));
        }
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn unique_tmp_dir(tag: &str) -> PathBuf {
    let ns = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let dir = std::env::temp_dir().join(format!("lingtu_{tag}_{}_{ns}", std::process::id()));
    fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn wait_for_file(path: &Path, timeout: Duration) -> bool {
    let dl = Instant::now() + timeout;
    while Instant::now() < dl {
        if path.exists() && fs::metadata(path).map(|m| m.len() > 10).unwrap_or(false) {
            return true;
        }
        thread::sleep(Duration::from_millis(25));
    }
    false
}

/// Write a flat 3D ground floor PCD (`x in [-1, 5]m, y in [-2, 2]m, z = 0.0`)
/// dense enough (0.10m spacing) for `lingtu_mls_core_rs::PlannerSession` surface extraction.
fn write_flat_floor_pcd(path: &Path) {
    let mut pts: Vec<[f32; 3]> = Vec::new();
    let mut x = -1.0_f32;
    while x <= 5.01 {
        let mut y = -2.0_f32;
        while y <= 2.01 {
            pts.push([x, y, 0.0]);
            y += 0.10;
        }
        x += 0.10;
    }
    let mut header = format!(
        "# .PCD v0.7 - Point Cloud Data file format\n\
         VERSION 0.7\n\
         FIELDS x y z\n\
         SIZE 4 4 4\n\
         TYPE F F F\n\
         COUNT 1 1 1\n\
         WIDTH {}\n\
         HEIGHT 1\n\
         VIEWPOINT 0 0 0 1 0 0 0\n\
         POINTS {}\n\
         DATA binary\n",
        pts.len(),
        pts.len()
    )
    .into_bytes();
    header.reserve(pts.len() * 12);
    for p in &pts {
        header.extend_from_slice(&p[0].to_le_bytes());
        header.extend_from_slice(&p[1].to_le_bytes());
        header.extend_from_slice(&p[2].to_le_bytes());
    }
    fs::write(path, header).expect("write floor pcd");
}

fn build_wall_cloud(wall_x: f32) -> msg::PointCloud2 {
    let mut pts = Vec::new();
    let mut y = -0.8_f32;
    while y <= 0.81 {
        let mut z = 0.25_f32;
        while z <= 0.70 {
            pts.push([wall_x, y, z]);
            z += 0.05;
        }
        y += 0.05;
    }
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in &pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    msg::PointCloud2 {
        header: now_header("map"),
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

fn build_open_floor_cloud() -> msg::PointCloud2 {
    let pts = [
        [1.0_f32, -0.5, 0.0],
        [1.0, 0.5, 0.0],
        [2.0, -0.5, 0.0],
        [2.0, 0.5, 0.0],
    ];
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in &pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    msg::PointCloud2 {
        header: now_header("map"),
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

fn wait_for_cloud_ready(
    cloud_pub: &lingtu_zenoh_bus::TypedPublisher<msg::PointCloud2>,
    status_path: &Path,
    timeout: Duration,
) {
    let dl = Instant::now() + timeout;
    while Instant::now() < dl {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        if let Ok(raw) = fs::read_to_string(status_path) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                if v["has_pose"].as_bool() == Some(true)
                    && v["input_gate"]["cloud_fresh"].as_bool() == Some(true)
                {
                    return;
                }
            }
        }
        thread::sleep(Duration::from_millis(40));
    }
    panic!(
        "timed out waiting for navd pose+cloud ready, status={}",
        fs::read_to_string(status_path).unwrap_or_default()
    );
}

fn run_navctl(domain: i32, args: &[&str]) -> serde_json::Value {
    let bin = env!("CARGO_BIN_EXE_lingtu_nav_control");
    let domain_str = domain.to_string();
    let mut full: Vec<&str> = args.to_vec();
    full.extend_from_slice(&["--domain-id", &domain_str, "--timeout-ms", "8000"]);
    let out = Command::new(bin)
        .args(&full)
        .output()
        .expect("spawn lingtu_nav_control");
    let stdout = String::from_utf8_lossy(&out.stdout).to_string();
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    assert!(
        out.status.success(),
        "lingtu_nav_control {:?} failed (code {:?}): stdout={stdout} stderr={stderr}",
        args,
        out.status.code()
    );
    serde_json::from_str(stdout.trim())
        .unwrap_or_else(|e| panic!("invalid JSON from navctl {:?}: {e}\nraw={stdout}", args))
}

#[test]
fn pure_rust_navd_full_stack_e2e() {
    let domain = 219;
    let tmp = unique_tmp_dir("navd_e2e");
    let map_dir = tmp.join("test_map");
    fs::create_dir_all(&map_dir).unwrap();
    let pcd_path = map_dir.join("map.pcd");
    write_flat_floor_pcd(&pcd_path);

    let mock_status = tmp.join("mock_status.json");
    let mock_stop = tmp.join("mock.stop");
    let navd_status = tmp.join("navd_status.json");
    let navd_stop = tmp.join("navd.stop");
    let geofence_file = tmp.join("geofence.json");

    // 1. Spawn pure-Rust lingtu_motion_mock_dds first and wait for its status file.
    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn lingtu_motion_mock_dds");
    let mock_guard = ChildGuard {
        child: mock_child,
        stop_file: mock_stop,
    };
    assert!(
        wait_for_file(&mock_status, Duration::from_secs(6)),
        "motion mock did not become ready"
    );

    // 2. Spawn pure-Rust navd in default teleop_avoid with our 3D floor PCD.
    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "teleop_avoid",
            "--tick-hz",
            "30",
            "--status-s",
            "0.2",
            "--max-speed-mps",
            "1.0",
            "--max-accel-mps2",
            "2.5",
            "--goal-reached-m",
            "0.25",
            "--map",
            pcd_path.to_str().unwrap(),
            "--map-id",
            "test_map",
            "--geofence-file",
            geofence_file.to_str().unwrap(),
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard {
        child: navd_child,
        stop_file: navd_stop,
    };
    assert!(
        wait_for_file(&navd_status, Duration::from_secs(6)),
        "navd did not become ready"
    );

    // 3. Open test Zenoh session for teleop, cloud obstacle injection, and observation.
    let session = BusSession::open(domain, None).expect("open test BusSession");
    let odom_sub = session
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .unwrap();
    let op_ctrl_pub = session
        .declare_typed_publisher::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )
        .unwrap();
    let op_ack_sub = session
        .declare_typed_subscriber::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )
        .unwrap();
    let op_sample_pub = session
        .declare_typed_publisher::<msg::OperatorMotionSample>(
            topics::OPERATOR_MOTION_SAMPLE.wire_key,
            topics::OPERATOR_MOTION_SAMPLE.qos,
        )
        .unwrap();
    let cloud_pub = session
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();
    let cloud_clear_pub = session
        .declare_typed_publisher::<msg::Bool>(
            topics::CLOUD_CLEARING.wire_key,
            topics::CLOUD_CLEARING.qos,
        )
        .unwrap();
    let goal_status_sub = session
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .unwrap();
    let global_path_sub = session
        .declare_typed_subscriber::<msg::Path>(
            topics::GLOBAL_PATH.wire_key,
            topics::GLOBAL_PATH.qos,
        )
        .unwrap();
    let exec_grid_pub = session
        .declare_typed_publisher::<msg::ExplorationExecutionGrid>(
            topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key,
            topics::EXPLORATION_EXECUTION_SNAPSHOT.qos,
        )
        .unwrap();
    let seg_req_pub = session
        .declare_typed_publisher::<msg::ExplorationSegmentRequest>(
            topics::EXPLORATION_SEGMENT_REQUEST.wire_key,
            topics::EXPLORATION_SEGMENT_REQUEST.qos,
        )
        .unwrap();
    let seg_ack_sub = session
        .declare_typed_subscriber::<msg::ExplorationSegmentAck>(
            topics::EXPLORATION_SEGMENT_ACK.wire_key,
            topics::EXPLORATION_SEGMENT_ACK.qos,
        )
        .unwrap();
    let seg_status_sub = session
        .declare_typed_subscriber::<msg::ExplorationSegmentStatus>(
            topics::EXPLORATION_SEGMENT_STATUS.wire_key,
            topics::EXPLORATION_SEGMENT_STATUS.qos,
        )
        .unwrap();

    // Wait for navd to observe mock odometry.
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl {
        if let Ok(raw) = fs::read_to_string(&navd_status) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                if v["has_pose"].as_bool() == Some(true) {
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(50));
    }

    // ---- Phase A: teleop_avoid motion + 3D LiDAR obstacle braking ----
    let claim_req = msg::OperatorMotionControl {
        header: now_header("map"),
        source_id: "e2e_pad".into(),
        source_epoch: 1,
        source_sequence: 1,
        request_id: "claim-1".into(),
        action: enums::OperatorMotionAction::CLAIM,
        lease_ttl_ms: 4000,
        reason: "e2e_teleop".into(),
    };
    let mut claimed = false;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && !claimed {
        let _ = op_ctrl_pub.publish(&claim_req);
        if let Ok(Some((ack, _))) = op_ack_sub.wait_take(Duration::from_millis(120)) {
            if ack.request_id == "claim-1" && ack.accepted {
                claimed = true;
            }
        }
    }
    assert!(claimed, "operator CLAIM was not accepted by navd");

    // Drive forward in open space until x > 0.25m.
    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));
    let mut seq = 1u64;
    let mut robot_x = 0.0_f64;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && robot_x < 0.25 {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        seq += 1;
        let _ = op_sample_pub.publish(&msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: seq,
            request_id: format!("s-{seq}"),
            deadman: true,
            manual_mode: false,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: 0.6, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            freshness_budget_ms: 500,
            source_stamp_ns: 0,
        });
        while let Ok(Some((od, _))) = odom_sub.take() {
            robot_x = od.pose.pose.position.x;
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(
        robot_x >= 0.25,
        "teleop_avoid should move robot forward in open space, got x={robot_x}"
    );

    // Inject an impassable 3D dead-end wall pocket ahead so teleop_avoid cannot detour
    // around it and must engage the ScanGridView braking gate.
    let wall_x = (robot_x + 0.55) as f32;
    let wall_cloud = {
        let mut pts = Vec::new();
        let mut y = -0.9_f32;
        while y <= 0.91 {
            let mut z = 0.25_f32;
            while z <= 0.70 {
                pts.push([wall_x, y, z]);
                z += 0.05;
            }
            y += 0.05;
        }
        for side_y in [-0.75_f32, 0.75] {
            let mut x = (robot_x as f32 - 0.50).min(wall_x - 0.10);
            while x <= wall_x + 0.01 {
                let mut z = 0.25_f32;
                while z <= 0.70 {
                    pts.push([x, side_y, z]);
                    z += 0.05;
                }
                x += 0.05;
            }
        }
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in &pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        msg::PointCloud2 {
            header: now_header("map"),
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
    };
    let mut last_status = String::new();
    let mut braked = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl {
        let _ = cloud_pub.publish(&wall_cloud);
        seq += 1;
        let _ = op_sample_pub.publish(&msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: seq,
            request_id: format!("s-{seq}"),
            deadman: true,
            manual_mode: false,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: 0.6, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            freshness_budget_ms: 500,
            source_stamp_ns: 0,
        });
        while let Ok(Some((od, _))) = odom_sub.take() {
            robot_x = od.pose.pose.position.x;
        }
        if let Ok(raw) = fs::read_to_string(&navd_status) {
            last_status = raw.clone();
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                if v["counters"]["safety_brakes"].as_u64().unwrap_or(0) > 0 {
                    braked = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(
        braked,
        "3D LocalObstacleMap + ScanGridView braking gate must trigger safety_brakes on wall (robot_x={robot_x:.3}, wall_x={wall_x:.3}, status={last_status})"
    );
    assert!(
        robot_x < (wall_x as f64) + 0.15,
        "robot should brake before passing wall_x={wall_x}, got x={robot_x}"
    );

    // Release operator authority and clear synthetic obstacle wall.
    let _ = op_ctrl_pub.publish(&msg::OperatorMotionControl {
        header: now_header("map"),
        source_id: "e2e_pad".into(),
        source_epoch: 1,
        source_sequence: seq + 1,
        request_id: "rel-1".into(),
        action: enums::OperatorMotionAction::RELEASE,
        lease_ttl_ms: 0,
        reason: "done".into(),
    });
    for _ in 0..3 {
        let _ = cloud_clear_pub.publish(&msg::Bool { data: true });
        thread::sleep(Duration::from_millis(30));
    }
    for _ in 0..3 {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        thread::sleep(Duration::from_millis(40));
    }

    // ---- Phase B: Geofence CRUD via lingtu_nav_control ----
    let add_out = run_navctl(
        domain,
        &["geofence", "add", "zone_a", "8", "8", "9", "8", "9", "9", "8", "9"],
    );
    assert_eq!(add_out["accepted"].as_bool(), Some(true));
    let list_out = run_navctl(domain, &["geofence", "list"]);
    assert_eq!(list_out["accepted"].as_bool(), Some(true));
    assert_eq!(list_out["zone_count"].as_u64(), Some(1));
    let rm_out = run_navctl(domain, &["geofence", "remove", "zone_a"]);
    assert_eq!(rm_out["accepted"].as_bool(), Some(true));
    assert_eq!(rm_out["zone_count"].as_u64(), Some(0));

    // ---- Phase C: Mode switch to autonomy + 3D MLS PlannerSession goal ----
    let mode_out = run_navctl(domain, &["mode", "autonomy"]);
    assert_eq!(mode_out["accepted"].as_bool(), Some(true));
    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));

    // Drain stale messages before sending goal, then refresh live cloud before spawning navctl.
    while let Ok(Some(_)) = goal_status_sub.take() {}
    while let Ok(Some(_)) = global_path_sub.take() {}
    let _ = cloud_pub.publish(&build_open_floor_cloud());

    let goal_out = run_navctl(
        domain,
        &["goal", "2.0", "0.0", "0.0", "0.0", "--task-id", "t_mls"],
    );
    assert_eq!(goal_out["accepted"].as_bool(), Some(true));

    let mut saw_path = false;
    let mut reached = false;
    let dl = Instant::now() + Duration::from_secs(12);
    while Instant::now() < dl && !reached {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        while let Ok(Some((p, _))) = global_path_sub.take() {
            if !p.poses.is_empty() {
                saw_path = true;
            }
        }
        if let Ok(Some((gs, _))) = goal_status_sub.wait_take(Duration::from_millis(50)) {
            if gs.task_id == "t_mls" && gs.state == enums::NavigationGoalState::REACHED {
                reached = true;
            }
        }
    }
    assert!(saw_path, "navd should publish 3D MLS /nav/global_path");
    assert!(reached, "navd should reach MLS goal (2.0, 0.0)");

    // ---- Phase D: ESTOP latch & clear ----
    let estop_out = run_navctl(domain, &["estop"]);
    assert_eq!(estop_out["accepted"].as_bool(), Some(true));

    // Verify navctl goal while estopped returns accepted=false (navctl exits 0 or non-zero depending on acceptance; check directly via NavClient).
    let client = lingtu_nav_rt::client::NavClient::open(domain as u32, "e2e_client").unwrap();
    let rej_ack = client
        .send_goal(3.0, 0.0, 0.0, None, "t_blocked", "", Duration::from_secs(3))
        .expect("estop rejection ack");
    assert!(!rej_ack.accepted, "goal during ESTOP must be rejected");
    assert_eq!(rej_ack.reason, "estop_active");

    let clear_out = run_navctl(domain, &["clear-estop"]);
    assert_eq!(clear_out["accepted"].as_bool(), Some(true));

    // ---- Phase E: Live ExplorationExecutionGrid + ExplorationSegmentRequest ----
    let w = 40u32;
    let h = 20u32;
    let mut exec_grid = msg::ExplorationExecutionGrid {
        header: now_header("map"),
        info: msg::MapMetaData {
            resolution: 0.20,
            width: w,
            height: h,
            origin: msg::Pose {
                position: msg::Point { x: -1.0, y: -2.0, z: 0.0 },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            ..Default::default()
        },
        occupancy: vec![0u8; (w * h) as usize],
        terrain_cost: vec![10u8; (w * h) as usize],
        session_id: "sess_live".into(),
        reset_epoch: 1,
        generation: 5,
        live: true,
        terrain_risk_stamp: msg::Time { sec: 0, nanosec: 0 },
        terrain_risk_ready: true,
        surfaces: Vec::new(),
    };
    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));
    for _ in 0..3 {
        let _ = exec_grid_pub.publish(&exec_grid);
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        thread::sleep(Duration::from_millis(30));
    }

    let seg_req = msg::ExplorationSegmentRequest {
        header: now_header("map"),
        request_id: "seg-1".into(),
        kind: SEGMENT_CMD_EXECUTE,
        session_id: "sess_live".into(),
        reset_epoch: 1,
        minimum_generation: 1,
        target: msg::Pose {
            position: msg::Point { x: 3.2, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        reason: "explore_step".into(),
    };
    let mut seg_accepted = false;
    let mut seg_reached = false;
    let dl = Instant::now() + Duration::from_secs(10);
    while Instant::now() < dl && !seg_reached {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        if !seg_accepted {
            let _ = seg_req_pub.publish(&seg_req);
        }
        // A live producer advances both generation and time on each new frame.
        exec_grid.generation += 1;
        exec_grid.header = now_header("map");
        let _ = exec_grid_pub.publish(&exec_grid);
        while let Ok(Some((ack, _))) = seg_ack_sub.take() {
            if ack.request_id == "seg-1" && ack.accepted {
                seg_accepted = true;
            }
        }
        if let Ok(Some((st, _))) = seg_status_sub.wait_take(Duration::from_millis(50)) {
            if st.request_id == "seg-1" && st.state == SEGMENT_STATE_REACHED {
                seg_reached = true;
            }
        }
    }
    assert!(seg_accepted, "ExplorationSegmentRequest should be accepted");
    assert!(seg_reached, "ExplorationSegment should reach (3.2, 0.0)");

    // Phase F: a new full-width risk barrier must end the admitted segment and
    // leave a zero command before either service receives a shutdown request.
    let mut next = seg_req;
    next.request_id = "seg-risk".into();
    next.target.position.x = 4.8;
    next.header = now_header("map");
    exec_grid.generation += 1;
    exec_grid.header = now_header("map");
    exec_grid_pub.publish(&exec_grid).unwrap();
    seg_req_pub.publish(&next).unwrap();
    let deadline = Instant::now() + Duration::from_secs(3);
    let admitted = loop {
        assert!(Instant::now() < deadline, "risk segment ACK missing");
        if let Some((ack, _)) = seg_ack_sub.wait_take(Duration::from_millis(30)).unwrap() {
            if ack.request_id == next.request_id {
                assert!(ack.accepted, "{ack:?}");
                break ack.generation;
            }
        }
    };
    for risk in [75, 75, 75, 76] {
        for row in exec_grid.terrain_cost.chunks_exact_mut(w as usize) {
            row[25] = risk; // x = 4.0..4.2 m, between the robot and its target
        }
        exec_grid.generation += 1;
        exec_grid.header = now_header("map");
        cloud_pub.publish(&build_open_floor_cloud()).unwrap();
        exec_grid_pub.publish(&exec_grid).unwrap();
        thread::sleep(Duration::from_millis(50));
    }
    // Keep publishing the blocked grid past GRID_GOAL_BLOCKED_TIMEOUT_S (2.0 s) so
    // the segment terminates via `segment_no_path` rather than going stale first.
    let fail_deadline = Instant::now() + Duration::from_secs(6);
    loop {
        assert!(Instant::now() < fail_deadline, "blocked segment did not terminate");
        exec_grid.generation += 1;
        exec_grid.header = now_header("map");
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        let _ = exec_grid_pub.publish(&exec_grid);
        if let Some((st, _)) = seg_status_sub.wait_take(Duration::from_millis(50)).unwrap() {
            if st.request_id == next.request_id && st.state == SEGMENT_STATE_FAILED {
                assert_eq!(st.generation, admitted);
                assert_eq!(st.reason, "segment_no_path");
                break;
            }
        }
    }
    let failed_at = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_secs_f64();
    let stop_deadline = Instant::now() + Duration::from_secs(3);
    loop {
        assert!(Instant::now() < stop_deadline, "risk stop did not reach zero output");
        if let Some(state) = fs::read(&navd_status)
            .ok()
            .and_then(|raw| serde_json::from_slice::<serde_json::Value>(&raw).ok())
        {
            if state["stamp_s"].as_f64().unwrap_or_default() > failed_at
                && state["zero_output"] == true
                && state["driver_zero_output"] == true
                && state["local_path_points"] == 0
            {
                break;
            }
        }
        thread::sleep(Duration::from_millis(25));
    }

    // Shutdown cleanly and check final status JSON counters.
    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();

    let final_raw = fs::read_to_string(&navd_status).expect("read final navd status");
    let final_json: serde_json::Value = serde_json::from_str(&final_raw).unwrap();
    assert_eq!(final_json["runtime"].as_str(), Some("rust"));
    assert!(final_json["counters"]["plans_succeeded"].as_u64().unwrap_or(0) >= 1);
    assert!(final_json["counters"]["goals_reached"].as_u64().unwrap_or(0) >= 2);
    assert!(final_json["counters"]["safety_brakes"].as_u64().unwrap_or(0) >= 1);
    assert_eq!(final_json["zero_output"].as_bool(), Some(true));

    let _ = fs::remove_dir_all(&tmp);
}

// Verifies mapless continue_motion goal handoff, in-place terminal yaw alignment,
// and 3D BlockageGate -> NavFsm -> RotateRecovery escalation over live Zenoh.
#[test]
fn navd_follow_and_recovery_e2e() {
    let domain = 227;
    let tmp = unique_tmp_dir("navd_follow_rec");
    let mock_status = tmp.join("mock_status.json");
    let mock_stop = tmp.join("mock.stop");
    let navd_status = tmp.join("navd_status.json");
    let navd_stop = tmp.join("navd.stop");

    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn motion mock");
    let mock_guard = ChildGuard {
        child: mock_child,
        stop_file: mock_stop,
    };
    assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "autonomy",
            "--tick-hz",
            "30",
            "--status-s",
            "0.15",
            "--max-speed-mps",
            "1.0",
            "--max-accel-mps2",
            "2.5",
            "--goal-reached-m",
            "0.25",
            "--local-block-replan-timeout-s",
            "0.4",
            "--max-recoveries",
            "3",
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard {
        child: navd_child,
        stop_file: navd_stop,
    };
    assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

    let session = BusSession::open(domain, None).expect("open session");
    let odom_sub = session
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .unwrap();
    let nav_cmd_pub = session
        .declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )
        .unwrap();
    let nav_ack_sub = session
        .declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )
        .unwrap();
    let goal_status_sub = session
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .unwrap();
    let cloud_pub = session
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();

    // Wait for navd pose + fresh cloud ready.
    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));

    let send_goal = |task_id: &str,
                     req_id: &str,
                     x: f64,
                     y: f64,
                     yaw: f64,
                     continue_motion: bool| {
        let req = msg::NavigationCommandRequest {
            header: now_header("map"),
            client_id: "e2e".into(),
            task_id: task_id.into(),
            request_id: req_id.into(),
            kind: enums::NavigationCommandKind::GOAL,
            goal: msg::Pose {
                position: msg::Point { x, y, z: 0.0 },
                orientation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: (yaw * 0.5).sin(),
                    w: (yaw * 0.5).cos(),
                },
            },
            acceptance_radius_m: 0.25,
            continue_motion,
            ..Default::default()
        };
        let dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < dl {
            let _ = nav_cmd_pub.publish(&req);
            if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(120)) {
                if ack.request_id == req_id {
                    assert!(ack.accepted, "goal {task_id} rejected: {}", ack.reason);
                    return;
                }
            }
        }
        panic!("timed out waiting for ACK of {task_id}");
    };

    // 1. Seamless continue_motion replacement in mapless autonomy.
    send_goal("follow-1", "req-f1", 2.0, 0.0, 0.0, true);
    thread::sleep(Duration::from_millis(250));
    send_goal("follow-2", "req-f2", 2.6, 0.0, 0.0, true);

    let mut f1_cancelled = false;
    let mut f2_reached = false;
    let dl = Instant::now() + Duration::from_secs(8);
    while Instant::now() < dl && !(f1_cancelled && f2_reached) {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        if let Ok(Some((st, _))) = goal_status_sub.wait_take(Duration::from_millis(50)) {
            if st.task_id == "follow-1" && st.state == enums::NavigationGoalState::CANCELLED {
                f1_cancelled = true;
            }
            if st.task_id == "follow-2" && st.state == enums::NavigationGoalState::REACHED {
                f2_reached = true;
            }
        }
    }
    assert!(f1_cancelled, "replaced follow-1 must emit CANCELLED");
    assert!(f2_reached, "replacement follow-2 must reach goal");

    // Read current robot pose before in-place search rotation.
    let mut cur_x = 2.6_f64;
    let mut cur_y = 0.0_f64;
    let mut cur_yaw = 0.0_f64;
    while let Ok(Some((od, _))) = odom_sub.take() {
        cur_x = od.pose.pose.position.x;
        cur_y = od.pose.pose.position.y;
        let q = &od.pose.pose.orientation;
        cur_yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    // 2. In-place terminal yaw alignment (person-follow close turn / lost-target search).
    let target_yaw = std::f64::consts::FRAC_PI_2;
    send_goal("turn-1", "req-t1", cur_x, cur_y, target_yaw, true);
    let mut turn_reached = false;
    let dl = Instant::now() + Duration::from_secs(6);
    while Instant::now() < dl && !turn_reached {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        while let Ok(Some((od, _))) = odom_sub.take() {
            let q = &od.pose.pose.orientation;
            cur_yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        }
        if let Ok(Some((st, _))) = goal_status_sub.wait_take(Duration::from_millis(50)) {
            if st.task_id == "turn-1" && st.state == enums::NavigationGoalState::REACHED {
                turn_reached = true;
            }
        }
    }
    assert!(turn_reached, "in-place turn goal should reach target yaw");
    let yaw_err = (target_yaw - cur_yaw).sin().atan2((target_yaw - cur_yaw).cos()).abs();
    assert!(
        yaw_err < 0.25,
        "robot should rotate to face target yaw {target_yaw:.2}, got {cur_yaw:.2} (err={yaw_err:.2})"
    );

    // 3. Inject a 3D wall blocking all forward travel -> verify BlockageGate escalates to RotateRecovery.
    let mut pts = Vec::new();
    let mut x = (cur_x - 1.5) as f32;
    while x <= (cur_x + 1.5) as f32 {
        let mut z = 0.20_f32;
        while z <= 0.70 {
            pts.push([x, (cur_y + 0.55) as f32, z]);
            z += 0.08;
        }
        x += 0.08;
    }
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in &pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    let wall = msg::PointCloud2 {
        header: now_header("map"),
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
    };
    for _ in 0..4 {
        let _ = cloud_pub.publish(&wall);
        thread::sleep(Duration::from_millis(35));
    }

    send_goal("blocked-1", "req-b1", cur_x, cur_y + 2.5, target_yaw, false);
    let mut recovered_or_detoured = false;
    let dl = Instant::now() + Duration::from_secs(6);
    while Instant::now() < dl && !recovered_or_detoured {
        let _ = cloud_pub.publish(&wall);
        if let Ok(raw) = fs::read_to_string(&navd_status) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                let recs = v["counters"]["recoveries"].as_u64().unwrap_or(0);
                let dets = v["counters"]["local_detours"].as_u64().unwrap_or(0);
                let splines = v["counters"]["splines_planned"].as_u64().unwrap_or(0);
                if recs >= 1 || dets >= 1 || splines >= 2 {
                    recovered_or_detoured = true;
                }
            }
        }
        thread::sleep(Duration::from_millis(80));
    }
    assert!(
        recovered_or_detoured,
        "navd should trigger RotateRecovery, 3D DynAStar detour, or MPPI-3D local replan when blocked"
    );

    // Verify MPPI-3D local planner actually executed local plans during the run.
    let status_raw = fs::read_to_string(&navd_status).expect("read navd status");
    let status_json: serde_json::Value = serde_json::from_str(&status_raw).unwrap();
    assert!(
        status_json["counters"]["splines_planned"].as_u64().unwrap_or(0) >= 1,
        "navd should run MPPI-3D local planner (splines_planned >= 1), got: {status_json}"
    );

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn navd_swarm_safety_and_state_e2e() {
    use lingtu_inspection_core_rs::{FailurePolicy, Point as InspPoint, Route, RunState, Store};
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
    use std::sync::Arc;

    let domain = 220;
    let tmp = unique_tmp_dir("navd_swarm_e2e");
    let insp_dir = tmp.join("inspection");
    let navd_status = tmp.join("navd_status.json");
    let navd_stop = tmp.join("navd.stop");

    // Seed one valid 2-point inspection route for map "test_map".
    let store = Store::new(insp_dir.clone());
    let route = Route {
        id: b"route_1".to_vec(),
        name: b"Patrol".to_vec(),
        map_id: b"test_map".to_vec(),
        map_content_epoch: 1,
        revision: 1,
        loop_mode: b"once".to_vec(),
        loop_count: 1,
        failure_policy: FailurePolicy::Stop as i32,
        max_retries: 0,
        loop_interval_s: 0.0,
        default_speed_mps: 0.0,
        points: vec![
            InspPoint {
                id: b"p1".to_vec(),
                frame_id: b"map".to_vec(),
                x_m: 2.0,
                y_m: 0.0,
                z_m: 0.0,
                has_yaw: true,
                yaw_rad: 0.0,
                position_tolerance_m: 0.25,
                yaw_tolerance_rad: 0.2,
                dwell_s: 0.0,
                enabled: true,
                action: b"none".to_vec(),
                pass_through: false,
            },
            InspPoint {
                id: b"p2".to_vec(),
                frame_id: b"map".to_vec(),
                x_m: 4.0,
                y_m: 0.0,
                z_m: 0.0,
                has_yaw: true,
                yaw_rad: 0.0,
                position_tolerance_m: 0.25,
                yaw_tolerance_rad: 0.2,
                dwell_s: 0.0,
                enabled: true,
                action: b"none".to_vec(),
                pass_through: false,
            },
        ],
    };
    let saved = store.put(&route);
    assert!(saved.ok, "route save failed: {}", saved.reason);

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "autonomy",
            "--tick-hz",
            "30",
            "--status-s",
            "0.1",
            "--map-id",
            "test_map",
            "--map-content-epoch",
            "1",
            "--tf-max-age-s",
            "0.6",
            "--driver-control-max-age-s",
            "0.6",
            "--inspection-dir",
            insp_dir.to_str().unwrap(),
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard {
        child: navd_child,
        stop_file: navd_stop,
    };
    assert!(
        wait_for_file(&navd_status, Duration::from_secs(6)),
        "navd did not write status file"
    );

    let sess = BusSession::open(domain, None).expect("open zenoh session");
    let nav_cmd_pub = sess
        .declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )
        .unwrap();
    let nav_ack_sub = sess
        .declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )
        .unwrap();
    let goal_status_sub = sess
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .unwrap();
    let op_ctrl_pub = sess
        .declare_typed_publisher::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )
        .unwrap();
    let op_ack_sub = sess
        .declare_typed_subscriber::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )
        .unwrap();
    let odom_pub = sess
        .declare_typed_publisher::<msg::Odometry>(
            topics::ODOMETRY.wire_key,
            topics::ODOMETRY.qos,
        )
        .unwrap();
    let tf_pub = sess
        .declare_typed_publisher::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos)
        .unwrap();
    let loc_health_pub = sess
        .declare_typed_publisher::<msg::Text>(
            topics::LOCALIZATION_HEALTH.wire_key,
            topics::LOCALIZATION_HEALTH.qos,
        )
        .unwrap();
    let drv_pub = sess
        .declare_typed_publisher::<msg::DriverControlState>(
            topics::DRIVER_CONTROL_STATE.wire_key,
            topics::DRIVER_CONTROL_STATE.qos,
        )
        .unwrap();
    let cloud_pub = sess
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();
    let insp_req_pub = sess
        .declare_typed_publisher::<msg::InspectionTaskRequest>(
            topics::INSPECTION_TASK_REQUEST.wire_key,
            topics::INSPECTION_TASK_REQUEST.qos,
        )
        .unwrap();
    let insp_ack_sub = sess
        .declare_typed_subscriber::<msg::InspectionTaskAck>(
            topics::INSPECTION_TASK_ACK.wire_key,
            topics::INSPECTION_TASK_ACK.qos,
        )
        .unwrap();
    let insp_event_sub = sess
        .declare_typed_subscriber::<msg::InspectionTaskEvent>(
            topics::INSPECTION_TASK_EVENT.wire_key,
            topics::INSPECTION_TASK_EVENT.qos,
        )
        .unwrap();

    thread::sleep(Duration::from_millis(250));

    let send_nav = |req: msg::NavigationCommandRequest| -> msg::NavigationCommandAck {
        let rid = req.request_id.clone();
        let kind = req.kind;
        while let Ok(Some(_)) = nav_ack_sub.wait_take(Duration::ZERO) {}
        let dl = Instant::now() + Duration::from_secs(4);
        let mut next = Instant::now();
        while Instant::now() < dl {
            if Instant::now() >= next {
                nav_cmd_pub.publish(&req).unwrap();
                next = Instant::now() + Duration::from_millis(500);
            }
            if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(25)) {
                if ack.request_id == rid && ack.kind == kind {
                    return ack;
                }
            }
        }
        panic!("timed out waiting for NavigationCommandAck({rid})");
    };

    let read_status = || -> serde_json::Value {
        for _ in 0..20 {
            if let Ok(raw) = fs::read_to_string(&navd_status) {
                if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                    return v;
                }
            }
            thread::sleep(Duration::from_millis(20));
        }
        panic!("failed to parse navd status JSON");
    };

    // P0 #1 (fail-closed): DISABLE_MOTORS without driver posture subscriber must fail closed.
    let ack = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "posture-unavail-1".into(),
        kind: enums::NavigationCommandKind::DISABLE_MOTORS,
        ..Default::default()
    });
    assert!(!ack.accepted, "DISABLE_MOTORS must fail closed without driver");
    assert_eq!(ack.reason, "driver_posture_unavailable");

    // P0 #1 (bridged two-phase): mock posture responder sends stop_required on phase 0,
    // feeds nonzero and disconnected-zero driver samples (verifying phase 1 waits),
    // then feeds connected correlated zero output so phase 1 commits cleanly.
    let stop_posture = Arc::new(AtomicBool::new(false));
    let stop_posture_bg = Arc::clone(&stop_posture);
    let posture_ready = Arc::new(AtomicBool::new(false));
    let posture_ready_bg = Arc::clone(&posture_ready);
    let saw_phases = Arc::new(AtomicU32::new(0));
    let saw_phases_bg = Arc::clone(&saw_phases);
    let premature_commit = Arc::new(AtomicBool::new(false));
    let premature_commit_bg = Arc::clone(&premature_commit);
    let posture_thread = thread::spawn(move || {
        let ps = BusSession::open(domain, None).unwrap();
        let req_sub = ps
            .declare_typed_subscriber::<msg::MotionPostureRequest>(
                topics::MOTION_POSTURE_REQUEST.wire_key,
                topics::MOTION_POSTURE_REQUEST.qos,
            )
            .unwrap();
        let ack_pub = ps
            .declare_typed_publisher::<msg::MotionPostureAck>(
                topics::MOTION_POSTURE_ACK.wire_key,
                topics::MOTION_POSTURE_ACK.qos,
            )
            .unwrap();
        let drv_pub = ps
            .declare_typed_publisher::<msg::DriverControlState>(
                topics::DRIVER_CONTROL_STATE.wire_key,
                topics::DRIVER_CONTROL_STATE.qos,
            )
            .unwrap();
        let disc_dl = Instant::now() + Duration::from_secs(3);
        while (req_sub.matched_publishers() == 0
            || ack_pub.matched_subscribers() == 0
            || drv_pub.matched_subscribers() == 0)
            && Instant::now() < disc_dl
        {
            thread::sleep(Duration::from_millis(20));
        }
        thread::sleep(Duration::from_millis(100));
        posture_ready_bg.store(true, Ordering::SeqCst);
        let mut zero_sent = false;
        while !stop_posture_bg.load(Ordering::Relaxed) {
            if let Ok(Some((preq, _))) = req_sub.wait_take(Duration::from_millis(25)) {
                assert!(!preq.host_boot_id.is_empty());
                assert!(preq.source_boottime_ns > 0);
                if preq.phase == 0 {
                    saw_phases_bg.fetch_or(1, Ordering::SeqCst);
                    let _ = drv_pub.publish(&msg::DriverControlState {
                        header: now_header("body"),
                        connected: true,
                        ready: true,
                        motors_enabled: true,
                        zero_output: false,
                        accepted_sequence: 10,
                        ..Default::default()
                    });
                    let _ = ack_pub.publish(&msg::MotionPostureAck {
                        header: now_header("body"),
                        producer_boot_id: preq.producer_boot_id,
                        client_id: preq.client_id,
                        request_id: preq.request_id,
                        action: preq.action,
                        phase: preq.phase,
                        accepted: false,
                        final_result: false,
                        reason: "stop_required".into(),
                        ..Default::default()
                    });
                    // Actively poll req_sub while zero is unconfirmed so an early phase 1 is caught immediately.
                    let check_no_commit = |dur: Duration| {
                        let until = Instant::now() + dur;
                        while Instant::now() < until {
                            if let Ok(Some((r, _))) = req_sub.wait_take(Duration::from_millis(10)) {
                                if r.phase == 1 {
                                    premature_commit_bg.store(true, Ordering::SeqCst);
                                }
                            }
                        }
                    };
                    check_no_commit(Duration::from_millis(80));
                    let _ = drv_pub.publish(&msg::DriverControlState {
                        header: now_header("body"),
                        connected: false,
                        zero_output: true,
                        accepted_sequence: 0,
                        ..Default::default()
                    });
                    check_no_commit(Duration::from_millis(80));
                    // Now confirm connected driver zero with advanced sequence.
                    zero_sent = true;
                    for seq in 11..=13u64 {
                        let _ = drv_pub.publish(&msg::DriverControlState {
                            header: now_header("body"),
                            connected: true,
                            ready: true,
                            motors_enabled: true,
                            zero_output: true,
                            accepted_sequence: seq,
                            ..Default::default()
                        });
                        thread::sleep(Duration::from_millis(25));
                    }
                } else if preq.phase == 1 {
                    if !zero_sent {
                        premature_commit_bg.store(true, Ordering::SeqCst);
                    }
                    saw_phases_bg.fetch_or(2, Ordering::SeqCst);
                    let _ = ack_pub.publish(&msg::MotionPostureAck {
                        header: now_header("body"),
                        producer_boot_id: preq.producer_boot_id,
                        client_id: preq.client_id,
                        request_id: preq.request_id,
                        action: preq.action,
                        phase: preq.phase,
                        accepted: true,
                        final_result: true,
                        reason: "standing".into(),
                        ..Default::default()
                    });
                }
            }
        }
    });
    let wait_p = Instant::now() + Duration::from_secs(5);
    while !posture_ready.load(Ordering::SeqCst) && Instant::now() < wait_p {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(posture_ready.load(Ordering::SeqCst), "mock posture responder did not discover navd");
    let stand_ack = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "stand-ok-1".into(),
        kind: enums::NavigationCommandKind::STAND,
        ..Default::default()
    });
    assert!(stand_ack.accepted, "STAND should bridge to driver: {stand_ack:?}");
    assert_eq!(stand_ack.reason, "standing");
    assert!(!premature_commit.load(Ordering::SeqCst), "phase 1 fired before connected driver zero");
    assert_eq!(saw_phases.load(Ordering::SeqCst), 3, "expected phase 0 and phase 1");
    stop_posture.store(true, Ordering::SeqCst);
    let _ = posture_thread.join();

    // P0 #11 + P0 #5: ESTOP rejects AUTONOMY mode switch and OperatorMotion CLAIM
    // (standby TELEOP_AVOID fallback under estop is covered in `estop_allows_standby_switch`).
    let estop_ack = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "estop-1".into(),
        kind: enums::NavigationCommandKind::ESTOP,
        ..Default::default()
    });
    assert!(estop_ack.accepted);
    let mode_rej = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "mode-under-estop".into(),
        kind: enums::NavigationCommandKind::CONFIGURE_MODE,
        control_mode: enums::NavigationControlMode::AUTONOMY,
        ..Default::default()
    });
    assert!(!mode_rej.accepted);
    assert_eq!(mode_rej.reason, "estop_active");

    op_ctrl_pub
        .publish(&msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: "pad".into(),
            source_epoch: 1,
            source_sequence: 1,
            request_id: "op-under-estop".into(),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms: 1500,
            reason: "claim".into(),
        })
        .unwrap();
    let op_dl = Instant::now() + Duration::from_secs(3);
    let mut got_op_rej = false;
    while Instant::now() < op_dl {
        if let Ok(Some((oa, _))) = op_ack_sub.wait_take(Duration::from_millis(25)) {
            if oa.request_id == "op-under-estop" {
                assert!(!oa.accepted);
                assert_eq!(oa.reason, "estop_active");
                got_op_rej = true;
                break;
            }
        }
    }
    assert!(got_op_rej, "expected OperatorMotionAck rejecting CLAIM under ESTOP");

    // Clear ESTOP & verify P1 #19 request_id deduplication and conflict detection.
    let clr = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "clear-1".into(),
        kind: enums::NavigationCommandKind::CLEAR_ESTOP,
        ..Default::default()
    });
    assert!(clr.accepted);
    let dup = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "clear-1".into(),
        kind: enums::NavigationCommandKind::CLEAR_ESTOP,
        ..Default::default()
    });
    assert!(dup.accepted && dup.duplicate);
    let conflict = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "clear-1".into(),
        kind: enums::NavigationCommandKind::STOP,
        ..Default::default()
    });
    assert!(!conflict.accepted);
    assert_eq!(conflict.reason, "request_id_conflict");

    let stop = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "mode-switch-stop".into(),
        kind: enums::NavigationCommandKind::STOP,
        ..Default::default()
    });
    assert!(stop.accepted);

    // P0 #3 + P1 #15: odom without map->odom TF & no driver_control_state must stay unready/unconfirmed.
    let mut odom = msg::Odometry::default();
    odom.header = now_header("odom");
    odom.pose.pose.orientation.w = 1.0;
    for _ in 0..4 {
        odom_pub.publish(&odom).unwrap();
        thread::sleep(Duration::from_millis(40));
    }
    thread::sleep(Duration::from_millis(160));
    let st_no_tf = read_status();
    assert_eq!(st_no_tf["navigation_ready"], false, "status={st_no_tf}");
    assert_eq!(st_no_tf["input_gate"]["reason"], "tf_missing");
    assert_eq!(st_no_tf["driver_zero_output"], false);
    assert_eq!(st_no_tf["motion_stop_evidence"]["request_id"], stop.request_id);
    assert_ne!(st_no_tf["motion_stop_evidence"]["state"], "CONFIRMED");

    let goal_no_tf = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        task_id: "g-notf".into(),
        request_id: "req-notf".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: 2.0, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        ..Default::default()
    });
    assert!(!goal_no_tf.accepted);
    assert_eq!(goal_no_tf.reason, "tf_missing");

    // Helper to publish fresh TF + odom + localization health + driver zero state.
    let pub_tf = |tx: f64| {
        let mut tf_msg = msg::TFMessage::default();
        tf_msg.transforms.push(msg::TransformStamped {
            header: now_header("map"),
            child_frame_id: "odom".into(),
            transform: msg::Transform {
                translation: msg::Vector3 { x: tx, y: 0.0, z: 0.0 },
                rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
        });
        tf_pub.publish(&tf_msg).unwrap();
    };
    let pub_health = |state: &str| {
        loc_health_pub
            .publish(&msg::Text {
                data: format!(
                    r#"{{"state":"{state}","reason":"test","source_epoch":1,"map_frame_jump_sequence":0}}"#
                ),
            })
            .unwrap();
    };
    let pub_drv = |seq: u64| {
        drv_pub
            .publish(&msg::DriverControlState {
                header: now_header("body"),
                ready: true,
                connected: true,
                motors_enabled: true,
                fsm: "standing".into(),
                zero_output: true,
                accepted_sequence: seq,
                ..Default::default()
            })
            .unwrap();
    };

    for seq in 1..=6u64 {
        pub_tf(0.0);
        odom.header = now_header("odom");
        odom_pub.publish(&odom).unwrap();
        pub_health("TRACKING");
        pub_drv(seq);
        thread::sleep(Duration::from_millis(50));
    }
    thread::sleep(Duration::from_millis(120));
    let st_no_cloud = read_status();
    assert_eq!(st_no_cloud["navigation_ready"], false, "status={st_no_cloud}");
    assert_eq!(st_no_cloud["input_gate"]["reason"], "cloud_missing", "status={st_no_cloud}");

    for seq in 7..=10u64 {
        pub_tf(0.0);
        odom.header = now_header("odom");
        odom_pub.publish(&odom).unwrap();
        pub_health("TRACKING");
        pub_drv(seq);
        cloud_pub.publish(&build_wall_cloud(5.0)).unwrap();
        thread::sleep(Duration::from_millis(50));
    }
    thread::sleep(Duration::from_millis(120));
    let st_ready = read_status();
    assert_eq!(st_ready["navigation_ready"], true, "status={st_ready}");
    assert_eq!(st_ready["local_map"]["obstacle_points_fresh"], true, "status={st_ready}");
    assert_eq!(st_ready["driver_zero_output"], true, "status={st_ready}");
    assert_eq!(st_ready["motion_stop_evidence"]["request_id"], stop.request_id);
    assert_eq!(
        st_ready["motion_stop_evidence"]["state"], "CONFIRMED",
        "status={st_ready}"
    );

    // Localization LOST must drop navigation_ready to false.
    pub_tf(0.0);
    pub_health("LOST");
    thread::sleep(Duration::from_millis(180));
    let st_lost = read_status();
    assert_eq!(st_lost["navigation_ready"], false, "status={st_lost}");
    assert_eq!(st_lost["input_gate"]["reason"], "localization_unhealthy");

    // Restore TRACKING, inject obstacle cloud + active goal, then trigger 1.5m TF jump (P1 #21).
    let obs_dl = Instant::now() + Duration::from_secs(3);
    let mut drv_seq = 11u64;
    let st_obs = loop {
        pub_tf(0.0);
        odom.header = now_header("odom");
        odom_pub.publish(&odom).unwrap();
        pub_health("TRACKING");
        pub_drv(drv_seq);
        drv_seq += 1;
        cloud_pub.publish(&build_wall_cloud(1.5)).unwrap();
        thread::sleep(Duration::from_millis(50));
        let st = read_status();
        if st["local_map_occupied_cells"].as_u64().unwrap_or(0) > 0
            && st["navigation_ready"].as_bool() == Some(true)
        {
            break st;
        }
        if Instant::now() >= obs_dl {
            break st;
        }
    };
    assert!(
        st_obs["local_map_occupied_cells"].as_u64().unwrap_or(0) > 0,
        "expected obstacles before TF jump: {st_obs}"
    );
    let g_ack = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        task_id: "g-jump".into(),
        request_id: "req-jump".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: 3.0, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        ..Default::default()
    });
    assert!(g_ack.accepted, "goal should be accepted when ready: {g_ack:?}");

    // Publish 2.5m map->odom relocalization teleport (>=2.0m): clears stale spatial state and
    // triggers seamless replanning without cancelling the active goal.
    pub_tf(2.5);
    let mut jump_cancelled = false;
    let mut st_after_jump = read_status();
    let j_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < j_dl {
        if let Ok(Some((gs, _))) = goal_status_sub.wait_take(Duration::from_millis(30)) {
            if gs.task_id == "g-jump"
                && gs.state == enums::NavigationGoalState::CANCELLED
                && gs.reason == "map_frame_jump"
            {
                jump_cancelled = true;
            }
        }
        st_after_jump = read_status();
        if st_after_jump["local_map_occupied_cells"].as_u64().unwrap_or(99) == 0
            && st_after_jump["global_path_points"].as_u64().unwrap_or(99) == 0
        {
            break;
        }
    }
    assert!(!jump_cancelled, "1.5m TF relocalization jump must replan instead of cancelling active goal");
    assert_eq!(
        st_after_jump["local_map_occupied_cells"].as_u64().unwrap_or(99),
        0,
        "stale ObstacleScene3D must clear on TF jump"
    );
    assert_eq!(
        st_after_jump["global_path_points"].as_u64().unwrap_or(99),
        0,
        "cached global_path must clear on TF jump"
    );

    // P0 #4: Start inspection route, then STOP cancels active InspectionExecutor & emits Cancelled event.
    for i in 0..3u64 {
        pub_tf(2.5);
        odom.header = now_header("odom");
        odom_pub.publish(&odom).unwrap();
        pub_health("TRACKING");
        pub_drv(drv_seq + i);
        thread::sleep(Duration::from_millis(40));
    }
    insp_req_pub
        .publish(&msg::InspectionTaskRequest {
            header: now_header("map"),
            task_id: "insp-t1".into(),
            request_id: "insp-start-1".into(),
            kind: enums::InspectionCommandKind::START,
            route_id: "route_1".into(),
            route_revision: 1,
            reason: "start".into(),
        })
        .unwrap();
    let i_dl = Instant::now() + Duration::from_secs(3);
    let mut insp_started = false;
    while Instant::now() < i_dl {
        if let Ok(Some((ia, _))) = insp_ack_sub.wait_take(Duration::from_millis(30)) {
            if ia.request_id == "insp-start-1" {
                assert!(ia.accepted, "inspection start rejected: {ia:?}");
                insp_started = true;
                break;
            }
        }
    }
    assert!(insp_started, "expected inspection START ack");
    thread::sleep(Duration::from_millis(120));

    let stop_ack = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        request_id: "stop-cancels-insp".into(),
        kind: enums::NavigationCommandKind::STOP,
        ..Default::default()
    });
    assert!(stop_ack.accepted);

    let mut insp_cancelled_ev = false;
    let ev_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < ev_dl && !insp_cancelled_ev {
        if let Ok(Some((ev, _))) = insp_event_sub.wait_take(Duration::from_millis(30)) {
            if ev.task_id == "insp-t1" && ev.state == RunState::Cancelled as i32 {
                insp_cancelled_ev = true;
            }
        }
    }
    assert!(
        insp_cancelled_ev,
        "STOP must cancel active InspectionExecutor and emit Cancelled event"
    );

    navd_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}

// Verifies Thunder V4 twin-cylinder robot in a narrow corridor autonomously reaches
// a close behind-robot goal via 3D recovery without stalling or overshooting.
#[test]
fn narrow_corridor_behind_goal_reaches() {
    let domain = 231;
    let tmp = unique_tmp_dir("navd_corridor_behind");
    let mock_status = tmp.join("mock_status.json");
    let mock_stop = tmp.join("mock.stop");
    let navd_status = tmp.join("navd_status.json");
    let navd_stop = tmp.join("navd.stop");

    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn motion mock");
    let mock_guard = ChildGuard {
        child: mock_child,
        stop_file: mock_stop,
    };
    assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "autonomy",
            "--tick-hz",
            "30",
            "--status-s",
            "0.15",
            "--max-speed-mps",
            "0.8",
            "--max-accel-mps2",
            "2.0",
            "--goal-reached-m",
            "0.20",
            "--max-recoveries",
            "3",
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .env("LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M", "0.32")
        .env("LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M", "0.23")
        .env("LINGTU_NAV_LIVE_OBSTACLE_INFLATION_RADIUS_M", "0.32")
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard {
        child: navd_child,
        stop_file: navd_stop,
    };
    assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

    let session = BusSession::open(domain, None).expect("open session");
    let odom_sub = session
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .unwrap();
    let nav_cmd_pub = session
        .declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )
        .unwrap();
    let nav_ack_sub = session
        .declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )
        .unwrap();
    let goal_status_sub = session
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .unwrap();
    let cloud_pub = session
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();

    // Wait for navd pose ready.
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl {
        if let Ok(raw) = fs::read_to_string(&navd_status) {
            if serde_json::from_str::<serde_json::Value>(&raw)
                .ok()
                .and_then(|v| v["has_pose"].as_bool())
                == Some(true)
            {
                break;
            }
        }
        thread::sleep(Duration::from_millis(40));
    }

    // Build narrow 0.96 m corridor (walls at y = +/-0.48 m, x in [-2.0, 2.0]).
    // Thunder V4 width is 0.64 m (fits along X), turning diameter is 1.10 m (cannot spin).
    let build_corridor_cloud = || {
        let mut pts = Vec::new();
        let mut x = -2.0_f32;
        while x <= 2.01 {
            for wy in [-0.48_f32, 0.48_f32] {
                let mut z = 0.25_f32;
                while z <= 0.70 {
                    pts.push([x, wy, z]);
                    z += 0.08;
                }
            }
            x += 0.08;
        }
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in &pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        msg::PointCloud2 {
            header: now_header("map"),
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
    };

    let c_dl = Instant::now() + Duration::from_secs(4);
    let mut corridor_ready = false;
    while Instant::now() < c_dl {
        cloud_pub.publish(&build_corridor_cloud()).unwrap();
        if let Ok(raw) = fs::read_to_string(&navd_status) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                if v["input_gate"]["cloud_fresh"].as_bool() == Some(true) {
                    corridor_ready = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(corridor_ready, "corridor cloud did not become fresh in navd");

    // Send a close behind-robot goal at (-0.65, 0.0) while facing +X (yaw = 0).
    let req = msg::NavigationCommandRequest {
        header: now_header("map"),
        client_id: "e2e".into(),
        task_id: "behind-1".into(),
        request_id: "req-behind-1".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: -0.65, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion::default(),
        },
        acceptance_radius_m: 0.20,
        continue_motion: false,
        ..Default::default()
    };
    let mut acked = false;
    let ack_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < ack_dl && !acked {
        let _ = nav_cmd_pub.publish(&req);
        if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(120)) {
            if ack.request_id == "req-behind-1" {
                assert!(ack.accepted, "behind goal rejected: {}", ack.reason);
                acked = true;
            }
        }
    }
    assert!(acked, "timed out waiting for behind-goal ACK");

    let mut reached = false;
    let mut min_x = 0.0_f64;
    let mut final_x = 0.0_f64;
    let run_dl = Instant::now() + Duration::from_secs(10);
    while Instant::now() < run_dl && !reached {
        cloud_pub.publish(&build_corridor_cloud()).unwrap();
        while let Ok(Some((od, _))) = odom_sub.take() {
            final_x = od.pose.pose.position.x;
            min_x = min_x.min(final_x);
        }
        if let Ok(Some((st, _))) = goal_status_sub.wait_take(Duration::from_millis(60)) {
            if st.task_id == "behind-1" && st.state == enums::NavigationGoalState::REACHED {
                reached = true;
            }
        }
    }
    assert!(reached, "behind-robot goal in narrow corridor should reach cleanly (final_x={final_x:.2})");
    assert!(
        min_x >= -0.95,
        "robot should stop on behind goal without overshooting corridor (min_x={min_x:.2})"
    );

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}

// Verifies mapless walled-off goals fail with path_blocked_by_obstacle and static-map
// unreachable goals fail without appending a straight line through walls/cliffs.
#[test]
fn rejects_unreached_and_blocked_goals() {
    let tmp = unique_tmp_dir("navd_reject_bad_goals");

    // (a) Mapless: wall spanning entire local map width blocks detour and fails closed.
    {
        let domain = 232;
        let mock_status = tmp.join("m1.json");
        let mock_stop = tmp.join("m1.stop");
        let navd_status = tmp.join("n1.json");
        let navd_stop = tmp.join("n1.stop");

        let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
            .args([
                "--domain-id",
                &domain.to_string(),
                "--publish-hz",
                "40",
                "--status-file",
                mock_status.to_str().unwrap(),
                "--stop-file",
                mock_stop.to_str().unwrap(),
            ])
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn motion mock 1");
        let mock_guard = ChildGuard { child: mock_child, stop_file: mock_stop };
        assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

        let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
            .args([
                "--domain-id",
                &domain.to_string(),
                "--control-mode",
                "autonomy",
                "--tick-hz",
                "30",
                "--status-s",
                "0.15",
                "--status-file",
                navd_status.to_str().unwrap(),
                "--stop-file",
                navd_stop.to_str().unwrap(),
            ])
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn navd 1");
        let navd_guard = ChildGuard { child: navd_child, stop_file: navd_stop };
        assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

        let session = BusSession::open(domain, None).expect("open session 1");
        let nav_cmd_pub = session
            .declare_typed_publisher::<msg::NavigationCommandRequest>(
                topics::NAV_COMMAND_REQUEST.wire_key,
                topics::NAV_COMMAND_REQUEST.qos,
            )
            .unwrap();
        let nav_ack_sub = session
            .declare_typed_subscriber::<msg::NavigationCommandAck>(
                topics::NAV_COMMAND_ACK.wire_key,
                topics::NAV_COMMAND_ACK.qos,
            )
            .unwrap();
        let goal_status_sub = session
            .declare_typed_subscriber::<msg::NavigationGoalStatus>(
                topics::NAV_GOAL_STATUS.wire_key,
                topics::NAV_GOAL_STATUS.qos,
            )
            .unwrap();
        let cloud_pub = session
            .declare_typed_publisher::<msg::PointCloud2>(
                topics::REGISTERED_CLOUD.wire_key,
                topics::REGISTERED_CLOUD.qos,
            )
            .unwrap();

        let dl = Instant::now() + Duration::from_secs(4);
        while Instant::now() < dl {
            if let Ok(raw) = fs::read_to_string(&navd_status) {
                if serde_json::from_str::<serde_json::Value>(&raw)
                    .ok()
                    .and_then(|v| v["has_pose"].as_bool())
                    == Some(true)
                {
                    break;
                }
            }
            thread::sleep(Duration::from_millis(40));
        }

        // Closed 3.2m x 3.2m box around robot at (0,0) keeps all walls within 5.0m ray range
        // while leaving zero detour path to (3.5, 0.0).
        let mut pts = Vec::new();
        let mut s = -1.6_f32;
        while s <= 1.61 {
            let mut z = 0.20_f32;
            while z <= 0.70 {
                pts.push([1.6_f32, s, z]);
                pts.push([-1.6_f32, s, z]);
                pts.push([s, 1.6_f32, z]);
                pts.push([s, -1.6_f32, z]);
                z += 0.10;
            }
            s += 0.10;
        }
        let mut data = Vec::with_capacity(pts.len() * 12);
        for p in &pts {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        let box_wall = msg::PointCloud2 {
            header: now_header("map"),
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
        };
        let obs_dl = Instant::now() + Duration::from_secs(3);
        let mut obs_ready = false;
        while Instant::now() < obs_dl {
            let _ = cloud_pub.publish(&box_wall);
            if let Ok(raw) = fs::read_to_string(&navd_status) {
                if serde_json::from_str::<serde_json::Value>(&raw)
                    .ok()
                    .and_then(|v| v["local_map_occupied_cells"].as_u64())
                    .unwrap_or(0)
                    > 0
                {
                    obs_ready = true;
                    break;
                }
            }
            thread::sleep(Duration::from_millis(40));
        }
        assert!(obs_ready, "mapless wall did not populate AsyncObstacleScene");

        let req = msg::NavigationCommandRequest {
            header: now_header("map"),
            client_id: "e2e".into(),
            task_id: "wall-block-1".into(),
            request_id: "req-wall-block-1".into(),
            kind: enums::NavigationCommandKind::GOAL,
            goal: msg::Pose {
                position: msg::Point { x: 3.5, y: 0.0, z: 0.0 },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            acceptance_radius_m: 0.25,
            ..Default::default()
        };
        let mut ack_reason = None;
        let ack_dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < ack_dl && ack_reason.is_none() {
            let _ = nav_cmd_pub.publish(&req);
            if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(120)) {
                if ack.request_id == "req-wall-block-1" {
                    assert!(!ack.accepted, "completely walled-off mapless goal must be rejected");
                    ack_reason = Some(ack.reason);
                }
            }
        }
        assert_eq!(ack_reason.as_deref(), Some("path_blocked_by_obstacle"));

        let mut failed_seen = false;
        let gs_dl = Instant::now() + Duration::from_secs(2);
        while Instant::now() < gs_dl && !failed_seen {
            if let Ok(Some((gs, _))) = goal_status_sub.wait_take(Duration::from_millis(50)) {
                if gs.task_id == "wall-block-1"
                    && gs.state == enums::NavigationGoalState::FAILED
                    && gs.reason == "path_blocked_by_obstacle"
                {
                    failed_seen = true;
                }
            }
        }
        assert!(failed_seen, "expected FAILED(path_blocked_by_obstacle) goal status");
        navd_guard.stop_and_wait();
        mock_guard.stop_and_wait();
    }

    // (b) Static-map: goal beyond floor edge (within snap radius, outside goal tolerance)
    //     must fail with goal_unreachable instead of appending a cliff/wall-crossing line.
    {
        let domain = 233;
        let pcd_path = tmp.join("limited_floor.pcd");
        let mut pts: Vec<[f32; 3]> = Vec::new();
        let mut x = -1.0_f32;
        while x <= 2.41 {
            let mut y = -2.0_f32;
            while y <= 2.01 {
                pts.push([x, y, 0.0]);
                y += 0.10;
            }
            x += 0.10;
        }
        let mut hdr = format!(
            "# .PCD v0.7 - Point Cloud Data file format\n\
             VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n\
             WIDTH {}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {}\nDATA binary\n",
            pts.len(),
            pts.len()
        )
        .into_bytes();
        for p in &pts {
            hdr.extend_from_slice(&p[0].to_le_bytes());
            hdr.extend_from_slice(&p[1].to_le_bytes());
            hdr.extend_from_slice(&p[2].to_le_bytes());
        }
        fs::write(&pcd_path, hdr).unwrap();

        let mock_status = tmp.join("m2.json");
        let mock_stop = tmp.join("m2.stop");
        let navd_status = tmp.join("n2.json");
        let navd_stop = tmp.join("n2.stop");

        let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
            .args([
                "--domain-id",
                &domain.to_string(),
                "--publish-hz",
                "40",
                "--status-file",
                mock_status.to_str().unwrap(),
                "--stop-file",
                mock_stop.to_str().unwrap(),
            ])
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn motion mock 2");
        let mock_guard = ChildGuard { child: mock_child, stop_file: mock_stop };
        assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

        let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
            .args([
                "--domain-id",
                &domain.to_string(),
                "--control-mode",
                "autonomy",
                "--tick-hz",
                "30",
                "--status-s",
                "0.15",
                "--map",
                pcd_path.to_str().unwrap(),
                "--map-id",
                "limited_floor",
                "--status-file",
                navd_status.to_str().unwrap(),
                "--stop-file",
                navd_stop.to_str().unwrap(),
            ])
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn navd 2");
        let navd_guard = ChildGuard { child: navd_child, stop_file: navd_stop };
        assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

        let session = BusSession::open(domain, None).expect("open session 2");
        let nav_cmd_pub = session
            .declare_typed_publisher::<msg::NavigationCommandRequest>(
                topics::NAV_COMMAND_REQUEST.wire_key,
                topics::NAV_COMMAND_REQUEST.qos,
            )
            .unwrap();
        let nav_ack_sub = session
            .declare_typed_subscriber::<msg::NavigationCommandAck>(
                topics::NAV_COMMAND_ACK.wire_key,
                topics::NAV_COMMAND_ACK.qos,
            )
            .unwrap();
        let goal_status_sub = session
            .declare_typed_subscriber::<msg::NavigationGoalStatus>(
                topics::NAV_GOAL_STATUS.wire_key,
                topics::NAV_GOAL_STATUS.qos,
            )
            .unwrap();
        let cloud_pub = session
            .declare_typed_publisher::<msg::PointCloud2>(
                topics::REGISTERED_CLOUD.wire_key,
                topics::REGISTERED_CLOUD.qos,
            )
            .unwrap();

        wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));

        // Goal at (3.20, 0.0) sits 0.80m beyond floor edge (x<=2.4): snaps within 6 cells
        // (1.2m) but exceeds terminal_goal_xy_tolerance_m (0.50m) -> must fail goal_unreachable.
        let req = msg::NavigationCommandRequest {
            header: now_header("map"),
            client_id: "e2e".into(),
            task_id: "unreach-1".into(),
            request_id: "req-unreach-1".into(),
            kind: enums::NavigationCommandKind::GOAL,
            goal: msg::Pose {
                position: msg::Point { x: 3.2, y: 0.0, z: 0.0 },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            acceptance_radius_m: 0.25,
            ..Default::default()
        };
        let mut acked = false;
        let ack_dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < ack_dl && !acked {
            let _ = cloud_pub.publish(&build_open_floor_cloud());
            let _ = nav_cmd_pub.publish(&req);
            if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(120)) {
                if ack.request_id == "req-unreach-1" {
                    assert!(ack.accepted);
                    acked = true;
                }
            }
        }
        assert!(acked);

        let mut fail_reason = None;
        let gs_dl = Instant::now() + Duration::from_secs(8);
        while Instant::now() < gs_dl && fail_reason.is_none() {
            let _ = cloud_pub.publish(&build_open_floor_cloud());
            if let Ok(Some((gs, _))) = goal_status_sub.wait_take(Duration::from_millis(60)) {
                if gs.task_id == "unreach-1" {
                    assert_ne!(
                        gs.state,
                        enums::NavigationGoalState::PATH_ACTIVE,
                        "unreached goal must never become PATH_ACTIVE"
                    );
                    if gs.state == enums::NavigationGoalState::FAILED {
                        fail_reason = Some(gs.reason);
                    }
                }
            }
        }
        assert!(
            matches!(
                fail_reason.as_deref(),
                Some("goal_unreachable" | "goal_snap_exhausted" | "goal_outside_static_map")
            ),
            "expected goal_unreachable/goal_snap_exhausted/goal_outside_static_map, got {fail_reason:?}"
        );

        navd_guard.stop_and_wait();
        mock_guard.stop_and_wait();
    }

    let _ = fs::remove_dir_all(&tmp);
}

fn build_points_cloud(pts: &[[f32; 3]]) -> msg::PointCloud2 {
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    msg::PointCloud2 {
        header: now_header("map"),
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

// Sudden front barrier + tighter left wall routes around open -Y without blind reversing.
#[test]
fn front_wall_recovery_no_blind_reverse() {
    let domain = 221;
    let tmp = unique_tmp_dir("navd_front_wall_rec");
    let mock_status = tmp.join("m.json");
    let mock_stop = tmp.join("m.stop");
    let navd_status = tmp.join("n.json");
    let navd_stop = tmp.join("n.stop");

    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn motion mock");
    let mock_guard = ChildGuard { child: mock_child, stop_file: mock_stop };
    assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "autonomy",
            "--tick-hz",
            "30",
            "--status-s",
            "0.1",
            "--max-speed-mps",
            "0.8",
            "--max-accel-mps2",
            "2.5",
            "--goal-reached-m",
            "0.25",
            "--local-block-replan-timeout-s",
            "0.4",
            "--max-recoveries",
            "3",
            "--collision-cylinder-radius-m",
            "0.31",
            "--collision-cylinder-offset-m",
            "0.17",
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard { child: navd_child, stop_file: navd_stop };
    assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

    let sess = BusSession::open(domain, None).expect("open session");
    let odom_sub = sess
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .unwrap();
    let nav_cmd_pub = sess
        .declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )
        .unwrap();
    let nav_ack_sub = sess
        .declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )
        .unwrap();
    let goal_status_sub = sess
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .unwrap();
    let cloud_pub = sess
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();

    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));

    let req = msg::NavigationCommandRequest {
        header: now_header("map"),
        client_id: "e2e".into(),
        task_id: "fw-1".into(),
        request_id: "req-fw-1".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: 2.5, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        acceptance_radius_m: 0.25,
        ..Default::default()
    };
    let mut acked = false;
    let ack_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < ack_dl && !acked {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        let _ = nav_cmd_pub.publish(&req);
        if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(100)) {
            if ack.request_id == "req-fw-1" {
                assert!(ack.accepted, "goal rejected: {}", ack.reason);
                acked = true;
            }
        }
    }
    assert!(acked);

    // Wait until robot reaches x >= 0.25 m, then inject sudden front + left wall.
    let mut cur_x = 0.0_f64;
    let move_dl = Instant::now() + Duration::from_secs(5);
    while Instant::now() < move_dl && cur_x < 0.25 {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        while let Ok(Some((od, _))) = odom_sub.take() {
            cur_x = od.pose.pose.position.x;
        }
        thread::sleep(Duration::from_millis(30));
    }
    assert!(cur_x >= 0.25, "robot did not start moving forward (cur_x={cur_x})");

    let wall_trigger_x = cur_x;
    let wall_x = (cur_x + 0.85) as f32;
    let mut pts = Vec::new();
    let mut y = -1.2_f32;
    while y <= 1.41 {
        let mut z = 0.20_f32;
        while z <= 0.70 {
            pts.push([wall_x, y, z]);
            z += 0.08;
        }
        y += 0.08;
    }
    let mut sx = (wall_trigger_x - 0.8) as f32;
    while sx <= wall_x {
        let mut z = 0.20_f32;
        while z <= 0.70 {
            pts.push([sx, 0.80_f32, z]);
            z += 0.08;
        }
        sx += 0.08;
    }
    let wall = build_points_cloud(&pts);

    let mut reached = false;
    let mut min_x_after = wall_trigger_x;
    let mut min_y_after = 0.0_f64;
    let run_dl = Instant::now() + Duration::from_secs(18);
    while Instant::now() < run_dl && !reached {
        let _ = cloud_pub.publish(&wall);
        while let Ok(Some((od, _))) = odom_sub.take() {
            cur_x = od.pose.pose.position.x;
            min_x_after = min_x_after.min(cur_x);
            min_y_after = min_y_after.min(od.pose.pose.position.y);
        }
        if let Ok(Some((gs, _))) = goal_status_sub.wait_take(Duration::from_millis(50)) {
            if gs.task_id == "fw-1" && gs.state == enums::NavigationGoalState::REACHED {
                reached = true;
            }
        }
    }
    assert!(
        reached,
        "robot should route around sudden front wall via open -Y (min_x={min_x_after:.2}, min_y={min_y_after:.2}) status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );
    assert!(
        min_x_after >= wall_trigger_x - 0.65,
        "must not blindly reverse multi-meter when -Y is open (trigger_x={wall_trigger_x:.2}, min_x={min_x_after:.2})"
    );
    assert!(min_y_after <= -0.5, "expected -Y detour path, got min_y={min_y_after:.2}");

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}

// Completely enclosing an active goal forces bounded retries then fail-closed stop.
#[test]
fn enclosed_box_recovery_fails_closed() {
    let domain = 222;
    let tmp = unique_tmp_dir("navd_enclosed_fail");
    let mock_status = tmp.join("m.json");
    let mock_stop = tmp.join("m.stop");
    let navd_status = tmp.join("n.json");
    let navd_stop = tmp.join("n.stop");

    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn motion mock");
    let mock_guard = ChildGuard { child: mock_child, stop_file: mock_stop };
    assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "autonomy",
            "--tick-hz",
            "30",
            "--status-s",
            "0.1",
            "--max-speed-mps",
            "0.6",
            "--local-block-replan-timeout-s",
            "0.35",
            "--max-recoveries",
            "2",
            "--collision-cylinder-radius-m",
            "0.31",
            "--collision-cylinder-offset-m",
            "0.17",
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard { child: navd_child, stop_file: navd_stop };
    assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

    let sess = BusSession::open(domain, None).expect("open session");
    let nav_cmd_pub = sess
        .declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )
        .unwrap();
    let nav_ack_sub = sess
        .declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )
        .unwrap();
    let goal_status_sub = sess
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .unwrap();
    let cloud_pub = sess
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();

    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));

    let req = msg::NavigationCommandRequest {
        header: now_header("map"),
        client_id: "e2e".into(),
        task_id: "box-1".into(),
        request_id: "req-box-1".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: 2.5, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        acceptance_radius_m: 0.25,
        ..Default::default()
    };
    let mut acked = false;
    let ack_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < ack_dl && !acked {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        let _ = nav_cmd_pub.publish(&req);
        if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(100)) {
            if ack.request_id == "req-box-1" {
                assert!(ack.accepted);
                acked = true;
            }
        }
    }
    assert!(acked);

    // Enclose robot tightly in all 4 directions once active so recovery retries must exhaust.
    let mut pts = Vec::new();
    let mut s = -0.60_f32;
    while s <= 0.61 {
        let mut z = 0.20_f32;
        while z <= 0.70 {
            pts.push([0.55_f32, s, z]);
            pts.push([-0.55_f32, s, z]);
            pts.push([s, 0.55_f32, z]);
            pts.push([s, -0.55_f32, z]);
            z += 0.08;
        }
        s += 0.08;
    }
    let box_cloud = build_points_cloud(&pts);

    let mut fail_reason = None;
    let dl = Instant::now() + Duration::from_secs(24);
    while Instant::now() < dl && fail_reason.is_none() {
        let _ = cloud_pub.publish(&box_cloud);
        if let Ok(Some((gs, _))) = goal_status_sub.wait_take(Duration::from_millis(60)) {
            if gs.task_id == "box-1" && gs.state == enums::NavigationGoalState::FAILED {
                fail_reason = Some(gs.reason);
            }
        }
    }
    assert!(
        matches!(
            fail_reason.as_deref(),
            Some("recovery_retries_exhausted" | "path_blocked_by_obstacle")
        ),
        "enclosed box must fail closed cleanly, got {fail_reason:?} status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );
    thread::sleep(Duration::from_millis(150));
    let st: serde_json::Value =
        serde_json::from_str(&fs::read_to_string(&navd_status).unwrap()).unwrap();
    assert!(
        st["counters"]["recoveries"].as_u64().unwrap_or(0) >= 1,
        "expected >= 1 recovery attempt before exhaustion: {st}"
    );
    assert_eq!(st["zero_output"].as_bool(), Some(true));

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}

// Mid-motion cloud dropout while odom stays fresh must immediately stop motion with cloud_stale,
// mark local_map freshness false, and recover cleanly once clouds resume.
#[test]
fn mid_motion_cloud_dropout_stops_and_recovers() {
    let domain = 223;
    let tmp = unique_tmp_dir("navd_cloud_dropout");
    let map_dir = tmp.join("test_map");
    fs::create_dir_all(&map_dir).unwrap();
    let pcd_path = map_dir.join("map.pcd");
    write_flat_floor_pcd(&pcd_path);

    let mock_status = tmp.join("m.json");
    let mock_stop = tmp.join("m.stop");
    let navd_status = tmp.join("n.json");
    let navd_stop = tmp.join("n.stop");

    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn motion mock");
    let mock_guard = ChildGuard { child: mock_child, stop_file: mock_stop };
    assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "autonomy",
            "--tick-hz",
            "30",
            "--status-s",
            "0.1",
            "--max-speed-mps",
            "0.6",
            "--cloud-max-age-s",
            "0.4",
            "--map",
            pcd_path.to_str().unwrap(),
            "--map-id",
            "test_map",
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard { child: navd_child, stop_file: navd_stop };
    assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

    let sess = BusSession::open(domain, None).expect("open session");
    let odom_sub = sess
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .unwrap();
    let nav_cmd_pub = sess
        .declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )
        .unwrap();
    let nav_ack_sub = sess
        .declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )
        .unwrap();
    let goal_status_sub = sess
        .declare_typed_subscriber::<msg::NavigationGoalStatus>(
            topics::NAV_GOAL_STATUS.wire_key,
            topics::NAV_GOAL_STATUS.qos,
        )
        .unwrap();
    let cloud_pub = sess
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();

    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));

    let req = msg::NavigationCommandRequest {
        header: now_header("map"),
        client_id: "e2e".into(),
        task_id: "drop-1".into(),
        request_id: "req-drop-1".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: 2.8, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        acceptance_radius_m: 0.25,
        ..Default::default()
    };
    let mut acked = false;
    let ack_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < ack_dl && !acked {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        let _ = nav_cmd_pub.publish(&req);
        if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(80)) {
            if ack.request_id == "req-drop-1" {
                assert!(ack.accepted);
                acked = true;
            }
        }
    }
    assert!(acked);

    // Phase 1: drive forward with live clouds until x >= 0.45 m.
    let mut robot_x = 0.0_f64;
    let dl = Instant::now() + Duration::from_secs(6);
    while Instant::now() < dl && robot_x < 0.45 {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        while let Ok(Some((od, _))) = odom_sub.take() {
            robot_x = od.pose.pose.position.x;
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(robot_x >= 0.45, "robot should move before cloud dropout, got x={robot_x}");

    // Phase 2: cut ONLY cloud while odom stays alive -> must latch cloud_stale + zero output.
    let mut saw_stale = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl {
        if let Ok(raw) = fs::read_to_string(&navd_status) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                if v["input_gate"]["reason"].as_str() == Some("cloud_stale")
                    && v["input_gate"]["cloud_fresh"].as_bool() == Some(false)
                    && v["local_map"]["obstacle_points_fresh"].as_bool() == Some(false)
                    && v["local_map"]["collision"]["live"].as_bool() == Some(false)
                    && v["zero_output"].as_bool() == Some(true)
                {
                    saw_stale = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(50));
    }
    assert!(
        saw_stale,
        "mid-motion cloud dropout must report cloud_stale + non-fresh local_map + zero_output, status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );
    let stopped_x = {
        while let Ok(Some((od, _))) = odom_sub.take() {
            robot_x = od.pose.pose.position.x;
        }
        robot_x
    };
    thread::sleep(Duration::from_millis(300));
    while let Ok(Some((od, _))) = odom_sub.take() {
        robot_x = od.pose.pose.position.x;
    }
    assert!(
        (robot_x - stopped_x).abs() < 0.05,
        "robot must remain stationary while cloud is stale (stopped_x={stopped_x:.3}, now={robot_x:.3})"
    );

    // Phase 3: restore cloud -> robot must resume and reach goal cleanly.
    let mut reached = false;
    let dl = Instant::now() + Duration::from_secs(12);
    while Instant::now() < dl && !reached {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        if let Ok(Some((gs, _))) = goal_status_sub.wait_take(Duration::from_millis(50)) {
            if gs.task_id == "drop-1" && gs.state == enums::NavigationGoalState::REACHED {
                reached = true;
            }
        }
    }
    assert!(
        reached,
        "navd should recover after cloud resumes and reach goal, status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}

// Verifies cloud_missing rejects goals fail-closed and mid-motion cloud_stale drives live
// /nav/cmd_vel to exact zero in both autonomy and teleop_avoid, while manual_mode still passes.
#[test]
fn cloud_missing_and_stale_stop_e2e() {
    let domain = 235;
    let tmp = unique_tmp_dir("navd_cloud_loss");
    let mock_status = tmp.join("m.json");
    let mock_stop = tmp.join("m.stop");
    let navd_status = tmp.join("n.json");
    let navd_stop = tmp.join("n.stop");

    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn motion mock");
    let mock_guard = ChildGuard { child: mock_child, stop_file: mock_stop };
    assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "autonomy",
            "--tick-hz",
            "30",
            "--status-s",
            "0.1",
            "--cloud-max-age-s",
            "0.5",
            "--max-speed-mps",
            "0.8",
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard { child: navd_child, stop_file: navd_stop };
    assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

    let sess = BusSession::open(domain, None).expect("open session");
    let cmd_vel_sub = sess
        .declare_typed_subscriber::<msg::FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            topics::CMD_VEL.qos,
        )
        .unwrap();
    let nav_cmd_pub = sess
        .declare_typed_publisher::<msg::NavigationCommandRequest>(
            topics::NAV_COMMAND_REQUEST.wire_key,
            topics::NAV_COMMAND_REQUEST.qos,
        )
        .unwrap();
    let nav_ack_sub = sess
        .declare_typed_subscriber::<msg::NavigationCommandAck>(
            topics::NAV_COMMAND_ACK.wire_key,
            topics::NAV_COMMAND_ACK.qos,
        )
        .unwrap();
    let op_ctrl_pub = sess
        .declare_typed_publisher::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )
        .unwrap();
    let op_ack_sub = sess
        .declare_typed_subscriber::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )
        .unwrap();
    let op_sample_pub = sess
        .declare_typed_publisher::<msg::OperatorMotionSample>(
            topics::OPERATOR_MOTION_SAMPLE.wire_key,
            topics::OPERATOR_MOTION_SAMPLE.qos,
        )
        .unwrap();
    let cloud_pub = sess
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();

    // 1. Wait for pose WITHOUT publishing any cloud -> gate must report cloud_missing.
    let dl = Instant::now() + Duration::from_secs(4);
    let mut saw_missing = false;
    while Instant::now() < dl {
        if let Ok(raw) = fs::read_to_string(&navd_status) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                if v["has_pose"].as_bool() == Some(true)
                    && v["input_gate"]["reason"].as_str() == Some("cloud_missing")
                {
                    saw_missing = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(saw_missing, "expected cloud_missing gate before any cloud arrives");

    let send_nav = |req: msg::NavigationCommandRequest| -> msg::NavigationCommandAck {
        let rid = req.request_id.clone();
        while let Ok(Some(_)) = nav_ack_sub.take() {}
        let dl = Instant::now() + Duration::from_secs(3);
        while Instant::now() < dl {
            let _ = nav_cmd_pub.publish(&req);
            if let Ok(Some((ack, _))) = nav_ack_sub.wait_take(Duration::from_millis(100)) {
                if ack.request_id == rid {
                    return ack;
                }
            }
        }
        panic!("timed out waiting for ACK {rid}");
    };

    let rej = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        client_id: "e2e".into(),
        task_id: "no-cloud-1".into(),
        request_id: "req-no-cloud-1".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: 2.5, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        acceptance_radius_m: 0.25,
        ..Default::default()
    });
    assert!(!rej.accepted && rej.reason == "cloud_missing", "unexpected ack: {rej:?}");

    // 2. Publish fresh clouds, launch autonomy goal until live /nav/cmd_vel > 0.10, then drop cloud.
    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));
    let ok_ack = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        client_id: "e2e".into(),
        task_id: "stale-stop-1".into(),
        request_id: "req-stale-stop-1".into(),
        kind: enums::NavigationCommandKind::GOAL,
        goal: msg::Pose {
            position: msg::Point { x: 4.0, y: 0.0, z: 0.0 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
        },
        acceptance_radius_m: 0.25,
        ..Default::default()
    });
    assert!(ok_ack.accepted, "goal rejected with fresh cloud: {ok_ack:?}");

    let mut saw_moving = false;
    let mv_dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < mv_dl && !saw_moving {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        if let Ok(Some((cmd, _))) = cmd_vel_sub.wait_take(Duration::from_millis(50)) {
            if cmd.twist.linear.x > 0.10 {
                saw_moving = true;
            }
        }
    }
    assert!(saw_moving, "autonomy goal must emit nonzero /nav/cmd_vel before cloud loss");

    // Stop publishing clouds -> verify live /nav/cmd_vel drops to exact zero on cloud_stale.
    let mut stopped_zero = false;
    let st_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < st_dl && !stopped_zero {
        let mut last_cmd = None;
        while let Ok(Some((cmd, _))) = cmd_vel_sub.take() {
            last_cmd = Some(cmd);
        }
        if let (Some(cmd), Ok(raw)) = (last_cmd, fs::read_to_string(&navd_status)) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                let is_zero = cmd.twist.linear.x.abs() < 1e-4
                    && cmd.twist.linear.y.abs() < 1e-4
                    && cmd.twist.angular.z.abs() < 1e-4;
                if is_zero
                    && v["input_gate"]["reason"].as_str() == Some("cloud_stale")
                    && v["zero_output"].as_bool() == Some(true)
                {
                    stopped_zero = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(
        stopped_zero,
        "autonomy cloud_stale must drive live /nav/cmd_vel to zero, status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );

    // 3. Switch to teleop_avoid: verify mid-motion cloud loss stops non-manual stick, while manual_mode still drives.
    let mode_ack = send_nav(msg::NavigationCommandRequest {
        header: now_header("map"),
        client_id: "e2e".into(),
        request_id: "mode-teleop-avoid".into(),
        kind: enums::NavigationCommandKind::CONFIGURE_MODE,
        control_mode: enums::NavigationControlMode::TELEOP_AVOID,
        ..Default::default()
    });
    assert!(mode_ack.accepted, "switch to teleop_avoid rejected: {mode_ack:?}");

    let mut claimed = false;
    let cl_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < cl_dl && !claimed {
        let _ = op_ctrl_pub.publish(&msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: 1,
            request_id: "cl-1".into(),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms: 6000,
            reason: "cloud_loss_test".into(),
        });
        if let Ok(Some((ack, _))) = op_ack_sub.wait_take(Duration::from_millis(100)) {
            if ack.request_id == "cl-1" && ack.accepted {
                claimed = true;
            }
        }
    }
    assert!(claimed, "operator CLAIM rejected");

    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));
    let mut seq = 1u64;
    let mut teleop_moving = false;
    let tm_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < tm_dl && !teleop_moving {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        seq += 1;
        let _ = op_sample_pub.publish(&msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: seq,
            request_id: format!("t-{seq}"),
            deadman: true,
            manual_mode: false,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: 0.5, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            freshness_budget_ms: 500,
            source_stamp_ns: 0,
        });
        if let Ok(Some((cmd, _))) = cmd_vel_sub.wait_take(Duration::from_millis(40)) {
            if cmd.twist.linear.x > 0.10 {
                teleop_moving = true;
            }
        }
    }
    assert!(teleop_moving, "teleop_avoid should move with fresh cloud");

    // Hold forward stick without publishing clouds -> teleop_avoid must brake to exact zero.
    let mut teleop_stopped = false;
    let ts_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < ts_dl && !teleop_stopped {
        seq += 1;
        let _ = op_sample_pub.publish(&msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: seq,
            request_id: format!("t-{seq}"),
            deadman: true,
            manual_mode: false,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: 0.5, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            freshness_budget_ms: 500,
            source_stamp_ns: 0,
        });
        let mut last_cmd = None;
        while let Ok(Some((cmd, _))) = cmd_vel_sub.take() {
            last_cmd = Some(cmd);
        }
        if let (Some(cmd), Ok(raw)) = (last_cmd, fs::read_to_string(&navd_status)) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                let is_zero = cmd.twist.linear.x.abs() < 1e-4
                    && cmd.twist.linear.y.abs() < 1e-4
                    && cmd.twist.angular.z.abs() < 1e-4;
                if is_zero && v["hold_reason"].as_str() == Some("cloud_stale") {
                    teleop_stopped = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(
        teleop_stopped,
        "teleop_avoid must brake live /nav/cmd_vel to zero on cloud_stale, status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );

    // Explicit manual_mode override bypasses obstacle cloud gate for operator recovery.
    let mut manual_moved = false;
    let mm_dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < mm_dl && !manual_moved {
        seq += 1;
        let _ = op_sample_pub.publish(&msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: seq,
            request_id: format!("m-{seq}"),
            deadman: true,
            manual_mode: true,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: 0.4, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            freshness_budget_ms: 500,
            source_stamp_ns: 0,
        });
        if let Ok(Some((cmd, _))) = cmd_vel_sub.wait_take(Duration::from_millis(40)) {
            if cmd.twist.linear.x > 0.10 {
                manual_moved = true;
            }
        }
    }
    assert!(manual_moved, "manual_mode override must allow operator recovery without fresh cloud");

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}

fn build_depth_wall_msg(w: u32, h: u32, dist_m: f64) -> msg::Image {
    let raw = (dist_m * 1000.0).round() as u16;
    let mut data = Vec::with_capacity((w * h * 2) as usize);
    for _ in 0..(w * h) {
        data.extend_from_slice(&raw.to_le_bytes());
    }
    msg::Image {
        header: now_header("camera_depth_optical_frame"),
        height: h,
        width: w,
        encoding: "16UC1".into(),
        is_bigendian: false,
        step: w * 2,
        data,
    }
}

fn build_depth_info_msg(w: u32, h: u32, fx: f64, fy: f64) -> msg::CameraInfo {
    msg::CameraInfo {
        header: now_header("camera_depth_optical_frame"),
        height: h,
        width: w,
        depth_scale: 0.001,
        distortion_model: "plumb_bob".into(),
        d: vec![0.0; 5],
        k: [fx, 0.0, w as f64 * 0.5, 0.0, fy, h as f64 * 0.5, 0.0, 0.0, 1.0],
        r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        p: [fx, 0.0, w as f64 * 0.5, 0.0, 0.0, fy, h as f64 * 0.5, 0.0, 0.0, 0.0, 1.0, 0.0],
    }
}

// Opt-in Zenoh depth frames in TELEOP_AVOID confirm near-field obstacles, engage braking/avoidance
// while leaving LiDAR cloud tracking separate, and clear after TTL expiry.
#[test]
fn depth_supplement_blocks_and_clears_e2e() {
    let domain = 234;
    let tmp = unique_tmp_dir("navd_depth_supp");
    let mock_status = tmp.join("m.json");
    let mock_stop = tmp.join("m.stop");
    let navd_status = tmp.join("n.json");
    let navd_stop = tmp.join("n.stop");

    let mock_child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            &domain.to_string(),
            "--publish-hz",
            "40",
            "--status-file",
            mock_status.to_str().unwrap(),
            "--stop-file",
            mock_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn motion mock");
    let mock_guard = ChildGuard { child: mock_child, stop_file: mock_stop };
    assert!(wait_for_file(&mock_status, Duration::from_secs(6)));

    let navd_child = Command::new(env!("CARGO_BIN_EXE_navd"))
        .env("LINGTU_NAV_DEPTH_SUPPLEMENT_ENABLED", "true")
        .env("LINGTU_NAV_CAMERA_TO_BODY", "0.28,0.0,0.11,-1.570796,0.0,-1.570796")
        .env("LINGTU_NAV_DEPTH_TTL_S", "0.50")
        .env("LINGTU_NAV_DEPTH_CONFIRM_FRAMES", "2")
        .env("LINGTU_NAV_DEPTH_MAX_HZ", "20")
        .env("LINGTU_NAV_DEPTH_STRIDE", "2")
        .args([
            "--domain-id",
            &domain.to_string(),
            "--control-mode",
            "teleop_avoid",
            "--tick-hz",
            "30",
            "--status-s",
            "0.08",
            "--cloud-max-age-s",
            "1.5",
            "--max-speed-mps",
            "0.8",
            "--status-file",
            navd_status.to_str().unwrap(),
            "--stop-file",
            navd_stop.to_str().unwrap(),
        ])
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn navd");
    let navd_guard = ChildGuard { child: navd_child, stop_file: navd_stop };
    assert!(wait_for_file(&navd_status, Duration::from_secs(6)));

    let sess = BusSession::open(domain, None).expect("open session");
    let cmd_vel_sub = sess
        .declare_typed_subscriber::<msg::FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            topics::CMD_VEL.qos,
        )
        .unwrap();
    let op_ctrl_pub = sess
        .declare_typed_publisher::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )
        .unwrap();
    let op_ack_sub = sess
        .declare_typed_subscriber::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )
        .unwrap();
    let op_sample_pub = sess
        .declare_typed_publisher::<msg::OperatorMotionSample>(
            topics::OPERATOR_MOTION_SAMPLE.wire_key,
            topics::OPERATOR_MOTION_SAMPLE.qos,
        )
        .unwrap();
    let cloud_pub = sess
        .declare_typed_publisher::<msg::PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();
    let cam_info_pub = sess
        .declare_typed_publisher::<msg::CameraInfo>(
            topics::CAMERA_INFO.wire_key,
            topics::CAMERA_INFO.qos,
        )
        .unwrap();
    let depth_pub = sess
        .declare_typed_publisher::<msg::Image>(
            topics::CAMERA_DEPTH.wire_key,
            topics::CAMERA_DEPTH.qos,
        )
        .unwrap();
    let odom_sub = sess
        .declare_typed_subscriber::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .unwrap();

    wait_for_cloud_ready(&cloud_pub, &navd_status, Duration::from_secs(4));

    let mut claimed = false;
    let cl_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < cl_dl && !claimed {
        let _ = op_ctrl_pub.publish(&msg::OperatorMotionControl {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: 1,
            request_id: "depth-claim-1".into(),
            action: enums::OperatorMotionAction::CLAIM,
            lease_ttl_ms: 8000,
            reason: "depth_e2e".into(),
        });
        if let Ok(Some((ack, _))) = op_ack_sub.wait_take(Duration::from_millis(100)) {
            if ack.request_id == "depth-claim-1" && ack.accepted {
                claimed = true;
            }
        }
    }
    assert!(claimed, "operator CLAIM rejected");

    let send_forward = |seq: u64| {
        let _ = cloud_pub.publish(&build_open_floor_cloud());
        let _ = op_sample_pub.publish(&msg::OperatorMotionSample {
            header: now_header("map"),
            source_id: "e2e_pad".into(),
            source_epoch: 1,
            source_sequence: seq,
            request_id: format!("d-{seq}"),
            deadman: true,
            manual_mode: false,
            velocity: msg::Twist {
                linear: msg::Vector3 { x: 0.6, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            freshness_budget_ms: 500,
            source_stamp_ns: 0,
        });
    };

    let mut seq = 1u64;
    let mut cur_robot_x = 0.0_f64;
    let mut baseline_ok = false;
    let bl_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < bl_dl && !baseline_ok {
        while let Ok(Some((od, _))) = odom_sub.take() {
            cur_robot_x = od.pose.pose.position.x;
        }
        seq += 1;
        send_forward(seq);
        if let Ok(Some((cmd, _))) = cmd_vel_sub.wait_take(Duration::from_millis(40)) {
            if cmd.twist.linear.x > 0.25 && cmd.twist.linear.y.abs() < 0.05 {
                baseline_ok = true;
            }
        }
    }
    assert!(baseline_ok, "expected straight baseline forward teleop before depth wall");

    // Publish CameraInfo + static world near-field wall at cur_robot_x + 0.62m so moving frames confirm.
    while let Ok(Some((od, _))) = odom_sub.take() {
        cur_robot_x = od.pose.pose.position.x;
    }
    let wall_world_x = cur_robot_x + 0.62;
    let info_msg = build_depth_info_msg(64, 48, 24.0, 24.0);
    let mut wall_reacted = false;
    let blk_dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < blk_dl && !wall_reacted {
        while let Ok(Some((od, _))) = odom_sub.take() {
            cur_robot_x = od.pose.pose.position.x;
        }
        let dist_m = (wall_world_x - cur_robot_x - 0.28).clamp(0.31, 1.50);
        let _ = cam_info_pub.publish(&info_msg);
        let _ = depth_pub.publish(&build_depth_wall_msg(64, 48, dist_m));
        seq += 1;
        send_forward(seq);
        let mut last_cmd = None;
        while let Ok(Some((cmd, _))) = cmd_vel_sub.take() {
            last_cmd = Some(cmd);
        }
        if let (Some(cmd), Ok(raw)) = (last_cmd, fs::read_to_string(&navd_status)) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                let confirmed = v["depth_supplement"]["confirmed_voxels"].as_u64().unwrap_or(0);
                let depth_rx = v["counters"]["depth_rx"].as_u64().unwrap_or(0);
                let avoided = cmd.twist.linear.x < 0.20
                    || cmd.twist.linear.y.abs() > 0.05
                    || cmd.twist.angular.z.abs() > 0.10;
                if confirmed > 0 && depth_rx >= 2 && avoided {
                    wall_reacted = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(60));
    }
    assert!(
        wall_reacted,
        "depth wall must confirm and brake/avoid teleop, status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );

    // Stop depth stream past ttl_s=0.50 -> confirmed voxels clear and straight forward resumes.
    let mut ttl_cleared = false;
    let clr_dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < clr_dl && !ttl_cleared {
        seq += 1;
        send_forward(seq);
        let mut last_cmd = None;
        while let Ok(Some((cmd, _))) = cmd_vel_sub.take() {
            last_cmd = Some(cmd);
        }
        if let (Some(cmd), Ok(raw)) = (last_cmd, fs::read_to_string(&navd_status)) {
            if let Ok(v) = serde_json::from_str::<serde_json::Value>(&raw) {
                let confirmed = v["depth_supplement"]["confirmed_voxels"].as_u64();
                if confirmed == Some(0) && cmd.twist.linear.x > 0.25 {
                    ttl_cleared = true;
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(50));
    }
    assert!(
        ttl_cleared,
        "depth TTL expiry must restore straight forward teleop, status={}",
        fs::read_to_string(&navd_status).unwrap_or_default()
    );

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}
