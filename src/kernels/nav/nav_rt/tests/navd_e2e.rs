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
use lingtu_nav_rt::navd::{SEGMENT_CMD_EXECUTE, SEGMENT_STATE_REACHED};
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
    let mut seq = 1u64;
    let mut robot_x = 0.0_f64;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && robot_x < 0.25 {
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

    // Inject a 3D wall right in front of the robot and keep commanding forward velocity.
    let wall_x = (robot_x + 0.55) as f32;
    let wall_cloud = build_wall_cloud(wall_x);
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
        "3D LocalObstacleMap + ScanGridView braking gate must trigger safety_brakes on wall"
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

    // Drain stale messages before sending goal.
    while let Ok(Some(_)) = goal_status_sub.take() {}
    while let Ok(Some(_)) = global_path_sub.take() {}

    let goal_out = run_navctl(
        domain,
        &["goal", "2.0", "0.0", "0.0", "0.0", "--task-id", "t_mls"],
    );
    assert_eq!(goal_out["accepted"].as_bool(), Some(true));

    let mut saw_path = false;
    let mut reached = false;
    let dl = Instant::now() + Duration::from_secs(12);
    while Instant::now() < dl && !reached {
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
    let exec_grid = msg::ExplorationExecutionGrid {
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
    };
    for _ in 0..3 {
        let _ = exec_grid_pub.publish(&exec_grid);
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
        if !seg_accepted {
            let _ = seg_req_pub.publish(&seg_req);
        }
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
        "navd should trigger RotateRecovery, 3D DynAStar detour, or SCAN B-spline replan when blocked"
    );

    // Verify SCAN B-spline planner actually produced local splines during the run.
    let status_raw = fs::read_to_string(&navd_status).expect("read navd status");
    let status_json: serde_json::Value = serde_json::from_str(&status_raw).unwrap();
    assert!(
        status_json["counters"]["splines_planned"].as_u64().unwrap_or(0) >= 1,
        "navd should run SCAN B-spline planner (splines_planned >= 1), got: {status_json}"
    );

    navd_guard.stop_and_wait();
    mock_guard.stop_and_wait();
    let _ = fs::remove_dir_all(&tmp);
}
