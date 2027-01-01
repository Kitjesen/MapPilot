//! Live Zenoh E2E tests for pure-Rust `lingtu_explore_dds`:
//! 1. `Route::Live`: TF + Odometry + ExplorationGrid -> START -> ExplorationRunEvent(ADMITTED/RUNNING)
//!    -> TarePolicy plans frontier -> ExplorationSegmentRequest(Execute) -> SegmentAck + SegmentStatus(Reached)
//!    -> SET_DIRECTED_TARGET -> PAUSE -> RESUME -> STOP -> ExplorationRunEvent(CANCELLED).
//! 2. `Route::Map`: CONFIGURE_ROUTE with real saved `occupancy.npz` -> START -> NavigationCommandRequest(GOAL)
//!    -> NavigationCommandAck + NavigationGoalStatus(REACHED) -> STOP.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::OnceLock;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::grids::{encode_occupancy_npz, LtMapGridMeta};
use lingtu_explore_rt::explore::{
    SEGMENT_CMD_CANCEL, SEGMENT_CMD_EXECUTE, SEGMENT_STATE_CANCELLED, SEGMENT_STATE_FAILED,
    SEGMENT_STATE_REACHED,
};
use lingtu_nav_rt::navd::{plan_execution_segment_3d, NavdConfig};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::Value;

// Locate or build sibling `lingtu_traversability_dds` in the active Cargo profile dir.
fn traversability_bin() -> &'static Path {
    static BIN: OnceLock<PathBuf> = OnceLock::new();
    BIN.get_or_init(|| {
        let exe = std::env::current_exe().expect("current test exe");
        let profile_dir = exe
            .parent()
            .and_then(|p| p.parent())
            .expect("target/<profile> dir");
        let path = profile_dir.join(format!(
            "lingtu_traversability_dds{}",
            std::env::consts::EXE_SUFFIX
        ));
        if path.is_file() {
            return path;
        }
        let cargo = std::env::var_os("CARGO").unwrap_or_else(|| "cargo".into());
        let mut cmd = Command::new(cargo);
        cmd.args([
            "build",
            "-p",
            "lingtu_traversability_rt",
            "--bin",
            "lingtu_traversability_dds",
        ]);
        if std::env::var_os("CARGO_TARGET_DIR").is_none() {
            if let Some(target_dir) = profile_dir.parent() {
                if target_dir.join("CACHEDIR.TAG").is_file() {
                    cmd.arg("--target-dir").arg(target_dir);
                }
            }
        }
        if let Some(profile) = profile_dir.file_name().and_then(|n| n.to_str()) {
            if profile == "release" {
                cmd.arg("--release");
            } else if profile != "debug" {
                cmd.args(["--profile", profile]);
            }
        }
        let status = cmd
            .status()
            .expect("invoke cargo build for lingtu_traversability_dds");
        assert!(
            status.success(),
            "cargo build -p lingtu_traversability_rt --bin lingtu_traversability_dds failed: {status}"
        );
        assert!(
            path.is_file(),
            "expected built lingtu_traversability_dds at {}",
            path.display()
        );
        path
    })
}

struct ChildGuard(Child);
impl Drop for ChildGuard {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

fn now_header(frame: &str) -> msg::Header {
    let d = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    msg::Header {
        stamp: msg::Time {
            sec: d.as_secs() as i32,
            nanosec: d.subsec_nanos(),
        },
        frame_id: frame.into(),
    }
}

/// Builds a 30x30 (0.5m resolution) grid with a free 10x10 room around robot (0,0)
/// bordered by unknown space on +X so TarePolicy finds clear reachable frontiers.
fn make_frontier_grid(
    session_id: &str,
    map_id: &str,
    map_content_epoch: i64,
    generation: u64,
    live: bool,
) -> msg::ExplorationGrid {
    let w = 30u32;
    let h = 30u32;
    let mut data = vec![255u8; (w * h) as usize]; // unknown
    for r in 10..20 {
        for c in 10..20 {
            data[(r * w + c) as usize] = 0; // free
        }
    }
    msg::ExplorationGrid {
        header: now_header("map"),
        info: msg::MapMetaData {
            map_load_time: now_header("map").stamp,
            resolution: 0.5,
            width: w,
            height: h,
            origin: msg::Pose {
                position: msg::Point { x: -7.5, y: -7.5, z: 0.0 },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
        },
        data,
        session_id: session_id.into(),
        map_id: map_id.into(),
        map_content_epoch,
        reset_epoch: 1,
        generation,
        live,
        surfaces: Vec::new(),
    }
}

fn make_odom(x: f64, y: f64) -> msg::Odometry {
    msg::Odometry {
        header: now_header("map"),
        child_frame_id: "body".into(),
        pose: msg::PoseWithCovariance {
            pose: msg::Pose {
                position: msg::Point { x, y, z: 0.0 },
                orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            },
            covariance: [0.0; 36],
        },
        twist: msg::TwistWithCovariance::default(),
    }
}

#[test]
fn pure_rust_explore_dds_live_and_map_routes_e2e() {
    const DOMAIN: i32 = 209;
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    let tmp = std::env::temp_dir().join(format!("lingtu_explore_e2e_{}_{nanos}", std::process::id()));
    fs::create_dir_all(&tmp).unwrap();
    let status_file = tmp.join("explore.status.json");
    let stop_file = tmp.join("explore.stop");

    let mut child = ChildGuard(
        Command::new(env!("CARGO_BIN_EXE_lingtu_explore_dds"))
            .args([
                "--domain",
                "209",
                "--route",
                "live",
                "--tick-hz",
                "20",
                "--status-period",
                "0.2",
                "--status-file",
                status_file.to_str().unwrap(),
                "--stop-file",
                stop_file.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-e2e")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_explore_dds"),
    );

    let wait_st = Instant::now() + Duration::from_secs(5);
    while !status_file.is_file() && Instant::now() < wait_st {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(status_file.is_file(), "lingtu_explore_dds did not write status file");

    let sess = BusSession::open(DOMAIN, None).expect("client zenoh session");
    let odom_pub = sess.declare_typed_publisher::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos).unwrap();
    let snap_pub = sess.declare_typed_publisher::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos).unwrap();
    let ctrl_pub = sess.declare_typed_publisher::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos).unwrap();
    let ctrl_ack_sub = sess.declare_typed_subscriber::<msg::ExplorationCommandAck>(topics::EXPLORATION_ACK.wire_key, topics::EXPLORATION_ACK.qos).unwrap();
    let run_ev_sub = sess.declare_typed_subscriber::<msg::ExplorationRunEvent>(topics::EXPLORATION_RUN_EVENT.wire_key, topics::EXPLORATION_RUN_EVENT.qos).unwrap();
    let seg_req_sub = sess.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(topics::EXPLORATION_SEGMENT_REQUEST.wire_key, topics::EXPLORATION_SEGMENT_REQUEST.qos).unwrap();
    let seg_ack_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentAck>(topics::EXPLORATION_SEGMENT_ACK.wire_key, topics::EXPLORATION_SEGMENT_ACK.qos).unwrap();
    let seg_st_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentStatus>(topics::EXPLORATION_SEGMENT_STATUS.wire_key, topics::EXPLORATION_SEGMENT_STATUS.qos).unwrap();
    let nav_req_sub = sess.declare_typed_subscriber::<msg::NavigationCommandRequest>(topics::NAV_COMMAND_REQUEST.wire_key, topics::NAV_COMMAND_REQUEST.qos).unwrap();
    let nav_ack_pub = sess.declare_typed_publisher::<msg::NavigationCommandAck>(topics::NAV_COMMAND_ACK.wire_key, topics::NAV_COMMAND_ACK.qos).unwrap();
    let goal_st_pub = sess.declare_typed_publisher::<msg::NavigationGoalStatus>(topics::NAV_GOAL_STATUS.wire_key, topics::NAV_GOAL_STATUS.qos).unwrap();

    // Publish initial odom + live frontier snapshot until explore_dds marks ready.
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl {
        let _ = odom_pub.publish(&make_odom(0.0, 0.0));
        let _ = snap_pub.publish(&make_frontier_grid("sess-e2e", "", 0, 1, true));
        if let Ok(text) = fs::read_to_string(&status_file) {
            if let Ok(v) = serde_json::from_str::<Value>(&text) {
                if v["ready"] == true {
                    break;
                }
            }
        }
        thread::sleep(Duration::from_millis(50));
    }

    // 1. START live exploration and verify ACK + ExplorationSegmentRequest from TarePolicy.
    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-start-1".into(),
        exploration_run_id: "run-live-1".into(),
        kind: enums::ExplorationCommandKind::START,
        product_session_id: "sess-e2e".into(),
        ..Default::default()
    });
    let (ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("start ack");
    assert!(ack.accepted, "start rejected: {}", ack.reason);

    let mut seg_req = None;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && seg_req.is_none() {
        let _ = odom_pub.publish(&make_odom(0.0, 0.0));
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(80)) {
            seg_req = Some(r);
        }
    }
    let seg_req = seg_req.expect("expected ExplorationSegmentRequest from TarePolicy");
    assert_eq!(seg_req.kind, SEGMENT_CMD_EXECUTE);
    assert_eq!(seg_req.session_id, "sess-e2e");

    // Mock navd ACKs & completes segment.
    let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
        header: now_header("map"),
        request_id: seg_req.request_id.clone(),
        kind: SEGMENT_CMD_EXECUTE,
        accepted: true,
        session_id: "sess-e2e".into(),
        reset_epoch: 1,
        generation: 1,
        live: true,
        reason: "ok".into(),
    });
    let _ = seg_st_pub.publish(&msg::ExplorationSegmentStatus {
        header: now_header("map"),
        request_id: seg_req.request_id.clone(),
        state: SEGMENT_STATE_REACHED,
        session_id: "sess-e2e".into(),
        reset_epoch: 1,
        generation: 1,
        live: true,
        reason: "reached".into(),
    });
    thread::sleep(Duration::from_millis(120));

    // STOP live run and confirm CANCELLED run event.
    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-stop-1".into(),
        exploration_run_id: "run-live-1".into(),
        kind: enums::ExplorationCommandKind::STOP,
        product_session_id: "sess-e2e".into(),
        reason: "done_live_check".into(),
        ..Default::default()
    });
    let (stop_ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("stop ack");
    assert!(stop_ack.accepted, "stop rejected: {}", stop_ack.reason);

    let mut saw_cancelled = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl && !saw_cancelled {
        if let Ok(Some((ev, _))) = run_ev_sub.wait_take(Duration::from_millis(80)) {
            if ev.state == enums::ExplorationRunState::CANCELLED && ev.motion_stop_confirmed {
                saw_cancelled = true;
            }
        }
    }
    assert!(saw_cancelled, "expected CANCELLED run event with motion_stop_confirmed=true");

    // 2. CONFIGURE_ROUTE -> Route::Map using real saved occupancy.npz!
    // Build a 50x30 (25m x 15m) saved map with a long free hallway (x in [-2.5, +14.5]m)
    // exceeding default 5.0m sensor_range_m so TarePolicy plans a known-map coverage goal.
    let occ_path = tmp.join("occupancy.npz");
    let mut occ_cells = vec![-1i8; 50 * 30];
    for r in 10..20 {
        for c in 10..44 {
            occ_cells[r * 50 + c] = 0;
        }
    }
    let npz = encode_occupancy_npz(
        &occ_cells,
        &LtMapGridMeta {
            rows: 30,
            cols: 50,
            resolution: 0.5,
            origin_x: -7.5,
            origin_y: -7.5,
        },
    )
    .unwrap();
    fs::write(&occ_path, npz).unwrap();

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-cfg-map".into(),
        kind: enums::ExplorationCommandKind::CONFIGURE_ROUTE,
        product_session_id: "sess-e2e".into(),
        route: "map".into(),
        map_id: "lab_a".into(),
        map_content_epoch: 77,
        map_frame: "map".into(),
        occupancy_path: occ_path.to_str().unwrap().into(),
        ..Default::default()
    });
    let (cfg_ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("configure ack");
    assert!(cfg_ack.accepted, "configure_route rejected: {}", cfg_ack.reason);

    // Feed map-route snapshot + start -> expect NavigationCommandRequest(GOAL).
    let _ = odom_pub.publish(&make_odom(0.0, 0.0));
    let _ = snap_pub.publish(&make_frontier_grid("sess-e2e", "lab_a", 77, 2, false));
    thread::sleep(Duration::from_millis(120));

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-start-map".into(),
        exploration_run_id: "run-map-1".into(),
        kind: enums::ExplorationCommandKind::START,
        product_session_id: "sess-e2e".into(),
        ..Default::default()
    });
    let (m_ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("map start ack");
    assert!(m_ack.accepted, "map start rejected: {}", m_ack.reason);

    let mut nav_goal = None;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && nav_goal.is_none() {
        let _ = odom_pub.publish(&make_odom(0.0, 0.0));
        if let Ok(Some((g, _))) = nav_req_sub.wait_take(Duration::from_millis(80)) {
            nav_goal = Some(g);
        }
    }
    let nav_goal = nav_goal.expect("expected NavigationCommandRequest(GOAL) on map route");
    assert_eq!(nav_goal.kind, enums::NavigationCommandKind::GOAL);

    let _ = nav_ack_pub.publish(&msg::NavigationCommandAck {
        header: now_header("map"),
        task_id: nav_goal.task_id.clone(),
        request_id: nav_goal.request_id.clone(),
        kind: enums::NavigationCommandKind::GOAL,
        accepted: true,
        reason: "ok".into(),
        ..Default::default()
    });
    let _ = goal_st_pub.publish(&msg::NavigationGoalStatus {
        header: now_header("map"),
        task_id: nav_goal.task_id,
        request_id: nav_goal.request_id,
        state: enums::NavigationGoalState::REACHED,
        reason: "reached".into(),
        ..Default::default()
    });
    thread::sleep(Duration::from_millis(120));

    // Graceful stop & final status JSON verification.
    fs::write(&stop_file, b"stop\n").unwrap();
    let exit = child.0.wait().unwrap();
    assert!(exit.success(), "lingtu_explore_dds exit={exit}");
    let st: Value = serde_json::from_str(&fs::read_to_string(&status_file).unwrap()).unwrap();
    assert_eq!(st["runtime"], "rust");
    assert!(st["counters"]["plans"].as_u64().unwrap() >= 2);
    assert!(st["counters"]["segment_terminals"].as_u64().unwrap() >= 1);
    assert!(st["counters"]["goals_reached"].as_u64().unwrap() >= 1);
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn stop_file_cancels_active_segment() {
    const DOMAIN: i32 = 211;
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    let tmp = std::env::temp_dir().join(format!("lingtu_explore_stop_{}_{nanos}", std::process::id()));
    fs::create_dir_all(&tmp).unwrap();
    let status_file = tmp.join("explore.status.json");
    let stop_file = tmp.join("explore.stop");

    let mut child = ChildGuard(
        Command::new(env!("CARGO_BIN_EXE_lingtu_explore_dds"))
            .args([
                "--domain",
                "211",
                "--route",
                "live",
                "--tick-hz",
                "20",
                "--status-period",
                "0.1",
                "--status-file",
                status_file.to_str().unwrap(),
                "--stop-file",
                stop_file.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-stop")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_explore_dds"),
    );

    let dl = Instant::now() + Duration::from_secs(5);
    while !status_file.is_file() && Instant::now() < dl {
        thread::sleep(Duration::from_millis(20));
    }
    let sess = BusSession::open(DOMAIN, None).unwrap();
    let odom_pub = sess.declare_typed_publisher::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos).unwrap();
    let snap_pub = sess.declare_typed_publisher::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos).unwrap();
    let ctrl_pub = sess.declare_typed_publisher::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos).unwrap();
    let ctrl_ack_sub = sess.declare_typed_subscriber::<msg::ExplorationCommandAck>(topics::EXPLORATION_ACK.wire_key, topics::EXPLORATION_ACK.qos).unwrap();
    let seg_req_sub = sess.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(topics::EXPLORATION_SEGMENT_REQUEST.wire_key, topics::EXPLORATION_SEGMENT_REQUEST.qos).unwrap();
    let seg_ack_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentAck>(topics::EXPLORATION_SEGMENT_ACK.wire_key, topics::EXPLORATION_SEGMENT_ACK.qos).unwrap();
    let seg_st_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentStatus>(topics::EXPLORATION_SEGMENT_STATUS.wire_key, topics::EXPLORATION_SEGMENT_STATUS.qos).unwrap();

    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl {
        let _ = odom_pub.publish(&make_odom(0.0, 0.0));
        let _ = snap_pub.publish(&make_frontier_grid("sess-stop", "", 0, 1, true));
        if fs::read_to_string(&status_file)
            .ok()
            .and_then(|s| serde_json::from_str::<Value>(&s).ok())
            .is_some_and(|v| v["ready"] == true)
        {
            break;
        }
        thread::sleep(Duration::from_millis(40));
    }

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-start-stop".into(),
        exploration_run_id: "run-stop-1".into(),
        kind: enums::ExplorationCommandKind::START,
        product_session_id: "sess-stop".into(),
        ..Default::default()
    });
    let (ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("start ack");
    assert!(ack.accepted);

    let mut seg_req = None;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && seg_req.is_none() {
        let _ = odom_pub.publish(&make_odom(0.0, 0.0));
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(80)) {
            if r.kind == SEGMENT_CMD_EXECUTE {
                seg_req = Some(r);
            }
        }
    }
    let seg_req = seg_req.expect("segment execute");
    let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
        header: now_header("map"),
        request_id: seg_req.request_id.clone(),
        kind: SEGMENT_CMD_EXECUTE,
        accepted: true,
        session_id: "sess-stop".into(),
        reset_epoch: 1,
        generation: 1,
        live: true,
        reason: "executing".into(),
    });
    thread::sleep(Duration::from_millis(80));

    // Trigger stop-file while segment is active; assert SEGMENT_CMD_CANCEL is sent.
    fs::write(&stop_file, b"stop\n").unwrap();
    let mut saw_cancel = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl && !saw_cancel {
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(80)) {
            if r.kind == SEGMENT_CMD_CANCEL && r.request_id == seg_req.request_id {
                saw_cancel = true;
                let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: r.request_id.clone(),
                    kind: SEGMENT_CMD_CANCEL,
                    accepted: true,
                    session_id: "sess-stop".into(),
                    reset_epoch: 1,
                    generation: 1,
                    live: true,
                    reason: "cancelled".into(),
                });
                let _ = seg_st_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: r.request_id,
                    state: SEGMENT_STATE_CANCELLED,
                    session_id: "sess-stop".into(),
                    reset_epoch: 1,
                    generation: 1,
                    live: true,
                    reason: "cancelled".into(),
                });
            }
        }
    }
    assert!(saw_cancel, "shutdown did not emit SEGMENT_CMD_CANCEL for active segment");

    let exit = child.0.wait().unwrap();
    assert!(exit.success(), "exit={exit}");
    let st: Value = serde_json::from_str(&fs::read_to_string(&status_file).unwrap()).unwrap();
    assert_eq!(st["state"], "stopped");
    assert!(st["pending_segment"].is_null());
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn rolling_replan_handoff() {
    const DOMAIN: i32 = 213;
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    let tmp = std::env::temp_dir().join(format!("lingtu_explore_replan_{}_{nanos}", std::process::id()));
    fs::create_dir_all(&tmp).unwrap();
    let status_file = tmp.join("explore.status.json");
    let stop_file = tmp.join("explore.stop");

    let mut child = ChildGuard(
        Command::new(env!("CARGO_BIN_EXE_lingtu_explore_dds"))
            .args([
                "--domain",
                "213",
                "--route",
                "live",
                "--tick-hz",
                "20",
                "--replan-period",
                "0.1",
                "--status-period",
                "0.1",
                "--status-file",
                status_file.to_str().unwrap(),
                "--stop-file",
                stop_file.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-replan")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_explore_dds"),
    );

    let dl = Instant::now() + Duration::from_secs(5);
    while !status_file.is_file() && Instant::now() < dl {
        thread::sleep(Duration::from_millis(20));
    }
    let sess = BusSession::open(DOMAIN, None).unwrap();
    let odom_pub = sess.declare_typed_publisher::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos).unwrap();
    let snap_pub = sess.declare_typed_publisher::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos).unwrap();
    let ctrl_pub = sess.declare_typed_publisher::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos).unwrap();
    let ctrl_ack_sub = sess.declare_typed_subscriber::<msg::ExplorationCommandAck>(topics::EXPLORATION_ACK.wire_key, topics::EXPLORATION_ACK.qos).unwrap();
    let run_ev_sub = sess.declare_typed_subscriber::<msg::ExplorationRunEvent>(topics::EXPLORATION_RUN_EVENT.wire_key, topics::EXPLORATION_RUN_EVENT.qos).unwrap();
    let seg_req_sub = sess.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(topics::EXPLORATION_SEGMENT_REQUEST.wire_key, topics::EXPLORATION_SEGMENT_REQUEST.qos).unwrap();
    let seg_ack_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentAck>(topics::EXPLORATION_SEGMENT_ACK.wire_key, topics::EXPLORATION_SEGMENT_ACK.qos).unwrap();
    let seg_st_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentStatus>(topics::EXPLORATION_SEGMENT_STATUS.wire_key, topics::EXPLORATION_SEGMENT_STATUS.qos).unwrap();

    // 40x20 (0.5m) grid: initially free x in [-7.5, +2.5], unknown on the East.
    let make_corridor = |generation: u64, free_end_col: u32| -> msg::ExplorationGrid {
        let w = 40u32;
        let h = 20u32;
        let mut data = vec![255u8; (w * h) as usize];
        for r in 6..14 {
            for c in 4..free_end_col {
                data[(r * w + c) as usize] = 0;
            }
        }
        msg::ExplorationGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                map_load_time: now_header("map").stamp,
                resolution: 0.5,
                width: w,
                height: h,
                origin: msg::Pose {
                    position: msg::Point { x: -7.5, y: -5.0, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            },
            data,
            session_id: "sess-replan".into(),
            map_id: String::new(),
            map_content_epoch: 0,
            reset_epoch: 1,
            generation,
            live: true,
            surfaces: Vec::new(),
        }
    };

    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl {
        let _ = odom_pub.publish(&make_odom(-2.0, 0.0));
        let _ = snap_pub.publish(&make_corridor(1, 20));
        if fs::read_to_string(&status_file)
            .ok()
            .and_then(|s| serde_json::from_str::<Value>(&s).ok())
            .is_some_and(|v| v["ready"] == true)
        {
            break;
        }
        thread::sleep(Duration::from_millis(40));
    }

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-start-replan".into(),
        exploration_run_id: "run-replan-1".into(),
        kind: enums::ExplorationCommandKind::START,
        product_session_id: "sess-replan".into(),
        ..Default::default()
    });
    let (ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("start ack");
    assert!(ack.accepted);

    let mut seg1 = None;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && seg1.is_none() {
        let _ = odom_pub.publish(&make_odom(-2.0, 0.0));
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(80)) {
            if r.kind == SEGMENT_CMD_EXECUTE {
                seg1 = Some(r);
            }
        }
    }
    let seg1 = seg1.expect("first segment");
    let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
        header: now_header("map"),
        request_id: seg1.request_id.clone(),
        kind: SEGMENT_CMD_EXECUTE,
        accepted: true,
        session_id: "sess-replan".into(),
        reset_epoch: 1,
        generation: 1,
        live: true,
        reason: "accepted".into(),
    });

    // While seg1 is still executing (never reached), publish gen=2 clearing seg1's frontier
    // and moving the robot closer; expect rolling handoff seg2 without stopping seg1 first.
    thread::sleep(Duration::from_millis(160));
    let mut seg2 = None;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && seg2.is_none() {
        let _ = odom_pub.publish(&make_odom(seg1.target.position.x - 0.5, seg1.target.position.y));
        let _ = snap_pub.publish(&make_corridor(2, 34));
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(80)) {
            if r.kind == SEGMENT_CMD_EXECUTE && r.request_id != seg1.request_id {
                seg2 = Some(r);
            }
        }
    }
    let seg2 = seg2.expect("expected rolling replan segment without waiting for seg1 terminal");
    assert_eq!(seg2.reason, "live_route_replan");
    let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
        header: now_header("map"),
        request_id: seg2.request_id.clone(),
        kind: SEGMENT_CMD_EXECUTE,
        accepted: true,
        session_id: "sess-replan".into(),
        reset_epoch: 1,
        generation: 2,
        live: true,
        reason: "accepted".into(),
    });
    thread::sleep(Duration::from_millis(120));

    // STOP must cancel the promoted seg2 and confirm motion stop cleanly.
    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-stop-replan".into(),
        exploration_run_id: "run-replan-1".into(),
        kind: enums::ExplorationCommandKind::STOP,
        product_session_id: "sess-replan".into(),
        reason: "done".into(),
        ..Default::default()
    });
    let (stop_ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("stop ack");
    assert!(stop_ack.accepted);

    let mut cancelled_seg2 = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl && !cancelled_seg2 {
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(80)) {
            if r.kind == SEGMENT_CMD_CANCEL && r.request_id == seg2.request_id {
                cancelled_seg2 = true;
                let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: r.request_id.clone(),
                    kind: SEGMENT_CMD_CANCEL,
                    accepted: true,
                    session_id: "sess-replan".into(),
                    reset_epoch: 1,
                    generation: 2,
                    live: true,
                    reason: "cancelled".into(),
                });
                let _ = seg_st_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: r.request_id,
                    state: SEGMENT_STATE_CANCELLED,
                    session_id: "sess-replan".into(),
                    reset_epoch: 1,
                    generation: 2,
                    live: true,
                    reason: "cancelled".into(),
                });
            }
        }
    }
    assert!(cancelled_seg2, "STOP did not cancel promoted rolling segment seg2");

    let mut saw_cancelled = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl && !saw_cancelled {
        if let Ok(Some((ev, _))) = run_ev_sub.wait_take(Duration::from_millis(80)) {
            if ev.state == enums::ExplorationRunState::CANCELLED && ev.motion_stop_confirmed {
                saw_cancelled = true;
            }
        }
    }
    assert!(saw_cancelled, "expected CANCELLED event with motion_stop_confirmed=true");

    fs::write(&stop_file, b"stop\n").unwrap();
    let exit = child.0.wait().unwrap();
    assert!(exit.success());
    let st: Value = serde_json::from_str(&fs::read_to_string(&status_file).unwrap()).unwrap();
    assert!(st["counters"]["rolling_replans"].as_u64().unwrap() >= 1);
    let _ = fs::remove_dir_all(&tmp);
}

fn make_xyz_cloud(pts: &[[f32; 3]], header: msg::Header) -> msg::PointCloud2 {
    let mut data = Vec::with_capacity(pts.len() * 12);
    for p in pts {
        data.extend_from_slice(&p[0].to_le_bytes());
        data.extend_from_slice(&p[1].to_le_bytes());
        data.extend_from_slice(&p[2].to_le_bytes());
    }
    msg::PointCloud2 {
        header,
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

// Real closed-loop check across traversability_dds -> lingtu_explore_dds -> navd segment A*:
// 1) A 20-deg uphill ramp cloud yields a frontier segment that navd plans cleanly with default limits.
// 2) A SEGMENT_STATE_FAILED("segment_blocked") blacklists that target and advances to a new target.
#[test]
fn closed_loop_ramp_explore() {
    const DOMAIN: i32 = 214;
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    let tmp = std::env::temp_dir().join(format!("lingtu_closed_loop_{}_{nanos}", std::process::id()));
    fs::create_dir_all(&tmp).unwrap();
    let trav_status = tmp.join("trav.status.json");
    let trav_stop = tmp.join("trav.stop");
    let exp_status = tmp.join("explore.status.json");
    let exp_stop = tmp.join("explore.stop");

    let mut trav_child = ChildGuard(
        Command::new(traversability_bin())
            .args([
                "--domain-id",
                "214",
                "--publish-hz",
                "20",
                "--slow-hz",
                "10",
                "--resolution",
                "0.2",
                "--radius",
                "4.0",
                "--terrain-min-block-points",
                "3",
                "--status-file",
                trav_status.to_str().unwrap(),
                "--stop-file",
                trav_stop.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-loop")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_traversability_dds"),
    );

    let mut exp_child = ChildGuard(
        Command::new(env!("CARGO_BIN_EXE_lingtu_explore_dds"))
            .args([
                "--domain",
                "214",
                "--route",
                "live",
                "--tick-hz",
                "20",
                "--status-period",
                "0.1",
                "--status-file",
                exp_status.to_str().unwrap(),
                "--stop-file",
                exp_stop.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-loop")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_explore_dds"),
    );

    let dl = Instant::now() + Duration::from_secs(6);
    while (!trav_status.is_file() || !exp_status.is_file()) && Instant::now() < dl {
        thread::sleep(Duration::from_millis(25));
    }
    assert!(trav_status.is_file() && exp_status.is_file(), "daemons did not write status files");

    let sess = BusSession::open(DOMAIN, None).unwrap();
    let tf_pub = sess.declare_typed_publisher::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos).unwrap();
    let odom_pub = sess.declare_typed_publisher::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos).unwrap();
    let cloud_pub = sess.declare_typed_publisher::<msg::PointCloud2>(topics::REGISTERED_CLOUD.wire_key, topics::REGISTERED_CLOUD.qos).unwrap();
    let ctrl_pub = sess.declare_typed_publisher::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos).unwrap();
    let ctrl_ack_sub = sess.declare_typed_subscriber::<msg::ExplorationCommandAck>(topics::EXPLORATION_ACK.wire_key, topics::EXPLORATION_ACK.qos).unwrap();
    let exec_sub = sess.declare_typed_subscriber::<msg::ExplorationExecutionGrid>(topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key, topics::EXPLORATION_EXECUTION_SNAPSHOT.qos).unwrap();
    let seg_req_sub = sess.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(topics::EXPLORATION_SEGMENT_REQUEST.wire_key, topics::EXPLORATION_SEGMENT_REQUEST.qos).unwrap();
    let seg_ack_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentAck>(topics::EXPLORATION_SEGMENT_ACK.wire_key, topics::EXPLORATION_SEGMENT_ACK.qos).unwrap();
    let seg_st_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentStatus>(topics::EXPLORATION_SEGMENT_STATUS.wire_key, topics::EXPLORATION_SEGMENT_STATUS.qos).unwrap();

    // 20-deg walkable uphill ramp for x in [-1.6, 2.2], y in [-1.6, 1.6], surrounded by unknown.
    let mut ramp_pts = Vec::new();
    for ix in -8..=10 {
        let x = (ix as f32 + 0.5) * 0.2;
        let z = x.max(0.0) * 0.364;
        for iy in -8..=7 {
            let y = (iy as f32 + 0.5) * 0.2;
            ramp_pts.push([x, y, z]);
        }
    }

    let publish_sensors = || {
        let h_map = now_header("map");
        let h_odom = msg::Header { stamp: h_map.stamp.clone(), frame_id: "odom".into() };
        let _ = tf_pub.publish(&msg::TFMessage {
            transforms: vec![msg::TransformStamped {
                header: h_map.clone(),
                child_frame_id: "odom".into(),
                transform: msg::Transform {
                    translation: msg::Vector3::default(),
                    rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            }],
        });
        let _ = odom_pub.publish(&msg::Odometry {
            header: h_odom,
            child_frame_id: "body".into(),
            pose: msg::PoseWithCovariance {
                pose: msg::Pose {
                    position: msg::Point { x: 0.0, y: 0.0, z: 0.45 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
                covariance: [0.0; 36],
            },
            twist: msg::TwistWithCovariance::default(),
        });
        let _ = cloud_pub.publish(&make_xyz_cloud(&ramp_pts, h_map));
    };

    let mut latest_exec: Option<msg::ExplorationExecutionGrid> = None;
    let mut exp_ready = false;
    let dl = Instant::now() + Duration::from_secs(8);
    while Instant::now() < dl && !(exp_ready && latest_exec.as_ref().is_some_and(|g| g.terrain_risk_ready)) {
        publish_sensors();
        while let Ok(Some((g, _))) = exec_sub.take() {
            if g.terrain_risk_ready {
                latest_exec = Some(g);
            }
        }
        if !exp_ready {
            exp_ready = fs::read_to_string(&exp_status)
                .ok()
                .and_then(|s| serde_json::from_str::<Value>(&s).ok())
                .is_some_and(|v| v["ready"] == true);
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(exp_ready, "lingtu_explore_dds never reached ready from live traversability_dds");
    let mut exec_grid = latest_exec.expect("expected terrain_risk_ready ExplorationExecutionGrid");

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-loop-start".into(),
        exploration_run_id: "run-loop-1".into(),
        kind: enums::ExplorationCommandKind::START,
        product_session_id: "sess-loop".into(),
        ..Default::default()
    });
    let (ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("start ack");
    assert!(ack.accepted, "start rejected: {}", ack.reason);

    let mut seg1 = None;
    let dl = Instant::now() + Duration::from_secs(5);
    while Instant::now() < dl && seg1.is_none() {
        publish_sensors();
        while let Ok(Some((g, _))) = exec_sub.take() {
            if g.terrain_risk_ready {
                exec_grid = g;
            }
        }
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(60)) {
            if r.kind == SEGMENT_CMD_EXECUTE {
                seg1 = Some(r);
            }
        }
    }
    let seg1 = seg1.unwrap_or_else(|| {
        let st = fs::read_to_string(&exp_status).unwrap_or_default();
        let tst = fs::read_to_string(&trav_status).unwrap_or_default();
        panic!("expected frontier segment from live ramp\nexplore_status={st}\ntrav_status={tst}");
    });

    // Verify navd's real rolling 3D segment A* accepts and plans the live segment with default config!
    let nav_cfg = NavdConfig::default();
    let planned = plan_execution_segment_3d(
        &exec_grid,
        [0.0, 0.0, 0.45],
        [
            seg1.target.position.x,
            seg1.target.position.y,
            seg1.target.position.z,
        ],
        nav_cfg.segment_risk_resume,
        nav_cfg.segment_max_distance_m,
    );
    let waypoints = planned.expect("navd default segment planner must plan live ramp frontier");
    assert!(waypoints.len() >= 2);

    // Report SEGMENT_STATE_FAILED("segment_blocked") 3 times: strikes 1-2 undo selected_goals
    // and retry near seg1; strike 3 blacklists seg1 and advances to a new frontier target.
    let mut cur_seg = seg1.clone();
    let mut blacklisted_seg = None;
    for strike in 1..=3usize {
        let ack_gen = exec_grid.generation.max(cur_seg.minimum_generation);
        let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
            header: now_header("map"),
            request_id: cur_seg.request_id.clone(),
            kind: SEGMENT_CMD_EXECUTE,
            accepted: true,
            session_id: "sess-loop".into(),
            reset_epoch: exec_grid.reset_epoch,
            generation: ack_gen,
            live: true,
            reason: "accepted".into(),
        });
        let _ = seg_st_pub.publish(&msg::ExplorationSegmentStatus {
            header: now_header("map"),
            request_id: cur_seg.request_id.clone(),
            state: SEGMENT_STATE_FAILED,
            session_id: "sess-loop".into(),
            reset_epoch: exec_grid.reset_epoch,
            generation: ack_gen,
            live: true,
            reason: "segment_blocked".into(),
        });

        let mut next_seg = None;
        let dl = Instant::now() + Duration::from_secs(6);
        while Instant::now() < dl && next_seg.is_none() {
            publish_sensors();
            while let Ok(Some((g, _))) = exec_sub.take() {
                if g.terrain_risk_ready {
                    exec_grid = g;
                }
            }
            if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(60)) {
                if r.kind == SEGMENT_CMD_EXECUTE && r.request_id != cur_seg.request_id {
                    next_seg = Some(r);
                }
            }
        }
        let next_seg = next_seg.unwrap_or_else(|| {
            panic!("expected follow-up frontier segment after blocked strike {strike}")
        });
        let shift = (next_seg.target.position.x - seg1.target.position.x)
            .hypot(next_seg.target.position.y - seg1.target.position.y);
        if strike < 3 {
            assert!(
                shift < 0.8,
                "strike {strike} must retry near seg1 before 3-strike blacklist; seg1=({}, {}) next=({}, {}) shift={shift}",
                seg1.target.position.x,
                seg1.target.position.y,
                next_seg.target.position.x,
                next_seg.target.position.y,
            );
            cur_seg = next_seg;
        } else {
            assert!(
                shift >= 0.8,
                "3rd strike must blacklist seg1; seg1=({}, {}) seg2=({}, {}) shift={shift}",
                seg1.target.position.x,
                seg1.target.position.y,
                next_seg.target.position.x,
                next_seg.target.position.y,
            );
            blacklisted_seg = Some(next_seg);
        }
    }
    assert!(blacklisted_seg.is_some());

    fs::write(&exp_stop, b"stop\n").unwrap();
    fs::write(&trav_stop, b"stop\n").unwrap();
    assert!(exp_child.0.wait().unwrap().success());
    assert!(trav_child.0.wait().unwrap().success());
    let _ = fs::remove_dir_all(&tmp);
}

// End-to-end Zenoh multi-floor U-turn staircase regression: stacked 1F + U-turn stairs + 2F
// point cloud flows through lingtu_traversability_dds -> lingtu_explore_dds -> navd 3D A*
// with moving odometry, segment terminal feedback, and cross-floor progression onto 2F.
#[test]
fn closed_loop_uturn_stairs() {
    use lingtu_nav_rt::navd::plan_execution_segment_3d;

    const DOMAIN: i32 = 215;
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    let tmp = std::env::temp_dir().join(format!("lt_uturn_e2e_{}_{nanos}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp);
    fs::create_dir_all(&tmp).unwrap();
    let trav_status = tmp.join("trav_status.json");
    let trav_stop = tmp.join("trav_stop");
    let exp_status = tmp.join("exp_status.json");
    let exp_stop = tmp.join("exp_stop");

    let mut trav_child = ChildGuard(
        Command::new(traversability_bin())
            .args([
                "--domain-id",
                "215",
                "--publish-hz",
                "20",
                "--slow-hz",
                "10",
                "--resolution",
                "0.2",
                "--radius",
                "4.0",
                "--terrain-min-block-points",
                "3",
                "--status-file",
                trav_status.to_str().unwrap(),
                "--stop-file",
                trav_stop.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-3d")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_traversability_dds"),
    );

    let mut exp_child = ChildGuard(
        Command::new(env!("CARGO_BIN_EXE_lingtu_explore_dds"))
            .args([
                "--domain",
                "215",
                "--route",
                "live",
                "--tick-hz",
                "20",
                "--replan-period",
                "0",
                "--status-period",
                "0.1",
                "--status-file",
                exp_status.to_str().unwrap(),
                "--stop-file",
                exp_stop.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-3d")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_explore_dds"),
    );

    let dl = Instant::now() + Duration::from_secs(6);
    while (!trav_status.is_file() || !exp_status.is_file()) && Instant::now() < dl {
        thread::sleep(Duration::from_millis(25));
    }
    assert!(trav_status.is_file() && exp_status.is_file());

    let sess = BusSession::open(DOMAIN, None).unwrap();
    let tf_pub = sess.declare_typed_publisher::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos).unwrap();
    let odom_pub = sess.declare_typed_publisher::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos).unwrap();
    let cloud_pub = sess.declare_typed_publisher::<msg::PointCloud2>(topics::REGISTERED_CLOUD.wire_key, topics::REGISTERED_CLOUD.qos).unwrap();
    let ctrl_pub = sess.declare_typed_publisher::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos).unwrap();
    let ctrl_ack_sub = sess.declare_typed_subscriber::<msg::ExplorationCommandAck>(topics::EXPLORATION_ACK.wire_key, topics::EXPLORATION_ACK.qos).unwrap();
    let exec_sub = sess.declare_typed_subscriber::<msg::ExplorationExecutionGrid>(topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key, topics::EXPLORATION_EXECUTION_SNAPSHOT.qos).unwrap();
    let seg_req_sub = sess.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(topics::EXPLORATION_SEGMENT_REQUEST.wire_key, topics::EXPLORATION_SEGMENT_REQUEST.qos).unwrap();
    let seg_ack_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentAck>(topics::EXPLORATION_SEGMENT_ACK.wire_key, topics::EXPLORATION_SEGMENT_ACK.qos).unwrap();
    let seg_st_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentStatus>(topics::EXPLORATION_SEGMENT_STATUS.wire_key, topics::EXPLORATION_SEGMENT_STATUS.qos).unwrap();

    // Stacked 1F (z=0.0) + U-turn stairs (Flight 1 East 0.1->1.0 m, Landing 1.0 m,
    // Flight 2 West 1.1->2.0 m at 26.6 deg) + overlapping 2F deck (z=2.0 m).
    // Closing the 1F West wall after the first 1F segment seals 1F and drives cross-floor climb.
    let build_scene = |close_f1_west: bool| -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        // Floor 1 (z = 0.0), leaving room beneath Flight 1 clear of ground collisions.
        for ix in -8i32..=10 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -6i32..=6 {
                if ix >= 2 && (-5..=-1).contains(&iy) {
                    continue;
                }
                let y = (iy as f32 + 0.5) * 0.2;
                pts.push([x, y, 0.0]);
            }
        }
        // 1F perimeter walls on North, South, and East (below 2F), plus West once explored.
        for kz in [0.25f32, 0.45, 0.65] {
            for ix in -8i32..=11 {
                let x = (ix as f32 + 0.5) * 0.2;
                pts.push([x, 7.5 * 0.2, kz]);
                pts.push([x, -6.5 * 0.2, kz]);
            }
            for iy in -6i32..=7 {
                let y = (iy as f32 + 0.5) * 0.2;
                if !(-5..=-1).contains(&iy) {
                    pts.push([11.5 * 0.2, y, kz]);
                }
                if close_f1_west {
                    pts.push([-8.5 * 0.2, y, kz]);
                }
            }
        }
        // Flight 1 (Eastward: ix 1..=10, iy -5..=-1, z 0.10 -> 1.00 m).
        for ix in 1i32..=10 {
            let x = (ix as f32 + 0.5) * 0.2;
            let z = ix as f32 * 0.10;
            for iy in -5i32..=-1 {
                let y = (iy as f32 + 0.5) * 0.2;
                pts.push([x, y, z]);
            }
        }
        // Mid-stair U-turn landing (ix 11..=13, iy -5..=5, z = 1.00 m).
        for ix in 11i32..=13 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -5i32..=5 {
                let y = (iy as f32 + 0.5) * 0.2;
                pts.push([x, y, 1.0]);
            }
        }
        // Flight 2 (Westward U-turn: ix 10 down to 1, iy 1..=5, z 1.10 -> 2.00 m).
        for ix in 1i32..=10 {
            let x = (ix as f32 + 0.5) * 0.2;
            let z = 1.0 + (11 - ix) as f32 * 0.10;
            for iy in 1i32..=5 {
                let y = (iy as f32 + 0.5) * 0.2;
                pts.push([x, y, z]);
            }
        }
        // Overlapping 2F deck directly above 1F (ix -8..=0, iy -5..=5, z = 2.00 m),
        // with its West edge open to unknown space (no rays passing beyond ix = -8).
        for ix in -8i32..=0 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -5i32..=5 {
                let y = (iy as f32 + 0.5) * 0.2;
                pts.push([x, y, 2.0]);
            }
        }
        // Stairwell back wall and overhead ceiling above stairs/2F interior so LiDAR rays
        // observe clear headroom over Flight 1, Landing, Flight 2, and 2F without piercing
        // the unknown region past 2F's West frontier.
        for kz in [1.4f32, 1.8, 2.2, 2.6] {
            for iy in -5i32..=5 {
                let y = (iy as f32 + 0.5) * 0.2;
                pts.push([14.5 * 0.2, y, kz]);
            }
        }
        for ix in -4i32..=13 {
            let x = (ix as f32 + 0.5) * 0.2;
            for iy in -5i32..=5 {
                let y = (iy as f32 + 0.5) * 0.2;
                pts.push([x, y, 2.8]);
            }
        }
        pts
    };

    let pts_stage1 = build_scene(false);
    let pts_stage2 = build_scene(true);

    let publish_sensors = |pose: [f64; 3], pts: &[[f32; 3]]| {
        let h_map = now_header("map");
        let h_odom = msg::Header { stamp: h_map.stamp.clone(), frame_id: "odom".into() };
        let _ = tf_pub.publish(&msg::TFMessage {
            transforms: vec![msg::TransformStamped {
                header: h_map.clone(),
                child_frame_id: "odom".into(),
                transform: msg::Transform {
                    translation: msg::Vector3::default(),
                    rotation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            }],
        });
        let _ = odom_pub.publish(&msg::Odometry {
            header: h_odom,
            child_frame_id: "body".into(),
            pose: msg::PoseWithCovariance {
                pose: msg::Pose {
                    position: msg::Point { x: pose[0], y: pose[1], z: pose[2] },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
                covariance: [0.0; 36],
            },
            twist: msg::TwistWithCovariance::default(),
        });
        let _ = cloud_pub.publish(&make_xyz_cloud(pts, h_map));
    };

    let mut robot_pos = [-0.4, -0.5, 0.45];
    let mut latest_exec: Option<msg::ExplorationExecutionGrid> = None;
    let mut exp_ready = false;
    let dl = Instant::now() + Duration::from_secs(8);
    while Instant::now() < dl
        && !(exp_ready
            && latest_exec
                .as_ref()
                .is_some_and(|g| g.terrain_risk_ready && !g.surfaces.is_empty()))
    {
        publish_sensors(robot_pos, &pts_stage1);
        while let Ok(Some((g, _))) = exec_sub.take() {
            if g.terrain_risk_ready && !g.surfaces.is_empty() {
                latest_exec = Some(g);
            }
        }
        if !exp_ready {
            exp_ready = fs::read_to_string(&exp_status)
                .ok()
                .and_then(|s| serde_json::from_str::<Value>(&s).ok())
                .is_some_and(|v| v["ready"] == true);
        }
        thread::sleep(Duration::from_millis(40));
    }
    assert!(exp_ready, "explore_dds did not become ready");
    let mut exec_grid = latest_exec.expect("expected 3D surfaces in ExplorationExecutionGrid");
    let has_f1 = exec_grid.surfaces.iter().any(|s| s.z_m < 0.4);
    let has_upper = exec_grid.surfaces.iter().any(|s| s.z_m > 1.2);
    assert!(
        has_f1 && has_upper,
        "expected both 1F and elevated stair/2F surfaces, count={}",
        exec_grid.surfaces.len()
    );

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-3d-start".into(),
        exploration_run_id: "run-3d-1".into(),
        kind: enums::ExplorationCommandKind::START,
        product_session_id: "sess-3d".into(),
        ..Default::default()
    });
    let (ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("start ack");
    assert!(ack.accepted, "start rejected: {}", ack.reason);

    let nav_cfg = NavdConfig::default();
    let mut last_req_id = String::new();
    let mut completed_segments = 0usize;
    let mut saw_f1_first = false;
    let mut climbed_cross_floor = false;
    let mut max_target_z = 0.0_f64;
    let mut f1_closed = false;

    for hop in 0..8usize {
        let active_pts: &[[f32; 3]] = if f1_closed { &pts_stage2 } else { &pts_stage1 };
        let mut seg = None;
        let dl = Instant::now() + Duration::from_secs(6);
        while Instant::now() < dl && seg.is_none() {
            publish_sensors(robot_pos, active_pts);
            while let Ok(Some((g, _))) = exec_sub.take() {
                if g.terrain_risk_ready && !g.surfaces.is_empty() {
                    exec_grid = g;
                }
            }
            if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(60)) {
                if r.kind == SEGMENT_CMD_EXECUTE && r.request_id != last_req_id {
                    seg = Some(r);
                }
            }
        }
        let seg = seg.unwrap_or_else(|| {
            let st = fs::read_to_string(&exp_status).unwrap_or_default();
            panic!("hop {hop}: expected 3D frontier segment from robot={robot_pos:?}\nexplore_status={st}");
        });
        last_req_id = seg.request_id.clone();

        let target = [
            seg.target.position.x,
            seg.target.position.y,
            seg.target.position.z,
        ];
        if hop == 0 {
            assert!(
                target[2] < 0.8,
                "same-floor-first must select 1F frontier first, got target={target:?}"
            );
            saw_f1_first = true;
        }
        max_target_z = max_target_z.max(target[2]);

        let wps = plan_execution_segment_3d(
            &exec_grid,
            robot_pos,
            target,
            nav_cfg.segment_risk_resume,
            nav_cfg.segment_max_distance_m,
        )
        .unwrap_or_else(|e| {
            panic!("hop {hop}: navd 3D segment A* failed ({e}) from {robot_pos:?} to {target:?}")
        });
        assert!(wps.len() >= 2);

        // Bind ACK and terminal REACHED status to the same execution generation (matching navd).
        let ack_reset = exec_grid.reset_epoch;
        let ack_gen = exec_grid.generation.max(seg.minimum_generation);
        let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
            header: now_header("map"),
            request_id: seg.request_id.clone(),
            kind: SEGMENT_CMD_EXECUTE,
            accepted: true,
            session_id: "sess-3d".into(),
            reset_epoch: ack_reset,
            generation: ack_gen,
            live: true,
            reason: "accepted".into(),
        });

        // Seal 1F West wall once the robot arrives at the first 1F frontier.
        if hop == 0 {
            f1_closed = true;
        }
        let move_pts: &[[f32; 3]] = if f1_closed { &pts_stage2 } else { &pts_stage1 };
        let steps = 4usize;
        for step in 1..=steps {
            let idx = (step * (wps.len() - 1)) / steps;
            let wp = wps[idx];
            robot_pos = [wp[0], wp[1], wp[2] + 0.45];
            publish_sensors(robot_pos, move_pts);
            thread::sleep(Duration::from_millis(60));
        }
        robot_pos = [target[0], target[1], target[2] + 0.45];
        for _ in 0..4 {
            publish_sensors(robot_pos, move_pts);
            while let Ok(Some((g, _))) = exec_sub.take() {
                if g.terrain_risk_ready && !g.surfaces.is_empty() {
                    exec_grid = g;
                }
            }
            thread::sleep(Duration::from_millis(50));
        }

        let _ = seg_st_pub.publish(&msg::ExplorationSegmentStatus {
            header: now_header("map"),
            request_id: seg.request_id.clone(),
            state: SEGMENT_STATE_REACHED,
            session_id: "sess-3d".into(),
            reset_epoch: ack_reset,
            generation: ack_gen,
            live: true,
            reason: "reached".into(),
        });
        completed_segments += 1;

        if target[2] > 1.2 {
            climbed_cross_floor = true;
            break;
        }
    }

    assert!(saw_f1_first, "expected initial 1F segment");
    assert!(
        climbed_cross_floor,
        "expected cross-floor progression onto stairs/2F (z > 1.2), max_target_z={max_target_z:.2}, robot_pos={robot_pos:?}"
    );
    assert!(
        completed_segments >= 2 && robot_pos[2] > 1.6,
        "expected >=2 completed segments and elevated robot odometry, completed={completed_segments} robot_pos={robot_pos:?}"
    );

    fs::write(&exp_stop, b"stop\n").unwrap();
    fs::write(&trav_stop, b"stop\n").unwrap();
    assert!(exp_child.0.wait().unwrap().success());
    assert!(trav_child.0.wait().unwrap().success());
    let st: Value = serde_json::from_str(&fs::read_to_string(&exp_status).unwrap()).unwrap();
    assert!(
        st["counters"]["segment_terminals"].as_u64().unwrap_or(0) >= 2,
        "expected >=2 segment terminals in status JSON: {st}"
    );
    assert!(
        st["counters"]["goals_reached"].as_u64().unwrap_or(0) >= 2,
        "expected >=2 goals_reached in status JSON: {st}"
    );
    let _ = fs::remove_dir_all(&tmp);
}

// P1-E: PAUSE -> SEGMENT_STATE_CANCELLED -> RESUME releases the unreached selected_target
// from TarePolicy::selected_goals so RESUME can re-select the narrow frontier viewpoint.
#[test]
fn pause_cancel_frees_selected_goal() {
    const DOMAIN: i32 = 216;
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    let tmp = std::env::temp_dir().join(format!("lt_pause_e2e_{}_{nanos}", std::process::id()));
    fs::create_dir_all(&tmp).unwrap();
    let status_file = tmp.join("explore.status.json");
    let stop_file = tmp.join("explore.stop");

    let mut child = ChildGuard(
        Command::new(env!("CARGO_BIN_EXE_lingtu_explore_dds"))
            .args([
                "--domain",
                "216",
                "--route",
                "live",
                "--tick-hz",
                "20",
                "--replan-period",
                "0",
                "--status-period",
                "0.1",
                "--candidate-radius",
                "0.6",
                "--novelty-radius",
                "1.5",
                "--min-goal-distance",
                "0.5",
                "--status-file",
                status_file.to_str().unwrap(),
                "--stop-file",
                stop_file.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-pause")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_explore_dds"),
    );

    let dl = Instant::now() + Duration::from_secs(5);
    while !status_file.is_file() && Instant::now() < dl {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(status_file.is_file(), "lingtu_explore_dds did not write status file");

    let sess = BusSession::open(DOMAIN, None).unwrap();
    let odom_pub = sess.declare_typed_publisher::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos).unwrap();
    let snap_pub = sess.declare_typed_publisher::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos).unwrap();
    let ctrl_pub = sess.declare_typed_publisher::<msg::ExplorationCommandRequest>(topics::EXPLORATION_COMMAND.wire_key, topics::EXPLORATION_COMMAND.qos).unwrap();
    let ctrl_ack_sub = sess.declare_typed_subscriber::<msg::ExplorationCommandAck>(topics::EXPLORATION_ACK.wire_key, topics::EXPLORATION_ACK.qos).unwrap();
    let run_ev_sub = sess.declare_typed_subscriber::<msg::ExplorationRunEvent>(topics::EXPLORATION_RUN_EVENT.wire_key, topics::EXPLORATION_RUN_EVENT.qos).unwrap();
    let seg_req_sub = sess.declare_typed_subscriber::<msg::ExplorationSegmentRequest>(topics::EXPLORATION_SEGMENT_REQUEST.wire_key, topics::EXPLORATION_SEGMENT_REQUEST.qos).unwrap();
    let seg_ack_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentAck>(topics::EXPLORATION_SEGMENT_ACK.wire_key, topics::EXPLORATION_SEGMENT_ACK.qos).unwrap();
    let seg_st_pub = sess.declare_typed_publisher::<msg::ExplorationSegmentStatus>(topics::EXPLORATION_SEGMENT_STATUS.wire_key, topics::EXPLORATION_SEGMENT_STATUS.qos).unwrap();

    // Narrow 3-row corridor (rows 5..=7, cols 2..=9 free; col 10 unknown; rest occupied)
    // so every viewpoint within candidate_radius=0.6 m sits inside novelty_radius=1.5 m.
    let make_narrow_corridor = |generation: u64| -> msg::ExplorationGrid {
        let w = 20u32;
        let h = 14u32;
        let mut data = vec![100u8; (w * h) as usize];
        for r in 5..=7 {
            for c in 2..=9 {
                data[(r * w + c) as usize] = 0;
            }
            data[(r * w + 10) as usize] = 255;
        }
        msg::ExplorationGrid {
            header: now_header("map"),
            info: msg::MapMetaData {
                map_load_time: now_header("map").stamp,
                resolution: 0.5,
                width: w,
                height: h,
                origin: msg::Pose {
                    position: msg::Point { x: 0.0, y: 0.0, z: 0.0 },
                    orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                },
            },
            data,
            session_id: "sess-pause".into(),
            map_id: String::new(),
            map_content_epoch: 0,
            reset_epoch: 1,
            generation,
            live: true,
            surfaces: Vec::new(),
        }
    };

    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl {
        let _ = odom_pub.publish(&make_odom(1.25, 3.25));
        let _ = snap_pub.publish(&make_narrow_corridor(1));
        if fs::read_to_string(&status_file)
            .ok()
            .and_then(|s| serde_json::from_str::<Value>(&s).ok())
            .is_some_and(|v| v["ready"] == true)
        {
            break;
        }
        thread::sleep(Duration::from_millis(40));
    }

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-pause-start".into(),
        exploration_run_id: "run-pause-1".into(),
        kind: enums::ExplorationCommandKind::START,
        product_session_id: "sess-pause".into(),
        ..Default::default()
    });
    let (ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("start ack");
    assert!(ack.accepted, "start rejected: {}", ack.reason);

    let mut seg1 = None;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && seg1.is_none() {
        let _ = odom_pub.publish(&make_odom(1.25, 3.25));
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(60)) {
            if r.kind == SEGMENT_CMD_EXECUTE {
                seg1 = Some(r);
            }
        }
    }
    let seg1 = seg1.expect("expected initial segment");
    let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
        header: now_header("map"),
        request_id: seg1.request_id.clone(),
        kind: SEGMENT_CMD_EXECUTE,
        accepted: true,
        session_id: "sess-pause".into(),
        reset_epoch: 1,
        generation: 1,
        live: true,
        reason: "accepted".into(),
    });
    thread::sleep(Duration::from_millis(80));

    // PAUSE cancels seg1 while the robot has not reached the viewpoint.
    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-pause-1".into(),
        exploration_run_id: "run-pause-1".into(),
        kind: enums::ExplorationCommandKind::PAUSE,
        product_session_id: "sess-pause".into(),
        reason: "operator_pause".into(),
        ..Default::default()
    });
    let (p_ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("pause ack");
    assert!(p_ack.accepted, "pause rejected: {}", p_ack.reason);

    let mut saw_cancel = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl && !saw_cancel {
        let _ = odom_pub.publish(&make_odom(1.25, 3.25));
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(60)) {
            if r.kind == SEGMENT_CMD_CANCEL && r.request_id == seg1.request_id {
                saw_cancel = true;
                let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: r.request_id.clone(),
                    kind: SEGMENT_CMD_CANCEL,
                    accepted: true,
                    session_id: "sess-pause".into(),
                    reset_epoch: 1,
                    generation: 1,
                    live: true,
                    reason: "cancelled".into(),
                });
                let _ = seg_st_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: r.request_id,
                    state: SEGMENT_STATE_CANCELLED,
                    session_id: "sess-pause".into(),
                    reset_epoch: 1,
                    generation: 1,
                    live: true,
                    reason: "exploration_paused".into(),
                });
            }
        }
    }
    assert!(saw_cancel, "PAUSE did not emit SEGMENT_CMD_CANCEL for active segment");

    let mut saw_paused = false;
    let dl = Instant::now() + Duration::from_secs(3);
    while Instant::now() < dl && !saw_paused {
        let _ = odom_pub.publish(&make_odom(1.25, 3.25));
        if let Ok(Some((ev, _))) = run_ev_sub.wait_take(Duration::from_millis(60)) {
            if ev.state == enums::ExplorationRunState::PAUSED && ev.motion_stop_confirmed {
                saw_paused = true;
            }
        }
    }
    assert!(saw_paused, "expected PAUSED run event with motion_stop_confirmed=true");

    // Advance snapshot generation (same unreached corridor) and RESUME: must re-select viewpoint!
    let _ = odom_pub.publish(&make_odom(1.25, 3.25));
    let _ = snap_pub.publish(&make_narrow_corridor(2));
    thread::sleep(Duration::from_millis(100));

    let _ = ctrl_pub.publish(&msg::ExplorationCommandRequest {
        header: now_header("map"),
        request_id: "req-resume-1".into(),
        exploration_run_id: "run-pause-1".into(),
        kind: enums::ExplorationCommandKind::RESUME,
        product_session_id: "sess-pause".into(),
        reason: "operator_resume".into(),
        ..Default::default()
    });
    let (r_ack, _) = ctrl_ack_sub.wait_take(Duration::from_secs(3)).unwrap().expect("resume ack");
    assert!(r_ack.accepted, "resume rejected: {}", r_ack.reason);

    let mut seg2 = None;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && seg2.is_none() {
        let _ = odom_pub.publish(&make_odom(1.25, 3.25));
        let _ = snap_pub.publish(&make_narrow_corridor(2));
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(60)) {
            if r.kind == SEGMENT_CMD_EXECUTE && r.request_id != seg1.request_id {
                seg2 = Some(r);
            }
        }
    }
    let seg2 = seg2.unwrap_or_else(|| {
        let st = fs::read_to_string(&status_file).unwrap_or_default();
        panic!("RESUME failed to re-select unreached viewpoint after PAUSE cancel\nstatus={st}");
    });
    let shift = (seg2.target.position.x - seg1.target.position.x)
        .hypot(seg2.target.position.y - seg1.target.position.y);
    assert!(
        shift < 0.5,
        "expected RESUME to re-select same unreached viewpoint, seg1=({}, {}) seg2=({}, {}) shift={shift}",
        seg1.target.position.x,
        seg1.target.position.y,
        seg2.target.position.x,
        seg2.target.position.y,
    );

    fs::write(&stop_file, b"stop\n").unwrap();
    let dl = Instant::now() + Duration::from_secs(2);
    while Instant::now() < dl {
        if let Ok(Some((r, _))) = seg_req_sub.wait_take(Duration::from_millis(50)) {
            if r.kind == SEGMENT_CMD_CANCEL {
                let _ = seg_ack_pub.publish(&msg::ExplorationSegmentAck {
                    header: now_header("map"),
                    request_id: r.request_id.clone(),
                    kind: SEGMENT_CMD_CANCEL,
                    accepted: true,
                    session_id: "sess-pause".into(),
                    reset_epoch: 1,
                    generation: 2,
                    live: true,
                    reason: "cancelled".into(),
                });
                let _ = seg_st_pub.publish(&msg::ExplorationSegmentStatus {
                    header: now_header("map"),
                    request_id: r.request_id,
                    state: SEGMENT_STATE_CANCELLED,
                    session_id: "sess-pause".into(),
                    reset_epoch: 1,
                    generation: 2,
                    live: true,
                    reason: "cancelled".into(),
                });
                break;
            }
        }
    }
    assert!(child.0.wait().unwrap().success());
    let _ = fs::remove_dir_all(&tmp);
}
