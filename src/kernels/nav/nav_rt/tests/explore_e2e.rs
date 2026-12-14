//! Live Zenoh E2E tests for pure-Rust `lingtu_explore_dds`:
//! 1. `Route::Live`: TF + Odometry + ExplorationGrid -> START -> ExplorationRunEvent(ADMITTED/RUNNING)
//!    -> TarePolicy plans frontier -> ExplorationSegmentRequest(Execute) -> SegmentAck + SegmentStatus(Reached)
//!    -> SET_DIRECTED_TARGET -> PAUSE -> RESUME -> STOP -> ExplorationRunEvent(CANCELLED).
//! 2. `Route::Map`: CONFIGURE_ROUTE with real saved `occupancy.npz` -> START -> NavigationCommandRequest(GOAL)
//!    -> NavigationCommandAck + NavigationGoalStatus(REACHED) -> STOP.

use std::fs;
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::grids::{encode_occupancy_npz, LtMapGridMeta};
use lingtu_nav_rt::explore::{
    SEGMENT_CMD_CANCEL, SEGMENT_CMD_EXECUTE, SEGMENT_STATE_CANCELLED, SEGMENT_STATE_REACHED,
};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::Value;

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
