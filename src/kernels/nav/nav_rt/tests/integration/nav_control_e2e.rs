//! Live Zenoh E2E tests for pure-Rust `lingtu_nav_rt` and `lingtu_nav_control`.

use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::Value;

fn run_navctl(args: &[&str]) -> (i32, Value, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_lingtu_nav_control"))
        .args(args)
        .output()
        .expect("spawn lingtu_nav_control");
    let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    let val: Value = serde_json::from_str(stdout.trim()).unwrap_or_else(|e| {
        panic!("invalid JSON from lingtu_nav_control ({e}): {stdout}\nstderr={stderr}")
    });
    (out.status.code().unwrap_or(-1), val, stderr)
}

#[test]
fn pure_rust_nav_control_goal_stop_explore_geofence_state_e2e() {
    const DOMAIN: i32 = 207;
    let stop_srv = Arc::new(AtomicBool::new(false));
    let stop_bg = Arc::clone(&stop_srv);

    let srv = thread::spawn(move || {
        let sess = BusSession::open(DOMAIN, None).expect("mock navd session");
        let nav_sub = sess
            .declare_typed_subscriber::<msg::NavigationCommandRequest>(
                topics::NAV_COMMAND_REQUEST.wire_key,
                topics::NAV_COMMAND_REQUEST.qos,
            )
            .unwrap();
        let nav_pub = sess
            .declare_typed_publisher::<msg::NavigationCommandAck>(
                topics::NAV_COMMAND_ACK.wire_key,
                topics::NAV_COMMAND_ACK.qos,
            )
            .unwrap();
        let exp_sub = sess
            .declare_typed_subscriber::<msg::ExplorationCommandRequest>(
                topics::EXPLORATION_COMMAND.wire_key,
                topics::EXPLORATION_COMMAND.qos,
            )
            .unwrap();
        let exp_pub = sess
            .declare_typed_publisher::<msg::ExplorationCommandAck>(
                topics::EXPLORATION_ACK.wire_key,
                topics::EXPLORATION_ACK.qos,
            )
            .unwrap();
        let geo_sub = sess
            .declare_typed_subscriber::<msg::GeofenceCommandRequest>(
                topics::GEOFENCE_COMMAND.wire_key,
                topics::GEOFENCE_COMMAND.qos,
            )
            .unwrap();
        let geo_pub = sess
            .declare_typed_publisher::<msg::GeofenceCommandAck>(
                topics::GEOFENCE_RESPONSE.wire_key,
                topics::GEOFENCE_RESPONSE.qos,
            )
            .unwrap();
        let state_pub = sess
            .declare_typed_publisher::<msg::NavigationState>(
                topics::NAV_STATE.wire_key,
                topics::NAV_STATE.qos,
            )
            .unwrap();

        let mut tick = 0u64;
        while !stop_bg.load(Ordering::Relaxed) {
            if let Ok(Some((req, _))) = nav_sub.take() {
                let _ = nav_pub.publish(&msg::NavigationCommandAck {
                    task_id: req.task_id,
                    request_id: req.request_id,
                    kind: req.kind,
                    accepted: true,
                    duplicate: false,
                    reason: "ok".into(),
                    ..Default::default()
                });
            }
            if let Ok(Some((req, _))) = exp_sub.take() {
                let _ = exp_pub.publish(&msg::ExplorationCommandAck {
                    request_id: req.request_id,
                    exploration_run_id: req.exploration_run_id,
                    kind: req.kind,
                    accepted: true,
                    reason: "ok".into(),
                    intent_revision: 1,
                    ..Default::default()
                });
            }
            if let Ok(Some((req, _))) = geo_sub.take() {
                let _ = geo_pub.publish(&msg::GeofenceCommandAck {
                    request_id: req.request_id,
                    action: req.action,
                    accepted: true,
                    reason: "ok".into(),
                    revision: 3,
                    ..Default::default()
                });
            }
            tick += 1;
            if tick % 5 == 0 {
                let _ = state_pub.publish(&msg::NavigationState {
                    boot_id: "mock-navd-rs".into(),
                    state_sequence: tick,
                    control_mode: enums::NavigationControlMode::AUTONOMY,
                    lifecycle_state: enums::NavigationLifecycle::IDLE,
                    map_id: "office_a".into(),
                    authority: "autonomy".into(),
                    ..Default::default()
                });
            }
            thread::sleep(Duration::from_millis(15));
        }
    });

    thread::sleep(Duration::from_millis(250));

    let (code, g, _) = run_navctl(&[
        "goal", "3.5", "-1.2", "0.0", "1.57",
        "--task-id", "t1", "--domain-id", "207", "--timeout-ms", "4000",
    ]);
    assert_eq!(code, 0, "goal={g}");
    assert_eq!(g["accepted"], true);
    assert_eq!(g["kind"], enums::NavigationCommandKind::GOAL);
    assert_eq!(g["task_id"], "t1");

    let (code, s, _) = run_navctl(&["stop", "user_stop", "--domain-id", "207"]);
    assert_eq!(code, 0, "stop={s}");
    assert_eq!(s["accepted"], true);
    assert_eq!(s["kind"], enums::NavigationCommandKind::STOP);

    let (code, e, _) = run_navctl(&["explore", "start", "run-1", "sess-1", "--domain-id", "207"]);
    assert_eq!(code, 0, "explore={e}");
    assert_eq!(e["accepted"], true);
    assert_eq!(e["exploration_run_id"], "run-1");

    let (code, gf, _) = run_navctl(&[
        "geofence", "add", "keepout1", "0", "0", "2", "0", "2", "2", "--domain-id", "207",
    ]);
    assert_eq!(code, 0, "geofence={gf}");
    assert_eq!(gf["accepted"], true);
    assert_eq!(gf["revision"], 3);

    let (code, st, _) = run_navctl(&["state", "--domain-id", "207", "--timeout-ms", "3000"]);
    assert_eq!(code, 0, "state={st}");
    assert_eq!(st["boot_id"], "mock-navd-rs");
    assert_eq!(st["map_id"], "office_a");

    stop_srv.store(true, Ordering::SeqCst);
    let _ = srv.join();
}

#[test]
fn pure_rust_motion_mock_dds_cmd_vel_to_odometry_e2e() {
    use std::fs;
    use std::process::Stdio;
    use std::time::{Instant, SystemTime, UNIX_EPOCH};

    const DOMAIN: i32 = 208;
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let tmp = std::env::temp_dir().join(format!(
        "lingtu_motion_mock_e2e_{}_{nanos}",
        std::process::id()
    ));
    fs::create_dir_all(&tmp).unwrap();
    let status_file = tmp.join("mock.status.json");
    let stop_file = tmp.join("mock.stop");

    let mut child = Command::new(env!("CARGO_BIN_EXE_lingtu_motion_mock_dds"))
        .args([
            "--domain-id",
            "208",
            "--publish-hz",
            "50",
            "--status-file",
            status_file.to_str().unwrap(),
            "--stop-file",
            stop_file.to_str().unwrap(),
        ])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn lingtu_motion_mock_dds");

    let wait_st = Instant::now() + Duration::from_secs(4);
    while !status_file.is_file() && Instant::now() < wait_st {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(status_file.is_file(), "motion mock did not write status file");

    let client = BusSession::open(DOMAIN, None).expect("client zenoh session");
    let cmd_pub = client
        .declare_typed_publisher::<msg::FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            topics::CMD_VEL.qos,
        )
        .unwrap();
    let odom_sub = client
        .declare_typed_subscriber::<msg::Odometry>(
            topics::ODOMETRY.wire_key,
            topics::ODOMETRY.qos,
        )
        .unwrap();
    let drv_sub = client
        .declare_typed_subscriber::<msg::DriverControlState>(
            topics::DRIVER_CONTROL_STATE.wire_key,
            topics::DRIVER_CONTROL_STATE.qos,
        )
        .unwrap();

    let mut moved_x = 0.0_f64;
    let mut got_driver = false;
    let dl = Instant::now() + Duration::from_secs(4);
    while Instant::now() < dl && !(moved_x > 0.05 && got_driver) {
        let _ = cmd_pub.publish(&msg::FinalVelocityCommand {
            twist: msg::Twist {
                linear: msg::Vector3 { x: 0.6, y: 0.0, z: 0.0 },
                angular: msg::Vector3::default(),
            },
            ..Default::default()
        });
        if let Ok(Some((odom, _))) = odom_sub.wait_take(Duration::from_millis(40)) {
            moved_x = moved_x.max(odom.pose.pose.position.x);
        }
        if !got_driver {
            if let Ok(Some((drv, _))) = drv_sub.take() {
                assert!(drv.ready && drv.connected && drv.motors_enabled);
                got_driver = true;
            }
        }
    }
    assert!(moved_x > 0.05, "expected robot x > 0.05m, got {moved_x}");
    assert!(got_driver, "expected DriverControlState sample");

    fs::write(&stop_file, b"stop\n").unwrap();
    let exit = child.wait().unwrap();
    assert!(exit.success(), "lingtu_motion_mock_dds exit={exit}");
    let st: Value = serde_json::from_str(&fs::read_to_string(&status_file).unwrap()).unwrap();
    assert_eq!(st["runtime"], "rust");
    assert!(st["counters"]["nonzero_commands"].as_u64().unwrap() > 0);
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn op_motion_ready_file_after_claim() {
    use std::fs;
    use std::process::Stdio;
    use std::time::{Instant, SystemTime, UNIX_EPOCH};

    const DOMAIN: i32 = 209;
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let tmp = std::env::temp_dir().join(format!(
        "lingtu_ready_file_e2e_{}_{nanos}",
        std::process::id()
    ));
    fs::create_dir_all(&tmp).unwrap();
    let ready_ok = tmp.join("ok.ready");
    let ready_rej = tmp.join("rej.ready");

    let stop_srv = Arc::new(AtomicBool::new(false));
    let allow_claim = Arc::new(AtomicBool::new(false));
    let reject_claim = Arc::new(AtomicBool::new(false));
    let claim_seen = Arc::new(AtomicBool::new(false));

    let stop_bg = Arc::clone(&stop_srv);
    let allow_bg = Arc::clone(&allow_claim);
    let reject_bg = Arc::clone(&reject_claim);
    let seen_bg = Arc::clone(&claim_seen);

    let srv = thread::spawn(move || {
        let sess = BusSession::open(DOMAIN, None).expect("mock op session");
        let ctrl_sub = sess
            .declare_typed_subscriber::<msg::OperatorMotionControl>(
                topics::OPERATOR_MOTION_CONTROL.wire_key,
                topics::OPERATOR_MOTION_CONTROL.qos,
            )
            .unwrap();
        let ack_pub = sess
            .declare_typed_publisher::<msg::OperatorMotionAck>(
                topics::OPERATOR_MOTION_ACK.wire_key,
                topics::OPERATOR_MOTION_ACK.qos,
            )
            .unwrap();
        while !stop_bg.load(Ordering::Relaxed) {
            if let Ok(Some((ctrl, _))) = ctrl_sub.take() {
                if ctrl.action == enums::OperatorMotionAction::CLAIM {
                    seen_bg.store(true, Ordering::SeqCst);
                    if reject_bg.load(Ordering::SeqCst) {
                        let _ = ack_pub.publish(&msg::OperatorMotionAck {
                            source_id: ctrl.source_id,
                            source_epoch: ctrl.source_epoch,
                            source_sequence: ctrl.source_sequence,
                            request_id: ctrl.request_id,
                            action: ctrl.action,
                            accepted: false,
                            reason: "estop_active".into(),
                            ..Default::default()
                        });
                    } else if allow_bg.load(Ordering::SeqCst) {
                        let _ = ack_pub.publish(&msg::OperatorMotionAck {
                            source_id: ctrl.source_id,
                            source_epoch: ctrl.source_epoch,
                            source_sequence: ctrl.source_sequence,
                            request_id: ctrl.request_id,
                            action: ctrl.action,
                            accepted: true,
                            reason: "claimed".into(),
                            ..Default::default()
                        });
                    }
                } else {
                    let _ = ack_pub.publish(&msg::OperatorMotionAck {
                        source_id: ctrl.source_id,
                        source_epoch: ctrl.source_epoch,
                        source_sequence: ctrl.source_sequence,
                        request_id: ctrl.request_id,
                        action: ctrl.action,
                        accepted: true,
                        reason: "released".into(),
                        ..Default::default()
                    });
                }
            }
            thread::sleep(Duration::from_millis(10));
        }
    });

    thread::sleep(Duration::from_millis(200));

    // 1. Spawn operator-motion with --ready-file; marker must appear only AFTER CLAIM ACK.
    let child = Command::new(env!("CARGO_BIN_EXE_lingtu_nav_control"))
        .args([
            "operator-motion",
            "0.2",
            "0",
            "0",
            "--duration-s",
            "0.35",
            "--rate-hz",
            "20",
            "--source-id",
            "lingtu-drive",
            "--domain-id",
            "209",
            "--timeout-ms",
            "4000",
            "--ready-file",
            ready_ok.to_str().unwrap(),
        ])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn lingtu_nav_control");

    let wait_claim = Instant::now() + Duration::from_secs(3);
    while !claim_seen.load(Ordering::SeqCst) && Instant::now() < wait_claim {
        thread::sleep(Duration::from_millis(10));
    }
    assert!(claim_seen.load(Ordering::SeqCst), "expected CLAIM request");
    assert!(
        !ready_ok.exists(),
        "ready-file must not exist before CLAIM ACK"
    );

    allow_claim.store(true, Ordering::SeqCst);
    let wait_ready = Instant::now() + Duration::from_secs(3);
    while !ready_ok.is_file() && Instant::now() < wait_ready {
        thread::sleep(Duration::from_millis(10));
    }
    assert!(ready_ok.is_file(), "ready-file must be written after CLAIM ACK");
    let out = child.wait_with_output().unwrap();
    assert!(
        out.status.success(),
        "operator-motion failed: stderr={}",
        String::from_utf8_lossy(&out.stderr)
    );

    // 2. Rejected CLAIM must exit non-zero and never write ready-file.
    reject_claim.store(true, Ordering::SeqCst);
    let out_rej = Command::new(env!("CARGO_BIN_EXE_lingtu_nav_control"))
        .args([
            "operator-motion",
            "0.2",
            "0",
            "0",
            "--duration-s",
            "0.2",
            "--domain-id",
            "209",
            "--timeout-ms",
            "3000",
            "--ready-file",
            ready_rej.to_str().unwrap(),
        ])
        .output()
        .expect("spawn rejected operator-motion");
    assert!(!out_rej.status.success());
    assert!(
        !ready_rej.exists(),
        "ready-file must not exist when CLAIM is rejected"
    );

    stop_srv.store(true, Ordering::SeqCst);
    let _ = srv.join();
    let _ = fs::remove_dir_all(&tmp);
}
