#![forbid(unsafe_code)]

//! Live Zenoh loopback integration tests proving the compiled `slamctl` binary
//! and `slamctl_cli` round-trip OMG XCDR1 `RelocalizationRequest`/`Response`
//! messages on `/slam/relocalization/{request,response}` with exact exit codes
//! and JSON output schema.

use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use lingtu_slam_rt::slamctl_cli::{
    parse_args, run_typed_relocalization_with_session, RunOutcome,
};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;
use serde_json::Value;

fn spawn_mock_slam_responder(
    domain_id: i32,
    send_decoy_first: bool,
    handler: impl Fn(&msg::RelocalizationRequest) -> msg::RelocalizationResponse + Send + Sync + 'static,
) -> (
    Arc<AtomicBool>,
    Arc<Mutex<Vec<msg::RelocalizationRequest>>>,
    thread::JoinHandle<()>,
) {
    let stop = Arc::new(AtomicBool::new(false));
    let ready = Arc::new(AtomicBool::new(false));
    let seen = Arc::new(Mutex::new(Vec::new()));

    let stop_bg = Arc::clone(&stop);
    let ready_bg = Arc::clone(&ready);
    let seen_bg = Arc::clone(&seen);

    let handle = thread::spawn(move || {
        let session = BusSession::open(domain_id, None).expect("open responder zenoh session");
        let sub = session
            .declare_typed_subscriber::<msg::RelocalizationRequest>(
                topics::SLAM_RELOCALIZATION_REQUEST.wire_key,
                topics::SLAM_RELOCALIZATION_REQUEST.qos,
            )
            .expect("declare reloc request sub");
        let pub_resp = session
            .declare_typed_publisher::<msg::RelocalizationResponse>(
                topics::SLAM_RELOCALIZATION_RESPONSE.wire_key,
                topics::SLAM_RELOCALIZATION_RESPONSE.qos,
            )
            .expect("declare reloc response pub");

        ready_bg.store(true, Ordering::Release);

        while !stop_bg.load(Ordering::Acquire) {
            match sub.wait_take(Duration::from_millis(25)) {
                Ok(Some((req, _))) => {
                    seen_bg.lock().unwrap().push(req.clone());
                    if send_decoy_first {
                        let decoy = msg::RelocalizationResponse {
                            request_id: "unrelated-other-client".to_owned(),
                            action: req.action.clone(),
                            engine: req.engine.clone(),
                            success: false,
                            message: "decoy_must_be_ignored".to_owned(),
                            ..msg::RelocalizationResponse::default()
                        };
                        let _ = pub_resp.publish(&decoy);
                    }
                    let resp = handler(&req);
                    pub_resp.publish(&resp).expect("publish mock reloc response");
                }
                Ok(None) => {}
                Err(err) => panic!("responder wait_take failed: {err}"),
            }
        }
    });

    while !ready.load(Ordering::Acquire) {
        thread::sleep(Duration::from_millis(5));
    }
    (stop, seen, handle)
}

fn test_domain(slot: i32) -> i32 {
    let base = 300 + (((std::process::id() as i32) * 7) % 160);
    base + slot
}

#[test]
fn slamctl_binary_round_trips_seeded_relocalize() {
    let domain_id = test_domain(1);
    let (stop, seen, handle) = spawn_mock_slam_responder(domain_id, true, |req| {
        msg::RelocalizationResponse {
            request_id: req.request_id.clone(),
            action: req.action.clone(),
            engine: req.engine.clone(),
            success: true,
            message: "relocalized".to_owned(),
            quality: 0.88,
            map_loaded: true,
            has_map_body: true,
            map_body: msg::Pose {
                position: msg::Point {
                    x: req.initial_pose.position.x + 0.02,
                    y: req.initial_pose.position.y - 0.01,
                    z: req.initial_pose.position.z,
                },
                orientation: req.initial_pose.orientation.clone(),
            },
            has_map_odom: true,
            map_odom: msg::Pose {
                position: msg::Point {
                    x: 0.1,
                    y: 0.2,
                    z: 0.0,
                },
                orientation: msg::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                    w: 1.0,
                },
            },
            state: "TRACKING".to_owned(),
            refine_backend: "small_gicp".to_owned(),
            refine_iterations: 6,
            refine_inliers: 120,
            refine_input_points: 250,
            refine_evaluated_points: 180,
            refine_support_ratio: 0.72,
            refine_overlap_inlier_ratio: 0.89,
            refine_converged: true,
            refine_pos_cov_trace: 0.03,
            track_against_map_supported: true,
            track_against_map_enabled: true,
            track_against_map_failures: 0,
        }
    });

    let output = Command::new(env!("CARGO_BIN_EXE_slamctl"))
        .args([
            "relocalize",
            "--x",
            "1.5",
            "--y",
            "-2.0",
            "--z",
            "0.3",
            "--yaw",
            "0.5",
            "--domain-id",
            &domain_id.to_string(),
            "--timeout-s",
            "5",
        ])
        .output()
        .expect("spawn slamctl");

    stop.store(true, Ordering::Release);
    handle.join().expect("join responder");

    assert_eq!(
        output.status.code(),
        Some(0),
        "stderr={}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).expect("utf8 stdout");
    let parsed: Value = serde_json::from_str(stdout.trim()).expect("valid json stdout");
    assert_eq!(
        parsed["schema_version"],
        "lingtu.slam.relocalization_response.v1"
    );
    assert_eq!(parsed["action"], "seeded_relocalize");
    assert_eq!(parsed["engine"], "seeded_gicp");
    assert_eq!(parsed["success"], true);
    assert_eq!(parsed["message"], "relocalized");
    assert_eq!(parsed["quality"], 0.88);
    assert_eq!(parsed["relocalization_quality"], 0.88);
    assert_eq!(parsed["relocalization_refine_inliers"], 120);
    assert_eq!(parsed["track_against_map_enabled"], true);
    assert_eq!(parsed["map_odom_tf"]["valid"], true);
    assert_eq!(parsed["source"], "cpp_typed_dds");

    let requests = seen.lock().unwrap();
    assert_eq!(requests.len(), 1);
    assert_eq!(requests[0].action, "seeded_relocalize");
    assert_eq!(requests[0].engine, "seeded_gicp");
    assert!(requests[0].has_initial_pose);
    assert!((requests[0].initial_pose.position.x - 1.5).abs() < 1e-12);
    assert!((requests[0].initial_pose.position.y + 2.0).abs() < 1e-12);
    assert!((requests[0].initial_pose.position.z - 0.3).abs() < 1e-12);
    assert!((requests[0].initial_pose.orientation.z - 0.25_f64.sin()).abs() < 1e-12);
    assert!((requests[0].initial_pose.orientation.w - 0.25_f64.cos()).abs() < 1e-12);
}

#[test]
fn slamctl_binary_returns_exit_3_on_rejection() {
    let domain_id = test_domain(2);
    let (stop, seen, handle) = spawn_mock_slam_responder(domain_id, false, |req| {
        msg::RelocalizationResponse {
            request_id: req.request_id.clone(),
            action: req.action.clone(),
            engine: req.engine.clone(),
            success: false,
            message: "relocalization_tilt_rejected".to_owned(),
            state: "DEGRADED".to_owned(),
            ..msg::RelocalizationResponse::default()
        }
    });

    let output = Command::new(env!("CARGO_BIN_EXE_slamctl"))
        .args([
            "start-localization",
            "/tmp/plant/map.pcd",
            "--domain-id",
            &domain_id.to_string(),
            "--timeout-s",
            "5",
        ])
        .output()
        .expect("spawn slamctl");

    stop.store(true, Ordering::Release);
    handle.join().expect("join responder");

    assert_eq!(output.status.code(), Some(3));
    let stdout = String::from_utf8(output.stdout).expect("utf8 stdout");
    let parsed: Value = serde_json::from_str(stdout.trim()).expect("valid json stdout");
    assert_eq!(parsed["success"], false);
    assert_eq!(parsed["message"], "relocalization_tilt_rejected");
    assert_eq!(parsed["path"], "/tmp/plant/map.pcd");
    assert!(parsed["relocalization_map_body"].is_null());
    assert!(parsed["map_odom_tf"].is_null());

    let requests = seen.lock().unwrap();
    assert_eq!(requests.len(), 1);
    assert_eq!(requests[0].action, "start_localization");
    assert_eq!(requests[0].engine, "auto");
    assert_eq!(requests[0].map_path, "/tmp/plant/map.pcd");
    assert!(!requests[0].has_initial_pose);
}

#[test]
fn slamctl_binary_returns_exit_4_on_timeout_and_exit_2_on_cli_errors() {
    let help = Command::new(env!("CARGO_BIN_EXE_slamctl"))
        .arg("--help")
        .output()
        .expect("spawn slamctl --help");
    assert_eq!(help.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&help.stderr).contains("usage: slamctl "));

    let missing_path = Command::new(env!("CARGO_BIN_EXE_slamctl"))
        .arg("load-map")
        .output()
        .expect("spawn slamctl load-map");
    assert_eq!(missing_path.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&missing_path.stderr).contains("missing map path"));

    let timeout_domain = test_domain(3).to_string();
    let timeout = Command::new(env!("CARGO_BIN_EXE_slamctl"))
        .args(["status", "--domain-id", &timeout_domain, "--timeout-s", "0.2"])
        .output()
        .expect("spawn slamctl timeout");
    assert_eq!(timeout.status.code(), Some(4));
    assert!(timeout.stdout.is_empty());
    assert!(
        String::from_utf8_lossy(&timeout.stderr)
            .contains("timeout waiting for SLAM relocalization response")
    );
}

#[test]
fn all_slamctl_subcommands_round_trip_over_zenoh() {
    let domain_id = test_domain(4);
    let (stop, seen, handle) = spawn_mock_slam_responder(domain_id, false, |req| {
        msg::RelocalizationResponse {
            request_id: req.request_id.clone(),
            action: req.action.clone(),
            engine: req.engine.clone(),
            success: true,
            message: format!("ok:{}", req.action),
            map_loaded: true,
            state: "TRACKING".to_owned(),
            ..msg::RelocalizationResponse::default()
        }
    });

    let client_session = BusSession::open(domain_id, None).expect("open client zenoh session");
    let commands: &[(&[&str], &str, &str)] = &[
        (&["load", "/maps/a/map.pcd"], "load_map", "auto"),
        (&["global-relocalize"], "global_relocalize", "bbs3d_gicp"),
        (&["status"], "query_status", "auto"),
        (&["track-against-map"], "track_against_map", "auto"),
        (&["pause-mapping"], "pause_mapping", "auto"),
        (&["resume-mapping"], "resume_mapping", "auto"),
        (&["restore-mapping", "/maps/a/map.pcd"], "restore_mapping", "auto"),
        (&["start-mapping"], "start_mapping", "auto"),
        (&["start-odometry"], "start_odometry", "auto"),
    ];

    for (idx, (argv, expected_action, expected_engine)) in commands.iter().enumerate() {
        let mut args: Vec<String> = argv.iter().map(|s| (*s).to_owned()).collect();
        args.push("--timeout-s".to_owned());
        args.push("5".to_owned());
        let cfg = parse_args(&args).expect("parse args");
        let req_id = format!("batch-{idx}");
        let outcome = run_typed_relocalization_with_session(&client_session, &cfg, &req_id)
            .expect("zenoh round-trip");
        let RunOutcome::Responded { json, success } = outcome else {
            panic!("timed out on {expected_action}");
        };
        assert!(success);
        let parsed: Value = serde_json::from_str(&json).expect("valid json");
        assert_eq!(parsed["action"], *expected_action);
        assert_eq!(parsed["engine"], *expected_engine);
        assert_eq!(parsed["message"], format!("ok:{expected_action}"));
    }

    stop.store(true, Ordering::Release);
    handle.join().expect("join responder");
    assert_eq!(seen.lock().unwrap().len(), commands.len());
}
