//! End-to-end tests for pure-Rust `lingtu_recorder` session supervisor.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use lingtu_recording_core_rs::mcap::read_mcap_file;
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::BusSession;

fn unique_tmp_dir(tag: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!(
        "lingtu_rec_sup_{tag}_{}_{nanos}",
        std::process::id()
    ));
    fs::create_dir_all(&dir).expect("create tmp dir");
    dir
}

fn bin_path(name: &str) -> PathBuf {
    let candidate = PathBuf::from(match name {
        "lingtu_recorder" => env!("CARGO_BIN_EXE_lingtu_recorder"),
        "lingtu_dds_recorder" => env!("CARGO_BIN_EXE_lingtu_dds_recorder"),
        other => panic!("unexpected binary name: {other}"),
    });
    assert!(
        candidate.is_file(),
        "expected compiled binary at {}",
        candidate.display()
    );
    candidate
}

fn run_recorder(args: &[&str]) -> (i32, String, String) {
    let out = Command::new(bin_path("lingtu_recorder"))
        .args(args)
        .output()
        .expect("spawn lingtu_recorder");
    (
        out.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

fn extract_json_str(json: &str, key: &str) -> Option<String> {
    let needle = format!("\"{key}\":\"");
    let start = json.find(&needle)? + needle.len();
    let end = json[start..].find('"')? + start;
    Some(json[start..end].to_owned())
}

#[test]
fn topics_and_dry_run_match_contract() {
    let (code, stdout, stderr) = run_recorder(&["topics", "--json"]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("\"control_version\":1"));
    assert!(stdout.contains("\"ok\":true"));
    assert!(stdout.contains("\"/imu/raw\""));
    assert!(stdout.contains("\"/nav/cmd_vel\""));
    assert!(stdout.contains("\"generic-sensors-v1\""));
    assert!(stdout.contains("\"inspection-evidence-v1\""));

    let tmp = unique_tmp_dir("dry");
    let out_dir = tmp.join("session_dry");
    let (code, stdout, stderr) = run_recorder(&[
        "record",
        "--output-dir",
        out_dir.to_str().unwrap(),
        "--dds",
        "on",
        "--camera",
        "off",
        "--dry-run",
    ]);
    assert_eq!(code, 0, "stderr={stderr}");
    assert!(stdout.contains("session_id=session_dry"));
    assert!(stdout.contains("child=dds "));
    assert!(stdout.contains("dds/sensors.mcap"));
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn live_start_record_status_stop_manifest_and_remove_e2e() {
    const DOMAIN: u32 = 205;
    let tmp = unique_tmp_dir("live");
    let root = tmp.join("recordings");
    let dds_rec = bin_path("lingtu_dds_recorder");

    // 1. Background Zenoh publisher emitting /imu/raw samples.
    let stop_pub = Arc::new(AtomicBool::new(false));
    let stop_pub_bg = Arc::clone(&stop_pub);
    let pub_thread = thread::spawn(move || {
        let session = BusSession::open(DOMAIN as i32, None).expect("pub session");
        let imu_pub = session
            .declare_typed_publisher::<msg::Imu>(topics::IMU.wire_key, topics::IMU.qos)
            .expect("imu pub");
        let mut seq = 0u32;
        while !stop_pub_bg.load(Ordering::Relaxed) {
            let mut imu = msg::Imu::default();
            imu.header.frame_id = "imu_link".into();
            imu.header.stamp.sec = 1_700_000_000;
            imu.header.stamp.nanosec = seq;
            imu.linear_acceleration.z = 9.81;
            let _ = imu_pub.publish(&imu);
            seq = seq.wrapping_add(1);
            thread::sleep(Duration::from_millis(25));
        }
    });

    // 2. Start detached recording session via lingtu_recorder start.
    let (code, stdout, stderr) = run_recorder(&[
        "start",
        "--root",
        root.to_str().unwrap(),
        "--prefix",
        "e2e",
        "--dds-domain",
        "205",
        "--dds-topic",
        "/imu/raw",
        "--dds-recorder",
        dds_rec.to_str().unwrap(),
        "--camera",
        "off",
        "--min-free-gib",
        "0",
    ]);
    assert_eq!(code, 0, "start failed: stdout={stdout} stderr={stderr}");
    assert!(stdout.contains("\"ok\":true"), "stdout={stdout}");
    assert!(stdout.contains("\"state\":\"recording\""), "stdout={stdout}");
    let session_id = extract_json_str(&stdout, "session_id").expect("session_id in start JSON");

    // Allow Zenoh discovery + sample capture.
    thread::sleep(Duration::from_millis(1200));

    // 3. Status while recording.
    let (code, stdout, stderr) = run_recorder(&["status", "--root", root.to_str().unwrap()]);
    assert_eq!(code, 0, "status failed: stdout={stdout} stderr={stderr}");
    assert!(stdout.contains("\"state\":\"recording\""), "stdout={stdout}");

    // 4. Graceful stop -> commits dds/sensors.mcap + session.json state=completed.
    let (code, stdout, stderr) = run_recorder(&[
        "stop",
        "--root",
        root.to_str().unwrap(),
        "--expected-session-id",
        &session_id,
        "--timeout-ms",
        "10000",
    ]);
    stop_pub.store(true, Ordering::SeqCst);
    let _ = pub_thread.join();

    assert_eq!(code, 0, "stop failed: stdout={stdout} stderr={stderr}");
    assert!(stdout.contains("\"state\":\"completed\""), "stdout={stdout}");

    // 5. Verify the committed MCAP file contains real recorded IMU messages!
    let mcap_path = root.join(&session_id).join("dds").join("sensors.mcap");
    assert!(
        mcap_path.is_file(),
        "expected committed MCAP at {}",
        mcap_path.display()
    );
    let parsed = read_mcap_file(&mcap_path).expect("parse recorded MCAP");
    assert!(
        !parsed.messages.is_empty(),
        "expected >0 recorded /imu/raw messages in MCAP"
    );

    // 6. List, manifest, and remove session.
    let (code, stdout, stderr) = run_recorder(&["list", "--root", root.to_str().unwrap()]);
    assert_eq!(code, 0, "list failed: stderr={stderr}");
    assert!(stdout.contains(&session_id), "list stdout={stdout}");

    let (code, stdout, stderr) = run_recorder(&[
        "manifest",
        "--root",
        root.to_str().unwrap(),
        "--session-id",
        &session_id,
    ]);
    assert_eq!(code, 0, "manifest failed: stderr={stderr}");
    assert!(stdout.contains("\"state\":\"completed\""), "manifest={stdout}");

    let (code, stdout, stderr) = run_recorder(&[
        "remove",
        "--root",
        root.to_str().unwrap(),
        "--session-id",
        &session_id,
    ]);
    assert_eq!(code, 0, "remove failed: stdout={stdout} stderr={stderr}");
    assert!(stdout.contains("\"ok\":true"));
    assert!(!Path::new(&root.join(&session_id)).exists());

    let _ = fs::remove_dir_all(&tmp);
}
