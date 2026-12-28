//! Always-on recorder: segment retention, event detection, and incident windows.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_recording_cli::events::RecordingEvent;
use lingtu_recording_cli::incident::{export_incident, IncidentWindow};
use lingtu_recording_cli::segments::{list_segments, SegmentWriter};
use lingtu_recording_cli::{find_topic_contract, inspect_mcap, record_session, RecordOptions};
use lingtu_recording_core_rs::mcap_session::ChannelDefinition;
use lingtu_recording_core_rs::recording_core::RecordedMessage;
use lingtu_recording_core_rs::recording_manager::RecordingContext;
use lingtu_zenoh_bus::generated::enums::NavigationGoalState;
use lingtu_zenoh_bus::generated::messages::{Imu, NavigationGoalStatus};
use lingtu_zenoh_bus::{BusPublisher, BusSession};
use lingtu_zenoh_bus::cdr::CdrEncode;

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("lt-blackbox-{name}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn idl() -> String {
    fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../message/idl/messages.idl")).unwrap()
}

fn publisher(session: &BusSession, topic: &str) -> BusPublisher {
    let c = find_topic_contract(topic).unwrap();
    session.declare_publisher(c.wire_key, c.qos).unwrap()
}

fn goal(task: &str, state: i32, reason: &str) -> Vec<u8> {
    NavigationGoalStatus { task_id: task.into(), state, reason: reason.into(), ..Default::default() }.encode_cdr()
}

#[test]
fn retention_keeps_newest_segments() {
    let dir = scratch("retain");
    let imu = find_topic_contract("/imu/raw").unwrap();
    let channel = ChannelDefinition {
        canonical_topic: imu.topic.into(),
        wire_topic: imu.wire_key.into(),
        idl_type: imu.idl_type.into(),
        qos_profile: "SensorStream".into(),
    };
    let payload = Imu::default().encode_cdr();
    let mut writer = SegmentWriter::new(dir.clone(), idl(), vec![channel], 1 << 20, 1.0, 0).unwrap();
    let base = 1_700_000_000_000_000_000u64;
    for i in 0..50u64 {
        let msg = RecordedMessage {
            wire_topic: imu.wire_key.into(),
            log_time_ns: base + i * 100_000_000,
            publish_time_ns: 0,
            sequence: i as u32,
            payload: payload.clone(),
        };
        writer.write(&msg).unwrap();
    }
    writer.rotate().unwrap();
    let all = list_segments(&dir);
    assert_eq!(all.len(), 5, "50 samples at 10 Hz in 1 s segments");
    assert_eq!(all[0].start_ns, base);

    // Over budget, older segments go first and the newest always survives.
    let mut writer = SegmentWriter::new(dir.clone(), idl(), vec![ChannelDefinition {
        canonical_topic: imu.topic.into(),
        wire_topic: imu.wire_key.into(),
        idl_type: imu.idl_type.into(),
        qos_profile: "SensorStream".into(),
    }], 1 << 20, 1.0, 1).unwrap();
    writer
        .write(&RecordedMessage {
            wire_topic: imu.wire_key.into(),
            log_time_ns: base + 6_000_000_000,
            publish_time_ns: 0,
            sequence: 99,
            payload,
        })
        .unwrap();
    writer.rotate().unwrap();
    let kept: Vec<u64> = list_segments(&dir).iter().map(|s| s.start_ns).collect();
    assert_eq!(kept, vec![base + 6_000_000_000]);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn goal_failure_becomes_incident_session() {
    let dir = scratch("export");
    let source = dir.join("blackbox_session");
    let segments = source.join("dds").join("segments");
    let events = source.join("events.jsonl");
    fs::create_dir_all(&source).unwrap();
    let domain = 196;
    let options = RecordOptions {
        output: segments.clone(),
        domain_id: domain,
        topics: vec!["/imu/raw".into(), "/nav/goal/status".into()],
        segment_seconds: 1.0,
        events_path: Some(events.clone()),
        ..RecordOptions::default()
    };
    let stop = Arc::new(AtomicBool::new(false));
    let stop_recorder = Arc::clone(&stop);
    let recorder = thread::spawn(move || record_session(&options, stop_recorder));

    let bus = BusSession::open(domain, None).unwrap();
    let imu = publisher(&bus, "/imu/raw");
    let status = publisher(&bus, "/nav/goal/status");
    let imu_payload = Imu::default().encode_cdr();
    // Phases advance on committed segments, so a slow subscriber start cannot
    // make the baseline or the failure miss the recording.
    let deadline = Instant::now() + Duration::from_secs(20);
    let mut failed_after = None;
    while Instant::now() < deadline {
        imu.publish_bytes_with_timestamp(&imu_payload, 0).unwrap();
        let committed = list_segments(&segments).len();
        match failed_after {
            None if committed >= 1 => {
                status.publish_bytes_with_timestamp(&goal("t1", NavigationGoalState::FAILED, "start_snap_exhausted"), 0).unwrap();
                failed_after = Some(committed);
            }
            None => status.publish_bytes_with_timestamp(&goal("t1", NavigationGoalState::PATH_ACTIVE, ""), 0).unwrap(),
            Some(at) if committed >= at + 2 => break,
            Some(_) => {}
        }
        thread::sleep(Duration::from_millis(20));
    }
    stop.store(true, std::sync::atomic::Ordering::SeqCst);
    let summary = recorder.join().unwrap().expect("segmented recording succeeds");
    assert_eq!(summary.output_path, segments);
    assert!(list_segments(&segments).len() >= 3, "rotation produced several segments");

    let text = fs::read_to_string(&events).unwrap();
    let detected: Vec<RecordingEvent> = text.lines().filter_map(RecordingEvent::parse_line).collect();
    assert_eq!(detected.len(), 1, "baseline status is not an event: {text}");
    let failure = &detected[0];
    assert_eq!((failure.kind.as_str(), failure.detail.as_str()), ("goal_failed", "start_snap_exhausted"));

    let root = dir.join("recordings");
    let window = IncidentWindow {
        source: &source,
        source_session_id: "blackbox_session",
        context: RecordingContext { product: "nav".into(), ..Default::default() },
        event: failure,
        from_ns: failure.t_ns - 700_000_000,
        to_ns: failure.t_ns + 400_000_000,
    };
    let saved = export_incident(&root, &window, 1 << 20).unwrap();
    assert!(saved.session_id.starts_with("incident_") && saved.session_id.ends_with("_goal_failed"));
    assert_eq!(saved.events, 1);

    let info = inspect_mcap(&saved.directory.join("dds").join("sensors.mcap")).unwrap();
    assert_eq!(info.message_count, saved.messages);
    assert!(info.start_time_ns >= window.from_ns && info.end_time_ns <= window.to_ns);
    let manifest = fs::read_to_string(saved.directory.join("session.json")).unwrap();
    assert!(manifest.contains("\"state\":\"completed\""));
    assert!(manifest.contains("\"incident\":{\"kind\":\"goal_failed\",\"detail\":\"start_snap_exhausted\""));
    assert!(manifest.contains("\"events.jsonl\""));
    let _ = fs::remove_dir_all(&dir);
}

fn recorder(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_lingtu_recorder")).args(args).output().unwrap()
}

/// Stops the foreground manager (and so its worker) even when an assert fails.
struct Manager {
    child: Option<std::process::Child>,
    session: PathBuf,
}

impl Drop for Manager {
    fn drop(&mut self) {
        if let Some(mut child) = self.child.take() {
            recorder(&["stop", self.session.to_str().unwrap(), "--timeout-ms", "10000"]);
            let _ = child.kill();
            let _ = child.wait();
        }
    }
}

fn wait_for(timeout_s: u64, mut ready: impl FnMut() -> bool) -> bool {
    let until = Instant::now() + Duration::from_secs(timeout_s);
    while Instant::now() < until {
        if ready() {
            return true;
        }
        thread::sleep(Duration::from_millis(200));
    }
    false
}

#[test]
fn blackbox_manager_saves_marked_window() {
    let dir = scratch("manager");
    let blackbox = dir.join("blackbox");
    let incidents = dir.join("recordings");
    let session = blackbox.join("bb_test");
    let domain = 197;
    let child = Command::new(env!("CARGO_BIN_EXE_lingtu_recorder"))
        .args(["record", "--output-dir"])
        .arg(&session)
        .args(["--dds-preset", "nav-debug-v1", "--dds-domain", &domain.to_string()])
        .args(["--dds-segment-seconds", "1", "--min-free-gib", "0"])
        .arg("--incident-root")
        .arg(&incidents)
        .args(["--incident-before", "2", "--incident-after", "1"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut manager = Manager { child: Some(child), session: session.clone() };

    let publishing = Arc::new(AtomicBool::new(true));
    let flag = Arc::clone(&publishing);
    let feeder = thread::spawn(move || {
        let bus = BusSession::open(domain, None).unwrap();
        let imu = publisher(&bus, "/imu/raw");
        let payload = Imu::default().encode_cdr();
        while flag.load(std::sync::atomic::Ordering::Relaxed) {
            imu.publish_bytes_with_timestamp(&payload, 0).unwrap();
            thread::sleep(Duration::from_millis(20));
        }
    });

    let status = || {
        String::from_utf8_lossy(&recorder(&["blackbox", "--root", blackbox.to_str().unwrap()]).stdout).into_owned()
    };
    let committed = wait_for(15, || {
        let s = status();
        s.contains("\"state\":\"recording\"") && !s.contains("\"segments\":0,")
    });
    let logs = fs::read_to_string(session.join("logs").join("dds.stderr.log")).unwrap_or_default();
    assert!(committed, "{}\n{logs}", status());

    let mark = recorder(&["mark", "--root", blackbox.to_str().unwrap(), "--kind", "manual", "--note", "operator"]);
    assert!(mark.status.success(), "{}", String::from_utf8_lossy(&mark.stdout));

    // The window closes 1 s after the mark; the manager then exports it.
    let saved = || -> Vec<PathBuf> {
        fs::read_dir(&incidents)
            .map(|it| it.filter_map(|e| e.ok()).map(|e| e.path()).filter(|p| p.join("session.json").is_file()).collect())
            .unwrap_or_default()
    };
    assert!(wait_for(15, || saved().len() == 1), "no incident saved");
    publishing.store(false, std::sync::atomic::Ordering::Relaxed);
    feeder.join().unwrap();
    let stop = recorder(&["stop", session.to_str().unwrap(), "--timeout-ms", "15000"]);
    assert!(stop.status.success(), "{}", String::from_utf8_lossy(&stop.stderr));
    manager.child.take().unwrap().wait().unwrap();

    let saved = saved();
    assert!(saved[0].file_name().unwrap().to_string_lossy().ends_with("_manual"));
    let manifest = fs::read_to_string(saved[0].join("session.json")).unwrap();
    assert!(manifest.contains("\"kind\":\"manual\",\"detail\":\"operator\""), "{manifest}");
    let info = inspect_mcap(&saved[0].join("dds").join("sensors.mcap")).unwrap();
    let worker_log = fs::read_to_string(session.join("logs").join("dds.stdout.log")).unwrap_or_default();
    let segment_counts: Vec<u64> = list_segments(&session.join("dds").join("segments"))
        .iter()
        .map(|s| inspect_mcap(&s.path).unwrap().message_count)
        .collect();
    assert!(
        info.message_count > 50,
        "about 3 s of IMU expected, got {}; segments {segment_counts:?}\n{worker_log}\n{manifest}",
        info.message_count
    );

    let listed = recorder(&["list", "--root", incidents.to_str().unwrap()]);
    assert!(String::from_utf8_lossy(&listed.stdout).contains("\"state\":\"completed\""));
    let blackbox_manifest = fs::read_to_string(session.join("session.json")).unwrap();
    assert!(blackbox_manifest.contains("\"state\":\"completed\""), "{blackbox_manifest}");
    assert!(blackbox_manifest.contains("dds/segments/"), "segments are declared at stop");
    let _ = fs::remove_dir_all(&dir);
}
