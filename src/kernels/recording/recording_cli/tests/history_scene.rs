//! Offline series/scene readers against small typed MCAP fixtures, ported from
//! the native `test_history_series.cpp` / `test_recorded_scene.cpp` checks.

use std::f64::consts::PI;
use std::path::{Path, PathBuf};
use std::process::Command;

use lingtu_recording_cli::find_topic_contract;
use lingtu_recording_cli::history::{read_history_series, SeriesQuery};
use lingtu_recording_cli::preview::json_number;
use lingtu_recording_cli::scene::{read_recorded_scene, SceneQuery};
use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter};
use lingtu_recording_core_rs::recording_core::RecordedMessage;
use lingtu_zenoh_bus::generated::messages as msg;
use lingtu_zenoh_bus::CdrEncode;

const SERIES_ORIGIN: u64 = 1_792_902_000_000_000_000;
const SCENE_ORIGIN: u64 = 1_700_000_000_000_000_000;

fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("lingtu-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("dds")).unwrap();
    dir
}

fn open(path: &Path, topics: &[&str]) -> McapSessionWriter {
    let channels = topics
        .iter()
        .map(|t| {
            let c = find_topic_contract(t).unwrap();
            ChannelDefinition {
                canonical_topic: c.topic.into(),
                wire_topic: c.wire_key.into(),
                idl_type: c.idl_type.into(),
                qos_profile: format!("{:?}", c.qos),
            }
        })
        .collect();
    McapSessionWriter::open(path.to_path_buf(), "module lingtu {};".into(), channels, 32768).unwrap()
}

fn write(writer: &mut McapSessionWriter, topic: &str, log_time: u64, sequence: u32, payload: Vec<u8>) {
    let wire_topic = find_topic_contract(topic).unwrap().wire_key.to_owned();
    writer
        .write(&RecordedMessage { wire_topic, log_time_ns: log_time, publish_time_ns: log_time, sequence, payload })
        .unwrap();
}

fn header(frame_id: &str, ns: u64) -> msg::Header {
    msg::Header {
        stamp: msg::Time { sec: (ns / 1_000_000_000) as i32, nanosec: (ns % 1_000_000_000) as u32 },
        frame_id: frame_id.into(),
    }
}

// 500 Hz for 12 s with a 1 s gap, two nonfinite runs in one coarse bucket,
// a one-sample spike and a duplicate-time joint message.
fn series_fixture(file: &Path) {
    let mut writer = open(file, &["/imu/raw", "/robot/joint_states", "/slam/localization_health"]);
    for index in 0..=6000u32 {
        let t = f64::from(index) / 500.0;
        if (5.0..6.0).contains(&t) {
            continue;
        }
        let mut value = (t * 2.0 * PI / 3.0).sin();
        if index == 4562 {
            value = 8.0;
        }
        if (700..705).contains(&index) || (720..725).contains(&index) {
            value = f64::NAN;
        }
        let log_time = SERIES_ORIGIN + u64::from(index) * 2_000_000;
        let mut imu = msg::Imu { header: header("synthetic/body", log_time), ..Default::default() };
        imu.orientation.w = 1.0;
        imu.angular_velocity.x = value;
        imu.linear_acceleration.z = 9.81;
        write(&mut writer, "/imu/raw", log_time, index, imu.encode_cdr());
        let joint = msg::JointState {
            header: header("synthetic/body", log_time),
            robot_model: "SYNTHETIC_TEST_ONLY".into(),
            names: vec!["joint_0".into(), "joint_1".into()],
            position: vec![value, 0.5 * value],
            velocity: vec![0.2, -0.2],
            effort: vec![1.0, 2.0],
        };
        write(&mut writer, "/robot/joint_states", log_time, index, joint.encode_cdr());
        if index == 250 {
            write(&mut writer, "/robot/joint_states", log_time, 7000, joint.encode_cdr());
        }
    }
    let health = msg::Text { data: "Synthetic fixture; not a robot recording".into() };
    write(&mut writer, "/slam/localization_health", SERIES_ORIGIN, 0, health.encode_cdr());
    writer.commit().unwrap();
}

fn scene_fixture(file: &Path, dense: bool) {
    let mut writer = open(file, &["/slam/registered_cloud", "/slam/odometry", "/nav/global_path"]);
    for i in 0..(if dense { 40u64 } else { 20 }) {
        if (3..13).contains(&i) {
            continue;
        }
        let source = SCENE_ORIGIN + i * 100_000_000;
        let (width, height) = if dense { (6000u32, 1u32) } else { (3, 2) };
        let mut cloud = msg::PointCloud2 {
            header: header("odom", source),
            width,
            height,
            point_step: 16,
            row_step: width * 16 + if dense { 0 } else { 16 },
            is_bigendian: i % 2 == 1,
            ..Default::default()
        };
        cloud.fields = ["x", "y", "z"]
            .iter()
            .enumerate()
            .map(|(k, name)| msg::PointField { name: (*name).into(), offset: k as u32 * 4, datatype: 7, count: 1 })
            .collect();
        cloud.data = vec![0; (cloud.row_step * height) as usize];
        for j in 0..(width * height) {
            for k in 0..3u32 {
                let number = (j + k * 10) as f32 + i as f32;
                let bytes = if cloud.is_bigendian { number.to_be_bytes() } else { number.to_le_bytes() };
                let at = ((j / width) * cloud.row_step + (j % width) * 16 + k * 4) as usize;
                cloud.data[at..at + 4].copy_from_slice(&bytes);
            }
        }
        write(&mut writer, "/slam/registered_cloud", source + 2_000_000, i as u32, cloud.encode_cdr());
        let mut pose = msg::Odometry { header: header("odom", source), child_frame_id: "body".into(), ..Default::default() };
        pose.pose.pose.position.x = i as f64;
        pose.pose.pose.orientation.w = 1.0;
        write(&mut writer, "/slam/odometry", source, i as u32, pose.encode_cdr());
    }
    let poses = (0..(if dense { 9000 } else { 3 }))
        .map(|i| {
            let mut pose = msg::PoseStamped { header: header("odom", SCENE_ORIGIN), ..Default::default() };
            pose.pose.position.x = f64::from(i * 3);
            pose.pose.orientation.w = 1.0;
            pose
        })
        .collect();
    let plan = msg::Path { header: header("odom", SCENE_ORIGIN), poses };
    write(&mut writer, "/nav/global_path", SCENE_ORIGIN, 0, plan.encode_cdr());
    writer.commit().unwrap();
}

#[test]
fn number_format() {
    let cases = [
        (12.0, "12"),
        (0.002, "0.002"),
        (9.81, "9.81"),
        (-0.5, "-0.5"),
        (1.0 / 3.0, "0.333333333333"),
        (123456789012.0, "123456789012"),
        (1234567890123.0, "1.23456789012e+12"),
        (1e20, "1e+20"),
        (1.5e-7, "1.5e-07"),
        (0.0001, "0.0001"),
        (f64::NAN, "null"),
    ];
    for (value, text) in cases {
        assert_eq!(json_number(value), text, "{value}");
    }
}

#[test]
fn series_contract() {
    let dir = scratch("series");
    let file = dir.join("dds/sensors.mcap");
    series_fixture(&file);
    let joints = SeriesQuery { topic: "/robot/joint_states".into(), ..Default::default() };

    let discovery = read_history_series(&file, &joints).unwrap();
    assert_eq!(discovery.field, "position_rad[0]");
    assert_eq!((discovery.start_time_ns, discovery.duration_s), (SERIES_ORIGIN, 12.0));
    assert_eq!(discovery.original_count, 5502);
    assert_eq!(discovery.frame_id, "synthetic/body");
    assert!(discovery.downsampled && discovery.samples.len() <= 2000);
    let json = discovery.json();
    assert!(json.starts_with(
        "{\"version\":1,\"ok\":true,\"mode\":\"series\",\"topic\":\"/robot/joint_states\",\
         \"field\":\"position_rad[0]\",\"fields\":[{\"path\":\"stamp_sec\",\"unit\":\"s\"},\
         {\"path\":\"stamp_nanosec\",\"unit\":\"ns\"},{\"path\":\"joint_count\",\"unit\":\"\"},\
         {\"path\":\"position_rad[0]\",\"unit\":\"rad\"}"
    ));
    assert!(json.contains(
        "\"start_time_ns\":\"1792902000000000000\",\"duration_s\":12,\"window\":{\"start_s\":0,\"end_s\":12},\
         \"frame_id\":\"synthetic/body\",\"original_count\":5502,\"read_count\":5502,\"numeric_count\":5492,"
    ));
    assert!(json.contains("\"gap_threshold_s\":0.01,\"downsampling\":{\"method\":\"minmax\",\"max_points\":2000}"));

    let reduced = read_history_series(&file, &SeriesQuery { max_points: 16, ..joints.clone() }).unwrap();
    assert!(reduced.downsampled && reduced.samples.len() <= 16);
    assert!(reduced.samples.iter().any(|p| p.value == Some(8.0)), "minmax lost the spike");
    assert!(reduced.samples.iter().any(|p| p.gap_before && p.t >= 6.0), "gap bridged");
    assert!(
        reduced.samples.iter().any(|p| p.gap_before && p.value.is_some() && p.t > 1.448 && p.t < 5.0),
        "second nonfinite run in one bucket became a connecting line"
    );

    let window = |start_s: f64, end_s: f64| SeriesQuery { start_s, end_s: Some(end_s), ..joints.clone() };
    let duplicates = read_history_series(&file, &window(0.498, 0.502)).unwrap();
    assert_eq!((duplicates.read_count, duplicates.samples.len()), (4, 4));
    assert_eq!(duplicates.samples[1].t, duplicates.samples[2].t);
    assert!(!duplicates.json().contains("minmax"));
    assert_eq!(read_history_series(&file, &window(5.1, 5.9)).unwrap().read_count, 0);
    let outside = read_history_series(&file, &window(99.0, 100.0)).unwrap();
    assert!(outside.samples.is_empty() && outside.duration_s == 12.0 && outside.original_count == 5502);
    assert!(outside.json().contains("\"field\":null,\"fields\":[]"));

    let text = SeriesQuery { topic: "/slam/localization_health".into(), ..Default::default() };
    let health = read_history_series(&file, &text).unwrap();
    assert!(health.fields.is_empty() && health.samples.is_empty());
    let error = read_history_series(&file, &SeriesQuery { field: "data".into(), ..text }).unwrap_err();
    assert_eq!(error.code, "recording_series_unsupported_field");

    let imu = SeriesQuery {
        topic: "/imu/raw".into(),
        field: "angular_velocity_rad_s.x".into(),
        start_s: 1.38,
        end_s: Some(1.46),
        ..Default::default()
    };
    let nonfinite = read_history_series(&file, &imu).unwrap();
    assert_eq!(nonfinite.samples.iter().filter(|p| p.value.is_none()).count(), 10);
    assert!(nonfinite.json().contains("\"value\":null"));

    let invalid = read_history_series(&file, &SeriesQuery { max_points: 8, ..joints.clone() }).unwrap_err();
    assert_eq!(invalid.code, "recording_series_invalid_query");
    let unknown = SeriesQuery { topic: "/not/a/topic".into(), ..Default::default() };
    assert_eq!(read_history_series(&file, &unknown).unwrap_err().code, "recording_series_unsupported_topic");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn scene_contract() {
    let dir = scratch("scene");
    let file = dir.join("dds/sensors.mcap");
    scene_fixture(&file, false);
    let query = SceneQuery { end_s: 2.0, max_frames: 32, max_points: 128, ..Default::default() };
    let result = read_recorded_scene(&file, &query).unwrap();
    let (cloud, trajectory) = (result.cloud.as_ref().unwrap(), result.trajectory.as_ref().unwrap());
    assert_eq!((result.start_time_ns, result.paths.len()), (SCENE_ORIGIN, 1));
    assert_eq!((cloud.frames.len(), trajectory.frames.len()), (10, 10));
    assert_eq!((cloud.frames[0].source_time_ns, cloud.frames[0].t), (SCENE_ORIGIN, 0.002));
    assert_eq!((cloud.frames[1].points[0], cloud.frames[1].points[12]), (1.0, 5.0), "endianness/row padding");
    assert!(cloud.frames[3].gap_before && trajectory.frames[3].gap_before, "timeline bridged missing frames");
    let plan = &result.paths[0].frames[0].points;
    assert_eq!((*plan.last().unwrap(), plan[6]), (0.0, 6.0));
    let json = result.json();
    assert!(json.starts_with(
        "{\"version\":1,\"ok\":true,\"mode\":\"scene\",\"start_time_ns\":\"1700000000000000000\",\
         \"duration_s\":1.902,\"window\":{\"start_s\":0,\"end_s\":1.902},\"topics\":["
    ));
    assert!(json.contains("{\"topic\":\"/slam/odometry\",\"type_name\":\"lingtu.dds.Odometry\",\"kind\":\"pose\",\"message_count\":10}"));
    assert!(json.contains("\"display_budget\":{\"max_vertices\":65536,\"cloud_points_per_frame\":128,\"path_points_per_frame\":512}"));
    assert!(json.contains(
        "\"trajectory\":{\"topic\":\"/slam/odometry\",\"original_count\":10,\"read_count\":10,\"returned_count\":10,\
         \"gap_threshold_s\":0.5,\"samples\":[{\"t\":0,\"source_time_ns\":\"1700000000000000000\",\"frame_id\":\"odom\",\
         \"position\":[0,0,0],\"orientation\":[0,0,0,1]}"
    ));
    assert!(json.contains("\"paths\":[{\"topic\":\"/nav/global_path\",\"original_count\":1,\"read_count\":1,\"returned_count\":1,\"gap_threshold_s\":0,\"frames\":[{\"t\":0,\"source_time_ns\":\"1700000000000000000\",\"frame_id\":\"odom\",\"original_poses\":3,\"points\":[0,0,0,3,0,0,6,0,0]}]}]}"));

    let bounded = SceneQuery { start_s: 1.3, end_s: 1.5, max_frames: 2, max_points: 2, max_poses: 2, ..Default::default() };
    let bounded = read_recorded_scene(&file, &bounded).unwrap();
    let cloud = bounded.cloud.as_ref().unwrap();
    assert!(cloud.frames.len() <= 2 && cloud.frames[0].points.len() <= 6);
    assert!(bounded.trajectory.as_ref().unwrap().frames.len() <= 2);
    let carried = &bounded.paths[0].frames;
    assert!(carried.len() == 1 && carried[0].t == 0.0 && carried[0].carried_forward, "plan predecessor lost");
    assert!(bounded.json().contains("\"carried_forward\":true"));

    let info = read_recorded_scene(&file, &SceneQuery { info: true, ..Default::default() }).unwrap();
    assert!(info.topics.len() == 3 && info.cloud.is_none());
    let info_json = info.json();
    assert!(info_json.contains("\"mode\":\"scene-info\""));
    assert!(info_json.ends_with(
        "\"display_budget\":{\"max_vertices\":65536,\"cloud_points_per_frame\":0,\"path_points_per_frame\":512},\
         \"cloud\":null,\"trajectory\":null,\"paths\":[]}"
    ));

    let late = read_recorded_scene(&file, &SceneQuery { start_s: 3.0, end_s: 4.0, ..Default::default() }).unwrap();
    assert!(late.cloud.unwrap().frames.is_empty(), "nonoverlap fabricated frames");
    let long = read_recorded_scene(&file, &SceneQuery { end_s: 31.0, ..Default::default() }).unwrap_err();
    assert_eq!(long.code, "recording_scene_invalid_query");
    let wrong = SceneQuery { cloud_topic: "/slam/odometry".into(), ..Default::default() };
    assert_eq!(read_recorded_scene(&file, &wrong).unwrap_err().code, "recording_scene_unsupported_topic");

    std::fs::remove_file(&file).unwrap();
    scene_fixture(&file, true);
    let dense = SceneQuery { end_s: 4.0, max_frames: 32, max_points: 4096, max_poses: 4000, ..Default::default() };
    let dense = read_recorded_scene(&file, &dense).unwrap();
    let mut vertices = dense.trajectory.as_ref().unwrap().frames.len();
    vertices += dense.cloud.as_ref().unwrap().frames.iter().map(|f| f.points.len() / 3).sum::<usize>();
    vertices += dense.paths.iter().flat_map(|p| &p.frames).map(|f| f.points.len() / 3).sum::<usize>();
    assert!(vertices <= 65536 && dense.cloud_points_per_frame < 4096, "vertex budget exceeded");
    let plan = &dense.paths[0].frames[0].points;
    assert_eq!(plan[plan.len() - 3], 26997.0, "path sampling discarded endpoint");
    assert!(dense.json().len() < 5 * 1024 * 1024);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn scene_plan_clear() {
    let dir = scratch("scene-clear");
    let file = dir.join("dds/sensors.mcap");
    let mut writer = open(&file, &["/nav/global_path"]);
    let points: Vec<msg::PoseStamped> = (0..2)
        .map(|i| {
            let mut pose = msg::PoseStamped { header: header("odom", SCENE_ORIGIN), ..Default::default() };
            pose.pose.position.x = f64::from(i * 3);
            pose.pose.orientation.w = 1.0;
            pose
        })
        .collect();
    for i in 0..32u64 {
        let time = SCENE_ORIGIN + i * 200_000_000;
        let poses = if i == 15 { Vec::new() } else { points.clone() };
        let plan = msg::Path { header: header("odom", time), poses };
        write(&mut writer, "/nav/global_path", time, i as u32, plan.encode_cdr());
    }
    writer.commit().unwrap();
    let scene = read_recorded_scene(&file, &SceneQuery { end_s: 7.0, max_frames: 16, ..Default::default() }).unwrap();
    let snapshots = &scene.paths[0].frames;
    assert!(snapshots.iter().any(|f| f.t == 3.0 && f.original_count == 0 && f.points.is_empty()), "clear swallowed");
    assert!(snapshots.iter().any(|f| f.t == 3.2 && f.original_count == 2), "resumed plan lost");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn player_cli() {
    let dir = scratch("player-cli");
    series_fixture(&dir.join("dds/sensors.mcap"));
    let player = env!("CARGO_BIN_EXE_lingtu_dds_player");
    let run = |args: &[&str]| Command::new(player).args(args).output().unwrap();
    let session = dir.to_str().unwrap();

    let series = run(&["--series", session, "--topic", "/robot/joint_states", "--start", "0.0", "--max-points", "16", "--json"]);
    let stdout = String::from_utf8_lossy(&series.stdout);
    assert!(series.status.success(), "{stdout}");
    assert!(stdout.starts_with("{\"version\":1,\"ok\":true,\"mode\":\"series\""), "{stdout}");
    assert!(stdout.contains("\"downsampling\":{\"method\":\"minmax\",\"max_points\":16}"));

    let info = run(&["--scene-info", session, "--json"]);
    assert!(info.status.success());
    assert!(String::from_utf8_lossy(&info.stdout).contains("\"mode\":\"scene-info\""));

    let invalid = run(&["--series", session, "--topic", "/robot/joint_states", "--max-points", "8", "--json"]);
    let stdout = String::from_utf8_lossy(&invalid.stdout);
    assert_eq!(invalid.status.code(), Some(2));
    assert!(stdout.contains("\"ok\":false,\"error\":{\"code\":\"recording_series_invalid_query\""), "{stdout}");

    let missing_topic = run(&["--series", session, "--json"]);
    assert_eq!(missing_topic.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&missing_topic.stdout).contains("Invalid numeric series query."));
    let _ = std::fs::remove_dir_all(dir);
}
