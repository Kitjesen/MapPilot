//! End-to-end live Zenoh record -> MCAP v0 -> inspect/dry-run -> isolated replay integration test.

use std::sync::atomic::AtomicBool;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_recording_cli::{
    inspect_mcap, record_session, replay_session, RecordOptions, ReplayOptions,
};
use lingtu_zenoh_bus::generated::messages::{
    FinalVelocityCommand, Header, Imu, Odometry, Point, PointCloud2, PointField, Quaternion, Time,
    Twist, Vector3,
};
use lingtu_zenoh_bus::generated::topics;
use lingtu_zenoh_bus::{BusSession, QosProfile};

fn make_imu(seq: i32) -> Imu {
    let mut imu = Imu::default();
    imu.header = Header {
        stamp: Time {
            sec: 1700000000 + seq,
            nanosec: 500_000,
        },
        frame_id: "imu_link".into(),
    };
    imu.angular_velocity = Vector3 {
        x: 0.01 * seq as f64,
        y: -0.02,
        z: 0.15,
    };
    imu.linear_acceleration = Vector3 {
        x: 0.0,
        y: 0.0,
        z: 9.81,
    };
    imu
}

fn make_odom(seq: i32) -> Odometry {
    let mut odom = Odometry::default();
    odom.header = Header {
        stamp: Time {
            sec: 1700000000 + seq,
            nanosec: 123_000,
        },
        frame_id: "map".into(),
    };
    odom.child_frame_id = "base_link".into();
    odom.pose.pose.position = Point {
        x: seq as f64 * 0.5,
        y: -0.25,
        z: 0.35,
    };
    odom.pose.pose.orientation = Quaternion {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 1.0,
    };
    odom
}

fn make_cloud(seq: i32) -> PointCloud2 {
    let payload: Vec<u8> = (0..120).map(|i| ((i + seq as usize) % 251) as u8).collect();
    PointCloud2 {
        header: Header {
            stamp: Time {
                sec: 1700000000 + seq,
                nanosec: 900_000,
            },
            frame_id: "map".into(),
        },
        height: 1,
        width: 10,
        fields: vec![PointField {
            name: "x".into(),
            offset: 0,
            datatype: 7,
            count: 1,
        }],
        is_bigendian: false,
        point_step: 12,
        row_step: 120,
        data: payload,
        is_dense: true,
    }
}

fn make_cmd(seq: u64) -> FinalVelocityCommand {
    FinalVelocityCommand {
        host_boot_id: "boot-1".into(),
        producer_boot_id: "navd-1".into(),
        output_seq: seq,
        source_boottime_ns: 1000 + seq,
        source_wall_ns: 2000 + seq,
        twist: Twist {
            linear: Vector3 { x: 0.4, y: 0.0, z: 0.0 },
            angular: Vector3 { x: 0.0, y: 0.0, z: 0.1 },
        },
    }
}

#[test]
fn live_zenoh_record_inspect_and_safe_replay_end_to_end() {
    let rec_domain = 191;
    let replay_domain = 192;
    let unique = std::process::id();
    let tmp_dir = std::env::temp_dir().join(format!("lt-zenoh-rec-e2e-{unique}"));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let mcap_path = tmp_dir.join("field_test.mcap");

    // 1. Start live Zenoh recorder on domain 191 (capturing sensor topics + record-only /nav/cmd_vel).
    let rec_opts = RecordOptions {
        output: mcap_path.clone(),
        domain_id: rec_domain,
        seconds: 2.0,
        topics: vec![
            "/imu/raw".into(),
            "/slam/odometry".into(),
            "/slam/registered_cloud".into(),
            "/nav/cmd_vel".into(),
        ],
        required_topics: vec!["/imu/raw".into(), "/slam/odometry".into()],
        ..RecordOptions::default()
    };
    let stop = Arc::new(AtomicBool::new(false));
    let rec_handle = thread::spawn(move || record_session(&rec_opts, stop));

    // 2. Publish real CDR samples on domain 191 while recorder is listening.
    thread::sleep(Duration::from_millis(250));
    let pub_sess = BusSession::open(rec_domain, None).expect("open pub session");
    let imu_pub = pub_sess
        .declare_typed_publisher::<Imu>(topics::IMU.wire_key, topics::IMU.qos)
        .unwrap();
    let odom_pub = pub_sess
        .declare_typed_publisher::<Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos)
        .unwrap();
    let cloud_pub = pub_sess
        .declare_typed_publisher::<PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            topics::REGISTERED_CLOUD.qos,
        )
        .unwrap();
    let cmd_pub = pub_sess
        .declare_typed_publisher::<FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            topics::CMD_VEL.qos,
        )
        .unwrap();

    // Wait for all 4 publishers to match the recorder before emitting frames.
    let wait_start = Instant::now();
    while (imu_pub.matched_subscribers() == 0
        || odom_pub.matched_subscribers() == 0
        || cloud_pub.matched_subscribers() == 0
        || cmd_pub.matched_subscribers() == 0)
        && wait_start.elapsed() < Duration::from_secs(2)
    {
        thread::sleep(Duration::from_millis(15));
    }
    for i in 1..=5 {
        imu_pub.publish(&make_imu(i)).unwrap();
        odom_pub.publish(&make_odom(i)).unwrap();
        cloud_pub.publish(&make_cloud(i)).unwrap();
        cmd_pub.publish(&make_cmd(i as u64)).unwrap();
        thread::sleep(Duration::from_millis(25));
    }

    let summary = rec_handle.join().unwrap().expect("record_session must succeed");
    assert!(mcap_path.is_file(), "committed MCAP file must exist");
    assert!(summary.captured_total >= 16, "captured too few samples: {:?}", summary);
    assert_eq!(summary.dropped_messages, 0);

    // 3. Offline --info & --dry-run verification.
    let info = inspect_mcap(&mcap_path).expect("inspect_mcap");
    assert_eq!(info.profile, "lingtu.dds.v1");
    assert_eq!(info.message_count, summary.captured_total);
    assert!(info.channels.iter().any(|c| c.canonical_topic == "/imu/raw" && c.replayable));
    assert!(info.channels.iter().any(|c| c.canonical_topic == "/nav/cmd_vel" && !c.replayable));

    let dry = replay_session(&ReplayOptions {
        input: mcap_path.clone(),
        dry_run: true,
        ..ReplayOptions::default()
    })
    .expect("dry-run validation");
    assert_eq!(dry.replayed, summary.captured_total);
    assert!(dry.skipped_record_only >= 4);

    // 4. Safety check: domain 0 without --allow-live-domain must fail closed.
    let live_err = replay_session(&ReplayOptions {
        input: mcap_path.clone(),
        domain_id: 0,
        allow_live_domain: false,
        ..ReplayOptions::default()
    });
    assert!(live_err.is_err());

    // 5. Live isolated replay onto domain 192 and verify exact decoded samples + blocked /nav/cmd_vel.
    let sub_sess = BusSession::open(replay_domain, None).expect("open replay sub session");
    let imu_sub = sub_sess
        .declare_typed_subscriber::<Imu>(topics::IMU.wire_key, QosProfile::SensorStream)
        .unwrap();
    let odom_sub = sub_sess
        .declare_typed_subscriber::<Odometry>(topics::ODOMETRY.wire_key, QosProfile::HighFreqState)
        .unwrap();
    let cloud_sub = sub_sess
        .declare_typed_subscriber::<PointCloud2>(
            topics::REGISTERED_CLOUD.wire_key,
            QosProfile::LidarPointcloud,
        )
        .unwrap();
    let cmd_sub = sub_sess
        .declare_typed_subscriber::<FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            QosProfile::FinalVelocityCommand,
        )
        .unwrap();

    let replay_res = replay_session(&ReplayOptions {
        input: mcap_path.clone(),
        domain_id: replay_domain,
        rate: 20.0,
        ..ReplayOptions::default()
    })
    .expect("live isolated replay must succeed");
    assert!(replay_res.replayed >= 12);
    assert!(replay_res.skipped_record_only >= 4);

    // Collect replayed messages on domain 192.
    let mut got_imu = Vec::new();
    let mut got_odom = Vec::new();
    let mut got_cloud = Vec::new();
    let mut got_cmd = 0usize;
    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline && (got_imu.len() < 3 || got_odom.len() < 3 || got_cloud.len() < 3) {
        while let Ok(Some((m, _))) = imu_sub.take() {
            got_imu.push(m);
        }
        while let Ok(Some((m, _))) = odom_sub.take() {
            got_odom.push(m);
        }
        while let Ok(Some((m, _))) = cloud_sub.take() {
            got_cloud.push(m);
        }
        while let Ok(Some(_)) = cmd_sub.take() {
            got_cmd += 1;
        }
        thread::sleep(Duration::from_millis(10));
    }

    assert!(!got_imu.is_empty(), "expected replayed IMU samples on domain 192");
    assert_eq!(got_imu[0].header.frame_id, "imu_link");
    assert!(!got_odom.is_empty(), "expected replayed Odometry samples on domain 192");
    assert_eq!(got_odom[0].child_frame_id, "base_link");
    assert!(!got_cloud.is_empty(), "expected replayed PointCloud2 samples on domain 192");
    assert_eq!(got_cloud[0].width, 10);
    assert_eq!(got_cmd, 0, "control topic /nav/cmd_vel must NEVER be replayed onto the bus");

    // 6. Verify Zenoh wildcard recording (`--all` via `lt/<domain>/rt/**`).
    let wc_path = tmp_dir.join("wildcard.mcap");
    let wc_opts = RecordOptions {
        output: wc_path.clone(),
        domain_id: 193,
        seconds: 1.2,
        wildcard_all: true,
        ..RecordOptions::default()
    };
    let wc_handle = thread::spawn(move || record_session(&wc_opts, Arc::new(AtomicBool::new(false))));
    thread::sleep(Duration::from_millis(250));
    let wc_pub_sess = BusSession::open(193, None).unwrap();
    let wc_imu_pub = wc_pub_sess
        .declare_typed_publisher::<Imu>(topics::IMU.wire_key, topics::IMU.qos)
        .unwrap();
    for i in 1..=3 {
        wc_imu_pub.publish(&make_imu(i)).unwrap();
        thread::sleep(Duration::from_millis(30));
    }
    let wc_summary = wc_handle.join().unwrap().expect("wildcard recording must succeed");
    assert!(wc_summary.per_topic_counts.get("/imu/raw").copied().unwrap_or(0) >= 1);

    let _ = std::fs::remove_dir_all(&tmp_dir);
}
