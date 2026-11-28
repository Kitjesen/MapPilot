//! Live Zenoh E2E test for pure-Rust `lingtu_traversability_dds`:
//! Publishes `/tf`, `/slam/odometry` (`odom -> body`), and `/slam/registered_cloud`
//! (ground plane + obstacle wall), then verifies receipt of:
//! - `/nav/traversability` (`map` frame)
//! - `/nav/local_traversability` (`odom` frame)
//! - `/nav/terrain_map` (PointCloud2 XYZI via SHM)
//! - `/nav/exploration_snapshot` (validated through `lingtu_nav_rt::explore::parse_exploration_snapshot`!)
//! - `/nav/exploration_execution_snapshot`
//! - Atomic `--status-file` JSON (`runtime == "rust"`).

use std::fs;
use std::process::{Child, Command, Stdio};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_nav_rt::explore::{parse_exploration_snapshot, InputGateConfig};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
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

#[test]
fn pure_rust_traversability_dds_terrain_and_exploration_e2e() {
    const DOMAIN: i32 = 210;
    let nanos = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    let tmp = std::env::temp_dir().join(format!("lingtu_trav_e2e_{}_{nanos}", std::process::id()));
    fs::create_dir_all(&tmp).unwrap();
    let status_file = tmp.join("trav.status.json");
    let stop_file = tmp.join("trav.stop");

    let mut child = ChildGuard(
        Command::new(env!("CARGO_BIN_EXE_lingtu_traversability_dds"))
            .args([
                "--domain-id",
                "210",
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
                status_file.to_str().unwrap(),
                "--stop-file",
                stop_file.to_str().unwrap(),
            ])
            .env("LINGTU_PRODUCT_SESSION_ID", "sess-trav")
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn()
            .expect("spawn lingtu_traversability_dds"),
    );

    let wait_st = Instant::now() + Duration::from_secs(5);
    while !status_file.is_file() && Instant::now() < wait_st {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(status_file.is_file(), "lingtu_traversability_dds did not write status file");

    let sess = BusSession::open(DOMAIN, None).expect("client zenoh session");
    let tf_pub = sess.declare_typed_publisher::<msg::TFMessage>(topics::TF.wire_key, topics::TF.qos).unwrap();
    let odom_pub = sess.declare_typed_publisher::<msg::Odometry>(topics::ODOMETRY.wire_key, topics::ODOMETRY.qos).unwrap();
    let cloud_pub = sess.declare_typed_publisher::<msg::PointCloud2>(topics::REGISTERED_CLOUD.wire_key, topics::REGISTERED_CLOUD.qos).unwrap();

    let trav_sub = sess.declare_typed_subscriber::<msg::OccupancyGrid>(topics::TRAVERSABILITY.wire_key, topics::TRAVERSABILITY.qos).unwrap();
    let local_sub = sess.declare_typed_subscriber::<msg::OccupancyGrid>(topics::LOCAL_TRAVERSABILITY.wire_key, topics::LOCAL_TRAVERSABILITY.qos).unwrap();
    let terrain_sub = sess.declare_typed_subscriber::<msg::PointCloud2>(topics::TERRAIN_MAP.wire_key, topics::TERRAIN_MAP.qos).unwrap();
    let exp_sub = sess.declare_typed_subscriber::<msg::ExplorationGrid>(topics::EXPLORATION_SNAPSHOT.wire_key, topics::EXPLORATION_SNAPSHOT.qos).unwrap();
    let exec_sub = sess.declare_typed_subscriber::<msg::ExplorationExecutionGrid>(topics::EXPLORATION_EXECUTION_SNAPSHOT.wire_key, topics::EXPLORATION_EXECUTION_SNAPSHOT.qos).unwrap();

    // Build ground plane + obstacle wall at x=2.0m.
    let mut pts = Vec::new();
    for ix in -10..=15 {
        for iy in -10..=10 {
            pts.push([ix as f32 * 0.2, iy as f32 * 0.2, 0.0]);
        }
    }
    for iy in -3..=3 {
        pts.push([2.0, iy as f32 * 0.15, 0.65]);
        pts.push([2.05, iy as f32 * 0.15, 0.70]);
    }

    let mut got_trav = false;
    let mut got_local = false;
    let mut got_terrain = false;
    let mut got_exp = false;
    let mut got_exec = false;

    let dl = Instant::now() + Duration::from_secs(6);
    while Instant::now() < dl && !(got_trav && got_local && got_terrain && got_exp && got_exec) {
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
        let _ = cloud_pub.publish(&make_xyz_cloud(&pts, h_map));

        if !got_trav {
            if let Ok(Some((g, _))) = trav_sub.wait_take(Duration::from_millis(30)) {
                assert_eq!(g.header.frame_id, "map");
                assert!(g.info.width > 0 && g.data.iter().any(|&v| v == 0) && g.data.iter().any(|&v| v == 100));
                got_trav = true;
            }
        }
        if !got_local {
            if let Ok(Some((g, _))) = local_sub.take() {
                assert_eq!(g.header.frame_id, "odom");
                assert!(g.info.width > 0 && !g.data.is_empty());
                got_local = true;
            }
        }
        if !got_terrain {
            if let Ok(Some((c, _))) = terrain_sub.take() {
                assert_eq!(c.header.frame_id, "map");
                assert!(c.width > 0 && c.point_step == 16);
                got_terrain = true;
            }
        }
        if !got_exp {
            if let Ok(Some((snap, _))) = exp_sub.take() {
                // Verify emitted snapshot satisfies lingtu_explore_dds strict InputGate contract!
                let parsed = parse_exploration_snapshot(&snap, &InputGateConfig::default())
                    .expect("traversability snapshot must satisfy explore InputGate");
                assert_eq!(parsed.identity.session_id, "sess-trav");
                assert!(parsed.identity.live);
                got_exp = true;
            }
        }
        if !got_exec {
            if let Ok(Some((exec, _))) = exec_sub.take() {
                assert_eq!(exec.session_id, "sess-trav");
                assert_eq!(exec.occupancy.len(), exec.terrain_cost.len());
                assert!(!exec.occupancy.is_empty());
                got_exec = true;
            }
        }
        if got_trav {
            thread::sleep(Duration::from_millis(30));
        }
    }

    assert!(
        got_trav && got_local && got_terrain && got_exp && got_exec,
        "missing topics: trav={got_trav} local={got_local} terrain={got_terrain} exp={got_exp} exec={got_exec}"
    );

    fs::write(&stop_file, b"stop\n").unwrap();
    let exit = child.0.wait().unwrap();
    assert!(exit.success(), "lingtu_traversability_dds exit={exit}");
    let st: Value = serde_json::from_str(&fs::read_to_string(&status_file).unwrap()).unwrap();
    assert_eq!(st["runtime"], "rust");
    assert!(st["counters"]["published"].as_u64().unwrap() > 0);
    let _ = fs::remove_dir_all(&tmp);
}
