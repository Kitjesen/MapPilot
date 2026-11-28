#![forbid(unsafe_code)]

//! End-to-end Zenoh bus and subprocess contract tests for all 7 binaries and
//! shared writers in `lingtu_sim_adapters`.

use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_sim_adapters::camera_record::{
    RecordHeader, FORMAT_DEPTH_U16, FORMAT_RGB8, KIND_COLOR, KIND_DEPTH, KIND_INTRINSICS,
};
use lingtu_sim_adapters::gnss_dds_writer::GnssDdsWriter;
use lingtu_sim_adapters::gnss_protocol::{read_gnss_record, GnssReadStatus};
use lingtu_sim_adapters::imu_protocol::{
    IMU_ALL_FLAGS, IMU_FRAME_BYTES, IMU_HEADER_BYTES, IMU_PAYLOAD_BYTES, IMU_PROTOCOL_VERSION,
};
use lingtu_sim_adapters::lidar_types::{LidarPoint, OdomPrior};
use lingtu_sim_adapters::local_endpoint_os::unprotect_secret;
use lingtu_sim_adapters::local_endpoint_server::{
    canonical_ack, canonical_request, to_hex, ServerConfig,
};
use lingtu_sim_adapters::measurement_dds_writer::MeasurementDdsWriter;
use lingtu_sim_adapters::measurement_protocol::decode_measurement_payload;
use lingtu_sim_adapters::runtime_os::bridge_now_ns;
use lingtu_sim_adapters::sensor_record_protocol::{encode_sensor_record, SensorRecordType};
use lingtu_sim_adapters::truth_odom_protocol::{
    TRUTH_ODOMETRY_ALL_FLAGS, TRUTH_ODOMETRY_HEADER_BYTES, TRUTH_ODOMETRY_PAYLOAD_BYTES,
    TRUTH_ODOMETRY_PAYLOAD_DOUBLE_COUNT, TRUTH_ODOMETRY_PROTOCOL_VERSION,
};
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, QosProfile};

fn unique_dir(prefix: &str) -> PathBuf {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}-{n}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::canonicalize(&dir).unwrap_or(dir)
}

struct ChildGuard(Option<Child>);

impl ChildGuard {
    fn new(child: Child) -> Self {
        Self(Some(child))
    }

    fn as_mut(&mut self) -> &mut Child {
        self.0.as_mut().expect("child already taken")
    }

    fn take(mut self) -> Child {
        self.0.take().expect("child already taken")
    }
}

impl Drop for ChildGuard {
    fn drop(&mut self) {
        if let Some(mut c) = self.0.take() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

fn wait_until<F: FnMut() -> bool>(timeout: Duration, mut pred: F, msg: &str) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if pred() {
            return;
        }
        thread::sleep(Duration::from_millis(10));
    }
    panic!("timed out: {msg}");
}

fn connect_local_endpoint(
    readiness_path: &Path,
    role: &str,
    protocol: &str,
    product_session_id: &str,
) -> TcpStream {
    let text = std::fs::read_to_string(readiness_path).unwrap();
    let val: serde_json::Value = serde_json::from_str(&text).unwrap();
    assert_eq!(val["schema"], "lingtu.sim.local_endpoint.v1");
    assert_eq!(val["ready"], true);
    assert_eq!(val["role"], role);
    assert_eq!(val["protocol"], protocol);
    assert_eq!(val["product_session_id"], product_session_id);
    assert!(val.get("nonce").is_none());
    let port = val["port"].as_u64().unwrap() as u16;
    let auth_name = val["auth_file"].as_str().unwrap();
    let protected = std::fs::read(readiness_path.parent().unwrap().join(auth_name)).unwrap();
    let raw = unprotect_secret(&protected).unwrap();
    let nonce = to_hex(&raw);

    let cfg = ServerConfig {
        role: role.to_owned(),
        protocol: protocol.to_owned(),
        product_session_id: product_session_id.to_owned(),
        readiness_path: readiness_path.to_path_buf(),
        auth_file_name: auth_name.to_owned(),
    };
    let mut stream = TcpStream::connect(SocketAddr::from((Ipv4Addr::LOCALHOST, port))).unwrap();
    stream
        .set_read_timeout(Some(Duration::from_secs(4)))
        .unwrap();
    stream
        .set_write_timeout(Some(Duration::from_secs(4)))
        .unwrap();

    let req = canonical_request(&cfg, &nonce);
    let mut frame = Vec::with_capacity(4 + req.len());
    frame.extend_from_slice(&(req.len() as u32).to_be_bytes());
    frame.extend_from_slice(req.as_bytes());
    stream.write_all(&frame).unwrap();

    let mut hdr = [0u8; 4];
    stream.read_exact(&mut hdr).unwrap();
    let size = u32::from_be_bytes(hdr) as usize;
    let mut ack = vec![0u8; size];
    stream.read_exact(&mut ack).unwrap();
    assert_eq!(String::from_utf8(ack).unwrap(), canonical_ack(&cfg));
    stream
}

fn recv_ascii_line(stream: &mut TcpStream) -> String {
    let mut out = Vec::new();
    let mut b = [0u8; 1];
    loop {
        stream.read_exact(&mut b).unwrap();
        if b[0] == b'\n' {
            return String::from_utf8(out).unwrap();
        }
        out.push(b[0]);
    }
}

fn make_truth_odom(seq: u64) -> Vec<u8> {
    let mut vals = [0.0f64; TRUTH_ODOMETRY_PAYLOAD_DOUBLE_COUNT];
    vals[0] = 1.0;
    vals[1] = 2.0;
    vals[2] = 3.0;
    vals[3] = 1.0;
    vals[7] = 4.0;
    vals[8] = 5.0;
    vals[9] = 6.0;
    vals[10] = 0.1;
    vals[11] = 0.2;
    vals[12] = 0.3;
    vals[13] = 0.01;
    vals[48] = 0.015;
    vals[49] = 0.02;
    vals[84] = 0.025;

    let mut out = Vec::new();
    out.extend_from_slice(b"LTOD");
    out.extend_from_slice(&TRUTH_ODOMETRY_PROTOCOL_VERSION.to_le_bytes());
    out.extend_from_slice(&TRUTH_ODOMETRY_ALL_FLAGS.to_le_bytes());
    out.extend_from_slice(&TRUTH_ODOMETRY_HEADER_BYTES.to_le_bytes());
    out.extend_from_slice(&TRUTH_ODOMETRY_PAYLOAD_BYTES.to_le_bytes());
    out.extend_from_slice(b"sim-session");
    out.resize(out.len() + 64 - 11, 0);
    out.extend_from_slice(&7u64.to_le_bytes());
    out.extend_from_slice(&3u64.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&(123_456_789u64 + seq * 2_000_000).to_le_bytes());
    for v in vals {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

fn make_imu_record_binary_test(seq: u64, ts_ns: u64) -> Vec<u8> {
    let sub_val = f64::from_bits(0x3FF0_0000_0000_001Au64);
    let crlf_val = f64::from_bits(0x3FF0_0000_0000_0A0Du64);
    let mut out = Vec::with_capacity((IMU_HEADER_BYTES + IMU_PAYLOAD_BYTES) as usize);
    out.extend_from_slice(b"LTIM");
    out.extend_from_slice(&IMU_PROTOCOL_VERSION.to_le_bytes());
    out.extend_from_slice(&IMU_ALL_FLAGS.to_le_bytes());
    out.extend_from_slice(&IMU_HEADER_BYTES.to_le_bytes());
    out.extend_from_slice(&IMU_PAYLOAD_BYTES.to_le_bytes());
    out.extend_from_slice(b"sim-session");
    out.resize(out.len() + 64 - 11, 0);
    out.extend_from_slice(&7u64.to_le_bytes());
    out.extend_from_slice(&0u64.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&ts_ns.to_le_bytes());
    out.extend_from_slice(b"thunder_01/imu");
    out.resize(out.len() + IMU_FRAME_BYTES - 14, 0);
    for v in [1.0, sub_val, crlf_val, 0.3, 0.01, 0.02, 0.03, 1.0, 2.0, 9.81] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

fn make_gnss_record(seq: u64, ts_ns: u64, fix: bool, reset: u64) -> Vec<u8> {
    let sub_val = f64::from_bits(0x3FF0_0000_0000_001Au64);
    let crlf_val = f64::from_bits(0x3FF0_0000_0000_0A0Du64);
    let mut out = Vec::with_capacity(300);
    out.extend_from_slice(b"LTGN");
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&7u16.to_le_bytes());
    out.extend_from_slice(&176u32.to_le_bytes());
    out.extend_from_slice(&124u32.to_le_bytes());
    out.extend_from_slice(b"sim-session");
    out.resize(out.len() + 64 - 11, 0);
    out.extend_from_slice(&7u64.to_le_bytes());
    out.extend_from_slice(&reset.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&ts_ns.to_le_bytes());
    out.extend_from_slice(b"robot/gnss");
    out.resize(out.len() + 64 - 10, 0);
    out.extend_from_slice(&(if fix { 8u32 } else { 0u32 }).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    let nan = f64::NAN;
    let vals = [
        if fix { sub_val } else { nan },
        if fix { crlf_val } else { nan },
        if fix { 15.0 } else { nan },
        if fix { 1.0 } else { nan },
        if fix { 0.1 } else { nan },
        if fix { 0.0 } else { nan },
        if fix { 0.1 } else { nan },
        if fix { 2.0 } else { nan },
        if fix { 0.0 } else { nan },
        if fix { 0.0 } else { nan },
        if fix { 0.0 } else { nan },
        if fix { 3.0 } else { nan },
        nan,
        nan,
    ];
    for v in vals {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

fn make_measurement_ltu1(modality: u16, sensor_id: &str, seq: u32, ts_ns: u64) -> Vec<u8> {
    let meta = "{\"units\":\"K\"}";
    let ids = ["product", "source", "robot", sensor_id, "robot/sensor"];
    let hdr_bytes: u32 = 76 + ids.iter().map(|s| s.len() as u32).sum::<u32>();
    let mut inner = Vec::new();
    inner.extend_from_slice(b"LTM1");
    inner.extend_from_slice(&1u16.to_le_bytes());
    inner.extend_from_slice(&modality.to_le_bytes());
    inner.extend_from_slice(&hdr_bytes.to_le_bytes());
    inner.extend_from_slice(&(meta.len() as u32).to_le_bytes());
    inner.extend_from_slice(&1u32.to_le_bytes());
    inner.extend_from_slice(&2u32.to_le_bytes());
    inner.extend_from_slice(&(if modality == 2 { 48_000u32 } else { 0u32 }).to_le_bytes());
    inner.extend_from_slice(&(if modality == 2 { 1u32 } else { 0u32 }).to_le_bytes());
    inner.extend_from_slice(&7u64.to_le_bytes());
    inner.extend_from_slice(&3u64.to_le_bytes());
    inner.extend_from_slice(&(seq as u64).to_le_bytes());
    inner.extend_from_slice(&ts_ns.to_le_bytes());
    for id in ids {
        inner.extend_from_slice(&(id.len() as u16).to_le_bytes());
    }
    inner.extend_from_slice(&0u16.to_le_bytes());
    for id in ids {
        inner.extend_from_slice(id.as_bytes());
    }
    inner.extend_from_slice(meta.as_bytes());
    if modality == 3 {
        inner.extend_from_slice(&42u32.to_le_bytes());
        inner.extend_from_slice(&0u32.to_le_bytes());
    } else {
        inner.extend_from_slice(&321.5f32.to_le_bytes());
        inner.extend_from_slice(&f32::NAN.to_le_bytes());
    }
    inner.push(1);
    inner.push(0);
    if modality == 3 {
        inner.extend_from_slice(&99u32.to_le_bytes());
        inner.extend_from_slice(&0u32.to_le_bytes());
    } else if modality == 2 {
        inner.extend_from_slice(&0.5f32.to_le_bytes());
        inner.extend_from_slice(&f32::NAN.to_le_bytes());
    }
    encode_sensor_record(SensorRecordType::Measurement, ts_ns, seq, 2, &inner)
}

// ---------------------------------------------------------------------------
// 1. In-process Zenoh writer smoke (GnssDdsWriter + MeasurementDdsWriter)
// ---------------------------------------------------------------------------

#[test]
fn shared_zenoh_writers_loopback() {
    let domain = 61;
    let sub_session = BusSession::open(domain, None).unwrap();
    let fix_sub = sub_session
        .declare_typed_subscriber::<msg::GnssFix>(topics::GNSS_FIX.wire_key, topics::GNSS_FIX.qos)
        .unwrap();
    let status_sub = sub_session
        .declare_typed_subscriber::<msg::GnssStatus>(
            topics::GNSS_STATUS.wire_key,
            topics::GNSS_STATUS.qos,
        )
        .unwrap();
    let thermal_sub = sub_session
        .declare_typed_subscriber::<msg::ThermalImage>(
            topics::SENSOR_THERMAL.wire_key,
            topics::SENSOR_THERMAL.qos,
        )
        .unwrap();

    let gnss_writer = GnssDdsWriter::new(domain).unwrap();
    let meas_writer = MeasurementDdsWriter::new(domain).unwrap();

    let gnss_rec = match read_gnss_record(&mut std::io::Cursor::new(make_gnss_record(0, 1000, true, 0))) {
        GnssReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    let thermal_wire = make_measurement_ltu1(1, "therm0", 0, 2000);
    let thermal_rec = decode_measurement_payload(&thermal_wire[28..]).unwrap();

    let mut got_fix = false;
    let mut got_status = false;
    let mut got_thermal = false;
    wait_until(
        Duration::from_secs(6),
        || {
            if !got_fix || !got_status {
                gnss_writer.write(&gnss_rec).unwrap();
            }
            if !got_thermal {
                meas_writer.write(&thermal_rec).unwrap();
            }
            if let Some((v, _)) = fix_sub.take().unwrap() {
                assert_eq!(v.fix_type, 8);
                got_fix = true;
            }
            if let Some((v, _)) = status_sub.take().unwrap() {
                assert_eq!(v.device, "simulation");
                assert!(v.link_ok);
                got_status = true;
            }
            if let Some((v, _)) = thermal_sub.take().unwrap() {
                assert_eq!(v.sensor_id, "therm0");
                assert_eq!(v.temperature_k[0], 321.5);
                got_thermal = true;
            }
            got_fix && got_status && got_thermal
        },
        "shared writers loopback delivery",
    );
}

// ---------------------------------------------------------------------------
// 2. lingtu_truth_odom_publisher process test
// ---------------------------------------------------------------------------

#[test]
fn truth_odom_publisher_process() {
    let domain = 62;
    let bin = env!("CARGO_BIN_EXE_lingtu_truth_odom_publisher");
    let dir = unique_dir("lingtu-proc-truth");
    let ready = dir.join("truth.ready.json");

    let session = BusSession::open(domain, None).unwrap();
    let reader = session
        .declare_typed_subscriber::<msg::Odometry>(
            topics::SIM_TRUTH_ODOMETRY.wire_key,
            QosProfile::SensorStream,
        )
        .unwrap();

    let mut child = ChildGuard::new(
        Command::new(bin)
            .args([
                "--dds-domain",
                &domain.to_string(),
                "--session-id",
                "sim-session",
                "--parent-frame",
                "odom_truth",
                "--child-frame",
                "base_truth",
                "--ready-file",
                ready.to_str().unwrap(),
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap(),
    );

    wait_until(
        Duration::from_secs(15),
        || {
            std::fs::read_to_string(&ready)
                .map(|t| {
                    t.contains("lingtu.sim.truth-odom-publisher.ready.v1")
                        && t.contains("\"ready\":true")
                })
                .unwrap_or(false)
        },
        "truth odom ready file",
    );

    let mut stdin = child.as_mut().stdin.take().unwrap();
    let mut seq = 0u64;
    wait_until(
        Duration::from_secs(15),
        || {
            let _ = stdin.write_all(&make_truth_odom(seq));
            let _ = stdin.flush();
            seq += 1;
            if let Some((m, _)) = reader.take().unwrap() {
                return m.header.frame_id == "odom_truth"
                    && m.child_frame_id == "base_truth"
                    && (m.pose.pose.position.x - 1.0).abs() < 1e-9
                    && (m.twist.twist.linear.x - 4.0).abs() < 1e-9
                    && (m.pose.covariance[0] - 0.01).abs() < 1e-9
                    && (m.twist.covariance[35] - 0.025).abs() < 1e-9;
            }
            false
        },
        "truth odom Zenoh delivery",
    );
    drop(stdin);
    let status = child.take().wait().unwrap();
    assert!(status.success());

    // Non-zero first sequence fails closed.
    let bad_ready = dir.join("truth_bad.ready.json");
    let mut bad = Command::new(bin)
        .args([
            "--dds-domain",
            &domain.to_string(),
            "--session-id",
            "sim-session",
            "--parent-frame",
            "odom_truth",
            "--child-frame",
            "base_truth",
            "--ready-file",
            bad_ready.to_str().unwrap(),
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    {
        let mut s = bad.stdin.take().unwrap();
        let _ = s.write_all(&make_truth_odom(1));
    }
    assert!(!bad.wait().unwrap().success());
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------------
// 3. lingtu_imu_publisher process test (including 0x1A and CRLF bytes)
// ---------------------------------------------------------------------------

#[test]
fn imu_publisher_process_binary_stdin() {
    let domain = 63;
    let bin = env!("CARGO_BIN_EXE_lingtu_imu_publisher");
    let dir = unique_dir("lingtu-proc-imu");
    let ready = dir.join("imu.ready.json");

    let session = BusSession::open(domain, None).unwrap();
    let reader = session
        .declare_typed_subscriber::<msg::Imu>(topics::SIM_IMU.wire_key, QosProfile::SensorStream)
        .unwrap();

    let mut child = ChildGuard::new(
        Command::new(bin)
            .args([
                "--dds-domain",
                &domain.to_string(),
                "--session-id",
                "sim-session",
                "--ready-file",
                ready.to_str().unwrap(),
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap(),
    );

    wait_until(
        Duration::from_secs(15),
        || {
            std::fs::read_to_string(&ready)
                .map(|t| t.contains("lingtu.sim.imu-publisher.ready.v1") && t.contains("rt/sim/imu"))
                .unwrap_or(false)
        },
        "imu ready file",
    );

    let mut stdin = child.as_mut().stdin.take().unwrap();
    let mut seq = 0u64;
    let exp_qx = f64::from_bits(0x3FF0_0000_0000_001Au64);
    let exp_qy = f64::from_bits(0x3FF0_0000_0000_0A0Du64);
    wait_until(
        Duration::from_secs(15),
        || {
            let frame = make_imu_record_binary_test(seq, 123_456_789 + seq * 2_000_000);
            let _ = stdin.write_all(&frame);
            let _ = stdin.flush();
            seq += 1;
            if let Some((m, _)) = reader.take().unwrap() {
                return m.header.frame_id == "thunder_01/imu"
                    && (m.orientation.w - 1.0).abs() < 1e-12
                    && (m.orientation.x - exp_qx).abs() < 1e-12
                    && (m.orientation.y - exp_qy).abs() < 1e-12
                    && (m.linear_acceleration.z - 9.81).abs() < 1e-9;
            }
            false
        },
        "imu Zenoh delivery",
    );
    drop(stdin);
    assert!(child.take().wait().unwrap().success());
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------------
// 4. lingtu_gnss_publisher process test
// ---------------------------------------------------------------------------

#[test]
fn gnss_publisher_process_fix_nofix_and_cleanup() {
    let domain = 64;
    let bin = env!("CARGO_BIN_EXE_lingtu_gnss_publisher");
    let dir = unique_dir("lingtu-proc-gnss");
    let ready = dir.join("gnss.ready.json");

    let session = BusSession::open(domain, None).unwrap();
    let fix_sub = session
        .declare_typed_subscriber::<msg::GnssFix>(topics::GNSS_FIX.wire_key, topics::GNSS_FIX.qos)
        .unwrap();
    let status_sub = session
        .declare_typed_subscriber::<msg::GnssStatus>(
            topics::GNSS_STATUS.wire_key,
            topics::GNSS_STATUS.qos,
        )
        .unwrap();

    let mut child = ChildGuard::new(
        Command::new(bin)
            .args([
                "--dds-domain",
                &domain.to_string(),
                "--session-id",
                "sim-session",
                "--ready-file",
                ready.to_str().unwrap(),
            ])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap(),
    );

    wait_until(
        Duration::from_secs(15),
        || {
            std::fs::read_to_string(&ready)
                .map(|t| t.contains("lingtu.sim.gnss-publisher.ready.v1") && t.contains("rt/gnss/fix"))
                .unwrap_or(false)
        },
        "gnss ready file",
    );
    wait_until(
        Duration::from_secs(15),
        || fix_sub.matched_publishers() > 0 && status_sub.matched_publishers() > 0,
        "gnss publisher discovery",
    );

    let mut stdin = child.as_mut().stdin.take().unwrap();
    let mut seq = 0u64;
    wait_until(
        Duration::from_secs(15),
        || {
            let _ = stdin.write_all(&make_gnss_record(seq, seq + 1, true, 0));
            let _ = stdin.flush();
            seq += 1;
            fix_sub.take().unwrap().is_some() && status_sub.take().unwrap().is_some()
        },
        "gnss warmup",
    );
    while fix_sub.take().unwrap().is_some() {}
    while status_sub.take().unwrap().is_some() {}

    // NO_FIX record after reset generation bump.
    stdin
        .write_all(&make_gnss_record(0, 9_876_543_210, false, 1))
        .unwrap();
    stdin.flush().unwrap();
    let mut saw_nofix = false;
    let mut saw_nofix_status = false;
    wait_until(
        Duration::from_secs(10),
        || {
            while let Some((f, _)) = fix_sub.take().unwrap() {
                if f.fix_type == 0 {
                    assert!(f.latitude.is_nan());
                    saw_nofix = true;
                }
            }
            while let Some((s, _)) = status_sub.take().unwrap() {
                if s.fix_type == 0 {
                    assert_eq!(s.error, "simulation_no_fix");
                    saw_nofix_status = true;
                }
            }
            saw_nofix && saw_nofix_status
        },
        "gnss NO_FIX sample",
    );
    drop(stdin);
    assert!(child.take().wait().unwrap().success());
    assert!(!ready.exists(), "GNSS readiness must be removed on exit");
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------------
// 5. lingtu_mujoco_sensor_publisher: validate, measurement DDS, and local endpoint
// ---------------------------------------------------------------------------

#[test]
fn sensor_publisher_validate_and_measurement_dds() {
    let domain = 65;
    let bin = env!("CARGO_BIN_EXE_lingtu_mujoco_sensor_publisher");

    // 1. --validate-records accepts all 3 measurement modalities on --stream camera.
    let mut child = Command::new(bin)
        .args([
            "--stdin-records",
            "--validate-records",
            "--stream",
            "camera",
            "--measurement-product-session-id",
            "product",
            "--measurement-session-id",
            "source",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    {
        let mut s = child.stdin.take().unwrap();
        s.write_all(&make_measurement_ltu1(1, "s_therm", 0, 1_234_567_890))
            .unwrap();
        s.write_all(&make_measurement_ltu1(2, "s_acous", 0, 1_234_567_890))
            .unwrap();
        s.write_all(&make_measurement_ltu1(3, "s_seman", 0, 1_234_567_890))
            .unwrap();
    }
    assert!(child.wait().unwrap().success());

    // Wrong stream rejects measurement.
    let mut bad = Command::new(bin)
        .args([
            "--stdin-records",
            "--validate-records",
            "--stream",
            "lidar",
            "--measurement-product-session-id",
            "product",
            "--measurement-session-id",
            "source",
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    {
        let mut s = bad.stdin.take().unwrap();
        let _ = s.write_all(&make_measurement_ltu1(1, "s_therm", 0, 1_234_567_890));
    }
    assert!(!bad.wait().unwrap().success());

    // 2. --local-endpoint --dds --stream lidar --navigation-fixture end-to-end + rc=2 on EOF.
    let dir = unique_dir("lingtu-proc-sensor-ep");
    let plan = dir.join("plan.json");
    std::fs::write(&plan, b"{}\n").unwrap();
    let sid = "d".repeat(32);

    let session = BusSession::open(domain, None).unwrap();
    let lidar_sub = session
        .declare_typed_subscriber::<msg::LivoxFrame>(
            topics::LIDAR_SCAN.wire_key,
            QosProfile::SensorStream,
        )
        .unwrap();
    let truth_sub = session
        .declare_typed_subscriber::<msg::Odometry>(
            topics::ODOMETRY.wire_key,
            topics::ODOMETRY.qos,
        )
        .unwrap();

    let ep_child = ChildGuard::new(
        Command::new(bin)
            .args([
                "--local-endpoint",
                "--dds",
                "--stream",
                "lidar",
                "--domain-id",
                &domain.to_string(),
                "--lidar-frame",
                "lidar_test",
                "--scan-window",
                "0",
                "--navigation-fixture",
            ])
            .current_dir(&dir)
            .env("LINGTU_RUN_PLAN", &plan)
            .env("LINGTU_PRODUCT_SESSION_ID", &sid)
            .env("LINGTU_MAP_CONTENT_EPOCH", "1")
            .env("LINGTU_MAP_FRAME", "map")
            .env("LINGTU_MAP_ID", "fixture-map")
            .env("LINGTU_SESSION_ROOT", &dir)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap(),
    );

    let readiness = dir.join("lidar.ready.json");
    wait_until(Duration::from_secs(15), || readiness.is_file(), "lidar.ready.json");

    let mut conn = connect_local_endpoint(&readiness, "lidar_publisher", "ltu1-v1", &sid);

    let mut seq = 1u32;
    let mut got_lidar = false;
    let mut got_truth = false;
    let base_ns = 2_000_000_000u64;
    wait_until(
        Duration::from_secs(15),
        || {
            let ts = base_ns + (seq as u64) * 50_000_000;
            let pt = LidarPoint {
                x: 1.0,
                y: 2.0,
                z: 3.0,
                intensity: 42.0,
                offset_time_ns: 0,
                tag: 7,
                line: 8,
                flags: 0,
            };
            let prior = OdomPrior {
                x: 1.0,
                y: 2.0,
                z: 0.4,
                qw: 1.0,
                vx: 0.1,
                has_velocity: 1,
                ..Default::default()
            };
            let mut batch = encode_sensor_record(
                SensorRecordType::Cloud,
                ts,
                seq,
                1,
                &pt.encode_le(),
            );
            batch.extend_from_slice(&encode_sensor_record(
                SensorRecordType::OdomPrior,
                ts + 1_000_000,
                seq,
                1,
                &prior.encode_le(),
            ));
            let _ = conn.write_all(&batch);
            seq += 1;
            if let Some((l, _)) = lidar_sub.take().unwrap() {
                assert_eq!(l.header.frame_id, "lidar_test");
                got_lidar = true;
            }
            if let Some((o, _)) = truth_sub.take().unwrap() {
                assert!((o.pose.pose.position.x - 1.0).abs() < 1e-9);
                got_truth = true;
            }
            got_lidar && got_truth
        },
        "sensor endpoint Zenoh delivery",
    );
    assert!(dir.join("slam.status.json").is_file());

    // Closing the authenticated client unexpectedly must exit with protocol rc=2 and clean up.
    drop(conn);
    let status = ep_child.take().wait().unwrap();
    assert_eq!(status.code(), Some(2));
    assert!(!readiness.exists());
    assert!(!dir.join("lidar.auth").exists());
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------------
// 6. lingtu_mujoco_cmd_vel_tap process test
// ---------------------------------------------------------------------------

#[test]
fn cmd_vel_tap_process() {
    let domain = 66;
    let bin = env!("CARGO_BIN_EXE_lingtu_mujoco_cmd_vel_tap");
    let dir = unique_dir("lingtu-proc-tap");
    let ready = dir.join("tap.ready");

    let session = BusSession::open(domain, None).unwrap();
    let writer = session
        .declare_typed_publisher::<msg::FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            topics::CMD_VEL.qos,
        )
        .unwrap();

    let mut child = ChildGuard::new(
        Command::new(bin)
            .args([
                "--domain-id",
                &domain.to_string(),
                "--ready-file",
                ready.to_str().unwrap(),
            ])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .unwrap(),
    );

    wait_until(
        Duration::from_secs(15),
        || std::fs::read_to_string(&ready).map(|s| s.trim() == "ready").unwrap_or(false),
        "cmd_vel_tap ready",
    );

    let stdout = child.as_mut().stdout.take().unwrap();
    let (tx, rx) = std::sync::mpsc::channel::<String>();
    let reader_thread = thread::spawn(move || {
        let mut reader = BufReader::new(stdout);
        let mut line = String::new();
        while reader.read_line(&mut line).unwrap_or(0) > 0 {
            let _ = tx.send(line.trim_end().to_owned());
            line.clear();
        }
    });

    let mut saw_pid = false;
    let mut saw_cmd = false;
    wait_until(
        Duration::from_secs(15),
        || {
            let cmd = msg::FinalVelocityCommand {
                host_boot_id: "test-host-boot".to_owned(),
                producer_boot_id: "test-navd-boot".to_owned(),
                output_seq: 77,
                source_boottime_ns: 1_000_000,
                source_wall_ns: 2_030_123_456_789,
                twist: msg::Twist {
                    linear: msg::Vector3 { x: 0.31, y: -0.12, z: 0.0 },
                    angular: msg::Vector3 { x: 0.0, y: 0.0, z: 0.44 },
                },
            };
            let _ = writer.publish(&cmd);
            while let Ok(line) = rx.try_recv() {
                if line.starts_with("LT_PID_V1\t") {
                    saw_pid = true;
                } else if line.starts_with("LT_CMD_V1\t") && line.contains("0.31") {
                    saw_cmd = true;
                }
            }
            saw_pid && saw_cmd
        },
        "cmd_vel_tap LT_PID_V1 + LT_CMD_V1",
    );

    drop(child);
    let _ = reader_thread.join();
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------------
// 7. lingtu_mujoco_driver_bridge process test (--local-endpoint)
// ---------------------------------------------------------------------------

#[test]
fn driver_bridge_local_endpoint_process() {
    let domain = 67;
    let bin = env!("CARGO_BIN_EXE_lingtu_mujoco_driver_bridge");
    let dir = unique_dir("lingtu-proc-bridge");
    let plan = dir.join("plan.json");
    std::fs::write(&plan, b"{}\n").unwrap();
    let sid = "7".repeat(32);
    let ctrl_boot = "b".repeat(32);

    // Formal --local-endpoint must reject --ready-file / --bridge-boot-id.
    for extra in [
        vec!["--ready-file", dir.join("other.ready").to_str().unwrap()],
        vec!["--bridge-boot-id", &"a".repeat(32)],
    ] {
        let out = Command::new(bin)
            .args(["--domain-id", &domain.to_string(), "--local-endpoint"])
            .args(extra)
            .env("LINGTU_RUN_PLAN", &plan)
            .env("LINGTU_PRODUCT_SESSION_ID", &sid)
            .output()
            .unwrap();
        assert!(!out.status.success());
    }

    let session = BusSession::open(domain, None).unwrap();
    let cmd_pub = session
        .declare_typed_publisher::<msg::FinalVelocityCommand>(
            topics::CMD_VEL.wire_key,
            topics::CMD_VEL.qos,
        )
        .unwrap();
    let state_sub = session
        .declare_typed_subscriber::<msg::DriverControlState>(
            topics::DRIVER_CONTROL_STATE.wire_key,
            topics::DRIVER_CONTROL_STATE.qos,
        )
        .unwrap();

    let child = ChildGuard::new(
        Command::new(bin)
            .args([
                "--domain-id",
                &domain.to_string(),
                "--local-endpoint",
                "--heartbeat-timeout-ms",
                "3000",
                "--apply-timeout-ms",
                "3000",
                "--poll-ms",
                "2",
            ])
            .env("LINGTU_RUN_PLAN", &plan)
            .env("LINGTU_PRODUCT_SESSION_ID", &sid)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap(),
    );

    let readiness = dir.join("driver.ready.json");
    wait_until(Duration::from_secs(15), || readiness.is_file(), "driver.ready.json");

    let mut conn = connect_local_endpoint(&readiness, "driver_bridge", "driver-v2", &sid);

    let hello = recv_ascii_line(&mut conn);
    let hello_fields: Vec<&str> = hello.split('\t').collect();
    assert_eq!(hello_fields.len(), 2);
    assert_eq!(hello_fields[0], "LT_DRIVER_HELLO_V2");
    let bridge_boot = hello_fields[1].to_owned();
    assert_eq!(bridge_boot.len(), 32);

    // Activate -> activation_zero -> APPLIED -> HEARTBEAT -> READY.
    conn.write_all(format!("LT_DRIVER_ACTIVATE_V2\t{bridge_boot}\t{ctrl_boot}\t1\n").as_bytes())
        .unwrap();
    let act_line = recv_ascii_line(&mut conn);
    let act: Vec<&str> = act_line.split('\t').collect();
    assert_eq!(act[0], "LT_DRIVER_COMMAND_V2");
    assert_eq!(act[4], "activation_zero");

    conn.write_all(
        format!(
            "LT_DRIVER_APPLIED_V2\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t1\n",
            act[1], act[2], act[3], act[4], act[5], act[6], act[7], act[8], act[9]
        )
        .as_bytes(),
    )
    .unwrap();
    conn.write_all(format!("LT_DRIVER_HEARTBEAT_V2\t{bridge_boot}\t{ctrl_boot}\t2\t2\n").as_bytes())
        .unwrap();

    let ready_line = recv_ascii_line(&mut conn);
    assert!(ready_line.starts_with(&format!("LT_DRIVER_READY_V2\t{bridge_boot}\t{ctrl_boot}\t")));

    // Wait for DriverControlState ready on Zenoh, then send a valid Nav velocity command.
    wait_until(
        Duration::from_secs(5),
        || state_sub.take().unwrap().map(|(s, _)| s.ready).unwrap_or(false),
        "DriverControlState ready",
    );

    let nav_msg = msg::FinalVelocityCommand {
        host_boot_id: sid.clone(),
        producer_boot_id: "navd-test".to_owned(),
        output_seq: 1,
        source_boottime_ns: bridge_now_ns().unwrap() as u64,
        source_wall_ns: 0,
        twist: msg::Twist {
            linear: msg::Vector3 { x: 0.5, y: 0.0, z: 0.0 },
            angular: msg::Vector3 { x: 0.0, y: 0.0, z: 0.2 },
        },
    };
    cmd_pub.publish(&nav_msg).unwrap();

    let nav_line = recv_ascii_line(&mut conn);
    let nav_f: Vec<&str> = nav_line.split('\t').collect();
    assert_eq!(nav_f[0], "LT_DRIVER_COMMAND_V2");
    assert_eq!(nav_f[4], "nav");
    assert_eq!(nav_f[5], "navd-test");
    conn.write_all(
        format!(
            "LT_DRIVER_APPLIED_V2\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t3\n",
            nav_f[1], nav_f[2], nav_f[3], nav_f[4], nav_f[5], nav_f[6], nav_f[7], nav_f[8], nav_f[9]
        )
        .as_bytes(),
    )
    .unwrap();

    // Bridge re-emits READY when accepted_sequence advances on applied Nav.
    let ready_after_nav = recv_ascii_line(&mut conn);
    assert!(
        ready_after_nav.starts_with(&format!("LT_DRIVER_READY_V2\t{bridge_boot}\t{ctrl_boot}\t")),
        "expected READY after applied nav, got {ready_after_nav:?}"
    );

    // Planned deactivate -> deactivate_zero -> APPLIED -> STOPPED.
    conn.write_all(format!("LT_DRIVER_DEACTIVATE_V2\t{bridge_boot}\t{ctrl_boot}\t3\n").as_bytes())
        .unwrap();
    let deact_line = recv_ascii_line(&mut conn);
    let deact: Vec<&str> = deact_line.split('\t').collect();
    assert_eq!(deact[0], "LT_DRIVER_COMMAND_V2");
    assert_eq!(deact[4], "deactivate_zero");
    conn.write_all(
        format!(
            "LT_DRIVER_APPLIED_V2\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t4\n",
            deact[1], deact[2], deact[3], deact[4], deact[5], deact[6], deact[7], deact[8], deact[9]
        )
        .as_bytes(),
    )
    .unwrap();
    let stopped = recv_ascii_line(&mut conn);
    assert_eq!(
        stopped,
        format!("LT_DRIVER_STOPPED_V2\t{bridge_boot}\t{ctrl_boot}\t{}\t4\tdeactivate_zero", deact[3])
    );
    drop(conn);

    assert!(child.take().wait().unwrap().success());
    assert!(!readiness.exists());
    assert!(!dir.join("driver.auth").exists());

    // Oversize line (>512B) returns LT_DRIVER_FAULT_V2 protocol_violation and non-zero exit.
    let fault_child = ChildGuard::new(
        Command::new(bin)
            .args(["--domain-id", &domain.to_string(), "--local-endpoint", "--poll-ms", "2"])
            .env("LINGTU_RUN_PLAN", &plan)
            .env("LINGTU_PRODUCT_SESSION_ID", &sid)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap(),
    );
    wait_until(Duration::from_secs(15), || readiness.is_file(), "driver fault ready");
    let mut fconn = connect_local_endpoint(&readiness, "driver_bridge", "driver-v2", &sid);
    let fhello = recv_ascii_line(&mut fconn);
    let fboot = fhello.split('\t').nth(1).unwrap().to_owned();
    let mut over = vec![b'x'; 513];
    over.push(b'\n');
    fconn.write_all(&over).unwrap();
    assert_eq!(
        recv_ascii_line(&mut fconn),
        format!("LT_DRIVER_FAULT_V2\t{fboot}\t-\tprotocol_violation")
    );
    drop(fconn);
    assert!(!fault_child.take().wait().unwrap().success());
    let _ = std::fs::remove_dir_all(&dir);
}

// ---------------------------------------------------------------------------
// 8. sensor_topic_rate_probe process test (camera mode)
// ---------------------------------------------------------------------------

#[test]
fn sensor_topic_rate_probe_camera_mode() {
    let domain = 68;
    let pub_bin = env!("CARGO_BIN_EXE_lingtu_mujoco_sensor_publisher");
    let probe_bin = env!("CARGO_BIN_EXE_sensor_topic_rate_probe");
    let dir = unique_dir("lingtu-proc-probe");
    let plan = dir.join("plan.json");
    std::fs::write(&plan, b"{}\n").unwrap();
    let sid = "c".repeat(32);

    let publisher = ChildGuard::new(
        Command::new(pub_bin)
            .args([
                "--local-endpoint",
                "--dds",
                "--stream",
                "camera",
                "--domain-id",
                &domain.to_string(),
                "--scan-window",
                "0",
            ])
            .current_dir(&dir)
            .env("LINGTU_RUN_PLAN", &plan)
            .env("LINGTU_PRODUCT_SESSION_ID", &sid)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .unwrap(),
    );

    let readiness = dir.join("camera.ready.json");
    wait_until(Duration::from_secs(15), || readiness.is_file(), "camera.ready.json");

    let mut probe = ChildGuard::new(
        Command::new(probe_bin)
            .args([&domain.to_string(), "1.0", "camera"])
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap(),
    );

    let mut probe_stdout = BufReader::new(probe.as_mut().stdout.take().unwrap());
    let mut probe_stderr = probe.as_mut().stderr.take().unwrap();
    let mut first_line = String::new();
    probe_stdout.read_line(&mut first_line).unwrap();
    assert_eq!(first_line.trim(), "READY");

    let mut conn = connect_local_endpoint(&readiness, "camera_publisher", "ltu1-v1", &sid);
    let stop_feed = Arc::new(AtomicBool::new(false));
    let stop_feed_c = Arc::clone(&stop_feed);

    // Feed 640x480 intrinsics + color + depth frames while the probe warms up and samples.
    let feeder = thread::spawn(move || {
        let base_ns = 10_000_000_000u64;
        let mut intr = RecordHeader::new(KIND_INTRINSICS);
        intr.width = 640;
        intr.height = 480;
        intr.timestamp_s = 10.0;
        intr.fx = 500.0;
        intr.fy = 500.0;
        intr.cx = 320.0;
        intr.cy = 240.0;
        let intr_rec = encode_sensor_record(SensorRecordType::Camera, base_ns, 0, 1, &intr.encode_le());
        let color_bytes = vec![0u8; 640 * 480 * 3];
        let depth_bytes = vec![0u8; 640 * 480 * 2];

        let mut color_hdr = RecordHeader::new(KIND_COLOR);
        color_hdr.width = 640;
        color_hdr.height = 480;
        color_hdr.channels = 3;
        color_hdr.format = FORMAT_RGB8;
        color_hdr.payload_size = color_bytes.len() as u32;

        let mut depth_hdr = RecordHeader::new(KIND_DEPTH);
        depth_hdr.width = 640;
        depth_hdr.height = 480;
        depth_hdr.channels = 1;
        depth_hdr.format = FORMAT_DEPTH_U16;
        depth_hdr.payload_size = depth_bytes.len() as u32;

        let _ = conn.write_all(&intr_rec);
        let period_ns = 1_000_000_000u64 / 30;
        for i in 0..300u32 {
            if stop_feed_c.load(Ordering::Relaxed) {
                break;
            }
            let ts = base_ns + (i as u64 + 1) * period_ns;
            color_hdr.timestamp_s = (ts as f64) * 1e-9;
            depth_hdr.timestamp_s = color_hdr.timestamp_s;
            let mut cp = color_hdr.encode_le().to_vec();
            cp.extend_from_slice(&color_bytes);
            let mut dp = depth_hdr.encode_le().to_vec();
            dp.extend_from_slice(&depth_bytes);
            let cr = encode_sensor_record(SensorRecordType::Camera, ts, i * 2 + 1, 1, &cp);
            let dr = encode_sensor_record(SensorRecordType::Camera, ts, i * 2 + 2, 1, &dp);
            if conn.write_all(&cr).is_err() || conn.write_all(&dr).is_err() {
                break;
            }
            if i % 10 == 0 {
                let _ = conn.write_all(&intr_rec);
            }
            thread::sleep(Duration::from_millis(33));
        }
    });

    let mut json_lines = Vec::new();
    let mut line = String::new();
    while probe_stdout.read_line(&mut line).unwrap() > 0 {
        json_lines.push(line.trim().to_owned());
        line.clear();
    }
    let status = probe.take().wait().unwrap();
    stop_feed.store(true, Ordering::Relaxed);
    let mut err_text = String::new();
    let _ = probe_stderr.read_to_string(&mut err_text);
    drop(publisher);
    let _ = feeder.join();

    assert!(
        status.success(),
        "rate probe failed; lines={json_lines:?}; stderr={err_text:?}"
    );
    assert_eq!(json_lines.len(), 3, "expected color, depth, camera_info metrics: {json_lines:?}");
    let info: serde_json::Value = serde_json::from_str(&json_lines[2]).unwrap();
    assert_eq!(info["topic"], topics::CAMERA_INFO.wire_key);
    assert_eq!(info["late_joiner_received"], true);
    let _ = std::fs::remove_dir_all(&dir);
}
