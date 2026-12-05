#![forbid(unsafe_code)]

//! Pure protocol and state-machine contract tests covering the CTests in
//! `tests/sim/adapters/dds/` (run_plan_process_environment, truth_odom_protocol,
//! imu_protocol, gnss_protocol, measurement_protocol, sensor_record_protocol,
//! navigation_fixture_observation, and mujoco_driver_bridge_core).

use std::collections::HashMap;
use std::io::Cursor;
use std::time::{SystemTime, UNIX_EPOCH};

use lingtu_motion_core_rs::core::Limits;
use lingtu_sim_adapters::camera_record::{
    RecordHeader, FORMAT_RGB8, KIND_COLOR, KIND_INTRINSICS, MAX_PAYLOAD_BYTES, RECORD_HEADER_BYTES,
};
use lingtu_sim_adapters::dds_domain::parse_supported_dds_domain_id;
use lingtu_sim_adapters::gnss_protocol::{
    read_gnss_record, GnssReadStatus, GnssStreamValidator,
};
use lingtu_sim_adapters::imu_protocol::{
    read_imu_record, ImuReadStatus, ImuStreamValidator, IMU_ALL_FLAGS, IMU_HEADER_BYTES,
    IMU_PAYLOAD_BYTES, IMU_PROTOCOL_VERSION,
};
use lingtu_sim_adapters::lidar_types::{ImuSample, LidarPoint, OdomPrior, POINT_BYTES};
use lingtu_sim_adapters::measurement_protocol::{
    encode_measurement_payload, MeasurementModality, MeasurementStreamValidator,
    MAX_MEASUREMENT_PAYLOAD_BYTES,
};
use lingtu_sim_adapters::mujoco_driver_bridge_core::{
    BridgeConfig, BridgeLifecycle, BridgeStopCause, MujocoDriverBridgeCore, NavCommand,
};
use lingtu_sim_adapters::mujoco_driver_bridge_protocol::{
    parse_controller_line, serialize_command, serialize_fault, serialize_profile_request,
    serialize_ready, serialize_stopped, valid_producer_token, ActivateMessage, AppliedMessage,
    BridgeCommand, BridgeCommandKind, BridgeFaultCode, BridgeWalk, ControllerMessage,
    DeactivateMessage, FaultMessage, HeartbeatMessage, ProfileRequest, ReadyMessage, StopMessage,
    MAX_PRODUCER_TOKEN_BYTES, MAX_PROTOCOL_LINE_BYTES,
};
use lingtu_sim_adapters::navigation_fixture_observation::NavigationFixtureObservationState;
use lingtu_sim_adapters::run_plan_process_environment::{
    load_run_plan_process_environment_with, EndpointFiles,
};
use lingtu_sim_adapters::sensor_record_protocol::{
    accumulate_sensor_record_stats, decode_camera_payload, decode_gnss_payload, decode_imu_payload,
    decode_measurement_record, decode_odom_prior_payload, decode_point_payload,
    decode_sensor_origin, read_sensor_record, SensorRecordReadStatus, SensorRecordStats,
    SensorRecordType, SENSOR_RECORD_HEADER_BYTES,
};
use lingtu_sim_adapters::truth_odom_protocol::{
    read_truth_odometry_record, TruthOdometryReadStatus, TruthOdometryStreamValidator,
    TRUTH_ODOMETRY_ALL_FLAGS, TRUTH_ODOMETRY_HAS_LINEAR_VELOCITY, TRUTH_ODOMETRY_HEADER_BYTES,
    TRUTH_ODOMETRY_PAYLOAD_BYTES, TRUTH_ODOMETRY_PAYLOAD_DOUBLE_COUNT,
    TRUTH_ODOMETRY_PROTOCOL_VERSION,
};
use lingtu_sim_adapters::truth_status_snapshot::truth_status_snapshot;

const MS: i64 = 1_000_000;
const SEC: i64 = 1_000_000_000;

fn unique_temp_dir(prefix: &str) -> std::path::PathBuf {
    static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("{prefix}-{}-{nanos}-{n}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

// ---------------------------------------------------------------------------
// 1. run_plan_process_environment
// ---------------------------------------------------------------------------

#[test]
fn run_plan_env_contract() {
    let session = unique_temp_dir("lingtu-run-plan-env");
    let canonical_session = std::fs::canonicalize(&session).unwrap();
    let plan = canonical_session.join("plan.json");
    std::fs::write(&plan, b"{}\n").unwrap();
    let session_id = "product-0123456789abcdef0123456789abcdef";

    let env_map: HashMap<&str, String> = HashMap::from([
        ("LINGTU_RUN_PLAN", plan.to_string_lossy().into_owned()),
        ("LINGTU_PRODUCT_SESSION_ID", session_id.to_owned()),
    ]);
    let files = EndpointFiles {
        readiness_basename: "sensor.ready.json".to_owned(),
        auth_basename: "sensor.auth".to_owned(),
    };
    let identity =
        load_run_plan_process_environment_with(&files, |k| env_map.get(k).cloned()).unwrap();
    assert_eq!(identity.product_session_id, session_id);
    assert_eq!(identity.run_plan_path, plan);
    assert_eq!(identity.readiness_path, canonical_session.join("sensor.ready.json"));
    assert_eq!(identity.auth_file_name, "sensor.auth");

    for missing in ["LINGTU_RUN_PLAN", "LINGTU_PRODUCT_SESSION_ID"] {
        let mut bad = env_map.clone();
        bad.insert(missing, String::new());
        assert!(load_run_plan_process_environment_with(&files, |k| bad.get(k).cloned()).is_err());
    }
    let mut unsafe_session = env_map.clone();
    unsafe_session.insert("LINGTU_PRODUCT_SESSION_ID", "unsafe/session".to_owned());
    assert!(
        load_run_plan_process_environment_with(&files, |k| unsafe_session.get(k).cloned()).is_err()
    );

    let mut missing_plan = env_map.clone();
    missing_plan.insert(
        "LINGTU_RUN_PLAN",
        canonical_session.join("different.json").to_string_lossy().into_owned(),
    );
    assert!(
        load_run_plan_process_environment_with(&files, |k| missing_plan.get(k).cloned()).is_err()
    );

    let bad_rel = EndpointFiles {
        readiness_basename: "../sensor.ready.json".to_owned(),
        auth_basename: "sensor.auth".to_owned(),
    };
    assert!(load_run_plan_process_environment_with(&bad_rel, |k| env_map.get(k).cloned()).is_err());

    let same_name = EndpointFiles {
        readiness_basename: "sensor.ready.json".to_owned(),
        auth_basename: "sensor.ready.json".to_owned(),
    };
    assert!(
        load_run_plan_process_environment_with(&same_name, |k| env_map.get(k).cloned()).is_err()
    );

    std::fs::remove_file(&plan).unwrap();
    assert!(load_run_plan_process_environment_with(&files, |k| env_map.get(k).cloned()).is_err());
    let _ = std::fs::remove_dir_all(&session);
}

// ---------------------------------------------------------------------------
// 2. truth_odom_protocol
// ---------------------------------------------------------------------------

fn make_truth_odom_bytes() -> Vec<u8> {
    let mut values = [0.0f64; TRUTH_ODOMETRY_PAYLOAD_DOUBLE_COUNT];
    values[0] = 1.0;
    values[1] = 2.0;
    values[2] = 3.0;
    values[3] = 1.0;
    values[7] = 4.0;
    values[10] = 0.5;
    values[13] = 0.01;
    values[49] = 0.02;

    let mut out = Vec::with_capacity(
        (TRUTH_ODOMETRY_HEADER_BYTES + TRUTH_ODOMETRY_PAYLOAD_BYTES) as usize,
    );
    out.extend_from_slice(b"LTOD");
    out.extend_from_slice(&TRUTH_ODOMETRY_PROTOCOL_VERSION.to_le_bytes());
    out.extend_from_slice(&TRUTH_ODOMETRY_ALL_FLAGS.to_le_bytes());
    out.extend_from_slice(&TRUTH_ODOMETRY_HEADER_BYTES.to_le_bytes());
    out.extend_from_slice(&TRUTH_ODOMETRY_PAYLOAD_BYTES.to_le_bytes());
    let sid = b"sim-session";
    out.extend_from_slice(sid);
    out.resize(out.len() + 64 - sid.len(), 0);
    out.extend_from_slice(&7u64.to_le_bytes());
    out.extend_from_slice(&3u64.to_le_bytes());
    out.extend_from_slice(&0u64.to_le_bytes());
    out.extend_from_slice(&123_456_789u64.to_le_bytes());
    for v in values {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

#[test]
fn truth_odom_protocol_decode_and_rejections() {
    let valid = make_truth_odom_bytes();
    let rec = match read_truth_odometry_record(&mut Cursor::new(&valid)) {
        TruthOdometryReadStatus::Ok(r) => r,
        other => panic!("expected Ok, got {other:?}"),
    };
    assert_eq!(rec.model_generation, 7);
    assert_eq!(rec.reset_generation, 3);
    assert_eq!(rec.sequence, 0);
    assert_eq!(rec.timestamp_ns, 123_456_789);
    assert_eq!(rec.position_m, [1.0, 2.0, 3.0]);
    assert_eq!(rec.orientation_wxyz, [1.0, 0.0, 0.0, 0.0]);
    assert_eq!(rec.linear_velocity_mps, [4.0, 0.0, 0.0]);
    assert!(rec.has_linear_velocity && rec.has_angular_velocity);
    assert!(rec.has_pose_covariance && rec.has_twist_covariance);

    let expect_err = |bytes: Vec<u8>, needle: &str| match read_truth_odometry_record(&mut Cursor::new(&bytes)) {
        TruthOdometryReadStatus::Error(e) => assert!(e.contains(needle), "expected {needle} in {e}"),
        other => panic!("expected Error({needle}), got {other:?}"),
    };

    let mut bad_ver = valid.clone();
    bad_ver[4..6].copy_from_slice(&(TRUTH_ODOMETRY_PROTOCOL_VERSION + 1).to_le_bytes());
    expect_err(bad_ver, "version");

    let mut bad_flags = valid.clone();
    bad_flags[6..8].copy_from_slice(&(TRUTH_ODOMETRY_ALL_FLAGS | 0x10).to_le_bytes());
    expect_err(bad_flags, "flags");

    let mut bad_session = valid.clone();
    bad_session[16] = b' ';
    expect_err(bad_session, "session_id");

    let mut overlong_session = valid.clone();
    overlong_session[16..80].fill(b'a');
    expect_err(overlong_session, "session_id");

    let mut nan_pos = valid.clone();
    let p_off = TRUTH_ODOMETRY_HEADER_BYTES as usize;
    nan_pos[p_off..p_off + 8].copy_from_slice(&f64::NAN.to_le_bytes());
    expect_err(nan_pos, "finite");

    let mut zero_quat = valid.clone();
    let q_off = TRUTH_ODOMETRY_HEADER_BYTES as usize + 3 * 8;
    zero_quat[q_off..q_off + 8].copy_from_slice(&0.0f64.to_le_bytes());
    expect_err(zero_quat, "orientation");

    let mut undeclared_vel = valid.clone();
    undeclared_vel[6..8]
        .copy_from_slice(&(TRUTH_ODOMETRY_ALL_FLAGS & !TRUTH_ODOMETRY_HAS_LINEAR_VELOCITY).to_le_bytes());
    expect_err(undeclared_vel, "linear velocity");

    let mut bad_time = valid.clone();
    let unrepresentable = (i32::MAX as u64 + 1) * 1_000_000_000;
    bad_time[104..112].copy_from_slice(&unrepresentable.to_le_bytes());
    expect_err(bad_time, "IDL Time");

    let mut truncated = valid.clone();
    truncated.pop();
    expect_err(truncated, "truncated");
}

#[test]
fn truth_odom_stream_validator() {
    let first = match read_truth_odometry_record(&mut Cursor::new(make_truth_odom_bytes())) {
        TruthOdometryReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };

    let mut wrong_session = TruthOdometryStreamValidator::new("a".repeat(64));
    assert!(wrong_session.accept(&first).unwrap_err().contains("session"));

    let mut nonzero_first = first.clone();
    nonzero_first.sequence = 1;
    let mut v0 = TruthOdometryStreamValidator::new(&first.session_id);
    assert!(v0.accept(&nonzero_first).unwrap_err().contains("sequence zero"));

    let mut seq_v = TruthOdometryStreamValidator::new(&first.session_id);
    seq_v.accept(&first).unwrap();
    let mut second = first.clone();
    second.sequence = 1;
    second.timestamp_ns += 1;
    seq_v.accept(&second).unwrap();
    let mut dup = second.clone();
    dup.timestamp_ns += 1;
    assert!(seq_v.accept(&dup).unwrap_err().contains("sequence"));
    let mut third = second.clone();
    third.sequence = 2;
    third.timestamp_ns += 1;
    seq_v.accept(&third).unwrap();

    let mut ts_v = TruthOdometryStreamValidator::new(&first.session_id);
    ts_v.accept(&first).unwrap();
    let mut same_ts = first.clone();
    same_ts.sequence = 1;
    assert!(ts_v.accept(&same_ts).unwrap_err().contains("timestamp"));

    let mut gen_v = TruthOdometryStreamValidator::new(&first.session_id);
    gen_v.accept(&first).unwrap();
    let mut reset_back = first.clone();
    reset_back.reset_generation -= 1;
    assert!(gen_v.accept(&reset_back).unwrap_err().contains("reset generation"));
    let mut model_back = first.clone();
    model_back.model_generation -= 1;
    assert!(gen_v.accept(&model_back).unwrap_err().contains("model generation"));

    let mut next_reset = first.clone();
    next_reset.reset_generation += 1;
    next_reset.timestamp_ns = 0;
    gen_v.accept(&next_reset).unwrap();
    let mut bad_gen_seq = next_reset.clone();
    bad_gen_seq.model_generation += 1;
    bad_gen_seq.sequence = 1;
    assert!(gen_v.accept(&bad_gen_seq).unwrap_err().contains("sequence zero"));
}

// ---------------------------------------------------------------------------
// 3. imu_protocol
// ---------------------------------------------------------------------------

fn make_imu_bytes(model: u64, reset: u64, seq: u64, time: u64, sid: &str) -> Vec<u8> {
    let mut out = Vec::with_capacity((IMU_HEADER_BYTES + IMU_PAYLOAD_BYTES) as usize);
    out.extend_from_slice(b"LTIM");
    out.extend_from_slice(&IMU_PROTOCOL_VERSION.to_le_bytes());
    out.extend_from_slice(&IMU_ALL_FLAGS.to_le_bytes());
    out.extend_from_slice(&IMU_HEADER_BYTES.to_le_bytes());
    out.extend_from_slice(&IMU_PAYLOAD_BYTES.to_le_bytes());
    out.extend_from_slice(sid.as_bytes());
    out.resize(out.len() + 64 - sid.len(), 0);
    out.extend_from_slice(&model.to_le_bytes());
    out.extend_from_slice(&reset.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&time.to_le_bytes());
    let frame = b"thunder_01/imu";
    out.extend_from_slice(frame);
    out.resize(out.len() + 64 - frame.len(), 0);
    for v in [1.0f64, 0.1, 0.2, 0.3, 0.01, 0.02, 0.03, 1.0, 2.0, 9.81] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out
}

#[test]
fn imu_protocol_and_validator() {
    let bytes = make_imu_bytes(2, 3, 0, 4_000_000, "sim-session");
    let rec = match read_imu_record(&mut Cursor::new(&bytes)) {
        ImuReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(rec.frame_id, "thunder_01/imu");
    assert_eq!(rec.orientation_wxyz[0], 1.0);
    assert_eq!(rec.angular_velocity_rps[2], 0.03);
    assert_eq!(rec.linear_acceleration_mps2[2], 9.81);

    let mut bad_units = bytes.clone();
    bad_units[6] = 0;
    assert!(matches!(
        read_imu_record(&mut Cursor::new(&bad_units)),
        ImuReadStatus::Error(_)
    ));

    let overlong = make_imu_bytes(2, 3, 0, 4_000_000, &"a".repeat(64));
    assert!(matches!(
        read_imu_record(&mut Cursor::new(&overlong)),
        ImuReadStatus::Error(_)
    ));

    let mut validator = ImuStreamValidator::new("sim-session");
    validator.accept(&rec).unwrap();
    let rec2 = match read_imu_record(&mut Cursor::new(make_imu_bytes(
        2,
        4,
        0,
        8_000_000,
        "sim-session",
    ))) {
        ImuReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    validator.accept(&rec2).unwrap();
    let bad_gen = match read_imu_record(&mut Cursor::new(make_imu_bytes(
        2,
        5,
        1,
        10_000_000,
        "sim-session",
    ))) {
        ImuReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert!(validator.accept(&bad_gen).is_err());
}

// ---------------------------------------------------------------------------
// 4. gnss_protocol
// ---------------------------------------------------------------------------

fn make_gnss_bytes(fix: bool) -> Vec<u8> {
    let mut out = Vec::with_capacity(300);
    out.extend_from_slice(b"LTGN");
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&7u16.to_le_bytes());
    out.extend_from_slice(&176u32.to_le_bytes());
    out.extend_from_slice(&124u32.to_le_bytes());
    out.extend_from_slice(b"sim-session");
    out.resize(out.len() + 64 - 11, 0);
    out.extend_from_slice(&2u64.to_le_bytes());
    out.extend_from_slice(&3u64.to_le_bytes());
    out.extend_from_slice(&0u64.to_le_bytes());
    out.extend_from_slice(&1_234_567_890u64.to_le_bytes());
    out.extend_from_slice(b"robot/gnss");
    out.resize(out.len() + 64 - 10, 0);
    out.extend_from_slice(&(if fix { 8u32 } else { 0u32 }).to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    let nan = f64::NAN;
    let values = [
        if fix { 31.2 } else { nan },
        if fix { 121.4 } else { nan },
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
    for v in values {
        out.extend_from_slice(&v.to_le_bytes());
    }
    assert_eq!(out.len(), 300);
    out
}

#[test]
fn gnss_protocol_and_validator() {
    let good = make_gnss_bytes(true);
    let r = match read_gnss_record(&mut Cursor::new(&good)) {
        GnssReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(r.session_id, "sim-session");
    assert_eq!(r.frame_id, "robot/gnss");
    assert_eq!(r.timestamp_ns, 1_234_567_890);
    assert_eq!(r.fix_type, 8);
    assert_eq!(r.latitude, 31.2);
    assert_eq!(r.longitude, 121.4);
    assert_eq!(r.altitude, 15.0);
    assert_eq!(r.position_covariance[4], 2.0);
    assert!(r.hdop.is_nan());

    let nofix = match read_gnss_record(&mut Cursor::new(make_gnss_bytes(false))) {
        GnssReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(nofix.fix_type, 0);
    assert!(nofix.latitude.is_nan() && nofix.position_covariance[8].is_nan());

    assert_eq!(
        read_gnss_record(&mut Cursor::new(Vec::<u8>::new())),
        GnssReadStatus::Eof
    );

    let mut concat = good.clone();
    concat.extend_from_slice(&make_gnss_bytes(false));
    let mut cur = Cursor::new(&concat);
    assert!(matches!(read_gnss_record(&mut cur), GnssReadStatus::Ok(_)));
    assert!(matches!(read_gnss_record(&mut cur), GnssReadStatus::Ok(_)));
    assert_eq!(read_gnss_record(&mut cur), GnssReadStatus::Eof);

    let reject = |b: Vec<u8>| {
        assert!(matches!(
            read_gnss_record(&mut Cursor::new(&b)),
            GnssReadStatus::Error(_)
        ));
    };

    for size in [1usize, 175, 176, 299] {
        reject(good[..size].to_vec());
    }
    for at in [0usize, 4, 6, 8, 12] {
        let mut bad = good.clone();
        bad[at] = bad[at].wrapping_add(1);
        reject(bad);
    }
    for at in [16usize, 112] {
        for mutate in [
            Box::new(|b: &mut Vec<u8>| b[at] = 0) as Box<dyn Fn(&mut Vec<u8>)>,
            Box::new(|b: &mut Vec<u8>| b[at + 63] = b'x'),
            Box::new(|b: &mut Vec<u8>| b[at..at + 64].fill(b'a')),
            Box::new(|b: &mut Vec<u8>| b[at] = 0x80),
            Box::new(|b: &mut Vec<u8>| b[at] = b' '),
        ] {
            let mut bad = good.clone();
            mutate(&mut bad);
            reject(bad);
        }
    }
    let mut bad_sid = good.clone();
    bad_sid[16] = b'-';
    reject(bad_sid);

    let mut bad_time = good.clone();
    bad_time[104..112].copy_from_slice(&u64::MAX.to_le_bytes());
    reject(bad_time);

    for fix in [1u32, 4, 9, u32::MAX] {
        let mut bad = good.clone();
        bad[176..180].copy_from_slice(&fix.to_le_bytes());
        reject(bad);
    }
    for at in [180usize, 184] {
        let mut bad = good.clone();
        bad[at..at + 4].copy_from_slice(&1u32.to_le_bytes());
        reject(bad);
    }
    for at in [284usize, 292] {
        let mut bad = good.clone();
        bad[at..at + 8].copy_from_slice(&0.0f64.to_le_bytes());
        reject(bad);
    }
    for at in [188usize, 196, 204, 212] {
        let mut b1 = good.clone();
        b1[at..at + 8].copy_from_slice(&f64::INFINITY.to_le_bytes());
        reject(b1);
        let mut b2 = good.clone();
        b2[at..at + 8].copy_from_slice(&f64::NAN.to_le_bytes());
        reject(b2);
        let mut b3 = make_gnss_bytes(false);
        b3[at..at + 8].copy_from_slice(&0.0f64.to_le_bytes());
        reject(b3);
    }

    let mut bad_lat = good.clone();
    bad_lat[188..196].copy_from_slice(&90.01f64.to_le_bytes());
    reject(bad_lat);
    let mut bad_lon = good.clone();
    bad_lon[196..204].copy_from_slice(&(-180.01f64).to_le_bytes());
    reject(bad_lon);
    let mut neg_cov = good.clone();
    neg_cov[212..220].copy_from_slice(&(-1.0f64).to_le_bytes());
    reject(neg_cov);
    let mut asym = good.clone();
    asym[220..228].copy_from_slice(&1.0f64.to_le_bytes());
    reject(asym);
    let mut indef = good.clone();
    indef[220..228].copy_from_slice(&2.0f64.to_le_bytes());
    indef[236..244].copy_from_slice(&2.0f64.to_le_bytes());
    reject(indef);
    let mut neg_off = good.clone();
    for at in [220usize, 228, 236, 252, 260, 268] {
        neg_off[at..at + 8].copy_from_slice(&(-1.5f64).to_le_bytes());
    }
    reject(neg_off);

    let mut edge = good.clone();
    edge[188..196].copy_from_slice(&(-90.0f64).to_le_bytes());
    edge[196..204].copy_from_slice(&180.0f64.to_le_bytes());
    assert!(matches!(
        read_gnss_record(&mut Cursor::new(&edge)),
        GnssReadStatus::Ok(_)
    ));

    let mut r = r;
    let mut validator = GnssStreamValidator::new("sim-session");
    let mut bad = r.clone();
    bad.sequence = 1;
    assert!(validator.accept(&bad).is_err());
    bad = r.clone();
    bad.session_id = "wrong".to_owned();
    assert!(validator.accept(&bad).is_err());
    validator.accept(&r).unwrap();
    assert!(validator.accept(&r).is_err());
    bad = r.clone();
    bad.sequence += 1;
    assert!(validator.accept(&bad).is_err());
    bad = r.clone();
    bad.timestamp_ns += 1;
    assert!(validator.accept(&bad).is_err());
    bad = r.clone();
    bad.sequence += 1;
    bad.timestamp_ns -= 1;
    assert!(validator.accept(&bad).is_err());
    r.sequence += 1;
    r.timestamp_ns += 1;
    bad = r.clone();
    bad.frame_id = "other".to_owned();
    assert!(validator.accept(&bad).is_err());
    validator.accept(&r).unwrap();
    bad = r.clone();
    bad.reset_generation -= 1;
    assert!(validator.accept(&bad).is_err());
    bad = r.clone();
    bad.model_generation -= 1;
    bad.reset_generation += 1;
    assert!(validator.accept(&bad).is_err());
    bad = r.clone();
    bad.reset_generation += 1;
    assert!(validator.accept(&bad).is_err());
    r.reset_generation += 1;
    r.sequence = 0;
    r.timestamp_ns = 0;
    validator.accept(&r).unwrap();
    r.model_generation += 1;
    r.reset_generation = 0;
    validator.accept(&r).unwrap();
}

// ---------------------------------------------------------------------------
// 5. measurement_protocol + LTU1 type 9
// ---------------------------------------------------------------------------

const META_UTF8: &str = "{\"units\":\"K\",\"note\":\"\u{6e29}\u{5ea6}\"}";

fn make_ltm1(modality: u16, voltage: bool) -> Vec<u8> {
    let ids = ["product", "source", "robot", "sensor", "robot/sensor"];
    let header_bytes: u32 = 76 + ids.iter().map(|s| s.len() as u32).sum::<u32>();
    let mut out = Vec::new();
    out.extend_from_slice(b"LTM1");
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&modality.to_le_bytes());
    out.extend_from_slice(&header_bytes.to_le_bytes());
    out.extend_from_slice(&(META_UTF8.len() as u32).to_le_bytes());
    out.extend_from_slice(&1u32.to_le_bytes());
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&(if modality == 2 { 48_000u32 } else { 0u32 }).to_le_bytes());
    out.extend_from_slice(&(if voltage { 1u32 } else { 0u32 }).to_le_bytes());
    out.extend_from_slice(&7u64.to_le_bytes());
    out.extend_from_slice(&3u64.to_le_bytes());
    out.extend_from_slice(&0u64.to_le_bytes());
    out.extend_from_slice(&1_234_567_890u64.to_le_bytes());
    for id in ids {
        out.extend_from_slice(&(id.len() as u16).to_le_bytes());
    }
    out.extend_from_slice(&0u16.to_le_bytes());
    for id in ids {
        out.extend_from_slice(id.as_bytes());
    }
    out.extend_from_slice(META_UTF8.as_bytes());
    if modality == 3 {
        out.extend_from_slice(&42u32.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
    } else {
        out.extend_from_slice(&321.5f32.to_le_bytes());
        out.extend_from_slice(&f32::NAN.to_le_bytes());
    }
    out.push(1);
    out.push(0);
    if modality == 3 {
        out.extend_from_slice(&99u32.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
    } else if voltage {
        out.extend_from_slice(&0.5f32.to_le_bytes());
        out.extend_from_slice(&f32::NAN.to_le_bytes());
    }
    out
}

fn make_ltu1_raw(record_type: u8, ts_ns: u64, seq: u32, count: u32, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(SENSOR_RECORD_HEADER_BYTES + payload.len());
    out.extend_from_slice(b"LTU1");
    out.push(record_type);
    out.extend_from_slice(&[0u8; 3]);
    out.extend_from_slice(&ts_ns.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&(payload.len() as u32).to_le_bytes());
    out.extend_from_slice(payload);
    out
}

fn make_ltm1_envelope(payload: &[u8]) -> Vec<u8> {
    make_ltu1_raw(9, 1_234_567_890, 0, 2, payload)
}

#[test]
fn measurement_protocol_roundtrip_and_rejections() {
    let payload = make_ltm1(1, false);
    let rec = match read_sensor_record(&mut Cursor::new(make_ltm1_envelope(&payload))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(rec.payload, payload);

    for modality in [1u16, 2, 3] {
        let p = make_ltm1(modality, modality == 2);
        let srec = match read_sensor_record(&mut Cursor::new(make_ltm1_envelope(&p))) {
            SensorRecordReadStatus::Ok(r) => r,
            other => panic!("{other:?}"),
        };
        let r = decode_measurement_record(&srec).unwrap();
        assert_eq!(r.product_session_id, "product");
        assert_eq!(r.session_id, "source");
        assert_eq!(r.instance_id, "robot");
        assert_eq!(r.sensor_id, "sensor");
        assert_eq!(r.frame_id, "robot/sensor");
        assert_eq!(r.model_generation, 7);
        assert_eq!(r.reset_generation, 3);
        assert_eq!(r.sequence, 0);
        assert_eq!(r.sim_time_ns, 1_234_567_890);
        assert_eq!((r.rows, r.columns), (1, 2));
        assert_eq!(r.metadata_json, META_UTF8);
        assert_eq!(r.valid_mask, vec![1, 0]);
        if modality == 3 {
            assert_eq!(r.class_ids, vec![42, 0]);
            assert_eq!(r.instance_ids, vec![99, 0]);
        } else {
            assert_eq!(r.primary.len(), 2);
            assert_eq!(r.primary[0], 321.5);
            assert!(r.primary[1].is_nan());
            if modality == 2 {
                assert_eq!(r.sample_rate_hz, 48_000);
                assert_eq!(r.voltage_v[0], 0.5);
                assert!(r.voltage_v[1].is_nan());
            }
        }
        // Encode/decode roundtrip.
        let encoded = encode_measurement_payload(&r).unwrap();
        let re_rec = match read_sensor_record(&mut Cursor::new(make_ltm1_envelope(&encoded))) {
            SensorRecordReadStatus::Ok(x) => x,
            other => panic!("{other:?}"),
        };
        let decoded2 = decode_measurement_record(&re_rec).unwrap();
        assert_eq!(decoded2.modality, r.modality);
        assert_eq!(decoded2.metadata_json, r.metadata_json);
    }

    let reject = |wire: Vec<u8>| {
        assert!(matches!(
            read_sensor_record(&mut Cursor::new(&wire)),
            SensorRecordReadStatus::Error(_)
        ));
    };

    for (off, sz) in [(8usize, 8usize), (16, 4), (20, 4)] {
        let mut wire = make_ltm1_envelope(&make_ltm1(1, false));
        if sz == 8 {
            wire[off..off + 8].copy_from_slice(&99u64.to_le_bytes());
        } else {
            wire[off..off + 4].copy_from_slice(&99u32.to_le_bytes());
        }
        reject(wire);
    }

    for (off, val, sz) in [
        (4usize, 2u64, 2usize),
        (6, 0, 2),
        (8, 76, 4),
        (12, 0, 4),
        (12, 1_048_577, 4),
        (16, 0, 4),
        (20, 0, 4),
        (16, 0xffff_ffff, 4),
        (24, 1, 4),
        (28, 1, 4),
        (48, 0x1_0000_0000, 8),
        (56, 2_147_483_648_000_000_000, 8),
        (64, 0, 2),
        (64, 256, 2),
        (74, 1, 2),
    ] {
        let mut p = make_ltm1(1, false);
        match sz {
            2 => p[off..off + 2].copy_from_slice(&(val as u16).to_le_bytes()),
            4 => p[off..off + 4].copy_from_slice(&(val as u32).to_le_bytes()),
            8 => p[off..off + 8].copy_from_slice(&val.to_le_bytes()),
            _ => unreachable!(),
        }
        reject(make_ltm1_envelope(&p));
    }

    for (idx, byte) in [(0, b'X'), (76, b' '), (76, 0), (76, 0xff), (112, 0xff), (112, 0)] {
        let mut p = make_ltm1(1, false);
        p[idx] = byte;
        reject(make_ltm1_envelope(&p));
    }
    let mut short_p = make_ltm1(1, false);
    short_p.pop();
    reject(make_ltm1_envelope(&short_p));
    let mut long_p = make_ltm1(1, false);
    long_p.push(b'x');
    reject(make_ltm1_envelope(&long_p));

    let mut bad_mask = make_ltm1(1, false);
    let len = bad_mask.len();
    bad_mask[len - 2] = 2;
    reject(make_ltm1_envelope(&bad_mask));

    let mut invalid_non_nan = make_ltm1(1, false);
    let len = invalid_non_nan.len();
    invalid_non_nan[len - 6..len - 2].copy_from_slice(&0u32.to_le_bytes());
    reject(make_ltm1_envelope(&invalid_non_nan));

    let mut inf_primary = make_ltm1(1, false);
    let len = inf_primary.len();
    inf_primary[len - 10..len - 6].copy_from_slice(&0x7f80_0000u32.to_le_bytes());
    reject(make_ltm1_envelope(&inf_primary));

    let mut non_pos_thermal = make_ltm1(1, false);
    let len = non_pos_thermal.len();
    non_pos_thermal[len - 10..len - 6].copy_from_slice(&0u32.to_le_bytes());
    reject(make_ltm1_envelope(&non_pos_thermal));

    let mut bad_volt_invalid = make_ltm1(2, true);
    let len = bad_volt_invalid.len();
    bad_volt_invalid[len - 4..len].copy_from_slice(&0u32.to_le_bytes());
    reject(make_ltm1_envelope(&bad_volt_invalid));

    let mut zero_rate = make_ltm1(2, false);
    zero_rate[24..28].copy_from_slice(&0u32.to_le_bytes());
    reject(make_ltm1_envelope(&zero_rate));

    let mut bad_acoustic_flags = make_ltm1(2, false);
    bad_acoustic_flags[28..32].copy_from_slice(&2u32.to_le_bytes());
    reject(make_ltm1_envelope(&bad_acoustic_flags));

    for v in [0u32, 0x8000_0000, 0xffff_ffff] {
        let mut p1 = make_ltm1(3, false);
        let len = p1.len();
        p1[len - 18..len - 14].copy_from_slice(&v.to_le_bytes());
        reject(make_ltm1_envelope(&p1));
        let mut p2 = make_ltm1(3, false);
        let len = p2.len();
        p2[len - 8..len - 4].copy_from_slice(&v.to_le_bytes());
        reject(make_ltm1_envelope(&p2));
    }
    let mut bad_sem_invalid = make_ltm1(3, false);
    let len = bad_sem_invalid.len();
    bad_sem_invalid[len - 4..len].copy_from_slice(&1u32.to_le_bytes());
    reject(make_ltm1_envelope(&bad_sem_invalid));

    let mut boundary_p = make_ltm1(3, false);
    let len = boundary_p.len();
    boundary_p[len - 18..len - 14].copy_from_slice(&0x7fff_ffffu32.to_le_bytes());
    boundary_p[len - 8..len - 4].copy_from_slice(&0x7fff_ffffu32.to_le_bytes());
    let brec = match read_sensor_record(&mut Cursor::new(make_ltm1_envelope(&boundary_p))) {
        SensorRecordReadStatus::Ok(x) => x,
        other => panic!("{other:?}"),
    };
    let bval = decode_measurement_record(&brec).unwrap();
    assert_eq!(bval.class_ids[0], 0x7fff_ffff);
    assert_eq!(bval.instance_ids[0], 0x7fff_ffff);

    let mut over_cap = make_ltm1_envelope(&make_ltm1(1, false));
    over_cap[24..28].copy_from_slice(&(MAX_MEASUREMENT_PAYLOAD_BYTES + 1).to_le_bytes());
    reject(over_cap);

    let ac_no_v = match read_sensor_record(&mut Cursor::new(make_ltm1_envelope(&make_ltm1(2, false))))
    {
        SensorRecordReadStatus::Ok(x) => decode_measurement_record(&x).unwrap(),
        other => panic!("{other:?}"),
    };
    assert!(ac_no_v.voltage_v.is_empty());
}

#[test]
fn measurement_stream_validator() {
    let mut r = match read_sensor_record(&mut Cursor::new(make_ltm1_envelope(&make_ltm1(1, false)))) {
        SensorRecordReadStatus::Ok(x) => decode_measurement_record(&x).unwrap(),
        other => panic!("{other:?}"),
    };
    let mut v = MeasurementStreamValidator::new("product", "source");
    v.accept(&r).unwrap();
    let mut other = r.clone();
    other.sensor_id = "second".to_owned();
    other.sequence = 57;
    other.sim_time_ns = 2;
    v.accept(&other).unwrap();
    assert!(v.accept(&r).is_err());

    r.sequence = 2;
    r.sim_time_ns += 10;
    v.accept(&r).unwrap();

    let mut bad_time = r.clone();
    bad_time.sequence = 3;
    bad_time.sim_time_ns = 1;
    assert!(v.accept(&bad_time).is_err());

    for field in 0..6 {
        let mut bad = r.clone();
        bad.sequence += 1;
        bad.sim_time_ns += 1;
        match field {
            0 => bad.product_session_id = "wrong".to_owned(),
            1 => bad.session_id = "wrong".to_owned(),
            2 => bad.instance_id = "wrong".to_owned(),
            3 => bad.frame_id = "wrong".to_owned(),
            4 => bad.model_generation -= 1,
            5 => bad.reset_generation -= 1,
            _ => unreachable!(),
        }
        assert!(v.accept(&bad).is_err());
    }
    r.reset_generation += 1;
    r.sequence = 0;
    r.sim_time_ns = 0;
    v.accept(&r).unwrap();
    r.reset_generation -= 1;
    r.sequence = 100;
    r.sim_time_ns = 100;
    assert!(v.accept(&r).is_err());
    r.model_generation += 1;
    r.reset_generation = 0;
    r.sequence = 0;
    r.sim_time_ns = 0;
    v.accept(&r).unwrap();

    let mut unbound = MeasurementStreamValidator::new("", "");
    assert!(unbound.accept(&r).is_err());

    let mut acoustic =
        match read_sensor_record(&mut Cursor::new(make_ltm1_envelope(&make_ltm1(2, false)))) {
            SensorRecordReadStatus::Ok(x) => decode_measurement_record(&x).unwrap(),
            other => panic!("{other:?}"),
        };
    acoustic.sensor_id = "microphone".to_owned();
    v.accept(&acoustic).unwrap();
    acoustic.sequence += 1;
    acoustic.sim_time_ns += 1;
    assert!(v.accept(&acoustic).is_err());
    acoustic.sim_time_ns = 1_234_567_890 + 41_667;
    v.accept(&acoustic).unwrap();
    assert_eq!(acoustic.modality, MeasurementModality::Acoustic);
}

// ---------------------------------------------------------------------------
// 6. sensor_record_protocol + dds_domain
// ---------------------------------------------------------------------------

#[test]
fn sensor_record_protocol_types_and_domain() {
    // Type 7: registered cloud with origin.
    let origin = [4.3f64, -2.0, 0.6];
    let pt = LidarPoint {
        x: 1.0,
        y: 2.0,
        z: 0.3,
        intensity: 4.0,
        offset_time_ns: 500,
        tag: 6,
        line: 7,
        flags: 0,
    };
    let mut payload7 = Vec::new();
    for v in origin {
        payload7.extend_from_slice(&v.to_le_bytes());
    }
    payload7.extend_from_slice(&pt.encode_le());
    let rec7 = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(7, 12, 3, 1, &payload7))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(decode_sensor_origin(&rec7).unwrap(), Some(origin));
    let pts = decode_point_payload(&rec7).unwrap();
    assert_eq!(pts.len(), 1);
    assert_eq!(pts[0].x, 1.0);
    assert_eq!(pts[0].z, 0.3);

    // Type 8: GNSS envelope + disagreement rejection.
    let inner_gnss = make_gnss_bytes(false);
    let rec8 = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(
        8,
        1_234_567_890,
        0,
        1,
        &inner_gnss,
    ))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(rec8.payload, inner_gnss);
    let gnss = decode_gnss_payload(&rec8).unwrap();
    assert_eq!(gnss.session_id, "sim-session");
    assert_eq!(gnss.sequence, 0);
    assert_eq!(gnss.timestamp_ns, 1_234_567_890);
    assert_eq!(gnss.fix_type, 0);
    let mut stats = SensorRecordStats::default();
    accumulate_sensor_record_stats(&rec8, &mut stats);
    assert_eq!((stats.gnss, stats.bytes), (1, 328));

    let mut bad_gnss_magic = inner_gnss.clone();
    bad_gnss_magic[0] = b'X';
    let mut bad_gnss_fix = inner_gnss.clone();
    bad_gnss_fix[176] = 4;
    let mut large_seq = inner_gnss.clone();
    large_seq[100] = 1; // 2^32 must not truncate to outer 0.
    let mut extra_gnss = inner_gnss.clone();
    extra_gnss.push(b'x');
    for bad in [
        make_ltu1_raw(8, 1_234_567_891, 0, 1, &inner_gnss),
        make_ltu1_raw(8, 1_234_567_890, 1, 1, &inner_gnss),
        make_ltu1_raw(8, 1_234_567_890, 0, 2, &inner_gnss),
        make_ltu1_raw(8, 1_234_567_890, 0, 1, &inner_gnss[..299]),
        make_ltu1_raw(8, 1_234_567_890, 0, 1, &extra_gnss),
        make_ltu1_raw(8, 1_234_567_890, 0, 1, &bad_gnss_magic),
        make_ltu1_raw(8, 1_234_567_890, 0, 1, &bad_gnss_fix),
        make_ltu1_raw(8, 1_234_567_890, 0, 1, &large_seq),
    ] {
        assert!(matches!(
            read_sensor_record(&mut Cursor::new(&bad)),
            SensorRecordReadStatus::Error(_)
        ));
    }

    // Type 1: Cloud.
    let rec1 = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(
        1,
        123,
        9,
        1,
        &pt.encode_le(),
    ))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(rec1.header.record_type, SensorRecordType::Cloud);
    let pts1 = decode_point_payload(&rec1).unwrap();
    assert_eq!(pts1[0].offset_time_ns, 500);
    assert_eq!((pts1[0].tag, pts1[0].line), (6, 7));

    // Type 2: IMU.
    let imu = ImuSample {
        gyro_x: 0.1,
        acc_z: 0.9,
        ..Default::default()
    };
    let rec2 = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(
        2,
        200,
        1,
        1,
        &imu.encode_le(),
    ))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    let dec_imu = decode_imu_payload(&rec2).unwrap();
    assert_eq!((dec_imu.gyro_x, dec_imu.acc_z), (0.1, 0.9));

    // Type 3: OdomPrior (112B and legacy 88B).
    let mut prior = OdomPrior {
        x: 1.0,
        qw: 1.0,
        has_velocity: 1,
        has_angular_velocity: 1,
        wx: 0.1,
        wy: -0.2,
        wz: 0.3,
        ..Default::default()
    };
    let prior_bytes = prior.encode_le();
    let rec3 = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(
        3,
        300,
        2,
        1,
        &prior_bytes,
    ))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    let dec_prior = decode_odom_prior_payload(&rec3).unwrap();
    assert_eq!(dec_prior.x, 1.0);
    assert_eq!(dec_prior.qw, 1.0);
    assert_eq!(dec_prior.has_angular_velocity, 1);
    assert_eq!((dec_prior.wx, dec_prior.wy, dec_prior.wz), (0.1, -0.2, 0.3));

    let rec3_legacy = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(
        3,
        300,
        2,
        1,
        &prior_bytes[..88],
    ))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    let legacy = decode_odom_prior_payload(&rec3_legacy).unwrap();
    assert_eq!((legacy.x, legacy.has_angular_velocity, legacy.wz), (1.0, 0, 0.0));

    prior.wz = f64::NAN;
    let mut bad_rec3 = rec3;
    bad_rec3.payload = prior.encode_le().to_vec();
    assert!(decode_odom_prior_payload(&bad_rec3).is_err());

    // Type 5: Camera (valid intrinsics + malformed color).
    let mut cam = RecordHeader::new(KIND_INTRINSICS);
    cam.width = 640;
    cam.height = 480;
    cam.timestamp_s = 2.0;
    cam.fx = 500.0;
    cam.fy = 501.0;
    cam.cx = 320.0;
    cam.cy = 240.0;
    let rec5 = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(
        5,
        2_000_000_000,
        3,
        1,
        &cam.encode_le(),
    ))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    let dec_cam = decode_camera_payload(&rec5).unwrap();
    assert_eq!(dec_cam.header.kind, KIND_INTRINSICS);
    assert_eq!(dec_cam.header.fx, 500.0);
    assert!(dec_cam.payload.is_empty());

    let mut color_hdr = RecordHeader::new(KIND_COLOR);
    color_hdr.width = 1;
    color_hdr.height = 1;
    color_hdr.channels = 3;
    color_hdr.format = FORMAT_RGB8;
    color_hdr.timestamp_s = 1.0;
    color_hdr.payload_size = 3;
    let mut color_payload = color_hdr.encode_le().to_vec();
    color_payload.extend_from_slice(&[1, 2, 3]);
    assert!(matches!(
        read_sensor_record(&mut Cursor::new(make_ltu1_raw(
            5,
            1_000_000_000,
            1,
            2,
            &color_payload
        ))),
        SensorRecordReadStatus::Error(_)
    ));
    color_payload.pop();
    assert!(matches!(
        read_sensor_record(&mut Cursor::new(make_ltu1_raw(
            5,
            1_000_000_000,
            1,
            1,
            &color_payload
        ))),
        SensorRecordReadStatus::Error(_)
    ));
    let mut over_cam = make_ltu1_raw(5, 1_000_000_000, 1, 1, &color_payload);
    let too_big = RECORD_HEADER_BYTES as u32 + MAX_PAYLOAD_BYTES + 1;
    over_cam[24..28].copy_from_slice(&too_big.to_le_bytes());
    assert!(matches!(
        read_sensor_record(&mut Cursor::new(&over_cam)),
        SensorRecordReadStatus::Error(_)
    ));

    // Type 6: SimulationClock.
    let rec6 = match read_sensor_record(&mut Cursor::new(make_ltu1_raw(6, 0, 4, 1, &[]))) {
        SensorRecordReadStatus::Ok(r) => r,
        other => panic!("{other:?}"),
    };
    assert_eq!(rec6.header.record_type, SensorRecordType::SimulationClock);
    let mut clk_stats = SensorRecordStats::default();
    accumulate_sensor_record_stats(&rec6, &mut clk_stats);
    assert_eq!(clk_stats.simulation_clocks, 1);
    assert_eq!(clk_stats.bytes, SENSOR_RECORD_HEADER_BYTES as u64);

    // Clean EOF & malformed records.
    assert_eq!(
        read_sensor_record(&mut Cursor::new(Vec::<u8>::new())),
        SensorRecordReadStatus::Eof
    );
    let mut bad_magic = make_ltu1_raw(1, 1, 1, 0, &[]);
    bad_magic[0] = b'B';
    match read_sensor_record(&mut Cursor::new(&bad_magic)) {
        SensorRecordReadStatus::Error(e) => assert!(e.contains("bad LTU1 magic")),
        other => panic!("{other:?}"),
    }
    match read_sensor_record(&mut Cursor::new(make_ltu1_raw(
        1,
        1,
        1,
        1,
        &vec![0u8; POINT_BYTES - 1],
    ))) {
        SensorRecordReadStatus::Error(e) => assert!(e.contains("payload size mismatch")),
        other => panic!("{other:?}"),
    }
    match read_sensor_record(&mut Cursor::new(make_ltu1_raw(99, 1, 1, 0, &[]))) {
        SensorRecordReadStatus::Error(e) => assert!(e.contains("unknown")),
        other => panic!("{other:?}"),
    }
    assert!(matches!(
        read_sensor_record(&mut Cursor::new(make_ltu1_raw(6, 1, 1, 2, &[]))),
        SensorRecordReadStatus::Error(_)
    ));
    assert!(matches!(
        read_sensor_record(&mut Cursor::new(make_ltu1_raw(6, 1, 1, 1, b"x"))),
        SensorRecordReadStatus::Error(_)
    ));
    let over_i32_sec = (i32::MAX as u64 + 1) * 1_000_000_000;
    assert!(matches!(
        read_sensor_record(&mut Cursor::new(make_ltu1_raw(6, over_i32_sec, 1, 1, &[]))),
        SensorRecordReadStatus::Error(_)
    ));
    let mut trunc = make_ltu1_raw(2, 1, 1, 1, &vec![0u8; 24]);
    trunc.pop();
    match read_sensor_record(&mut Cursor::new(&trunc)) {
        SensorRecordReadStatus::Error(e) => assert!(e.contains("truncated")),
        other => panic!("{other:?}"),
    }

    // Supported DDS domain range.
    assert_eq!(parse_supported_dds_domain_id("0").unwrap(), 0);
    assert_eq!(parse_supported_dds_domain_id("232").unwrap(), 232);
    for invalid in ["-1", "233", "42junk", ""] {
        assert!(parse_supported_dds_domain_id(invalid).is_err());
    }
}

// ---------------------------------------------------------------------------
// 7. navigation_fixture_observation + truth_status_snapshot
// ---------------------------------------------------------------------------

#[test]
fn navigation_fixture_and_truth_snapshot() {
    let make_pose = |x: f64| OdomPrior {
        x,
        y: 2.0,
        z: 0.4,
        qw: 1.0,
        ..Default::default()
    };

    for yaw in [0.0, std::f64::consts::FRAC_PI_2, std::f64::consts::PI, -std::f64::consts::FRAC_PI_2] {
        let mut truth = make_pose(1.0);
        truth.qz = (yaw / 2.0).sin();
        truth.qw = (yaw / 2.0).cos();
        truth.vx = 0.75 * yaw.cos() - 0.2 * yaw.sin();
        truth.vy = 0.75 * yaw.sin() + 0.2 * yaw.cos();
        truth.vz = 0.1;
        truth.has_velocity = 1;
        truth.has_angular_velocity = 1;
        truth.wx = 0.125;
        truth.wy = -0.25;
        truth.wz = 0.5;
        let vel = NavigationFixtureObservationState::body_velocity(&truth);
        assert!((vel[0] - 0.75).abs() < 1e-9);
        assert!((vel[1] - 0.2).abs() < 1e-9);
        assert!((vel[2] - 0.1).abs() < 1e-9);
        let snap = truth_status_snapshot(1_700_000_000_125_000_000, &truth, "product-test", 7, 3);
        assert!(snap.contains("\"backend\":\"mujoco_truth\""));
        assert!(snap.contains("\"frame_id\":\"map\""));
        assert!(snap.contains("\"x\":1,\"y\":2,\"z\":0.4"));
        assert!(snap.contains("\"wx\":0.125,\"wy\":-0.25,\"wz\":0.5"));
    }

    let mut state = NavigationFixtureObservationState::new();
    assert!(state.match_scan(10).is_err());
    assert!(state.record_pose(10, make_pose(1.0)).unwrap());
    assert!(state.match_scan(11).is_err());
    let first = state.match_scan(10).unwrap();
    assert_eq!((first.sequence, first.reset_epoch, first.timestamp_ns), (1, 10, 10));
    assert_eq!(first.pose.x, 1.0);

    assert!(state.record_pose(20, make_pose(3.0)).unwrap());
    let second = state.match_scan(20).unwrap();
    assert_eq!((second.sequence, second.reset_epoch), (2, first.reset_epoch));
    assert_eq!(second.pose.x, 3.0);

    assert!(state.record_pose(40, make_pose(4.0)).unwrap());
    assert!(!state.record_pose(25, make_pose(2.5)).unwrap());
    let late = state.match_scan(25).unwrap();
    assert_eq!(late.pose.x, 2.5);
    assert!(!state.record_pose(40, make_pose(4.0)).unwrap());
    assert!(state.record_pose(41, make_pose(4.1)).unwrap());

    let mut invalid = make_pose(1.0);
    invalid.qw = f64::NAN;
    assert!(state.record_pose(30, invalid).is_err());
    assert!(state.match_scan(30).is_err());
}

// ---------------------------------------------------------------------------
// 8. mujoco_driver_bridge_core + mujoco_driver_bridge_protocol
// ---------------------------------------------------------------------------

const BRIDGE_BOOT: &str = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
const CTRL_BOOT: &str = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
const WRONG_BOOT: &str = "cccccccccccccccccccccccccccccccc";
const PRODUCT_SID: &str = "host-boot-a";

fn bridge_config() -> BridgeConfig {
    BridgeConfig {
        bridge_boot_id: BRIDGE_BOOT.to_owned(),
        expected_product_session_id: PRODUCT_SID.to_owned(),
        limits: Limits {
            max_linear_mps: 1.0,
            max_angular_rps: 2.0,
            command_timeout_ns: 100 * MS,
        },
        heartbeat_timeout_ns: 500 * MS,
        apply_timeout_ns: 500 * MS,
    }
}

fn applied_for(cmd: &BridgeCommand, step: u64) -> AppliedMessage {
    AppliedMessage {
        bridge_boot_id: cmd.bridge_boot_id.clone(),
        controller_boot_id: cmd.controller_boot_id.clone(),
        bridge_command_seq: cmd.bridge_command_seq,
        kind: cmd.kind,
        producer_boot_id: cmd.producer_boot_id.clone(),
        output_sequence: cmd.output_sequence,
        walk_x: cmd.walk.x,
        walk_y: cmd.walk.y,
        walk_z: cmd.walk.z,
        applied_step_seq: step,
    }
}

fn nav_cmd(arrival_ns: i64, output_seq: u64, producer: &str) -> NavCommand {
    NavCommand {
        host_boot_id: PRODUCT_SID.to_owned(),
        producer_boot_id: producer.to_owned(),
        output_sequence: output_seq,
        source_time_ns: arrival_ns - MS,
        arrival_time_ns: arrival_ns,
        frame: "body".to_owned(),
        vx: 2.0,
        vy: -0.5,
        wz: 4.0,
    }
}

fn activate_ready(core: &mut MujocoDriverBridgeCore, start: i64) {
    assert!(core.on_writer_count(1, start).is_none());
    assert_eq!(core.status(start).lifecycle, BridgeLifecycle::AwaitController);
    let act = core
        .on_activate(
            &ActivateMessage {
                bridge_boot_id: BRIDGE_BOOT.to_owned(),
                controller_boot_id: CTRL_BOOT.to_owned(),
                control_seq: 1,
            },
            start + MS,
        )
        .unwrap();
    assert_eq!(act.kind, BridgeCommandKind::ActivationZero);
    assert!(!core.status(start + MS).ready);
    assert!(core.on_applied(&applied_for(&act, 1), start + 2 * MS).is_none());
    assert!(!core.status(start + 2 * MS).ready);
    assert!(core
        .on_heartbeat(
            &HeartbeatMessage {
                bridge_boot_id: BRIDGE_BOOT.to_owned(),
                controller_boot_id: CTRL_BOOT.to_owned(),
                control_seq: 2,
                step_seq: 2,
            },
            start + 3 * MS,
        )
        .is_none());
    assert!(core.status(start + 3 * MS).ready);
}

#[test]
fn bridge_core_construction_and_activation() {
    let start = SEC;
    let core = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    let st = core.status(start);
    assert_eq!(st.lifecycle, BridgeLifecycle::AwaitWriter);
    assert!(!st.ready && !st.has_pending);

    let mut bad = bridge_config();
    bad.bridge_boot_id = "ABC".to_owned();
    assert!(MujocoDriverBridgeCore::new(bad).is_err());
    let mut bad = bridge_config();
    bad.expected_product_session_id.clear();
    assert!(MujocoDriverBridgeCore::new(bad).is_err());
    let mut bad = bridge_config();
    bad.heartbeat_timeout_ns = 0;
    assert!(MujocoDriverBridgeCore::new(bad).is_err());
    let mut bad = bridge_config();
    bad.apply_timeout_ns = -MS;
    assert!(MujocoDriverBridgeCore::new(bad).is_err());

    let start = 2 * SEC;
    let mut core = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    core.on_writer_count(1, start);
    let act = core
        .on_activate(
            &ActivateMessage {
                bridge_boot_id: BRIDGE_BOOT.to_owned(),
                controller_boot_id: CTRL_BOOT.to_owned(),
                control_seq: 1,
            },
            start + MS,
        )
        .unwrap();
    core.on_heartbeat(
        &HeartbeatMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            control_seq: 2,
            step_seq: 1,
        },
        start + 2 * MS,
    );
    assert!(!core.status(start + 2 * MS).ready);
    core.on_applied(&applied_for(&act, 2), start + 3 * MS);
    assert!(!core.status(start + 3 * MS).ready);
    core.on_heartbeat(
        &HeartbeatMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            control_seq: 3,
            step_seq: 3,
        },
        start + 4 * MS,
    );
    let ready = core.status(start + 4 * MS);
    assert!(ready.ready);
    assert_eq!(ready.lease_remaining_ms, 500);
    assert_eq!(core.status(start + 503 * MS).lease_remaining_ms, 1);
    assert_eq!(core.status(start + 504 * MS).lease_remaining_ms, 0);
}

#[test]
fn bridge_core_nav_scaling_coalescing_and_freshness() {
    let start = 3 * SEC;
    let mut core = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut core, start);

    let emitted = core.submit_nav(&nav_cmd(start + 4 * MS, 91, "producer-a")).unwrap();
    assert_eq!(emitted.kind, BridgeCommandKind::Nav);
    assert_eq!(emitted.walk, BridgeWalk { x: 1.0, y: -0.5, z: 1.0 });
    assert!(!core.status(start + 4 * MS).zero_output);
    assert_eq!(core.status(start + 4 * MS).applied_walk, BridgeWalk::default());

    core.on_applied(&applied_for(&emitted, 3), start + 5 * MS);
    let st = core.status(start + 5 * MS);
    assert!(!st.zero_output);
    assert_eq!(st.accepted_sequence, emitted.bridge_command_seq);
    assert_eq!(st.applied_walk, BridgeWalk { x: 1.0, y: -0.5, z: 1.0 });

    // Negative zero canonicalization.
    let mut zcore = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut zcore, start + 250 * MS);
    let mut znav = nav_cmd(start + 254 * MS, 911, "producer-a");
    znav.vx = 0.0;
    znav.vy = -0.0;
    znav.wz = -0.0;
    let zem = zcore.submit_nav(&znav).unwrap();
    assert!(!zem.walk.x.is_sign_negative() && !zem.walk.y.is_sign_negative() && !zem.walk.z.is_sign_negative());
    assert!(!serialize_command(&zem).unwrap().contains("\t-0"));
    zcore.on_applied(&applied_for(&zem, 3), start + 255 * MS);
    assert!(zcore.status(start + 255 * MS).zero_output);

    // Coalescing & queued source-age expiry.
    let mut ccore = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut ccore, 5 * SEC);
    let first = ccore.submit_nav(&nav_cmd(5 * SEC + 4 * MS, 10, "producer-a")).unwrap();
    assert!(ccore.submit_nav(&nav_cmd(5 * SEC + 5 * MS, 11, "producer-a")).is_none());
    assert!(ccore.status(5 * SEC + 5 * MS).has_latest);
    let next = ccore.on_applied(&applied_for(&first, 3), 5 * SEC + 6 * MS).unwrap();
    assert_eq!(next.kind, BridgeCommandKind::Nav);
    assert_eq!(next.output_sequence, 11);
    assert!(next.bridge_command_seq > first.bridge_command_seq);

    let mut qcore = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut qcore, 6 * SEC);
    let f = qcore.submit_nav(&nav_cmd(6 * SEC + 4 * MS, 12, "producer-a")).unwrap();
    let mut nearly = nav_cmd(6 * SEC + 5 * MS, 13, "producer-a");
    nearly.source_time_ns = nearly.arrival_time_ns - 99 * MS;
    assert!(qcore.submit_nav(&nearly).is_none());
    let qzero = qcore.on_applied(&applied_for(&f, 3), 6 * SEC + 7 * MS).unwrap();
    assert_eq!(qzero.kind, BridgeCommandKind::SafetyZero);
    assert_eq!(qcore.status(6 * SEC + 7 * MS).stop_cause, BridgeStopCause::QueuedCommandExpired);

    // Invalid Nav mutations fail closed through SafetyZero.
    let mutations: Vec<Box<dyn Fn(&mut NavCommand)>> = vec![
        Box::new(|v| v.host_boot_id = "wrong-host".to_owned()),
        Box::new(|v| v.producer_boot_id = "bad producer".to_owned()),
        Box::new(|v| v.output_sequence = 0),
        Box::new(|v| v.frame = "map".to_owned()),
        Box::new(|v| v.vx = f64::NAN),
        Box::new(|v| {
            v.source_time_ns = v.arrival_time_ns;
            v.arrival_time_ns = v.source_time_ns - MS;
        }),
        Box::new(|v| v.source_time_ns = v.arrival_time_ns - 100 * MS),
        Box::new(|v| v.source_time_ns = 0),
    ];
    for (i, mutate) in mutations.iter().enumerate() {
        let s = 30 * SEC + (i as i64) * SEC;
        let mut core = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
        activate_ready(&mut core, s);
        let mut inv = nav_cmd(s + 4 * MS, 200 + i as u64, "producer-a");
        mutate(&mut inv);
        let zero = core.submit_nav(&inv).unwrap();
        assert_eq!(zero.kind, BridgeCommandKind::SafetyZero);
        let st = core.status(s + 4 * MS);
        assert!(!st.ready);
        assert!(matches!(
            st.stop_cause,
            BridgeStopCause::InvalidCommand | BridgeStopCause::RejectedCommand
        ));
    }

    // Non-unit limits SI roundtrip.
    let mut cfg = bridge_config();
    cfg.limits.max_linear_mps = 0.5;
    cfg.limits.max_angular_rps = 1.5;
    let mut ucore = MujocoDriverBridgeCore::new(cfg).unwrap();
    activate_ready(&mut ucore, 40 * SEC);
    let mut cmd = nav_cmd(40 * SEC + 4 * MS, 301, "producer-a");
    cmd.vx = 0.2;
    cmd.vy = -0.1;
    cmd.wz = 0.75;
    let out = ucore.submit_nav(&cmd).unwrap();
    assert!((out.walk.x * 0.5 - cmd.vx).abs() < 1e-12);
    assert!((out.walk.y * 0.5 - cmd.vy).abs() < 1e-12);
    assert!((out.walk.z * 1.5 - cmd.wz).abs() < 1e-12);
}

// Continuous zero-velocity streaming keeps zero_output true unless a nonzero command is active or queued.
#[test]
fn zero_output_stays_true_under_zero_stream() {
    let start = 50 * SEC;
    let mut core = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut core, start);
    assert!(core.status(start + 3 * MS).zero_output);

    let zero_nav = |arrival_ns: i64, seq: u64| NavCommand {
        vx: 0.0,
        vy: 0.0,
        wz: 0.0,
        ..nav_cmd(arrival_ns, seq, "producer-a")
    };

    // Pending zero + coalesced zero in latest must preserve zero_output = true.
    let z1 = core.submit_nav(&zero_nav(start + 4 * MS, 1)).unwrap();
    assert!(core.submit_nav(&zero_nav(start + 5 * MS, 2)).is_none());
    let st_stream = core.status(start + 5 * MS);
    assert!(st_stream.has_pending && st_stream.has_latest);
    assert!(st_stream.zero_output);

    // Queuing a nonzero command into latest clears zero_output immediately.
    assert!(core.submit_nav(&nav_cmd(start + 6 * MS, 3, "producer-a")).is_none());
    assert!(!core.status(start + 6 * MS).zero_output);

    // Applying z1 promotes the queued nonzero cmd to pending.
    let nz = core.on_applied(&applied_for(&z1, 3), start + 7 * MS).unwrap();
    assert_ne!(nz.walk, BridgeWalk::default());
    assert!(!core.status(start + 7 * MS).zero_output);

    // Applying nonzero updates last_applied_walk; queuing zero stays false until applied.
    assert!(core.on_applied(&applied_for(&nz, 4), start + 8 * MS).is_none());
    assert!(!core.status(start + 8 * MS).zero_output);
    let nz_seq = core.status(start + 8 * MS).accepted_sequence;

    let z4 = core.submit_nav(&zero_nav(start + 9 * MS, 4)).unwrap();
    assert!(!core.status(start + 9 * MS).zero_output);

    // Next zero coalesces behind z4 and is immediately promoted to pending when z4 applies.
    assert!(core.submit_nav(&zero_nav(start + 10 * MS, 5)).is_none());
    let z5 = core.on_applied(&applied_for(&z4, 5), start + 11 * MS).unwrap();
    let st_stopped = core.status(start + 11 * MS);
    assert!(st_stopped.has_pending);
    assert!(st_stopped.zero_output);
    assert!(st_stopped.accepted_sequence > nz_seq);
    assert!(core.on_applied(&applied_for(&z5, 6), start + 12 * MS).is_none());
    assert!(core.status(start + 12 * MS).zero_output);
}

#[test]
fn bridge_core_echo_deadlines_writers_and_shutdown() {
    // Every APPLIED echo field mismatch is terminal.
    let echo_mutations: Vec<Box<dyn Fn(&mut AppliedMessage)>> = vec![
        Box::new(|v| v.bridge_boot_id = WRONG_BOOT.to_owned()),
        Box::new(|v| v.controller_boot_id = WRONG_BOOT.to_owned()),
        Box::new(|v| v.bridge_command_seq += 1),
        Box::new(|v| v.kind = BridgeCommandKind::SafetyZero),
        Box::new(|v| v.producer_boot_id = "producer-wrong".to_owned()),
        Box::new(|v| v.output_sequence += 1),
        Box::new(|v| v.walk_x += 0.01),
        Box::new(|v| v.walk_y -= 0.01),
        Box::new(|v| v.walk_z += 0.01),
        Box::new(|v| v.applied_step_seq = 0),
    ];
    for (i, mutate) in echo_mutations.iter().enumerate() {
        let s = 10 * SEC + (i as i64) * MS;
        let mut core = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
        activate_ready(&mut core, s);
        let cmd = core.submit_nav(&nav_cmd(s + 4 * MS, 20 + i as u64, "producer-a")).unwrap();
        let mut app = applied_for(&cmd, 3);
        mutate(&mut app);
        core.on_applied(&app, s + 5 * MS);
        assert_eq!(core.status(s + 5 * MS).lifecycle, BridgeLifecycle::FaultClosed);
    }

    // Heartbeat replay vs repeated step vs regressed step & out-of-order APPLIED.
    let s = 12 * SEC;
    let mut replay = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut replay, s);
    replay.on_heartbeat(
        &HeartbeatMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            control_seq: 2,
            step_seq: 3,
        },
        s + 4 * MS,
    );
    assert_eq!(replay.status(s + 4 * MS).lifecycle, BridgeLifecycle::FaultClosed);

    let mut repeat = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut repeat, s + SEC);
    repeat.on_heartbeat(
        &HeartbeatMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            control_seq: 3,
            step_seq: 2,
        },
        s + SEC + 4 * MS,
    );
    assert_eq!(repeat.status(s + SEC + 4 * MS).lifecycle, BridgeLifecycle::Ready);

    let mut regress = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut regress, s + 2 * SEC);
    regress.on_heartbeat(
        &HeartbeatMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            control_seq: 3,
            step_seq: 1,
        },
        s + 2 * SEC + 4 * MS,
    );
    assert_eq!(regress.status(s + 2 * SEC + 4 * MS).lifecycle, BridgeLifecycle::FaultClosed);

    // Heartbeat timeout requires physical zero before fault.
    let s = 14 * SEC;
    let mut hcore = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut hcore, s);
    let nc = hcore.submit_nav(&nav_cmd(s + 4 * MS, 611, "producer-a")).unwrap();
    hcore.on_applied(&applied_for(&nc, 3), s + 5 * MS);
    let zero = hcore.poll(s + 503 * MS).unwrap();
    assert_eq!(zero.kind, BridgeCommandKind::SafetyZero);
    assert_eq!(hcore.status(s + 503 * MS).lifecycle, BridgeLifecycle::DeactivatingZero);
    hcore.on_applied(&applied_for(&zero, 4), s + 504 * MS);
    let stopped = hcore.status(s + 504 * MS);
    assert_eq!(stopped.lifecycle, BridgeLifecycle::FaultClosed);
    assert_eq!(stopped.fault, BridgeFaultCode::HeartbeatTimeout);
    assert_eq!(stopped.accepted_sequence, zero.bridge_command_seq);

    // Writer loss (0) uses command timeout; writer ambiguity (2) stops immediately.
    for writers in [0u32, 2] {
        let s = 16 * SEC + (writers as i64) * SEC;
        let mut core = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
        activate_ready(&mut core, s);
        let nc = core.submit_nav(&nav_cmd(s + 4 * MS, 70 + writers as u64, "producer-a")).unwrap();
        core.on_applied(&applied_for(&nc, 3), s + 5 * MS);
        let z = core.on_writer_count(writers, s + 6 * MS);
        if writers == 0 {
            assert!(z.is_none() && core.status(s + 6 * MS).ready);
            let tz = core.poll(s + 104 * MS).unwrap();
            assert_eq!(tz.kind, BridgeCommandKind::SafetyZero);
        } else {
            let wz = z.unwrap();
            assert_eq!(wz.kind, BridgeCommandKind::WriterFaultZero);
            core.on_applied(&applied_for(&wz, 4), s + 7 * MS);
            assert_eq!(core.status(s + 7 * MS).lifecycle, BridgeLifecycle::FaultClosed);
        }
    }

    // Planned deactivate + stop evidence + supersede in-flight safety stop + watchdog + EOF.
    let s = 21 * SEC;
    let mut pcore = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut pcore, s);
    let dz = pcore
        .on_deactivate(
            &DeactivateMessage {
                bridge_boot_id: BRIDGE_BOOT.to_owned(),
                controller_boot_id: CTRL_BOOT.to_owned(),
                control_seq: 3,
            },
            s + 4 * MS,
        )
        .unwrap();
    assert_eq!(dz.kind, BridgeCommandKind::DeactivateZero);
    assert!(pcore.stopped_evidence().is_none());
    pcore.on_applied(&applied_for(&dz, 7), s + 5 * MS);
    let ev = pcore.stopped_evidence().unwrap();
    assert_eq!(
        serialize_stopped(ev).unwrap(),
        format!("LT_DRIVER_STOPPED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t{}\t7\tdeactivate_zero", dz.bridge_command_seq)
    );

    let mut sup = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut sup, 23 * SEC);
    let sz = sup.request_safety_stop(23 * SEC + 4 * MS).unwrap();
    assert!(sup
        .on_deactivate(
            &DeactivateMessage {
                bridge_boot_id: BRIDGE_BOOT.to_owned(),
                controller_boot_id: CTRL_BOOT.to_owned(),
                control_seq: 3,
            },
            23 * SEC + 5 * MS,
        )
        .is_none());
    let dz2 = sup.on_applied(&applied_for(&sz, 3), 23 * SEC + 6 * MS).unwrap();
    assert_eq!(dz2.kind, BridgeCommandKind::DeactivateZero);
    sup.on_applied(&applied_for(&dz2, 4), 23 * SEC + 7 * MS);
    assert_eq!(sup.status(23 * SEC + 7 * MS).lifecycle, BridgeLifecycle::Stopped);
    assert!(sup.stopped_evidence().is_some());

    let mut wcore = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut wcore, 24 * SEC);
    let nc = wcore.submit_nav(&nav_cmd(24 * SEC + 4 * MS, 95, "producer-a")).unwrap();
    wcore.on_applied(&applied_for(&nc, 3), 24 * SEC + 5 * MS);
    let wz = wcore.poll(24 * SEC + 104 * MS).unwrap();
    assert_eq!(wz.kind, BridgeCommandKind::SafetyZero);
    assert_eq!(wcore.status(24 * SEC + 104 * MS).stop_cause, BridgeStopCause::CommandTimeout);
    wcore.on_applied(&applied_for(&wz, 4), 24 * SEC + 105 * MS);
    assert!(wcore.status(24 * SEC + 105 * MS).ready);

    let mut eof = MujocoDriverBridgeCore::new(bridge_config()).unwrap();
    activate_ready(&mut eof, 25 * SEC);
    eof.controller_eof();
    assert_eq!(eof.status(25 * SEC).fault, BridgeFaultCode::ControllerEof);
    assert!(!eof.status(25 * SEC).has_pending);
}

#[test]
fn bridge_protocol_v2_parser_and_serializers() {
    let profile = parse_controller_line(&format!(
        "LT_DRIVER_PROFILE_STATE_V1\t{BRIDGE_BOOT}\t{CTRL_BOOT}\tnav-task-1\tstairs_up\tready\tpolicies/up.onnx\tpolicies/up.onnx\t-"
    ))
    .unwrap();
    match profile {
        ControllerMessage::ProfileState(s) => assert_eq!(s.active_profile, "policies/up.onnx"),
        other => panic!("{other:?}"),
    }
    assert_eq!(
        serialize_profile_request(
            &ProfileRequest {
                task_id: "nav-task-1".to_owned(),
                requirement: "hold".to_owned(),
            },
            BRIDGE_BOOT,
            CTRL_BOOT,
        )
        .unwrap(),
        format!("LT_DRIVER_PROFILE_REQUEST_V1\t{BRIDGE_BOOT}\t{CTRL_BOOT}\tnav-task-1\thold")
    );

    match parse_controller_line(&format!("LT_DRIVER_ACTIVATE_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t1"))
        .unwrap()
    {
        ControllerMessage::Activate(m) => assert_eq!(m.control_seq, 1),
        other => panic!("{other:?}"),
    }
    match parse_controller_line(&format!(
        "LT_DRIVER_HEARTBEAT_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\t3"
    ))
    .unwrap()
    {
        ControllerMessage::Heartbeat(m) => assert_eq!(m.step_seq, 3),
        other => panic!("{other:?}"),
    }
    match parse_controller_line(&format!(
        "LT_DRIVER_DEACTIVATE_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t3"
    ))
    .unwrap()
    {
        ControllerMessage::Deactivate(m) => assert_eq!(m.control_seq, 3),
        other => panic!("{other:?}"),
    }
    match parse_controller_line(&format!(
        "LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tnav\tproducer-a\t91\t1\t-0.5\t1\t4"
    ))
    .unwrap()
    {
        ControllerMessage::Applied(m) => assert_eq!(m.output_sequence, 91),
        other => panic!("{other:?}"),
    }

    let cmd = BridgeCommand {
        bridge_boot_id: BRIDGE_BOOT.to_owned(),
        controller_boot_id: CTRL_BOOT.to_owned(),
        bridge_command_seq: 2,
        kind: BridgeCommandKind::Nav,
        producer_boot_id: "producer-a".to_owned(),
        output_sequence: 91,
        walk: BridgeWalk { x: 1.0, y: -0.5, z: 1.0 },
    };
    assert_eq!(
        serialize_command(&cmd).unwrap(),
        format!("LT_DRIVER_COMMAND_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tnav\tproducer-a\t91\t1\t-0.5\t1")
    );
    assert_eq!(
        serialize_ready(&ReadyMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            accepted_sequence: 2,
        })
        .unwrap(),
        format!("LT_DRIVER_READY_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2")
    );
    assert_eq!(
        serialize_fault(&FaultMessage {
            bridge_boot_id: BRIDGE_BOOT.to_owned(),
            controller_boot_id: CTRL_BOOT.to_owned(),
            fault: BridgeFaultCode::ProtocolViolation,
        })
        .unwrap(),
        format!("LT_DRIVER_FAULT_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\tprotocol_violation")
    );

    for invalid in [
        "".to_owned(),
        format!("UNKNOWN\t{BRIDGE_BOOT}"),
        format!("ACTIVATE\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t1"),
        format!("LT_DRIVER_ACTIVATE_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}"),
        format!("LT_DRIVER_ACTIVATE_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t0"),
        format!("LT_DRIVER_ACTIVATE_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t-1"),
        format!("LT_DRIVER_ACTIVATE_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t18446744073709551616"),
        format!("LT_DRIVER_ACTIVATE_V2\tAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA\t{CTRL_BOOT}\t1"),
        format!("LT_DRIVER_ACTIVATE_V2\t{BRIDGE_BOOT}\tbad controller\t1"),
        format!("LT_DRIVER_ACTIVATE_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t1\textra"),
        format!("LT_DRIVER_HEARTBEAT_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\t0"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tnav\tproducer-a\t91\tnan\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tnav\tproducer-a\t91\tinf\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tnav\tbad producer\t91\t0\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tnav\t-\t91\t0\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tnav\tproducer-a\t0\t0\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tactivation_zero\tproducer-a\t0\t0\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tactivation_zero\t\t0\t0\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tactivation_zero\t-\t0\t0.1\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tunknown\t-\t0\t0\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t0\tactivation_zero\t-\t0\t0\t0\t0\t3"),
        format!("LT_DRIVER_APPLIED_V2\t{BRIDGE_BOOT}\t{CTRL_BOOT}\t2\tactivation_zero\t-\t0\t0\t0\t0\t0"),
        "x".repeat(MAX_PROTOCOL_LINE_BYTES + 1),
    ] {
        assert!(parse_controller_line(&invalid).is_err(), "accepted invalid: {invalid}");
    }

    assert!(serialize_fault(&FaultMessage {
        bridge_boot_id: BRIDGE_BOOT.to_owned(),
        controller_boot_id: CTRL_BOOT.to_owned(),
        fault: BridgeFaultCode::None,
    })
    .is_err());
    assert!(serialize_stopped(&StopMessage {
        bridge_boot_id: BRIDGE_BOOT.to_owned(),
        controller_boot_id: CTRL_BOOT.to_owned(),
        bridge_command_seq: 2,
        applied_step_seq: 4,
        kind: BridgeCommandKind::SafetyZero,
    })
    .is_err());

    let max_prod = "p".repeat(MAX_PRODUCER_TOKEN_BYTES);
    assert!(valid_producer_token(&max_prod));
    assert!(!valid_producer_token(&format!("{max_prod}p")));
}
