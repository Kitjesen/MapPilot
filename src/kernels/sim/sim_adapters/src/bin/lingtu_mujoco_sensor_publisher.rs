#![forbid(unsafe_code)]

//! Pure-Rust `lingtu_mujoco_sensor_publisher` binary (`sim/adapters/dds/sensor_publisher.cpp`).

use std::env;
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use lingtu_sim_adapters::camera_record::{self, RecordValidation as CameraValidation};
use lingtu_sim_adapters::dds_domain::parse_supported_dds_domain_id;
use lingtu_sim_adapters::gnss_dds_writer::GnssDdsWriter;
use lingtu_sim_adapters::gnss_protocol::GnssStreamValidator;
use lingtu_sim_adapters::lidar_dds_module::{
    encode_livox_frame_into, DdsOutput, LidarDdsModule, NavigationFixtureMapIdentity,
};
use lingtu_sim_adapters::lidar_types::LidarPoint;
use lingtu_sim_adapters::local_endpoint_server::{
    ClientStream, EndpointError, LocalEndpointServer, ServerConfig,
};
use lingtu_sim_adapters::measurement_dds_writer::MeasurementDdsWriter;
use lingtu_sim_adapters::measurement_protocol::MeasurementStreamValidator;
use lingtu_sim_adapters::replay_deadline_restamper::ReplayDeadlineRestamper;
use lingtu_sim_adapters::run_plan_process_environment::{
    load_run_plan_process_environment, EndpointFiles,
};
use lingtu_sim_adapters::runtime_os::{install_stop_signal_handlers, stop_requested};
use lingtu_sim_adapters::sensor_record_protocol::{
    accumulate_sensor_record_stats, decode_camera_payload, decode_gnss_payload, decode_imu_payload,
    decode_joint_state_payload, decode_measurement_record, decode_odom_prior_payload,
    decode_point_payload, decode_sensor_origin, read_sensor_record, CameraRecord,
    SensorRecordReadStatus, SensorRecordStats, SensorRecordType,
};
use lingtu_sim_adapters::snapshot_file::replace_snapshot_file;
use lingtu_sim_adapters::truth_status_snapshot::truth_status_snapshot;
use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, CdrWriter, TypedPublisher};

const SENSOR_ENDPOINT_PROTOCOL: &str = "ltu1-v1";

const USAGE: &str = "usage: lingtu_mujoco_sensor_publisher --stdin-records \
[--dds|--validate-records] [--domain-id N] [--lidar-frame FRAME] \
[--imu-frame FRAME] [--camera-frame FRAME] [--navigation-fixture] \
[--sim-lidar-raw-frame] \
[--restamp-stdin-records] [--replay-rate RATE] \
[--scan-window SEC|--publish-freq HZ] [--imu-publish-freq HZ] \
[--ready-file PATH] [--stream lidar|imu|camera] \
[--measurement-product-session-id ID] [--measurement-session-id ID]\n\
       lingtu_mujoco_sensor_publisher --local-endpoint --dds \
--stream lidar|imu|camera \
[--domain-id N] [--lidar-frame FRAME] [--imu-frame FRAME] \
[--camera-frame FRAME] \
[--navigation-fixture] \
[--scan-window SEC|--publish-freq HZ] [--imu-publish-freq HZ] \
[--measurement-session-id ID]";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stream {
    All,
    Lidar,
    Imu,
    Camera,
}

struct EndpointContract {
    role: &'static str,
    readiness: &'static str,
    auth: &'static str,
}

fn endpoint_contract(stream: Stream) -> Result<EndpointContract, String> {
    match stream {
        Stream::Lidar => Ok(EndpointContract {
            role: "lidar_publisher",
            readiness: "lidar.ready.json",
            auth: "lidar.auth",
        }),
        Stream::Imu => Ok(EndpointContract {
            role: "imu_publisher",
            readiness: "imu.ready.json",
            auth: "imu.auth",
        }),
        Stream::Camera => Ok(EndpointContract {
            role: "camera_publisher",
            readiness: "camera.ready.json",
            auth: "camera.auth",
        }),
        Stream::All => Err("local endpoint requires --stream lidar|imu|camera".to_owned()),
    }
}

fn required_env_value(name: &str) -> Result<String, String> {
    let value = env::var(name)
        .map_err(|_| format!("missing navigation fixture environment: {name}"))?;
    if value.is_empty() {
        return Err(format!("empty navigation fixture environment: {name}"));
    }
    Ok(value)
}

fn navigation_fixture_map_identity() -> Result<NavigationFixtureMapIdentity, String> {
    let map_id = required_env_value("LINGTU_MAP_ID")?;
    let frame_id = required_env_value("LINGTU_MAP_FRAME")?;
    let epoch_raw = required_env_value("LINGTU_MAP_CONTENT_EPOCH")?;
    let content_epoch: i64 = epoch_raw
        .parse()
        .map_err(|_| "invalid navigation fixture environment: LINGTU_MAP_CONTENT_EPOCH".to_owned())?;
    if content_epoch <= 0 {
        return Err("invalid navigation fixture environment: LINGTU_MAP_CONTENT_EPOCH".to_owned());
    }
    Ok(NavigationFixtureMapIdentity {
        map_id,
        content_epoch,
        frame_id,
    })
}

struct CliConfig {
    show_help: bool,
    dds: bool,
    stdin_records: bool,
    validate_records: bool,
    restamp_stdin_records: bool,
    navigation_fixture: bool,
    sim_lidar_raw_frame: bool,
    local_endpoint_records: bool,
    stream_explicit: bool,
    replay_rate_explicit: bool,
    stream: Stream,
    domain_id: i32,
    replay_rate: f64,
    scan_window_s: f64,
    imu_publish_hz: f64,
    lidar_frame: String,
    imu_frame: String,
    camera_frame: String,
    measurement_product_session_id: String,
    measurement_session_id: String,
    ready_file: PathBuf,
}

fn parse_args(args: &[String]) -> Result<CliConfig, String> {
    let mut cfg = CliConfig {
        show_help: false,
        dds: false,
        stdin_records: false,
        validate_records: false,
        restamp_stdin_records: false,
        navigation_fixture: false,
        sim_lidar_raw_frame: false,
        local_endpoint_records: false,
        stream_explicit: false,
        replay_rate_explicit: false,
        stream: Stream::All,
        domain_id: 0,
        replay_rate: 1.0,
        scan_window_s: 0.1,
        imu_publish_hz: 0.0,
        lidar_frame: "lidar_link".to_owned(),
        imu_frame: "imu_link".to_owned(),
        camera_frame: "camera_link".to_owned(),
        measurement_product_session_id: String::new(),
        measurement_session_id: String::new(),
        ready_file: PathBuf::new(),
    };

    let mut i = 0usize;
    while i < args.len() {
        let arg = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {arg}"))
        };
        match arg {
            "--dds" => cfg.dds = true,
            "--stdin-records" => cfg.stdin_records = true,
            "--local-endpoint" => cfg.local_endpoint_records = true,
            "--stream" => {
                if cfg.stream_explicit {
                    return Err("--stream may be specified only once".to_owned());
                }
                cfg.stream_explicit = true;
                let value = next(&mut i)?;
                cfg.stream = match value.as_str() {
                    "lidar" => Stream::Lidar,
                    "imu" => Stream::Imu,
                    "camera" => Stream::Camera,
                    _ => return Err("--stream must be lidar, imu, or camera".to_owned()),
                };
            }
            "--validate-records" => {
                cfg.stdin_records = true;
                cfg.validate_records = true;
            }
            "--restamp-stdin-records" => cfg.restamp_stdin_records = true,
            "--navigation-fixture" => cfg.navigation_fixture = true,
            "--sim-lidar-raw-frame" => cfg.sim_lidar_raw_frame = true,
            "--domain-id" => cfg.domain_id = parse_supported_dds_domain_id(&next(&mut i)?)?,
            "--lidar-frame" => cfg.lidar_frame = next(&mut i)?,
            "--imu-frame" => cfg.imu_frame = next(&mut i)?,
            "--camera-frame" => cfg.camera_frame = next(&mut i)?,
            "--measurement-product-session-id" => cfg.measurement_product_session_id = next(&mut i)?,
            "--measurement-session-id" => cfg.measurement_session_id = next(&mut i)?,
            "--ready-file" => cfg.ready_file = PathBuf::from(next(&mut i)?),
            "--replay-rate" => {
                cfg.replay_rate = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--replay-rate must be finite and non-negative".to_owned())?;
                cfg.replay_rate_explicit = true;
            }
            "--scan-window" => {
                cfg.scan_window_s = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--scan-window must be finite and non-negative".to_owned())?;
            }
            "--publish-freq" => {
                let hz = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--publish-freq must be finite and positive".to_owned())?;
                if !hz.is_finite() || hz <= 0.0 {
                    return Err("--publish-freq must be finite and positive".to_owned());
                }
                cfg.scan_window_s = 1.0 / hz;
            }
            "--imu-publish-freq" => {
                let hz = next(&mut i)?
                    .parse::<f64>()
                    .map_err(|_| "--imu-publish-freq must be finite and non-negative".to_owned())?;
                if !hz.is_finite() || hz < 0.0 {
                    return Err("--imu-publish-freq must be finite and non-negative".to_owned());
                }
                cfg.imu_publish_hz = hz;
            }
            "--help" | "-h" => cfg.show_help = true,
            _ => return Err(format!("unexpected argument: {arg}")),
        }
        i += 1;
    }

    if cfg.show_help {
        return Ok(cfg);
    }
    if cfg.local_endpoint_records {
        if !cfg.measurement_product_session_id.is_empty() {
            return Err(
                "local measurement product identity comes from authenticated endpoint, not CLI"
                    .to_owned(),
            );
        }
        if cfg.stdin_records || cfg.validate_records {
            return Err("--local-endpoint cannot be combined with stdin record mode".to_owned());
        }
        if !cfg.dds {
            return Err("--local-endpoint requires --dds".to_owned());
        }
        if !cfg.ready_file.as_os_str().is_empty() {
            return Err("--ready-file is not a Product readiness contract".to_owned());
        }
        if cfg.restamp_stdin_records {
            return Err("stdin replay restamping is invalid in --local-endpoint mode".to_owned());
        }
        if !cfg.stream_explicit {
            return Err("--local-endpoint requires --stream lidar|imu|camera".to_owned());
        }
        if cfg.replay_rate_explicit && cfg.replay_rate != 0.0 {
            return Err("--local-endpoint is live input and requires --replay-rate 0".to_owned());
        }
        cfg.replay_rate = 0.0;
    } else if !cfg.stdin_records {
        return Err("--stdin-records, --validate-records, or --local-endpoint is required".to_owned());
    }
    if cfg.stdin_records && !cfg.dds && !cfg.validate_records {
        return Err("--stdin-records requires --dds".to_owned());
    }
    if cfg.dds && cfg.validate_records {
        return Err("--validate-records runs without DDS".to_owned());
    }
    if cfg.navigation_fixture && !cfg.stdin_records && !cfg.local_endpoint_records {
        return Err("--navigation-fixture requires a sensor record input mode".to_owned());
    }
    if cfg.navigation_fixture && cfg.stream != Stream::All && cfg.stream != Stream::Lidar {
        return Err("--navigation-fixture requires --stream lidar".to_owned());
    }
    if cfg.sim_lidar_raw_frame && !cfg.dds {
        return Err("--sim-lidar-raw-frame requires --dds".to_owned());
    }
    if cfg.sim_lidar_raw_frame && cfg.stream != Stream::All && cfg.stream != Stream::Lidar {
        return Err("--sim-lidar-raw-frame requires --stream lidar".to_owned());
    }
    if !cfg.replay_rate.is_finite() || cfg.replay_rate < 0.0 {
        return Err("--replay-rate must be finite and non-negative".to_owned());
    }
    if !cfg.scan_window_s.is_finite() || cfg.scan_window_s < 0.0 {
        return Err("--scan-window must be finite and non-negative".to_owned());
    }
    Ok(cfg)
}

struct EndpointReader {
    stream: ClientStream,
    buf: Vec<u8>,
    pos: usize,
}

impl EndpointReader {
    fn new(stream: ClientStream) -> Self {
        Self {
            stream,
            buf: Vec::new(),
            pos: 0,
        }
    }
}

impl Read for EndpointReader {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        if self.pos < self.buf.len() {
            let avail = self.buf.len() - self.pos;
            let n = avail.min(out.len());
            out[..n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
            self.pos += n;
            return Ok(n);
        }
        while !stop_requested() {
            match self.stream.read_some(8192, Duration::from_millis(250)) {
                Ok(None) => return Ok(0),
                Ok(Some(chunk)) => {
                    if chunk.is_empty() {
                        continue;
                    }
                    self.buf = chunk;
                    self.pos = 0;
                    let n = self.buf.len().min(out.len());
                    out[..n].copy_from_slice(&self.buf[..n]);
                    self.pos = n;
                    return Ok(n);
                }
                Err(EndpointError::Timeout(_)) => continue,
                Err(EndpointError::Protocol(msg)) => {
                    return Err(io::Error::new(io::ErrorKind::BrokenPipe, msg));
                }
            }
        }
        Ok(0)
    }
}

struct ReadyFile {
    path: PathBuf,
}

impl ReadyFile {
    fn new(path: PathBuf) -> Self {
        if !path.as_os_str().is_empty() {
            let _ = fs::remove_file(&path);
            let _ = fs::remove_file(Self::tmp_path(&path));
        }
        Self { path }
    }

    fn tmp_path(path: &Path) -> PathBuf {
        let mut s = path.as_os_str().to_os_string();
        s.push(".tmp");
        PathBuf::from(s)
    }

    fn mark_ready(&self, topic: &str) -> Result<(), String> {
        if self.path.as_os_str().is_empty() {
            return Ok(());
        }
        if let Some(parent) = self.path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .map_err(|e| format!("failed to create ready dir: {e}"))?;
            }
        }
        let tmp = Self::tmp_path(&self.path);
        {
            let mut out = File::create(&tmp)
                .map_err(|_| format!("failed to open ready temp file: {}", tmp.display()))?;
            let line = if topic.is_empty() {
                "{\"ready\":true,\"schema\":\"lingtu.mujoco_sensor_publisher.ready.v1\"}\n"
                    .to_owned()
            } else {
                format!(
                    "{{\"ready\":true,\"schema\":\"lingtu.mujoco_sensor_publisher.ready.v1\",\"topic\":\"{topic}\"}}\n"
                )
            };
            out.write_all(line.as_bytes())
                .and_then(|_| out.flush())
                .map_err(|_| format!("failed to write ready temp file: {}", tmp.display()))?;
        }
        if fs::rename(&tmp, &self.path).is_err() {
            let _ = fs::remove_file(&self.path);
            fs::rename(&tmp, &self.path).map_err(|e| {
                format!("failed to publish ready file {}: {e}", self.path.display())
            })?;
        }
        Ok(())
    }
}

struct SimLidarRawFramePublisher {
    lidar_frame: String,
    _session: Arc<BusSession>,
    writer: TypedPublisher<msg::LivoxFrame>,
}

impl SimLidarRawFramePublisher {
    fn new(session: Arc<BusSession>, lidar_frame: String) -> Result<Self, String> {
        let writer = session.declare_typed_publisher::<msg::LivoxFrame>(
            topics::SIM_LIDAR_RAW_FRAME.wire_key,
            topics::SIM_LIDAR_RAW_FRAME.qos,
        )?;
        Ok(Self {
            lidar_frame,
            _session: session,
            writer,
        })
    }

    fn publish(
        &self,
        lidar_id: u8,
        timestamp_ns: u64,
        points: &[LidarPoint],
    ) -> Result<(), String> {
        if points.is_empty() {
            return Err("sim MID-360 publisher refuses empty frames".to_owned());
        }
        for p in points {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Err("sim MID-360 publisher refuses non-finite points".to_owned());
            }
        }
        let mut counter = CdrWriter::new_counter();
        encode_livox_frame_into(&mut counter, timestamp_ns, &self.lidar_frame, lidar_id, points);
        let encoded_len = counter.len();
        self.writer
            .raw()
            .publish_in_place(encoded_len, timestamp_ns, |slot| {
                let mut w = CdrWriter::from_slice(&mut slot[..encoded_len]);
                encode_livox_frame_into(&mut w, timestamp_ns, &self.lidar_frame, lidar_id, points);
            })
            .map(|_| ())
            .map_err(|e| format!("zenoh publish(sim_lidar_raw_frame): {e}"))
    }
}

struct SimulationClockDdsPublisher {
    _session: Arc<BusSession>,
    writer: TypedPublisher<msg::Time>,
}

impl SimulationClockDdsPublisher {
    fn new(session: Arc<BusSession>) -> Result<Self, String> {
        let writer = session.declare_typed_publisher::<msg::Time>(
            topics::SIM_CLOCK.wire_key,
            topics::SIM_CLOCK.qos,
        )?;
        Ok(Self {
            _session: session,
            writer,
        })
    }

    fn publish(&self, timestamp_ns: u64) -> Result<(), String> {
        let seconds = timestamp_ns / 1_000_000_000;
        if seconds > i32::MAX as u64 {
            return Err("simulation clock timestamp exceeds int32 seconds range".to_owned());
        }
        let m = msg::Time {
            sec: seconds as i32,
            nanosec: (timestamp_ns % 1_000_000_000) as u32,
        };
        self.writer
            .publish(&m)
            .map_err(|e| format!("zenoh publish(sim_clock): {e}"))
    }
}

struct CameraDdsPublisher {
    frame_id: String,
    _session: Arc<BusSession>,
    color_writer: TypedPublisher<msg::Image>,
    depth_writer: TypedPublisher<msg::Image>,
    info_writer: TypedPublisher<msg::CameraInfo>,
}

impl CameraDdsPublisher {
    fn new(session: Arc<BusSession>, frame_id: String) -> Result<Self, String> {
        let color_writer = session.declare_typed_publisher::<msg::Image>(
            topics::CAMERA_COLOR.wire_key,
            topics::CAMERA_COLOR.qos,
        )?;
        let depth_writer = session.declare_typed_publisher::<msg::Image>(
            topics::CAMERA_DEPTH.wire_key,
            topics::CAMERA_DEPTH.qos,
        )?;
        let info_writer = session.declare_typed_publisher::<msg::CameraInfo>(
            topics::CAMERA_INFO.wire_key,
            topics::CAMERA_INFO.qos,
        )?;
        Ok(Self {
            frame_id,
            _session: session,
            color_writer,
            depth_writer,
            info_writer,
        })
    }

    fn publish(&self, timestamp_ns: u64, camera: CameraRecord) -> Result<(), String> {
        let header = msg::Header {
            stamp: msg::Time {
                sec: (timestamp_ns / 1_000_000_000) as i32,
                nanosec: (timestamp_ns % 1_000_000_000) as u32,
            },
            frame_id: self.frame_id.clone(),
        };
        if camera.header.kind == camera_record::KIND_INTRINSICS {
            let mut k = [0.0f64; 9];
            k[0] = camera.header.fx;
            k[2] = camera.header.cx;
            k[4] = camera.header.fy;
            k[5] = camera.header.cy;
            k[8] = 1.0;
            let mut r = [0.0f64; 9];
            r[0] = 1.0;
            r[4] = 1.0;
            r[8] = 1.0;
            let mut p = [0.0f64; 12];
            p[0] = camera.header.fx;
            p[2] = camera.header.cx;
            p[5] = camera.header.fy;
            p[6] = camera.header.cy;
            p[10] = 1.0;
            let info = msg::CameraInfo {
                header,
                height: camera.header.height,
                width: camera.header.width,
                depth_scale: camera.header.depth_scale_m,
                distortion_model: "plumb_bob".to_owned(),
                d: vec![
                    camera.header.dist_k1,
                    camera.header.dist_k2,
                    camera.header.dist_p1,
                    camera.header.dist_p2,
                    camera.header.dist_k3,
                ],
                k,
                r,
                p,
            };
            return self
                .info_writer
                .publish(&info)
                .map_err(|e| format!("zenoh publish(camera_info): {e}"));
        }

        let is_color = camera.header.kind == camera_record::KIND_COLOR;
        let (writer, label) = if is_color {
            (&self.color_writer, "zenoh publish(camera_color)")
        } else {
            (&self.depth_writer, "zenoh publish(camera_depth)")
        };
        if !writer.has_matching_subscribers() {
            return Ok(());
        }
        let (encoding, step) = if is_color {
            let enc = if camera.header.format == camera_record::FORMAT_RGB8 {
                "rgb8"
            } else {
                "bgr8"
            };
            (enc.to_owned(), camera.header.width * 3)
        } else {
            ("16UC1".to_owned(), camera.header.width * 2)
        };
        let image = msg::Image {
            header,
            height: camera.header.height,
            width: camera.header.width,
            encoding,
            is_bigendian: false,
            step,
            data: camera.payload,
        };
        writer.publish(&image).map_err(|e| format!("{label}: {e}"))
    }
}

struct ScanAccumulator {
    window_ns: u64,
    has_scan: bool,
    scan_start_ns: u64,
    points: Vec<LidarPoint>,
}

impl ScanAccumulator {
    fn new(window_s: f64) -> Self {
        Self {
            window_ns: (window_s.max(0.0) * 1_000_000_000.0) as u64,
            has_scan: false,
            scan_start_ns: 0,
            points: Vec::new(),
        }
    }

    fn packet_end_time_ns(timestamp_ns: u64, points: &[LidarPoint]) -> u64 {
        let max_offset = points
            .iter()
            .map(|p| p.offset_time_ns as u64)
            .max()
            .unwrap_or(0);
        timestamp_ns.saturating_add(max_offset)
    }

    fn take(&mut self) -> (u64, Vec<LidarPoint>) {
        let pts = std::mem::take(&mut self.points);
        let ts = self.scan_start_ns;
        self.has_scan = false;
        self.scan_start_ns = 0;
        (ts, pts)
    }

    fn append(&mut self, timestamp_ns: u64, points: &[LidarPoint]) {
        let base_offset = timestamp_ns.saturating_sub(self.scan_start_ns);
        self.points.reserve(points.len());
        for pt in points {
            let mut merged = *pt;
            let offset = base_offset.saturating_add(pt.offset_time_ns as u64);
            merged.offset_time_ns = offset.min(u32::MAX as u64) as u32;
            self.points.push(merged);
        }
    }

    fn submit(
        &mut self,
        timestamp_ns: u64,
        points: &[LidarPoint],
    ) -> Vec<(u64, Vec<LidarPoint>)> {
        let mut ready = Vec::new();
        if points.is_empty() {
            return ready;
        }
        let packet_end_ns = Self::packet_end_time_ns(timestamp_ns, points);
        if self.has_scan && timestamp_ns < self.scan_start_ns {
            ready.push(self.take());
        }
        if self.has_scan
            && self.window_ns > 0
            && packet_end_ns > self.scan_start_ns
            && packet_end_ns - self.scan_start_ns > self.window_ns
            && !self.points.is_empty()
        {
            ready.push(self.take());
        }
        if !self.has_scan {
            self.has_scan = true;
            self.scan_start_ns = timestamp_ns;
        }
        self.append(timestamp_ns, points);
        if self.window_ns == 0 {
            ready.push(self.take());
        }
        ready
    }

    fn flush(&mut self) -> Option<(u64, Vec<LidarPoint>)> {
        if !self.has_scan || self.points.is_empty() {
            None
        } else {
            Some(self.take())
        }
    }
}

fn should_publish_imu(timestamp_ns: u64, min_interval_ns: u64, last_ts: &mut u64) -> bool {
    if min_interval_ns == 0 {
        return true;
    }
    if *last_ts != 0 && (timestamp_ns <= *last_ts || timestamp_ns - *last_ts < min_interval_ns) {
        return false;
    }
    *last_ts = timestamp_ns;
    true
}

fn accepts(stream: Stream, record_type: SensorRecordType) -> bool {
    match stream {
        Stream::All => true,
        Stream::Lidar => matches!(
            record_type,
            SensorRecordType::Cloud
                | SensorRecordType::OdomPrior
                | SensorRecordType::RegisteredCloud
                | SensorRecordType::RegisteredCloudWithOrigin
        ),
        Stream::Imu => matches!(
            record_type,
            SensorRecordType::Imu | SensorRecordType::Gnss | SensorRecordType::SimulationClock
        ),
        Stream::Camera => matches!(
            record_type,
            SensorRecordType::Camera | SensorRecordType::Measurement
        ),
    }
}

fn finish_records(
    config: &CliConfig,
    dds: &mut Option<LidarDdsModule>,
    scans: &mut ScanAccumulator,
    stats: &SensorRecordStats,
    code: u8,
) -> Result<u8, String> {
    if let Some(dds_mod) = dds.as_ref() {
        if let Some((ts, pts)) = scans.flush() {
            dds_mod.publish_cloud(0, ts, &pts)?;
        }
    }
    eprintln!(
        "sensor records: clouds={} imu={} odom={} registered_clouds={} camera={} \
         simulation_clocks={} gnss={} measurements={} bytes={} mode={}",
        stats.clouds,
        stats.imu,
        stats.odom_priors,
        stats.registered_clouds,
        stats.camera,
        stats.simulation_clocks,
        stats.gnss,
        stats.measurements,
        stats.bytes,
        if config.validate_records {
            "validate"
        } else {
            "replay"
        }
    );
    Ok(code)
}

#[allow(clippy::too_many_arguments)]
fn run_records<R: Read>(
    config: &CliConfig,
    shared_session: Option<&Arc<BusSession>>,
    dds: &mut Option<LidarDdsModule>,
    sim_lidar: Option<&SimLidarRawFramePublisher>,
    camera_dds: Option<&CameraDdsPublisher>,
    simulation_clock: Option<&SimulationClockDdsPublisher>,
    input: &mut R,
    require_stop_for_eof: bool,
    endpoint_product_session_id: &str,
) -> Result<u8, String> {
    let mut stats = SensorRecordStats::default();
    let mut first_timestamp_ns: Option<u64> = None;
    let mut replay_start = Instant::now();
    let mut replay_restamper = ReplayDeadlineRestamper::new();
    let mut scans = ScanAccumulator::new(config.scan_window_s);
    let imu_min_interval_ns = if config.imu_publish_hz > 0.0 {
        (1_000_000_000.0 / config.imu_publish_hz) as u64
    } else {
        0
    };
    let mut last_imu_publish_ns = 0u64;
    let mut has_camera_intrinsics = false;
    let mut last_truth_snapshot_attempt_ns = 0u64;
    let mut truth_source_epoch = 0u64;
    let mut truth_sequence = 0u64;
    let mut truth_snapshot: Option<PathBuf> = None;
    let mut truth_runtime_id = String::new();
    if config.navigation_fixture && config.local_endpoint_records {
        truth_snapshot =
            Some(PathBuf::from(required_env_value("LINGTU_SESSION_ROOT")?).join("slam.status.json"));
        truth_runtime_id = required_env_value("LINGTU_PRODUCT_SESSION_ID")?;
    }

    let mut all_camera_dds: Option<CameraDdsPublisher> = None;
    let mut gnss_dds: Option<GnssDdsWriter> = None;
    let mut joint_state_pub: Option<TypedPublisher<msg::JointState>> = None;
    let mut gnss_validator: Option<GnssStreamValidator> = None;
    let mut measurement_dds: Option<MeasurementDdsWriter> = None;
    let mut measurement_validator = MeasurementStreamValidator::new(
        if config.local_endpoint_records {
            endpoint_product_session_id
        } else {
            &config.measurement_product_session_id
        },
        &config.measurement_session_id,
    );

    while !stop_requested() {
        let record = match read_sensor_record(input) {
            SensorRecordReadStatus::Eof => {
                if require_stop_for_eof && !stop_requested() {
                    eprintln!("sensor endpoint closed before stop was requested");
                    return finish_records(config, dds, &mut scans, &stats, 2);
                }
                return finish_records(config, dds, &mut scans, &stats, 0);
            }
            SensorRecordReadStatus::Error(err) => {
                if stop_requested() {
                    return finish_records(config, dds, &mut scans, &stats, 0);
                }
                eprintln!("stdin record error: {err}");
                return finish_records(config, dds, &mut scans, &stats, 2);
            }
            SensorRecordReadStatus::Ok(rec) => rec,
        };
        accumulate_sensor_record_stats(&record, &mut stats);
        if !accepts(config.stream, record.header.record_type) {
            eprintln!("sensor record does not belong to selected --stream");
            return finish_records(config, dds, &mut scans, &stats, 2);
        }

        if record.header.record_type == SensorRecordType::Gnss {
            let gnss = decode_gnss_payload(&record)?;
            if gnss_validator.is_none() {
                let expected_session = if config.local_endpoint_records {
                    required_env_value("LINGTU_PRODUCT_SESSION_ID")?
                } else {
                    gnss.session_id.clone()
                };
                gnss_validator = Some(GnssStreamValidator::new(expected_session));
            }
            if let Err(err) = gnss_validator.as_mut().unwrap().accept(&gnss) {
                eprintln!("GNSS input rejected: {err}");
                return finish_records(config, dds, &mut scans, &stats, 2);
            }
            if !config.validate_records {
                if gnss_dds.is_none() {
                    let sess = match shared_session {
                        Some(s) => Arc::clone(s),
                        None => Arc::new(BusSession::open(config.domain_id, None)?),
                    };
                    gnss_dds = Some(GnssDdsWriter::with_session(sess)?);
                }
                gnss_dds.as_ref().unwrap().write(&gnss)?;
            }
            continue;
        }

        if record.header.record_type == SensorRecordType::Measurement {
            let measurement = decode_measurement_record(&record)?;
            if sim_lidar.is_some() {
                eprintln!("sim MID-360 publisher accepts cloud records only");
                return finish_records(config, dds, &mut scans, &stats, 2);
            }
            if let Err(err) = measurement_validator.accept(&measurement) {
                eprintln!("measurement input rejected: {err}");
                return finish_records(config, dds, &mut scans, &stats, 2);
            }
            if !config.validate_records {
                if measurement_dds.is_none() {
                    let sess = match shared_session {
                        Some(s) => Arc::clone(s),
                        None => Arc::new(BusSession::open(config.domain_id, None)?),
                    };
                    measurement_dds = Some(MeasurementDdsWriter::with_session(sess)?);
                }
                measurement_dds.as_ref().unwrap().write(&measurement)?;
            }
            continue;
        }

        if record.header.record_type == SensorRecordType::JointState {
            let js = decode_joint_state_payload(&record)?;
            if !config.validate_records {
                if joint_state_pub.is_none() {
                    let sess = match shared_session {
                        Some(s) => Arc::clone(s),
                        None => Arc::new(BusSession::open(config.domain_id, None)?),
                    };
                    joint_state_pub = Some(sess.declare_typed_publisher::<msg::JointState>(
                        topics::ROBOT_JOINT_STATES.wire_key,
                        topics::ROBOT_JOINT_STATES.qos,
                    )?);
                }
                let ts_ns = record.header.timestamp_ns;
                let wire = msg::JointState {
                    header: msg::Header {
                        stamp: msg::Time {
                            sec: (ts_ns / 1_000_000_000) as i32,
                            nanosec: (ts_ns % 1_000_000_000) as u32,
                        },
                        frame_id: "body".to_owned(),
                    },
                    robot_model: js.robot_model,
                    names: js.names,
                    position: js.position,
                    velocity: js.velocity,
                    effort: js.effort,
                };
                joint_state_pub.as_ref().unwrap().publish(&wire)?;
            }
            continue;
        }

        if record.header.record_type == SensorRecordType::SimulationClock {
            if config.validate_records {
                continue;
            }
            let Some(clock_pub) = simulation_clock else {
                eprintln!("simulation clock record requires an IMU or All DDS stream");
                return finish_records(config, dds, &mut scans, &stats, 2);
            };
            clock_pub.publish(record.header.timestamp_ns)?;
            continue;
        }

        let camera = if record.header.record_type == SensorRecordType::Camera {
            let cam = decode_camera_payload(&record)?;
            let seq_val = camera_record::validate_record_sequence(&cam.header, has_camera_intrinsics);
            if seq_val != CameraValidation::Valid {
                eprintln!("stdin record error: {}", seq_val.reason());
                return finish_records(config, dds, &mut scans, &stats, 2);
            }
            has_camera_intrinsics =
                has_camera_intrinsics || cam.header.kind == camera_record::KIND_INTRINSICS;
            Some(cam)
        } else {
            None
        };

        if first_timestamp_ns.is_none() {
            first_timestamp_ns = Some(record.header.timestamp_ns);
            replay_start = Instant::now();
        }
        let relative_ns = record
            .header
            .timestamp_ns
            .saturating_sub(first_timestamp_ns.unwrap());
        let timeline_rate = if config.replay_rate > 0.0 {
            config.replay_rate
        } else {
            1.0
        };
        let scaled_relative_ns = (relative_ns as f64) / timeline_rate;
        if !scaled_relative_ns.is_finite() || scaled_relative_ns > (i64::MAX as f64) {
            eprintln!("stdin record replay timeline overflows steady clock");
            return finish_records(config, dds, &mut scans, &stats, 2);
        }
        let target_deadline = replay_start + Duration::from_nanos(scaled_relative_ns as u64);
        if config.replay_rate > 0.0 && !config.navigation_fixture && !config.validate_records {
            let now = Instant::now();
            if target_deadline > now {
                thread::sleep(target_deadline - now);
            }
        }

        if config.validate_records {
            continue;
        }

        let timestamp_ns = if !config.restamp_stdin_records || config.navigation_fixture {
            record.header.timestamp_ns
        } else {
            replay_restamper.stamp_ns(record.header.timestamp_ns, target_deadline)
        };

        match record.header.record_type {
            SensorRecordType::Cloud => {
                let points = decode_point_payload(&record)?;
                if let Some(sim_pub) = sim_lidar {
                    sim_pub.publish(0, timestamp_ns, &points)?;
                } else {
                    let dds_mod = dds
                        .as_ref()
                        .ok_or_else(|| "lidar DDS publisher unavailable".to_owned())?;
                    dds_mod.publish_raw_packet(0, timestamp_ns, &points)?;
                    for (ts, pts) in scans.submit(timestamp_ns, &points) {
                        dds_mod.publish_cloud(0, ts, &pts)?;
                    }
                }
            }
            SensorRecordType::Imu => {
                if sim_lidar.is_some() {
                    eprintln!("sim MID-360 publisher accepts cloud records only");
                    return finish_records(config, dds, &mut scans, &stats, 2);
                }
                if should_publish_imu(timestamp_ns, imu_min_interval_ns, &mut last_imu_publish_ns) {
                    let imu = decode_imu_payload(&record)?;
                    dds.as_ref()
                        .ok_or_else(|| "IMU DDS publisher unavailable".to_owned())?
                        .publish_imu(timestamp_ns, &imu)?;
                }
            }
            SensorRecordType::OdomPrior => {
                if sim_lidar.is_some() {
                    eprintln!("sim MID-360 publisher accepts cloud records only");
                    return finish_records(config, dds, &mut scans, &stats, 2);
                }
                let prior = decode_odom_prior_payload(&record)?;
                dds.as_mut()
                    .ok_or_else(|| "odom_prior DDS publisher unavailable".to_owned())?
                    .publish_odom_prior(timestamp_ns, &prior)?;
                if let Some(ref snapshot_path) = truth_snapshot {
                    if timestamp_ns > last_truth_snapshot_attempt_ns
                        && (last_truth_snapshot_attempt_ns == 0
                            || timestamp_ns - last_truth_snapshot_attempt_ns >= 50_000_000)
                    {
                        last_truth_snapshot_attempt_ns = timestamp_ns;
                        if truth_source_epoch == 0 {
                            truth_source_epoch = timestamp_ns;
                        }
                        truth_sequence += 1;
                        let mut tmp_os = snapshot_path.as_os_str().to_os_string();
                        tmp_os.push(".tmp");
                        let temporary = PathBuf::from(tmp_os);
                        {
                            let mut out = File::create(&temporary)
                                .map_err(|_| "truth status snapshot write failed".to_owned())?;
                            let body = truth_status_snapshot(
                                timestamp_ns,
                                &prior,
                                &truth_runtime_id,
                                truth_source_epoch,
                                truth_sequence,
                            );
                            out.write_all(body.as_bytes())
                                .and_then(|_| out.flush())
                                .map_err(|_| "truth status snapshot write failed".to_owned())?;
                        }
                        if let Err(err) = replace_snapshot_file(&temporary, snapshot_path) {
                            eprintln!(
                                "truth status snapshot publish failed: error={} {err}",
                                err.raw_os_error().unwrap_or(-1)
                            );
                        }
                    }
                }
            }
            SensorRecordType::RegisteredCloud | SensorRecordType::RegisteredCloudWithOrigin => {
                if sim_lidar.is_some() {
                    eprintln!("sim MID-360 publisher accepts cloud records only");
                    return finish_records(config, dds, &mut scans, &stats, 2);
                }
                if !config.navigation_fixture {
                    eprintln!("stdin registered cloud requires --navigation-fixture");
                    return finish_records(config, dds, &mut scans, &stats, 2);
                }
                let points = decode_point_payload(&record)?;
                let origin = decode_sensor_origin(&record)?;
                dds.as_mut()
                    .ok_or_else(|| "registered_cloud DDS publisher unavailable".to_owned())?
                    .publish_registered_cloud(timestamp_ns, &points, origin)?;
            }
            SensorRecordType::Camera => {
                if sim_lidar.is_some() || (dds.is_none() && camera_dds.is_none()) {
                    eprintln!("camera records require the canonical DDS sensor publisher");
                    return finish_records(config, dds, &mut scans, &stats, 2);
                }
                if camera_dds.is_none() && all_camera_dds.is_none() {
                    let sess = match shared_session {
                        Some(s) => Arc::clone(s),
                        None => Arc::new(BusSession::open(config.domain_id, None)?),
                    };
                    all_camera_dds = Some(CameraDdsPublisher::new(
                        sess,
                        config.camera_frame.clone(),
                    )?);
                }
                let cam_pub = camera_dds.or(all_camera_dds.as_ref()).unwrap();
                cam_pub.publish(timestamp_ns, camera.unwrap())?;
            }
            SensorRecordType::SimulationClock
            | SensorRecordType::Gnss
            | SensorRecordType::Measurement
            | SensorRecordType::JointState => {}
        }
    }
    finish_records(config, dds, &mut scans, &stats, 0)
}

fn run(config: &CliConfig) -> Result<u8, String> {
    let mut endpoint_pair = None;
    if config.local_endpoint_records {
        let contract = endpoint_contract(config.stream)?;
        let proc_env = load_run_plan_process_environment(&EndpointFiles {
            readiness_basename: contract.readiness.to_owned(),
            auth_basename: contract.auth.to_owned(),
        })
        .map_err(|e| e.0)?;
        endpoint_pair = Some((contract, proc_env));
    }

    let ready_file = ReadyFile::new(config.ready_file.clone());
    let shared_session = if config.dds {
        Some(Arc::new(BusSession::open(config.domain_id, None)?))
    } else {
        None
    };
    let mut dds: Option<LidarDdsModule> = None;
    let mut sim_lidar: Option<SimLidarRawFramePublisher> = None;
    let mut camera_dds: Option<CameraDdsPublisher> = None;
    let mut simulation_clock: Option<SimulationClockDdsPublisher> = None;

    if let Some(ref session) = shared_session {
        if config.sim_lidar_raw_frame {
            sim_lidar = Some(SimLidarRawFramePublisher::new(
                Arc::clone(session),
                config.lidar_frame.clone(),
            )?);
        } else if config.stream != Stream::Camera {
            let output = match config.stream {
                Stream::Lidar => DdsOutput::Lidar,
                Stream::Imu => DdsOutput::Imu,
                Stream::All | Stream::Camera => DdsOutput::All,
            };
            let map_identity = if config.navigation_fixture {
                Some(navigation_fixture_map_identity()?)
            } else {
                None
            };
            dds = Some(LidarDdsModule::with_session(
                Arc::clone(session),
                config.lidar_frame.clone(),
                config.imu_frame.clone(),
                config.navigation_fixture,
                output,
                !config.local_endpoint_records,
                map_identity,
            )?);
        } else {
            camera_dds = Some(CameraDdsPublisher::new(
                Arc::clone(session),
                config.camera_frame.clone(),
            )?);
        }

        if matches!(config.stream, Stream::Imu | Stream::All) {
            simulation_clock = Some(SimulationClockDdsPublisher::new(Arc::clone(session))?);
        }
    }

    ready_file.mark_ready(if config.sim_lidar_raw_frame {
        topics::SIM_LIDAR_RAW_FRAME.wire_key
    } else {
        ""
    })?;

    if let Some((contract, proc_env)) = endpoint_pair {
        let mut server = LocalEndpointServer::new(ServerConfig {
            role: contract.role.to_owned(),
            protocol: SENSOR_ENDPOINT_PROTOCOL.to_owned(),
            product_session_id: proc_env.product_session_id.clone(),
            readiness_path: proc_env.readiness_path.clone(),
            auth_file_name: proc_env.auth_file_name.clone(),
        })
        .map_err(|e| e.to_string())?;
        server.start().map_err(|e| e.to_string())?;
        let mut stream: Option<ClientStream> = None;
        while !stop_requested() && stream.is_none() {
            match server.accept_authenticated(Duration::from_millis(250)) {
                Ok(client) => stream = Some(client),
                Err(EndpointError::Timeout(_)) => continue,
                Err(err) => return Err(err.to_string()),
            }
        }
        let Some(client) = stream else {
            return Ok(0);
        };
        let mut reader = EndpointReader::new(client);
        return run_records(
            config,
            shared_session.as_ref(),
            &mut dds,
            sim_lidar.as_ref(),
            camera_dds.as_ref(),
            simulation_clock.as_ref(),
            &mut reader,
            true,
            &proc_env.product_session_id,
        );
    }

    let stdin = io::stdin();
    let mut reader = stdin.lock();
    run_records(
        config,
        shared_session.as_ref(),
        &mut dds,
        sim_lidar.as_ref(),
        camera_dds.as_ref(),
        simulation_clock.as_ref(),
        &mut reader,
        false,
        "",
    )
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    let config = match parse_args(&args) {
        Ok(c) => c,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::from(2);
        }
    };
    if config.show_help {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    install_stop_signal_handlers();
    match run(&config) {
        Ok(code) => ExitCode::from(code),
        Err(err) => {
            eprintln!("sensor_publisher failed: {err}");
            ExitCode::FAILURE
        }
    }
}
