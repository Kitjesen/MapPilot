//! Pure-Rust native topic readiness probe over `lingtu_zenoh_bus`.
//!
//! Matches the CLI flags, exit codes, JSON schema, table output, and topic
//! contract coverage of `tools/diagnostics/dds_probe.cpp` directly on top of
//! `lingtu_zenoh_bus`'s native Rust API (no C++ FFI round-trip).

use std::fmt::Write as _;
use std::process::ExitCode;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use lingtu_zenoh_bus::generated::messages::{
    Bool, CameraInfo, DriverControlState, ExplorationExecutionGrid, FinalVelocityCommand, Float32,
    GnssFix, GnssStatus, Image, Imu, LivoxFrame, MapCloudLayer, MapCollisionLayer, MapGrid,
    MapObservation, MapRuntimeState, MapScene, OccupancyGrid, Odometry, Path, PointCloud2,
    PoseStamped, RelocalizationRequest, RelocalizationResponse, SlamMapSnapshotAck,
    SlamMapSnapshotRequest, TFMessage, Text,
};
use lingtu_zenoh_bus::generated::topics::{self, TopicContract};
use lingtu_zenoh_bus::{BusSession, CdrDecode, ConnectivityInfo, TypedSubscriber};

#[derive(Debug, Clone, Default)]
struct TopicStats {
    label: String,
    topic: &'static str,
    wire_topic: &'static str,
    samples: u64,
    first_ts: f64,
    last_ts: f64,
    first_steady_s: f64,
    last_steady_s: f64,
    max_gap_s: f64,
    frame_id: String,
    points: Option<i64>,
    has_map_identity: bool,
    reset_epoch: u64,
    observation_sequence: u64,
    generation: u64,
    has_live: bool,
    live: bool,
    dropped: u64,
    shm_received: u64,
    net_received: u64,
}

impl TopicStats {
    fn new(label: String, topic: &'static str, wire_topic: &'static str) -> Self {
        Self {
            label,
            topic,
            wire_topic,
            ..Self::default()
        }
    }

    fn hz(&self) -> f64 {
        if self.samples < 2 || self.last_steady_s <= self.first_steady_s {
            return 0.0;
        }
        (self.samples - 1) as f64 / (self.last_steady_s - self.first_steady_s)
    }

    fn record_sample_timing(&mut self, wall_now: f64, steady_now: f64) {
        if self.samples == 0 {
            self.first_ts = wall_now;
            self.first_steady_s = steady_now;
        } else {
            self.max_gap_s = self.max_gap_s.max(steady_now - self.last_steady_s);
        }
        self.samples += 1;
        self.last_ts = wall_now;
        self.last_steady_s = steady_now;
    }

    fn observe_map_identity(
        &mut self,
        reset_epoch: u64,
        observation_sequence: u64,
        generation: u64,
        has_live: bool,
        live: bool,
    ) {
        self.has_map_identity = true;
        self.reset_epoch = reset_epoch;
        self.observation_sequence = observation_sequence;
        self.generation = generation;
        self.has_live = has_live;
        self.live = live;
    }
}

fn wall_seconds() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

fn occupied_cells(layer: &MapCollisionLayer) -> i64 {
    layer
        .inflated_occupied_bits
        .iter()
        .map(|bits| i64::from(bits.count_ones()))
        .sum()
}

trait ObserveMsg: CdrDecode {
    fn observe(&self, stats: &mut TopicStats);
}

impl ObserveMsg for LivoxFrame {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.point_num));
    }
}

impl ObserveMsg for Imu {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
    }
}

impl ObserveMsg for Odometry {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
    }
}

impl ObserveMsg for PointCloud2 {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.width) * i64::from(self.height));
    }
}

impl ObserveMsg for Image {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.width) * i64::from(self.height));
    }
}

impl ObserveMsg for CameraInfo {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.width) * i64::from(self.height));
    }
}

impl ObserveMsg for GnssFix {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
    }
}

impl ObserveMsg for GnssStatus {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
    }
}

impl ObserveMsg for DriverControlState {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
    }
}

impl ObserveMsg for Float32 {
    fn observe(&self, _stats: &mut TopicStats) {}
}

impl ObserveMsg for Bool {
    fn observe(&self, _stats: &mut TopicStats) {}
}

impl ObserveMsg for Text {
    fn observe(&self, _stats: &mut TopicStats) {}
}

impl ObserveMsg for Path {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(self.poses.len() as i64);
    }
}

impl ObserveMsg for PoseStamped {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
    }
}

impl ObserveMsg for OccupancyGrid {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.info.width) * i64::from(self.info.height));
    }
}

impl ObserveMsg for FinalVelocityCommand {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clear();
        stats.frame_id.push_str("body");
    }
}

impl ObserveMsg for TFMessage {
    fn observe(&self, stats: &mut TopicStats) {
        stats.points = Some(self.transforms.len() as i64);
    }
}

impl ObserveMsg for MapObservation {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.scan.width) * i64::from(self.scan.height));
        stats.observe_map_identity(self.reset_epoch, self.observation_sequence, 0, false, false);
    }
}

impl ObserveMsg for MapRuntimeState {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(self.live_points as i64);
        stats.observe_map_identity(
            self.reset_epoch,
            self.observation_sequence,
            self.generation,
            true,
            self.live,
        );
    }
}

impl ObserveMsg for MapCloudLayer {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.cloud.width) * i64::from(self.cloud.height));
        stats.observe_map_identity(
            self.reset_epoch,
            self.observation_sequence,
            self.generation,
            true,
            self.live,
        );
    }
}

impl ObserveMsg for MapCollisionLayer {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(occupied_cells(self));
        stats.observe_map_identity(
            self.reset_epoch,
            self.observation_sequence,
            self.generation,
            true,
            self.live,
        );
    }
}

impl ObserveMsg for MapGrid {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(self.data.len() as i64);
        stats.observe_map_identity(
            self.reset_epoch,
            self.observation_sequence,
            self.generation,
            true,
            self.live,
        );
    }
}

impl ObserveMsg for MapScene {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(
            i64::from(self.voxel_cloud.cloud.width) * i64::from(self.voxel_cloud.cloud.height),
        );
        stats.observe_map_identity(
            self.reset_epoch,
            self.observation_sequence,
            self.generation,
            true,
            self.live,
        );
    }
}

impl ObserveMsg for ExplorationExecutionGrid {
    fn observe(&self, stats: &mut TopicStats) {
        stats.frame_id.clone_from(&self.header.frame_id);
        stats.points = Some(i64::from(self.info.width) * i64::from(self.info.height));
        stats.observe_map_identity(self.reset_epoch, 0, self.generation, true, self.live);
    }
}

impl ObserveMsg for SlamMapSnapshotRequest {
    fn observe(&self, _stats: &mut TopicStats) {}
}

impl ObserveMsg for SlamMapSnapshotAck {
    fn observe(&self, _stats: &mut TopicStats) {}
}

impl ObserveMsg for RelocalizationRequest {
    fn observe(&self, _stats: &mut TopicStats) {}
}

impl ObserveMsg for RelocalizationResponse {
    fn observe(&self, _stats: &mut TopicStats) {}
}

trait ProbeReader {
    fn drain(&mut self, start: Instant) -> Result<(), String>;
    fn stats(&self) -> &TopicStats;
}

struct TypedProbeReader<T: ObserveMsg> {
    sub: TypedSubscriber<T>,
    stats: TopicStats,
}

impl<T: ObserveMsg> ProbeReader for TypedProbeReader<T> {
    fn drain(&mut self, start: Instant) -> Result<(), String> {
        for _ in 0..64 {
            let Some((msg, _recv_ns)) = self.sub.take()? else {
                break;
            };
            self.stats
                .record_sample_timing(wall_seconds(), start.elapsed().as_secs_f64());
            msg.observe(&mut self.stats);
        }
        let sub_stats = self.sub.stats();
        self.stats.dropped = sub_stats.dropped;
        self.stats.shm_received = sub_stats.shm_received;
        self.stats.net_received = sub_stats.net_received;
        Ok(())
    }

    fn stats(&self) -> &TopicStats {
        &self.stats
    }
}

type ReaderFactory =
    fn(&BusSession, &'static TopicContract, String) -> Result<Box<dyn ProbeReader>, String>;

fn make_typed_reader<T: ObserveMsg + 'static>(
    session: &BusSession,
    contract: &'static TopicContract,
    label: String,
) -> Result<Box<dyn ProbeReader>, String> {
    let sub = session.declare_typed_subscriber::<T>(contract.wire_key, contract.qos)?;
    Ok(Box::new(TypedProbeReader {
        sub,
        stats: TopicStats::new(label, contract.topic, contract.wire_key),
    }))
}

struct TopicSpec {
    contract: &'static TopicContract,
    factory: ReaderFactory,
}

const SPECS: &[TopicSpec] = &[
    TopicSpec { contract: &topics::LIDAR_SCAN, factory: make_typed_reader::<LivoxFrame> },
    TopicSpec { contract: &topics::RAW_LIDAR_PACKET, factory: make_typed_reader::<LivoxFrame> },
    TopicSpec { contract: &topics::IMU, factory: make_typed_reader::<Imu> },
    TopicSpec { contract: &topics::ODOM_PRIOR, factory: make_typed_reader::<Odometry> },
    TopicSpec { contract: &topics::DRIVER_ODOMETRY, factory: make_typed_reader::<Odometry> },
    TopicSpec { contract: &topics::DRIVER_CONTROL_STATE, factory: make_typed_reader::<DriverControlState> },
    TopicSpec { contract: &topics::ODOMETRY, factory: make_typed_reader::<Odometry> },
    TopicSpec { contract: &topics::STATE_ESTIMATION_AT_SCAN, factory: make_typed_reader::<Odometry> },
    TopicSpec { contract: &topics::REGISTERED_CLOUD, factory: make_typed_reader::<PointCloud2> },
    TopicSpec { contract: &topics::MAP_OBSERVATION, factory: make_typed_reader::<MapObservation> },
    TopicSpec { contract: &topics::MAP_CLOUD, factory: make_typed_reader::<PointCloud2> },
    TopicSpec { contract: &topics::CUMULATIVE_MAP_CLOUD, factory: make_typed_reader::<PointCloud2> },
    TopicSpec { contract: &topics::SAVED_MAP_CLOUD, factory: make_typed_reader::<PointCloud2> },
    TopicSpec { contract: &topics::MAPS_STATE, factory: make_typed_reader::<MapRuntimeState> },
    TopicSpec { contract: &topics::MAPS_LIVE_CLOUD, factory: make_typed_reader::<MapCloudLayer> },
    TopicSpec { contract: &topics::MAPS_VOXEL_CLOUD, factory: make_typed_reader::<MapCloudLayer> },
    TopicSpec { contract: &topics::MAPS_LOCAL_COLLISION, factory: make_typed_reader::<MapCollisionLayer> },
    TopicSpec { contract: &topics::MAPS_ACCUMULATED_CLOUD, factory: make_typed_reader::<MapCloudLayer> },
    TopicSpec { contract: &topics::MAPS_OCCUPANCY, factory: make_typed_reader::<MapGrid> },
    TopicSpec { contract: &topics::MAPS_ELEVATION, factory: make_typed_reader::<MapGrid> },
    TopicSpec { contract: &topics::MAPS_ESDF, factory: make_typed_reader::<MapGrid> },
    TopicSpec { contract: &topics::MAPS_SCENE, factory: make_typed_reader::<MapScene> },
    TopicSpec { contract: &topics::CAMERA_COLOR, factory: make_typed_reader::<Image> },
    TopicSpec { contract: &topics::CAMERA_DEPTH, factory: make_typed_reader::<Image> },
    TopicSpec { contract: &topics::CAMERA_INFO, factory: make_typed_reader::<CameraInfo> },
    TopicSpec { contract: &topics::GNSS_FIX, factory: make_typed_reader::<GnssFix> },
    TopicSpec { contract: &topics::GNSS_STATUS, factory: make_typed_reader::<GnssStatus> },
    TopicSpec { contract: &topics::GNSS_ODOM, factory: make_typed_reader::<Odometry> },
    TopicSpec { contract: &topics::SLAM_MAP_SNAPSHOT_REQUEST, factory: make_typed_reader::<SlamMapSnapshotRequest> },
    TopicSpec { contract: &topics::SLAM_MAP_SNAPSHOT_ACK, factory: make_typed_reader::<SlamMapSnapshotAck> },
    TopicSpec { contract: &topics::SLAM_RELOCALIZATION_REQUEST, factory: make_typed_reader::<RelocalizationRequest> },
    TopicSpec { contract: &topics::SLAM_RELOCALIZATION_RESPONSE, factory: make_typed_reader::<RelocalizationResponse> },
    TopicSpec { contract: &topics::LOCALIZATION_QUALITY, factory: make_typed_reader::<Float32> },
    TopicSpec { contract: &topics::LOCALIZATION_HEALTH, factory: make_typed_reader::<Text> },
    TopicSpec { contract: &topics::GLOBAL_PATH, factory: make_typed_reader::<Path> },
    TopicSpec { contract: &topics::LOCAL_PATH, factory: make_typed_reader::<Path> },
    TopicSpec { contract: &topics::NAV_WAY_POINT, factory: make_typed_reader::<PoseStamped> },
    TopicSpec { contract: &topics::SEMANTIC_INSTRUCTION, factory: make_typed_reader::<Text> },
    TopicSpec { contract: &topics::TRAVERSABILITY, factory: make_typed_reader::<OccupancyGrid> },
    TopicSpec { contract: &topics::MAP_CLEARING, factory: make_typed_reader::<Bool> },
    TopicSpec { contract: &topics::CLOUD_CLEARING, factory: make_typed_reader::<Bool> },
    TopicSpec { contract: &topics::CMD_VEL, factory: make_typed_reader::<FinalVelocityCommand> },
    TopicSpec { contract: &topics::EXPLORATION_GRID, factory: make_typed_reader::<OccupancyGrid> },
    TopicSpec {
        contract: &topics::EXPLORATION_EXECUTION_SNAPSHOT,
        factory: make_typed_reader::<ExplorationExecutionGrid>,
    },
    TopicSpec { contract: &topics::TF, factory: make_typed_reader::<TFMessage> },
    TopicSpec { contract: &topics::TF_STATIC, factory: make_typed_reader::<TFMessage> },
];

fn normalize_topic(input: &str) -> String {
    if input.starts_with("rt/") || input.starts_with('/') {
        input.to_owned()
    } else {
        format!("/{input}")
    }
}

fn find_spec(input: &str) -> Option<&'static TopicSpec> {
    let value = normalize_topic(input);
    if let Some(spec) = SPECS
        .iter()
        .find(|s| value == s.contract.topic || value == s.contract.wire_key)
    {
        return Some(spec);
    }
    let wire = if value.starts_with('/') {
        format!("rt{value}")
    } else {
        format!("rt/{value}")
    };
    SPECS.iter().find(|s| wire == s.contract.wire_key)
}

fn json_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    for ch in input.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out
}

fn format_table(stats_list: &[&TopicStats], now: f64) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "{:<36}{:>8}{:>8} {:<16}{:>9}{:>8}",
        "topic", "samples", "hz", "frame", "points", "age_s"
    );
    for item in stats_list {
        let age = if item.last_ts > 0.0 {
            now - item.last_ts
        } else {
            0.0
        };
        let points = item.points.map(|p| p.to_string()).unwrap_or_default();
        let frame: String = item.frame_id.chars().take(16).collect();
        let _ = writeln!(
            out,
            "{:<36}{:>8}{:>8.2} {:<16}{:>9}{:>8.2}",
            item.label,
            item.samples,
            item.hz(),
            frame,
            points,
            age
        );
    }
    out
}

fn format_json(stats_list: &[&TopicStats]) -> String {
    let mut out = String::from("[");
    for (i, item) in stats_list.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"topic\":\"{}\",\"canonical_topic\":\"{}\",\"wire_topic\":\"{}\",\"samples\":{},\"hz\":{:.6},\"first_ts\":{:.6},\"last_ts\":{:.6},\"max_gap_s\":{:.6},\"frame_id\":\"{}\"",
            json_escape(&item.label),
            json_escape(item.topic),
            json_escape(item.wire_topic),
            item.samples,
            item.hz(),
            item.first_ts,
            item.last_ts,
            item.max_gap_s,
            json_escape(&item.frame_id),
        );
        if let Some(points) = item.points {
            let _ = write!(out, ",\"points\":{points}");
        }
        if item.has_map_identity {
            let _ = write!(
                out,
                ",\"reset_epoch\":{},\"observation_sequence\":{},\"generation\":{}",
                item.reset_epoch, item.observation_sequence, item.generation
            );
        }
        if item.has_live {
            let _ = write!(out, ",\"live\":{}", if item.live { "true" } else { "false" });
        }
        let _ = write!(
            out,
            ",\"dropped\":{},\"shm_received\":{},\"net_received\":{}",
            item.dropped, item.shm_received, item.net_received
        );
        out.push('}');
    }
    out.push_str("]\n");
    out
}

fn format_connectivity_table(info: &ConnectivityInfo) -> String {
    let mut out = String::new();
    let _ = writeln!(
        out,
        "zid={} shm_enabled={} shm_pool_bytes={} transports={} shm_transports={} links={}",
        info.zid,
        info.shm_enabled,
        info.shm_pool_bytes,
        info.transport_count,
        info.shm_transport_count,
        info.links.len()
    );
    for link in &info.links {
        let _ = writeln!(
            out,
            "  peer={} src={} dst={} mtu={} shm={}",
            link.peer_zid, link.src, link.dst, link.mtu, link.is_shm
        );
    }
    out
}

fn format_connectivity_json(info: &ConnectivityInfo) -> String {
    let mut out = String::new();
    let _ = write!(
        out,
        "{{\"zid\":\"{}\",\"shm_enabled\":{},\"shm_pool_bytes\":{},\"transport_count\":{},\"shm_transport_count\":{},\"links\":[",
        json_escape(&info.zid),
        if info.shm_enabled { "true" } else { "false" },
        info.shm_pool_bytes,
        info.transport_count,
        info.shm_transport_count
    );
    for (idx, link) in info.links.iter().enumerate() {
        if idx > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"peer_zid\":\"{}\",\"src\":\"{}\",\"dst\":\"{}\",\"mtu\":{},\"is_shm\":{}}}",
            json_escape(&link.peer_zid),
            json_escape(&link.src),
            json_escape(&link.dst),
            link.mtu,
            if link.is_shm { "true" } else { "false" }
        );
    }
    out.push_str("]}\n");
    out
}

#[derive(Debug, PartialEq)]
enum CliAction {
    Help,
    Run(CliConfig),
}

#[derive(Debug, PartialEq)]
struct CliConfig {
    seconds: f64,
    domain_id: i32,
    json: bool,
    connectivity: bool,
    requested: Vec<String>,
}

fn default_topics() -> Vec<String> {
    vec![
        topics::LIDAR_SCAN.topic.to_owned(),
        topics::IMU.topic.to_owned(),
        topics::ODOMETRY.topic.to_owned(),
        topics::REGISTERED_CLOUD.topic.to_owned(),
        topics::MAP_CLOUD.topic.to_owned(),
        topics::LOCALIZATION_HEALTH.topic.to_owned(),
    ]
}

fn parse_args<I>(args: I) -> Result<CliAction, String>
where
    I: IntoIterator<Item = String>,
{
    let mut seconds = 10.0_f64;
    let mut domain_id = 0_i32;
    let mut json = false;
    let mut connectivity = false;
    let mut requested = Vec::new();
    let mut iter = args.into_iter();

    while let Some(arg) = iter.next() {
        match arg.as_str() {
            "--seconds" => {
                let raw = iter
                    .next()
                    .ok_or_else(|| "missing value for --seconds".to_owned())?;
                let parsed = raw
                    .parse::<f64>()
                    .map_err(|_| format!("invalid value for --seconds: {raw}"))?;
                if !parsed.is_finite() {
                    return Err(format!("invalid value for --seconds: {raw}"));
                }
                seconds = parsed;
            }
            "--domain" => {
                let raw = iter
                    .next()
                    .ok_or_else(|| "missing value for --domain".to_owned())?;
                domain_id = raw
                    .parse::<i32>()
                    .map_err(|_| format!("invalid value for --domain: {raw}"))?;
            }
            "--json" => {
                json = true;
            }
            "--connectivity" => {
                connectivity = true;
            }
            "-h" | "--help" => {
                return Ok(CliAction::Help);
            }
            _ => requested.push(arg),
        }
    }

    if requested.is_empty() && !connectivity {
        requested = default_topics();
    }

    Ok(CliAction::Run(CliConfig {
        seconds,
        domain_id,
        json,
        connectivity,
        requested,
    }))
}

fn run_probe(cfg: &CliConfig) -> Result<u8, (u8, String)> {
    let mut specs = Vec::with_capacity(cfg.requested.len());
    for name in &cfg.requested {
        let Some(spec) = find_spec(name) else {
            return Err((2, format!("no typed DDS contract for {name}")));
        };
        specs.push((name.clone(), spec));
    }

    // Session is declared before readers so every subscriber drops before session close.
    let session = BusSession::open(cfg.domain_id, None)
        .map_err(|e| (3, format!("lingtu_dds_probe failed: {e}")))?;

    if cfg.connectivity && specs.is_empty() {
        let wait_s = cfg.seconds.min(0.25).max(0.0);
        if wait_s > 0.0 {
            thread::sleep(Duration::from_secs_f64(wait_s));
        }
        let info = session.connectivity();
        if cfg.json {
            print!("{}", format_connectivity_json(&info));
        } else {
            print!("{}", format_connectivity_table(&info));
        }
        return Ok(0);
    }

    let mut readers = Vec::with_capacity(specs.len());
    for (label, spec) in specs {
        let reader = (spec.factory)(&session, spec.contract, label)
            .map_err(|e| (3, format!("lingtu_dds_probe failed: {e}")))?;
        readers.push(reader);
    }

    let start = Instant::now();
    let window = if cfg.seconds > 0.0 {
        Duration::from_secs_f64(cfg.seconds)
    } else {
        Duration::ZERO
    };
    let deadline = start + window;
    while Instant::now() < deadline {
        for reader in &mut readers {
            reader
                .drain(start)
                .map_err(|e| (3, format!("lingtu_dds_probe failed: {e}")))?;
        }
        thread::sleep(Duration::from_millis(20));
    }

    let stats_refs: Vec<&TopicStats> = readers.iter().map(|r| r.stats()).collect();
    if cfg.json {
        print!("{}", format_json(&stats_refs));
    } else {
        print!("{}", format_table(&stats_refs, wall_seconds()));
        if cfg.connectivity {
            print!("\n{}", format_connectivity_table(&session.connectivity()));
        }
    }

    let ok = stats_refs.iter().all(|s| s.samples > 0);
    Ok(if ok { 0 } else { 1 })
}

fn main() -> ExitCode {
    match parse_args(std::env::args().skip(1)) {
        Ok(CliAction::Help) => {
            println!("usage: lingtu_dds_probe [--seconds N] [--domain N] [--json] [--connectivity] [topics...]");
            ExitCode::SUCCESS
        }
        Ok(CliAction::Run(cfg)) => match run_probe(&cfg) {
            Ok(code) => ExitCode::from(code),
            Err((code, msg)) => {
                eprintln!("{msg}");
                ExitCode::from(code)
            }
        },
        Err(msg) => {
            eprintln!("{msg}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_zenoh_bus::generated::messages::Header;
    use lingtu_zenoh_bus::LinkInfo;

    #[test]
    fn parse_cli_defaults_and_flags() {
        let action = parse_args(Vec::<String>::new()).unwrap();
        let CliAction::Run(cfg) = action else {
            panic!("expected Run");
        };
        assert_eq!(cfg.seconds, 10.0);
        assert_eq!(cfg.domain_id, 0);
        assert!(!cfg.json);
        assert!(!cfg.connectivity);
        assert_eq!(cfg.requested.len(), 6);
        assert_eq!(cfg.requested[0], "/lidar/raw_frame");
        assert_eq!(cfg.requested[5], "/slam/localization_health");

        let help = parse_args(["--help".to_owned()]).unwrap();
        assert_eq!(help, CliAction::Help);

        let custom = parse_args([
            "--seconds".to_owned(),
            "0.5".to_owned(),
            "--domain".to_owned(),
            "7".to_owned(),
            "--json".to_owned(),
            "rt/nav/cmd_vel".to_owned(),
        ])
        .unwrap();
        assert_eq!(
            custom,
            CliAction::Run(CliConfig {
                seconds: 0.5,
                domain_id: 7,
                json: true,
                connectivity: false,
                requested: vec!["rt/nav/cmd_vel".to_owned()],
            })
        );

        let conn_only = parse_args(["--connectivity".to_owned(), "--json".to_owned()]).unwrap();
        assert_eq!(
            conn_only,
            CliAction::Run(CliConfig {
                seconds: 10.0,
                domain_id: 0,
                json: true,
                connectivity: true,
                requested: Vec::new(),
            })
        );

        assert!(parse_args(["--seconds".to_owned()]).is_err());
        assert!(parse_args(["--domain".to_owned(), "abc".to_owned()]).is_err());
    }

    #[test]
    fn formats_connectivity_json_contract() {
        let info = ConnectivityInfo {
            zid: "abc123".to_owned(),
            shm_enabled: true,
            shm_pool_bytes: 4 * 1024 * 1024,
            transport_count: 1,
            shm_transport_count: 1,
            links: vec![LinkInfo {
                peer_zid: "peer1".to_owned(),
                src: "unixsock-stream//tmp/a.sock".to_owned(),
                dst: "unixsock-stream//tmp/b.sock".to_owned(),
                mtu: 65535,
                is_shm: true,
            }],
        };
        let json = format_connectivity_json(&info);
        assert!(json.contains("\"zid\":\"abc123\""));
        assert!(json.contains("\"shm_enabled\":true"));
        assert!(json.contains("\"transport_count\":1"));
        assert!(json.contains("\"shm_transport_count\":1"));
        assert!(json.contains("\"peer_zid\":\"peer1\""));
        assert!(json.contains("\"is_shm\":true"));
    }

    #[test]
    fn spec_lookup_matches_canonical_wire_and_bare_names() {
        assert_eq!(SPECS.len(), 46);
        assert_eq!(
            find_spec("/lidar/raw_frame").unwrap().contract.wire_key,
            "rt/lidar/raw_frame"
        );
        assert_eq!(
            find_spec("rt/lidar/raw_frame").unwrap().contract.topic,
            "/lidar/raw_frame"
        );
        assert_eq!(
            find_spec("lidar/raw_frame").unwrap().contract.wire_key,
            "rt/lidar/raw_frame"
        );
        assert_eq!(
            find_spec("camera/color").unwrap().contract.wire_key,
            "rt/camera/color"
        );
        assert!(find_spec("/maps/local_collision").is_some());
        assert!(find_spec("rt/nav/exploration_execution_snapshot").is_some());
        assert!(find_spec("rt/slam/map_command").is_some());
        assert!(find_spec("rt/slam/map_event").is_some());
        assert!(find_spec("rt/nav/dog_odometry").is_none());
    }

    #[test]
    fn observe_and_json_formatting_match_contract() {
        let mut stats = TopicStats::new(
            "rt/maps/local_collision".to_owned(),
            topics::MAPS_LOCAL_COLLISION.topic,
            topics::MAPS_LOCAL_COLLISION.wire_key,
        );
        let msg = MapCollisionLayer {
            header: Header {
                frame_id: "map\"0".to_owned(),
                ..Header::default()
            },
            reset_epoch: 3,
            observation_sequence: 42,
            generation: 9,
            live: true,
            inflated_occupied_bits: vec![0b1010_0101, 0b1111_0000],
            ..MapCollisionLayer::default()
        };
        stats.record_sample_timing(100.0, 1.0);
        msg.observe(&mut stats);
        stats.record_sample_timing(100.5, 1.5);
        msg.observe(&mut stats);

        assert_eq!(stats.samples, 2);
        assert!((stats.hz() - 2.0).abs() < 1e-9);
        assert!((stats.max_gap_s - 0.5).abs() < 1e-9);
        assert_eq!(stats.points, Some(8));

        let json = format_json(&[&stats]);
        assert!(json.contains("\"topic\":\"rt/maps/local_collision\""));
        assert!(json.contains("\"canonical_topic\":\"/maps/local_collision\""));
        assert!(json.contains("\"wire_topic\":\"rt/maps/local_collision\""));
        assert!(json.contains("\"frame_id\":\"map\\\"0\""));
        assert!(json.contains("\"points\":8"));
        assert!(json.contains("\"reset_epoch\":3"));
        assert!(json.contains("\"observation_sequence\":42"));
        assert!(json.contains("\"generation\":9"));
        assert!(json.contains("\"live\":true"));
        assert!(json.contains("\"max_gap_s\":0.500000"));
    }

    #[test]
    fn live_zenoh_roundtrip_receives_samples() {
        let domain_id = 179;
        let session = BusSession::open(domain_id, None).expect("open zenoh session");
        let spec = find_spec("rt/nav/cmd_vel").unwrap();
        let mut reader = (spec.factory)(&session, spec.contract, "rt/nav/cmd_vel".to_owned())
            .expect("create reader");
        let publisher = session
            .declare_typed_publisher::<FinalVelocityCommand>(
                spec.contract.wire_key,
                spec.contract.qos,
            )
            .expect("create publisher");

        let start = Instant::now();
        for seq in 1..=3 {
            let cmd = FinalVelocityCommand {
                output_seq: seq,
                ..FinalVelocityCommand::default()
            };
            publisher.publish(&cmd).expect("publish");
            thread::sleep(Duration::from_millis(15));
            reader.drain(start).expect("drain");
        }
        let deadline = Instant::now() + Duration::from_millis(300);
        while reader.stats().samples < 3 && Instant::now() < deadline {
            reader.drain(start).expect("drain");
            thread::sleep(Duration::from_millis(10));
        }
        assert!(reader.stats().samples >= 1);
        assert_eq!(reader.stats().frame_id, "body");
        assert!(reader.stats().points.is_none());
    }
}
