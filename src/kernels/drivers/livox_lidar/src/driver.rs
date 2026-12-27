//! Pure-Rust UDP Livox SDK2 driver for MID-360, MID-360S, and HAP devices.
//!
//! Handles broadcast/directed discovery (`0x0000`), firmware-type query (`0x0101`),
//! host IP/port routing + work-mode/IMU/parameter configuration (`0x0100`),
//! and low-latency point-cloud + IMU packet ingestion.

use std::collections::HashMap;
use std::io::{self, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicU32, AtomicU64, AtomicU8, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::clock::{
    FallbackTimestampClock, ImuRateLimiter, PacketTimestampAction, PacketTimestampClock,
    PacketTimestampSource, PacketTimestampStream, ScanAccumulator, SingleLidarHandleGuard,
    StreamExitState,
};
use crate::config::{LidarEndpointConfig, LivoxConfig};
use crate::dds::LidarDdsModule;
use crate::protocol::{
    build_hap_host_cfg_payload, build_imu_enable_payload, build_install_attitude_payload,
    build_mid360_host_cfg_payload, build_pattern_mode_payload, build_pcl_data_type_payload,
    build_work_mode_payload, decode_cmd_frame, encode_cmd_frame, encode_query_keys,
    handle_from_ipv4, is_mid360_family, parse_ethernet_packet_into, AsyncControlAck, CmdFrame,
    DetectionAck, DiagInternalInfoAck, ParsedDataRef, CMD_ID_GET_INTERNAL_INFO,
    CMD_ID_LIDAR_SEARCH, CMD_ID_WORK_MODE_CONTROL, CMD_TYPE_ACK, CMD_TYPE_CMD, DETECTION_PORT,
    KEY_FW_TYPE, SDK_VERSION, SENDER_HOST, TIME_TYPE_GPS, TIME_TYPE_NO_SYNC, TIME_TYPE_PTP,
    WORK_MODE_NORMAL,
};
use crate::wire::{
    ImuSample, LidarPoint, OdomPrior, RecordHeader, IMU_SAMPLE_BYTES, ODOM_PRIOR_BYTES,
    POINT_BYTES, RECORD_CLOUD, RECORD_IMU, RECORD_ODOM_PRIOR,
};

const SOCKET_POLL_TIMEOUT: Duration = Duration::from_millis(50);
const DATA_RECV_BUF_BYTES: usize = 65_536;
const POINT_RCVBUF_BYTES: i32 = 16 * 1024 * 1024;
const IMU_RCVBUF_BYTES: i32 = 4 * 1024 * 1024;

/// Output sink for point clouds, IMU samples, and replay records.
pub trait StreamSink: Send + Sync {
    fn emit_cloud(&self, lidar_id: u8, timestamp_ns: u64, points: &[LidarPoint]) -> bool;
    fn emit_raw_packet(&self, _lidar_id: u8, _timestamp_ns: u64, _points: &[LidarPoint]) {}
    fn emit_imu(&self, timestamp_ns: u64, imu: &ImuSample) -> bool;
    fn emit_odom_prior(&self, _timestamp_ns: u64, _prior: &OdomPrior) -> bool {
        false
    }
    fn emit_registered_cloud(&self, _timestamp_ns: u64, _points: &[LidarPoint]) -> bool {
        false
    }
}

/// Zenoh DDS sink wrapping `LidarDdsModule`.
/// Uses `RwLock` so high-rate 200 Hz `emit_imu` and 20k-pt `emit_cloud` serialize concurrently.
pub struct DdsStreamSink {
    module: RwLock<LidarDdsModule>,
}

impl DdsStreamSink {
    pub fn new(module: LidarDdsModule) -> Self {
        Self {
            module: RwLock::new(module),
        }
    }
}

impl StreamSink for DdsStreamSink {
    fn emit_cloud(&self, lidar_id: u8, timestamp_ns: u64, points: &[LidarPoint]) -> bool {
        let g = self.module.read().unwrap_or_else(|e| e.into_inner());
        if let Err(err) = g.publish_cloud(lidar_id, timestamp_ns, points) {
            eprintln!("livox_sdk2_stream cloud publish failed: {err}");
            return false;
        }
        true
    }

    fn emit_raw_packet(&self, lidar_id: u8, timestamp_ns: u64, points: &[LidarPoint]) {
        let g = self.module.read().unwrap_or_else(|e| e.into_inner());
        let _ = g.publish_raw_packet(lidar_id, timestamp_ns, points);
    }

    fn emit_imu(&self, timestamp_ns: u64, imu: &ImuSample) -> bool {
        let g = self.module.read().unwrap_or_else(|e| e.into_inner());
        if let Err(err) = g.publish_imu(timestamp_ns, imu) {
            eprintln!("livox_sdk2_stream imu publish failed: {err}");
            return false;
        }
        true
    }

    fn emit_odom_prior(&self, timestamp_ns: u64, prior: &OdomPrior) -> bool {
        let mut g = self.module.write().unwrap_or_else(|e| e.into_inner());
        if let Err(err) = g.publish_odom_prior(timestamp_ns, prior) {
            eprintln!("livox_sdk2_stream odom prior publish failed: {err}");
            return false;
        }
        true
    }

    fn emit_registered_cloud(&self, timestamp_ns: u64, points: &[LidarPoint]) -> bool {
        let mut g = self.module.write().unwrap_or_else(|e| e.into_inner());
        if let Err(err) = g.publish_registered_cloud(timestamp_ns, points, None) {
            eprintln!("livox_sdk2_stream registered cloud publish failed: {err}");
            return false;
        }
        true
    }
}

/// `LTU1` binary framing writer sink (used for stdout mode and tests).
pub struct Ltu1WriterSink<W: Write + Send> {
    writer: Mutex<W>,
    sequence: AtomicU32,
}

impl<W: Write + Send> Ltu1WriterSink<W> {
    pub fn new(writer: W) -> Self {
        Self {
            writer: Mutex::new(writer),
            sequence: AtomicU32::new(0),
        }
    }

    pub fn write_record(&self, record_type: u8, timestamp_ns: u64, count: u32, payload: &[u8]) -> bool {
        let header = RecordHeader {
            record_type,
            reserved: [0; 3],
            timestamp_ns,
            sequence: self.sequence.fetch_add(1, Ordering::Relaxed),
            count,
            payload_bytes: payload.len() as u32,
        };
        let mut g = self.writer.lock().unwrap_or_else(|e| e.into_inner());
        if g.write_all(&header.encode_le()).is_err() {
            return false;
        }
        if !payload.is_empty() && g.write_all(payload).is_err() {
            return false;
        }
        g.flush().is_ok()
    }
}

impl<W: Write + Send> StreamSink for Ltu1WriterSink<W> {
    fn emit_cloud(&self, _lidar_id: u8, timestamp_ns: u64, points: &[LidarPoint]) -> bool {
        let mut payload = Vec::with_capacity(points.len() * POINT_BYTES);
        for pt in points {
            payload.extend_from_slice(&pt.encode_le());
        }
        self.write_record(RECORD_CLOUD, timestamp_ns, points.len() as u32, &payload)
    }

    fn emit_imu(&self, timestamp_ns: u64, imu: &ImuSample) -> bool {
        let payload = imu.encode_le();
        debug_assert_eq!(payload.len(), IMU_SAMPLE_BYTES);
        self.write_record(RECORD_IMU, timestamp_ns, 1, &payload)
    }

    fn emit_odom_prior(&self, timestamp_ns: u64, prior: &OdomPrior) -> bool {
        let payload = prior.encode_le();
        debug_assert_eq!(payload.len(), ODOM_PRIOR_BYTES);
        self.write_record(RECORD_ODOM_PRIOR, timestamp_ns, 1, &payload)
    }
}

/// Network tuning options (defaults match real MID-360 / MID-360S hardware).
#[derive(Debug, Clone)]
pub struct DriverNetworkOptions {
    pub detection_port: u16,
    pub discovery_targets: Vec<SocketAddr>,
    pub discovery_interval: Duration,
    pub command_timeout: Duration,
    pub max_command_retries: u8,
    pub allow_same_host_ip: bool,
    pub listen_broadcast_socket: bool,
    /// Re-enter discovery if no valid point or IMU packets arrive for this duration (zero disables).
    pub rx_watchdog_timeout: Duration,
}

impl DriverNetworkOptions {
    pub fn for_config(config: &LivoxConfig) -> Self {
        let host_ip = config.detection_host_ip();
        let mut targets = vec![SocketAddr::V4(SocketAddrV4::new(
            Ipv4Addr::BROADCAST,
            DETECTION_PORT,
        ))];
        for lidar_ip in config.configured_lidar_ips() {
            if Some(lidar_ip) != host_ip {
                targets.push(SocketAddr::V4(SocketAddrV4::new(lidar_ip, DETECTION_PORT)));
            }
        }
        Self {
            detection_port: DETECTION_PORT,
            discovery_targets: targets,
            discovery_interval: Duration::from_secs(1),
            command_timeout: Duration::from_secs(1),
            max_command_retries: 3,
            allow_same_host_ip: false,
            listen_broadcast_socket: true,
            rx_watchdog_timeout: Duration::from_secs(4),
        }
    }
}

/// Shared runtime ingestion pipeline owned by live UDP threads and shutdown flush.
pub struct StreamPipeline {
    fallback_clock: FallbackTimestampClock,
    packet_clock: PacketTimestampClock,
    handle_guard: SingleLidarHandleGuard,
    scan_accumulator: ScanAccumulator,
    imu_limiter: ImuRateLimiter,
    exit_state: Arc<StreamExitState>,
    sink: Arc<dyn StreamSink>,
    rx_origin: Instant,
    last_rx_ms: AtomicU64,
}

impl StreamPipeline {
    pub fn new(
        scan_window_s: f64,
        imu_publish_hz: f64,
        exit_state: Arc<StreamExitState>,
        sink: Arc<dyn StreamSink>,
    ) -> Self {
        Self {
            fallback_clock: FallbackTimestampClock::new(),
            packet_clock: PacketTimestampClock::default(),
            handle_guard: SingleLidarHandleGuard::new(),
            scan_accumulator: ScanAccumulator::new(scan_window_s),
            imu_limiter: ImuRateLimiter::from_hz(imu_publish_hz),
            exit_state,
            sink,
            rx_origin: Instant::now(),
            last_rx_ms: AtomicU64::new(0),
        }
    }

    fn note_rx_packet(&self) {
        let ms = self.rx_origin.elapsed().as_millis().min(u64::MAX as u128) as u64;
        self.last_rx_ms.store(ms.max(1), Ordering::Relaxed);
    }

    fn reset_rx_watchdog(&self) {
        self.last_rx_ms.store(0, Ordering::Relaxed);
    }

    fn rx_silence_duration(&self, configured_at: Instant) -> Duration {
        let last_ms = self.last_rx_ms.load(Ordering::Relaxed);
        if last_ms == 0 {
            return configured_at.elapsed();
        }
        let now_ms = self.rx_origin.elapsed().as_millis().min(u64::MAX as u128) as u64;
        Duration::from_millis(now_ms.saturating_sub(last_ms))
    }

    pub fn accept_handle(&self, handle: u32) -> bool {
        if self.handle_guard.accept(handle) {
            return true;
        }
        self.request_timestamp_fault("multiple_lidar_devices_unsupported");
        false
    }

    pub fn request_timestamp_fault(&self, reason: &str) {
        if self.exit_state.request_timestamp_fault() {
            eprintln!("livox_sdk2_stream fatal timestamp fault: {reason}");
        }
    }

    pub fn on_data_packet(&self, handle: u32, dev_type: u8, raw: &[u8]) {
        let mut scratch = Vec::new();
        self.on_data_packet_into(handle, dev_type, raw, &mut scratch);
    }

    pub fn on_data_packet_into(
        &self,
        handle: u32,
        dev_type: u8,
        raw: &[u8],
        scratch: &mut Vec<LidarPoint>,
    ) {
        if !self.accept_handle(handle) {
            return;
        }
        let Some(parsed) = parse_ethernet_packet_into(dev_type, raw, scratch) else {
            return;
        };
        self.note_rx_packet();
        match parsed {
            ParsedDataRef::Points { header, points } => {
                let Some(stamp_ns) =
                    self.map_timestamp(PacketTimestampStream::Lidar, header.time_type, header.timestamp_ns)
                else {
                    return;
                };
                if points.is_empty() {
                    return;
                }
                self.sink.emit_raw_packet(dev_type, stamp_ns, points);
                for batch in self.scan_accumulator.submit(dev_type, stamp_ns, points) {
                    let _ = self
                        .sink
                        .emit_cloud(batch.lidar_id, batch.timestamp_ns, &batch.points);
                }
            }
            ParsedDataRef::Imu { header, sample } => {
                let Some(stamp_ns) =
                    self.map_timestamp(PacketTimestampStream::Imu, header.time_type, header.timestamp_ns)
                else {
                    return;
                };
                if self.imu_limiter.should_emit(stamp_ns) {
                    let _ = self.sink.emit_imu(stamp_ns, &sample);
                }
            }
        }
    }

    pub fn flush_final_batch(&self) {
        if let Some(batch) = self.scan_accumulator.flush() {
            let _ = self
                .sink
                .emit_cloud(batch.lidar_id, batch.timestamp_ns, &batch.points);
        }
    }

    fn map_timestamp(
        &self,
        stream: PacketTimestampStream,
        time_type: u8,
        device_ns: u64,
    ) -> Option<u64> {
        let fallback_ns = self.fallback_clock.now_ns();
        let (source, dev_ts) = match time_type {
            TIME_TYPE_NO_SYNC if device_ns > 0 => {
                (PacketTimestampSource::DeviceInternal, device_ns)
            }
            TIME_TYPE_NO_SYNC => (PacketTimestampSource::Fallback, 0),
            TIME_TYPE_PTP => (PacketTimestampSource::Ptp, device_ns),
            TIME_TYPE_GPS => (PacketTimestampSource::Gps, device_ns),
            _ => (PacketTimestampSource::Invalid, 0),
        };
        let mapped = self.packet_clock.map(stream, source, dev_ts, fallback_ns);
        if mapped.publish() {
            return Some(mapped.stamp_ns);
        }
        if mapped.action == PacketTimestampAction::Fatal {
            self.request_timestamp_fault(mapped.reason);
        }
        None
    }
}

#[derive(Debug, Clone, Copy)]
enum PendingKind {
    QueryFwType,
    UpdateHostCfg,
    Control(&'static str),
}

struct PendingCommand {
    kind: PendingKind,
    handle: u32,
    dest: SocketAddr,
    wire: Vec<u8>,
    sent_at: Instant,
    retries: u8,
}

struct DiscoveredDevice {
    handle: u32,
    dev_type: u8,
    sn: String,
    lidar_ip: Ipv4Addr,
    cmd_port: u16,
    endpoint: LidarEndpointConfig,
    fw_checked: bool,
    loader_mode: bool,
    last_loader_probe: Option<Instant>,
    cfg_sent: bool,
    host_cfg_acked: bool,
    work_mode_acked: bool,
    enable_imu_acked: bool,
    configured: bool,
    configured_at: Option<Instant>,
}

impl DiscoveredDevice {
    fn reset_config(&mut self) {
        self.cfg_sent = false;
        self.host_cfg_acked = false;
        self.work_mode_acked = false;
        self.enable_imu_acked = false;
        self.configured = false;
        self.configured_at = None;
    }

    fn maybe_mark_configured(&mut self, pipeline: &StreamPipeline) {
        if !self.configured && self.host_cfg_acked && self.work_mode_acked && self.enable_imu_acked {
            self.configured = true;
            self.configured_at = Some(Instant::now());
            pipeline.reset_rx_watchdog();
            eprintln!(
                "livox_sdk2_stream lidar handle={} sn={} ip={} type={}",
                self.handle, self.sn, self.lidar_ip, self.dev_type
            );
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct BoundHostPorts {
    host_ip: Ipv4Addr,
    push_port: u16,
    point_port: u16,
    imu_port: u16,
}

/// Active UDP runtime managing discovery, command handshake, and point/IMU threads.
pub struct LivoxUdpDriver {
    exit_state: Arc<StreamExitState>,
    threads: Vec<JoinHandle<()>>,
    bound_ports: BoundHostPorts,
}

impl LivoxUdpDriver {
    pub fn start(
        config: LivoxConfig,
        options: DriverNetworkOptions,
        pipeline: Arc<StreamPipeline>,
        exit_state: Arc<StreamExitState>,
    ) -> Result<Self, String> {
        let primary = config
            .custom_configs
            .first()
            .or_else(|| config.type_configs.first())
            .ok_or_else(|| "Livox config has no endpoint entries".to_owned())?
            .clone();

        let host_ip = primary.host_net.host_ip.unwrap_or(Ipv4Addr::UNSPECIFIED);
        let multicast_ip = primary.host_net.multicast_ip;
        let data_bind_ip = if multicast_ip.is_some() {
            Ipv4Addr::UNSPECIFIED
        } else {
            host_ip
        };
        let multicast_join = multicast_ip.map(|mcast| (mcast, host_ip));

        let detection_sock = bind_udp(
            SocketAddr::V4(SocketAddrV4::new(host_ip, options.detection_port)),
            true,
            None,
            None,
        )
        .map_err(|e| format!("bind detection socket {host_ip}:{}: {e}", options.detection_port))?;

        let detection_bcast_sock = if options.listen_broadcast_socket
            && host_ip != Ipv4Addr::UNSPECIFIED
            && host_ip != Ipv4Addr::LOCALHOST
        {
            bind_broadcast_listener(options.detection_port)
        } else {
            None
        };

        let shared_cmd_sock =
            primary.host_net.cmd_data_port == options.detection_port && options.detection_port != 0;
        let cmd_sock = if shared_cmd_sock {
            detection_sock
                .try_clone()
                .map_err(|e| format!("clone detection socket: {e}"))?
        } else {
            bind_udp(
                SocketAddr::V4(SocketAddrV4::new(host_ip, primary.host_net.cmd_data_port)),
                true,
                None,
                None,
            )
            .map_err(|e| {
                format!(
                    "bind cmd socket {host_ip}:{}: {e}",
                    primary.host_net.cmd_data_port
                )
            })?
        };

        let push_sock = if primary.host_net.push_msg_port != 0
            && primary.host_net.push_msg_port == primary.host_net.cmd_data_port
        {
            None
        } else {
            Some(
                bind_udp(
                    SocketAddr::V4(SocketAddrV4::new(data_bind_ip, primary.host_net.push_msg_port)),
                    false,
                    multicast_join,
                    None,
                )
                .map_err(|e| {
                    format!(
                        "bind push_msg socket {data_bind_ip}:{}: {e}",
                        primary.host_net.push_msg_port
                    )
                })?,
            )
        };

        let point_sock = bind_udp(
            SocketAddr::V4(SocketAddrV4::new(data_bind_ip, primary.host_net.point_data_port)),
            false,
            multicast_join,
            Some(POINT_RCVBUF_BYTES),
        )
        .map_err(|e| {
            format!(
                "bind point socket {data_bind_ip}:{}: {e}",
                primary.host_net.point_data_port
            )
        })?;

        let imu_sock = bind_udp(
            SocketAddr::V4(SocketAddrV4::new(data_bind_ip, primary.host_net.imu_data_port)),
            false,
            multicast_join,
            Some(IMU_RCVBUF_BYTES),
        )
        .map_err(|e| {
            format!(
                "bind imu socket {data_bind_ip}:{}: {e}",
                primary.host_net.imu_data_port
            )
        })?;

        let bound_push_port = push_sock
            .as_ref()
            .and_then(|s| s.local_addr().ok())
            .map(|a| a.port())
            .unwrap_or_else(|| {
                cmd_sock
                    .local_addr()
                    .map(|a| a.port())
                    .unwrap_or(primary.host_net.push_msg_port)
            });
        let bound_point_port = point_sock
            .local_addr()
            .map(|a| a.port())
            .unwrap_or(primary.host_net.point_data_port);
        let bound_imu_port = imu_sock
            .local_addr()
            .map(|a| a.port())
            .unwrap_or(primary.host_net.imu_data_port);

        let bound_ports = BoundHostPorts {
            host_ip,
            push_port: bound_push_port,
            point_port: bound_point_port,
            imu_port: bound_imu_port,
        };

        let active_dev_type = Arc::new(AtomicU8::new(primary.device_type));
        let mut threads = Vec::with_capacity(4);

        let allowed_ips: Arc<Vec<Ipv4Addr>> = if config.type_configs.is_empty() {
            Arc::new(
                config
                    .custom_configs
                    .iter()
                    .filter_map(|c| c.lidar_net.lidar_ip)
                    .collect(),
            )
        } else {
            Arc::new(Vec::new())
        };

        // Point cloud receiver thread.
        {
            let exit = Arc::clone(&exit_state);
            let pipe = Arc::clone(&pipeline);
            let dev_type_ref = Arc::clone(&active_dev_type);
            let allow_same = options.allow_same_host_ip;
            let pinned = Arc::clone(&allowed_ips);
            threads.push(
                thread::Builder::new()
                    .name("livox-point-rx".to_owned())
                    .spawn(move || {
                        run_data_rx_loop(
                            point_sock,
                            host_ip,
                            allow_same,
                            &pinned,
                            dev_type_ref,
                            pipe,
                            exit,
                        );
                    })
                    .map_err(|e| format!("spawn point rx thread: {e}"))?,
            );
        }

        // IMU receiver thread.
        {
            let exit = Arc::clone(&exit_state);
            let pipe = Arc::clone(&pipeline);
            let dev_type_ref = Arc::clone(&active_dev_type);
            let allow_same = options.allow_same_host_ip;
            let pinned = Arc::clone(&allowed_ips);
            threads.push(
                thread::Builder::new()
                    .name("livox-imu-rx".to_owned())
                    .spawn(move || {
                        run_data_rx_loop(
                            imu_sock,
                            host_ip,
                            allow_same,
                            &pinned,
                            dev_type_ref,
                            pipe,
                            exit,
                        );
                    })
                    .map_err(|e| format!("spawn imu rx thread: {e}"))?,
            );
        }

        // Optional push-msg drain thread.
        if let Some(push) = push_sock {
            let exit = Arc::clone(&exit_state);
            threads.push(
                thread::Builder::new()
                    .name("livox-push-rx".to_owned())
                    .spawn(move || {
                        let mut buf = [0u8; 2048];
                        while !exit.quit_requested() {
                            let _ = push.recv_from(&mut buf);
                        }
                    })
                    .map_err(|e| format!("spawn push rx thread: {e}"))?,
            );
        }

        // Discovery & command state-machine thread.
        {
            let exit = Arc::clone(&exit_state);
            let pipe = Arc::clone(&pipeline);
            let dev_type_ref = Arc::clone(&active_dev_type);
            threads.push(
                thread::Builder::new()
                    .name("livox-cmd".to_owned())
                    .spawn(move || {
                        run_control_loop(
                            config,
                            options,
                            bound_ports,
                            detection_sock,
                            detection_bcast_sock,
                            cmd_sock,
                            shared_cmd_sock,
                            dev_type_ref,
                            pipe,
                            exit,
                        );
                    })
                    .map_err(|e| format!("spawn cmd thread: {e}"))?,
            );
        }

        Ok(Self {
            exit_state,
            threads,
            bound_ports,
        })
    }

    pub fn bound_point_port(&self) -> u16 {
        self.bound_ports.point_port
    }

    pub fn bound_imu_port(&self) -> u16 {
        self.bound_ports.imu_port
    }

    pub fn stop(mut self) {
        self.exit_state.request_signal_stop();
        for handle in self.threads.drain(..) {
            let _ = handle.join();
        }
    }
}

impl Drop for LivoxUdpDriver {
    fn drop(&mut self) {
        self.exit_state.request_signal_stop();
        for handle in self.threads.drain(..) {
            let _ = handle.join();
        }
    }
}

fn run_data_rx_loop(
    sock: UdpSocket,
    host_ip: Ipv4Addr,
    allow_same_host_ip: bool,
    pinned_ips: &[Ipv4Addr],
    active_dev_type: Arc<AtomicU8>,
    pipeline: Arc<StreamPipeline>,
    exit_state: Arc<StreamExitState>,
) {
    let mut buf = vec![0u8; DATA_RECV_BUF_BYTES];
    let mut point_scratch = Vec::with_capacity(256);
    while !exit_state.quit_requested() {
        let Ok((n, src)) = sock.recv_from(&mut buf) else {
            continue;
        };
        let IpAddr::V4(src_ip) = src.ip() else {
            continue;
        };
        if !allow_same_host_ip && host_ip != Ipv4Addr::UNSPECIFIED && src_ip == host_ip {
            continue;
        }
        if !pinned_ips.is_empty() && !pinned_ips.contains(&src_ip) {
            continue;
        }
        let handle = handle_from_ipv4(src_ip);
        let dev_type = active_dev_type.load(Ordering::Relaxed);
        pipeline.on_data_packet_into(handle, dev_type, &buf[..n], &mut point_scratch);
    }
}

#[allow(clippy::too_many_arguments)]
fn run_control_loop(
    config: LivoxConfig,
    options: DriverNetworkOptions,
    bound_ports: BoundHostPorts,
    detection_sock: UdpSocket,
    detection_bcast_sock: Option<UdpSocket>,
    cmd_sock: UdpSocket,
    shared_cmd_sock: bool,
    active_dev_type: Arc<AtomicU8>,
    pipeline: Arc<StreamPipeline>,
    exit_state: Arc<StreamExitState>,
) {
    let _ = detection_sock.set_nonblocking(true);
    if let Some(ref bcast) = detection_bcast_sock {
        let _ = bcast.set_nonblocking(true);
    }
    if !shared_cmd_sock {
        let _ = cmd_sock.set_read_timeout(Some(Duration::from_millis(20)));
    }

    let mut seq: u32 = 1;
    let mut next_seq = || {
        let s = seq;
        seq = seq.wrapping_add(1);
        if (seq & 0xFFFF) == 0 {
            seq = 1;
        }
        s & 0xFFFF
    };

    let mut device: Option<DiscoveredDevice> = None;
    let mut pending: HashMap<u32, PendingCommand> = HashMap::new();
    let mut last_discovery: Option<Instant> = None;
    let mut buf = [0u8; 2048];

    while !exit_state.quit_requested() {
        let now = Instant::now();

        // Watchdog: recover from LiDAR power-cycle, Ethernet replug, or lost stream.
        if !options.rx_watchdog_timeout.is_zero() {
            if let Some(ref dev) = device {
                if dev.configured {
                    let since = dev.configured_at.unwrap_or(now);
                    if pipeline.rx_silence_duration(since) >= options.rx_watchdog_timeout {
                        eprintln!(
                            "livox_sdk2_stream rx_watchdog timeout handle={} ip={} resetting discovery",
                            dev.handle, dev.lidar_ip
                        );
                        device = None;
                        pending.clear();
                        last_discovery = None;
                        pipeline.reset_rx_watchdog();
                    }
                }
            }
        }

        // Re-probe LiDAR if initial discovery caught it in bootloader mode (fw_type == 0).
        if let Some(ref mut dev) = device {
            if config.master_sdk
                && dev.fw_checked
                && dev.loader_mode
                && !pending
                    .values()
                    .any(|p| matches!(p.kind, PendingKind::QueryFwType))
                && dev
                    .last_loader_probe
                    .is_none_or(|t| now.duration_since(t) >= options.discovery_interval)
            {
                dev.fw_checked = false;
                dev.last_loader_probe = Some(now);
                send_query_fw_type(dev, &cmd_sock, &mut pending, &mut next_seq);
            }
        }

        // Broadcast / unicast 0x0000 discovery until a device is configured.
        let need_discovery = device.as_ref().is_none_or(|d| !d.configured);
        if need_discovery
            && last_discovery.is_none_or(|t| now.duration_since(t) >= options.discovery_interval)
        {
            let frame = CmdFrame {
                version: SDK_VERSION,
                seq_num: next_seq(),
                cmd_id: CMD_ID_LIDAR_SEARCH,
                cmd_type: CMD_TYPE_CMD,
                sender_type: SENDER_HOST,
                data: Vec::new(),
            };
            let wire = encode_cmd_frame(&frame);
            for target in &options.discovery_targets {
                let _ = detection_sock.send_to(&wire, target);
            }
            last_discovery = Some(now);
        }

        // Drain detection sockets (non-blocking).
        let mut received_any = false;
        while let Ok((n, src)) = detection_sock.recv_from(&mut buf) {
            received_any = true;
            handle_rx_cmd(
                &buf[..n],
                src,
                &config,
                &options,
                bound_ports,
                &cmd_sock,
                &active_dev_type,
                &pipeline,
                &mut device,
                &mut pending,
                &mut next_seq,
            );
        }
        if let Some(ref bcast) = detection_bcast_sock {
            while let Ok((n, src)) = bcast.recv_from(&mut buf) {
                received_any = true;
                handle_rx_cmd(
                    &buf[..n],
                    src,
                    &config,
                    &options,
                    bound_ports,
                    &cmd_sock,
                    &active_dev_type,
                    &pipeline,
                    &mut device,
                    &mut pending,
                    &mut next_seq,
                );
            }
        }

        // When cmd_sock is a dup() of detection_sock, set_nonblocking(true) applies to
        // both fds; sleep briefly instead of spinning a core at 100%.
        if shared_cmd_sock {
            if !received_any {
                thread::sleep(Duration::from_millis(10));
            }
        } else if let Ok((n, src)) = cmd_sock.recv_from(&mut buf) {
            handle_rx_cmd(
                &buf[..n],
                src,
                &config,
                &options,
                bound_ports,
                &cmd_sock,
                &active_dev_type,
                &pipeline,
                &mut device,
                &mut pending,
                &mut next_seq,
            );
        }

        // Retry or time out un-ACKed commands.
        let now = Instant::now();
        let timed_out_seqs: Vec<u32> = pending
            .iter()
            .filter(|(_, p)| now.duration_since(p.sent_at) >= options.command_timeout)
            .map(|(&k, _)| k)
            .collect();
        for key in timed_out_seqs {
            let Some(mut cmd) = pending.remove(&key) else {
                continue;
            };
            if cmd.retries < options.max_command_retries {
                cmd.retries += 1;
                cmd.sent_at = now;
                let _ = cmd_sock.send_to(&cmd.wire, cmd.dest);
                pending.insert(key, cmd);
                continue;
            }
            match cmd.kind {
                PendingKind::QueryFwType => {
                    // Match GeneralCommandHandler fallback: proceed in app mode after retries.
                    if let Some(ref mut dev) = device {
                        if dev.handle == cmd.handle && !dev.fw_checked {
                            dev.fw_checked = true;
                            dev.loader_mode = false;
                            if !dev.cfg_sent {
                                send_host_cfg_update(
                                    dev,
                                    bound_ports,
                                    &cmd_sock,
                                    &mut pending,
                                    &mut next_seq,
                                );
                            }
                        }
                    }
                }
                PendingKind::UpdateHostCfg => {
                    if let Some(ref mut dev) = device {
                        if dev.handle == cmd.handle && !dev.configured {
                            dev.cfg_sent = false;
                        }
                    }
                    eprintln!(
                        "livox_sdk2_stream host_cfg status=-4 handle={} ret=255",
                        cmd.handle
                    );
                }
                PendingKind::Control(label) => {
                    if matches!(label, "work_mode" | "enable_imu") {
                        if let Some(ref mut dev) = device {
                            if dev.handle == cmd.handle && !dev.configured {
                                dev.reset_config();
                            }
                        }
                    }
                    eprintln!(
                        "livox_sdk2_stream {label} status=-4 handle={} ret=255",
                        cmd.handle
                    );
                }
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_rx_cmd<F: FnMut() -> u32>(
    raw: &[u8],
    src: SocketAddr,
    config: &LivoxConfig,
    options: &DriverNetworkOptions,
    bound_ports: BoundHostPorts,
    cmd_sock: &UdpSocket,
    active_dev_type: &AtomicU8,
    pipeline: &StreamPipeline,
    device: &mut Option<DiscoveredDevice>,
    pending: &mut HashMap<u32, PendingCommand>,
    next_seq: &mut F,
) {
    let IpAddr::V4(src_ip) = src.ip() else {
        return;
    };
    if !options.allow_same_host_ip
        && bound_ports.host_ip != Ipv4Addr::UNSPECIFIED
        && src_ip == bound_ports.host_ip
    {
        return;
    }
    let Some(frame) = decode_cmd_frame(raw) else {
        return;
    };
    if frame.cmd_type != CMD_TYPE_ACK {
        return;
    }

    let handle = handle_from_ipv4(src_ip);
    if frame.cmd_id == CMD_ID_LIDAR_SEARCH {
        let Some(ack) = DetectionAck::decode(&frame.data) else {
            return;
        };
        if ack.ret_code != 0 {
            return;
        }
        let Some(endpoint) = config.resolve_endpoint(src_ip, ack.dev_type) else {
            return;
        };
        if !pipeline.accept_handle(handle) {
            return;
        }
        active_dev_type.store(ack.dev_type, Ordering::Relaxed);

        if let Some(ref mut existing) = device {
            if existing.handle == handle {
                if config.master_sdk
                    && existing.fw_checked
                    && !existing.loader_mode
                    && !existing.cfg_sent
                    && !existing.configured
                {
                    send_host_cfg_update(existing, bound_ports, cmd_sock, pending, next_seq);
                }
                return;
            }
        }

        let mut dev = DiscoveredDevice {
            handle,
            dev_type: ack.dev_type,
            sn: ack.sn_str(),
            lidar_ip: src_ip,
            cmd_port: ack.cmd_port,
            endpoint,
            fw_checked: false,
            loader_mode: false,
            last_loader_probe: None,
            cfg_sent: false,
            host_cfg_acked: false,
            work_mode_acked: false,
            enable_imu_acked: false,
            configured: false,
            configured_at: None,
        };
        if config.master_sdk {
            send_query_fw_type(&dev, cmd_sock, pending, next_seq);
        } else {
            dev.fw_checked = true;
            dev.host_cfg_acked = true;
            dev.work_mode_acked = true;
            dev.enable_imu_acked = true;
            dev.maybe_mark_configured(pipeline);
        }
        *device = Some(dev);
        return;
    }

    let Some(cmd) = pending.remove(&(frame.seq_num & 0xFFFF)) else {
        return;
    };
    match cmd.kind {
        PendingKind::QueryFwType => {
            let fw_type_opt = DiagInternalInfoAck::decode(&frame.data)
                .filter(|resp| resp.ret_code == 0)
                .map(|resp| {
                    resp.params
                        .iter()
                        .find(|(k, v)| *k == KEY_FW_TYPE && !v.is_empty())
                        .map(|(_, v)| v[0])
                        .unwrap_or(1)
                });
            let fw_type = match fw_type_opt {
                Some(fw) => fw,
                None if cmd.retries < options.max_command_retries => {
                    let mut retry = cmd;
                    retry.retries += 1;
                    retry.sent_at = Instant::now();
                    let _ = cmd_sock.send_to(&retry.wire, retry.dest);
                    pending.insert(frame.seq_num & 0xFFFF, retry);
                    return;
                }
                None => 1,
            };
            if let Some(ref mut dev) = device {
                if dev.handle == handle {
                    dev.fw_checked = true;
                    dev.loader_mode = fw_type == 0;
                    if dev.loader_mode {
                        dev.last_loader_probe = Some(Instant::now());
                    } else if !dev.cfg_sent {
                        send_host_cfg_update(dev, bound_ports, cmd_sock, pending, next_seq);
                    }
                }
            }
        }
        PendingKind::UpdateHostCfg => {
            let Some(ack) = AsyncControlAck::decode(&frame.data) else {
                return;
            };
            if ack.ret_code == 0 && ack.error_key == 0 {
                if let Some(ref mut dev) = device {
                    if dev.handle == handle && !dev.host_cfg_acked {
                        dev.host_cfg_acked = true;
                        send_post_connect_controls(dev, config, cmd_sock, pending, next_seq);
                    }
                }
            } else {
                if let Some(ref mut dev) = device {
                    if dev.handle == handle {
                        dev.reset_config();
                    }
                }
                eprintln!(
                    "livox_sdk2_stream host_cfg status=0 handle={} ret={} error_key={}",
                    handle, ack.ret_code, ack.error_key
                );
            }
        }
        PendingKind::Control(label) => {
            let ret_code = AsyncControlAck::decode(&frame.data)
                .map(|a| a.ret_code)
                .unwrap_or(255);
            if let Some(ref mut dev) = device {
                if dev.handle == handle {
                    if ret_code == 0 {
                        if label == "work_mode" {
                            dev.work_mode_acked = true;
                        } else if label == "enable_imu" {
                            dev.enable_imu_acked = true;
                        }
                        dev.maybe_mark_configured(pipeline);
                    } else if matches!(label, "work_mode" | "enable_imu") && !dev.configured {
                        dev.reset_config();
                    }
                }
            }
            eprintln!("livox_sdk2_stream {label} status=0 handle={handle} ret={ret_code}");
        }
    }
}

fn send_query_fw_type<F: FnMut() -> u32>(
    dev: &DiscoveredDevice,
    cmd_sock: &UdpSocket,
    pending: &mut HashMap<u32, PendingCommand>,
    next_seq: &mut F,
) {
    let seq = next_seq();
    let frame = CmdFrame {
        version: SDK_VERSION,
        seq_num: seq,
        cmd_id: CMD_ID_GET_INTERNAL_INFO,
        cmd_type: CMD_TYPE_CMD,
        sender_type: SENDER_HOST,
        data: encode_query_keys(&[KEY_FW_TYPE]),
    };
    let wire = encode_cmd_frame(&frame);
    let dest = SocketAddr::V4(SocketAddrV4::new(dev.lidar_ip, dev.cmd_port));
    let _ = cmd_sock.send_to(&wire, dest);
    pending.insert(
        seq,
        PendingCommand {
            kind: PendingKind::QueryFwType,
            handle: dev.handle,
            dest,
            wire,
            sent_at: Instant::now(),
            retries: 0,
        },
    );
}

fn send_host_cfg_update<F: FnMut() -> u32>(
    dev: &mut DiscoveredDevice,
    bound_ports: BoundHostPorts,
    cmd_sock: &UdpSocket,
    pending: &mut HashMap<u32, PendingCommand>,
    next_seq: &mut F,
) {
    let mut dest_ip = dev
        .endpoint
        .host_net
        .multicast_ip
        .or(dev.endpoint.host_net.host_ip)
        .unwrap_or(bound_ports.host_ip);
    if dest_ip == Ipv4Addr::UNSPECIFIED {
        dest_ip = probe_local_ipv4_for(dev.lidar_ip, dev.cmd_port).unwrap_or(bound_ports.host_ip);
    }
    let payload = if is_mid360_family(dev.dev_type) {
        build_mid360_host_cfg_payload(
            dest_ip,
            bound_ports.push_port,
            dev.endpoint.lidar_net.push_msg_port,
            bound_ports.point_port,
            dev.endpoint.lidar_net.point_data_port,
            bound_ports.imu_port,
            dev.endpoint.lidar_net.imu_data_port,
        )
    } else {
        build_hap_host_cfg_payload(
            dest_ip,
            bound_ports.point_port,
            dev.endpoint.lidar_net.point_data_port,
            bound_ports.imu_port,
            dev.endpoint.lidar_net.imu_data_port,
        )
    };
    let seq = next_seq();
    let frame = CmdFrame {
        version: SDK_VERSION,
        seq_num: seq,
        cmd_id: CMD_ID_WORK_MODE_CONTROL,
        cmd_type: CMD_TYPE_CMD,
        sender_type: SENDER_HOST,
        data: payload,
    };
    let wire = encode_cmd_frame(&frame);
    let dest = SocketAddr::V4(SocketAddrV4::new(dev.lidar_ip, dev.cmd_port));
    let _ = cmd_sock.send_to(&wire, dest);
    dev.cfg_sent = true;
    pending.insert(
        seq,
        PendingCommand {
            kind: PendingKind::UpdateHostCfg,
            handle: dev.handle,
            dest,
            wire,
            sent_at: Instant::now(),
            retries: 0,
        },
    );
}

fn send_post_connect_controls<F: FnMut() -> u32>(
    dev: &DiscoveredDevice,
    config: &LivoxConfig,
    cmd_sock: &UdpSocket,
    pending: &mut HashMap<u32, PendingCommand>,
    next_seq: &mut F,
) {
    let dest = SocketAddr::V4(SocketAddrV4::new(dev.lidar_ip, dev.cmd_port));
    let mut send_ctrl = |label: &'static str, payload: Vec<u8>| {
        let seq = next_seq();
        let frame = CmdFrame {
            version: SDK_VERSION,
            seq_num: seq,
            cmd_id: CMD_ID_WORK_MODE_CONTROL,
            cmd_type: CMD_TYPE_CMD,
            sender_type: SENDER_HOST,
            data: payload,
        };
        let wire = encode_cmd_frame(&frame);
        let _ = cmd_sock.send_to(&wire, dest);
        pending.insert(
            seq,
            PendingCommand {
                kind: PendingKind::Control(label),
                handle: dev.handle,
                dest,
                wire,
                sent_at: Instant::now(),
                retries: 0,
            },
        );
    };

    send_ctrl("work_mode", build_work_mode_payload(WORK_MODE_NORMAL));
    send_ctrl("enable_imu", build_imu_enable_payload(true));

    if let Some(params) = config.resolve_params(dev.lidar_ip) {
        if let Some(pcl) = params.pcl_data_type {
            send_ctrl("pcl_data_type", build_pcl_data_type_payload(pcl));
        }
        if let Some(pattern) = params.pattern_mode {
            send_ctrl("pattern_mode", build_pattern_mode_payload(pattern));
        }
        if let Some(att) = params.install_attitude {
            if !att.is_zero() {
                send_ctrl("install_attitude", build_install_attitude_payload(&att));
            }
        }
    }
}

fn probe_local_ipv4_for(remote_ip: Ipv4Addr, remote_port: u16) -> Option<Ipv4Addr> {
    let sock = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, 0)).ok()?;
    sock.connect(SocketAddrV4::new(remote_ip, remote_port)).ok()?;
    match sock.local_addr().ok()? {
        SocketAddr::V4(v4) => Some(*v4.ip()),
        SocketAddr::V6(_) => None,
    }
}

#[cfg(unix)]
fn bind_udp(
    addr: SocketAddr,
    broadcast: bool,
    multicast: Option<(Ipv4Addr, Ipv4Addr)>,
    rcvbuf_bytes: Option<i32>,
) -> io::Result<UdpSocket> {
    use std::os::fd::FromRawFd;

    let SocketAddr::V4(v4) = addr else {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "IPv4 required"));
    };

    // Single isolated unsafe block for SO_REUSEADDR + SO_RCVBUF before bind.
    let sock = unsafe {
        let fd = libc::socket(libc::AF_INET, libc::SOCK_DGRAM, 0);
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let on: libc::c_int = 1;
        let _ = libc::setsockopt(
            fd,
            libc::SOL_SOCKET,
            libc::SO_REUSEADDR,
            (&on as *const libc::c_int).cast(),
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
        if let Some(size) = rcvbuf_bytes {
            let sz: libc::c_int = size;
            let _ = libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                libc::SO_RCVBUF,
                (&sz as *const libc::c_int).cast(),
                std::mem::size_of::<libc::c_int>() as libc::socklen_t,
            );
        }
        let mut sa: libc::sockaddr_in = std::mem::zeroed();
        sa.sin_family = libc::AF_INET as libc::sa_family_t;
        sa.sin_port = v4.port().to_be();
        sa.sin_addr = libc::in_addr {
            s_addr: u32::from_ne_bytes(v4.ip().octets()),
        };
        if libc::bind(
            fd,
            (&sa as *const libc::sockaddr_in).cast(),
            std::mem::size_of::<libc::sockaddr_in>() as libc::socklen_t,
        ) != 0
        {
            let err = io::Error::last_os_error();
            libc::close(fd);
            return Err(err);
        }
        UdpSocket::from_raw_fd(fd)
    };

    sock.set_read_timeout(Some(SOCKET_POLL_TIMEOUT))?;
    if broadcast {
        sock.set_broadcast(true)?;
    }
    if let Some((mcast, iface)) = multicast {
        sock.join_multicast_v4(&mcast, &iface)?;
    }
    Ok(sock)
}

#[cfg(not(unix))]
fn bind_udp(
    addr: SocketAddr,
    broadcast: bool,
    multicast: Option<(Ipv4Addr, Ipv4Addr)>,
    _rcvbuf_bytes: Option<i32>,
) -> io::Result<UdpSocket> {
    let sock = UdpSocket::bind(addr)?;
    sock.set_read_timeout(Some(SOCKET_POLL_TIMEOUT))?;
    if broadcast {
        sock.set_broadcast(true)?;
    }
    if let Some((mcast, iface)) = multicast {
        sock.join_multicast_v4(&mcast, &iface)?;
    }
    Ok(sock)
}

#[cfg(unix)]
fn bind_broadcast_listener(port: u16) -> Option<UdpSocket> {
    bind_udp(
        SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::BROADCAST, port)),
        true,
        None,
        None,
    )
    .ok()
}

#[cfg(not(unix))]
fn bind_broadcast_listener(_port: u16) -> Option<UdpSocket> {
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{HostNetInfo, LidarNetInfo, LidarParamConfig};
    use crate::protocol::{
        decode_host_ip_value, decode_param_set, decode_query_keys, encode_ethernet_packet,
        EthernetPacketHeader, DATA_TYPE_CARTESIAN_HIGH, DATA_TYPE_IMU, DEV_TYPE_MID360,
        DEV_TYPE_MID360S, KEY_IMU_DATA_EN, KEY_IMU_HOST_IP_CFG, KEY_PATTERN_MODE,
        KEY_PCL_DATA_TYPE, KEY_POINT_DATA_HOST_IP_CFG, KEY_STATE_INFO_HOST_IP_CFG, KEY_WORK_MODE,
        SENDER_LIDAR,
    };
    use crate::wire::RECORD_HEADER_BYTES;

    #[derive(Clone, Default)]
    struct SharedBuf(Arc<Mutex<Vec<u8>>>);

    impl Write for SharedBuf {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn run_loopback_sim_test(dev_type: u8, sn_text: &str) {
        let sim_detect_sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let sim_cmd_sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        sim_detect_sock
            .set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        sim_cmd_sock
            .set_read_timeout(Some(Duration::from_millis(20)))
            .unwrap();
        let sim_detect_port = sim_detect_sock.local_addr().unwrap().port();
        let sim_cmd_port = sim_cmd_sock.local_addr().unwrap().port();

        let sim_stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let sim_stop_clone = Arc::clone(&sim_stop);
        let saw_work_mode = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let saw_imu_en = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let saw_pcl_type = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let saw_pattern = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let wm_flag = Arc::clone(&saw_work_mode);
        let imu_flag = Arc::clone(&saw_imu_en);
        let pcl_flag = Arc::clone(&saw_pcl_type);
        let pat_flag = Arc::clone(&saw_pattern);
        let sn_owned = sn_text.to_owned();

        let sim_thread = thread::spawn(move || {
            let mut buf = [0u8; 2048];
            let mut host_point_addr: Option<SocketAddr> = None;
            let mut host_imu_addr: Option<SocketAddr> = None;
            let mut streamed = false;

            while !sim_stop_clone.load(Ordering::Relaxed) {
                if let Ok((n, src)) = sim_detect_sock.recv_from(&mut buf) {
                    if let Some(frame) = decode_cmd_frame(&buf[..n]) {
                        if frame.cmd_id == CMD_ID_LIDAR_SEARCH && frame.cmd_type == CMD_TYPE_CMD {
                            let mut sn = [0u8; 16];
                            let bytes = sn_owned.as_bytes();
                            sn[..bytes.len().min(16)].copy_from_slice(&bytes[..bytes.len().min(16)]);
                            let ack = DetectionAck {
                                ret_code: 0,
                                dev_type,
                                sn,
                                lidar_ip: Ipv4Addr::LOCALHOST,
                                cmd_port: sim_cmd_port,
                            };
                            let resp = encode_cmd_frame(&CmdFrame {
                                version: SDK_VERSION,
                                seq_num: frame.seq_num,
                                cmd_id: CMD_ID_LIDAR_SEARCH,
                                cmd_type: CMD_TYPE_ACK,
                                sender_type: SENDER_LIDAR,
                                data: ack.encode().to_vec(),
                            });
                            let _ = sim_detect_sock.send_to(&resp, src);
                        }
                    }
                }

                if let Ok((n, src)) = sim_cmd_sock.recv_from(&mut buf) {
                    if let Some(frame) = decode_cmd_frame(&buf[..n]) {
                        if frame.cmd_id == CMD_ID_GET_INTERNAL_INFO && frame.cmd_type == CMD_TYPE_CMD
                        {
                            let keys = decode_query_keys(&frame.data).unwrap_or_default();
                            assert!(keys.contains(&KEY_FW_TYPE));
                            let diag = DiagInternalInfoAck {
                                ret_code: 0,
                                param_num: 1,
                                params: vec![(KEY_FW_TYPE, vec![1u8])],
                            };
                            let resp = encode_cmd_frame(&CmdFrame {
                                version: SDK_VERSION,
                                seq_num: frame.seq_num,
                                cmd_id: CMD_ID_GET_INTERNAL_INFO,
                                cmd_type: CMD_TYPE_ACK,
                                sender_type: SENDER_LIDAR,
                                data: diag.encode(),
                            });
                            let _ = sim_cmd_sock.send_to(&resp, src);
                        } else if frame.cmd_id == CMD_ID_WORK_MODE_CONTROL
                            && frame.cmd_type == CMD_TYPE_CMD
                        {
                            let tlvs = decode_param_set(&frame.data).unwrap();
                            for (key, val) in tlvs {
                                match key {
                                    KEY_STATE_INFO_HOST_IP_CFG => {
                                        assert!(decode_host_ip_value(val).is_some());
                                    }
                                    KEY_POINT_DATA_HOST_IP_CFG => {
                                        let (ip, hp, _) = decode_host_ip_value(val).unwrap();
                                        host_point_addr =
                                            Some(SocketAddr::V4(SocketAddrV4::new(ip, hp)));
                                    }
                                    KEY_IMU_HOST_IP_CFG => {
                                        let (ip, hp, _) = decode_host_ip_value(val).unwrap();
                                        host_imu_addr =
                                            Some(SocketAddr::V4(SocketAddrV4::new(ip, hp)));
                                    }
                                    KEY_WORK_MODE if val == [WORK_MODE_NORMAL] => {
                                        wm_flag.store(true, Ordering::SeqCst);
                                    }
                                    KEY_IMU_DATA_EN if val == [1] => {
                                        imu_flag.store(true, Ordering::SeqCst);
                                    }
                                    KEY_PCL_DATA_TYPE if val == [DATA_TYPE_CARTESIAN_HIGH] => {
                                        pcl_flag.store(true, Ordering::SeqCst);
                                    }
                                    KEY_PATTERN_MODE if val == [0] => {
                                        pat_flag.store(true, Ordering::SeqCst);
                                    }
                                    _ => {}
                                }
                            }
                            let ack = AsyncControlAck {
                                ret_code: 0,
                                error_key: 0,
                            };
                            let resp = encode_cmd_frame(&CmdFrame {
                                version: SDK_VERSION,
                                seq_num: frame.seq_num,
                                cmd_id: CMD_ID_WORK_MODE_CONTROL,
                                cmd_type: CMD_TYPE_ACK,
                                sender_type: SENDER_LIDAR,
                                data: ack.encode().to_vec(),
                            });
                            let _ = sim_cmd_sock.send_to(&resp, src);
                        }
                    }
                }

                if !streamed
                    && wm_flag.load(Ordering::SeqCst)
                    && imu_flag.load(Ordering::SeqCst)
                    && host_point_addr.is_some()
                    && host_imu_addr.is_some()
                {
                    let mut pts = Vec::new();
                    for i in 0..4i32 {
                        pts.extend_from_slice(&(1000 * (i + 1)).to_le_bytes());
                        pts.extend_from_slice(&(200 * i).to_le_bytes());
                        pts.extend_from_slice(&(300 * i).to_le_bytes());
                        pts.push(80);
                        pts.push(0);
                    }
                    let pt_pkt = encode_ethernet_packet(
                        EthernetPacketHeader {
                            version: 0,
                            length: 0,
                            time_interval: 40,
                            dot_num: 4,
                            udp_cnt: 1,
                            frame_cnt: 0,
                            data_type: DATA_TYPE_CARTESIAN_HIGH,
                            time_type: TIME_TYPE_NO_SYNC,
                            crc32: 0,
                            timestamp_ns: 0,
                        },
                        &pts,
                    );
                    let imu_sample = ImuSample {
                        gyro_x: 0.01,
                        gyro_y: -0.02,
                        gyro_z: 0.03,
                        acc_x: 0.0,
                        acc_y: 0.0,
                        acc_z: 1.0,
                    };
                    let imu_pkt = encode_ethernet_packet(
                        EthernetPacketHeader {
                            version: 0,
                            length: 0,
                            time_interval: 0,
                            dot_num: 1,
                            udp_cnt: 1,
                            frame_cnt: 0,
                            data_type: DATA_TYPE_IMU,
                            time_type: TIME_TYPE_NO_SYNC,
                            crc32: 0,
                            timestamp_ns: 0,
                        },
                        &imu_sample.encode_le(),
                    );
                    let _ = sim_cmd_sock.send_to(&pt_pkt, host_point_addr.unwrap());
                    let _ = sim_cmd_sock.send_to(&imu_pkt, host_imu_addr.unwrap());
                    streamed = true;
                }
            }
        });

        let cfg = LivoxConfig {
            master_sdk: true,
            type_configs: vec![LidarEndpointConfig {
                device_type: DEV_TYPE_MID360,
                lidar_net: LidarNetInfo {
                    lidar_ip: None,
                    cmd_data_port: sim_cmd_port,
                    push_msg_port: 56200,
                    point_data_port: 56300,
                    imu_data_port: 56400,
                    log_data_port: 56500,
                },
                host_net: HostNetInfo {
                    host_ip: Some(Ipv4Addr::LOCALHOST),
                    multicast_ip: None,
                    cmd_data_port: 0,
                    push_msg_port: 0,
                    point_data_port: 0,
                    imu_data_port: 0,
                    log_data_port: 0,
                },
            }],
            custom_configs: Vec::new(),
            param_configs: vec![LidarParamConfig {
                ip: Some(Ipv4Addr::LOCALHOST),
                pcl_data_type: Some(DATA_TYPE_CARTESIAN_HIGH),
                pattern_mode: Some(0),
                install_attitude: None,
            }],
        };

        let opts = DriverNetworkOptions {
            detection_port: 0,
            discovery_targets: vec![SocketAddr::V4(SocketAddrV4::new(
                Ipv4Addr::LOCALHOST,
                sim_detect_port,
            ))],
            discovery_interval: Duration::from_millis(50),
            command_timeout: Duration::from_millis(200),
            max_command_retries: 2,
            allow_same_host_ip: true,
            listen_broadcast_socket: false,
            rx_watchdog_timeout: Duration::from_secs(4),
        };

        let out_buf = SharedBuf::default();
        let sink: Arc<dyn StreamSink> = Arc::new(Ltu1WriterSink::new(out_buf.clone()));
        let exit_state = Arc::new(StreamExitState::new());
        // scan_window_s = 0 emits immediately without waiting for next packet window.
        let pipeline = Arc::new(StreamPipeline::new(
            0.0,
            0.0,
            Arc::clone(&exit_state),
            sink,
        ));
        let driver =
            LivoxUdpDriver::start(cfg, opts, Arc::clone(&pipeline), Arc::clone(&exit_state))
                .expect("start loopback driver");

        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            if out_buf.0.lock().unwrap().len()
                >= 2 * RECORD_HEADER_BYTES + 4 * POINT_BYTES + IMU_SAMPLE_BYTES
            {
                break;
            }
            thread::sleep(Duration::from_millis(10));
        }

        driver.stop();
        sim_stop.store(true, Ordering::Relaxed);
        sim_thread.join().unwrap();
        pipeline.flush_final_batch();

        assert!(saw_work_mode.load(Ordering::SeqCst));
        assert!(saw_imu_en.load(Ordering::SeqCst));
        assert!(saw_pcl_type.load(Ordering::SeqCst));
        assert!(saw_pattern.load(Ordering::SeqCst));

        // Decode captured LTU1 binary records and assert both Cloud (4 pts) and IMU arrived.
        let bytes = out_buf.0.lock().unwrap().clone();
        let mut off = 0usize;
        let mut saw_cloud = false;
        let mut saw_imu = false;
        while off + RECORD_HEADER_BYTES <= bytes.len() {
            let hdr_arr: &[u8; RECORD_HEADER_BYTES] =
                bytes[off..off + RECORD_HEADER_BYTES].try_into().unwrap();
            let hdr = RecordHeader::decode_le(hdr_arr).unwrap();
            off += RECORD_HEADER_BYTES;
            let payload = &bytes[off..off + hdr.payload_bytes as usize];
            off += hdr.payload_bytes as usize;
            if hdr.record_type == RECORD_CLOUD {
                assert_eq!(hdr.count, 4);
                let pt0 = LidarPoint::decode_le(&payload[0..POINT_BYTES]).unwrap();
                let pt3 = LidarPoint::decode_le(&payload[3 * POINT_BYTES..4 * POINT_BYTES]).unwrap();
                assert!((pt0.x - 1.0).abs() < 1e-6);
                assert_eq!(pt0.line, 0);
                assert_eq!(pt3.line, 3);
                saw_cloud = true;
            } else if hdr.record_type == RECORD_IMU {
                assert_eq!(hdr.count, 1);
                let imu = ImuSample::decode_le(payload).unwrap();
                assert!((imu.acc_z - 1.0).abs() < 1e-6);
                saw_imu = true;
            }
        }
        assert!(saw_cloud, "expected LTU1 cloud record from simulated lidar");
        assert!(saw_imu, "expected LTU1 imu record from simulated lidar");
    }

    #[test]
    fn loopback_mid360_discovery_config_and_ltu1_streaming() {
        run_loopback_sim_test(DEV_TYPE_MID360, "47MDN0011223344");
    }

    #[test]
    fn loopback_mid360s_discovery_config_and_ltu1_streaming() {
        run_loopback_sim_test(DEV_TYPE_MID360S, "47MDS9988776655");
    }

    #[test]
    fn pipeline_batches_scans_throttles_imu_and_faults_on_second_device() {
        let out_buf = SharedBuf::default();
        let sink: Arc<dyn StreamSink> = Arc::new(Ltu1WriterSink::new(out_buf.clone()));
        let exit_state = Arc::new(StreamExitState::new());
        let pipeline = StreamPipeline::new(0.1, 100.0, Arc::clone(&exit_state), sink);

        let h1 = handle_from_ipv4(Ipv4Addr::new(192, 168, 1, 178));
        let h2 = handle_from_ipv4(Ipv4Addr::new(192, 168, 1, 179));

        let mut pt_raw = Vec::new();
        pt_raw.extend_from_slice(&1000i32.to_le_bytes());
        pt_raw.extend_from_slice(&0i32.to_le_bytes());
        pt_raw.extend_from_slice(&0i32.to_le_bytes());
        pt_raw.push(50);
        pt_raw.push(0);

        let pkt1 = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 10,
                dot_num: 1,
                udp_cnt: 1,
                frame_cnt: 0,
                data_type: DATA_TYPE_CARTESIAN_HIGH,
                time_type: TIME_TYPE_PTP,
                crc32: 0,
                timestamp_ns: 1_000_000_000,
            },
            &pt_raw,
        );
        // Second packet 150ms later triggers flush of first 100ms batch.
        let pkt2 = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 10,
                dot_num: 1,
                udp_cnt: 2,
                frame_cnt: 0,
                data_type: DATA_TYPE_CARTESIAN_HIGH,
                time_type: TIME_TYPE_PTP,
                crc32: 0,
                timestamp_ns: 1_150_000_000,
            },
            &pt_raw,
        );

        pipeline.on_data_packet(h1, DEV_TYPE_MID360, &pkt1);
        assert!(out_buf.0.lock().unwrap().is_empty());
        pipeline.on_data_packet(h1, DEV_TYPE_MID360, &pkt2);
        assert_eq!(out_buf.0.lock().unwrap().len(), RECORD_HEADER_BYTES + POINT_BYTES);

        // Second physical device handle triggers fatal non-flushing exit.
        pipeline.on_data_packet(h2, DEV_TYPE_MID360, &pkt2);
        assert!(exit_state.quit_requested());
        let decision = exit_state.snapshot_exit_decision();
        assert!(decision.timestamp_fault);
        assert!(!decision.flush_final_batch);
        assert_eq!(decision.return_code, 1);
    }

    // TIME_TYPE_NO_SYNC with hardware timestamp_ns > 0 preserves point-to-IMU delta under 15 ms host jitter.
    #[test]
    fn no_sync_hw_stamp() {
        let out_buf = SharedBuf::default();
        let sink: Arc<dyn StreamSink> = Arc::new(Ltu1WriterSink::new(out_buf.clone()));
        let exit_state = Arc::new(StreamExitState::new());
        let pipeline = StreamPipeline::new(0.0, 0.0, Arc::clone(&exit_state), sink);
        let handle = handle_from_ipv4(Ipv4Addr::new(192, 168, 1, 178));

        let mut pt_raw = Vec::new();
        pt_raw.extend_from_slice(&1000i32.to_le_bytes());
        pt_raw.extend_from_slice(&0i32.to_le_bytes());
        pt_raw.extend_from_slice(&0i32.to_le_bytes());
        pt_raw.push(50);
        pt_raw.push(0);

        let pt_pkt = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 10,
                dot_num: 1,
                udp_cnt: 1,
                frame_cnt: 0,
                data_type: DATA_TYPE_CARTESIAN_HIGH,
                time_type: TIME_TYPE_NO_SYNC,
                crc32: 0,
                timestamp_ns: 5_000_000_000,
            },
            &pt_raw,
        );
        let imu_sample = ImuSample {
            gyro_x: 0.0,
            gyro_y: 0.0,
            gyro_z: 0.0,
            acc_x: 0.0,
            acc_y: 0.0,
            acc_z: 1.0,
        };
        let imu_pkt = encode_ethernet_packet(
            EthernetPacketHeader {
                version: 0,
                length: 0,
                time_interval: 0,
                dot_num: 1,
                udp_cnt: 2,
                frame_cnt: 0,
                data_type: DATA_TYPE_IMU,
                time_type: TIME_TYPE_NO_SYNC,
                crc32: 0,
                timestamp_ns: 5_005_000_000,
            },
            &imu_sample.encode_le(),
        );

        pipeline.on_data_packet(handle, DEV_TYPE_MID360, &pt_pkt);
        // Simulate 15 ms host scheduling / UDP recv jitter between LiDAR and IMU threads.
        thread::sleep(Duration::from_millis(15));
        pipeline.on_data_packet(handle, DEV_TYPE_MID360, &imu_pkt);

        let bytes = out_buf.0.lock().unwrap().clone();
        let mut off = 0usize;
        let mut cloud_ts = None;
        let mut imu_ts = None;
        while off + RECORD_HEADER_BYTES <= bytes.len() {
            let hdr_arr: &[u8; RECORD_HEADER_BYTES] =
                bytes[off..off + RECORD_HEADER_BYTES].try_into().unwrap();
            let hdr = RecordHeader::decode_le(hdr_arr).unwrap();
            off += RECORD_HEADER_BYTES + hdr.payload_bytes as usize;
            if hdr.record_type == RECORD_CLOUD {
                cloud_ts = Some(hdr.timestamp_ns);
            } else if hdr.record_type == RECORD_IMU {
                imu_ts = Some(hdr.timestamp_ns);
            }
        }
        let delta_ns = imu_ts.unwrap() - cloud_ts.unwrap();
        // Hardware delta is 5 ms; even with >=15 ms host sleep, delta must stay within 100 us of 5 ms.
        assert!(
            delta_ns.abs_diff(5_000_000) <= 100_000,
            "expected ~5 ms hardware delta under 15 ms jitter, got {} ns",
            delta_ns
        );
    }

    // Verifies RX silence triggers watchdog re-discovery and recovers LiDAR streaming.
    #[test]
    fn watchdog_recovers_after_rx_silence() {
        let sim_detect_sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let sim_cmd_sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        sim_detect_sock
            .set_read_timeout(Some(Duration::from_millis(10)))
            .unwrap();
        sim_cmd_sock
            .set_read_timeout(Some(Duration::from_millis(10)))
            .unwrap();
        let sim_detect_port = sim_detect_sock.local_addr().unwrap().port();
        let sim_cmd_port = sim_cmd_sock.local_addr().unwrap().port();
        let sim_stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stop_flag = Arc::clone(&sim_stop);
        let cfg_count = Arc::new(AtomicU32::new(0));
        let cfg_count_sim = Arc::clone(&cfg_count);

        let sim_thread = thread::spawn(move || {
            let mut buf = [0u8; 2048];
            while !stop_flag.load(Ordering::Relaxed) {
                if let Ok((n, src)) = sim_detect_sock.recv_from(&mut buf) {
                    if let Some(frame) = decode_cmd_frame(&buf[..n]) {
                        if frame.cmd_id == CMD_ID_LIDAR_SEARCH && frame.cmd_type == CMD_TYPE_CMD {
                            let ack = DetectionAck {
                                ret_code: 0,
                                dev_type: DEV_TYPE_MID360,
                                sn: *b"47MDN0011223344\0",
                                lidar_ip: Ipv4Addr::LOCALHOST,
                                cmd_port: sim_cmd_port,
                            };
                            let resp = encode_cmd_frame(&CmdFrame {
                                version: SDK_VERSION,
                                seq_num: frame.seq_num,
                                cmd_id: CMD_ID_LIDAR_SEARCH,
                                cmd_type: CMD_TYPE_ACK,
                                sender_type: SENDER_LIDAR,
                                data: ack.encode().to_vec(),
                            });
                            let _ = sim_detect_sock.send_to(&resp, src);
                        }
                    }
                }
                if let Ok((n, src)) = sim_cmd_sock.recv_from(&mut buf) {
                    if let Some(frame) = decode_cmd_frame(&buf[..n]) {
                        if frame.cmd_id == CMD_ID_GET_INTERNAL_INFO && frame.cmd_type == CMD_TYPE_CMD
                        {
                            let diag = DiagInternalInfoAck {
                                ret_code: 0,
                                param_num: 1,
                                params: vec![(KEY_FW_TYPE, vec![1u8])],
                            };
                            let resp = encode_cmd_frame(&CmdFrame {
                                version: SDK_VERSION,
                                seq_num: frame.seq_num,
                                cmd_id: CMD_ID_GET_INTERNAL_INFO,
                                cmd_type: CMD_TYPE_ACK,
                                sender_type: SENDER_LIDAR,
                                data: diag.encode(),
                            });
                            let _ = sim_cmd_sock.send_to(&resp, src);
                        } else if frame.cmd_id == CMD_ID_WORK_MODE_CONTROL
                            && frame.cmd_type == CMD_TYPE_CMD
                        {
                            let tlvs = decode_param_set(&frame.data).unwrap_or_default();
                            if tlvs.iter().any(|(k, _)| *k == KEY_WORK_MODE) {
                                cfg_count_sim.fetch_add(1, Ordering::SeqCst);
                            }
                            let ack = AsyncControlAck {
                                ret_code: 0,
                                error_key: 0,
                            };
                            let resp = encode_cmd_frame(&CmdFrame {
                                version: SDK_VERSION,
                                seq_num: frame.seq_num,
                                cmd_id: CMD_ID_WORK_MODE_CONTROL,
                                cmd_type: CMD_TYPE_ACK,
                                sender_type: SENDER_LIDAR,
                                data: ack.encode().to_vec(),
                            });
                            let _ = sim_cmd_sock.send_to(&resp, src);
                        }
                    }
                }
            }
        });

        let cfg = LivoxConfig {
            master_sdk: true,
            type_configs: vec![LidarEndpointConfig {
                device_type: DEV_TYPE_MID360,
                lidar_net: LidarNetInfo {
                    lidar_ip: None,
                    cmd_data_port: sim_cmd_port,
                    push_msg_port: 56200,
                    point_data_port: 56300,
                    imu_data_port: 56400,
                    log_data_port: 56500,
                },
                host_net: HostNetInfo {
                    host_ip: Some(Ipv4Addr::LOCALHOST),
                    multicast_ip: None,
                    cmd_data_port: 0,
                    push_msg_port: 0,
                    point_data_port: 0,
                    imu_data_port: 0,
                    log_data_port: 0,
                },
            }],
            custom_configs: Vec::new(),
            param_configs: Vec::new(),
        };
        let opts = DriverNetworkOptions {
            detection_port: 0,
            discovery_targets: vec![SocketAddr::V4(SocketAddrV4::new(
                Ipv4Addr::LOCALHOST,
                sim_detect_port,
            ))],
            discovery_interval: Duration::from_millis(30),
            command_timeout: Duration::from_millis(100),
            max_command_retries: 2,
            allow_same_host_ip: true,
            listen_broadcast_socket: false,
            rx_watchdog_timeout: Duration::from_millis(120),
        };
        let exit_state = Arc::new(StreamExitState::new());
        let sink: Arc<dyn StreamSink> = Arc::new(Ltu1WriterSink::new(SharedBuf::default()));
        let pipeline = Arc::new(StreamPipeline::new(0.0, 0.0, Arc::clone(&exit_state), sink));
        let driver =
            LivoxUdpDriver::start(cfg, opts, pipeline, exit_state).expect("start driver");

        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline && cfg_count.load(Ordering::SeqCst) < 2 {
            thread::sleep(Duration::from_millis(15));
        }
        driver.stop();
        sim_stop.store(true, Ordering::Relaxed);
        sim_thread.join().unwrap();
        assert!(
            cfg_count.load(Ordering::SeqCst) >= 2,
            "expected watchdog to re-discover and re-configure after RX silence"
        );
    }
}
