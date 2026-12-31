#![forbid(unsafe_code)]

//! Pure-Rust Brainstem gRPC adapter (`DosoBody`) implementing `Body`.

use std::fs;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tokio::runtime::{Builder as RtBuilder, Runtime};
use tokio::sync::mpsc;
use tokio::task::JoinHandle;
use tokio_stream::wrappers::ReceiverStream;
use tokio_stream::StreamExt;
use tonic::transport::{Certificate, Channel, ClientTlsConfig, Endpoint, Identity};
use tonic::{Code, Status};

use crate::common::{
    AdapterDiagnostics, BodyAction, BodyResult, BodyState, Capabilities, ControlState,
    ExternalState, HardwareTelemetry, HealthState, MotionError, Posture, ProfileState, Velocity,
    K_DRIVER_MOTION_PRINCIPAL,
};
use crate::config::{is_loopback_host, DriverConfig};
use crate::runtime::body::{steady_now_ns, Body, ExternalFrame};
use crate::runtime::proto::{
    control_owner_name, reject_reason_name, AcquireControlRequest, BodyHeightStatus, ControlLease,
    ControlLeaseRequest, ControlStatus, ExternalControlClient, ExternalEnterRequest,
    ExternalFrameMsg, ExternalJointCmd, ExternalSession, ExternalStatus, MotorStatusResponse,
    ProfileInfo, ProfileRequest, Quaternion as ProtoQuaternion, RobotControlClient, Vector3,
    Voltage, WalkRequest, CMS_STATE_DAMPING, CMS_STATE_GROUNDED, CMS_STATE_STANDING,
    CMS_STATE_TRANSITIONING, CMS_STATE_WALKING, CMS_STATE_ZERO, CONTROL_OWNER_GRPC,
    REJECT_LEASE_EXPIRED, REJECT_LEASE_MISSING, ROBOT_MODE_AVAILABILITY_AVAILABLE,
    ROBOT_MODE_KIND_BODY_HEIGHT_PROFILE, ROBOT_MODE_KIND_LOCOMOTION_PROFILE,
};

// Brainstem enforces an 18 ms minimum gap between checked velocity commands;
// 18.5 ms stamped before send leaves jitter margin without dropping 50 Hz (20 ms) ticks.
const WALK_MIN_SPACING: Duration = Duration::from_micros(18_500);
// Bound high-rate motion and lease RPCs well below Brainstem's 450 ms watchdog and
// navd's 1.0 s driver-control freshness window; lifecycle/posture RPCs keep cfg.rpc_timeout_ms.
const MOTION_RPC_TIMEOUT: Duration = Duration::from_millis(200);
const EXTERNAL_STATUS_POLL_PERIOD: Duration = Duration::from_millis(250);
const EXTERNAL_STREAM_CAPACITY: usize = 8;
const DOSO_IMU_MAX_AGE: Duration = Duration::from_millis(500);
const IMU_RECONNECT_DELAY: Duration = Duration::from_millis(200);
const DOSO_TRANSIENT_TIMEOUT_LIMIT: u32 = 3;

const TELEMETRY_POLL_TICK: Duration = Duration::from_millis(250);
const MOTOR_STATUS_POLL_PERIOD: Duration = Duration::from_millis(2000);
const VOLTAGE_POLL_PERIOD: Duration = Duration::from_millis(3000);
const BODY_HEIGHT_POLL_PERIOD: Duration = Duration::from_millis(2000);
// Poll strictly faster than TELEMETRY_STALE_TIMEOUT (5 s) so profile/height never flap stale.
const PROFILE_POLL_PERIOD: Duration = Duration::from_millis(2000);
const UNIMPLEMENTED_BACKOFF: Duration = Duration::from_secs(30);
const ERROR_BACKOFF: Duration = Duration::from_secs(1);
const TELEMETRY_STALE_TIMEOUT: Duration = Duration::from_secs(5);
const IMU_READ_TIMEOUT: Duration = Duration::from_secs(2);

const FATAL_MOTOR_ERROR_MASK: u32 = 0x08 | 0x20 | 0x80;
const BATTERY_14S_EMPTY_V: f64 = 43.0;
const BATTERY_14S_FULL_V: f64 = 58.8;

/// Convert a Hamilton quaternion `(w, x, y, z)` into `(roll_deg, pitch_deg)`.
pub(crate) fn quaternion_to_roll_pitch_deg(w: f64, x: f64, y: f64, z: f64) -> Option<(f64, f64)> {
    if !(w.is_finite() && x.is_finite() && y.is_finite() && z.is_finite()) {
        return None;
    }
    let norm_sq = w * w + x * x + y * y + z * z;
    if !norm_sq.is_finite() || norm_sq <= 1e-12 {
        return None;
    }
    let inv = norm_sq.sqrt().recip();
    let (w, x, y, z) = (w * inv, x * inv, y * inv, z * inv);
    let roll_deg = (2.0 * (w * x + y * z))
        .atan2(1.0 - 2.0 * (x * x + y * y))
        .to_degrees();
    let pitch_deg = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin().to_degrees();
    (roll_deg.is_finite() && pitch_deg.is_finite()).then_some((roll_deg, pitch_deg))
}

fn quat_to_roll_pitch_deg(q: &ProtoQuaternion) -> Option<(f64, f64)> {
    // Brainstem cms.proto reports world -> body rotation; conjugate to body -> world.
    quaternion_to_roll_pitch_deg(q.w, -q.x, -q.y, -q.z)
}

/// Estimate 14S battery state-of-charge (%) from bus voltage.
pub(crate) fn estimate_battery_soc_pct(voltage_v: f64) -> Option<f64> {
    if !voltage_v.is_finite() || voltage_v <= 5.0 {
        return None;
    }
    let pct = ((voltage_v - BATTERY_14S_EMPTY_V) / (BATTERY_14S_FULL_V - BATTERY_14S_EMPTY_V)
        * 100.0)
        .clamp(0.0, 100.0);
    Some((pct * 10.0).round() / 10.0)
}

fn extract_min_valid_voltage(values: &[f64]) -> Option<f64> {
    values
        .iter()
        .copied()
        .filter(|v| v.is_finite() && *v > 5.0 && *v < 120.0)
        .reduce(f64::min)
}

fn profile_indicates_body_height(info: &ProfileInfo) -> bool {
    info.active_mode_id.eq_ignore_ascii_case("height")
        || info.mode_capabilities.iter().any(|cap| {
            cap.kind == ROBOT_MODE_KIND_BODY_HEIGHT_PROFILE
                && ((!info.active_mode_id.is_empty() && cap.id == info.active_mode_id)
                    || (!info.current.is_empty() && cap.profile_id == info.current))
        })
}

fn poll_backoff(status: &Status) -> Duration {
    if status.code() == Code::Unimplemented {
        UNIMPLEMENTED_BACKOFF
    } else {
        ERROR_BACKOFF
    }
}

fn status_error_msg(rpc: &str, status: &Status) -> String {
    if status.message().is_empty() {
        format!("{rpc}: {:?}", status.code())
    } else {
        format!("{rpc}: {}", status.message())
    }
}

#[derive(Clone, Debug, Default)]
struct DosoTelemetrySnapshot {
    roll_deg: Option<f64>,
    pitch_deg: Option<f64>,
    imu_updated_at: Option<Instant>,
    battery_voltage_v: Option<f64>,
    battery_soc_pct: Option<f64>,
    voltage_updated_at: Option<Instant>,
    max_motor_temp_c: Option<f64>,
    motor_voltage_fallback_v: Option<f64>,
    motor_fault_recoverable: Option<bool>,
    motor_updated_at: Option<Instant>,
    body_height_m: Option<f64>,
    height_updated_at: Option<Instant>,
    active_profile: String,
    profile_height_active: bool,
    profile_updated_at: Option<Instant>,
}

impl DosoTelemetrySnapshot {
    fn apply_motor_status(&mut self, resp: &MotorStatusResponse, now: Instant) {
        let mut max_temp: Option<f64> = None;
        let mut min_vbus: Option<f64> = None;
        let mut any_fatal = false;
        for m in &resp.motors {
            if !m.online {
                continue;
            }
            if m.temperature.is_finite() && (-40.0..=200.0).contains(&m.temperature) {
                max_temp = Some(max_temp.map_or(m.temperature, |cur| cur.max(m.temperature)));
            }
            if m.voltage.is_finite() && m.voltage > 5.0 && m.voltage < 120.0 {
                min_vbus = Some(min_vbus.map_or(m.voltage, |cur| cur.min(m.voltage)));
            }
            if (m.status_code & FATAL_MOTOR_ERROR_MASK) != 0
                || m.errors.iter().any(|&err| (err & FATAL_MOTOR_ERROR_MASK) != 0)
            {
                any_fatal = true;
            }
        }
        self.max_motor_temp_c = max_temp;
        self.motor_voltage_fallback_v = min_vbus;
        self.motor_fault_recoverable = Some(!any_fatal);
        self.motor_updated_at = Some(now);
    }

    fn apply_voltage(&mut self, resp: &Voltage, now: Instant) {
        if let Some(v) = extract_min_valid_voltage(&resp.values) {
            self.battery_voltage_v = Some(v);
            self.battery_soc_pct = estimate_battery_soc_pct(v);
            self.voltage_updated_at = Some(now);
        }
    }

    fn apply_body_height(&mut self, resp: &BodyHeightStatus, now: Instant) {
        self.body_height_m = (resp.supported
            && resp.current_height_m.is_finite()
            && resp.current_height_m > 0.0)
            .then_some(resp.current_height_m);
        self.height_updated_at = Some(now);
    }

    fn apply_profile(&mut self, info: &ProfileInfo, now: Instant) {
        if !info.current.is_empty() {
            self.active_profile = info.current.clone();
        }
        self.profile_height_active = profile_indicates_body_height(info);
        self.profile_updated_at = Some(now);
    }

    fn set_imu(&mut self, attitude: Option<(f64, f64)>) {
        match attitude {
            Some((roll_deg, pitch_deg)) => {
                self.roll_deg = Some(roll_deg);
                self.pitch_deg = Some(pitch_deg);
                self.imu_updated_at = Some(Instant::now());
            }
            None => {
                self.roll_deg = None;
                self.pitch_deg = None;
                self.imu_updated_at = None;
            }
        }
    }

    fn fresh(at: Option<Instant>, now: Instant) -> bool {
        at.is_some_and(|t| now.saturating_duration_since(t) <= TELEMETRY_STALE_TIMEOUT)
    }

    fn fresh_imu(at: Option<Instant>, now: Instant) -> bool {
        at.is_some_and(|t| now.saturating_duration_since(t) <= DOSO_IMU_MAX_AGE)
    }

    fn effective_body_telemetry(&self, now: Instant) -> (HardwareTelemetry, Option<f64>) {
        let imu_ok = Self::fresh_imu(self.imu_updated_at, now);
        let motor_ok = Self::fresh(self.motor_updated_at, now);
        let voltage_ok = Self::fresh(self.voltage_updated_at, now);
        let height_ok = Self::fresh(self.height_updated_at, now);

        let battery_voltage_v = if voltage_ok {
            self.battery_voltage_v
        } else if motor_ok {
            self.motor_voltage_fallback_v
        } else {
            None
        };
        let battery_soc_pct = if voltage_ok {
            self.battery_soc_pct
        } else {
            battery_voltage_v.and_then(estimate_battery_soc_pct)
        };
        let telemetry = HardwareTelemetry {
            roll_deg: imu_ok.then_some(self.roll_deg).flatten(),
            pitch_deg: imu_ok.then_some(self.pitch_deg).flatten(),
            battery_soc_pct,
            battery_voltage_v,
            battery_current_a: None,
            max_motor_temp_c: motor_ok.then_some(self.max_motor_temp_c).flatten(),
            // DOSO Brainstem has no dedicated hardware E-STOP pin; damping is reported via `fsm`.
            hw_estop_active: Some(false),
            fault_recoverable: motor_ok.then_some(self.motor_fault_recoverable).flatten(),
        };
        (telemetry, height_ok.then_some(self.body_height_m).flatten())
    }
}

fn spawn_telemetry_poller(
    rt: &Runtime,
    channel: Channel,
    rpc_timeout: Duration,
    shared: Arc<Mutex<DosoTelemetrySnapshot>>,
    stop: Arc<AtomicBool>,
) -> JoinHandle<()> {
    let effective_timeout = rpc_timeout.max(Duration::from_millis(250));
    rt.spawn(async move {
        let mut client = RobotControlClient::new(channel, effective_timeout);
        let now = Instant::now();
        let (mut next_motor, mut next_voltage, mut next_height, mut next_profile) = (now, now, now, now);

        macro_rules! poll_step {
            ($next:expr, $period:expr, $call:expr, $apply:ident) => {
                if !stop.load(Ordering::Relaxed) && Instant::now() >= $next {
                    $next = match $call.await {
                        Ok(resp) => {
                            let ts = Instant::now();
                            if let Ok(mut guard) = shared.lock() {
                                guard.$apply(&resp, ts);
                            }
                            ts + $period
                        }
                        Err(st) => Instant::now() + poll_backoff(&st),
                    };
                }
            };
        }

        while !stop.load(Ordering::Relaxed) {
            poll_step!(next_motor, MOTOR_STATUS_POLL_PERIOD, client.get_motor_status(), apply_motor_status);
            poll_step!(next_voltage, VOLTAGE_POLL_PERIOD, client.get_voltage(), apply_voltage);
            poll_step!(next_height, BODY_HEIGHT_POLL_PERIOD, client.get_body_height_status(), apply_body_height);
            poll_step!(next_profile, PROFILE_POLL_PERIOD, client.get_profile(), apply_profile);
            if stop.load(Ordering::Relaxed) {
                break;
            }
            tokio::time::sleep(TELEMETRY_POLL_TICK).await;
        }
    })
}

fn spawn_imu_listener(
    rt: &Runtime,
    stream_channel: Channel,
    open_timeout: Duration,
    shared: Arc<Mutex<DosoTelemetrySnapshot>>,
    stop: Arc<AtomicBool>,
) -> JoinHandle<()> {
    let effective_open_timeout = open_timeout.max(Duration::from_millis(500));
    rt.spawn(async move {
        let mut client = RobotControlClient::new(stream_channel, effective_open_timeout);
        while !stop.load(Ordering::Relaxed) {
            let mut stream = match tokio::time::timeout(effective_open_timeout, client.listen_imu()).await {
                Ok(Ok(resp)) => resp.into_inner(),
                Ok(Err(st)) => {
                    tokio::time::sleep(poll_backoff(&st)).await;
                    continue;
                }
                Err(_) => {
                    tokio::time::sleep(ERROR_BACKOFF).await;
                    continue;
                }
            };

            while !stop.load(Ordering::Relaxed) {
                match tokio::time::timeout(IMU_READ_TIMEOUT, stream.message()).await {
                    Ok(Ok(Some(imu))) => {
                        let attitude = imu.quaternion.as_ref().and_then(quat_to_roll_pitch_deg);
                        if let Ok(mut guard) = shared.lock() {
                            guard.set_imu(attitude);
                        }
                    }
                    _ => {
                        if let Ok(mut guard) = shared.lock() {
                            guard.set_imu(None);
                        }
                        break;
                    }
                }
            }
            if !stop.load(Ordering::Relaxed) {
                tokio::time::sleep(IMU_RECONNECT_DELAY).await;
            }
        }
    })
}

fn format_target(host: &str, port: u16) -> String {
    if host.contains(':') && !host.starts_with('[') {
        format!("[{host}]:{port}")
    } else {
        format!("{host}:{port}")
    }
}

fn cms_kind_fsm_name(kind: i32) -> &'static str {
    match kind {
        CMS_STATE_ZERO => "zero",
        CMS_STATE_GROUNDED => "grounded",
        CMS_STATE_STANDING => "standing",
        CMS_STATE_WALKING => "walking",
        CMS_STATE_TRANSITIONING => "transitioning",
        CMS_STATE_DAMPING => "damping",
        _ => "unknown",
    }
}

fn cms_kind_posture(kind: i32) -> Posture {
    match kind {
        CMS_STATE_STANDING | CMS_STATE_WALKING => Posture::Standing,
        CMS_STATE_GROUNDED => Posture::Sitting,
        CMS_STATE_DAMPING => Posture::Damping,
        CMS_STATE_TRANSITIONING => Posture::Transitioning,
        _ => Posture::Unknown,
    }
}

fn is_transport_error(code: Code) -> bool {
    matches!(
        code,
        Code::Unavailable
            | Code::DeadlineExceeded
            | Code::Cancelled
            | Code::Unknown
            | Code::Internal
            | Code::ResourceExhausted
            | Code::Aborted
            | Code::DataLoss
    )
}

fn status_reason_slug(code: Code) -> &'static str {
    match code {
        Code::Unimplemented => "protocol_incompatible",
        Code::FailedPrecondition => "failed_precondition",
        Code::InvalidArgument => "invalid_argument",
        Code::PermissionDenied => "permission_denied",
        Code::Unauthenticated => "unauthenticated",
        Code::NotFound => "not_found",
        Code::AlreadyExists => "already_exists",
        Code::OutOfRange => "out_of_range",
        Code::DeadlineExceeded => "rpc_timeout",
        _ => "transport_error",
    }
}

fn is_driver_grpc_lease(status: &ControlStatus) -> bool {
    status.grpc_lease_active
        && status.owner == CONTROL_OWNER_GRPC
        && (status.owner_id.is_empty() || status.owner_id == K_DRIVER_MOTION_PRINCIPAL)
}

fn compute_motion_ready(state: &ControlState, server_ready_for_walk: bool) -> bool {
    state.connected
        && state.control_assured
        && state.lease_valid
        && state.initial_zero_acknowledged
        && state.motors_enabled
        && !state.critical_fault
        && server_ready_for_walk
        && matches!(state.fsm.as_str(), "standing" | "walking")
}

fn external_from_proto(src: &ExternalStatus) -> ExternalState {
    ExternalState {
        session_id: src.session_id.clone(),
        selected: src.selected,
        active: src.active,
        motors_enabled: src.motor_output_enabled,
        last_sequence: src.last_sequence,
        reason: src.reason.clone(),
        input_window: src.input_window,
        fresh: true,
        joint_count: src.joint_count,
        motor_disable_confirmed: src.motor_disable_confirmed,
    }
}

struct ExternalBridge {
    client: ExternalControlClient,
    session_id: String,
    session_token: String,
    status: Arc<Mutex<ExternalState>>,
    next_query: Option<Instant>,
    stream_tx: Option<mpsc::Sender<ExternalFrameMsg>>,
}

impl ExternalBridge {
    fn new(channel: Channel, timeout: Duration) -> Self {
        Self {
            client: ExternalControlClient::new(channel, timeout),
            session_id: String::new(),
            session_token: String::new(),
            status: Arc::new(Mutex::new(ExternalState::default())),
            next_query: None,
            stream_tx: None,
        }
    }

    fn close_stream(&mut self) {
        self.stream_tx = None;
    }

    fn mark_stale(&mut self) {
        self.next_query = None;
        if let Ok(mut guard) = self.status.lock() {
            guard.fresh = false;
        }
    }

    fn sync_status(&mut self, ext: &ExternalStatus) {
        if let Ok(mut guard) = self.status.lock() {
            *guard = external_from_proto(ext);
        }
        if !ext.selected && ext.motor_disable_confirmed {
            self.session_id.clear();
            self.session_token.clear();
        } else if ext.selected {
            if !ext.session_id.is_empty() {
                self.session_id = ext.session_id.clone();
            }
            if !ext.session_token.is_empty() {
                self.session_token = ext.session_token.clone();
            }
        }
    }

    fn snapshot(&self) -> ExternalState {
        self.status.lock().map(|g| g.clone()).unwrap_or_default()
    }
}

pub struct DosoBody {
    rt: Runtime,
    target: String,
    client: RobotControlClient,
    motion_client: RobotControlClient,
    motion_timeout: Duration,
    external: Mutex<ExternalBridge>,
    telemetry: Arc<Mutex<DosoTelemetrySnapshot>>,
    telemetry_stop: Arc<AtomicBool>,
    telemetry_tasks: Vec<JoinHandle<()>>,
    lease_token: String,
    consecutive_rpc_timeouts: u32,
    sequence: u64,
    initial_zero_acknowledged: bool,
    last_walk_at: Option<Instant>,
    last_control: ControlState,
    last_body: BodyState,
}

impl Drop for DosoBody {
    fn drop(&mut self) {
        self.telemetry_stop.store(true, Ordering::SeqCst);
        for task in self.telemetry_tasks.drain(..) {
            task.abort();
        }
    }
}

impl DosoBody {
    pub fn new(cfg: &DriverConfig) -> Result<Self, MotionError> {
        if cfg.host.is_empty() {
            return Err(MotionError::runtime("Brainstem host must not be empty"));
        }
        if cfg.port == 0 {
            return Err(MotionError::runtime("Brainstem port must be positive"));
        }
        if cfg.brainstem_tls.partially_configured() {
            return Err(MotionError::runtime(
                "Brainstem mTLS requires CA, client certificate, and private key files",
            ));
        }
        if !cfg.brainstem_tls.enabled() && !is_loopback_host(&cfg.host) {
            return Err(MotionError::runtime("remote Brainstem requires mTLS credentials"));
        }

        let target = format_target(&cfg.host, cfg.port);
        let scheme = if cfg.brainstem_tls.enabled() { "https" } else { "http" };
        let timeout = Duration::from_millis(cfg.rpc_timeout_ms.max(1) as u64);

        let mut base_endpoint = Endpoint::from_shared(format!("{scheme}://{target}"))
            .map_err(|e| MotionError::runtime(format!("invalid Brainstem URI: {e}")))?
            .connect_timeout(timeout)
            .tcp_nodelay(true);

        if cfg.brainstem_tls.enabled() {
            let read_pem = |label: &str, path: &str| {
                fs::read(path)
                    .map_err(|e| MotionError::io(format!("failed to read Brainstem {label} file {path}: {e}")))
            };
            let ca = read_pem("CA", &cfg.brainstem_tls.ca_file)?;
            let cert = read_pem("cert", &cfg.brainstem_tls.certificate_file)?;
            let key = read_pem("key", &cfg.brainstem_tls.private_key_file)?;
            let domain = if cfg.brainstem_tls.server_name.is_empty() {
                cfg.host.clone()
            } else {
                cfg.brainstem_tls.server_name.clone()
            };
            let tls = ClientTlsConfig::new()
                .ca_certificate(Certificate::from_pem(ca))
                .identity(Identity::from_pem(cert, key))
                .domain_name(domain);
            base_endpoint = base_endpoint
                .tls_config(tls)
                .map_err(|e| MotionError::runtime(format!("invalid Brainstem TLS config: {e}")))?;
        }

        let endpoint = base_endpoint.clone().timeout(timeout);
        let rt = RtBuilder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .thread_name("doso-grpc")
            .build()
            .map_err(|e| MotionError::runtime(format!("failed to start gRPC runtime: {e}")))?;

        // Keep background telemetry and ListenImu on separate channels so they never contend
        // with 50 Hz WalkChecked control RPCs.
        let (channel, telemetry_channel, stream_channel) = {
            let _guard = rt.enter();
            (endpoint.connect_lazy(), endpoint.connect_lazy(), base_endpoint.connect_lazy())
        };

        let telemetry = Arc::new(Mutex::new(DosoTelemetrySnapshot::default()));
        let telemetry_stop = Arc::new(AtomicBool::new(false));
        let poller = spawn_telemetry_poller(
            &rt, telemetry_channel, timeout, Arc::clone(&telemetry), Arc::clone(&telemetry_stop),
        );
        let imu_listener = spawn_imu_listener(
            &rt, stream_channel, timeout, Arc::clone(&telemetry), Arc::clone(&telemetry_stop),
        );

        let motion_timeout = timeout.min(MOTION_RPC_TIMEOUT);
        Ok(Self {
            rt,
            target,
            client: RobotControlClient::new(channel.clone(), timeout),
            // Let tokio::time::timeout(motion_timeout, ...) enforce the deterministic
            // Code::DeadlineExceeded ("rpc_timeout") bound without racing tonic's transport timeout.
            motion_client: RobotControlClient::new(channel.clone(), timeout),
            motion_timeout,
            external: Mutex::new(ExternalBridge::new(channel, timeout)),
            telemetry,
            telemetry_stop,
            telemetry_tasks: vec![poller, imu_listener],
            lease_token: String::new(),
            consecutive_rpc_timeouts: 0,
            sequence: 0,
            initial_zero_acknowledged: false,
            last_walk_at: None,
            last_control: ControlState::default(),
            last_body: BodyState::default(),
        })
    }

    fn apply_body_telemetry(&self, body: &mut BodyState, now: Instant) -> Option<(HardwareTelemetry, Option<f64>, bool, String)> {
        let guard = self.telemetry.lock().ok()?;
        let (hw_tel, height_m) = guard.effective_body_telemetry(now);
        body.telemetry = hw_tel;
        body.height_available = height_m.is_some();
        if let Some(h) = height_m {
            body.height_m = h;
        }
        let profile_ok = DosoTelemetrySnapshot::fresh(guard.profile_updated_at, now);
        let height_active = profile_ok && guard.profile_height_active;
        let active_profile = if profile_ok { guard.active_profile.clone() } else { String::new() };
        Some((hw_tel, height_m, height_active, active_profile))
    }

    fn merge_cached_telemetry(&self, body: &mut BodyState, control: &mut ControlState) {
        if let Some((hw_tel, height_m, height_active, active_profile)) =
            self.apply_body_telemetry(body, Instant::now())
        {
            control.telemetry = hw_tel;
            control.body_height_m = height_m;
            control.body_height_active = height_active;
            if !active_profile.is_empty() {
                control.active_profile = active_profile;
            }
        }
        // Trust Brainstem's authoritative ControlStatus.critical_motor_fault rather than
        // synthesizing control.critical_fault from polled MotorState bitmasks.
    }

    fn set_lease(&mut self, token: String) {
        self.lease_token = token;
        self.client
            .set_control_auth(Some(K_DRIVER_MOTION_PRINCIPAL), Some(&self.lease_token));
        self.motion_client
            .set_control_auth(Some(K_DRIVER_MOTION_PRINCIPAL), Some(&self.lease_token));
    }

    fn clear_lease(&mut self) {
        self.lease_token.clear();
        self.consecutive_rpc_timeouts = 0;
        self.initial_zero_acknowledged = false;
        self.client.clear_control_auth();
        self.motion_client.clear_control_auth();
    }

    fn ok_result(&self, ok: bool, accepted: bool, calls: u32, stop_confirmed: bool) -> BodyResult {
        BodyResult {
            ok,
            transport_ok: true,
            accepted,
            state: self.last_control.clone(),
            error: String::new(),
            calls,
            stop_confirmed,
        }
    }

    fn err_result(&self, transport_ok: bool, error: String, calls: u32) -> BodyResult {
        BodyResult {
            ok: false,
            transport_ok,
            accepted: false,
            state: self.last_control.clone(),
            error,
            calls,
            stop_confirmed: false,
        }
    }

    fn reject_local(&self, reason: impl Into<String>, clear_ready: bool) -> BodyResult {
        let reason = reason.into();
        let mut state = self.last_control.clone();
        if clear_ready {
            state.ready = false;
        }
        state.reason = reason.clone();
        BodyResult {
            ok: false,
            transport_ok: true,
            accepted: false,
            state,
            error: reason,
            calls: 0,
            stop_confirmed: false,
        }
    }

    fn apply_control_status(&mut self, status: &ControlStatus, stamp_body: bool) -> bool {
        self.consecutive_rpc_timeouts = 0;
        let kind = status.fsm.as_ref().map_or(-1, |f| f.kind);
        let fsm = cms_kind_fsm_name(kind);
        let server_lease = is_driver_grpc_lease(status);
        let own_lease = !self.lease_token.is_empty() && server_lease;

        let mut next = ControlState {
            connected: true,
            ready: false,
            motors_enabled: status.motor_output_enabled,
            critical_fault: status.critical_motor_fault,
            control_assured: own_lease,
            lease_valid: server_lease,
            lease_remaining_ms: status.lease_remaining_ms,
            accepted_sequence: status.last_accepted_sequence,
            initial_zero_acknowledged: self.initial_zero_acknowledged,
            fsm: fsm.to_string(),
            reason: reject_reason_name(status.last_decision).to_string(),
            owner: control_owner_name(status.owner).to_string(),
            owner_id: status.owner_id.clone(),
            telemetry: HardwareTelemetry::default(),
            body_height_m: None,
            body_height_active: false,
            active_profile: self.last_control.active_profile.clone(),
        };
        let mut body = self.last_body;
        self.merge_cached_telemetry(&mut body, &mut next);
        next.ready = compute_motion_ready(&next, status.ready_for_walk);
        self.last_control = next;
        self.last_body = body;

        let fresh = fsm != "unknown";
        self.last_body.fresh = fresh;
        self.last_body.posture = if fresh { cms_kind_posture(kind) } else { Posture::Unknown };
        if stamp_body && fresh {
            self.last_body.observed_at_ns = steady_now_ns();
        }
        self.last_body.velocity = Velocity::default();
        self.last_body.velocity_available = false;
        self.last_body.odometry_position_available = false;
        status.ready_for_walk
    }

    fn rpc_error(&mut self, rpc: &str, status: Status, clear_lease_on_transport: bool) -> BodyResult {
        let code = status.code();
        let transport_ok = !is_transport_error(code);
        let transient_timeout = code == Code::DeadlineExceeded
            && clear_lease_on_transport
            && !self.lease_token.is_empty();
        if transient_timeout {
            self.consecutive_rpc_timeouts = self.consecutive_rpc_timeouts.saturating_add(1);
        } else if !transport_ok {
            self.consecutive_rpc_timeouts = 0;
        }
        let keep_lease =
            transient_timeout && self.consecutive_rpc_timeouts < DOSO_TRANSIENT_TIMEOUT_LIMIT;
        if !transport_ok && clear_lease_on_transport && !keep_lease {
            self.clear_lease();
        }
        self.last_control.connected = transport_ok || keep_lease;
        if !keep_lease {
            self.last_control.ready = false;
        }
        if !transport_ok && !keep_lease {
            self.last_control.control_assured = false;
            self.last_control.initial_zero_acknowledged = false;
            self.last_body.fresh = false;
        }
        self.last_control.reason = status_reason_slug(code).to_string();
        self.err_result(transport_ok, status_error_msg(rpc, &status), 1)
    }

    fn reject_lease(&mut self, lease: &ControlLease) -> BodyResult {
        self.clear_lease();
        if let Some(st) = lease.status.as_ref() {
            self.apply_control_status(st, false);
        } else {
            self.last_control.initial_zero_acknowledged = false;
        }
        let reason = reject_reason_name(lease.reason);
        self.last_control.reason = if reason.is_empty() { "lease_rejected" } else { reason }.to_string();
        self.last_control.ready = false;
        self.last_control.control_assured = false;
        self.err_result(true, self.last_control.reason.clone(), 1)
    }

    fn ack_initial_zero(&mut self) -> BodyResult {
        // Skip stamping WALK_MIN_SPACING for the post-acquire zero-velocity ack so the
        // first real motion command after 5 s idle is never silently dropped.
        let mut zero = self.walk_checked(Velocity::default(), false);
        zero.calls = zero.calls.saturating_add(1);
        if zero.accepted {
            zero.ok = zero.state.ready;
        }
        zero
    }

    fn walk_checked(&mut self, vel: Velocity, stamp_spacing: bool) -> BodyResult {
        if self.lease_token.is_empty() {
            self.last_control.ready = false;
            self.last_control.control_assured = false;
            self.last_control.reason = "lease_missing".to_string();
            return self.err_result(true, "lease_missing".to_string(), 0);
        }

        // Never block the control loop or delay zero-velocity stops.
        if !vel.is_zero() && self.last_walk_at.is_some_and(|prev| prev.elapsed() < WALK_MIN_SPACING) {
            return self.ok_result(self.last_control.ready, true, 0, false);
        }

        self.sequence = self.sequence.saturating_add(1);
        let sent_seq = self.sequence;
        let req = WalkRequest {
            token: self.lease_token.clone(),
            sequence: sent_seq,
            direction: Some(Vector3 {
                x: vel.vx_mps,
                y: vel.vy_mps,
                z: vel.yaw_rps,
            }),
        };

        let sent_at = Instant::now();
        let motion_timeout = self.motion_timeout;
        let rt = &self.rt;
        let motion_client = &mut self.motion_client;
        let resp = match rt.block_on(async {
            tokio::time::timeout(motion_timeout, motion_client.walk_checked(req)).await
        }) {
            Ok(res) => res,
            Err(_) => Err(Status::deadline_exceeded("WalkChecked timeout")),
        };
        if stamp_spacing {
            self.last_walk_at = Some(sent_at);
        }

        let ack = match resp {
            Ok(ack) => ack,
            Err(status) => return self.rpc_error("WalkChecked", status, true),
        };

        let server_ready = ack
            .status
            .as_ref()
            .map(|st| self.apply_control_status(st, false))
            .unwrap_or(false);
        let status_seq = ack.status.as_ref().map_or(0, |st| st.last_accepted_sequence);

        if !ack.accepted {
            if !self.last_control.lease_valid
                || matches!(ack.reason, REJECT_LEASE_MISSING | REJECT_LEASE_EXPIRED)
            {
                self.clear_lease();
                self.last_control.control_assured = false;
            }
            let reason = reject_reason_name(ack.reason);
            if !reason.is_empty() {
                self.last_control.reason = reason.to_string();
            } else if self.last_control.reason.is_empty() {
                self.last_control.reason = "command_rejected".to_string();
            }
            self.last_control.ready = false;
            return self.err_result(true, self.last_control.reason.clone(), 1);
        }

        // Tolerate 1-frame `status.last_accepted_sequence` lag when Brainstem explicitly
        // accepted `sent_seq` under our valid lease; still reject genuine ack.sequence mismatch.
        if ack.sequence != sent_seq || (!self.last_control.lease_valid && status_seq != sent_seq) {
            if !self.last_control.lease_valid {
                self.clear_lease();
                self.last_control.control_assured = false;
                self.last_control.initial_zero_acknowledged = false;
            }
            self.last_control.ready = false;
            self.last_control.reason = "ack_sequence_mismatch".to_string();
            return self.err_result(
                true,
                format!(
                    "WalkChecked ack sequence mismatch: sent {sent_seq}, ack {}, status {status_seq}",
                    ack.sequence
                ),
                1,
            );
        }

        if vel.is_zero() {
            self.initial_zero_acknowledged = true;
        }
        self.last_control.accepted_sequence = self.last_control.accepted_sequence.max(sent_seq);
        self.last_control.initial_zero_acknowledged = self.initial_zero_acknowledged;
        self.last_control.ready = compute_motion_ready(&self.last_control, server_ready);
        if self.last_control.reason.is_empty() {
            self.last_control.reason = "accepted".to_string();
        }
        self.ok_result(true, true, 1, false)
    }

    fn remember_external(&mut self, rpc: &str, resp: Result<ExternalStatus, Status>) -> BodyResult {
        match resp {
            Ok(ext) => {
                if let Ok(mut guard) = self.external.lock() {
                    guard.sync_status(&ext);
                }
                let mut ctrl = self.last_control.clone();
                ctrl.connected = true;
                ctrl.ready = false;
                ctrl.control_assured = false;
                ctrl.lease_valid = false;
                ctrl.motors_enabled = ext.motor_output_enabled;
                ctrl.owner = if ext.selected { "external" } else { "none" }.to_string();
                ctrl.owner_id = if ext.selected {
                    K_DRIVER_MOTION_PRINCIPAL.to_string()
                } else {
                    String::new()
                };
                ctrl.reason = ext.reason.clone();
                self.last_control = ctrl;
                self.ok_result(true, true, 1, ext.motor_disable_confirmed)
            }
            Err(status) => {
                let mut res = self.rpc_error(rpc, status, false);
                res.state.ready = false;
                res.state.control_assured = false;
                res.state.lease_valid = false;
                res.state.reason = res.error.clone();
                self.last_control = res.state.clone();
                res
            }
        }
    }

    fn external_token(&self) -> String {
        self.external
            .lock()
            .map(|g| g.session_token.clone())
            .unwrap_or_default()
    }
}

impl Body for DosoBody {
    fn refresh(&mut self) -> BodyResult {
        if self.external_selected() {
            let resp = {
                let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
                self.rt.block_on(guard.client.get_status())
            };
            return self.remember_external("RobotExternalControl/GetStatus", resp);
        }

        if self.lease_token.is_empty() {
            let req = AcquireControlRequest {
                client_id: K_DRIVER_MOTION_PRINCIPAL.to_string(),
            };
            let lease = match self.rt.block_on(self.client.acquire_control(req)) {
                Ok(lease) => lease,
                Err(status) => return self.rpc_error("AcquireControl", status, true),
            };
            if !lease.accepted || lease.token.is_empty() {
                return self.reject_lease(&lease);
            }
            self.set_lease(lease.token);
            self.initial_zero_acknowledged = false;
            if let Some(st) = lease.status.as_ref() {
                self.apply_control_status(st, false);
            }
            return self.ack_initial_zero();
        }

        let req = ControlLeaseRequest {
            token: self.lease_token.clone(),
        };
        let motion_timeout = self.motion_timeout;
        let rt = &self.rt;
        let motion_client = &mut self.motion_client;
        let lease_resp = match rt.block_on(async {
            tokio::time::timeout(motion_timeout, motion_client.renew_control_lease(req)).await
        }) {
            Ok(res) => res,
            Err(_) => Err(Status::deadline_exceeded("RenewControlLease timeout")),
        };
        let lease = match lease_resp {
            Ok(lease) => lease,
            Err(status) => return self.rpc_error("RenewControlLease", status, true),
        };
        if !lease.accepted {
            return self.reject_lease(&lease);
        }
        if !lease.token.is_empty() {
            self.set_lease(lease.token);
        }
        let server_ready = lease
            .status
            .as_ref()
            .map(|st| self.apply_control_status(st, false))
            .unwrap_or(false);
        if !self.initial_zero_acknowledged {
            return self.ack_initial_zero();
        }
        self.last_control.initial_zero_acknowledged = true;
        self.last_control.ready = compute_motion_ready(&self.last_control, server_ready);
        self.ok_result(self.last_control.ready, true, 1, false)
    }

    fn inspect_control(&mut self) -> BodyResult {
        let status = match self.rt.block_on(self.client.get_control_status()) {
            Ok(st) => st,
            Err(err) => return self.rpc_error("GetControlStatus", err, false),
        };
        self.apply_control_status(&status, true);
        self.ok_result(true, false, 1, false)
    }

    fn move_vel(&mut self, vel: Velocity) -> BodyResult {
        if self.external_selected() {
            return self.reject_local("external_control_selected", false);
        }
        self.walk_checked(vel, true)
    }

    fn stop(&mut self) -> BodyResult {
        if self.external_selected() {
            let token = self.external_token();
            let resp = {
                let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
                guard.close_stream();
                self.rt.block_on(guard.client.disable(ExternalSession { session_token: token }))
            };
            return self.remember_external("RobotExternalControl/Disable", resp);
        }

        if self.lease_token.is_empty() {
            let status = match self.rt.block_on(self.client.get_control_status()) {
                Ok(st) => st,
                Err(err) => return self.rpc_error("GetControlStatus", err, true),
            };
            self.apply_control_status(&status, false);
            let driver_lease_active = is_driver_grpc_lease(&status);
            let confirmed = !driver_lease_active;
            self.last_control.ready = false;
            self.last_control.control_assured = false;
            self.last_control.lease_valid = driver_lease_active;
            self.last_control.reason = if confirmed { "stop_confirmed" } else { "stop_unconfirmed" }.to_string();
            return if confirmed {
                self.ok_result(true, true, 1, true)
            } else {
                self.err_result(true, "stop_unconfirmed".to_string(), 1)
            };
        }

        let token = self.lease_token.clone();
        let zero = self.walk_checked(Velocity::default(), true);
        let total_calls = zero.calls.saturating_add(1);
        let release_resp = self.rt.block_on(self.client.release_control(ControlLeaseRequest { token }));
        self.clear_lease();

        match release_resp {
            Ok(status) => {
                self.apply_control_status(&status, false);
                let server_lease_active = is_driver_grpc_lease(&status);
                self.last_control.ready = false;
                self.last_control.control_assured = false;
                self.last_control.lease_valid = server_lease_active;
                self.last_control.initial_zero_acknowledged = false;
                if server_lease_active {
                    self.last_control.reason = "stop_unconfirmed".to_string();
                    self.err_result(true, "stop_unconfirmed".to_string(), total_calls)
                } else if zero.ok && zero.accepted {
                    self.last_control.reason = "stop_confirmed".to_string();
                    self.ok_result(true, true, total_calls, true)
                } else {
                    self.last_control.reason = if zero.state.reason.is_empty() {
                        "stop_zero_unconfirmed".to_string()
                    } else {
                        zero.state.reason
                    };
                    self.err_result(zero.transport_ok, zero.error, total_calls)
                }
            }
            Err(status) => {
                let code = status.code();
                let transport_ok = !is_transport_error(code);
                let reason = if code == Code::Unimplemented {
                    "protocol_incompatible"
                } else if !transport_ok {
                    "release_transport_error"
                } else {
                    status_reason_slug(code)
                };
                self.last_control.connected = transport_ok;
                self.last_control.ready = false;
                self.last_control.control_assured = false;
                // Release was unconfirmed; report server lease occupied until readback clears it.
                self.last_control.lease_valid = true;
                self.last_control.initial_zero_acknowledged = false;
                self.last_control.reason = reason.to_string();
                self.err_result(transport_ok, status_error_msg("ReleaseControl", &status), total_calls)
            }
        }
    }

    fn act(&mut self, action: BodyAction) -> BodyResult {
        if self.external_selected() && action != BodyAction::Damp {
            return self.reject_local("external_control_selected", false);
        }
        if action == BodyAction::Recover {
            return self.reject_local(format!("unsupported_body_action:{}", action.name()), true);
        }

        // Damp is an immediate emergency power-cut/relax transition and must not
        // wait on a checked-zero + ReleaseControl round-trip beforehand.
        let mut prior_calls = 0u32;
        if action != BodyAction::Damp && !self.lease_token.is_empty() {
            let stopped = self.stop();
            prior_calls = stopped.calls;
            if !stopped.confirms_stop() {
                return stopped;
            }
        }

        let (rpc, resp) = match action {
            BodyAction::Stand => ("StandUp", self.rt.block_on(self.client.stand_up())),
            BodyAction::Sit => ("SitDown", self.rt.block_on(self.client.sit_down())),
            BodyAction::Damp => ("Damp", self.rt.block_on(self.client.damp())),
            BodyAction::Recover => unreachable!(),
        };

        match resp {
            Ok(_) => {
                self.clear_lease();
                self.last_control.connected = true;
                self.last_control.ready = false;
                self.last_control.control_assured = false;
                self.last_control.lease_valid = false;
                self.last_control.initial_zero_acknowledged = false;
                if action == BodyAction::Damp {
                    if let Ok(mut guard) = self.external.lock() {
                        guard.close_stream();
                        guard.mark_stale();
                        if let Ok(ext) = self.rt.block_on(guard.client.get_status()) {
                            guard.sync_status(&ext);
                        }
                    }
                    self.last_control.fsm = "damping".to_string();
                    self.last_control.owner = "none".to_string();
                    self.last_control.owner_id.clear();
                    self.last_body.posture = Posture::Damping;
                } else {
                    self.last_control.fsm = "transitioning".to_string();
                    self.last_body.posture = Posture::Transitioning;
                }
                self.last_control.reason = format!("body_action_accepted:{}", action.name());
                self.last_body.fresh = true;
                self.last_body.observed_at_ns = steady_now_ns();
                self.ok_result(true, true, prior_calls.saturating_add(1), action == BodyAction::Damp)
            }
            Err(status) => {
                let mut res = self.rpc_error(rpc, status, false);
                res.calls = prior_calls.saturating_add(1);
                res
            }
        }
    }

    fn motor_power(&mut self, enabled: bool) -> BodyResult {
        if self.external_selected() {
            return if !enabled {
                self.stop()
            } else {
                self.reject_local("external_enable_required", false)
            };
        }

        let mut extra_calls = 0u32;
        let (rpc, resp) = if enabled {
            ("Enable", self.rt.block_on(self.client.enable()))
        } else {
            // Send Disable while carrying the active lease token headers so Brainstem
            // authorizes our own lease; release the lease cleanly right after success.
            let res = self.rt.block_on(self.client.disable());
            if res.is_ok() {
                if !self.lease_token.is_empty() {
                    let token = self.lease_token.clone();
                    let _ = self.rt.block_on(self.client.release_control(ControlLeaseRequest { token }));
                    extra_calls = 1;
                }
                self.clear_lease();
            }
            ("Disable", res)
        };

        match resp {
            Ok(_) => {
                self.last_control.connected = true;
                self.last_control.ready = false;
                self.last_control.motors_enabled = enabled;
                if !enabled {
                    self.last_control.lease_valid = false;
                    self.last_control.control_assured = false;
                    self.last_control.owner = "none".to_string();
                    self.last_control.owner_id.clear();
                }
                self.last_control.reason = if enabled { "motors_enabled" } else { "motors_disabled" }.to_string();
                self.ok_result(true, true, 1u32.saturating_add(extra_calls), !enabled)
            }
            Err(status) => self.rpc_error(rpc, status, !enabled),
        }
    }

    fn capabilities(&self) -> Capabilities {
        Capabilities {
            stand: true,
            sit: true,
            recover: false,
            damp: true,
            motor_power: true,
            external_control: true,
            control_lease: true,
        }
    }

    fn state(&self) -> BodyState {
        let mut body = self.last_body;
        let now = Instant::now();
        if self.last_control.connected {
            let _ = self.apply_body_telemetry(&mut body, now);
        } else if let Ok(guard) = self.telemetry.lock() {
            let imu_ok = DosoTelemetrySnapshot::fresh_imu(guard.imu_updated_at, now);
            body.telemetry.roll_deg = imu_ok.then_some(guard.roll_deg).flatten();
            body.telemetry.pitch_deg = imu_ok.then_some(guard.pitch_deg).flatten();
        }
        body
    }

    fn health(&self) -> HealthState {
        let fresh = self.last_control.connected;
        let damped = self.last_control.fsm.eq_ignore_ascii_case("damping");
        let critical_fault = self.last_control.critical_fault;
        // Balance, attitude, and thermal protection belong to Brainstem; report telemetry only.
        let healthy = fresh && self.last_control.motors_enabled && !critical_fault && !damped;
        let reason = if !fresh {
            "not_connected"
        } else if damped {
            "damping"
        } else if critical_fault {
            "critical_motor_fault"
        } else if self.last_control.motors_enabled {
            "healthy"
        } else {
            "motors_disabled"
        };
        HealthState {
            fresh,
            healthy,
            fault_code: 0,
            reason: reason.to_string(),
        }
    }

    fn read_profile(&mut self) -> ProfileState {
        let mut out = ProfileState {
            requires_grounded: true,
            requires_disabled: true,
            ..ProfileState::default()
        };

        let profile = match self.rt.block_on(self.client.get_profile()) {
            Ok(info) => info,
            Err(status) => {
                out.supported = status.code() != Code::Unimplemented;
                out.reason = self.rpc_error("GetProfile", status, false).error;
                self.last_body.fresh = false;
                return out;
            }
        };
        out.supported = true;
        if let Ok(mut guard) = self.telemetry.lock() {
            guard.apply_profile(&profile, Instant::now());
        }

        let control = match self.rt.block_on(self.client.get_control_status()) {
            Ok(st) => st,
            Err(status) => {
                out.supported = status.code() != Code::Unimplemented;
                out.reason = self.rpc_error("GetControlStatus", status, false).error;
                self.last_body.fresh = false;
                return out;
            }
        };

        self.apply_control_status(&control, true);
        let kind = control.fsm.as_ref().map_or(-1, |f| f.kind);
        let mut available = profile.available;
        let mut has_online_mode_caps = false;
        for cap in &profile.mode_capabilities {
            if cap.kind == ROBOT_MODE_KIND_LOCOMOTION_PROFILE
                && cap.availability == ROBOT_MODE_AVAILABILITY_AVAILABLE
                && !cap.id.is_empty()
            {
                has_online_mode_caps = true;
                if !available.iter().any(|p| p == &cap.id) {
                    available.push(cap.id.clone());
                }
                if !cap.profile_id.is_empty() && !available.iter().any(|p| p == &cap.profile_id) {
                    available.push(cap.profile_id.clone());
                }
            }
        }
        // Modern Brainstem advertises locomotion `mode_capabilities` and supports standing
        // zero-speed online switching; legacy Brainstem requires Grounded + Disabled + tilt gate.
        out.requires_grounded = !has_online_mode_caps;
        out.requires_disabled = !has_online_mode_caps;
        out.fresh = true;
        out.grounded = kind == CMS_STATE_GROUNDED;
        out.fsm = cms_kind_fsm_name(kind).to_string();
        out.motors_enabled = Some(control.motor_output_enabled);
        out.control_free = !control.grpc_lease_active && control_owner_name(control.owner) == "none";
        out.critical_fault = self.last_control.critical_fault;
        out.current = profile.current;
        out.active_mode_id = profile.active_mode_id;
        out.available = available;
        out.reason.clear();
        out
    }

    fn switch_profile(&mut self, name: &str) -> BodyResult {
        let req = ProfileRequest { name: name.to_string() };
        match self.rt.block_on(self.client.switch_profile(req)) {
            Ok(info) => {
                if let Ok(mut guard) = self.telemetry.lock() {
                    guard.apply_profile(&info, Instant::now());
                }
                if !info.current.is_empty() {
                    self.last_control.active_profile = info.current;
                }
                self.clear_lease();
                self.last_control.connected = true;
                self.last_control.ready = false;
                self.last_control.control_assured = false;
                self.last_control.lease_valid = false;
                self.last_control.reason = "profile_switched".to_string();
                self.ok_result(true, true, 1, false)
            }
            Err(status) => self.rpc_error("SwitchProfile", status, false),
        }
    }

    fn external_selected(&self) -> bool {
        self.external.lock().map(|g| !g.session_id.is_empty()).unwrap_or(false)
    }

    fn external_state(&self) -> ExternalState {
        let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
        let cached = guard.snapshot();
        let due = guard.next_query.is_none_or(|t| Instant::now() >= t);
        // Only reconcile synchronously when an external control session is active or
        // awaiting teardown; never block the 50 Hz WalkChecked loop during normal walking.
        let need_reconcile =
            !guard.session_id.is_empty() && (guard.session_token.is_empty() || !cached.fresh);
        if need_reconcile && due {
            let ok = if let Ok(ext) = self.rt.block_on(guard.client.get_status()) {
                guard.sync_status(&ext);
                true
            } else {
                false
            };
            guard.next_query = Some(
                Instant::now() + if ok { EXTERNAL_STATUS_POLL_PERIOD } else { Duration::from_secs(2) },
            );
        }
        guard.snapshot()
    }

    fn enter_external(&mut self, session_id: &str) -> BodyResult {
        let req = ExternalEnterRequest {
            client_id: K_DRIVER_MOTION_PRINCIPAL.to_string(),
            request_id: session_id.to_string(),
        };
        let resp = {
            let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
            guard.close_stream();
            self.rt.block_on(guard.client.enter(req))
        };
        let mapped = self.remember_external("RobotExternalControl/Enter", resp);
        if mapped.ok || !mapped.transport_ok {
            if let Ok(mut guard) = self.external.lock() {
                if guard.session_id.is_empty() {
                    guard.session_id = session_id.to_string();
                }
                if !mapped.transport_ok {
                    // Force immediate GetStatus reconciliation to clear phantom timeout sessions.
                    guard.mark_stale();
                }
            }
        }
        mapped
    }

    fn enable_external(&mut self) -> BodyResult {
        let token = self.external_token();
        let resp = {
            let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
            self.rt.block_on(guard.client.enable(ExternalSession { session_token: token }))
        };
        self.remember_external("RobotExternalControl/Enable", resp)
    }

    fn exit_external(&mut self) -> BodyResult {
        let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
        guard.close_stream();
        if guard.session_token.is_empty() {
            if let Ok(ext) = self.rt.block_on(guard.client.get_status()) {
                guard.sync_status(&ext);
                if !ext.selected && ext.motor_disable_confirmed {
                    drop(guard);
                    return self.remember_external("RobotExternalControl/GetStatus", Ok(ext));
                }
            }
        }
        let token = guard.session_token.clone();
        let resp = self.rt.block_on(guard.client.exit(ExternalSession { session_token: token }));
        drop(guard);
        self.remember_external("RobotExternalControl/Exit", resp)
    }

    fn external_heartbeat(&mut self) -> BodyResult {
        let token = self.external_token();
        let resp = {
            let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
            self.rt.block_on(guard.client.heartbeat(ExternalSession { session_token: token }))
        };
        self.remember_external("RobotExternalControl/Heartbeat", resp)
    }

    fn external_frame(&mut self, frame: &ExternalFrame) -> BodyResult {
        let token = self.external_token();
        if !self.external_selected() || token.is_empty() {
            return self.reject_local("external_session_missing", false);
        }

        let wire = ExternalFrameMsg {
            session_token: token,
            sequence: frame.sequence,
            targets: frame
                .joints
                .iter()
                .map(|j| ExternalJointCmd { q: j.q, dq: j.dq, kp: j.kp, kd: j.kd, tau: j.tau })
                .collect(),
            input_window: frame.input_window,
        };

        let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
        if guard.stream_tx.is_none() {
            let (tx, rx) = mpsc::channel(EXTERNAL_STREAM_CAPACITY);
            match self.rt.block_on(guard.client.open_control_stream(ReceiverStream::new(rx))) {
                Ok(resp) => {
                    let mut inbound = resp.into_inner();
                    let status_cell = Arc::clone(&guard.status);
                    self.rt.spawn(async move {
                        while let Some(Ok(ext)) = inbound.next().await {
                            if let Ok(mut st) = status_cell.lock() {
                                *st = external_from_proto(&ext);
                            }
                        }
                        if let Ok(mut st) = status_cell.lock() {
                            st.fresh = false;
                        }
                    });
                    guard.stream_tx = Some(tx);
                }
                Err(status) => {
                    drop(guard);
                    return self.rpc_error("RobotExternalControl/Control", status, false);
                }
            }
        }

        match guard.stream_tx.as_ref().expect("stream initialized").try_send(wire) {
            Ok(()) => self.ok_result(true, true, 1, false),
            Err(mpsc::error::TrySendError::Full(_)) => {
                self.err_result(true, "external_stream_backpressure".to_string(), 1)
            }
            Err(mpsc::error::TrySendError::Closed(_)) => {
                guard.close_stream();
                self.err_result(false, "external_stream_closed".to_string(), 1)
            }
        }
    }

    fn diagnostics(&self) -> AdapterDiagnostics {
        AdapterDiagnostics {
            name: "doso".to_string(),
            protocol: "brainstem_grpc".to_string(),
            target: self.target.clone(),
            control_owner: self.last_control.owner.clone(),
            control_owner_id: self.last_control.owner_id.clone(),
            state_code_available: false,
            state_code: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // 1-2 transient DeadlineExceeded timeouts with an active lease keep ready=true;
    // the 3rd consecutive timeout clears the lease and drops ready/connected.
    #[test]
    fn transient_timeout_preserves_ready() {
        let cfg = DriverConfig {
            robot: "doso".to_string(),
            host: "127.0.0.1".to_string(),
            port: 1,
            ..DriverConfig::default()
        };
        let mut body = DosoBody::new(&cfg).expect("lazy loopback doso body");
        body.set_lease("tok-1".to_string());
        body.last_control.connected = true;
        body.last_control.ready = true;
        body.last_control.control_assured = true;
        body.last_control.lease_valid = true;

        let t1 = body.rpc_error("WalkChecked", Status::deadline_exceeded("t1"), true);
        assert!(t1.state.connected && t1.state.ready && t1.state.lease_valid);
        assert!(!body.lease_token.is_empty());

        let t2 = body.rpc_error("WalkChecked", Status::deadline_exceeded("t2"), true);
        assert!(t2.state.connected && t2.state.ready && t2.state.lease_valid);
        assert!(!body.lease_token.is_empty());

        let t3 = body.rpc_error("WalkChecked", Status::deadline_exceeded("t3"), true);
        assert!(!t3.state.connected && !t3.state.ready && !t3.state.control_assured);
        assert!(body.lease_token.is_empty());
    }

    // 50 Hz commands with 4 ms RPC RTT must not drop every other frame, and motion/lease RPCs
    // must enforce the 200 ms timeout while lifecycle RPCs keep the 1000 ms timeout.
    #[test]
    fn walk_spacing_and_motion_timeout() {
        use std::future::Future;
        use std::pin::Pin;
        use std::sync::atomic::{AtomicU32, AtomicU64};
        use std::task::{Context, Poll};
        use tokio::net::TcpListener;
        use tokio::sync::oneshot;
        use tokio_stream::wrappers::TcpListenerStream;
        use tonic::body::Body as TonicBody;
        use tonic::server::{NamedService, UnaryService};
        use tonic::transport::Server;
        use tonic::{Request, Response};
        use tonic_prost::ProstCodec;
        use tower_service::Service;

        use crate::runtime::proto::{CmsState, CommandAck, ControlStatus, Empty};

        type BoxFuture<T, E> = Pin<Box<dyn Future<Output = Result<T, E>> + Send + 'static>>;

        #[derive(Default)]
        struct DelayState {
            walk_delay_ms: AtomicU64,
            renew_delay_ms: AtomicU64,
            stand_delay_ms: AtomicU64,
            walk_calls: AtomicU32,
        }

        fn ready_status(seq: u64) -> ControlStatus {
            ControlStatus {
                fsm: Some(CmsState { kind: CMS_STATE_STANDING, ..Default::default() }),
                motor_output_enabled: true,
                owner: CONTROL_OWNER_GRPC,
                grpc_lease_active: true,
                lease_remaining_ms: 450,
                last_accepted_sequence: seq,
                ready_for_walk: true,
                owner_id: K_DRIVER_MOTION_PRINCIPAL.to_string(),
                ..Default::default()
            }
        }

        #[derive(Clone)]
        struct DelaySvc(Arc<DelayState>);

        impl NamedService for DelaySvc {
            const NAME: &'static str = "brainstem.api.v1.RobotControl";
        }

        impl Service<http::Request<TonicBody>> for DelaySvc {
            type Response = http::Response<TonicBody>;
            type Error = std::convert::Infallible;
            type Future = BoxFuture<Self::Response, Self::Error>;

            fn poll_ready(&mut self, _: &mut Context<'_>) -> Poll<Result<(), Self::Error>> {
                Poll::Ready(Ok(()))
            }

            fn call(&mut self, req: http::Request<TonicBody>) -> Self::Future {
                let st = Arc::clone(&self.0);
                let path = req.uri().path().to_string();
                Box::pin(async move {
                    match path.as_str() {
                        "/brainstem.api.v1.RobotControl/AcquireControl" => {
                            let mut grpc = tonic::server::Grpc::new(ProstCodec::default());
                            struct H;
                            impl UnaryService<AcquireControlRequest> for H {
                                type Response = ControlLease;
                                type Future = BoxFuture<Response<ControlLease>, Status>;
                                fn call(&mut self, _: Request<AcquireControlRequest>) -> Self::Future {
                                    Box::pin(async {
                                        Ok(Response::new(ControlLease {
                                            accepted: true,
                                            token: "tok-delay".into(),
                                            lease_duration_ms: 450,
                                            reason: 0,
                                            status: Some(ready_status(0)),
                                        }))
                                    })
                                }
                            }
                            Ok(grpc.unary(H, req).await)
                        }
                        "/brainstem.api.v1.RobotControl/RenewControlLease" => {
                            let mut grpc = tonic::server::Grpc::new(ProstCodec::default());
                            struct H(Arc<DelayState>);
                            impl UnaryService<ControlLeaseRequest> for H {
                                type Response = ControlLease;
                                type Future = BoxFuture<Response<ControlLease>, Status>;
                                fn call(&mut self, _: Request<ControlLeaseRequest>) -> Self::Future {
                                    let st = Arc::clone(&self.0);
                                    Box::pin(async move {
                                        let ms = st.renew_delay_ms.load(Ordering::Relaxed);
                                        if ms > 0 {
                                            tokio::time::sleep(Duration::from_millis(ms)).await;
                                        }
                                        Ok(Response::new(ControlLease {
                                            accepted: true,
                                            token: "tok-delay".into(),
                                            lease_duration_ms: 450,
                                            reason: 0,
                                            status: Some(ready_status(0)),
                                        }))
                                    })
                                }
                            }
                            Ok(grpc.unary(H(st), req).await)
                        }
                        "/brainstem.api.v1.RobotControl/WalkChecked" => {
                            let mut grpc = tonic::server::Grpc::new(ProstCodec::default());
                            struct H(Arc<DelayState>);
                            impl UnaryService<WalkRequest> for H {
                                type Response = CommandAck;
                                type Future = BoxFuture<Response<CommandAck>, Status>;
                                fn call(&mut self, req: Request<WalkRequest>) -> Self::Future {
                                    let st = Arc::clone(&self.0);
                                    let seq = req.into_inner().sequence;
                                    Box::pin(async move {
                                        let ms = st.walk_delay_ms.load(Ordering::Relaxed);
                                        if ms > 0 {
                                            tokio::time::sleep(Duration::from_millis(ms)).await;
                                        }
                                        st.walk_calls.fetch_add(1, Ordering::Relaxed);
                                        Ok(Response::new(CommandAck {
                                            accepted: true,
                                            reason: 0,
                                            sequence: seq,
                                            status: Some(ready_status(seq)),
                                        }))
                                    })
                                }
                            }
                            Ok(grpc.unary(H(st), req).await)
                        }
                        "/brainstem.api.v1.RobotControl/ReleaseControl" => {
                            let mut grpc = tonic::server::Grpc::new(ProstCodec::default());
                            struct H;
                            impl UnaryService<ControlLeaseRequest> for H {
                                type Response = ControlStatus;
                                type Future = BoxFuture<Response<ControlStatus>, Status>;
                                fn call(&mut self, _: Request<ControlLeaseRequest>) -> Self::Future {
                                    Box::pin(async {
                                        Ok(Response::new(ControlStatus {
                                            fsm: Some(CmsState { kind: CMS_STATE_STANDING, ..Default::default() }),
                                            motor_output_enabled: true,
                                            owner: 0,
                                            grpc_lease_active: false,
                                            ..Default::default()
                                        }))
                                    })
                                }
                            }
                            Ok(grpc.unary(H, req).await)
                        }
                        "/brainstem.api.v1.RobotControl/StandUp" => {
                            let mut grpc = tonic::server::Grpc::new(ProstCodec::default());
                            struct H(Arc<DelayState>);
                            impl UnaryService<Empty> for H {
                                type Response = Empty;
                                type Future = BoxFuture<Response<Empty>, Status>;
                                fn call(&mut self, _: Request<Empty>) -> Self::Future {
                                    let st = Arc::clone(&self.0);
                                    Box::pin(async move {
                                        let ms = st.stand_delay_ms.load(Ordering::Relaxed);
                                        if ms > 0 {
                                            tokio::time::sleep(Duration::from_millis(ms)).await;
                                        }
                                        Ok(Response::new(Empty {}))
                                    })
                                }
                            }
                            Ok(grpc.unary(H(st), req).await)
                        }
                        _ => Ok(http::Response::builder()
                            .status(200)
                            .header("content-type", "application/grpc")
                            .header("grpc-status", "12")
                            .body(TonicBody::empty())
                            .unwrap()),
                    }
                })
            }
        }

        let st = Arc::new(DelayState::default());
        let svc_st = Arc::clone(&st);
        let (port_tx, port_rx) = oneshot::channel();
        let (stop_tx, stop_rx) = oneshot::channel();
        let srv = std::thread::spawn(move || {
            let rt = RtBuilder::new_multi_thread().worker_threads(2).enable_all().build().unwrap();
            rt.block_on(async move {
                let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
                let _ = port_tx.send(listener.local_addr().unwrap().port());
                let _ = Server::builder()
                    .add_service(DelaySvc(svc_st))
                    .serve_with_incoming_shutdown(TcpListenerStream::new(listener), async {
                        let _ = stop_rx.await;
                    })
                    .await;
            });
        });
        let port = port_rx.blocking_recv().unwrap();

        let cfg = DriverConfig {
            robot: "doso".to_string(),
            host: "127.0.0.1".to_string(),
            port,
            rpc_timeout_ms: 1000,
            ..DriverConfig::default()
        };
        let mut body = DosoBody::new(&cfg).expect("doso body");
        assert!(body.refresh().ok);

        // 1. With 4 ms gRPC RTT on 20 ms ticks (50 Hz), every command must go through.
        st.walk_delay_ms.store(4, Ordering::Relaxed);
        let vel = Velocity { vx_mps: 0.3, vy_mps: 0.0, yaw_rps: 0.0 };
        let before = st.walk_calls.load(Ordering::Relaxed);
        let mut tick = Instant::now();
        for _ in 0..4 {
            let res = body.move_vel(vel);
            assert!(res.ok && res.calls == 1, "50 Hz tick dropped under 4 ms RTT: {res:?}");
            tick += Duration::from_millis(20);
            if let Some(rem) = tick.checked_duration_since(Instant::now()) {
                std::thread::sleep(rem);
            }
        }
        assert_eq!(st.walk_calls.load(Ordering::Relaxed) - before, 4);

        // Ensure WALK_MIN_SPACING elapses after the 4th 50 Hz tick so step 2 actually sends WalkChecked.
        std::thread::sleep(WALK_MIN_SPACING + Duration::from_millis(5));

        // 2. Stalled WalkChecked & RenewControlLease time out at ~200 ms, while StandUp keeps 1000 ms.
        st.walk_delay_ms.store(450, Ordering::Relaxed);
        let t0 = Instant::now();
        let walk_to = body.move_vel(vel);
        let walk_dt = t0.elapsed();
        assert_eq!(walk_to.state.reason, "rpc_timeout");
        assert!(walk_dt < Duration::from_millis(380), "WalkChecked timeout too slow: {walk_dt:?}");

        st.renew_delay_ms.store(450, Ordering::Relaxed);
        let t1 = Instant::now();
        let renew_to = body.refresh();
        let renew_dt = t1.elapsed();
        assert_eq!(renew_to.state.reason, "rpc_timeout");
        assert!(renew_dt < Duration::from_millis(380), "RenewControlLease timeout too slow: {renew_dt:?}");

        // Restore fast walk so act(Stand)'s stop completes, then verify StandUp succeeds at 350 ms (> 200 ms).
        st.walk_delay_ms.store(0, Ordering::Relaxed);
        st.stand_delay_ms.store(350, Ordering::Relaxed);
        let stand = body.act(BodyAction::Stand);
        assert!(stand.ok && stand.accepted, "StandUp must retain 1000 ms timeout: {stand:?}");

        let _ = stop_tx.send(());
        let _ = srv.join();
    }
}
