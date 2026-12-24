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
    control_owner_name, reject_reason_name, AcquireControlRequest, BodyHeightStatus,
    ControlLeaseRequest, ControlStatus, ExternalControlClient, ExternalEnterRequest,
    ExternalFrameMsg, ExternalJointCmd, ExternalSession, ExternalStatus, MotorStatusResponse,
    ProfileInfo, ProfileRequest, Quaternion as ProtoQuaternion, RobotControlClient, Vector3,
    Voltage, WalkRequest, CMS_STATE_DAMPING, CMS_STATE_GROUNDED, CMS_STATE_STANDING,
    CMS_STATE_TRANSITIONING, CMS_STATE_WALKING, CMS_STATE_ZERO, CONTROL_OWNER_GRPC,
    REJECT_LEASE_EXPIRED, REJECT_LEASE_MISSING, ROBOT_MODE_AVAILABILITY_AVAILABLE,
    ROBOT_MODE_KIND_BODY_HEIGHT_PROFILE, ROBOT_MODE_KIND_LOCOMOTION_PROFILE,
};

// Brainstem enforces an 18 ms minimum gap between checked velocity commands;
// 19 ms leaves margin for OS timer jitter so back-to-back calls are never rate-limited.
const WALK_MIN_SPACING: Duration = Duration::from_millis(19);
const EXTERNAL_STATUS_POLL_PERIOD: Duration = Duration::from_millis(250);
const EXTERNAL_STREAM_CAPACITY: usize = 8;
const DOSO_IMU_MAX_AGE: Duration = Duration::from_millis(500);
const IMU_RECONNECT_DELAY: Duration = Duration::from_millis(200);
const DOSO_TRANSIENT_TIMEOUT_LIMIT: u32 = 3;

fn quat_to_roll_pitch_deg(q: &ProtoQuaternion) -> Option<(f64, f64)> {
    if !q.w.is_finite() || !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() {
        return None;
    }
    let norm_sq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if !norm_sq.is_finite() || norm_sq <= 1e-12 {
        return None;
    }
    let inv_norm = norm_sq.sqrt().recip();
    // Brainstem cms.proto reports world -> body rotation; conjugate to body -> world
    // before extracting intrinsic ZYX body-frame roll and pitch.
    let w = q.w * inv_norm;
    let x = -q.x * inv_norm;
    let y = -q.y * inv_norm;
    let z = -q.z * inv_norm;

    let roll_rad = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch_rad = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let roll_deg = roll_rad.to_degrees();
    let pitch_deg = pitch_rad.to_degrees();
    if roll_deg.is_finite() && pitch_deg.is_finite() {
        Some((roll_deg, pitch_deg))
    } else {
        None
    }
}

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
const MOTOR_TEMP_OVERTEMP_C: f64 = 78.0;
const MOTOR_TEMP_CRITICAL_C: f64 = 85.0;
const BATTERY_14S_EMPTY_V: f64 = 43.0;
const BATTERY_14S_FULL_V: f64 = 58.8;

/// Convert a Hamilton quaternion `(w, x, y, z)` into `(roll_deg, pitch_deg)`.
#[cfg(test)]
pub(crate) fn quaternion_to_roll_pitch_deg(w: f64, x: f64, y: f64, z: f64) -> Option<(f64, f64)> {
    if !(w.is_finite() && x.is_finite() && y.is_finite() && z.is_finite()) {
        return None;
    }
    let norm = (w * w + x * x + y * y + z * z).sqrt();
    if norm < 1e-6 {
        return None;
    }
    let (w, x, y, z) = (w / norm, x / norm, y / norm, z / norm);
    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    let roll_deg = sinr_cosp.atan2(cosr_cosp).to_degrees();
    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch_deg = sinp.asin().to_degrees();
    Some((roll_deg, pitch_deg))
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
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |cur| cur.min(v)))
        })
}

fn profile_indicates_body_height(info: &ProfileInfo) -> bool {
    if info.active_mode_id.eq_ignore_ascii_case("height") {
        return true;
    }
    info.mode_capabilities.iter().any(|cap| {
        cap.kind == ROBOT_MODE_KIND_BODY_HEIGHT_PROFILE
            && ((!info.active_mode_id.is_empty() && cap.id == info.active_mode_id)
                || (!info.current.is_empty() && cap.profile_id == info.current))
    })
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
    motor_critical_fault: bool,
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
        let mut any_error = false;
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
            if m.status_code != 0 && (m.status_code & FATAL_MOTOR_ERROR_MASK) != 0 {
                any_error = true;
                any_fatal = true;
            }
            for &err in &m.errors {
                if err != 0 {
                    any_error = true;
                    if (err & FATAL_MOTOR_ERROR_MASK) != 0 {
                        any_fatal = true;
                    }
                }
            }
        }
        let critical_overtemp = max_temp.is_some_and(|t| t >= MOTOR_TEMP_CRITICAL_C);
        self.max_motor_temp_c = max_temp;
        self.motor_voltage_fallback_v = min_vbus;
        self.motor_critical_fault = any_fatal || critical_overtemp;
        self.motor_fault_recoverable = Some(!(any_fatal || critical_overtemp));
        if any_error && !any_fatal && !critical_overtemp {
            self.motor_fault_recoverable = Some(true);
        }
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
        self.body_height_m = if resp.supported
            && resp.current_height_m.is_finite()
            && resp.current_height_m > 0.0
        {
            Some(resp.current_height_m)
        } else {
            None
        };
        self.height_updated_at = Some(now);
    }

    fn apply_profile(&mut self, info: &ProfileInfo, now: Instant) {
        if !info.current.is_empty() {
            self.active_profile = info.current.clone();
        }
        self.profile_height_active = profile_indicates_body_height(info);
        self.profile_updated_at = Some(now);
    }

    fn fresh(at: Option<Instant>, now: Instant) -> bool {
        at.is_some_and(|t| now.saturating_duration_since(t) <= TELEMETRY_STALE_TIMEOUT)
    }

    fn fresh_imu(at: Option<Instant>, now: Instant) -> bool {
        at.is_some_and(|t| now.saturating_duration_since(t) <= DOSO_IMU_MAX_AGE)
    }

    fn effective_telemetry(&self, now: Instant, _fsm: &str) -> (HardwareTelemetry, Option<f64>, bool, bool, String) {
        let imu_ok = Self::fresh_imu(self.imu_updated_at, now);
        let motor_ok = Self::fresh(self.motor_updated_at, now);
        let voltage_ok = Self::fresh(self.voltage_updated_at, now);
        let height_ok = Self::fresh(self.height_updated_at, now);
        let profile_ok = Self::fresh(self.profile_updated_at, now);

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
            roll_deg: if imu_ok { self.roll_deg } else { None },
            pitch_deg: if imu_ok { self.pitch_deg } else { None },
            battery_soc_pct,
            battery_voltage_v,
            battery_current_a: None,
            max_motor_temp_c: if motor_ok { self.max_motor_temp_c } else { None },
            // DOSO Brainstem has no dedicated hardware E-STOP pin; damping is reported via `fsm`.
            hw_estop_active: Some(false),
            fault_recoverable: if motor_ok {
                self.motor_fault_recoverable
            } else {
                None
            },
        };
        let height_m = if height_ok { self.body_height_m } else { None };
        let height_active = profile_ok && self.profile_height_active;
        let motor_crit = motor_ok && self.motor_critical_fault;
        let active_profile = if profile_ok {
            self.active_profile.clone()
        } else {
            String::new()
        };
        (telemetry, height_m, height_active, motor_crit, active_profile)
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
        let mut next_motor = Instant::now();
        let mut next_voltage = Instant::now();
        let mut next_height = Instant::now();
        let mut next_profile = Instant::now();

        while !stop.load(Ordering::Relaxed) {
            let now = Instant::now();

            if now >= next_motor {
                match client.get_motor_status().await {
                    Ok(resp) => {
                        if let Ok(mut guard) = shared.lock() {
                            guard.apply_motor_status(&resp, Instant::now());
                        }
                        next_motor = Instant::now() + MOTOR_STATUS_POLL_PERIOD;
                    }
                    Err(st) => {
                        let backoff = if st.code() == Code::Unimplemented {
                            UNIMPLEMENTED_BACKOFF
                        } else {
                            ERROR_BACKOFF
                        };
                        next_motor = Instant::now() + backoff;
                    }
                }
            }

            if stop.load(Ordering::Relaxed) {
                break;
            }

            if Instant::now() >= next_voltage {
                match client.get_voltage().await {
                    Ok(resp) => {
                        if let Ok(mut guard) = shared.lock() {
                            guard.apply_voltage(&resp, Instant::now());
                        }
                        next_voltage = Instant::now() + VOLTAGE_POLL_PERIOD;
                    }
                    Err(st) => {
                        let backoff = if st.code() == Code::Unimplemented {
                            UNIMPLEMENTED_BACKOFF
                        } else {
                            ERROR_BACKOFF
                        };
                        next_voltage = Instant::now() + backoff;
                    }
                }
            }

            if stop.load(Ordering::Relaxed) {
                break;
            }

            if Instant::now() >= next_height {
                match client.get_body_height_status().await {
                    Ok(resp) => {
                        if let Ok(mut guard) = shared.lock() {
                            guard.apply_body_height(&resp, Instant::now());
                        }
                        next_height = Instant::now() + BODY_HEIGHT_POLL_PERIOD;
                    }
                    Err(st) => {
                        let backoff = if st.code() == Code::Unimplemented {
                            UNIMPLEMENTED_BACKOFF
                        } else {
                            ERROR_BACKOFF
                        };
                        next_height = Instant::now() + backoff;
                    }
                }
            }

            if stop.load(Ordering::Relaxed) {
                break;
            }

            if Instant::now() >= next_profile {
                match client.get_profile().await {
                    Ok(info) => {
                        if let Ok(mut guard) = shared.lock() {
                            guard.apply_profile(&info, Instant::now());
                        }
                        next_profile = Instant::now() + PROFILE_POLL_PERIOD;
                    }
                    Err(st) => {
                        let backoff = if st.code() == Code::Unimplemented {
                            UNIMPLEMENTED_BACKOFF
                        } else {
                            ERROR_BACKOFF
                        };
                        next_profile = Instant::now() + backoff;
                    }
                }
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
            let open_res = tokio::time::timeout(effective_open_timeout, client.listen_imu()).await;
            let mut stream = match open_res {
                Ok(Ok(resp)) => resp.into_inner(),
                Ok(Err(st)) => {
                    let backoff = if st.code() == Code::Unimplemented {
                        UNIMPLEMENTED_BACKOFF
                    } else {
                        ERROR_BACKOFF
                    };
                    tokio::time::sleep(backoff).await;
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
                            match attitude {
                                Some((roll_deg, pitch_deg)) => {
                                    guard.roll_deg = Some(roll_deg);
                                    guard.pitch_deg = Some(pitch_deg);
                                    guard.imu_updated_at = Some(Instant::now());
                                }
                                None => {
                                    guard.roll_deg = None;
                                    guard.pitch_deg = None;
                                    guard.imu_updated_at = None;
                                }
                            }
                        }
                    }
                    Ok(Ok(None)) | Ok(Err(_)) | Err(_) => {
                        if let Ok(mut guard) = shared.lock() {
                            guard.roll_deg = None;
                            guard.pitch_deg = None;
                            guard.imu_updated_at = None;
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

    fn update_status(&self, next: ExternalState) {
        if let Ok(mut guard) = self.status.lock() {
            *guard = next;
        }
    }

    fn sync_status(&mut self, ext: &ExternalStatus) {
        self.update_status(external_from_proto(ext));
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
        self.status
            .lock()
            .map(|g| g.clone())
            .unwrap_or_default()
    }
}

pub struct DosoBody {
    rt: Runtime,
    target: String,
    client: RobotControlClient,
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
            return Err(MotionError::runtime(
                "remote Brainstem requires mTLS credentials",
            ));
        }

        let target = format_target(&cfg.host, cfg.port);
        let scheme = if cfg.brainstem_tls.enabled() {
            "https"
        } else {
            "http"
        };
        let uri = format!("{scheme}://{target}");
        let timeout = Duration::from_millis(cfg.rpc_timeout_ms.max(1) as u64);

        let mut base_endpoint = Endpoint::from_shared(uri)
            .map_err(|e| MotionError::runtime(format!("invalid Brainstem URI: {e}")))?
            .connect_timeout(timeout)
            .tcp_nodelay(true);

        if cfg.brainstem_tls.enabled() {
            let ca = fs::read(&cfg.brainstem_tls.ca_file).map_err(|e| {
                MotionError::io(format!(
                    "failed to read Brainstem CA file {}: {e}",
                    cfg.brainstem_tls.ca_file
                ))
            })?;
            let cert = fs::read(&cfg.brainstem_tls.certificate_file).map_err(|e| {
                MotionError::io(format!(
                    "failed to read Brainstem cert file {}: {e}",
                    cfg.brainstem_tls.certificate_file
                ))
            })?;
            let key = fs::read(&cfg.brainstem_tls.private_key_file).map_err(|e| {
                MotionError::io(format!(
                    "failed to read Brainstem key file {}: {e}",
                    cfg.brainstem_tls.private_key_file
                ))
            })?;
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
            (
                endpoint.connect_lazy(),
                endpoint.connect_lazy(),
                base_endpoint.connect_lazy(),
            )
        };

        let telemetry = Arc::new(Mutex::new(DosoTelemetrySnapshot::default()));
        let telemetry_stop = Arc::new(AtomicBool::new(false));
        let poller = spawn_telemetry_poller(
            &rt,
            telemetry_channel,
            timeout,
            Arc::clone(&telemetry),
            Arc::clone(&telemetry_stop),
        );
        let imu_listener = spawn_imu_listener(
            &rt,
            stream_channel,
            timeout,
            Arc::clone(&telemetry),
            Arc::clone(&telemetry_stop),
        );

        Ok(Self {
            rt,
            target,
            client: RobotControlClient::new(channel.clone(), timeout),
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

    fn merge_cached_telemetry(&self, body: &mut BodyState, control: &mut ControlState) {
        let now = Instant::now();
        let Ok(guard) = self.telemetry.lock() else {
            return;
        };
        let (hw_tel, height_m, height_active, _motor_crit, active_profile) =
            guard.effective_telemetry(now, &control.fsm);
        body.telemetry = hw_tel;
        if let Some(h) = height_m {
            body.height_m = h;
            body.height_available = true;
        } else {
            body.height_available = false;
        }
        control.telemetry = hw_tel;
        control.body_height_m = height_m;
        control.body_height_active = height_active;
        if !active_profile.is_empty() {
            control.active_profile = active_profile;
        }
        // Trust Brainstem's authoritative ControlStatus.critical_motor_fault rather than
        // synthesizing control.critical_fault from polled MotorState bitmasks.
    }

    fn set_lease(&mut self, token: String) {
        self.lease_token = token;
        self.client
            .set_control_auth(Some(K_DRIVER_MOTION_PRINCIPAL), Some(&self.lease_token));
    }

    fn clear_lease(&mut self) {
        self.lease_token.clear();
        self.consecutive_rpc_timeouts = 0;
        self.initial_zero_acknowledged = false;
        self.client.clear_control_auth();
    }

    fn apply_control_status(&mut self, status: &ControlStatus, stamp_body: bool) -> bool {
        self.consecutive_rpc_timeouts = 0;
        let kind = status.fsm.as_ref().map_or(-1, |f| f.kind);
        let fsm = cms_kind_fsm_name(kind);
        let owner = control_owner_name(status.owner);
        let decision = reject_reason_name(status.last_decision);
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
            reason: decision.to_string(),
            owner: owner.to_string(),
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
        self.last_body.posture = if fresh {
            cms_kind_posture(kind)
        } else {
            Posture::Unknown
        };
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
        let reason = status_reason_slug(code);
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
        self.last_control.ready = false;
        if !transport_ok && !keep_lease {
            self.last_control.control_assured = false;
            self.last_control.initial_zero_acknowledged = false;
            self.last_body.fresh = false;
        }
        self.last_control.reason = reason.to_string();
        let error = if status.message().is_empty() {
            format!("{rpc}: {code:?}")
        } else {
            format!("{rpc}: {}", status.message())
        };
        BodyResult {
            ok: false,
            transport_ok,
            accepted: false,
            state: self.last_control.clone(),
            error,
            calls: 1,
            stop_confirmed: false,
        }
    }

    fn walk_checked(&mut self, vel: Velocity) -> BodyResult {
        if self.lease_token.is_empty() {
            self.last_control.ready = false;
            self.last_control.control_assured = false;
            self.last_control.reason = "lease_missing".to_string();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state: self.last_control.clone(),
                error: "lease_missing".to_string(),
                calls: 0,
                stop_confirmed: false,
            };
        }

        if let Some(prev) = self.last_walk_at {
            let elapsed = prev.elapsed();
            if elapsed < WALK_MIN_SPACING {
                std::thread::sleep(WALK_MIN_SPACING - elapsed);
            }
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

        let resp = self.rt.block_on(self.client.walk_checked(req));
        self.last_walk_at = Some(Instant::now());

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
            let err = self.last_control.reason.clone();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state: self.last_control.clone(),
                error: err,
                calls: 1,
                stop_confirmed: false,
            };
        }

        if ack.sequence != sent_seq || status_seq != sent_seq {
            if !self.last_control.lease_valid {
                self.clear_lease();
                self.last_control.control_assured = false;
                self.last_control.initial_zero_acknowledged = false;
            }
            self.last_control.ready = false;
            self.last_control.reason = "ack_sequence_mismatch".to_string();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state: self.last_control.clone(),
                error: format!(
                    "WalkChecked ack sequence mismatch: sent {sent_seq}, ack {}, status {status_seq}",
                    ack.sequence
                ),
                calls: 1,
                stop_confirmed: false,
            };
        }

        if vel.is_zero() {
            self.initial_zero_acknowledged = true;
        }
        self.last_control.initial_zero_acknowledged = self.initial_zero_acknowledged;
        self.last_control.ready = compute_motion_ready(&self.last_control, server_ready);
        if self.last_control.reason.is_empty() {
            self.last_control.reason = "accepted".to_string();
        }
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            state: self.last_control.clone(),
            error: String::new(),
            calls: 1,
            stop_confirmed: false,
        }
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
                ctrl.owner = if ext.selected {
                    "external".to_string()
                } else {
                    "none".to_string()
                };
                ctrl.owner_id = if ext.selected {
                    K_DRIVER_MOTION_PRINCIPAL.to_string()
                } else {
                    String::new()
                };
                ctrl.reason = ext.reason.clone();
                self.last_control = ctrl.clone();
                BodyResult {
                    ok: true,
                    transport_ok: true,
                    accepted: true,
                    state: ctrl,
                    error: String::new(),
                    calls: 1,
                    stop_confirmed: ext.motor_disable_confirmed,
                }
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
                self.clear_lease();
                if let Some(st) = lease.status.as_ref() {
                    self.apply_control_status(st, false);
                } else {
                    self.last_control.initial_zero_acknowledged = false;
                }
                let reason = reject_reason_name(lease.reason);
                self.last_control.reason = if reason.is_empty() {
                    "lease_rejected".to_string()
                } else {
                    reason.to_string()
                };
                self.last_control.ready = false;
                self.last_control.control_assured = false;
                let err = self.last_control.reason.clone();
                return BodyResult {
                    ok: false,
                    transport_ok: true,
                    accepted: false,
                    state: self.last_control.clone(),
                    error: err,
                    calls: 1,
                    stop_confirmed: false,
                };
            }
            self.set_lease(lease.token);
            self.initial_zero_acknowledged = false;
            if let Some(st) = lease.status.as_ref() {
                self.apply_control_status(st, false);
            }
            let mut zero = self.walk_checked(Velocity::default());
            zero.calls = zero.calls.saturating_add(1);
            if zero.accepted {
                zero.ok = zero.state.ready;
            }
            return zero;
        }

        let req = ControlLeaseRequest {
            token: self.lease_token.clone(),
        };
        let lease = match self.rt.block_on(self.client.renew_control_lease(req)) {
            Ok(lease) => lease,
            Err(status) => return self.rpc_error("RenewControlLease", status, true),
        };

        if !lease.accepted {
            self.clear_lease();
            if let Some(st) = lease.status.as_ref() {
                self.apply_control_status(st, false);
            } else {
                self.last_control.initial_zero_acknowledged = false;
            }
            let reason = reject_reason_name(lease.reason);
            self.last_control.reason = if reason.is_empty() {
                "lease_rejected".to_string()
            } else {
                reason.to_string()
            };
            self.last_control.ready = false;
            self.last_control.control_assured = false;
            let err = self.last_control.reason.clone();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state: self.last_control.clone(),
                error: err,
                calls: 1,
                stop_confirmed: false,
            };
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
            let mut zero = self.walk_checked(Velocity::default());
            zero.calls = zero.calls.saturating_add(1);
            if zero.accepted {
                zero.ok = zero.state.ready;
            }
            return zero;
        }

        self.last_control.initial_zero_acknowledged = true;
        self.last_control.ready = compute_motion_ready(&self.last_control, server_ready);
        BodyResult {
            ok: self.last_control.ready,
            transport_ok: true,
            accepted: true,
            state: self.last_control.clone(),
            error: String::new(),
            calls: 1,
            stop_confirmed: false,
        }
    }

    fn inspect_control(&mut self) -> BodyResult {
        let status = match self.rt.block_on(self.client.get_control_status()) {
            Ok(st) => st,
            Err(err) => return self.rpc_error("GetControlStatus", err, false),
        };
        self.apply_control_status(&status, true);
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: false,
            state: self.last_control.clone(),
            error: String::new(),
            calls: 1,
            stop_confirmed: false,
        }
    }

    fn move_vel(&mut self, vel: Velocity) -> BodyResult {
        if self.external_selected() {
            let mut state = self.last_control.clone();
            state.reason = "external_control_selected".to_string();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state,
                error: "external_control_selected".to_string(),
                calls: 0,
                stop_confirmed: false,
            };
        }
        self.walk_checked(vel)
    }

    fn stop(&mut self) -> BodyResult {
        if self.external_selected() {
            let token = self.external_token();
            let resp = {
                let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
                guard.close_stream();
                self.rt.block_on(guard.client.disable(ExternalSession {
                    session_token: token,
                }))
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
            self.last_control.reason = if confirmed {
                "stop_confirmed".to_string()
            } else {
                "stop_unconfirmed".to_string()
            };
            return BodyResult {
                ok: confirmed,
                transport_ok: true,
                accepted: confirmed,
                state: self.last_control.clone(),
                error: if confirmed {
                    String::new()
                } else {
                    "stop_unconfirmed".to_string()
                },
                calls: 1,
                stop_confirmed: confirmed,
            };
        }

        let token = self.lease_token.clone();
        let zero = self.walk_checked(Velocity::default());
        let mut total_calls = zero.calls;

        let release_resp = self
            .rt
            .block_on(self.client.release_control(ControlLeaseRequest { token }));
        total_calls = total_calls.saturating_add(1);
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
                    BodyResult {
                        ok: false,
                        transport_ok: true,
                        accepted: false,
                        state: self.last_control.clone(),
                        error: "stop_unconfirmed".to_string(),
                        calls: total_calls,
                        stop_confirmed: false,
                    }
                } else if zero.ok && zero.accepted {
                    self.last_control.reason = "stop_confirmed".to_string();
                    BodyResult {
                        ok: true,
                        transport_ok: true,
                        accepted: true,
                        state: self.last_control.clone(),
                        error: String::new(),
                        calls: total_calls,
                        stop_confirmed: true,
                    }
                } else {
                    self.last_control.reason = if zero.state.reason.is_empty() {
                        "stop_zero_unconfirmed".to_string()
                    } else {
                        zero.state.reason
                    };
                    BodyResult {
                        ok: false,
                        transport_ok: zero.transport_ok,
                        accepted: false,
                        state: self.last_control.clone(),
                        error: zero.error,
                        calls: total_calls,
                        stop_confirmed: false,
                    }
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
                let error = if status.message().is_empty() {
                    format!("ReleaseControl: {code:?}")
                } else {
                    format!("ReleaseControl: {}", status.message())
                };
                BodyResult {
                    ok: false,
                    transport_ok,
                    accepted: false,
                    state: self.last_control.clone(),
                    error,
                    calls: total_calls,
                    stop_confirmed: false,
                }
            }
        }
    }

    fn act(&mut self, action: BodyAction) -> BodyResult {
        if self.external_selected() && action != BodyAction::Damp {
            let mut state = self.last_control.clone();
            state.reason = "external_control_selected".to_string();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state,
                error: "external_control_selected".to_string(),
                calls: 0,
                stop_confirmed: false,
            };
        }

        if action == BodyAction::Recover {
            let mut state = self.last_control.clone();
            state.ready = false;
            state.reason = format!("unsupported_body_action:{}", action.name());
            let err = state.reason.clone();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state,
                error: err,
                calls: 0,
                stop_confirmed: false,
            };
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
                BodyResult {
                    ok: true,
                    transport_ok: true,
                    accepted: true,
                    state: self.last_control.clone(),
                    error: String::new(),
                    calls: prior_calls.saturating_add(1),
                    stop_confirmed: action == BodyAction::Damp,
                }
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
            if !enabled {
                return self.stop();
            }
            let mut state = self.last_control.clone();
            state.reason = "external_enable_required".to_string();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state,
                error: "external_enable_required".to_string(),
                calls: 0,
                stop_confirmed: false,
            };
        }

        let mut extra_calls = 0u32;
        let (rpc, resp) = if enabled {
            ("Enable", self.rt.block_on(self.client.enable()))
        } else {
            // Send Disable while carrying the active lease token headers so Brainstem
            // authorizes our own lease; release the lease cleanly right after success.
            let res = self.rt.block_on(self.client.disable());
            if res.is_ok() && !self.lease_token.is_empty() {
                let token = self.lease_token.clone();
                let _ = self
                    .rt
                    .block_on(self.client.release_control(ControlLeaseRequest { token }));
                extra_calls = 1;
                self.clear_lease();
            } else if res.is_ok() {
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
                self.last_control.reason = if enabled {
                    "motors_enabled".to_string()
                } else {
                    "motors_disabled".to_string()
                };
                BodyResult {
                    ok: true,
                    transport_ok: true,
                    accepted: true,
                    state: self.last_control.clone(),
                    error: String::new(),
                    calls: 1u32.saturating_add(extra_calls),
                    stop_confirmed: !enabled,
                }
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
        let mut ctrl = self.last_control.clone();
        if self.last_control.connected {
            self.merge_cached_telemetry(&mut body, &mut ctrl);
        } else if let Ok(guard) = self.telemetry.lock() {
            let now = Instant::now();
            if DosoTelemetrySnapshot::fresh_imu(guard.imu_updated_at, now) {
                body.telemetry.roll_deg = guard.roll_deg;
                body.telemetry.pitch_deg = guard.pitch_deg;
            } else {
                body.telemetry.roll_deg = None;
                body.telemetry.pitch_deg = None;
            }
        }
        body
    }

    fn health(&self) -> HealthState {
        let fresh = self.last_control.connected;
        let body = self.state();
        let overtemp = body
            .telemetry
            .max_motor_temp_c
            .is_some_and(|t| t >= MOTOR_TEMP_OVERTEMP_C);
        let hw_estop = body.telemetry.hw_estop_active.unwrap_or(false);
        let damped = self.last_control.fsm.eq_ignore_ascii_case("damping");
        let critical_fault = self.last_control.critical_fault
            || body
                .telemetry
                .max_motor_temp_c
                .is_some_and(|t| t >= MOTOR_TEMP_CRITICAL_C);

        // Balance/attitude protection belongs to Brainstem; report IMU tilt as telemetry only.
        let healthy = fresh
            && self.last_control.motors_enabled
            && !critical_fault
            && !hw_estop
            && !damped
            && !overtemp;
        let reason = if !fresh {
            "not_connected"
        } else if hw_estop {
            "hw_estop_active"
        } else if damped {
            "damping"
        } else if critical_fault {
            "critical_motor_fault"
        } else if overtemp {
            "motor_overtemp"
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
                let res = self.rpc_error("GetProfile", status, false);
                self.last_body.fresh = false;
                out.reason = res.error;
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
                let res = self.rpc_error("GetControlStatus", status, false);
                self.last_body.fresh = false;
                out.reason = res.error;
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
            }
        }
        // Modern Brainstem advertises locomotion `mode_capabilities` and supports standing
        // zero-speed online switching; legacy Brainstem requires Grounded + Disabled + tilt gate.
        out.requires_grounded = !has_online_mode_caps;
        out.requires_disabled = !has_online_mode_caps;
        out.fresh = true;
        out.grounded = kind == CMS_STATE_GROUNDED;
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
        let req = ProfileRequest {
            name: name.to_string(),
        };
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
                BodyResult {
                    ok: true,
                    transport_ok: true,
                    accepted: true,
                    state: self.last_control.clone(),
                    error: String::new(),
                    calls: 1,
                    stop_confirmed: false,
                }
            }
            Err(status) => self.rpc_error("SwitchProfile", status, false),
        }
    }

    fn external_selected(&self) -> bool {
        self.external
            .lock()
            .map(|g| !g.session_id.is_empty())
            .unwrap_or(false)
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
            let backoff = if ok {
                EXTERNAL_STATUS_POLL_PERIOD
            } else {
                Duration::from_secs(2)
            };
            guard.next_query = Some(Instant::now() + backoff);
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
            self.rt.block_on(guard.client.enable(ExternalSession {
                session_token: token,
            }))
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
        let resp = self.rt.block_on(guard.client.exit(ExternalSession {
            session_token: token,
        }));
        drop(guard);
        self.remember_external("RobotExternalControl/Exit", resp)
    }

    fn external_heartbeat(&mut self) -> BodyResult {
        let token = self.external_token();
        let resp = {
            let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
            self.rt.block_on(guard.client.heartbeat(ExternalSession {
                session_token: token,
            }))
        };
        self.remember_external("RobotExternalControl/Heartbeat", resp)
    }

    fn external_frame(&mut self, frame: &ExternalFrame) -> BodyResult {
        let token = self.external_token();
        if !self.external_selected() || token.is_empty() {
            let mut state = self.last_control.clone();
            state.reason = "external_session_missing".to_string();
            return BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state,
                error: "external_session_missing".to_string(),
                calls: 0,
                stop_confirmed: false,
            };
        }

        let wire = ExternalFrameMsg {
            session_token: token,
            sequence: frame.sequence,
            targets: frame
                .joints
                .iter()
                .map(|j| ExternalJointCmd {
                    q: j.q,
                    dq: j.dq,
                    kp: j.kp,
                    kd: j.kd,
                    tau: j.tau,
                })
                .collect(),
            input_window: frame.input_window,
        };

        let mut guard = self.external.lock().unwrap_or_else(|e| e.into_inner());
        if guard.stream_tx.is_none() {
            let (tx, rx) = mpsc::channel(EXTERNAL_STREAM_CAPACITY);
            let stream = ReceiverStream::new(rx);
            match self.rt.block_on(guard.client.open_control_stream(stream)) {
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

        let send_res = guard
            .stream_tx
            .as_ref()
            .expect("stream initialized")
            .try_send(wire);
        match send_res {
            Ok(()) => BodyResult {
                ok: true,
                transport_ok: true,
                accepted: true,
                state: self.last_control.clone(),
                error: String::new(),
                calls: 1,
                stop_confirmed: false,
            },
            Err(mpsc::error::TrySendError::Full(_)) => BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                state: self.last_control.clone(),
                error: "external_stream_backpressure".to_string(),
                calls: 1,
                stop_confirmed: false,
            },
            Err(mpsc::error::TrySendError::Closed(_)) => {
                guard.close_stream();
                BodyResult {
                    ok: false,
                    transport_ok: false,
                    accepted: false,
                    state: self.last_control.clone(),
                    error: "external_stream_closed".to_string(),
                    calls: 1,
                    stop_confirmed: false,
                }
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
