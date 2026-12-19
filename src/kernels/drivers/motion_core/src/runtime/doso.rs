#![forbid(unsafe_code)]

//! Pure-Rust Brainstem gRPC adapter (`DosoBody`) implementing `Body`.

use std::fs;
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
    ExternalState, HealthState, MotionError, Posture, ProfileState, Velocity,
    K_DRIVER_MOTION_PRINCIPAL,
};
use crate::config::{is_loopback_host, DriverConfig};
use crate::runtime::body::{steady_now_ns, Body, ExternalFrame};
use crate::runtime::proto::{
    control_owner_name, reject_reason_name, AcquireControlRequest, ControlLeaseRequest,
    ControlStatus, ExternalControlClient, ExternalEnterRequest, ExternalFrameMsg,
    ExternalJointCmd, ExternalSession, ExternalStatus, Imu as ProtoImu, ProfileRequest,
    Quaternion as ProtoQuaternion, RobotControlClient, Vector3, WalkRequest, CMS_STATE_DAMPING,
    CMS_STATE_GROUNDED, CMS_STATE_STANDING, CMS_STATE_TRANSITIONING, CMS_STATE_WALKING,
    CMS_STATE_ZERO, CONTROL_OWNER_GRPC, REJECT_LEASE_EXPIRED, REJECT_LEASE_MISSING,
};

// Brainstem enforces an 18 ms minimum gap between checked velocity commands;
// 19 ms leaves margin for OS timer jitter so back-to-back calls are never rate-limited.
const WALK_MIN_SPACING: Duration = Duration::from_millis(19);
const EXTERNAL_STATUS_POLL_PERIOD: Duration = Duration::from_millis(250);
const EXTERNAL_STREAM_CAPACITY: usize = 8;
const DOSO_IMU_MAX_AGE_NS: i64 = 500_000_000;
const IMU_RECONNECT_DELAY: Duration = Duration::from_millis(200);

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

#[derive(Default)]
struct ImuAttitude {
    roll_deg: Option<f64>,
    pitch_deg: Option<f64>,
    received_at_ns: i64,
}

impl ImuAttitude {
    fn update(&mut self, imu: &ProtoImu) {
        if let Some((roll_deg, pitch_deg)) =
            imu.quaternion.as_ref().and_then(quat_to_roll_pitch_deg)
        {
            self.roll_deg = Some(roll_deg);
            self.pitch_deg = Some(pitch_deg);
            self.received_at_ns = steady_now_ns();
        } else {
            self.clear();
        }
    }

    fn clear(&mut self) {
        self.roll_deg = None;
        self.pitch_deg = None;
        self.received_at_ns = 0;
    }

    fn fresh_attitude(&self, now_ns: i64) -> Option<(f64, f64)> {
        if self.received_at_ns <= 0
            || now_ns.saturating_sub(self.received_at_ns) > DOSO_IMU_MAX_AGE_NS
        {
            return None;
        }
        Some((self.roll_deg?, self.pitch_deg?))
    }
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
    imu: Arc<Mutex<ImuAttitude>>,
    imu_task: JoinHandle<()>,
    lease_token: String,
    sequence: u64,
    initial_zero_acknowledged: bool,
    last_walk_at: Option<Instant>,
    last_control: ControlState,
    last_body: BodyState,
}

impl Drop for DosoBody {
    fn drop(&mut self) {
        self.imu_task.abort();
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

        let rt = RtBuilder::new_multi_thread()
            .worker_threads(2)
            .enable_all()
            .thread_name("doso-grpc")
            .build()
            .map_err(|e| MotionError::runtime(format!("failed to start gRPC runtime: {e}")))?;

        // Keep ListenImu on a channel without the per-request unary timeout so the stream stays open.
        let (channel, imu_channel) = {
            let _guard = rt.enter();
            let imu_ch = base_endpoint.clone().connect_lazy();
            let ctrl_ch = base_endpoint.timeout(timeout).connect_lazy();
            (ctrl_ch, imu_ch)
        };

        let imu = Arc::new(Mutex::new(ImuAttitude::default()));
        let imu_task = {
            let imu_state = Arc::clone(&imu);
            let mut imu_client = RobotControlClient::new(imu_channel, timeout);
            rt.spawn(async move {
                loop {
                    match imu_client.listen_imu().await {
                        Ok(resp) => {
                            let mut stream = resp.into_inner();
                            while let Some(item) = stream.next().await {
                                match item {
                                    Ok(sample) => {
                                        imu_state
                                            .lock()
                                            .unwrap_or_else(|e| e.into_inner())
                                            .update(&sample);
                                    }
                                    Err(_) => break,
                                }
                            }
                            imu_state
                                .lock()
                                .unwrap_or_else(|e| e.into_inner())
                                .clear();
                        }
                        Err(status) => {
                            imu_state
                                .lock()
                                .unwrap_or_else(|e| e.into_inner())
                                .clear();
                            if status.code() == Code::Unimplemented {
                                break;
                            }
                        }
                    }
                    tokio::time::sleep(IMU_RECONNECT_DELAY).await;
                }
            })
        };

        Ok(Self {
            rt,
            target,
            client: RobotControlClient::new(channel.clone(), timeout),
            external: Mutex::new(ExternalBridge::new(channel, timeout)),
            imu,
            imu_task,
            lease_token: String::new(),
            sequence: 0,
            initial_zero_acknowledged: false,
            last_walk_at: None,
            last_control: ControlState::default(),
            last_body: BodyState::default(),
        })
    }

    fn clear_lease(&mut self) {
        self.lease_token.clear();
        self.initial_zero_acknowledged = false;
    }

    fn apply_control_status(&mut self, status: &ControlStatus, stamp_body: bool) -> bool {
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
        };
        next.ready = compute_motion_ready(&next, status.ready_for_walk);
        self.last_control = next;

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
        if !transport_ok && clear_lease_on_transport {
            self.clear_lease();
        }
        self.last_control.connected = transport_ok;
        self.last_control.ready = false;
        if !transport_ok {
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
            self.clear_lease();
            self.last_control.ready = false;
            self.last_control.control_assured = false;
            self.last_control.initial_zero_acknowledged = false;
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
            self.lease_token = lease.token;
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
            self.lease_token = lease.token;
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

        let (rpc, resp) = if enabled {
            ("Enable", self.rt.block_on(self.client.enable()))
        } else {
            self.clear_lease();
            ("Disable", self.rt.block_on(self.client.disable()))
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
                    calls: 1,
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
        let mut out = self.last_body;
        let fresh_imu = self
            .imu
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .fresh_attitude(steady_now_ns());
        match fresh_imu {
            Some((roll_deg, pitch_deg)) => {
                out.telemetry.roll_deg = Some(roll_deg);
                out.telemetry.pitch_deg = Some(pitch_deg);
            }
            None => {
                out.telemetry.roll_deg = None;
                out.telemetry.pitch_deg = None;
            }
        }
        out
    }

    fn health(&self) -> HealthState {
        let fresh = self.last_control.connected;
        let healthy = fresh && self.last_control.motors_enabled && !self.last_control.critical_fault;
        let reason = if !fresh {
            "not_connected"
        } else if self.last_control.critical_fault {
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
                let res = self.rpc_error("GetProfile", status, false);
                self.last_body.fresh = false;
                out.reason = res.error;
                return out;
            }
        };
        out.supported = true;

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
        out.fresh = true;
        out.grounded = kind == CMS_STATE_GROUNDED;
        out.motors_enabled = Some(control.motor_output_enabled);
        out.control_free = !control.grpc_lease_active && control_owner_name(control.owner) == "none";
        out.critical_fault = control.critical_motor_fault;
        out.current = profile.current;
        out.available = profile.available;
        out.reason.clear();
        out
    }

    fn switch_profile(&mut self, name: &str) -> BodyResult {
        let req = ProfileRequest {
            name: name.to_string(),
        };
        match self.rt.block_on(self.client.switch_profile(req)) {
            Ok(_) => {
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
        let need_reconcile =
            guard.session_id.is_empty() || guard.session_token.is_empty() || !cached.fresh;
        if need_reconcile && due {
            if let Ok(ext) = self.rt.block_on(guard.client.get_status()) {
                guard.sync_status(&ext);
            }
            guard.next_query = Some(Instant::now() + EXTERNAL_STATUS_POLL_PERIOD);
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
