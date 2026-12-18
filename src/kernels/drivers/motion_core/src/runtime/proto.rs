#![forbid(unsafe_code)]

//! Hand-written Prost protobuf messages and Tonic gRPC clients for Brainstem API v1
//! (`brainstem.api.v1.RobotControl` and `brainstem.api.v1.RobotExternalControl`).
//!
//! Field tags and RPC paths match `src/kernels/drivers/motion_core/proto/brainstem_api/`
//! without requiring `protoc` at build time.

use std::time::Duration;

use http::uri::PathAndQuery;
use tokio_stream::Stream;
use tonic::client::Grpc;
use tonic::metadata::MetadataValue;
use tonic::transport::Channel;
use tonic::{Request, Response, Status, Streaming};
use tonic_prost::ProstCodec;

// ============================================================================
// Enum constants matching brainstem_api/cms.proto
// ============================================================================

pub const CMS_STATE_ZERO: i32 = 0;
pub const CMS_STATE_GROUNDED: i32 = 1;
pub const CMS_STATE_STANDING: i32 = 2;
pub const CMS_STATE_WALKING: i32 = 3;
pub const CMS_STATE_TRANSITIONING: i32 = 4;
pub const CMS_STATE_DAMPING: i32 = 5;

pub const CONTROL_OWNER_NONE: i32 = 0;
pub const CONTROL_OWNER_GRPC: i32 = 1;
pub const CONTROL_OWNER_YUNZHUO: i32 = 2;

pub const REJECT_NONE: i32 = 0;
pub const REJECT_INVALID_VECTOR: i32 = 1;
pub const REJECT_RATE_LIMITED: i32 = 2;
pub const REJECT_FSM_NOT_READY: i32 = 3;
pub const REJECT_MOTORS_DISABLED: i32 = 4;
pub const REJECT_MOTOR_FAULT: i32 = 5;
pub const REJECT_CONTROL_BUSY: i32 = 6;
pub const REJECT_LEASE_MISSING: i32 = 7;
pub const REJECT_LEASE_EXPIRED: i32 = 8;
pub const REJECT_PREEMPTED: i32 = 9;

pub fn control_owner_name(owner: i32) -> &'static str {
    match owner {
        CONTROL_OWNER_GRPC => "grpc",
        CONTROL_OWNER_YUNZHUO => "yunzhuo",
        _ => "none",
    }
}

pub fn reject_reason_name(reason: i32) -> &'static str {
    match reason {
        REJECT_INVALID_VECTOR => "invalid_vector",
        REJECT_RATE_LIMITED => "rate_limited",
        REJECT_FSM_NOT_READY => "fsm_not_ready",
        REJECT_MOTORS_DISABLED => "motors_disabled",
        REJECT_MOTOR_FAULT => "motor_fault",
        REJECT_CONTROL_BUSY => "control_busy",
        REJECT_LEASE_MISSING => "lease_missing",
        REJECT_LEASE_EXPIRED => "lease_expired",
        REJECT_PREEMPTED => "preempted",
        _ => "",
    }
}

// ============================================================================
// Protobuf wire messages (common.proto, cms.proto, external.proto)
// ============================================================================

#[derive(Clone, PartialEq, prost::Message)]
pub struct Empty {}

#[derive(Clone, PartialEq, prost::Message)]
pub struct Vector3 {
    #[prost(double, tag = "1")]
    pub x: f64,
    #[prost(double, tag = "2")]
    pub y: f64,
    #[prost(double, tag = "3")]
    pub z: f64,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct CmsState {
    #[prost(int32, tag = "1")]
    pub kind: i32,
    #[prost(int32, tag = "2")]
    pub transition: i32,
    #[prost(string, tag = "3")]
    pub gesture_name: String,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct AcquireControlRequest {
    #[prost(string, tag = "1")]
    pub client_id: String,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ControlLeaseRequest {
    #[prost(string, tag = "1")]
    pub token: String,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ControlStatus {
    #[prost(message, optional, tag = "1")]
    pub fsm: Option<CmsState>,
    #[prost(bool, tag = "2")]
    pub motor_output_enabled: bool,
    #[prost(int32, tag = "3")]
    pub owner: i32,
    #[prost(bool, tag = "4")]
    pub critical_motor_fault: bool,
    #[prost(bool, tag = "5")]
    pub grpc_lease_active: bool,
    #[prost(uint32, tag = "6")]
    pub lease_remaining_ms: u32,
    #[prost(uint64, tag = "7")]
    pub last_accepted_sequence: u64,
    #[prost(int32, tag = "8")]
    pub last_decision: i32,
    #[prost(bool, tag = "9")]
    pub ready_for_walk: bool,
    #[prost(string, tag = "10")]
    pub owner_id: String,
    #[prost(uint64, tag = "11")]
    pub accepted_count: u64,
    #[prost(uint64, tag = "12")]
    pub rejected_count: u64,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ControlLease {
    #[prost(bool, tag = "1")]
    pub accepted: bool,
    #[prost(string, tag = "2")]
    pub token: String,
    #[prost(uint32, tag = "3")]
    pub lease_duration_ms: u32,
    #[prost(int32, tag = "4")]
    pub reason: i32,
    #[prost(message, optional, tag = "5")]
    pub status: Option<ControlStatus>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct WalkRequest {
    #[prost(string, tag = "1")]
    pub token: String,
    #[prost(uint64, tag = "2")]
    pub sequence: u64,
    #[prost(message, optional, tag = "3")]
    pub direction: Option<Vector3>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct CommandAck {
    #[prost(bool, tag = "1")]
    pub accepted: bool,
    #[prost(int32, tag = "2")]
    pub reason: i32,
    #[prost(uint64, tag = "3")]
    pub sequence: u64,
    #[prost(message, optional, tag = "4")]
    pub status: Option<ControlStatus>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ProfileRequest {
    #[prost(string, tag = "1")]
    pub name: String,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct BodyHeightCapability {
    #[prost(double, tag = "1")]
    pub default_height_m: f64,
    #[prost(double, tag = "2")]
    pub min_height_m: f64,
    #[prost(double, tag = "3")]
    pub max_height_m: f64,
    #[prost(double, tag = "4")]
    pub rate_mps: f64,
}

pub const ROBOT_MODE_KIND_LOCOMOTION_PROFILE: i32 = 1;
pub const ROBOT_MODE_KIND_RECOVERY_ACTION: i32 = 2;
pub const ROBOT_MODE_KIND_BODY_HEIGHT_PROFILE: i32 = 3;
pub const ROBOT_MODE_AVAILABILITY_AVAILABLE: i32 = 1;

#[derive(Clone, PartialEq, prost::Message)]
pub struct RobotModeCapability {
    #[prost(string, tag = "1")]
    pub id: String,
    #[prost(int32, tag = "2")]
    pub kind: i32,
    #[prost(int32, tag = "3")]
    pub availability: i32,
    #[prost(string, tag = "4")]
    pub profile_id: String,
    #[prost(string, tag = "5")]
    pub unavailable_reason: String,
    #[prost(message, optional, tag = "6")]
    pub body_height: Option<BodyHeightCapability>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct Voltage {
    #[prost(double, repeated, tag = "1")]
    pub values: Vec<f64>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct MotorState {
    #[prost(uint32, tag = "1")]
    pub id: u32,
    #[prost(bool, tag = "2")]
    pub online: bool,
    #[prost(uint32, tag = "3")]
    pub status_code: u32,
    #[prost(double, tag = "4")]
    pub temperature: f64,
    #[prost(double, tag = "5")]
    pub voltage: f64,
    #[prost(double, tag = "6")]
    pub position: f64,
    #[prost(double, tag = "7")]
    pub velocity: f64,
    #[prost(double, tag = "8")]
    pub torque: f64,
    #[prost(uint32, repeated, tag = "9")]
    pub errors: Vec<u32>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct MotorStatusResponse {
    #[prost(message, repeated, tag = "1")]
    pub motors: Vec<MotorState>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct Quaternion {
    #[prost(double, tag = "1")]
    pub w: f64,
    #[prost(double, tag = "2")]
    pub x: f64,
    #[prost(double, tag = "3")]
    pub y: f64,
    #[prost(double, tag = "4")]
    pub z: f64,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ProtoDuration {
    #[prost(int64, tag = "1")]
    pub seconds: i64,
    #[prost(int32, tag = "2")]
    pub nanos: i32,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct Imu {
    #[prost(message, optional, tag = "1")]
    pub gyroscope: Option<Vector3>,
    #[prost(message, optional, tag = "2")]
    pub quaternion: Option<Quaternion>,
    #[prost(message, optional, tag = "3")]
    pub timestamp: Option<ProtoDuration>,
    #[prost(message, optional, tag = "4")]
    pub linear_acceleration: Option<Vector3>,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct BodyHeightStatus {
    #[prost(bool, tag = "1")]
    pub supported: bool,
    #[prost(double, tag = "2")]
    pub current_height_m: f64,
    #[prost(double, tag = "3")]
    pub target_height_m: f64,
    #[prost(double, tag = "4")]
    pub min_height_m: f64,
    #[prost(double, tag = "5")]
    pub max_height_m: f64,
    #[prost(double, tag = "6")]
    pub rate_mps: f64,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ProfileInfo {
    #[prost(string, tag = "1")]
    pub current: String,
    #[prost(string, repeated, tag = "2")]
    pub available: Vec<String>,
    #[prost(string, repeated, tag = "3")]
    pub descriptions: Vec<String>,
    #[prost(string, tag = "4")]
    pub current_description: String,
    #[prost(message, repeated, tag = "5")]
    pub mode_capabilities: Vec<RobotModeCapability>,
    #[prost(string, tag = "6")]
    pub active_mode_id: String,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ExternalEnterRequest {
    #[prost(string, tag = "1")]
    pub client_id: String,
    #[prost(string, tag = "2")]
    pub request_id: String,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ExternalSession {
    #[prost(string, tag = "1")]
    pub session_token: String,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ExternalJointCmd {
    #[prost(double, tag = "1")]
    pub q: f64,
    #[prost(double, tag = "2")]
    pub dq: f64,
    #[prost(double, tag = "3")]
    pub kp: f64,
    #[prost(double, tag = "4")]
    pub kd: f64,
    #[prost(double, tag = "5")]
    pub tau: f64,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ExternalFrameMsg {
    #[prost(string, tag = "1")]
    pub session_token: String,
    #[prost(uint64, tag = "2")]
    pub sequence: u64,
    #[prost(message, repeated, tag = "3")]
    pub targets: Vec<ExternalJointCmd>,
    #[prost(uint64, tag = "4")]
    pub input_window: u64,
}

#[derive(Clone, PartialEq, prost::Message)]
pub struct ExternalStatus {
    #[prost(bool, tag = "1")]
    pub selected: bool,
    #[prost(bool, tag = "2")]
    pub active: bool,
    #[prost(string, tag = "3")]
    pub session_id: String,
    #[prost(string, tag = "4")]
    pub session_token: String,
    #[prost(bool, tag = "5")]
    pub motor_output_enabled: bool,
    #[prost(uint64, tag = "6")]
    pub last_sequence: u64,
    #[prost(string, tag = "7")]
    pub reason: String,
    #[prost(bool, tag = "8")]
    pub motor_disable_confirmed: bool,
    #[prost(string, tag = "9")]
    pub client_id: String,
    #[prost(uint64, tag = "10")]
    pub input_window: u64,
    #[prost(uint32, tag = "11")]
    pub joint_count: u32,
}

// ============================================================================
// gRPC clients
// ============================================================================

async fn call_unary<Req, Resp>(
    grpc: &mut Grpc<Channel>,
    path: &'static str,
    msg: Req,
    timeout: Duration,
) -> Result<Resp, Status>
where
    Req: prost::Message + 'static,
    Resp: prost::Message + Default + 'static,
{
    call_unary_authed(grpc, path, msg, timeout, None, None).await
}

async fn call_unary_authed<Req, Resp>(
    grpc: &mut Grpc<Channel>,
    path: &'static str,
    msg: Req,
    timeout: Duration,
    client_id: Option<&str>,
    control_token: Option<&str>,
) -> Result<Resp, Status>
where
    Req: prost::Message + 'static,
    Resp: prost::Message + Default + 'static,
{
    grpc.ready()
        .await
        .map_err(|e| Status::unavailable(format!("channel not ready: {e}")))?;
    let mut req = Request::new(msg);
    req.set_timeout(timeout);
    if let Some(cid) = client_id.map(str::trim).filter(|s| !s.is_empty()) {
        if let Ok(val) = MetadataValue::try_from(cid) {
            req.metadata_mut().insert("x-client-id", val);
        }
    }
    if let Some(tok) = control_token.map(str::trim).filter(|s| !s.is_empty()) {
        if let Ok(val) = MetadataValue::try_from(tok) {
            req.metadata_mut().insert("x-control-token", val);
        }
    }
    let codec: ProstCodec<Req, Resp> = ProstCodec::default();
    let resp = grpc
        .unary(req, PathAndQuery::from_static(path), codec)
        .await?;
    Ok(resp.into_inner())
}

pub struct RobotControlClient {
    grpc: Grpc<Channel>,
    timeout: Duration,
    client_id: String,
    control_token: String,
}

impl RobotControlClient {
    pub fn new(channel: Channel, timeout: Duration) -> Self {
        Self {
            grpc: Grpc::new(channel),
            timeout,
            client_id: String::new(),
            control_token: String::new(),
        }
    }

    pub fn set_control_auth(&mut self, client_id: Option<&str>, control_token: Option<&str>) {
        self.client_id = client_id.unwrap_or_default().trim().to_string();
        self.control_token = control_token.unwrap_or_default().trim().to_string();
    }

    pub fn clear_control_auth(&mut self) {
        self.client_id.clear();
        self.control_token.clear();
    }

    pub async fn enable(&mut self) -> Result<Empty, Status> {
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        let tok = (!self.control_token.is_empty()).then_some(self.control_token.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/Enable",
            Empty {},
            self.timeout,
            cid,
            tok,
        )
        .await
    }

    pub async fn disable(&mut self) -> Result<Empty, Status> {
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        let tok = (!self.control_token.is_empty()).then_some(self.control_token.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/Disable",
            Empty {},
            self.timeout,
            cid,
            tok,
        )
        .await
    }

    pub async fn acquire_control(
        &mut self,
        req: AcquireControlRequest,
    ) -> Result<ControlLease, Status> {
        let cid = (!req.client_id.trim().is_empty()).then_some(req.client_id.clone());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/AcquireControl",
            req,
            self.timeout,
            cid.as_deref(),
            None,
        )
        .await
    }

    pub async fn renew_control_lease(
        &mut self,
        req: ControlLeaseRequest,
    ) -> Result<ControlLease, Status> {
        let tok = if !req.token.trim().is_empty() {
            Some(req.token.clone())
        } else {
            (!self.control_token.is_empty()).then(|| self.control_token.clone())
        };
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/RenewControlLease",
            req,
            self.timeout,
            cid,
            tok.as_deref(),
        )
        .await
    }

    pub async fn release_control(
        &mut self,
        req: ControlLeaseRequest,
    ) -> Result<ControlStatus, Status> {
        let tok = if !req.token.trim().is_empty() {
            Some(req.token.clone())
        } else {
            (!self.control_token.is_empty()).then(|| self.control_token.clone())
        };
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/ReleaseControl",
            req,
            self.timeout,
            cid,
            tok.as_deref(),
        )
        .await
    }

    pub async fn walk_checked(&mut self, req: WalkRequest) -> Result<CommandAck, Status> {
        let tok = if !req.token.trim().is_empty() {
            Some(req.token.clone())
        } else {
            (!self.control_token.is_empty()).then(|| self.control_token.clone())
        };
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/WalkChecked",
            req,
            self.timeout,
            cid,
            tok.as_deref(),
        )
        .await
    }

    pub async fn stand_up(&mut self) -> Result<Empty, Status> {
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        let tok = (!self.control_token.is_empty()).then_some(self.control_token.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/StandUp",
            Empty {},
            self.timeout,
            cid,
            tok,
        )
        .await
    }

    pub async fn sit_down(&mut self) -> Result<Empty, Status> {
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        let tok = (!self.control_token.is_empty()).then_some(self.control_token.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/SitDown",
            Empty {},
            self.timeout,
            cid,
            tok,
        )
        .await
    }

    pub async fn damp(&mut self) -> Result<Empty, Status> {
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        let tok = (!self.control_token.is_empty()).then_some(self.control_token.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/Damp",
            Empty {},
            self.timeout,
            cid,
            tok,
        )
        .await
    }

    pub async fn get_control_status(&mut self) -> Result<ControlStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/GetControlStatus",
            Empty {},
            self.timeout,
        )
        .await
    }

    pub async fn get_profile(&mut self) -> Result<ProfileInfo, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/GetProfile",
            Empty {},
            self.timeout,
        )
        .await
    }

    pub async fn switch_profile(&mut self, req: ProfileRequest) -> Result<ProfileInfo, Status> {
        let cid = (!self.client_id.is_empty()).then_some(self.client_id.as_str());
        let tok = (!self.control_token.is_empty()).then_some(self.control_token.as_str());
        call_unary_authed(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/SwitchProfile",
            req,
            self.timeout,
            cid,
            tok,
        )
        .await
    }

    pub async fn get_voltage(&mut self) -> Result<Voltage, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/GetVoltage",
            Empty {},
            self.timeout,
        )
        .await
    }

    pub async fn get_motor_status(&mut self) -> Result<MotorStatusResponse, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/GetMotorStatus",
            Empty {},
            self.timeout,
        )
        .await
    }

    pub async fn get_body_height_status(&mut self) -> Result<BodyHeightStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotControl/GetBodyHeightStatus",
            Empty {},
            self.timeout,
        )
        .await
    }

    pub async fn listen_imu(&mut self) -> Result<Response<Streaming<Imu>>, Status> {
        self.grpc
            .ready()
            .await
            .map_err(|e| Status::unavailable(format!("channel not ready: {e}")))?;
        let codec: ProstCodec<Empty, Imu> = ProstCodec::default();
        self.grpc
            .server_streaming(
                Request::new(Empty {}),
                PathAndQuery::from_static("/brainstem.api.v1.RobotControl/ListenImu"),
                codec,
            )
            .await
    }
}

pub struct ExternalControlClient {
    grpc: Grpc<Channel>,
    timeout: Duration,
}

impl ExternalControlClient {
    pub fn new(channel: Channel, timeout: Duration) -> Self {
        Self {
            grpc: Grpc::new(channel),
            timeout,
        }
    }

    pub async fn enter(&mut self, req: ExternalEnterRequest) -> Result<ExternalStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotExternalControl/Enter",
            req,
            self.timeout,
        )
        .await
    }

    pub async fn enable(&mut self, req: ExternalSession) -> Result<ExternalStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotExternalControl/Enable",
            req,
            self.timeout,
        )
        .await
    }

    pub async fn disable(&mut self, req: ExternalSession) -> Result<ExternalStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotExternalControl/Disable",
            req,
            self.timeout,
        )
        .await
    }

    pub async fn heartbeat(&mut self, req: ExternalSession) -> Result<ExternalStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotExternalControl/Heartbeat",
            req,
            self.timeout,
        )
        .await
    }

    pub async fn exit(&mut self, req: ExternalSession) -> Result<ExternalStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotExternalControl/Exit",
            req,
            self.timeout,
        )
        .await
    }

    pub async fn get_status(&mut self) -> Result<ExternalStatus, Status> {
        call_unary(
            &mut self.grpc,
            "/brainstem.api.v1.RobotExternalControl/GetStatus",
            Empty {},
            self.timeout,
        )
        .await
    }

    pub async fn open_control_stream<S>(
        &mut self,
        stream: S,
    ) -> Result<Response<Streaming<ExternalStatus>>, Status>
    where
        S: Stream<Item = ExternalFrameMsg> + Send + 'static,
    {
        self.grpc
            .ready()
            .await
            .map_err(|e| Status::unavailable(format!("channel not ready: {e}")))?;
        let codec: ProstCodec<ExternalFrameMsg, ExternalStatus> = ProstCodec::default();
        self.grpc
            .streaming(
                Request::new(stream),
                PathAndQuery::from_static("/brainstem.api.v1.RobotExternalControl/Control"),
                codec,
            )
            .await
    }
}
