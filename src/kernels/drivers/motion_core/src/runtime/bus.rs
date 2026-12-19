//! Zenoh transport bus for `lingtu_driver` and abstract `DriverBus` trait for testing.

use std::sync::OnceLock;
use std::time::Instant;

use lingtu_zenoh_bus::generated::{messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};

use crate::common::{ControlState, ExternalState, MotionError};
use crate::freshness::CommandFreshnessInput;
use crate::posture::{PostureAck, PostureRequest};
use crate::profile_switch::{ProfileRequest, ProfileStatus};
use crate::runtime::body::{
    steady_now_ns, ExternalFrame, ExternalJointTarget, JointState, EXTERNAL_JOINT_COUNT,
};

const POSTURE_MAX_AGE_NS: u64 = 1_000_000_000;
const EXTERNAL_MAX_AGE_NS: u64 = 300_000_000;

fn fallback_monotonic_ns() -> u64 {
    static START: OnceLock<Instant> = OnceLock::new();
    let base = *START.get_or_init(Instant::now);
    1_000_000_000u64.saturating_add(base.elapsed().as_nanos().min(u64::MAX as u128) as u64)
}

/// Host monotonic `CLOCK_BOOTTIME` in nanoseconds (matches `navd` and C++ `dds.cpp`).
#[cfg(target_os = "linux")]
pub fn boottime_ns() -> u64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: `ts` is a valid aligned out-pointer for `clock_gettime`.
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) };
    if rc == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0 {
        (ts.tv_sec as u64)
            .saturating_mul(1_000_000_000)
            .saturating_add(ts.tv_nsec as u64)
    } else {
        fallback_monotonic_ns()
    }
}

#[cfg(windows)]
pub fn boottime_ns() -> u64 {
    extern "system" {
        fn QueryPerformanceCounter(lp_performance_count: *mut i64) -> i32;
        fn QueryPerformanceFrequency(lp_frequency: *mut i64) -> i32;
    }
    let mut counter: i64 = 0;
    let mut freq: i64 = 0;
    // SAFETY: `counter` and `freq` are valid aligned stack out-pointers.
    unsafe {
        if QueryPerformanceCounter(&mut counter) != 0
            && QueryPerformanceFrequency(&mut freq) != 0
            && counter > 0
            && freq > 0
        {
            let ticks = counter as u64;
            let tps = freq as u64;
            return (ticks / tps)
                .saturating_mul(1_000_000_000)
                .saturating_add((((ticks % tps) as u128) * 1_000_000_000 / (tps as u128)) as u64);
        }
    }
    fallback_monotonic_ns()
}

#[cfg(not(any(windows, target_os = "linux")))]
pub fn boottime_ns() -> u64 {
    fallback_monotonic_ns()
}

pub fn read_host_boot_id() -> Result<String, MotionError> {
    if let Ok(val) = std::env::var("LINGTU_HOST_BOOT_ID") {
        let trimmed = val.trim();
        if !trimmed.is_empty() {
            return Ok(trimmed.to_string());
        }
    }
    #[cfg(target_os = "linux")]
    {
        let raw = std::fs::read_to_string("/proc/sys/kernel/random/boot_id")
            .map_err(|e| MotionError::io(format!("failed to read Linux host boot id: {e}")))?;
        let trimmed = raw.lines().next().unwrap_or("").trim();
        if trimmed.is_empty() {
            return Err(MotionError::io("failed to read Linux host boot id"));
        }
        Ok(trimmed.to_string())
    }
    #[cfg(not(target_os = "linux"))]
    {
        Ok("local-host-boot".to_string())
    }
}

fn fill_header(stamp_s: f64, frame_id: &str) -> msg::Header {
    let clean = if stamp_s.is_finite() && stamp_s > 0.0 {
        stamp_s
    } else {
        0.0
    };
    let sec = clean as i32;
    let nanosec = ((clean - f64::from(sec)) * 1e9).clamp(0.0, 999_999_999.0) as u32;
    msg::Header {
        stamp: msg::Time { sec, nanosec },
        frame_id: frame_id.to_string(),
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TwistSample {
    pub host_boot_id: String,
    pub producer_boot_id: String,
    pub source_boottime_ns: u64,
    pub receive_boottime_ns: u64,
    pub received_at_ns: i64,
    pub vx: f64,
    pub vy: f64,
    pub wz: f64,
}

impl TwistSample {
    pub fn freshness_input(&self) -> CommandFreshnessInput<'_> {
        CommandFreshnessInput {
            host_boot_id: &self.host_boot_id,
            producer_boot_id: &self.producer_boot_id,
            source_boottime_ns: self.source_boottime_ns.min(i64::MAX as u64) as i64,
            receive_boottime_ns: self.receive_boottime_ns.min(i64::MAX as u64) as i64,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ReadResult {
    pub latest: Option<TwistSample>,
    pub valid_samples: u64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExternalRead {
    pub heartbeat_session: String,
    pub frame: Option<ExternalFrame>,
}

/// Abstract message bus consumed by `run_driver_loop` (Zenoh in production, mock in tests).
pub trait DriverBus {
    fn host_boot_id(&self) -> &str;
    fn matched_cmd_writers(&self) -> u32;
    fn take_latest(&mut self) -> ReadResult;
    fn take_profile_request(&mut self, wall_s: f64) -> Option<ProfileRequest>;
    fn take_posture_request(&mut self) -> Option<PostureRequest>;
    fn take_external(&mut self) -> ExternalRead;
    fn write_control_state(
        &mut self,
        state: &ControlState,
        zero_output: bool,
        stamp_s: f64,
    ) -> bool;
    fn write_profile_state(&mut self, state: &ProfileStatus, stamp_s: f64) -> bool;
    fn write_posture_ack(&mut self, ack: &PostureAck, stamp_s: f64) -> bool;
    fn write_external_state(&mut self, state: &ExternalState, stamp_s: f64) -> bool;
    fn write_joint_state(&mut self, state: &JointState) -> bool;
}

pub struct ZenohDriverBus {
    host_boot_id: String,
    _session: BusSession,
    cmd_sub: TypedSubscriber<msg::FinalVelocityCommand>,
    control_pub: TypedPublisher<msg::DriverControlState>,
    profile_sub: TypedSubscriber<msg::MotionProfileRequest>,
    profile_pub: TypedPublisher<msg::MotionProfileState>,
    posture_sub: TypedSubscriber<msg::MotionPostureRequest>,
    posture_pub: TypedPublisher<msg::MotionPostureAck>,
    external_sub: TypedSubscriber<msg::ExternalCommand>,
    external_pub: TypedPublisher<msg::ExternalControlState>,
    joint_pub: TypedPublisher<msg::JointState>,
}

impl ZenohDriverBus {
    pub fn open(domain_id: i32) -> Result<Self, MotionError> {
        let host_boot_id = read_host_boot_id()?;
        let session = BusSession::open(domain_id, None).map_err(MotionError::runtime)?;

        let cmd_sub = session
            .declare_typed_subscriber(topics::CMD_VEL.wire_key, topics::CMD_VEL.qos)
            .map_err(MotionError::runtime)?;
        let control_pub = session
            .declare_typed_publisher(
                topics::DRIVER_CONTROL_STATE.wire_key,
                topics::DRIVER_CONTROL_STATE.qos,
            )
            .map_err(MotionError::runtime)?;
        let profile_sub = session
            .declare_typed_subscriber(
                topics::MOTION_PROFILE_REQUEST.wire_key,
                topics::MOTION_PROFILE_REQUEST.qos,
            )
            .map_err(MotionError::runtime)?;
        let profile_pub = session
            .declare_typed_publisher(
                topics::MOTION_PROFILE_STATE.wire_key,
                topics::MOTION_PROFILE_STATE.qos,
            )
            .map_err(MotionError::runtime)?;
        let posture_sub = session
            .declare_typed_subscriber(
                topics::MOTION_POSTURE_REQUEST.wire_key,
                topics::MOTION_POSTURE_REQUEST.qos,
            )
            .map_err(MotionError::runtime)?;
        let posture_pub = session
            .declare_typed_publisher(
                topics::MOTION_POSTURE_ACK.wire_key,
                topics::MOTION_POSTURE_ACK.qos,
            )
            .map_err(MotionError::runtime)?;
        let external_sub = session
            .declare_typed_subscriber(
                topics::EXTERNAL_COMMAND.wire_key,
                topics::EXTERNAL_COMMAND.qos,
            )
            .map_err(MotionError::runtime)?;
        let external_pub = session
            .declare_typed_publisher(
                topics::EXTERNAL_CONTROL_STATE.wire_key,
                topics::EXTERNAL_CONTROL_STATE.qos,
            )
            .map_err(MotionError::runtime)?;
        let joint_pub = session
            .declare_typed_publisher(
                topics::ROBOT_JOINT_STATES.wire_key,
                topics::ROBOT_JOINT_STATES.qos,
            )
            .map_err(MotionError::runtime)?;

        Ok(Self {
            host_boot_id,
            _session: session,
            cmd_sub,
            control_pub,
            profile_sub,
            profile_pub,
            posture_sub,
            posture_pub,
            external_sub,
            external_pub,
            joint_pub,
        })
    }
}

impl DriverBus for ZenohDriverBus {
    fn host_boot_id(&self) -> &str {
        &self.host_boot_id
    }

    fn matched_cmd_writers(&self) -> u32 {
        self.cmd_sub.matched_publishers()
    }

    fn take_latest(&mut self) -> ReadResult {
        let mut out = ReadResult::default();
        for _ in 0..8 {
            match self.cmd_sub.take() {
                Ok(Some((sample, _))) => {
                    out.latest = Some(TwistSample {
                        host_boot_id: sample.host_boot_id,
                        producer_boot_id: sample.producer_boot_id,
                        source_boottime_ns: sample.source_boottime_ns,
                        receive_boottime_ns: boottime_ns(),
                        received_at_ns: steady_now_ns(),
                        vx: sample.twist.linear.x,
                        vy: sample.twist.linear.y,
                        wz: sample.twist.angular.z,
                    });
                    out.valid_samples += 1;
                }
                Ok(None) => break,
                Err(_) => continue,
            }
        }
        out
    }

    fn take_profile_request(&mut self, wall_s: f64) -> Option<ProfileRequest> {
        let one_writer = self.profile_sub.matched_publishers() == 1;
        let mut latest = None;
        for _ in 0..8 {
            match self.profile_sub.take() {
                Ok(Some((sample, _))) => {
                    if !one_writer {
                        continue;
                    }
                    let stamp = f64::from(sample.header.stamp.sec)
                        + f64::from(sample.header.stamp.nanosec) * 1e-9;
                    let age = wall_s - stamp;
                    if !age.is_finite() || !(-0.5..=1.0).contains(&age) {
                        continue;
                    }
                    latest = Some(ProfileRequest {
                        task_id: sample.task_id,
                        requirement: sample.requirement,
                    });
                }
                Ok(None) => break,
                Err(_) => continue,
            }
        }
        latest
    }

    fn take_posture_request(&mut self) -> Option<PostureRequest> {
        let one_writer = self.posture_sub.matched_publishers() == 1;
        let now_ns = boottime_ns();
        let mut latest = None;
        for _ in 0..8 {
            match self.posture_sub.take() {
                Ok(Some((sample, _))) => {
                    if !one_writer {
                        continue;
                    }
                    if self.host_boot_id != sample.host_boot_id
                        || sample.source_boottime_ns > now_ns
                        || now_ns - sample.source_boottime_ns > POSTURE_MAX_AGE_NS
                        || sample.producer_boot_id.is_empty()
                        || sample.client_id.is_empty()
                        || sample.request_id.is_empty()
                    {
                        continue;
                    }
                    latest = Some(PostureRequest {
                        producer_boot_id: sample.producer_boot_id,
                        client_id: sample.client_id,
                        request_id: sample.request_id,
                        action: sample.action,
                        phase: sample.phase,
                        profile_name: sample.profile_name,
                        external_session_id: sample.external_session_id,
                    });
                }
                Ok(None) => break,
                Err(_) => continue,
            }
        }
        latest
    }

    fn take_external(&mut self) -> ExternalRead {
        let one_writer = self.external_sub.matched_publishers() == 1;
        let now_ns = boottime_ns();
        let mut result = ExternalRead::default();
        for _ in 0..32 {
            match self.external_sub.take() {
                Ok(Some((sample, _))) => {
                    if !one_writer {
                        continue;
                    }
                    if self.host_boot_id != sample.host_boot_id
                        || sample.session_id.is_empty()
                        || sample.source_boottime_ns > now_ns
                        || now_ns - sample.source_boottime_ns > EXTERNAL_MAX_AGE_NS
                    {
                        continue;
                    }
                    if sample.heartbeat {
                        result.heartbeat_session = sample.session_id;
                        continue;
                    }
                    let mut joints = [ExternalJointTarget::default(); EXTERNAL_JOINT_COUNT];
                    for (dst, src) in joints.iter_mut().zip(sample.joints.iter()) {
                        *dst = ExternalJointTarget {
                            q: src.q,
                            dq: src.dq,
                            kp: src.kp,
                            kd: src.kd,
                            tau: src.tau,
                        };
                    }
                    result.frame = Some(ExternalFrame {
                        session_id: sample.session_id,
                        sequence: sample.frame_sequence,
                        input_window: sample.input_window,
                        joints,
                    });
                }
                Ok(None) => break,
                Err(_) => continue,
            }
        }
        result
    }

    fn write_control_state(
        &mut self,
        state: &ControlState,
        zero_output: bool,
        stamp_s: f64,
    ) -> bool {
        let tel = &state.telemetry;
        let max_motor_temp_c = tel.max_motor_temp_c.filter(|v| v.is_finite());
        let battery_voltage_v = tel.battery_voltage_v.filter(|v| v.is_finite());
        let battery_soc_pct = tel.battery_soc_pct.filter(|v| v.is_finite());
        let roll_deg = tel.roll_deg.filter(|v| v.is_finite());
        let pitch_deg = tel.pitch_deg.filter(|v| v.is_finite());
        let body_height_m = state.body_height_m.filter(|v| v.is_finite());
        let wire = msg::DriverControlState {
            header: fill_header(stamp_s, "body"),
            connected: state.connected,
            ready: state.ready,
            motors_enabled: state.motors_enabled,
            critical_fault: state.critical_fault,
            control_assured: state.control_assured,
            lease_valid: state.lease_valid,
            lease_remaining_ms: state.lease_remaining_ms,
            accepted_sequence: state.accepted_sequence,
            zero_output,
            fsm: state.fsm.clone(),
            owner: state.owner.clone(),
            owner_id: state.owner_id.clone(),
            reason: state.reason.clone(),
            max_motor_temp_c: max_motor_temp_c.unwrap_or(0.0),
            battery_voltage_v: battery_voltage_v.unwrap_or(0.0),
            battery_soc_pct: battery_soc_pct.unwrap_or(0.0),
            roll_deg: roll_deg.unwrap_or(0.0),
            pitch_deg: pitch_deg.unwrap_or(0.0),
            body_height_m: body_height_m.unwrap_or(0.0),
            body_height_active: state.body_height_active,
            hw_estop_active: tel
                .hw_estop_active
                .unwrap_or_else(|| state.fsm.eq_ignore_ascii_case("damping")),
            fault_recoverable: tel.fault_recoverable.unwrap_or(!state.critical_fault),
            motor_temp_valid: max_motor_temp_c.is_some(),
            battery_valid: battery_voltage_v.is_some() || battery_soc_pct.is_some(),
            imu_valid: roll_deg.is_some() && pitch_deg.is_some(),
            body_height_valid: body_height_m.is_some(),
            active_profile: state.active_profile.clone(),
        };
        self.control_pub.publish(&wire).is_ok()
    }

    fn write_profile_state(&mut self, state: &ProfileStatus, stamp_s: f64) -> bool {
        let wire = msg::MotionProfileState {
            header: fill_header(stamp_s, "body"),
            task_id: state.task_id.clone(),
            requirement: state.requirement.clone(),
            phase: state.phase.clone(),
            requested_profile: state.requested_profile.clone(),
            active_profile: state.active_profile.clone(),
            reason: state.reason.clone(),
        };
        self.profile_pub.publish(&wire).is_ok()
    }

    fn write_posture_ack(&mut self, ack: &PostureAck, stamp_s: f64) -> bool {
        let wire = msg::MotionPostureAck {
            header: fill_header(stamp_s, "body"),
            producer_boot_id: ack.request.producer_boot_id.clone(),
            client_id: ack.request.client_id.clone(),
            request_id: ack.request.request_id.clone(),
            action: ack.request.action,
            phase: ack.request.phase,
            profile_name: ack.request.profile_name.clone(),
            external_session_id: ack.request.external_session_id.clone(),
            final_result: ack.final_result,
            accepted: ack.accepted,
            reason: ack.reason.clone(),
        };
        self.posture_pub.publish(&wire).is_ok()
    }

    fn write_external_state(&mut self, state: &ExternalState, stamp_s: f64) -> bool {
        let wire = msg::ExternalControlState {
            header: fill_header(stamp_s, "body"),
            session_id: state.session_id.clone(),
            selected: state.selected,
            active: state.active,
            motors_enabled: state.motors_enabled,
            last_sequence: state.last_sequence,
            reason: state.reason.clone(),
            input_window: state.input_window,
            joint_count: state.joint_count,
            fresh: state.fresh,
            motor_disable_confirmed: state.motor_disable_confirmed,
        };
        self.external_pub.publish(&wire).is_ok()
    }

    fn write_joint_state(&mut self, state: &JointState) -> bool {
        let wire = msg::JointState {
            header: fill_header(state.stamp_s, "body"),
            robot_model: state.robot_model.clone(),
            names: state.names.clone(),
            position: state.position.clone(),
            velocity: state.velocity.clone(),
            effort: state.effort.clone(),
        };
        self.joint_pub.publish(&wire).is_ok()
    }
}
