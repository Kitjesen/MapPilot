//! Pure-Rust Unitree Go2 motion safety adapter (`Go2Body`) with an optional
//! `--features go2` C-ABI transport bridge to `unitree_sdk2`.

use std::f64::consts::PI;
use std::sync::{Arc, Mutex};

use crate::common::{
    AdapterDiagnostics, BodyAction, BodyResult, BodyState, Capabilities, HealthState, Posture,
    Velocity, K_DRIVER_MOTION_PRINCIPAL,
};
use crate::config::DriverConfig;
use crate::runtime::body::{steady_now_ns, wall_epoch_s, Body, JointState};

// Unitree SDK2 internal_error.hpp: API response timeout, not a rejection.
pub const GO2_RPC_TIMEOUT: i32 = 3104;
pub const GO2_STATE_MAX_AGE_NS: i64 = 500_000_000;

pub const GO2_JOINT_NAMES: [&str; 12] = [
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
];

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Go2SportSample {
    pub error_code: u32,
    pub mode: u8,
    pub _pad: [u8; 3],
    pub position: [f32; 3],
    pub velocity: [f32; 3],
    pub yaw_speed: f32,
    pub body_height: f32,
    pub roll: f32,
    pub pitch: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Go2LowSample {
    pub tick: u32,
    pub q: [f32; 12],
    pub dq: [f32; 12],
    pub tau_est: [f32; 12],
    pub battery_soc_pct: f32,
    pub battery_voltage_v: f32,
    pub battery_current_a: f32,
    pub max_motor_temp_c: f32,
    pub bms_valid: u8,
    pub _pad: [u8; 3],
}

fn ready_mode(mode: u8) -> bool {
    matches!(mode, 0..=3)
}

fn mode_name(mode: u8) -> String {
    match mode {
        0..=2 => "standing".to_string(),
        3 => "walking".to_string(),
        5 => "lying".to_string(),
        7 => "damping".to_string(),
        8 => "recovery".to_string(),
        10 => "sitting".to_string(),
        other => format!("mode_{other}"),
    }
}

fn posture_for_mode(mode: u8) -> Posture {
    match mode {
        0..=3 => Posture::Standing,
        5 => Posture::Lying,
        7 => Posture::Damping,
        8 => Posture::Recovering,
        10 => Posture::Sitting,
        _ => Posture::Unknown,
    }
}

// Minimum longitudinal pitch allowance so standard 30-35 deg stairs plus gait sway
// do not trip attitude faults while lateral roll stays bounded by tilt_limit_deg.
const MIN_PITCH_TILT_LIMIT_DEG: f64 = 45.0;
const ATTITUDE_FAULT_DEBOUNCE_NS: i64 = 150_000_000;
const HARD_ROLL_BYPASS_MARGIN_DEG: f64 = 8.0;

fn attitude_fault(
    roll: f32,
    pitch: f32,
    roll_limit_rad: f64,
    pitch_limit_rad: f64,
) -> Option<&'static str> {
    if !roll.is_finite() || !pitch.is_finite() {
        return Some("imu_attitude_invalid");
    }
    if !roll_limit_rad.is_finite()
        || roll_limit_rad <= 0.0
        || !pitch_limit_rad.is_finite()
        || pitch_limit_rad <= 0.0
    {
        return Some("tilt_limit_exceeded");
    }
    let rn = f64::from(roll) / roll_limit_rad;
    let pn = f64::from(pitch) / pitch_limit_rad;
    let rn2 = rn * rn;
    let pn2 = pn * pn;
    // p=4 superellipse keeps pure-axis limits exact while allowing oblique mountain slopes.
    if rn2 * rn2 + pn2 * pn2 > 1.0 {
        Some("tilt_limit_exceeded")
    } else {
        None
    }
}

fn failure_reason(code: i32, state_fresh: bool, mode_ready: bool, fallback: &str) -> String {
    if code == GO2_RPC_TIMEOUT {
        return format!("rpc_timeout:code={code}");
    }
    if code != 0 {
        return format!("{fallback}:code={code}");
    }
    if !state_fresh {
        return "sport_state_stale".to_string();
    }
    if !mode_ready {
        return "sport_mode_not_motion_ready".to_string();
    }
    fallback.to_string()
}

struct SportSnapshot {
    received: bool,
    error_code: u32,
    mode: u8,
    position: [f32; 3],
    velocity: [f32; 3],
    yaw_speed: f32,
    body_height: f32,
    roll: f32,
    pitch: f32,
    received_at_ns: i64,
    fault_since_ns: i64,
    roll_limit_rad: Option<f64>,
    pitch_limit_rad: Option<f64>,
}

impl Default for SportSnapshot {
    fn default() -> Self {
        Self {
            received: false,
            error_code: 0,
            mode: 255,
            position: [0.0; 3],
            velocity: [0.0; 3],
            yaw_speed: 0.0,
            body_height: 0.0,
            roll: 0.0,
            pitch: 0.0,
            received_at_ns: 0,
            fault_since_ns: 0,
            roll_limit_rad: None,
            pitch_limit_rad: None,
        }
    }
}

#[derive(Default)]
struct JointSnapshot {
    state: Option<JointState>,
    tick: u32,
    received_at_ns: i64,
    battery_soc_pct: Option<f64>,
    battery_voltage_v: Option<f64>,
    battery_current_a: Option<f64>,
    max_motor_temp_c: Option<f64>,
}

/// Shared Go2 telemetry state updated by SDK DDS subscriber callbacks or mock tests.
#[derive(Default)]
pub struct Go2Telemetry {
    sport: Mutex<SportSnapshot>,
    joint: Mutex<JointSnapshot>,
}

impl Go2Telemetry {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn on_sport(&self, sample: Go2SportSample) {
        let mut s = self.sport.lock().unwrap_or_else(|e| e.into_inner());
        let now_ns = steady_now_ns();
        s.received = true;
        s.error_code = sample.error_code;
        s.mode = sample.mode;
        s.position = sample.position;
        s.velocity = sample.velocity;
        s.yaw_speed = sample.yaw_speed;
        s.body_height = sample.body_height;
        s.roll = sample.roll;
        s.pitch = sample.pitch;
        s.received_at_ns = now_ns;
        if let (Some(rl), Some(pl)) = (s.roll_limit_rad, s.pitch_limit_rad) {
            if attitude_fault(s.roll, s.pitch, rl, pl).is_some() {
                if s.fault_since_ns == 0 {
                    s.fault_since_ns = now_ns;
                }
            } else {
                s.fault_since_ns = 0;
            }
        }
    }

    fn set_attitude_limits(&self, roll_limit_rad: f64, pitch_limit_rad: f64) {
        let mut s = self.sport.lock().unwrap_or_else(|e| e.into_inner());
        s.roll_limit_rad = Some(roll_limit_rad);
        s.pitch_limit_rad = Some(pitch_limit_rad);
        if s.received {
            s.fault_since_ns = if attitude_fault(s.roll, s.pitch, roll_limit_rad, pitch_limit_rad)
                .is_some()
            {
                s.received_at_ns
            } else {
                0
            };
        }
    }

    pub fn on_low(&self, sample: Go2LowSample) {
        let mut j = self.joint.lock().unwrap_or_else(|e| e.into_inner());
        if j.state.is_some() && sample.tick == j.tick {
            return;
        }
        let mut position = Vec::with_capacity(12);
        let mut velocity = Vec::with_capacity(12);
        let mut effort = Vec::with_capacity(12);
        for i in 0..12 {
            let (q, dq, tau) = (sample.q[i], sample.dq[i], sample.tau_est[i]);
            if !q.is_finite() || !dq.is_finite() || !tau.is_finite() {
                return;
            }
            position.push(f64::from(q));
            velocity.push(f64::from(dq));
            effort.push(f64::from(tau));
        }
        j.tick = sample.tick;
        j.received_at_ns = steady_now_ns();
        if sample.bms_valid != 0 {
            j.battery_soc_pct = sample
                .battery_soc_pct
                .is_finite()
                .then(|| f64::from(sample.battery_soc_pct));
            j.battery_voltage_v = sample
                .battery_voltage_v
                .is_finite()
                .then(|| f64::from(sample.battery_voltage_v));
            j.battery_current_a = sample
                .battery_current_a
                .is_finite()
                .then(|| f64::from(sample.battery_current_a));
            j.max_motor_temp_c = (sample.max_motor_temp_c.is_finite()
                && sample.max_motor_temp_c > -100.0)
                .then(|| f64::from(sample.max_motor_temp_c));
        }
        j.state = Some(JointState {
            stamp_s: wall_epoch_s(),
            robot_model: "go2".to_string(),
            names: GO2_JOINT_NAMES.iter().map(|s| (*s).to_string()).collect(),
            position,
            velocity,
            effort,
        });
    }

    fn sport_mode(&self) -> u8 {
        self.sport.lock().unwrap_or_else(|e| e.into_inner()).mode
    }
}

/// Thin RPC transport implemented by `unitree_sdk2` (`--features go2`) or unit-test mocks.
pub trait Go2Transport {
    fn stop_move(&mut self) -> i32;
    fn move_vel(&mut self, vx: f32, vy: f32, wz: f32) -> i32;
    fn stand_up(&mut self) -> i32;
    fn sit(&mut self) -> i32;
    fn recovery_stand(&mut self) -> i32;
    fn damp(&mut self) -> i32;
    fn avoid_switch_get(&mut self) -> (i32, bool);
    fn avoid_switch_set(&mut self, enabled: bool) -> i32;
}

pub struct Go2Body<T: Go2Transport> {
    target: String,
    roll_limit_rad: f64,
    pitch_limit_rad: f64,
    transport: T,
    telemetry: Arc<Go2Telemetry>,
    initial_zero_acknowledged: bool,
    factory_avoidance_disabled: bool,
}

impl<T: Go2Transport> Go2Body<T> {
    pub fn with_transport(
        cfg: &DriverConfig,
        transport: T,
        telemetry: Arc<Go2Telemetry>,
    ) -> Self {
        let roll_limit_deg = cfg.tilt_limit_deg;
        let pitch_limit_deg = cfg
            .pitch_tilt_limit_deg
            .unwrap_or_else(|| cfg.tilt_limit_deg.max(MIN_PITCH_TILT_LIMIT_DEG));
        let roll_limit_rad = roll_limit_deg * PI / 180.0;
        let pitch_limit_rad = pitch_limit_deg * PI / 180.0;
        telemetry.set_attitude_limits(roll_limit_rad, pitch_limit_rad);
        Self {
            target: format!("dds://{}/rt/api/sport/request", cfg.network_interface),
            roll_limit_rad,
            pitch_limit_rad,
            transport,
            telemetry,
            initial_zero_acknowledged: false,
            factory_avoidance_disabled: false,
        }
    }

    fn active_attitude_fault(&self, s: &mut SportSnapshot, now_ns: i64) -> Option<&'static str> {
        let Some(fault) =
            attitude_fault(s.roll, s.pitch, self.roll_limit_rad, self.pitch_limit_rad)
        else {
            s.fault_since_ns = 0;
            return None;
        };
        let immediate = fault == "imu_attitude_invalid"
            || !self.roll_limit_rad.is_finite()
            || self.roll_limit_rad <= 0.0
            || f64::from(s.roll).abs()
                > self.roll_limit_rad + HARD_ROLL_BYPASS_MARGIN_DEG.to_radians();
        if immediate {
            return Some(fault);
        }
        if s.fault_since_ns == 0 {
            s.fault_since_ns = s.received_at_ns.max(1);
        }
        if now_ns.saturating_sub(s.fault_since_ns) >= ATTITUDE_FAULT_DEBOUNCE_NS {
            Some(fault)
        } else {
            None
        }
    }

    fn result_for_code(
        &self,
        code: i32,
        accepted: bool,
        reason: &str,
        calls: u32,
    ) -> BodyResult {
        let now_ns = steady_now_ns();
        let (received, mode, received_at_ns, fault) = {
            let mut s = self
                .telemetry
                .sport
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            let fault = if s.received {
                self.active_attitude_fault(&mut s, now_ns)
            } else {
                None
            };
            (s.received, s.mode, s.received_at_ns, fault)
        };
        let state_fresh =
            received && now_ns.saturating_sub(received_at_ns) <= GO2_STATE_MAX_AGE_NS;
        let transport_ok = code == 0;
        let mode_ready = ready_mode(mode);

        let ok = accepted
            && transport_ok
            && state_fresh
            && mode_ready
            && self.initial_zero_acknowledged
            && self.factory_avoidance_disabled
            && fault.is_none();

        let state_reason = if ok {
            reason.to_string()
        } else {
            failure_reason(code, state_fresh, mode_ready, fault.unwrap_or(reason))
        };

        let mut res = BodyResult {
            ok,
            transport_ok,
            accepted: accepted && transport_ok,
            calls,
            stop_confirmed: false,
            error: if ok {
                String::new()
            } else {
                state_reason.clone()
            },
            ..BodyResult::default()
        };
        res.state.connected = state_fresh;
        res.state.ready = ok;
        res.state.motors_enabled = mode_ready;
        res.state.critical_fault = false;
        res.state.control_assured = ok;
        res.state.owner = if ok {
            "driver".to_string()
        } else {
            "none".to_string()
        };
        res.state.owner_id = if ok {
            K_DRIVER_MOTION_PRINCIPAL.to_string()
        } else {
            String::new()
        };
        res.state.lease_valid = false;
        res.state.initial_zero_acknowledged = self.initial_zero_acknowledged;
        res.state.fsm = mode_name(mode);
        res.state.reason = state_reason;
        res
    }
}

impl<T: Go2Transport> Body for Go2Body<T> {
    fn refresh(&mut self) -> BodyResult {
        let mut calls = 0u32;
        if !self.initial_zero_acknowledged {
            calls += 1;
            let rc = self.transport.stop_move();
            self.initial_zero_acknowledged = rc == 0;
            if !self.initial_zero_acknowledged {
                return self.result_for_code(rc, false, "initial_stop_rejected", calls);
            }
        }
        if !self.factory_avoidance_disabled {
            // Configure only after the acquisition stop, never in the motion hot path.
            calls += 1;
            let (rc, mut enabled) = self.transport.avoid_switch_get();
            if rc != 0 {
                return self.result_for_code(rc, false, "factory_avoidance_query_failed", calls);
            }
            if enabled {
                calls += 1;
                let set_rc = self.transport.avoid_switch_set(false);
                if set_rc != 0 {
                    return self.result_for_code(
                        set_rc,
                        false,
                        "factory_avoidance_disable_failed",
                        calls,
                    );
                }
                calls += 1;
                let (rb_rc, readback) = self.transport.avoid_switch_get();
                if rb_rc != 0 {
                    return self.result_for_code(
                        rb_rc,
                        false,
                        "factory_avoidance_readback_failed",
                        calls,
                    );
                }
                enabled = readback;
            }
            if enabled {
                return self.result_for_code(0, false, "factory_avoidance_still_enabled", calls);
            }
            self.factory_avoidance_disabled = true;
            eprintln!("lingtu_driver: Go2 factory avoidance disabled (confirmed)");
        }
        self.result_for_code(0, true, "ready", calls)
    }

    fn move_vel(&mut self, vel: Velocity) -> BodyResult {
        let zero = vel.is_zero();
        // Active attitude faults block non-zero velocity commands and issue StopMove before reaching the SDK.
        if !zero {
            let fault = {
                let now_ns = steady_now_ns();
                let mut s = self
                    .telemetry
                    .sport
                    .lock()
                    .unwrap_or_else(|e| e.into_inner());
                if s.received {
                    self.active_attitude_fault(&mut s, now_ns)
                } else {
                    None
                }
            };
            if let Some(reason) = fault {
                let rc = self.transport.stop_move();
                let mut resp = self.result_for_code(rc, false, reason, 1);
                resp.stop_confirmed = rc == 0;
                return resp;
            }
        }
        let rc = if zero {
            self.transport.stop_move()
        } else {
            self.transport
                .move_vel(vel.vx_mps as f32, vel.vy_mps as f32, vel.yaw_rps as f32)
        };
        let mut resp = self.result_for_code(
            rc,
            rc == 0,
            if rc == 0 {
                "command_accepted"
            } else {
                "command_rejected"
            },
            1,
        );
        if zero && rc == 0 {
            resp.accepted = true;
        }
        resp
    }

    fn stop(&mut self) -> BodyResult {
        let rc = self.transport.stop_move();
        let mode = self.telemetry.sport_mode();
        let stopped = rc == 0;
        self.initial_zero_acknowledged = false;
        self.factory_avoidance_disabled = false;

        let reason = if stopped {
            "stop_confirmed".to_string()
        } else if rc == GO2_RPC_TIMEOUT {
            format!("stop_timeout:code={rc}")
        } else {
            format!("stop_rejected:code={rc}")
        };
        let mut resp = BodyResult {
            ok: stopped,
            transport_ok: stopped,
            accepted: stopped,
            calls: 1,
            stop_confirmed: stopped,
            error: if stopped {
                String::new()
            } else {
                reason.clone()
            },
            ..BodyResult::default()
        };
        resp.state.connected = stopped;
        resp.state.ready = false;
        resp.state.motors_enabled = ready_mode(mode);
        resp.state.critical_fault = false;
        resp.state.control_assured = false;
        resp.state.lease_valid = false;
        resp.state.initial_zero_acknowledged = false;
        resp.state.fsm = mode_name(mode);
        resp.state.reason = reason;
        resp
    }

    fn act(&mut self, action: BodyAction) -> BodyResult {
        // Re-verify zero-stop and factory obstacle avoidance after every posture action.
        self.initial_zero_acknowledged = false;
        self.factory_avoidance_disabled = false;
        let rc = match action {
            BodyAction::Stand => self.transport.stand_up(),
            BodyAction::Sit => self.transport.sit(),
            BodyAction::Recover => self.transport.recovery_stand(),
            BodyAction::Damp => self.transport.damp(),
        };
        let reason = if rc == 0 {
            format!("body_action_accepted:{}", action.name())
        } else {
            format!("body_action_rejected:{}", action.name())
        };
        let mut resp = self.result_for_code(rc, rc == 0, &reason, 1);
        if rc == 0 && resp.transport_ok && resp.state.connected && !resp.state.critical_fault {
            resp.ok = true;
            resp.accepted = true;
            resp.error.clear();
            resp.state.reason = reason;
        }
        resp.state.ready = false;
        resp
    }

    fn inspect_control(&mut self) -> BodyResult {
        self.result_for_code(0, true, "telemetry_snapshot", 0)
    }

    fn capabilities(&self) -> Capabilities {
        Capabilities {
            stand: true,
            sit: true,
            recover: true,
            damp: true,
            motor_power: false,
            external_control: false,
            control_lease: false,
        }
    }

    fn state(&self) -> BodyState {
        let now_ns = steady_now_ns();
        let mut s = self
            .telemetry
            .sport
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let fresh = s.received
            && now_ns.saturating_sub(s.received_at_ns) <= GO2_STATE_MAX_AGE_NS;
        let mut out = BodyState {
            fresh,
            observed_at_ns: s.received_at_ns,
            posture: if fresh {
                posture_for_mode(s.mode)
            } else {
                Posture::Unknown
            },
            ..BodyState::default()
        };
        if fresh {
            out.velocity = Velocity {
                vx_mps: f64::from(s.velocity[0]),
                vy_mps: f64::from(s.velocity[1]),
                yaw_rps: f64::from(s.yaw_speed),
            };
            out.velocity_available = true;
            out.odometry_position_m = [
                f64::from(s.position[0]),
                f64::from(s.position[1]),
                f64::from(s.position[2]),
            ];
            out.odometry_position_available = true;
            out.height_m = f64::from(s.body_height);
            out.height_available = true;
            out.telemetry.roll_deg = s.roll.is_finite().then(|| f64::from(s.roll).to_degrees());
            out.telemetry.pitch_deg = s.pitch.is_finite().then(|| f64::from(s.pitch).to_degrees());
            if let Some(fault) = self.active_attitude_fault(&mut s, now_ns) {
                out.telemetry.fault_recoverable = Some(fault == "tilt_limit_exceeded");
            }
        }
        drop(s);
        let j = self
            .telemetry
            .joint
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        if j.received_at_ns > 0
            && steady_now_ns().saturating_sub(j.received_at_ns) <= GO2_STATE_MAX_AGE_NS
        {
            out.telemetry.battery_soc_pct = j.battery_soc_pct;
            out.telemetry.battery_voltage_v = j.battery_voltage_v;
            out.telemetry.battery_current_a = j.battery_current_a;
            out.telemetry.max_motor_temp_c = j.max_motor_temp_c;
        }
        out
    }

    fn health(&self) -> HealthState {
        let now_ns = steady_now_ns();
        let mut s = self
            .telemetry
            .sport
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        let fresh = s.received
            && now_ns.saturating_sub(s.received_at_ns) <= GO2_STATE_MAX_AGE_NS;
        let fault = if fresh {
            self.active_attitude_fault(&mut s, now_ns)
        } else {
            None
        };
        HealthState {
            fresh,
            healthy: fresh && fault.is_none(),
            fault_code: 0,
            reason: if !fresh {
                "sport_state_stale".to_string()
            } else if let Some(f) = fault {
                f.to_string()
            } else {
                "sport_state_available".to_string()
            },
        }
    }

    fn joint_state(&self) -> Option<JointState> {
        let j = self
            .telemetry
            .joint
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        if j.state.is_none()
            || steady_now_ns().saturating_sub(j.received_at_ns) > GO2_STATE_MAX_AGE_NS
        {
            return None;
        }
        j.state.clone()
    }

    fn diagnostics(&self) -> AdapterDiagnostics {
        let s = self
            .telemetry
            .sport
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        AdapterDiagnostics {
            name: "go2".to_string(),
            protocol: "unitree_sdk2".to_string(),
            target: self.target.clone(),
            control_owner: "none".to_string(),
            control_owner_id: String::new(),
            state_code_available: s.received,
            state_code: s.error_code,
        }
    }
}

#[cfg(feature = "go2")]
mod sdk {
    use std::ffi::{c_char, c_void, CString};
    use std::sync::Arc;

    use crate::common::MotionError;
    use crate::config::DriverConfig;

    use super::{Go2Body, Go2LowSample, Go2SportSample, Go2Telemetry, Go2Transport};

    #[repr(C)]
    struct LtGo2Bridge {
        _private: [u8; 0],
    }

    type LtGo2SportCb = extern "C" fn(ctx: *mut c_void, sample: *const Go2SportSample);
    type LtGo2LowCb = extern "C" fn(ctx: *mut c_void, sample: *const Go2LowSample);

    extern "C" {
        fn lt_go2_bridge_create(
            network_interface: *const c_char,
            rpc_timeout_s: f32,
            ctx: *mut c_void,
            on_sport: LtGo2SportCb,
            on_low: LtGo2LowCb,
        ) -> *mut LtGo2Bridge;
        fn lt_go2_bridge_destroy(handle: *mut LtGo2Bridge);
        fn lt_go2_stop_move(handle: *mut LtGo2Bridge) -> i32;
        fn lt_go2_move(handle: *mut LtGo2Bridge, vx: f32, vy: f32, wz: f32) -> i32;
        fn lt_go2_stand_up(handle: *mut LtGo2Bridge) -> i32;
        fn lt_go2_sit(handle: *mut LtGo2Bridge) -> i32;
        fn lt_go2_recovery_stand(handle: *mut LtGo2Bridge) -> i32;
        fn lt_go2_damp(handle: *mut LtGo2Bridge) -> i32;
        fn lt_go2_avoid_switch_get(handle: *mut LtGo2Bridge, enabled_out: *mut u8) -> i32;
        fn lt_go2_avoid_switch_set(handle: *mut LtGo2Bridge, enabled: u8) -> i32;
    }

    extern "C" fn on_sport_cb(ctx: *mut c_void, sample: *const Go2SportSample) {
        if ctx.is_null() || sample.is_null() {
            return;
        }
        // SAFETY: `ctx` points to a live `Arc<Go2Telemetry>` owned by `SdkGo2Transport`
        // until after `lt_go2_bridge_destroy` stops all DDS subscriber callbacks.
        let telemetry = unsafe { &*(ctx as *const Arc<Go2Telemetry>) };
        let copy = unsafe { *sample };
        telemetry.on_sport(copy);
    }

    extern "C" fn on_low_cb(ctx: *mut c_void, sample: *const Go2LowSample) {
        if ctx.is_null() || sample.is_null() {
            return;
        }
        // SAFETY: same lifetime guarantee as `on_sport_cb`.
        let telemetry = unsafe { &*(ctx as *const Arc<Go2Telemetry>) };
        let copy = unsafe { *sample };
        telemetry.on_low(copy);
    }

    pub struct SdkGo2Transport {
        handle: *mut LtGo2Bridge,
        ctx: *mut Arc<Go2Telemetry>,
    }

    impl Drop for SdkGo2Transport {
        fn drop(&mut self) {
            // Destroy subscribers BEFORE freeing the callback context.
            if !self.handle.is_null() {
                unsafe { lt_go2_bridge_destroy(self.handle) };
                self.handle = std::ptr::null_mut();
            }
            if !self.ctx.is_null() {
                unsafe { drop(Box::from_raw(self.ctx)) };
                self.ctx = std::ptr::null_mut();
            }
        }
    }

    impl Go2Transport for SdkGo2Transport {
        fn stop_move(&mut self) -> i32 {
            unsafe { lt_go2_stop_move(self.handle) }
        }

        fn move_vel(&mut self, vx: f32, vy: f32, wz: f32) -> i32 {
            unsafe { lt_go2_move(self.handle, vx, vy, wz) }
        }

        fn stand_up(&mut self) -> i32 {
            unsafe { lt_go2_stand_up(self.handle) }
        }

        fn sit(&mut self) -> i32 {
            unsafe { lt_go2_sit(self.handle) }
        }

        fn recovery_stand(&mut self) -> i32 {
            unsafe { lt_go2_recovery_stand(self.handle) }
        }

        fn damp(&mut self) -> i32 {
            unsafe { lt_go2_damp(self.handle) }
        }

        fn avoid_switch_get(&mut self) -> (i32, bool) {
            let mut enabled = 1u8;
            let rc = unsafe { lt_go2_avoid_switch_get(self.handle, &mut enabled) };
            (rc, enabled != 0)
        }

        fn avoid_switch_set(&mut self, enabled: bool) -> i32 {
            unsafe { lt_go2_avoid_switch_set(self.handle, u8::from(enabled)) }
        }
    }

    pub type NativeGo2Body = Go2Body<SdkGo2Transport>;

    pub fn open_go2_body(cfg: &DriverConfig) -> Result<NativeGo2Body, MotionError> {
        let iface = CString::new(cfg.network_interface.as_str()).map_err(|_| {
            MotionError::invalid_arg("Go2 network interface contains interior NUL byte")
        })?;
        let telemetry = Arc::new(Go2Telemetry::new());
        let ctx = Box::into_raw(Box::new(Arc::clone(&telemetry)));
        let timeout_s = (cfg.rpc_timeout_ms.max(1) as f32) / 1000.0;
        let handle = unsafe {
            lt_go2_bridge_create(
                iface.as_ptr(),
                timeout_s,
                ctx as *mut c_void,
                on_sport_cb,
                on_low_cb,
            )
        };
        if handle.is_null() {
            unsafe { drop(Box::from_raw(ctx)) };
            return Err(MotionError::runtime(format!(
                "failed to initialize Unitree SDK2 Go2 bridge on interface {}",
                cfg.network_interface
            )));
        }
        Ok(Go2Body::with_transport(
            cfg,
            SdkGo2Transport { handle, ctx },
            telemetry,
        ))
    }
}

#[cfg(feature = "go2")]
pub use sdk::{open_go2_body, NativeGo2Body};
