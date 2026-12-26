//! Pure-Rust Unitree Go2 motion safety adapter (`Go2Body`) with an optional
//! `--features go2` C-ABI transport bridge to `unitree_sdk2`.

use std::sync::{Arc, Mutex};

use crate::common::{
    AdapterDiagnostics, BodyAction, BodyResult, BodyState, Capabilities, ControlState, HealthState,
    Posture, Velocity, K_DRIVER_MOTION_PRINCIPAL,
};
use crate::config::DriverConfig;
use crate::runtime::body::{steady_now_ns, wall_epoch_s, Body, JointState};

// Unitree SDK2 internal_error.hpp: API response timeout, not a rejection.
pub const GO2_RPC_TIMEOUT: i32 = 3104;
pub const GO2_STATE_MAX_AGE_NS: i64 = 500_000_000;
const GO2_TRANSIENT_TIMEOUT_LIMIT: u32 = 3;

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

fn failure_reason(code: i32, state_fresh: bool, mode_ready: bool, fallback: &str) -> String {
    if code == GO2_RPC_TIMEOUT {
        format!("rpc_timeout:code={code}")
    } else if code != 0 {
        format!("{fallback}:code={code}")
    } else if !state_fresh {
        "sport_state_stale".to_string()
    } else if !mode_ready {
        "sport_mode_not_motion_ready".to_string()
    } else {
        fallback.to_string()
    }
}

fn make_control_state(
    connected: bool,
    ready: bool,
    control_assured: bool,
    motors_enabled: bool,
    fsm: String,
    reason: String,
) -> ControlState {
    ControlState {
        connected,
        ready,
        motors_enabled,
        critical_fault: false,
        control_assured,
        owner: if control_assured { "driver" } else { "none" }.to_string(),
        owner_id: if control_assured {
            K_DRIVER_MOTION_PRINCIPAL.to_string()
        } else {
            String::new()
        },
        lease_valid: false,
        initial_zero_acknowledged: ready,
        fsm,
        reason,
        ..ControlState::default()
    }
}

#[derive(Clone, Copy)]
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

    fn sport_snapshot(&self, now_ns: i64) -> (SportSnapshot, bool) {
        let s = *self.sport.lock().unwrap_or_else(|e| e.into_inner());
        let fresh = s.received && now_ns.saturating_sub(s.received_at_ns) <= GO2_STATE_MAX_AGE_NS;
        (s, fresh)
    }

    pub fn on_sport(&self, sample: Go2SportSample) {
        let mut s = self.sport.lock().unwrap_or_else(|e| e.into_inner());
        *s = SportSnapshot {
            received: true,
            error_code: sample.error_code,
            mode: sample.mode,
            position: sample.position,
            velocity: sample.velocity,
            yaw_speed: sample.yaw_speed,
            body_height: sample.body_height,
            roll: sample.roll,
            pitch: sample.pitch,
            received_at_ns: steady_now_ns(),
        };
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
            j.battery_soc_pct = sample.battery_soc_pct.is_finite().then(|| f64::from(sample.battery_soc_pct));
            j.battery_voltage_v = sample.battery_voltage_v.is_finite().then(|| f64::from(sample.battery_voltage_v));
            j.battery_current_a = sample.battery_current_a.is_finite().then(|| f64::from(sample.battery_current_a));
            j.max_motor_temp_c = (sample.max_motor_temp_c.is_finite() && sample.max_motor_temp_c > -100.0)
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
    transport: T,
    telemetry: Arc<Go2Telemetry>,
    factory_avoidance_attempted: bool,
    consecutive_rpc_timeouts: u32,
}

impl<T: Go2Transport> Go2Body<T> {
    pub fn with_transport(
        cfg: &DriverConfig,
        transport: T,
        telemetry: Arc<Go2Telemetry>,
    ) -> Self {
        Self {
            target: format!("dds://{}/rt/api/sport/request", cfg.network_interface),
            transport,
            telemetry,
            factory_avoidance_attempted: false,
            consecutive_rpc_timeouts: 0,
        }
    }

    fn result_for_code(
        &mut self,
        code: i32,
        accepted: bool,
        reason: &str,
        calls: u32,
        allow_transient_timeout: bool,
    ) -> BodyResult {
        if code == GO2_RPC_TIMEOUT && allow_transient_timeout {
            self.consecutive_rpc_timeouts = self.consecutive_rpc_timeouts.saturating_add(1);
        } else {
            self.consecutive_rpc_timeouts = 0;
        }

        let (s, state_fresh) = self.telemetry.sport_snapshot(steady_now_ns());
        let transport_ok = code == 0;
        let mode_ready = ready_mode(s.mode);
        let transient_timeout = code == GO2_RPC_TIMEOUT
            && allow_transient_timeout
            && self.consecutive_rpc_timeouts < GO2_TRANSIENT_TIMEOUT_LIMIT
            && state_fresh
            && mode_ready;

        // Chassis balance/attitude protection stays with Unitree Sport; SLAM driver only
        // gates on transport, fresh state, and motion-ready sport mode.
        let ok = accepted && transport_ok && state_fresh && mode_ready;
        let control_assured = ok || transient_timeout;
        let state_reason = if ok {
            reason.to_string()
        } else if transient_timeout {
            "rpc_timeout".to_string()
        } else {
            failure_reason(code, state_fresh, mode_ready, reason)
        };
        let fsm = if state_fresh { mode_name(s.mode) } else { "unknown".to_string() };

        BodyResult {
            ok,
            transport_ok,
            accepted: accepted && transport_ok,
            calls,
            stop_confirmed: false,
            error: if ok { String::new() } else { state_reason.clone() },
            state: make_control_state(
                state_fresh,
                ok,
                control_assured,
                state_fresh && mode_ready,
                fsm,
                state_reason,
            ),
        }
    }
}

impl<T: Go2Transport> Body for Go2Body<T> {
    fn refresh(&mut self) -> BodyResult {
        let mut calls = 0u32;
        if !self.factory_avoidance_attempted {
            // Best-effort disable once per process; never block readiness if unsupported.
            self.factory_avoidance_attempted = true;
            calls += 1;
            let (rc, enabled) = self.transport.avoid_switch_get();
            if rc == 0 && enabled {
                calls += 1;
                let set_rc = self.transport.avoid_switch_set(false);
                if set_rc == 0 {
                    eprintln!("lingtu_driver: Go2 factory avoidance disabled");
                } else {
                    eprintln!("lingtu_driver: Go2 factory avoidance disable skipped (code={set_rc})");
                }
            }
        }
        self.result_for_code(0, true, "ready", calls, false)
    }

    fn move_vel(&mut self, vel: Velocity) -> BodyResult {
        // Configuration and attitude remain diagnostics; the SDK decides command acceptance.
        let rc = if vel.is_zero() {
            self.transport.stop_move()
        } else {
            self.transport
                .move_vel(vel.vx_mps as f32, vel.vy_mps as f32, vel.yaw_rps as f32)
        };
        let reason = if rc == 0 { "command_accepted" } else { "command_rejected" };
        self.result_for_code(rc, rc == 0, reason, 1, true)
    }

    fn stop(&mut self) -> BodyResult {
        let rc = self.transport.stop_move();
        if rc == 0 {
            self.consecutive_rpc_timeouts = 0;
        }
        let (s, state_fresh) = self.telemetry.sport_snapshot(steady_now_ns());
        let stopped = rc == 0;
        let reason = if stopped {
            "stop_confirmed".to_string()
        } else if rc == GO2_RPC_TIMEOUT {
            format!("stop_timeout:code={rc}")
        } else {
            format!("stop_rejected:code={rc}")
        };
        let fsm = if state_fresh { mode_name(s.mode) } else { "unknown".to_string() };
        BodyResult {
            ok: stopped,
            transport_ok: stopped,
            accepted: stopped,
            calls: 1,
            stop_confirmed: stopped,
            error: if stopped { String::new() } else { reason.clone() },
            state: make_control_state(
                stopped,
                false,
                false,
                state_fresh && ready_mode(s.mode),
                fsm,
                reason,
            ),
        }
    }

    fn act(&mut self, action: BodyAction) -> BodyResult {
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
        let mut resp = self.result_for_code(rc, rc == 0, &reason, 1, false);
        if rc == 0 && (resp.state.connected || action == BodyAction::Damp) {
            resp.ok = true;
            resp.accepted = true;
            resp.error.clear();
            resp.state.reason = reason;
        }
        resp.state.ready = false;
        resp
    }

    fn inspect_control(&mut self) -> BodyResult {
        let (s, state_fresh) = self.telemetry.sport_snapshot(steady_now_ns());
        let mode_ready = ready_mode(s.mode);
        let ready = state_fresh && mode_ready;
        let reason = if state_fresh { "telemetry_snapshot" } else { "sport_state_stale" }.to_string();
        let fsm = if !state_fresh {
            "unknown".to_string()
        } else if s.mode == 8 {
            "transitioning".to_string()
        } else {
            mode_name(s.mode)
        };
        BodyResult {
            ok: state_fresh,
            transport_ok: true,
            accepted: false,
            calls: 0,
            stop_confirmed: false,
            error: if state_fresh { String::new() } else { reason.clone() },
            state: make_control_state(state_fresh, ready, ready, ready, fsm, reason),
        }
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
        let (s, fresh) = self.telemetry.sport_snapshot(now_ns);
        let mut out = BodyState {
            fresh,
            observed_at_ns: s.received_at_ns,
            posture: if fresh { posture_for_mode(s.mode) } else { Posture::Unknown },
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
        }
        let j = self.telemetry.joint.lock().unwrap_or_else(|e| e.into_inner());
        if j.received_at_ns > 0 && now_ns.saturating_sub(j.received_at_ns) <= GO2_STATE_MAX_AGE_NS {
            out.telemetry.battery_soc_pct = j.battery_soc_pct;
            out.telemetry.battery_voltage_v = j.battery_voltage_v;
            out.telemetry.battery_current_a = j.battery_current_a;
            out.telemetry.max_motor_temp_c = j.max_motor_temp_c;
        }
        out
    }

    fn health(&self) -> HealthState {
        let (_, fresh) = self.telemetry.sport_snapshot(steady_now_ns());
        HealthState {
            fresh,
            healthy: fresh,
            fault_code: 0,
            reason: if fresh { "sport_state_available" } else { "sport_state_stale" }.to_string(),
        }
    }

    fn joint_state(&self) -> Option<JointState> {
        let j = self.telemetry.joint.lock().unwrap_or_else(|e| e.into_inner());
        if j.state.is_none() || steady_now_ns().saturating_sub(j.received_at_ns) > GO2_STATE_MAX_AGE_NS {
            return None;
        }
        j.state.clone()
    }

    fn diagnostics(&self) -> AdapterDiagnostics {
        let s = *self.telemetry.sport.lock().unwrap_or_else(|e| e.into_inner());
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
        telemetry.on_sport(unsafe { *sample });
    }

    extern "C" fn on_low_cb(ctx: *mut c_void, sample: *const Go2LowSample) {
        if ctx.is_null() || sample.is_null() {
            return;
        }
        // SAFETY: same lifetime guarantee as `on_sport_cb`.
        let telemetry = unsafe { &*(ctx as *const Arc<Go2Telemetry>) };
        telemetry.on_low(unsafe { *sample });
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
        fn stop_move(&mut self) -> i32 { unsafe { lt_go2_stop_move(self.handle) } }
        fn move_vel(&mut self, vx: f32, vy: f32, wz: f32) -> i32 { unsafe { lt_go2_move(self.handle, vx, vy, wz) } }
        fn stand_up(&mut self) -> i32 { unsafe { lt_go2_stand_up(self.handle) } }
        fn sit(&mut self) -> i32 { unsafe { lt_go2_sit(self.handle) } }
        fn recovery_stand(&mut self) -> i32 { unsafe { lt_go2_recovery_stand(self.handle) } }
        fn damp(&mut self) -> i32 { unsafe { lt_go2_damp(self.handle) } }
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
            lt_go2_bridge_create(iface.as_ptr(), timeout_s, ctx as *mut c_void, on_sport_cb, on_low_cb)
        };
        if handle.is_null() {
            unsafe { drop(Box::from_raw(ctx)) };
            return Err(MotionError::runtime(format!(
                "failed to initialize Unitree SDK2 Go2 bridge on interface {}",
                cfg.network_interface
            )));
        }
        Ok(Go2Body::with_transport(cfg, SdkGo2Transport { handle, ctx }, telemetry))
    }
}

#[cfg(feature = "go2")]
pub use sdk::{open_go2_body, NativeGo2Body};
