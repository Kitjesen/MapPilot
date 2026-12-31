use std::collections::HashMap;

use crate::common::*;
use crate::config::*;
use crate::core::*;
use crate::posture::*;
use crate::profile_switch::*;
use crate::status::*;

const MS: i64 = 1_000_000;

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-9,
        "expected {expected}, got {actual}"
    );
}

// --- Motion Safety Core Tests ---

#[test]
fn core_physical_limits_and_frames() {
    let mut core = MotionCore::new(Limits {
        max_linear_mps: 0.5,
        max_angular_rps: 2.0,
        command_timeout_ns: 450 * MS,
    })
    .unwrap();

    let a = core.accept("body", 0.25, -1.0, 4.0, 1000 * MS).unwrap();
    assert_eq!(a.reason, ActionReason::Command);
    close(a.velocity.vx_mps, 0.25);
    close(a.velocity.vy_mps, -0.5);
    close(a.velocity.yaw_rps, 2.0);

    let b = core.accept("base_link", 0.0, 0.0, 0.0, 1001 * MS);
    assert!(b.is_some());
    assert_eq!(core.counters().accepted, 2);
}

#[test]
fn core_invalid_input_stops_motion() {
    let mut core = MotionCore::new(Limits::default()).unwrap();
    assert!(core.accept("body", 0.4, 0.0, 0.0, 1000 * MS).is_some());

    let frame_stop = core.accept("map", 0.4, 0.0, 0.0, 1001 * MS).unwrap();
    assert_eq!(frame_stop.reason, ActionReason::InvalidFrame);
    close(frame_stop.velocity.vx_mps, 0.0);
    assert!(!core.active());

    assert!(core.accept("body", 0.4, 0.0, 0.0, 1002 * MS).is_some());
    let nan_stop = core.accept("body", f64::NAN, 0.0, 0.0, 1003 * MS).unwrap();
    assert_eq!(nan_stop.reason, ActionReason::NonFinite);
    assert_eq!(core.counters().rejected_frame, 1);
    assert_eq!(core.counters().rejected_nonfinite, 1);
    assert_eq!(core.counters().invalid_stops, 2);
}

#[test]
fn core_monotonic_watchdog() {
    let mut core = MotionCore::new(Limits::default()).unwrap();
    assert_eq!(core.limits().command_timeout_ns, 450 * MS);
    let act = core.accept("body", 0.3, 0.0, 0.0, 1000 * MS);
    assert!(act.is_some());
    assert!(core.poll(1449 * MS).is_none());
    let stop = core.poll(1450 * MS).unwrap();
    assert_eq!(stop.reason, ActionReason::Watchdog);
    assert!(core.poll(1600 * MS).is_none());
    assert_eq!(core.counters().watchdog_stops, 1);
}

#[test]
fn core_latest_replaces_pending() {
    let mut core = MotionCore::new(Limits::default()).unwrap();
    core.accept("body", 0.1, 0.0, 0.0, 500 * MS);
    core.accept("body", 0.3, 0.2, 0.0, 500 * MS);
    let latest = core.take(500 * MS).unwrap();
    close(latest.velocity.vx_mps, 0.3);
    close(latest.velocity.vy_mps, 0.2);
    assert!(core.take(500 * MS).is_none());
    let exp = core.take(950 * MS).unwrap();
    assert_eq!(exp.reason, ActionReason::Watchdog);
    assert!(core.take(950 * MS).is_none());

    assert!(MotionCore::new(Limits {
        max_linear_mps: 0.0,
        max_angular_rps: 1.0,
        command_timeout_ns: 450 * MS,
    })
    .is_err());
}

// --- Config Loader Tests ---

#[test]
fn config_validation_matrix() {
    let env_map = |pairs: &[(&str, &str)]| -> HashMap<String, String> {
        pairs
            .iter()
            .map(|(k, v)| ((*k).to_string(), (*v).to_string()))
            .collect()
    };

    let empty = env_map(&[]);
    assert!(load_config(|k| empty.get(k).cloned(), &[]).is_err());

    let remote = env_map(&[
        ("LINGTU_DRIVER_BACKEND", "doso"),
        ("LINGTU_BRAINSTEM_HOST", "192.168.114.10"),
    ]);
    assert!(load_config(|k| remote.get(k).cloned(), &[]).is_err());

    let local = env_map(&[
        ("LINGTU_DRIVER_BACKEND", "doso"),
        ("LINGTU_BRAINSTEM_HOST", "127.0.0.1"),
    ]);
    let cfg = load_config(|k| local.get(k).cloned(), &["--poll-hz", "10"]).unwrap();
    assert!(!cfg.brainstem_tls.enabled());
    close(cfg.poll_hz, 10.0);
    assert_eq!(cfg.limits.command_timeout_ns, 450 * MS);

    // Data-driven stair profile config stays empty by default (never hard-coded to one robot)
    // and honors env vars and CLI overrides.
    assert!(cfg.stairs_up_profile.is_empty());
    assert!(cfg.stairs_down_profile.is_empty());
    let cli_profiles = load_config(
        |k| local.get(k).cloned(),
        &[
            "--stairs-up-profile",
            "stairs_cts_v39",
            "--stairs-down-profile",
            "stairs_down_v2",
        ],
    )
    .unwrap();
    assert_eq!(cli_profiles.stairs_up_profile, "stairs_cts_v39");
    assert_eq!(cli_profiles.stairs_down_profile, "stairs_down_v2");

    assert!(load_config(|k| local.get(k).cloned(), &["--poll-hz", "9"]).is_err());

    for retired_val in ["0", "25", "90", "nan", "abc"] {
        let m = env_map(&[
            ("LINGTU_DRIVER_BACKEND", "go2"),
            ("LINGTU_DRIVER_NETWORK_INTERFACE", "eth0"),
            ("LINGTU_DRIVER_TILT_LIMIT_DEG", retired_val),
            ("LINGTU_DRIVER_PITCH_TILT_LIMIT_DEG", retired_val),
            ("LINGTU_DRIVER_STAIRS_UP_PROFILE", "stairs"),
            ("LINGTU_DRIVER_STAIRS_DOWN_PROFILE", "stairs"),
        ]);
        let loaded = load_config(|k| m.get(k).cloned(), &[]).unwrap();
        assert_eq!(loaded.stairs_up_profile, "stairs");
        assert_eq!(loaded.stairs_down_profile, "stairs");
    }

    let help = load_config(|k| empty.get(k).cloned(), &["--help"]).unwrap();
    assert!(help.help);
}

// --- Posture Control Tests ---

struct MockPostureBody {
    fsm: String,
    owner: String,
    lease: bool,
    motors: bool,
    now_ns: i64,
    actions: u32,
    stops: u32,
    disables: u32,
    enables: u32,
    switches: u32,
    current_profile: String,
    damp: bool,
    reject_act: bool,
}

impl MockPostureBody {
    fn new() -> Self {
        Self {
            fsm: "grounded".to_string(),
            owner: "none".to_string(),
            lease: false,
            motors: true,
            now_ns: 1000 * MS,
            actions: 0,
            stops: 0,
            disables: 0,
            enables: 0,
            switches: 0,
            current_profile: "ordinary".to_string(),
            damp: false,
            reject_act: false,
        }
    }
}

impl PostureBody for MockPostureBody {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            stand: true,
            sit: true,
            recover: false,
            damp: self.damp,
            motor_power: true,
            external_control: true,
            control_lease: false,
        }
    }
    fn external_state(&self) -> ExternalState {
        ExternalState {
            fresh: true,
            motors_enabled: self.motors,
            motor_disable_confirmed: !self.motors,
            ..ExternalState::default()
        }
    }
    fn external_selected(&self) -> bool {
        false
    }
    fn inspect_control(&mut self) -> BodyResult {
        let mut r = BodyResult {
            ok: true,
            transport_ok: true,
            ..BodyResult::default()
        };
        r.state.connected = true;
        r.state.motors_enabled = self.motors;
        r.state.fsm = self.fsm.clone();
        r.state.lease_valid = self.lease;
        r.state.owner = self.owner.clone();
        r.state.owner_id = if self.owner == "grpc" {
            K_DRIVER_MOTION_PRINCIPAL.to_string()
        } else {
            String::new()
        };
        r.state.reason = "observed".to_string();
        r
    }
    fn stop(&mut self) -> BodyResult {
        self.stops += 1;
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            stop_confirmed: true,
            ..BodyResult::default()
        }
    }
    fn act(&mut self, _action: BodyAction) -> BodyResult {
        self.actions += 1;
        if self.reject_act {
            let mut r = BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                ..BodyResult::default()
            };
            r.state.reason = "rejected".to_string();
            return r;
        }
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            ..BodyResult::default()
        }
    }
    fn motor_power(&mut self, enabled: bool) -> BodyResult {
        if enabled {
            self.enables += 1;
        } else {
            self.disables += 1;
        }
        self.motors = enabled;
        self.lease = false;
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            ..BodyResult::default()
        }
    }
    fn read_profile(&mut self) -> ProfileState {
        ProfileState {
            supported: true,
            fresh: true,
            current: self.current_profile.clone(),
            available: vec!["ordinary".to_string(), "stairs".to_string()],
            ..ProfileState::default()
        }
    }
    fn switch_profile(&mut self, profile: &str) -> BodyResult {
        self.switches += 1;
        self.current_profile = profile.to_string();
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            ..BodyResult::default()
        }
    }
    fn enter_external(&mut self, _session: &str) -> BodyResult {
        BodyResult::default()
    }
    fn enable_external(&mut self) -> BodyResult {
        BodyResult::default()
    }
    fn exit_external(&mut self) -> BodyResult {
        BodyResult::default()
    }
    fn now_ns(&self) -> i64 {
        self.now_ns
    }
}

#[test]
fn posture_stand_replay_and_observe() {
    let mut body = MockPostureBody::new();
    let mut ctrl = PostureControl::new();
    let req = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "sdk".to_string(),
        request_id: "stand-1".to_string(),
        action: CMD_STAND,
        phase: 0,
        profile_name: String::new(),
        external_session_id: String::new(),
    };
    let reply = ctrl.request(&req, &mut body, "", false);
    assert!(reply.ack.final_result && reply.ack.accepted);
    assert_eq!(body.actions, 1);
    assert!(ctrl.holds_motion());

    let standing_ctrl = ControlState {
        connected: true,
        motors_enabled: true,
        fsm: "standing".to_string(),
        ..ControlState::default()
    };
    ctrl.observe_control(
        &BodyState {
            fresh: true,
            observed_at_ns: 900 * MS,
            posture: Posture::Standing,
            ..BodyState::default()
        },
        &standing_ctrl,
    );
    assert!(ctrl.holds_motion());

    ctrl.observe_control(
        &BodyState {
            fresh: true,
            observed_at_ns: 1100 * MS,
            posture: Posture::Standing,
            ..BodyState::default()
        },
        &standing_ctrl,
    );
    assert!(!ctrl.holds_motion());

    let replay = ctrl.request(&req, &mut body, "", false);
    assert!(replay.ack.accepted && !replay.new_request);
    assert_eq!(body.actions, 1);
}

// Accepted CMD_SWITCH_PROFILE releases posture hold once a fresh standing+enabled
// state arrives instead of latching hold forever.
#[test]
fn posture_profile_switch_releases_hold() {
    let mut body = MockPostureBody::new();
    body.fsm = "standing".to_string();
    let mut ctrl = PostureControl::new();
    let req = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "sdk".to_string(),
        request_id: "prof-1".to_string(),
        action: CMD_SWITCH_PROFILE,
        phase: 0,
        profile_name: "stairs".to_string(),
        external_session_id: String::new(),
    };
    let reply = ctrl.request(&req, &mut body, "", false);
    assert!(reply.ack.final_result && reply.ack.accepted);
    assert_eq!(body.switches, 1);
    assert!(ctrl.holds_motion());

    let standing_body = BodyState {
        fresh: true,
        observed_at_ns: 1100 * MS,
        posture: Posture::Standing,
        ..BodyState::default()
    };
    let standing_ctrl = ControlState {
        connected: true,
        motors_enabled: true,
        fsm: "standing".to_string(),
        ..ControlState::default()
    };
    ctrl.observe_control(&standing_body, &standing_ctrl);
    assert!(!ctrl.holds_motion());
}

// Accepted CMD_DAMP holds while damped and recovers on fresh standing+enabled;
// rejected CMD_DAMP never latches motion hold.
#[test]
fn posture_damp_recovery_and_rejection() {
    let mut body = MockPostureBody::new();
    body.damp = true;
    body.reject_act = true;
    let mut ctrl = PostureControl::new();
    let rej_req = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "sdk".to_string(),
        request_id: "damp-rej".to_string(),
        action: CMD_DAMP,
        phase: 0,
        profile_name: String::new(),
        external_session_id: String::new(),
    };
    let rej = ctrl.request(&rej_req, &mut body, "", false);
    assert!(rej.ack.final_result && !rej.ack.accepted);
    assert!(!ctrl.holds_motion());

    body.reject_act = false;
    let req = PostureRequest {
        request_id: "damp-1".to_string(),
        ..rej_req
    };
    let reply = ctrl.request(&req, &mut body, "", false);
    assert!(reply.ack.final_result && reply.ack.accepted);
    assert!(ctrl.holds_motion());

    let damped_body = BodyState {
        fresh: true,
        observed_at_ns: 1050 * MS,
        posture: Posture::Damping,
        ..BodyState::default()
    };
    let damped_ctrl = ControlState {
        connected: true,
        motors_enabled: false,
        fsm: "damping".to_string(),
        ..ControlState::default()
    };
    ctrl.observe_control(&damped_body, &damped_ctrl);
    assert!(ctrl.holds_motion());

    let standing_body = BodyState {
        fresh: true,
        observed_at_ns: 1200 * MS,
        posture: Posture::Standing,
        ..BodyState::default()
    };
    let standing_ctrl = ControlState {
        connected: true,
        motors_enabled: true,
        fsm: "standing".to_string(),
        ..ControlState::default()
    };
    ctrl.observe_control(&standing_body, &standing_ctrl);
    assert!(!ctrl.holds_motion());

    // A fresh standing observation clears hold even without seeing a non-standing sample first.
    let req2 = PostureRequest {
        request_id: "damp-2".to_string(),
        ..req
    };
    let reply2 = ctrl.request(&req2, &mut body, "", false);
    assert!(reply2.ack.accepted && ctrl.holds_motion());
    ctrl.observe_control(&standing_body, &standing_ctrl);
    assert!(!ctrl.holds_motion());
}

// --- Status Formatting & Telemetry Tests ---

#[test]
fn status_motion_run_and_json() {
    let mut stats = RuntimeStats::default();
    let mut body = BodyState {
        fresh: true,
        posture: Posture::Standing,
        velocity: Velocity {
            vx_mps: 0.10,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        },
        velocity_available: true,
        odometry_position_m: [0.0, 0.0, 0.0],
        odometry_position_available: true,
        ..BodyState::default()
    };
    record_motion_output(
        &mut stats,
        Velocity {
            vx_mps: 0.3,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        },
        &body,
        "motion_command",
        100.0,
    );
    body.velocity.vx_mps = 0.20;
    body.odometry_position_m = [0.30, 0.0, 0.0];
    record_motion_output(
        &mut stats,
        Velocity {
            vx_mps: 0.3,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        },
        &body,
        "motion_command",
        102.0,
    );
    body.velocity = Velocity::default();
    body.odometry_position_m = [0.42, 0.0, 0.0];
    record_motion_output(&mut stats, Velocity::default(), &body, "commanded_zero", 103.0);
    stats.body = body;

    let adapter = AdapterDiagnostics {
        name: "go2".to_string(),
        protocol: "unitree_sdk2".to_string(),
        target: "dds://eth0/rt/api/sport/request".to_string(),
        control_owner: "none".to_string(),
        control_owner_id: String::new(),
        state_code_available: false,
        state_code: 0,
    };
    let snap = StatusSnapshot {
        dds_topic: "/nav/cmd_vel",
        dds_wire_topic: "rt/nav/cmd_vel",
        domain_id: 0,
        rpc_timeout_ms: 100,
        limits: Limits::default(),
        core_active: false,
        core_counters: Counters::default(),
        core_last_velocity: Velocity::default(),
        stats: &stats,
        adapter: &adapter,
        stamp_s: 1787560707.125,
        boottime_ns: 42_000_000_000,
    };
    let json = format_status_json(&snap);
    assert!(json.contains("\"schema_version\": \"lingtu.driver.status.v2\""));
    assert!(json.contains("\"stamp_s\": 1787560707.125000"));
    assert!(json.contains("\"boottime_ns\": 42000000000"));
    assert!(json.contains("\"last_completed_motion_run\": {\"available\": true"));
    assert!(json.contains("\"duration_s\": 3.000000"));
    assert!(json.contains("\"commanded_distance_m\": 0.900000"));
    assert!(json.contains("\"odometry_displacement_m\": 0.420000"));
    assert!(json.contains("\"odometry_to_command_ratio\": 0.466667"));
    assert!(json.contains("\"end_output_kind\": \"commanded_zero\""));
    assert_eq!(json_escape("a\"b\\c\n\x01中文"), "a\\\"b\\\\c\\n中文");
}

// --- Stair Profile Switch Tests ---

struct MockOnlineProfileBody {
    fsm: String,
    control_free: bool,
    current: String,
    active_mode_id: String,
    available: Vec<String>,
    reject_switch_reason: Option<String>,
    stops: u32,
    switches: Vec<String>,
    refreshes: u32,
}

impl MockOnlineProfileBody {
    fn thunder_online() -> Self {
        Self {
            fsm: "walking".to_string(),
            control_free: false,
            current: "thunder_flat_v1_0_0".to_string(),
            active_mode_id: "flat".to_string(),
            available: vec![
                "thunder_flat_v1_0_0".to_string(),
                "thunder_stairs_v0_0_13".to_string(),
                "flat".to_string(),
                "stairs".to_string(),
            ],
            reject_switch_reason: None,
            stops: 0,
            switches: Vec::new(),
            refreshes: 0,
        }
    }
}

impl ProfileBody for MockOnlineProfileBody {
    fn read_profile(&mut self) -> ProfileState {
        ProfileState {
            supported: true,
            fresh: true,
            grounded: self.fsm == "grounded",
            fsm: self.fsm.clone(),
            requires_grounded: false,
            requires_disabled: false,
            current: self.current.clone(),
            active_mode_id: self.active_mode_id.clone(),
            available: self.available.clone(),
            motors_enabled: Some(true),
            control_free: self.control_free,
            critical_fault: false,
            reason: String::new(),
        }
    }

    fn body_posture(&self) -> Posture {
        Posture::Standing
    }

    fn stop(&mut self) -> BodyResult {
        self.stops += 1;
        self.control_free = true;
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            stop_confirmed: true,
            ..BodyResult::default()
        }
    }

    fn act(&mut self, _: BodyAction) -> BodyResult {
        BodyResult::default()
    }

    fn motor_power(&mut self, _: bool) -> BodyResult {
        BodyResult::default()
    }

    fn switch_profile(&mut self, profile: &str) -> BodyResult {
        self.switches.push(profile.to_string());
        if let Some(reason) = &self.reject_switch_reason {
            let mut r = BodyResult {
                ok: false,
                transport_ok: true,
                accepted: false,
                ..BodyResult::default()
            };
            r.state.reason = reason.clone();
            return r;
        }
        match profile {
            "stairs" | "thunder_stairs_v0_0_13" => {
                self.current = "thunder_stairs_v0_0_13".to_string();
                self.active_mode_id = "stairs".to_string();
            }
            "flat" | "thunder_flat_v1_0_0" => {
                self.current = "thunder_flat_v1_0_0".to_string();
                self.active_mode_id = "flat".to_string();
            }
            other => {
                self.current = other.to_string();
                self.active_mode_id = other.to_string();
            }
        }
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            ..BodyResult::default()
        }
    }

    fn refresh(&mut self) -> BodyResult {
        self.refreshes += 1;
        self.control_free = false;
        let mut r = BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            ..BodyResult::default()
        };
        r.state.connected = true;
        r.state.ready = true;
        r.state.control_assured = true;
        r.state.lease_valid = true;
        r.state.motors_enabled = true;
        r.state.fsm = "standing".to_string();
        r
    }
}

// Verifies flat -> stairs -> flat transitions with entry debounce, walking->standing settle,
// mid-landing restore cancellation hysteresis, and minimum stair dwell before restore.
#[test]
fn profile_switch_hysteresis_and_restore() {
    let mut body = MockOnlineProfileBody::thunder_online();
    let mut sw = ProfileSwitch::new("stairs", "stairs");
    let up = ProfileRequest {
        task_id: "nav-1".to_string(),
        requirement: "stairs_up".to_string(),
    };
    let restore = ProfileRequest {
        task_id: "nav-1".to_string(),
        requirement: "restore".to_string(),
    };

    // 1. Single transient stairs_up glitch expires without stopping or switching.
    let mut t = 1_000 * MS;
    sw.request(&up, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Debouncing);
    assert!(!sw.holds_motion());
    t += 1_700 * MS;
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Idle);
    assert!(body.switches.is_empty());

    // 2. Sustained stairs_up (>= 200 ms) enters Stop, waits for walking->standing, then switches.
    sw.request(&up, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Debouncing);
    t += 200 * MS;
    sw.request(&up, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Stop);
    assert!(sw.holds_motion());
    assert_eq!(sw.previous_profile, "flat");

    // Stop executes; while Brainstem still reports fsm="walking", SwitchProfile must wait.
    t += 50 * MS;
    sw.request(&up, t);
    sw.step(&mut body, t, true);
    assert_eq!(body.stops, 1);
    t += 50 * MS;
    sw.request(&up, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.status().reason, "waiting_for_standing");
    assert!(body.switches.is_empty());

    // Brainstem settles to standing -> SwitchProfile("stairs") -> Confirm -> Ready.
    body.fsm = "standing".to_string();
    t += 50 * MS;
    sw.request(&up, t);
    sw.step(&mut body, t, true);
    assert_eq!(body.switches, vec!["stairs"]);
    assert_eq!(sw.stage, ProfileStage::Confirm);
    t += 50 * MS;
    sw.request(&up, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Ready);
    assert!(!sw.holds_motion());
    assert!(sw.stairs_active);
    assert_eq!(sw.status().phase, "ready");
    assert_eq!(sw.status().active_profile, "thunder_stairs_v0_0_13");
    let stairs_ready_t = t;

    // 3. Switchback mid-landing: brief restore cancelled by stairs_up with zero extra switches.
    t = stairs_ready_t + 500 * MS;
    sw.request(&restore, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Debouncing);
    assert!(!sw.holds_motion());
    t += 400 * MS;
    sw.request(&up, t);
    assert_eq!(sw.stage, ProfileStage::Ready);
    assert_eq!(sw.status().phase, "ready");
    assert_eq!(body.switches, vec!["stairs"]);

    // 4. Restore must respect both min_dwell (2000 ms) and restore_debounce (1000 ms).
    t = stairs_ready_t + 1_200 * MS;
    sw.request(&restore, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Debouncing);
    // At +1800 ms since ready (600 ms restore): still debouncing.
    t = stairs_ready_t + 1_800 * MS;
    sw.request(&restore, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Debouncing);
    // At +2200 ms since ready (1000 ms restore, >= 2000 ms dwell): triggers restore -> flat.
    t = stairs_ready_t + 2_200 * MS;
    sw.request(&restore, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Stop);
    t += 50 * MS;
    sw.request(&restore, t);
    sw.step(&mut body, t, true);
    t += 50 * MS;
    sw.request(&restore, t);
    sw.step(&mut body, t, true);
    assert_eq!(body.switches, vec!["stairs", "flat"]);
    assert_eq!(sw.stage, ProfileStage::Confirm);
    t += 50 * MS;
    sw.request(&restore, t);
    sw.step(&mut body, t, true);
    assert_eq!(sw.stage, ProfileStage::Ready);
    assert!(!sw.holds_motion());
    assert!(!sw.stairs_active);
    assert_eq!(sw.status().active_profile, "thunder_flat_v1_0_0");
}

// Verifies safe fallback (unsupported, zero motion hold) when stair profile is unconfigured,
// missing from Brainstem capabilities, or rejected at runtime.
#[test]
fn profile_switch_unavailable_safe_fallback() {
    let up = ProfileRequest {
        task_id: "nav-fb".to_string(),
        requirement: "stairs_up".to_string(),
    };

    // Case 1: unconfigured robot (e.g. Go2) reports unsupported immediately with zero RPCs.
    let mut uncfg = ProfileSwitch::new("", "");
    let mut body1 = MockOnlineProfileBody::thunder_online();
    uncfg.request(&up, 1_000 * MS);
    uncfg.step(&mut body1, 1_000 * MS, true);
    assert_eq!(uncfg.stage, ProfileStage::Unsupported);
    assert_eq!(uncfg.status().reason, "stair_profile_not_configured");
    assert!(!uncfg.holds_motion());
    assert!(body1.switches.is_empty());

    // Case 2: Brainstem only exposes flat (stairs not installed).
    let mut body2 = MockOnlineProfileBody::thunder_online();
    body2.available = vec!["thunder_flat_v1_0_0".to_string(), "flat".to_string()];
    let mut sw2 = ProfileSwitch::new("stairs", "stairs");
    sw2.request(&up, 1_000 * MS);
    sw2.request(&up, 1_200 * MS);
    sw2.step(&mut body2, 1_200 * MS, true);
    assert_eq!(sw2.stage, ProfileStage::Unsupported);
    assert_eq!(sw2.status().reason, "stair_profile_not_installed");
    assert!(!sw2.holds_motion());
    assert_eq!(sw2.status().active_profile, "thunder_flat_v1_0_0");
    assert!(body2.switches.is_empty());

    // Case 3: Brainstem rejects SwitchProfile("stairs") at runtime with not_found ->
    // falls back safely on flat without latching motion hold.
    let mut body3 = MockOnlineProfileBody::thunder_online();
    body3.fsm = "standing".to_string();
    body3.control_free = true;
    body3.reject_switch_reason = Some("not_found".to_string());
    let mut sw3 = ProfileSwitch::new("stairs", "stairs");
    let mut t = 1_000 * MS;
    sw3.request(&up, t);
    t += 200 * MS;
    sw3.request(&up, t);
    sw3.step(&mut body3, t, true); // Inspect -> Stop
    t += 50 * MS;
    sw3.request(&up, t);
    sw3.step(&mut body3, t, true); // Stop -> Switch -> rejected -> Unsupported
    assert_eq!(sw3.stage, ProfileStage::Unsupported);
    assert_eq!(sw3.status().reason, "stair_profile_unavailable");
    assert!(!sw3.holds_motion());
    assert_eq!(body3.current, "thunder_flat_v1_0_0");
}
