use std::collections::HashMap;

use crate::common::*;
use crate::config::*;
use crate::core::*;
use crate::freshness::*;
use crate::posture::*;
use crate::status::*;
use crate::writer_gate::*;

const MS: i64 = 1_000_000;

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-9,
        "expected {expected}, got {actual}"
    );
}

// --- Writer Gate Tests ---

#[test]
fn writer_gate_transitions() {
    let mut gate = CmdVelWriterGate::new();

    let d0 = gate.update(0);
    assert!(d0.ready && !d0.requires_stop && d0.reason == WriterReason::Missing);
    assert_eq!(d0.reason.name(), "missing_cmd_vel_writer");

    let d1 = gate.update(1);
    assert!(d1.ready && !d1.requires_stop && d1.reason == WriterReason::Single);
    assert_eq!(d1.reason.name(), "single_cmd_vel_writer");

    let d2 = gate.update(2);
    assert!(!d2.ready && d2.requires_stop && d2.reason == WriterReason::Ambiguous);
    assert_eq!(d2.reason.name(), "ambiguous_cmd_vel_writers");

    let d3 = gate.update(1);
    assert!(d3.ready && !d3.requires_stop);

    let d4 = gate.update(0);
    assert!(d4.ready && !d4.requires_stop);

    gate.reset();
    assert!(!gate.ready());
}

// --- Command Freshness Gate Tests ---

#[test]
fn freshness_same_host_rules() {
    let mut gate = CommandFreshnessGate::new(200 * MS, "host-boot", false).unwrap();

    let ok = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "host-boot",
        producer_boot_id: "producer-a",
        source_boottime_ns: 1000 * MS,
        receive_boottime_ns: 1050 * MS,
    });
    assert!(ok.accepted && ok.reason == CommandFreshnessReason::Accepted);

    let boot = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "other-host",
        producer_boot_id: "producer-a",
        source_boottime_ns: 1000 * MS,
        receive_boottime_ns: 1050 * MS,
    });
    assert!(!boot.accepted && boot.reason == CommandFreshnessReason::BootMismatch);

    let missing = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "host-boot",
        producer_boot_id: "",
        source_boottime_ns: 1000 * MS,
        receive_boottime_ns: 1050 * MS,
    });
    assert!(!missing.accepted && missing.reason == CommandFreshnessReason::ProducerBootMissing);

    let future = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "host-boot",
        producer_boot_id: "producer-a",
        source_boottime_ns: 1100 * MS,
        receive_boottime_ns: 1099 * MS,
    });
    assert!(!future.accepted && future.reason == CommandFreshnessReason::Future);

    let expired = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "host-boot",
        producer_boot_id: "producer-a",
        source_boottime_ns: 1000 * MS,
        receive_boottime_ns: 1200 * MS,
    });
    assert!(!expired.accepted && expired.reason == CommandFreshnessReason::Expired);

    assert!(CommandFreshnessGate::new(0, "host", false).is_err());
    assert!(CommandFreshnessGate::new(100 * MS, "", false).is_err());
}

#[test]
fn freshness_cross_board_offset() {
    let mut gate = CommandFreshnessGate::new(200 * MS, "*", true).unwrap();

    let d1 = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "board-b-boot",
        producer_boot_id: "producer-b",
        source_boottime_ns: 500_000 * MS,
        receive_boottime_ns: 20_010 * MS,
    });
    assert!(d1.accepted);

    let d2 = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "board-b-boot",
        producer_boot_id: "producer-b",
        source_boottime_ns: 500_020 * MS,
        receive_boottime_ns: 20_022 * MS,
    });
    assert!(d2.accepted);

    let d3 = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "board-b-boot",
        producer_boot_id: "producer-b",
        source_boottime_ns: 500_040 * MS,
        receive_boottime_ns: 20_260 * MS,
    });
    assert!(!d3.accepted && d3.reason == CommandFreshnessReason::Expired);

    let d4 = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "board-b-boot",
        producer_boot_id: "producer-b",
        source_boottime_ns: 500_010 * MS,
        receive_boottime_ns: 20_040 * MS,
    });
    assert!(!d4.accepted && d4.reason == CommandFreshnessReason::Expired);

    let d5 = gate.evaluate(&CommandFreshnessInput {
        host_boot_id: "board-b-boot",
        producer_boot_id: "producer-b",
        source_boottime_ns: 500_200 * MS,
        receive_boottime_ns: 20_100 * MS,
    });
    assert!(!d5.accepted && d5.reason == CommandFreshnessReason::Future);
}

// --- Motion Safety Core Tests ---

#[test]
fn core_physical_limits_and_frames() {
    let mut core = MotionCore::with_legacy_boot(Limits {
        max_linear_mps: 0.5,
        max_angular_rps: 2.0,
        command_timeout_ns: 200 * MS,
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
    let mut core = MotionCore::with_legacy_boot(Limits::default()).unwrap();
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
fn core_watchdog_and_transport_delay() {
    let mut core = MotionCore::new(Limits::default(), "host-boot").unwrap();
    let res = core.accept_fresh(
        &CommandFreshnessInput {
            host_boot_id: "host-boot",
            producer_boot_id: "producer-a",
            source_boottime_ns: 1000 * MS,
            receive_boottime_ns: 1190 * MS,
        },
        "body",
        0.3,
        0.0,
        0.0,
        1190 * MS,
    );
    assert!(res.freshness.accepted && res.action.is_some());
    assert!(core.poll(1199 * MS).is_none());
    let stop = core.poll(1200 * MS).unwrap();
    assert_eq!(stop.reason, ActionReason::Watchdog);
    assert!(core.poll(1400 * MS).is_none());
    assert_eq!(core.counters().watchdog_stops, 1);
}

#[test]
fn core_latest_replaces_pending() {
    let mut core = MotionCore::with_legacy_boot(Limits::default()).unwrap();
    core.accept("body", 0.1, 0.0, 0.0, 500 * MS);
    core.accept("body", 0.3, 0.2, 0.0, 500 * MS);
    let latest = core.take(500 * MS).unwrap();
    close(latest.velocity.vx_mps, 0.3);
    close(latest.velocity.vy_mps, 0.2);
    assert!(core.take(500 * MS).is_none());
    let exp = core.take(700 * MS).unwrap();
    assert_eq!(exp.reason, ActionReason::Watchdog);
    assert!(core.take(700 * MS).is_none());

    assert!(MotionCore::with_legacy_boot(Limits {
        max_linear_mps: 0.0,
        max_angular_rps: 1.0,
        command_timeout_ns: 200 * MS,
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
    assert!(cfg.stairs_up_profile.is_empty());
    assert!(cfg.stairs_down_profile.is_empty());

    let custom_stairs = load_config(
        |k| local.get(k).cloned(),
        &[
            "--stairs-up-profile",
            "stairs_cts_v39",
            "--stairs-down-profile",
            "stairs_down_v2",
        ],
    )
    .unwrap();
    assert_eq!(custom_stairs.stairs_up_profile, "stairs_cts_v39");
    assert_eq!(custom_stairs.stairs_down_profile, "stairs_down_v2");

    assert!(load_config(|k| local.get(k).cloned(), &["--poll-hz", "9"]).is_err());

    let go2_ok = env_map(&[
        ("LINGTU_DRIVER_BACKEND", "go2"),
        ("LINGTU_DRIVER_NETWORK_INTERFACE", "eth0"),
        ("LINGTU_DRIVER_TILT_LIMIT_DEG", "25"),
    ]);
    let gcfg = load_config(|k| go2_ok.get(k).cloned(), &[]).unwrap();
    close(gcfg.tilt_limit_deg, 25.0);

    for bad_tilt in ["0", "90", "nan"] {
        let m = env_map(&[
            ("LINGTU_DRIVER_BACKEND", "go2"),
            ("LINGTU_DRIVER_NETWORK_INTERFACE", "eth0"),
            ("LINGTU_DRIVER_TILT_LIMIT_DEG", bad_tilt),
        ]);
        assert!(load_config(|k| m.get(k).cloned(), &[]).is_err());
    }

    let help = load_config(|k| empty.get(k).cloned(), &["--help"]).unwrap();
    assert!(help.help);
}

// LINGTU_DRIVER_PITCH_TILT_LIMIT_DEG parses independently of tilt_limit_deg and validates (0, 90).
#[test]
fn config_pitch_tilt_limit() {
    let env_map = |pairs: &[(&str, &str)]| -> HashMap<String, String> {
        pairs
            .iter()
            .map(|(k, v)| ((*k).to_string(), (*v).to_string()))
            .collect()
    };

    let default_go2 = env_map(&[
        ("LINGTU_DRIVER_BACKEND", "go2"),
        ("LINGTU_DRIVER_NETWORK_INTERFACE", "eth0"),
        ("LINGTU_DRIVER_PITCH_TILT_LIMIT_DEG", ""),
    ]);
    let cfg = load_config(|k| default_go2.get(k).cloned(), &[]).unwrap();
    close(cfg.tilt_limit_deg, 30.0);
    assert_eq!(cfg.pitch_tilt_limit_deg, None);

    let custom_go2 = env_map(&[
        ("LINGTU_DRIVER_BACKEND", "go2"),
        ("LINGTU_DRIVER_NETWORK_INTERFACE", "eth0"),
        ("LINGTU_DRIVER_TILT_LIMIT_DEG", "28"),
        ("LINGTU_DRIVER_PITCH_TILT_LIMIT_DEG", "52.5"),
    ]);
    let cfg = load_config(|k| custom_go2.get(k).cloned(), &[]).unwrap();
    close(cfg.tilt_limit_deg, 28.0);
    close(cfg.pitch_tilt_limit_deg.unwrap(), 52.5);

    for bad in ["0", "-5", "90", "95", "nan", "inf", "abc"] {
        let m = env_map(&[
            ("LINGTU_DRIVER_BACKEND", "go2"),
            ("LINGTU_DRIVER_NETWORK_INTERFACE", "eth0"),
            ("LINGTU_DRIVER_PITCH_TILT_LIMIT_DEG", bad),
        ]);
        assert!(
            load_config(|k| m.get(k).cloned(), &[]).is_err(),
            "expected error for pitch limit '{bad}'"
        );
    }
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
    let reply = ctrl.request(&req, &mut body, "", false, false);
    assert!(reply.ack.final_result && reply.ack.accepted);
    assert_eq!(body.actions, 1);
    assert!(ctrl.holds_motion());

    ctrl.observe_body(&BodyState {
        fresh: true,
        observed_at_ns: 900 * MS,
        posture: Posture::Standing,
        ..BodyState::default()
    });
    assert!(ctrl.holds_motion());

    ctrl.observe_body(&BodyState {
        fresh: true,
        observed_at_ns: 1100 * MS,
        posture: Posture::Standing,
        ..BodyState::default()
    });
    assert!(!ctrl.holds_motion());

    let replay = ctrl.request(&req, &mut body, "", false, false);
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
    let reply = ctrl.request(&req, &mut body, "", false, false);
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

// Accepted CMD_DAMP clears posture hold after observing damping/disabled and then
// physical recovery to standing with motors enabled.
#[test]
fn posture_damp_remote_stand_recovers() {
    let mut body = MockPostureBody::new();
    body.damp = true;
    let mut ctrl = PostureControl::new();
    let req = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "sdk".to_string(),
        request_id: "damp-1".to_string(),
        action: CMD_DAMP,
        phase: 0,
        profile_name: String::new(),
        external_session_id: String::new(),
    };
    let reply = ctrl.request(&req, &mut body, "", false, false);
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
    assert!(ctrl.holds_motion() && ctrl.saw_non_standing);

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
