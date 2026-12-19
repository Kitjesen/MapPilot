use std::collections::HashMap;

use crate::common::*;
use crate::config::*;
use crate::core::*;
use crate::freshness::*;
use crate::posture::*;
use crate::profile_switch::*;
use crate::status::*;
use crate::writer_gate::*;

const MS: i64 = 1_000_000;
const SEC: i64 = 1_000_000_000;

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
    assert_eq!(cfg.stairs_up_profile, DEFAULT_DOSO_STAIRS_UP_PROFILE);
    assert_eq!(cfg.stairs_down_profile, DEFAULT_DOSO_STAIRS_DOWN_PROFILE);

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

// --- Profile Switch Tests ---

struct MockProfileRobot {
    posture: Posture,
    observed: ProfileState,
    calls: Vec<&'static str>,
    reject_switch: bool,
    profile_readback: bool,
    power_readback: bool,
    stop_ok: bool,
    tilt_deg: Option<f64>,
}

impl MockProfileRobot {
    fn new() -> Self {
        Self {
            posture: Posture::Standing,
            observed: ProfileState {
                supported: true,
                fresh: true,
                grounded: false,
                requires_grounded: true,
                current: "walk-custom".to_string(),
                active_mode_id: String::new(),
                available: vec!["walk-custom".to_string(), "stairs-v2".to_string()],
                reason: String::new(),
                requires_disabled: true,
                motors_enabled: Some(true),
                control_free: false,
                critical_fault: false,
            },
            calls: Vec::new(),
            reject_switch: false,
            profile_readback: true,
            power_readback: true,
            stop_ok: true,
            tilt_deg: Some(0.0),
        }
    }

    fn set_grounded(&mut self) {
        self.observed.grounded = true;
        self.posture = Posture::Sitting;
    }

    fn set_standing(&mut self) {
        self.observed.grounded = false;
        self.posture = Posture::Standing;
    }
}

impl ProfileBody for MockProfileRobot {
    fn read_profile(&mut self) -> ProfileState {
        self.observed.clone()
    }
    fn body_posture(&self) -> Posture {
        self.posture
    }
    fn stop(&mut self) -> BodyResult {
        self.calls.push("stop");
        self.observed.control_free = true;
        BodyResult {
            ok: self.stop_ok,
            transport_ok: true,
            accepted: self.stop_ok,
            stop_confirmed: self.stop_ok,
            ..BodyResult::default()
        }
    }
    fn act(&mut self, action: BodyAction) -> BodyResult {
        match action {
            BodyAction::Sit => self.calls.push("sit"),
            BodyAction::Stand => self.calls.push("stand"),
            _ => {}
        }
        self.posture = Posture::Transitioning;
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            ..BodyResult::default()
        }
    }
    fn motor_power(&mut self, enabled: bool) -> BodyResult {
        self.calls.push(if enabled { "enable" } else { "disable" });
        if self.power_readback {
            self.observed.motors_enabled = Some(enabled);
        }
        BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            ..BodyResult::default()
        }
    }
    fn switch_profile(&mut self, profile: &str) -> BodyResult {
        self.calls.push("switch");
        if !self.reject_switch && self.profile_readback {
            self.observed.current = profile.to_string();
        }
        BodyResult {
            ok: !self.reject_switch,
            transport_ok: !self.reject_switch,
            accepted: !self.reject_switch,
            error: if self.reject_switch {
                "profile_failure".to_string()
            } else {
                "accepted".to_string()
            },
            ..BodyResult::default()
        }
    }
    fn refresh(&mut self) -> BodyResult {
        let ready = self.posture == Posture::Standing;
        let mut r = BodyResult {
            ok: ready,
            transport_ok: ready,
            accepted: ready,
            ..BodyResult::default()
        };
        r.state.ready = ready;
        r
    }
    fn body_tilt_deg(&self) -> Option<f64> {
        self.tilt_deg
    }
}

#[test]
fn profile_switch_full_sequence() {
    let mut robot = MockProfileRobot::new();
    let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
    let mut now = 10 * SEC;
    let tick = |ps: &mut ProfileSwitch, robot: &mut MockProfileRobot, now: &mut i64, req: &str| {
        *now += 200 * MS;
        ps.request(
            &ProfileRequest {
                task_id: "task".to_string(),
                requirement: req.to_string(),
            },
            *now,
        );
        ps.step(robot, *now, true);
    };

    tick(&mut ps, &mut robot, &mut now, "stairs_up");
    assert_eq!(robot.calls, vec!["stop", "sit"]);
    robot.set_grounded();
    tick(&mut ps, &mut robot, &mut now, "stairs_up");
    tick(&mut ps, &mut robot, &mut now, "stairs_up");
    tick(&mut ps, &mut robot, &mut now, "stairs_up");
    tick(&mut ps, &mut robot, &mut now, "stairs_up");
    robot.set_standing();
    tick(&mut ps, &mut robot, &mut now, "stairs_up");
    assert_eq!(ps.status().phase, "ready");
    assert!(!ps.holds_motion());
    assert_eq!(
        robot.calls,
        vec!["stop", "sit", "disable", "switch", "enable", "stand"]
    );
}

#[test]
fn profile_switch_initial_disabled() {
    let mut robot = MockProfileRobot::new();
    robot.set_grounded();
    robot.observed.control_free = true;
    robot.observed.motors_enabled = Some(false);
    let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
    let now = 10 * SEC;
    let req = ProfileRequest {
        task_id: "task".to_string(),
        requirement: "stairs_up".to_string(),
    };
    ps.request(&req, now);
    ps.step(&mut robot, now, true);
    ps.request(&req, now + 200 * MS);
    ps.step(&mut robot, now + 200 * MS, true);
    assert!(ps.holds_motion() && ps.needs_command());
    assert_eq!(ps.status().phase, "waiting");
    assert_eq!(ps.status().reason, "motors_initially_disabled");
}

// Steep slope (>12 deg) or missing tilt aborts grounded/disabled profile switches cleanly before
// mutating motion state, while <=12 deg and non-grounding switches proceed normally.
#[test]
fn profile_switch_slope_gate() {
    let req = ProfileRequest {
        task_id: "slope-1".to_string(),
        requirement: "stairs_up".to_string(),
    };
    let now = 10 * SEC;

    // Missing or non-finite tilt fails closed before mutating motion state.
    for missing_tilt in [None, Some(f64::NAN)] {
        let mut robot = MockProfileRobot::new();
        robot.tilt_deg = missing_tilt;
        let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
        ps.request(&req, now);
        ps.step(&mut robot, now, true);
        assert_eq!(ps.stage, ProfileStage::Failed);
        assert_eq!(ps.status().phase, "failed");
        assert_eq!(ps.status().reason, "profile_switch_tilt_unknown");
        assert!(!ps.motion_changed);
        assert!(!ps.holds_motion());
        assert!(robot.calls.is_empty());
    }

    // Grounded/disabled switch on 15 deg slope aborts immediately without cutting motors.
    for zero_cmd in [true, false] {
        let mut robot = MockProfileRobot::new();
        robot.tilt_deg = Some(15.0);
        let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
        ps.request(&req, now);
        ps.step(&mut robot, now, zero_cmd);
        assert_eq!(ps.stage, ProfileStage::Failed);
        assert_eq!(ps.status().phase, "failed");
        assert_eq!(ps.status().reason, "profile_switch_slope_exceeded");
        assert!(!ps.motion_changed);
        assert!(!ps.holds_motion());
        assert!(robot.calls.is_empty());
    }

    // Disable-only switch on 13 deg slope also aborts before mutating motion state.
    let mut disable_only = MockProfileRobot::new();
    disable_only.observed.requires_grounded = false;
    disable_only.observed.requires_disabled = true;
    disable_only.tilt_deg = Some(13.0);
    let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
    ps.request(&req, now);
    ps.step(&mut disable_only, now, true);
    assert_eq!(ps.status().reason, "profile_switch_slope_exceeded");
    assert!(!ps.holds_motion());
    assert!(disable_only.calls.is_empty());

    // Boundary 12.0 deg allows grounded switch to proceed.
    let mut flat = MockProfileRobot::new();
    flat.tilt_deg = Some(12.0);
    let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
    ps.request(&req, now);
    ps.step(&mut flat, now, true);
    assert_eq!(flat.calls, vec!["stop", "sit"]);
    assert!(ps.holds_motion());

    // Non-grounding/non-disabling switch proceeds on steep slope or missing tilt.
    for hot_tilt in [Some(20.0), None] {
        let mut hot_swap = MockProfileRobot::new();
        hot_swap.observed.requires_grounded = false;
        hot_swap.observed.requires_disabled = false;
        hot_swap.tilt_deg = hot_tilt;
        let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
        ps.request(&req, now);
        ps.step(&mut hot_swap, now, true);
        assert_eq!(hot_swap.calls, vec!["stop", "switch"]);
        ps.request(&req, now + 200 * MS);
        ps.step(&mut hot_swap, now + 200 * MS, true);
        assert_eq!(ps.status().phase, "ready");
        assert!(!ps.holds_motion());
    }
}

// Tilt rising (>12 deg) or becoming unknown after Stop aborts before Sit or Disable while
// preserving the motion_changed safety lock.
#[test]
fn profile_switch_mid_tilt() {
    let req = ProfileRequest {
        task_id: "mid-1".to_string(),
        requirement: "stairs_up".to_string(),
    };
    let now = 10 * SEC;

    // 1) Tilt exceeds 12 deg after Stop while waiting for zero command -> aborts before Sit.
    let mut robot = MockProfileRobot::new();
    let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
    ps.request(&req, now);
    ps.step(&mut robot, now, false);
    assert_eq!(robot.calls, vec!["stop"]);
    assert!(ps.motion_changed);
    robot.tilt_deg = Some(15.0);
    ps.request(&req, now + 1100 * MS);
    ps.step(&mut robot, now + 1100 * MS, true);
    assert_eq!(ps.stage, ProfileStage::Failed);
    assert_eq!(ps.status().reason, "profile_switch_slope_exceeded");
    assert_eq!(robot.calls, vec!["stop"]);
    assert!(ps.motion_changed && ps.holds_motion() && ps.needs_command());

    // 2) Tilt lost in Ground stage before Sit is sent -> aborts before Sit with lock kept.
    let mut robot = MockProfileRobot::new();
    robot.posture = Posture::Transitioning;
    let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
    ps.request(&req, now);
    ps.step(&mut robot, now, true);
    assert_eq!(ps.stage, ProfileStage::Ground);
    assert_eq!(robot.calls, vec!["stop"]);
    robot.posture = Posture::Standing;
    robot.tilt_deg = None;
    ps.request(&req, now + 200 * MS);
    ps.step(&mut robot, now + 200 * MS, true);
    assert_eq!(ps.stage, ProfileStage::Failed);
    assert_eq!(ps.status().reason, "profile_switch_tilt_unknown");
    assert_eq!(robot.calls, vec!["stop"]);
    assert!(ps.motion_changed && ps.holds_motion());

    // 3) Tilt exceeds 12 deg or disappears after Sit -> aborts before Disable (motor_power(false)).
    for (tilt, expected_reason) in [
        (Some(14.0), "profile_switch_slope_exceeded"),
        (None, "profile_switch_tilt_unknown"),
    ] {
        let mut robot = MockProfileRobot::new();
        let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
        ps.request(&req, now);
        ps.step(&mut robot, now, true);
        assert_eq!(robot.calls, vec!["stop", "sit"]);
        robot.set_grounded();
        robot.tilt_deg = tilt;
        ps.request(&req, now + 200 * MS);
        ps.step(&mut robot, now + 200 * MS, true);
        assert_eq!(ps.stage, ProfileStage::Failed);
        assert_eq!(ps.status().reason, expected_reason);
        assert_eq!(robot.calls, vec!["stop", "sit"]);
        assert!(ps.motion_changed && ps.holds_motion() && ps.needs_command());
    }
}

// Mid-switch replacement during an active mutated stage must be rejected so motion_changed
// stays locked and a subsequent IMU loss aborts before Disable.
#[test]
fn profile_switch_no_mid_replace() {
    let mut robot = MockProfileRobot::new();
    let mut ps = ProfileSwitch::new("stairs-v2", "stairs-v2");
    let mut now = 10 * SEC;
    let req_a = ProfileRequest {
        task_id: "task-a".to_string(),
        requirement: "stairs_up".to_string(),
    };
    let req_b = ProfileRequest {
        task_id: "task-b".to_string(),
        requirement: "stairs_up".to_string(),
    };
    let req_restore = ProfileRequest {
        task_id: "task-a".to_string(),
        requirement: "restore".to_string(),
    };

    // Task A enters Ground and mutates motion state (stop + sit).
    ps.request(&req_a, now);
    ps.step(&mut robot, now, true);
    assert_eq!(ps.stage, ProfileStage::Ground);
    assert_eq!(robot.calls, vec!["stop", "sit"]);
    assert!(ps.motion_changed && ps.holds_motion());

    // Competing requests (different task or different requirement) are ignored mid-switch.
    now += 100 * MS;
    ps.request(&req_b, now);
    ps.request(&req_restore, now);
    assert_eq!(ps.status().task_id, "task-a");
    assert_eq!(ps.status().requirement, "stairs_up");
    assert_eq!(ps.stage, ProfileStage::Ground);
    assert!(ps.motion_changed && ps.holds_motion());
    assert_eq!(ps.last_request_ns, 10 * SEC);

    // Same-request heartbeat still advances Task A; IMU loss aborts before Disable with lock intact.
    robot.set_grounded();
    robot.tilt_deg = None;
    now += 100 * MS;
    ps.request(&req_a, now);
    ps.step(&mut robot, now, true);
    assert_eq!(ps.stage, ProfileStage::Failed);
    assert_eq!(ps.status().reason, "profile_switch_tilt_unknown");
    assert_eq!(robot.calls, vec!["stop", "sit"]);
    assert!(ps.motion_changed && ps.holds_motion() && ps.needs_command());

    // Explicit recovery clears the lock so a subsequent request can proceed.
    ps.reset_blocked();
    assert!(!ps.holds_motion());
    robot.tilt_deg = Some(0.0);
    now += 200 * MS;
    ps.request(&req_b, now);
    assert_eq!(ps.status().task_id, "task-b");
    assert_eq!(ps.stage, ProfileStage::Inspect);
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
        }
    }
}

impl PostureBody for MockPostureBody {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            stand: true,
            sit: true,
            recover: false,
            damp: false,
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
