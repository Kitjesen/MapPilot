#![forbid(unsafe_code)]

//! Loop safety scenarios (ported from `tests/drivers/real/motion/test_loop.cpp`)
//! and in-process mock Tonic gRPC tests for `DosoBody`.

use std::future::Future;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll};
use std::thread;
use std::time::{Duration, Instant};

use tokio::net::TcpListener;
use tokio::runtime::Builder as RtBuilder;
use tokio::sync::oneshot;
use tokio_stream::wrappers::{ReceiverStream, TcpListenerStream};
use tokio_stream::StreamExt;
use tonic::body::Body as TonicBody;
use tonic::server::{NamedService, ServerStreamingService, StreamingService, UnaryService};
use tonic::transport::Server;
use tonic::{Request, Response, Status, Streaming};
use tonic_prost::ProstCodec;
use tower_service::Service;

type BoxFuture<T, E> = Pin<Box<dyn Future<Output = Result<T, E>> + Send + 'static>>;
type BoxStream<T> = Pin<Box<dyn tokio_stream::Stream<Item = Result<T, Status>> + Send + 'static>>;

use crate::common::{
    AdapterDiagnostics, BodyAction, BodyResult, BodyState, Capabilities, ControlState,
    ExternalState, HealthState, Posture, Velocity, CMD_DAMP, CMD_DISABLE_MOTORS,
    CMD_ENABLE_MOTORS, CMD_SIT, CMD_STAND, CMD_SWITCH_PROFILE, K_DRIVER_MOTION_PRINCIPAL,
};
use crate::config::DriverConfig;
use crate::core::Limits;
use crate::posture::{PostureAck, PostureControl, PostureRequest};
use crate::profile_switch::{ProfileRequest, ProfileStatus};
use crate::runtime::body::{
    steady_now_ns, wall_epoch_s, Body, BodyBridge, ExternalFrame, ExternalJointTarget, JointState,
};
use crate::runtime::bus::{DriverBus, ExternalRead, ReadResult, TwistSample};
use crate::runtime::doso::{estimate_battery_soc_pct, quaternion_to_roll_pitch_deg, DosoBody};
use crate::runtime::go2::{
    Go2Body, Go2LowSample, Go2SportSample, Go2Telemetry, Go2Transport, GO2_JOINT_NAMES,
    GO2_RPC_TIMEOUT,
};
use crate::runtime::proto::{
    AcquireControlRequest, BodyHeightStatus, CmsState, CommandAck, ControlLease,
    ControlLeaseRequest, ControlStatus, Empty, ExternalEnterRequest, ExternalFrameMsg,
    ExternalSession, ExternalStatus, Imu as ProtoImu, MotorState, MotorStatusResponse,
    ProfileInfo, ProfileRequest as ProtoProfileRequest, Quaternion as ProtoQuaternion,
    RobotModeCapability, Voltage, WalkRequest, CMS_STATE_DAMPING, CMS_STATE_GROUNDED,
    CMS_STATE_STANDING, CONTROL_OWNER_GRPC, CONTROL_OWNER_NONE, CONTROL_OWNER_YUNZHUO,
    REJECT_NONE, REJECT_PREEMPTED,
};
use crate::runtime::runner::run_driver_loop;

// ============================================================================
// Part 1: 12 loop safety scenarios (matching tests/drivers/real/motion/test_loop.cpp)
// ============================================================================

struct LoopShared {
    scenario: &'static str,
    host: String,
    running: Arc<AtomicBool>,
    pending: Option<TwistSample>,
    sent: Vec<Velocity>,
    zero_outputs: Vec<bool>,
    control_states: Vec<ControlState>,
    stop_calls: u32,
    inspect_calls: u32,
    refresh_calls: u32,
    reads: u32,
    remote_preempted: bool,
    simulated_lease: bool,
}

impl LoopShared {
    fn new(scenario: &'static str) -> Self {
        let initial_vx = if matches!(
            scenario,
            "replace" | "stale" | "rejection" | "lease_idle" | "lease_orphan"
        ) {
            0.0
        } else {
            0.1
        };
        let host = "test-host".to_string();
        let pending = Some(make_sample(scenario, &host, initial_vx));
        Self {
            scenario,
            host,
            running: Arc::new(AtomicBool::new(true)),
            pending,
            sent: Vec::new(),
            zero_outputs: Vec::new(),
            control_states: Vec::new(),
            stop_calls: 0,
            inspect_calls: 0,
            refresh_calls: 0,
            reads: 0,
            remote_preempted: false,
            simulated_lease: false,
        }
    }
}

fn make_sample(scenario: &str, host: &str, vx: f64) -> TwistSample {
    let now_ns = steady_now_ns();
    let mut source_ns = now_ns as u64;
    if scenario == "clock" {
        source_ns = source_ns.saturating_add(9_000_000_000);
    }
    TwistSample {
        host_boot_id: host.to_string(),
        producer_boot_id: "nav".to_string(),
        source_boottime_ns: source_ns,
        receive_boottime_ns: source_ns,
        received_at_ns: now_ns,
        vx,
        vy: 0.0,
        wz: 0.0,
    }
}

struct MockLoopBody {
    shared: Arc<Mutex<LoopShared>>,
}

impl Body for MockLoopBody {
    fn inspect_control(&mut self) -> BodyResult {
        let mut s = self.shared.lock().unwrap();
        s.inspect_calls += 1;
        if s.scenario == "lease_orphan" {
            let orphaned = s.inspect_calls <= 2;
            let mut r = BodyResult {
                ok: true,
                transport_ok: true,
                accepted: false,
                ..BodyResult::default()
            };
            r.state.connected = true;
            r.state.motors_enabled = true;
            r.state.fsm = "standing".to_string();
            r.state.owner = if orphaned {
                "grpc".to_string()
            } else {
                "none".to_string()
            };
            r.state.owner_id = if orphaned {
                K_DRIVER_MOTION_PRINCIPAL.to_string()
            } else {
                String::new()
            };
            r.state.lease_valid = orphaned;
            r.state.control_assured = false;
            r.state.ready = false;
            return r;
        }
        let lease = s.simulated_lease && !s.remote_preempted;
        let mut r = BodyResult {
            ok: true,
            transport_ok: true,
            accepted: false,
            ..BodyResult::default()
        };
        r.state.connected = true;
        r.state.motors_enabled = true;
        r.state.fsm = "standing".to_string();
        r.state.owner = if s.remote_preempted {
            "yunzhuo".to_string()
        } else if s.simulated_lease {
            "grpc".to_string()
        } else {
            "none".to_string()
        };
        r.state.lease_valid = lease;
        r.state.control_assured = lease;
        r.state.ready = lease;
        r
    }

    fn refresh(&mut self) -> BodyResult {
        let (scenario, sleep_ms) = {
            let mut s = self.shared.lock().unwrap();
            s.refresh_calls += 1;
            let sc = s.scenario;
            let sleep_ms = if sc == "latest" {
                let h = s.host.clone();
                s.pending = Some(make_sample(sc, &h, 0.2));
                s.pending = Some(make_sample(sc, &h, 0.0));
                30
            } else if sc == "replace" || sc == "stale" {
                let h = s.host.clone();
                let mut samp = make_sample(sc, &h, 0.2);
                if sc == "stale" {
                    samp.source_boottime_ns = samp.source_boottime_ns.max(1_000_000_000);
                    samp.receive_boottime_ns = samp.source_boottime_ns.saturating_add(3_000_000_000);
                }
                s.pending = Some(samp);
                30
            } else if !matches!(
                sc,
                "rejection"
                    | "unready"
                    | "recovery"
                    | "writer_missing"
                    | "writer_ambiguous"
                    | "lease_idle"
                    | "lease_preempt"
                    | "lease_release"
                    | "lease_continuous"
                    | "lease_expired"
                    | "lease_superseded"
                    | "continuous"
            ) {
                220
            } else {
                0
            };
            (sc, sleep_ms)
        };
        if sleep_ms > 0 {
            thread::sleep(Duration::from_millis(sleep_ms));
        }

        let mut s = self.shared.lock().unwrap();
        if matches!(scenario, "lease_expired" | "lease_superseded") {
            let host = s.host.clone();
            drop(s);
            if scenario == "lease_expired" {
                thread::sleep(Duration::from_millis(240));
            } else {
                let mut guard = self.shared.lock().unwrap();
                guard.pending = Some(make_sample(scenario, &host, 0.0));
            }
            s = self.shared.lock().unwrap();
        }
        let mut r = BodyResult::default();
        if matches!(
            scenario,
            "lease_preempt"
                | "lease_release"
                | "lease_continuous"
                | "lease_expired"
                | "lease_superseded"
        ) {
            s.simulated_lease = !s.remote_preempted;
            r.transport_ok = true;
            r.state.connected = true;
            r.ok = s.simulated_lease;
            r.accepted = s.simulated_lease;
            r.state.motors_enabled = true;
            r.state.fsm = "standing".to_string();
            r.state.lease_valid = s.simulated_lease;
            r.state.control_assured = s.simulated_lease;
            r.state.ready = s.simulated_lease;
            r.state.owner = if s.remote_preempted {
                "yunzhuo".to_string()
            } else {
                "grpc".to_string()
            };
            return r;
        }
        r.ok = scenario != "unready";
        r.accepted = true;
        r.transport_ok = true;
        r.state.ready = scenario != "unready";
        r.state.connected = true;
        r.state.control_assured = true;
        r.state.motors_enabled = true;
        r
    }

    fn move_vel(&mut self, vel: Velocity) -> BodyResult {
        let scenario = {
            let mut s = self.shared.lock().unwrap();
            s.sent.push(vel);
            if s.scenario == "lease_preempt" {
                s.remote_preempted = true;
                s.simulated_lease = false;
                let mut r = BodyResult {
                    ok: false,
                    transport_ok: true,
                    accepted: false,
                    ..BodyResult::default()
                };
                r.state.connected = true;
                r.state.motors_enabled = true;
                r.state.owner = "yunzhuo".to_string();
                r.state.reason = "preempted".to_string();
                return r;
            }
            if matches!(s.scenario, "lease_release" | "lease_continuous") {
                let mut r = BodyResult {
                    ok: true,
                    transport_ok: true,
                    accepted: true,
                    ..BodyResult::default()
                };
                r.state.connected = true;
                r.state.lease_valid = true;
                r.state.control_assured = true;
                r.state.ready = true;
                r.state.motors_enabled = true;
                r.state.fsm = "standing".to_string();
                r.state.owner = "grpc".to_string();
                return r;
            }
            s.scenario
        };

        if scenario == "rejection" {
            thread::sleep(Duration::from_millis(100));
        }

        let mut s = self.shared.lock().unwrap();
        let target_sends = if scenario == "recovery" {
            3
        } else if scenario == "continuous" {
            12
        } else {
            1
        };
        if s.sent.len() == target_sends {
            s.running.store(false, Ordering::SeqCst);
        }
        let mut r = BodyResult {
            transport_ok: true,
            ..BodyResult::default()
        };
        r.state.connected = true;
        let ok = scenario != "rejection";
        r.ok = ok;
        r.accepted = ok;
        r.state.ready = ok;
        r.state.control_assured = ok;
        if scenario == "rejection" {
            r.state.reason = "vendor_rejected".to_string();
        }
        if scenario == "recovery" && s.sent.len() == 1 {
            r.ok = false;
            r.accepted = false;
            r.state.reason = "vendor_rejected".to_string();
        }
        if scenario == "recovery" && s.sent.len() == 2 {
            let h = s.host.clone();
            s.pending = Some(make_sample(scenario, &h, 0.2));
        }
        r.state.motors_enabled = true;
        r
    }

    fn stop(&mut self) -> BodyResult {
        let mut s = self.shared.lock().unwrap();
        s.stop_calls += 1;
        s.simulated_lease = false;
        let mut r = BodyResult {
            ok: true,
            transport_ok: true,
            accepted: true,
            stop_confirmed: true,
            ..BodyResult::default()
        };
        r.state.connected = true;
        r.state.owner = "none".to_string();
        r
    }

    fn act(&mut self, _action: BodyAction) -> BodyResult {
        BodyResult::default()
    }

    fn capabilities(&self) -> Capabilities {
        let sc = self.shared.lock().unwrap().scenario;
        Capabilities {
            control_lease: matches!(
                sc,
                "lease_idle"
                    | "lease_orphan"
                    | "lease_preempt"
                    | "lease_release"
                    | "lease_continuous"
                    | "lease_expired"
                    | "lease_superseded"
            ),
            ..Capabilities::default()
        }
    }

    fn state(&self) -> BodyState {
        BodyState::default()
    }

    fn health(&self) -> HealthState {
        HealthState::default()
    }

    fn diagnostics(&self) -> AdapterDiagnostics {
        AdapterDiagnostics::default()
    }
}

struct MockLoopBus {
    shared: Arc<Mutex<LoopShared>>,
    host: String,
    writer_missing_ticks: u32,
}

impl DriverBus for MockLoopBus {
    fn host_boot_id(&self) -> &str {
        &self.host
    }

    fn matched_cmd_writers(&self) -> u32 {
        let s = self.shared.lock().unwrap();
        if s.scenario == "writer_missing" {
            0
        } else if s.scenario == "writer_ambiguous" {
            2
        } else {
            1
        }
    }

    fn take_latest(&mut self) -> ReadResult {
        let mut s = self.shared.lock().unwrap();
        s.reads += 1;
        let sc = s.scenario;
        if sc == "lease_idle" {
            if s.reads >= 5 {
                s.running.store(false, Ordering::SeqCst);
            }
            return ReadResult {
                latest: Some(make_sample(sc, &s.host, 0.0)),
                valid_samples: 1,
            };
        }
        if sc == "lease_orphan" {
            if (s.inspect_calls >= 3 && s.zero_outputs.last() == Some(&true)) || s.reads >= 60 {
                s.running.store(false, Ordering::SeqCst);
            }
            return ReadResult {
                latest: Some(make_sample(sc, &s.host, 0.0)),
                valid_samples: 1,
            };
        }
        if sc == "lease_preempt" {
            if s.reads >= 18 {
                s.running.store(false, Ordering::SeqCst);
            }
            return ReadResult {
                latest: Some(make_sample(sc, &s.host, 0.2)),
                valid_samples: 1,
            };
        }
        if sc == "lease_release" {
            if s.reads >= 35 {
                s.running.store(false, Ordering::SeqCst);
            }
            let vx = if s.reads <= 2 { 0.2 } else { 0.0 };
            return ReadResult {
                latest: Some(make_sample(sc, &s.host, vx)),
                valid_samples: 1,
            };
        }
        if sc == "lease_continuous" {
            if s.sent.len() >= 12 || s.reads >= 40 {
                s.running.store(false, Ordering::SeqCst);
            }
            return ReadResult {
                latest: Some(make_sample(sc, &s.host, 0.5)),
                valid_samples: 1,
            };
        }
        if sc == "continuous" {
            if s.reads >= 40 {
                s.running.store(false, Ordering::SeqCst);
            }
            return ReadResult {
                latest: Some(make_sample(sc, &s.host, 0.5)),
                valid_samples: 1,
            };
        }
        if matches!(sc, "lease_expired" | "lease_superseded") {
            let latest = s.pending.take();
            if s.sent.len() >= 1 {
                s.running.store(false, Ordering::SeqCst);
            }
            return ReadResult {
                valid_samples: u64::from(latest.is_some()),
                latest,
            };
        }
        if s.reads > 3 && s.sent.is_empty() {
            s.running.store(false, Ordering::SeqCst);
        }
        let latest = s.pending.take();
        let valid_samples = u64::from(latest.is_some());
        ReadResult {
            latest,
            valid_samples,
        }
    }

    fn take_posture_request(&mut self) -> Option<PostureRequest> {
        None
    }

    fn take_external(&mut self) -> ExternalRead {
        ExternalRead::default()
    }

    fn write_control_state(
        &mut self,
        state: &ControlState,
        zero_output: bool,
        _stamp_s: f64,
    ) -> bool {
        self.writer_missing_ticks += 1;
        let mut s = self.shared.lock().unwrap();
        s.control_states.push(state.clone());
        s.zero_outputs.push(zero_output);
        if s.scenario == "writer_ambiguous" && self.writer_missing_ticks >= 1 {
            s.running.store(false, Ordering::SeqCst);
        }
        true
    }

    fn write_posture_ack(&mut self, _ack: &PostureAck, _stamp_s: f64) -> bool {
        true
    }

    fn write_external_state(&mut self, _state: &ExternalState, _stamp_s: f64) -> bool {
        true
    }

    fn write_joint_state(&mut self, _state: &JointState) -> bool {
        true
    }
}

fn run_loop_scenario(scenario: &'static str) -> LoopShared {
    let shared = Arc::new(Mutex::new(LoopShared::new(scenario)));
    let running = Arc::clone(&shared.lock().unwrap().running);
    let mut body = MockLoopBody {
        shared: Arc::clone(&shared),
    };
    let mut bus = MockLoopBus {
        shared: Arc::clone(&shared),
        host: "test-host".to_string(),
        writer_missing_ticks: 0,
    };
    let status_file = std::env::temp_dir()
        .join(format!("lt_drv_loop_{scenario}_{}.json", steady_now_ns()))
        .to_string_lossy()
        .into_owned();
    let cfg = DriverConfig {
        robot: "doso".to_string(),
        poll_hz: 50.0,
        limits: Limits {
            max_linear_mps: 1.0,
            max_angular_rps: 1.0,
            command_timeout_ns: 200_000_000,
        },
        rpc_timeout_ms: 200,
        reconnect_delay_ms: 1000,
        status_file: status_file.clone(),
        ..DriverConfig::default()
    };

    let res = run_driver_loop(&cfg, &mut body, &mut bus, &running);
    drop(body);
    drop(bus);
    let _ = std::fs::remove_file(&status_file);
    assert!(res.is_ok(), "scenario {scenario} failed: {res:?}");
    Arc::try_unwrap(shared).ok().unwrap().into_inner().unwrap()
}

#[test]
fn loop_latest_command() {
    let s = run_loop_scenario("latest");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.0);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_expired_command() {
    let s = run_loop_scenario("expired");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.0);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_clock_offset() {
    let s = run_loop_scenario("clock");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.0);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_replace_command() {
    let s = run_loop_scenario("replace");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.2);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_stale_command() {
    let s = run_loop_scenario("stale");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.0);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_vendor_rejection() {
    let s = run_loop_scenario("rejection");
    assert_eq!(s.sent.len(), 2);
    assert_eq!(s.sent[0].vx_mps, 0.0);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.first(), Some(&false));
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_unready_refresh() {
    let s = run_loop_scenario("unready");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.1);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_rejection_recovery() {
    let s = run_loop_scenario("recovery");
    assert_eq!(s.sent.len(), 3);
    assert_eq!(s.sent[0].vx_mps, 0.1);
    assert_eq!(s.sent[1].vx_mps, 0.0);
    assert_eq!(s.sent[2].vx_mps, 0.2);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_writer_missing_uses_watchdog() {
    let s = run_loop_scenario("writer_missing");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.1);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_writer_ambiguous_warns_without_stopping() {
    let s = run_loop_scenario("writer_ambiguous");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.sent[0].vx_mps, 0.1);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

#[test]
fn loop_lease_idle_stays_unleased() {
    let s = run_loop_scenario("lease_idle");
    assert_eq!(s.refresh_calls, 0);
    assert!(s.sent.is_empty());
    assert_eq!(s.stop_calls, 0);
    assert!(s.inspect_calls > 0);
    assert_eq!(s.zero_outputs.last(), Some(&true));
    assert!(s.control_states.last().is_some_and(|c| c.connected));
}

#[test]
fn loop_lease_preempt_no_stop_storm() {
    let s = run_loop_scenario("lease_preempt");
    assert_eq!(s.sent.len(), 1);
    assert_eq!(s.refresh_calls, 1);
    assert!(s.inspect_calls >= 2);
    assert_eq!(s.zero_outputs.last(), Some(&true));
    let last = s.control_states.last().expect("control state published");
    assert!(last.connected);
    assert_eq!(last.owner, "yunzhuo");
}

#[test]
fn loop_lease_release_after_idle_zero() {
    let s = run_loop_scenario("lease_release");
    assert!(s.sent.len() >= 2);
    assert!(s.refresh_calls > 0);
    assert_eq!(s.stop_calls, 1);
    assert_eq!(s.zero_outputs.last(), Some(&true));
    assert!(!s.control_states.last().expect("control state").lease_valid);
}

#[test]
fn lease_expired_before_send() {
    let s = run_loop_scenario("lease_expired");
    assert!(!s.sent.is_empty());
    assert!(s.sent.iter().all(|v| v.is_zero()));
}

#[test]
fn lease_superseded_before_send() {
    let s = run_loop_scenario("lease_superseded");
    assert!(!s.sent.is_empty());
    assert!(s.sent.iter().all(|v| v.is_zero()));
}

// Orphaned Brainstem lease (lease_valid=true, control_assured=false) must never report
// zero_output=true or trigger idle re-acquire until Brainstem confirms release.
#[test]
fn loop_orphaned_lease_truth() {
    let s = run_loop_scenario("lease_orphan");
    assert_eq!(s.refresh_calls, 0);
    assert!(s.sent.is_empty());
    assert!(s.inspect_calls >= 3);
    assert!(s.control_states.iter().any(|c| c.lease_valid));
    for (ctrl, zero) in s.control_states.iter().zip(s.zero_outputs.iter()) {
        if ctrl.lease_valid {
            assert!(!zero, "zero_output must remain false while server lease is active");
        }
    }
    assert!(!s.control_states.last().expect("control state").lease_valid);
    assert_eq!(s.zero_outputs.last(), Some(&true));
}

// Continuous leased motion must keep publishing fresh control state instead of
// starving behind loop-start now_ns.
#[test]
fn loop_lease_moving_state() {
    let s = run_loop_scenario("lease_continuous");
    assert!(s.sent.len() >= 12);
    let published = s
        .control_states
        .iter()
        .zip(s.zero_outputs.iter())
        .filter(|(c, z)| c.control_assured && c.lease_valid && !**z)
        .count();
    assert!(
        published >= 10,
        "expected >=10 moving control_state publishes, got {published} (sent={})",
        s.sent.len()
    );
}

// Continuous non-lease motion publishes fresh control state and skips 10 Hz refresh_control.
#[test]
fn loop_moving_state() {
    let s = run_loop_scenario("continuous");
    assert!(s.sent.len() >= 12);
    assert_eq!(s.refresh_calls, 1);
    let published = s
        .control_states
        .iter()
        .zip(s.zero_outputs.iter())
        .filter(|(c, z)| c.control_assured && !**z)
        .count();
    assert!(
        published >= 10,
        "expected >=10 moving control_state publishes, got {published} (sent={})",
        s.sent.len()
    );
}

// ============================================================================
// Part 2: In-process mock Tonic gRPC Brainstem server + DosoBody tests
// ============================================================================

struct MockBrainstemState {
    legacy_walk_only: bool,
    fsm_kind: i32,
    motors_enabled: bool,
    query_owner: i32,
    query_owner_id: Option<String>,
    query_grpc_lease_active: bool,
    profile: String,
    reject_next: bool,
    reject_acquire_no_status: bool,
    reject_renew_no_status: bool,
    preempt_by_grpc_client: Option<String>,
    mismatch_next_ack: bool,
    fail_next_release: bool,
    fail_next_enter: bool,
    first_vel: Velocity,
    last_vel: Velocity,
    first_at: Option<Instant>,
    last_at: Option<Instant>,
    walk_calls: u32,
    release_calls: u32,
    stand_calls: u32,
    sit_calls: u32,
    damp_calls: u32,
    enable_calls: u32,
    disable_calls: u32,
    switch_calls: u32,
    ext_selected: bool,
    ext_active: bool,
    ext_motors: bool,
    ext_disable_confirmed: bool,
    ext_session_id: String,
    ext_token: String,
    ext_last_seq: u64,
    ext_input_window: u64,
    ext_heartbeats: u32,
    ext_frames: u32,
    imu_stream_enabled: bool,
    imu_quat: Option<[f64; 4]>,
    imu_stream_period_ms: u64,
    telemetry_unimplemented: bool,
    motor_states: Vec<MotorState>,
    voltages: Vec<f64>,
    body_height: Option<BodyHeightStatus>,
    mode_capabilities: Vec<RobotModeCapability>,
    active_mode_id: String,
    allow_standing_profile_switch: bool,
    require_control_auth_on_disable: bool,
    last_disable_token: Option<String>,
    last_disable_client_id: Option<String>,
}

impl Default for MockBrainstemState {
    fn default() -> Self {
        Self {
            legacy_walk_only: false,
            fsm_kind: CMS_STATE_STANDING,
            motors_enabled: true,
            query_owner: CONTROL_OWNER_YUNZHUO,
            query_owner_id: None,
            query_grpc_lease_active: false,
            profile: "ordinary".to_string(),
            reject_next: false,
            reject_acquire_no_status: false,
            reject_renew_no_status: false,
            preempt_by_grpc_client: None,
            mismatch_next_ack: false,
            fail_next_release: false,
            fail_next_enter: false,
            first_vel: Velocity::default(),
            last_vel: Velocity::default(),
            first_at: None,
            last_at: None,
            walk_calls: 0,
            release_calls: 0,
            stand_calls: 0,
            sit_calls: 0,
            damp_calls: 0,
            enable_calls: 0,
            disable_calls: 0,
            switch_calls: 0,
            ext_selected: false,
            ext_active: false,
            ext_motors: false,
            ext_disable_confirmed: true,
            ext_session_id: String::new(),
            ext_token: String::new(),
            ext_last_seq: 0,
            ext_input_window: 0,
            ext_heartbeats: 0,
            ext_frames: 0,
            imu_stream_enabled: false,
            imu_quat: None,
            imu_stream_period_ms: 15,
            telemetry_unimplemented: true,
            motor_states: Vec::new(),
            voltages: Vec::new(),
            body_height: None,
            mode_capabilities: Vec::new(),
            active_mode_id: String::new(),
            allow_standing_profile_switch: false,
            require_control_auth_on_disable: false,
            last_disable_token: None,
            last_disable_client_id: None,
        }
    }
}

fn quat_from_rpy_deg(roll_deg: f64, pitch_deg: f64, yaw_deg: f64) -> [f64; 4] {
    let (sr, cr) = (roll_deg.to_radians() * 0.5).sin_cos();
    let (sp, cp) = (pitch_deg.to_radians() * 0.5).sin_cos();
    let (sy, cy) = (yaw_deg.to_radians() * 0.5).sin_cos();
    // Brainstem cms.proto quaternion is world -> body (conjugate of body -> world ZYX).
    [
        cr * cp * cy + sr * sp * sy,
        -(sr * cp * cy - cr * sp * sy),
        -(cr * sp * cy + sr * cp * sy),
        -(cr * cp * sy - sr * sp * cy),
    ]
}

impl MockBrainstemState {
    fn fill_ready(&self) -> ControlStatus {
        ControlStatus {
            fsm: Some(CmsState {
                kind: self.fsm_kind,
                transition: 0,
                gesture_name: String::new(),
            }),
            motor_output_enabled: self.motors_enabled,
            owner: CONTROL_OWNER_GRPC,
            critical_motor_fault: false,
            grpc_lease_active: true,
            lease_remaining_ms: 300,
            last_accepted_sequence: 0,
            last_decision: REJECT_NONE,
            ready_for_walk: true,
            owner_id: K_DRIVER_MOTION_PRINCIPAL.to_string(),
            accepted_count: u64::from(self.walk_calls),
            rejected_count: 0,
        }
    }

    fn ext_status(&self, reason: &str) -> ExternalStatus {
        ExternalStatus {
            selected: self.ext_selected,
            active: self.ext_active,
            session_id: self.ext_session_id.clone(),
            session_token: self.ext_token.clone(),
            motor_output_enabled: self.ext_motors,
            last_sequence: self.ext_last_seq,
            reason: reason.to_string(),
            motor_disable_confirmed: self.ext_disable_confirmed,
            client_id: K_DRIVER_MOTION_PRINCIPAL.to_string(),
            input_window: self.ext_input_window,
            joint_count: 16,
        }
    }
}

struct UnaryFn<F>(F);

impl<Req, Resp, F> UnaryService<Req> for UnaryFn<F>
where
    F: FnMut(Request<Req>) -> Result<Response<Resp>, Status>,
{
    type Response = Resp;
    type Future = std::future::Ready<Result<Response<Resp>, Status>>;

    fn call(&mut self, req: Request<Req>) -> Self::Future {
        std::future::ready((self.0)(req))
    }
}

struct ImuStreamSvc {
    state: Arc<Mutex<MockBrainstemState>>,
}

impl ServerStreamingService<Empty> for ImuStreamSvc {
    type Response = ProtoImu;
    type ResponseStream = BoxStream<ProtoImu>;
    type Future = BoxFuture<Response<Self::ResponseStream>, Status>;

    fn call(&mut self, _req: Request<Empty>) -> Self::Future {
        let state = Arc::clone(&self.state);
        Box::pin(async move {
            let enabled = {
                let st = state.lock().unwrap();
                st.imu_stream_enabled || !st.telemetry_unimplemented
            };
            if !enabled {
                return Err(Status::unimplemented("imu disabled"));
            }
            let (tx, rx) = tokio::sync::mpsc::channel(8);
            tokio::spawn(async move {
                loop {
                    let (still_enabled, quat, period_ms) = {
                        let st = state.lock().unwrap();
                        (
                            st.imu_stream_enabled || !st.telemetry_unimplemented,
                            st.imu_quat,
                            st.imu_stream_period_ms,
                        )
                    };
                    if !still_enabled {
                        break;
                    }
                    let sample = ProtoImu {
                        gyroscope: None,
                        quaternion: quat.map(|[w, x, y, z]| ProtoQuaternion { w, x, y, z }),
                        timestamp: None,
                        linear_acceleration: None,
                    };
                    if tx.send(Ok(sample)).await.is_err() {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(period_ms.max(5))).await;
                }
            });
            let out: BoxStream<ProtoImu> = Box::pin(ReceiverStream::new(rx));
            Ok(Response::new(out))
        })
    }
}

struct ExtControlStreamSvc {
    state: Arc<Mutex<MockBrainstemState>>,
}

impl StreamingService<ExternalFrameMsg> for ExtControlStreamSvc {
    type Response = ExternalStatus;
    type ResponseStream = BoxStream<ExternalStatus>;
    type Future = BoxFuture<Response<Self::ResponseStream>, Status>;

    fn call(&mut self, req: Request<Streaming<ExternalFrameMsg>>) -> Self::Future {
        let state = Arc::clone(&self.state);
        Box::pin(async move {
            let mut inbound = req.into_inner();
            let (tx, rx) = tokio::sync::mpsc::channel(8);
            tokio::spawn(async move {
                while let Some(Ok(frame)) = inbound.next().await {
                    let status = {
                        let mut st = state.lock().unwrap();
                        if frame.session_token == st.ext_token && st.ext_selected {
                            st.ext_frames += 1;
                            st.ext_last_seq = frame.sequence;
                            st.ext_input_window = frame.input_window;
                            st.ext_status("frame_accepted")
                        } else {
                            st.ext_status("invalid_session_token")
                        }
                    };
                    if tx.send(Ok(status)).await.is_err() {
                        break;
                    }
                }
            });
            let out: BoxStream<ExternalStatus> = Box::pin(ReceiverStream::new(rx));
            Ok(Response::new(out))
        })
    }
}

#[derive(Clone)]
struct MockRobotControlSvc {
    state: Arc<Mutex<MockBrainstemState>>,
}

impl NamedService for MockRobotControlSvc {
    const NAME: &'static str = "brainstem.api.v1.RobotControl";
}

impl Service<http::Request<TonicBody>> for MockRobotControlSvc {
    type Response = http::Response<TonicBody>;
    type Error = std::convert::Infallible;
    type Future = Pin<Box<dyn Future<Output = Result<Self::Response, Self::Error>> + Send>>;

    fn poll_ready(&mut self, _cx: &mut Context<'_>) -> Poll<Result<(), Self::Error>> {
        Poll::Ready(Ok(()))
    }

    fn call(&mut self, req: http::Request<TonicBody>) -> Self::Future {
        let state = Arc::clone(&self.state);
        let path = req.uri().path().to_string();
        Box::pin(async move {
            if state.lock().unwrap().legacy_walk_only {
                let st = Status::unimplemented(format!("unsupported RPC {path}"));
                return Ok(st.into_http());
            }
            let resp = match path.as_str() {
                "/brainstem.api.v1.RobotControl/GetControlStatus" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<ControlStatus, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let st = state.lock().unwrap();
                            let mut out = st.fill_ready();
                            out.owner = st.query_owner;
                            out.owner_id = if let Some(ref custom) = st.query_owner_id {
                                custom.clone()
                            } else if st.query_owner == CONTROL_OWNER_YUNZHUO {
                                "physical-remote".to_string()
                            } else {
                                String::new()
                            };
                            out.grpc_lease_active = st.query_grpc_lease_active;
                            out.ready_for_walk = false;
                            Ok(Response::new(out))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/GetProfile" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<ProfileInfo, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let st = state.lock().unwrap();
                            let mut available = vec!["ordinary".to_string(), "stair-test".to_string()];
                            for cap in &st.mode_capabilities {
                                if !cap.profile_id.is_empty() && !available.contains(&cap.profile_id) {
                                    available.push(cap.profile_id.clone());
                                }
                            }
                            Ok(Response::new(ProfileInfo {
                                current: st.profile.clone(),
                                available,
                                mode_capabilities: st.mode_capabilities.clone(),
                                active_mode_id: st.active_mode_id.clone(),
                                ..Default::default()
                            }))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/SwitchProfile" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<ProfileInfo, ProtoProfileRequest>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<ProtoProfileRequest>| {
                            let mut st = state.lock().unwrap();
                            if st.allow_standing_profile_switch {
                                if st.query_owner == CONTROL_OWNER_YUNZHUO {
                                    return Err(Status::failed_precondition(
                                        "YUNZHUO owns ControlArbiter",
                                    ));
                                }
                                if st.fsm_kind != CMS_STATE_GROUNDED
                                    && st.fsm_kind != CMS_STATE_STANDING
                                {
                                    return Err(Status::failed_precondition(
                                        "requires Grounded or Standing",
                                    ));
                                }
                            } else if st.fsm_kind != CMS_STATE_GROUNDED
                                || st.motors_enabled
                                || st.query_owner != CONTROL_OWNER_NONE
                            {
                                return Err(Status::failed_precondition(
                                    "must be Grounded, disabled and unowned",
                                ));
                            }
                            st.switch_calls += 1;
                            let req_name = r.into_inner().name;
                            if let Some(cap) = st
                                .mode_capabilities
                                .iter()
                                .find(|c| c.id == req_name || c.profile_id == req_name)
                                .cloned()
                            {
                                st.profile = if cap.profile_id.is_empty() {
                                    cap.id.clone()
                                } else {
                                    cap.profile_id
                                };
                                st.active_mode_id = cap.id;
                            } else {
                                st.profile = req_name;
                            }
                            Ok(Response::new(ProfileInfo {
                                current: st.profile.clone(),
                                active_mode_id: st.active_mode_id.clone(),
                                mode_capabilities: st.mode_capabilities.clone(),
                                ..Default::default()
                            }))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/Enable" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<Empty, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let mut st = state.lock().unwrap();
                            st.enable_calls += 1;
                            st.motors_enabled = true;
                            Ok(Response::new(Empty {}))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/Disable" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<Empty, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<Empty>| {
                            let tok = r
                                .metadata()
                                .get("x-control-token")
                                .and_then(|v| v.to_str().ok())
                                .map(str::to_owned);
                            let cid = r
                                .metadata()
                                .get("x-client-id")
                                .and_then(|v| v.to_str().ok())
                                .map(str::to_owned);
                            let mut st = state.lock().unwrap();
                            if st.require_control_auth_on_disable
                                && st.query_owner == CONTROL_OWNER_GRPC
                                && (tok.as_deref() != Some("test-token")
                                    || cid.as_deref() != Some(K_DRIVER_MOTION_PRINCIPAL))
                            {
                                return Err(Status::failed_precondition(
                                    "Disable rejected: active gRPC lease owned by another caller",
                                ));
                            }
                            st.last_disable_token = tok;
                            st.last_disable_client_id = cid;
                            st.disable_calls += 1;
                            st.motors_enabled = false;
                            st.query_owner = CONTROL_OWNER_NONE;
                            Ok(Response::new(Empty {}))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/AcquireControl" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<ControlLease, AcquireControlRequest>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<AcquireControlRequest>| {
                            if r.into_inner().client_id != K_DRIVER_MOTION_PRINCIPAL {
                                return Err(Status::invalid_argument("bad client_id"));
                            }
                            let mut st = state.lock().unwrap();
                            if st.reject_acquire_no_status {
                                st.reject_acquire_no_status = false;
                                return Ok(Response::new(ControlLease {
                                    accepted: false,
                                    token: String::new(),
                                    lease_duration_ms: 0,
                                    reason: REJECT_PREEMPTED,
                                    status: None,
                                }));
                            }
                            let mut ctrl = st.fill_ready();
                            ctrl.ready_for_walk = false;
                            Ok(Response::new(ControlLease {
                                accepted: true,
                                token: "test-token".to_string(),
                                lease_duration_ms: 300,
                                reason: REJECT_NONE,
                                status: Some(ctrl),
                            }))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/RenewControlLease" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<ControlLease, ControlLeaseRequest>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<ControlLeaseRequest>| {
                            let mut st = state.lock().unwrap();
                            if st.reject_renew_no_status {
                                st.reject_renew_no_status = false;
                                return Ok(Response::new(ControlLease {
                                    accepted: false,
                                    token: String::new(),
                                    lease_duration_ms: 0,
                                    reason: REJECT_PREEMPTED,
                                    status: None,
                                }));
                            }
                            let accepted = r.into_inner().token == "test-token";
                            Ok(Response::new(ControlLease {
                                accepted,
                                token: "test-token".to_string(),
                                lease_duration_ms: 300,
                                reason: if accepted { REJECT_NONE } else { REJECT_PREEMPTED },
                                status: Some(st.fill_ready()),
                            }))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/WalkChecked" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<CommandAck, WalkRequest>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<WalkRequest>| {
                            let req = r.into_inner();
                            let mut st = state.lock().unwrap();
                            let accepted = req.token == "test-token" && !st.reject_next;
                            let seq = if st.mismatch_next_ack {
                                req.sequence + 1
                            } else {
                                req.sequence
                            };
                            st.mismatch_next_ack = false;
                            let mut ctrl = st.fill_ready();
                            ctrl.last_accepted_sequence = seq;
                            ctrl.ready_for_walk = accepted;
                            if !accepted {
                                st.reject_next = false;
                                if let Some(preemptor) = st.preempt_by_grpc_client.take() {
                                    ctrl.grpc_lease_active = true;
                                    ctrl.owner = CONTROL_OWNER_GRPC;
                                    ctrl.owner_id = preemptor;
                                } else {
                                    ctrl.grpc_lease_active = false;
                                    ctrl.owner = CONTROL_OWNER_YUNZHUO;
                                    ctrl.owner_id.clear();
                                }
                                return Ok(Response::new(CommandAck {
                                    accepted: false,
                                    reason: REJECT_PREEMPTED,
                                    sequence: seq,
                                    status: Some(ctrl),
                                }));
                            }
                            let dir = req.direction.unwrap_or_default();
                            let vel = Velocity {
                                vx_mps: dir.x,
                                vy_mps: dir.y,
                                yaw_rps: dir.z,
                            };
                            let now = Instant::now();
                            if st.walk_calls == 0 {
                                st.first_vel = vel;
                                st.first_at = Some(now);
                            }
                            st.last_vel = vel;
                            st.last_at = Some(now);
                            st.walk_calls += 1;
                            Ok(Response::new(CommandAck {
                                accepted: true,
                                reason: REJECT_NONE,
                                sequence: seq,
                                status: Some(ctrl),
                            }))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/ReleaseControl" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<ControlStatus, ControlLeaseRequest>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<ControlLeaseRequest>| {
                            let mut st = state.lock().unwrap();
                            st.release_calls += 1;
                            if st.fail_next_release {
                                st.fail_next_release = false;
                                return Err(Status::unavailable("release rejected"));
                            }
                            let mut ctrl = st.fill_ready();
                            ctrl.ready_for_walk = false;
                            ctrl.grpc_lease_active = false;
                            ctrl.owner = CONTROL_OWNER_NONE;
                            ctrl.owner_id.clear();
                            Ok(Response::new(ctrl))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/StandUp" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<Empty, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            state.lock().unwrap().stand_calls += 1;
                            Ok(Response::new(Empty {}))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/SitDown" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<Empty, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            state.lock().unwrap().sit_calls += 1;
                            Ok(Response::new(Empty {}))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/Damp" => {
                    let mut grpc = tonic::server::Grpc::new(ProstCodec::<Empty, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let mut st = state.lock().unwrap();
                            st.damp_calls += 1;
                            st.query_owner = CONTROL_OWNER_NONE;
                            st.fsm_kind = CMS_STATE_DAMPING;
                            Ok(Response::new(Empty {}))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/GetMotorStatus" => {
                    let mut grpc = tonic::server::Grpc::new(
                        ProstCodec::<MotorStatusResponse, Empty>::default(),
                    );
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let st = state.lock().unwrap();
                            if st.telemetry_unimplemented {
                                return Err(Status::unimplemented("GetMotorStatus disabled"));
                            }
                            Ok(Response::new(MotorStatusResponse {
                                motors: st.motor_states.clone(),
                            }))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/GetVoltage" => {
                    let mut grpc =
                        tonic::server::Grpc::new(ProstCodec::<Voltage, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let st = state.lock().unwrap();
                            if st.telemetry_unimplemented {
                                return Err(Status::unimplemented("GetVoltage disabled"));
                            }
                            Ok(Response::new(Voltage {
                                values: st.voltages.clone(),
                            }))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/GetBodyHeightStatus" => {
                    let mut grpc = tonic::server::Grpc::new(
                        ProstCodec::<BodyHeightStatus, Empty>::default(),
                    );
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let st = state.lock().unwrap();
                            if st.telemetry_unimplemented {
                                return Err(Status::unimplemented("GetBodyHeightStatus disabled"));
                            }
                            Ok(Response::new(
                                st.body_height.clone().unwrap_or_default(),
                            ))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotControl/ListenImu" => {
                    let mut grpc =
                        tonic::server::Grpc::new(ProstCodec::<ProtoImu, Empty>::default());
                    grpc.server_streaming(
                        ImuStreamSvc {
                            state: Arc::clone(&state),
                        },
                        req,
                    )
                    .await
                }
                _ => Status::unimplemented(format!("unimplemented {path}")).into_http(),
            };
            Ok(resp)
        })
    }
}

#[derive(Clone)]
struct MockExternalSvc {
    state: Arc<Mutex<MockBrainstemState>>,
}

impl NamedService for MockExternalSvc {
    const NAME: &'static str = "brainstem.api.v1.RobotExternalControl";
}

impl Service<http::Request<TonicBody>> for MockExternalSvc {
    type Response = http::Response<TonicBody>;
    type Error = std::convert::Infallible;
    type Future = Pin<Box<dyn Future<Output = Result<Self::Response, Self::Error>> + Send>>;

    fn poll_ready(&mut self, _cx: &mut Context<'_>) -> Poll<Result<(), Self::Error>> {
        Poll::Ready(Ok(()))
    }

    fn call(&mut self, req: http::Request<TonicBody>) -> Self::Future {
        let state = Arc::clone(&self.state);
        let path = req.uri().path().to_string();
        Box::pin(async move {
            let resp = match path.as_str() {
                "/brainstem.api.v1.RobotExternalControl/Enter" => {
                    let mut grpc = tonic::server::Grpc::new(
                        ProstCodec::<ExternalStatus, ExternalEnterRequest>::default(),
                    );
                    grpc.unary(
                        UnaryFn(move |r: Request<ExternalEnterRequest>| {
                            let inner = r.into_inner();
                            let mut st = state.lock().unwrap();
                            if st.fail_next_enter {
                                st.fail_next_enter = false;
                                return Err(Status::unavailable("enter timeout"));
                            }
                            st.ext_selected = true;
                            st.ext_active = false;
                            st.ext_motors = false;
                            st.ext_disable_confirmed = true;
                            st.ext_session_id = inner.request_id;
                            st.ext_token = "ext-secret-token".to_string();
                            Ok(Response::new(st.ext_status("external_entered")))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotExternalControl/Enable" => {
                    let mut grpc =
                        tonic::server::Grpc::new(ProstCodec::<ExternalStatus, ExternalSession>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<ExternalSession>| {
                            let mut st = state.lock().unwrap();
                            if r.into_inner().session_token != st.ext_token {
                                return Err(Status::permission_denied("bad external token"));
                            }
                            st.ext_active = true;
                            st.ext_motors = true;
                            st.ext_disable_confirmed = false;
                            Ok(Response::new(st.ext_status("external_enabled")))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotExternalControl/Disable" => {
                    let mut grpc =
                        tonic::server::Grpc::new(ProstCodec::<ExternalStatus, ExternalSession>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<ExternalSession>| {
                            let mut st = state.lock().unwrap();
                            if r.into_inner().session_token != st.ext_token {
                                return Err(Status::permission_denied("bad external token"));
                            }
                            st.ext_active = false;
                            st.ext_motors = false;
                            st.ext_disable_confirmed = true;
                            Ok(Response::new(st.ext_status("external_disabled")))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotExternalControl/Heartbeat" => {
                    let mut grpc =
                        tonic::server::Grpc::new(ProstCodec::<ExternalStatus, ExternalSession>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<ExternalSession>| {
                            let mut st = state.lock().unwrap();
                            if r.into_inner().session_token != st.ext_token {
                                return Err(Status::permission_denied("bad external token"));
                            }
                            st.ext_heartbeats += 1;
                            Ok(Response::new(st.ext_status("heartbeat_ok")))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotExternalControl/Exit" => {
                    let mut grpc =
                        tonic::server::Grpc::new(ProstCodec::<ExternalStatus, ExternalSession>::default());
                    grpc.unary(
                        UnaryFn(move |r: Request<ExternalSession>| {
                            let mut st = state.lock().unwrap();
                            if r.into_inner().session_token != st.ext_token {
                                return Err(Status::permission_denied("bad external token"));
                            }
                            st.ext_selected = false;
                            st.ext_active = false;
                            st.ext_motors = false;
                            st.ext_disable_confirmed = true;
                            Ok(Response::new(st.ext_status("external_exited")))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotExternalControl/GetStatus" => {
                    let mut grpc =
                        tonic::server::Grpc::new(ProstCodec::<ExternalStatus, Empty>::default());
                    grpc.unary(
                        UnaryFn(move |_: Request<Empty>| {
                            let st = state.lock().unwrap();
                            Ok(Response::new(st.ext_status("external_status")))
                        }),
                        req,
                    )
                    .await
                }
                "/brainstem.api.v1.RobotExternalControl/Control" => {
                    let mut grpc = tonic::server::Grpc::new(
                        ProstCodec::<ExternalStatus, ExternalFrameMsg>::default(),
                    );
                    grpc.streaming(ExtControlStreamSvc { state }, req).await
                }
                _ => Status::unimplemented(format!("unimplemented {path}")).into_http(),
            };
            Ok(resp)
        })
    }
}

struct TestBrainstemServer {
    port: u16,
    state: Arc<Mutex<MockBrainstemState>>,
    shutdown_tx: Option<oneshot::Sender<()>>,
    handle: Option<thread::JoinHandle<()>>,
}

impl TestBrainstemServer {
    fn start(initial: MockBrainstemState) -> Self {
        let state = Arc::new(Mutex::new(initial));
        let svc_state = Arc::clone(&state);
        let (port_tx, port_rx) = oneshot::channel();
        let (shutdown_tx, shutdown_rx) = oneshot::channel::<()>();

        let handle = thread::spawn(move || {
            let rt = RtBuilder::new_multi_thread()
                .worker_threads(2)
                .enable_all()
                .build()
                .expect("test server runtime");
            rt.block_on(async move {
                let listener = TcpListener::bind("127.0.0.1:0")
                    .await
                    .expect("bind loopback");
                let port = listener.local_addr().unwrap().port();
                let _ = port_tx.send(port);
                let _ = Server::builder()
                    .add_service(MockRobotControlSvc {
                        state: Arc::clone(&svc_state),
                    })
                    .add_service(MockExternalSvc { state: svc_state })
                    .serve_with_incoming_shutdown(TcpListenerStream::new(listener), async {
                        let _ = shutdown_rx.await;
                    })
                    .await;
            });
        });

        let port = port_rx.blocking_recv().expect("server port");
        Self {
            port,
            state,
            shutdown_tx: Some(shutdown_tx),
            handle: Some(handle),
        }
    }

    fn client(&self) -> DosoBody {
        let cfg = DriverConfig {
            robot: "doso".to_string(),
            host: "127.0.0.1".to_string(),
            port: self.port,
            rpc_timeout_ms: 1000,
            ..DriverConfig::default()
        };
        DosoBody::new(&cfg).expect("create DosoBody")
    }
}

impl Drop for TestBrainstemServer {
    fn drop(&mut self) {
        if let Some(tx) = self.shutdown_tx.take() {
            let _ = tx.send(());
        }
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

#[test]
fn doso_lease_walk_spacing_ack_and_preempt() {
    let srv = TestBrainstemServer::start(MockBrainstemState::default());
    let mut client = srv.client();

    let lease = client.refresh();
    assert!(lease.ok);
    assert!(lease.state.ready);
    assert!(lease.state.initial_zero_acknowledged);
    {
        let st = srv.state.lock().unwrap();
        assert_eq!(st.walk_calls, 1);
        assert!(st.first_vel.is_zero());
    }

    // Initial zero ack does not throttle the first real motion command, while an immediate
    // follow-up non-zero RPC within 19 ms is still skipped non-blockingly.
    let first_move = client.move_vel(Velocity {
        vx_mps: 0.25,
        vy_mps: -0.5,
        yaw_rps: 1.0,
    });
    assert!(first_move.ok && first_move.accepted && first_move.calls == 1);
    assert_eq!(srv.state.lock().unwrap().walk_calls, 2);

    let fast_start = Instant::now();
    let skipped = client.move_vel(Velocity {
        vx_mps: 0.25,
        vy_mps: -0.5,
        yaw_rps: 1.0,
    });
    assert!(skipped.ok && skipped.accepted && skipped.calls == 0);
    assert!(fast_start.elapsed() < Duration::from_millis(15));
    assert_eq!(srv.state.lock().unwrap().walk_calls, 2);

    thread::sleep(Duration::from_millis(20));
    let moved = client.move_vel(Velocity {
        vx_mps: 0.25,
        vy_mps: -0.5,
        yaw_rps: 1.0,
    });
    assert!(moved.ok && moved.accepted && moved.calls == 1);
    {
        let st = srv.state.lock().unwrap();
        assert_eq!(st.walk_calls, 3);
        let spacing = st.last_at.unwrap().duration_since(st.first_at.unwrap());
        assert!(spacing >= Duration::from_millis(18), "spacing was {spacing:?}");
        assert!((st.last_vel.vx_mps - 0.25).abs() < 1e-9);
        assert!((st.last_vel.vy_mps + 0.5).abs() < 1e-9);
        assert!((st.last_vel.yaw_rps - 1.0).abs() < 1e-9);
    }

    srv.state.lock().unwrap().mismatch_next_ack = true;
    let mismatched = client.move_vel(Velocity::default());
    assert!(!mismatched.ok);
    assert!(mismatched.transport_ok);
    assert!(!mismatched.accepted);
    assert_eq!(mismatched.state.reason, "ack_sequence_mismatch");
    // Transient sequence mismatch preserves the active lease so the next walk proceeds immediately.
    assert!(mismatched.state.lease_valid);
    assert!(client.move_vel(Velocity::default()).ok);

    srv.state.lock().unwrap().reject_next = true;
    let rejected = client.move_vel(Velocity::default());
    assert!(!rejected.ok);
    assert!(rejected.transport_ok);
    assert!(!rejected.accepted);
    assert_eq!(rejected.state.reason, "preempted");
}

#[test]
fn doso_stop_release_and_release_transport_error() {
    let srv = TestBrainstemServer::start(MockBrainstemState::default());
    let mut client = srv.client();

    assert!(client.refresh().ok);
    assert!(client
        .move_vel(Velocity {
            vx_mps: 0.4,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        })
        .ok);

    let stopped = client.stop();
    assert!(stopped.ok && stopped.transport_ok && stopped.accepted);
    assert!(stopped.confirms_stop());
    assert_eq!(stopped.state.reason, "stop_confirmed");
    {
        let st = srv.state.lock().unwrap();
        assert_eq!(st.release_calls, 1);
        assert!(st.last_vel.is_zero());
    }

    assert!(client.refresh().ok);
    assert!(client
        .move_vel(Velocity {
            vx_mps: 0.4,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        })
        .ok);
    srv.state.lock().unwrap().fail_next_release = true;

    let failed = client.stop();
    assert!(!failed.ok && !failed.transport_ok && !failed.accepted);
    assert_eq!(failed.state.reason, "release_transport_error");
    assert!(failed.error.contains("ReleaseControl"));
    assert!(srv.state.lock().unwrap().last_vel.is_zero());
}

#[test]
fn doso_stand_sit_damp_and_recover() {
    let srv = TestBrainstemServer::start(MockBrainstemState::default());
    let mut client = srv.client();

    let caps = client.capabilities();
    assert!(caps.stand && caps.sit && !caps.recover && caps.damp);
    assert!(caps.motor_power && caps.external_control && caps.control_lease);

    assert!(client.refresh().ok);
    assert_eq!(client.state().posture, Posture::Standing);

    let sit = client.act(BodyAction::Sit);
    assert!(sit.ok && sit.accepted);
    assert_eq!(srv.state.lock().unwrap().sit_calls, 1);
    assert_eq!(srv.state.lock().unwrap().release_calls, 1);
    assert_eq!(client.state().posture, Posture::Transitioning);

    let stand = client.act(BodyAction::Stand);
    assert!(stand.ok && stand.accepted);
    assert_eq!(srv.state.lock().unwrap().stand_calls, 1);

    let recover = client.act(BodyAction::Recover);
    assert!(!recover.ok && !recover.accepted && recover.transport_ok);
    assert_eq!(recover.calls, 0);
    assert_eq!(recover.state.reason, "unsupported_body_action:recover");

    srv.state.lock().unwrap().fsm_kind = CMS_STATE_GROUNDED;
    assert!(!client.refresh().ok);
    assert_eq!(client.state().posture, Posture::Sitting);
    assert!(client.stop().confirms_stop());

    srv.state.lock().unwrap().fsm_kind = CMS_STATE_STANDING;
    assert!(client.refresh().ok);
    let releases_before = srv.state.lock().unwrap().release_calls;
    let damp = client.act(BodyAction::Damp);
    assert!(damp.ok && damp.accepted && damp.confirms_stop());
    assert_eq!(srv.state.lock().unwrap().damp_calls, 1);
    assert_eq!(srv.state.lock().unwrap().release_calls, releases_before);
    assert_eq!(damp.state.fsm, "damping");
    assert_eq!(damp.state.reason, "body_action_accepted:damp");
    assert_eq!(client.state().posture, Posture::Damping);
}

#[test]
fn doso_inspect_profile_and_motor_power() {
    let srv = TestBrainstemServer::start(MockBrainstemState::default());
    let mut client = srv.client();

    let observed = client.inspect_control();
    assert!(observed.ok && observed.transport_ok && !observed.accepted);
    assert_eq!(observed.state.owner, "yunzhuo");
    assert_eq!(observed.state.owner_id, "physical-remote");
    assert_eq!(srv.state.lock().unwrap().walk_calls, 0);

    let initial = client.read_profile();
    assert!(initial.supported && initial.fresh);
    assert!(initial.requires_grounded && initial.requires_disabled);
    assert_eq!(initial.motors_enabled, Some(true));
    assert!(!initial.control_free && !initial.grounded);
    assert_eq!(initial.current, "ordinary");
    assert_eq!(initial.available.len(), 2);

    assert!(!client.switch_profile("stair-test").ok);

    srv.state.lock().unwrap().fsm_kind = CMS_STATE_GROUNDED;
    assert!(client.read_profile().grounded);
    assert!(!client.switch_profile("stair-test").ok);

    srv.state.lock().unwrap().query_owner = CONTROL_OWNER_NONE;
    let disabled = client.motor_power(false);
    assert!(disabled.ok && disabled.accepted && !disabled.state.ready);
    let grounded_disabled = client.read_profile();
    assert_eq!(grounded_disabled.motors_enabled, Some(false));
    assert!(grounded_disabled.control_free);

    let switched = client.switch_profile("stair-test");
    assert!(switched.ok && switched.accepted && !switched.state.ready);
    assert_eq!(client.read_profile().current, "stair-test");
    assert!(client.motor_power(true).ok);
    assert_eq!(client.read_profile().motors_enabled, Some(true));

    let st = srv.state.lock().unwrap();
    assert_eq!(st.disable_calls, 1);
    assert_eq!(st.enable_calls, 1);
    assert_eq!(st.switch_calls, 1);
}

#[test]
fn doso_legacy_unimplemented_fails_closed() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        legacy_walk_only: true,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    let res = client.refresh();
    assert!(!res.ok && res.transport_ok && !res.accepted);
    assert_eq!(res.state.reason, "protocol_incompatible");
    assert!(res.error.contains("AcquireControl"));
}

#[test]
fn doso_external_control_lifecycle_and_stream() {
    let srv = TestBrainstemServer::start(MockBrainstemState::default());
    let mut client = srv.client();

    let entered = client.enter_external("ext-session-1");
    assert!(entered.ok && entered.accepted);
    assert!(client.external_selected());

    let enabled = client.enable_external();
    assert!(enabled.ok && enabled.accepted);
    assert!(client.external_state().motors_enabled);

    let hb = client.external_heartbeat();
    assert!(hb.ok && hb.accepted);
    assert_eq!(srv.state.lock().unwrap().ext_heartbeats, 1);

    let frame = ExternalFrame {
        session_id: "ext-session-1".to_string(),
        sequence: 42,
        input_window: 7,
        joints: [ExternalJointTarget {
            q: 0.1,
            dq: 0.0,
            kp: 20.0,
            kd: 0.5,
            tau: 0.0,
        }; 16],
    };
    let sent = client.external_frame(&frame);
    assert!(sent.ok && sent.accepted);

    let deadline = Instant::now() + Duration::from_secs(1);
    while Instant::now() < deadline {
        if srv.state.lock().unwrap().ext_frames >= 1 {
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    {
        let st = srv.state.lock().unwrap();
        assert_eq!(st.ext_frames, 1);
        assert_eq!(st.ext_last_seq, 42);
        assert_eq!(st.ext_input_window, 7);
    }

    let disabled = client.stop();
    assert!(disabled.ok && disabled.stop_confirmed);
    let exited = client.exit_external();
    assert!(exited.ok && exited.accepted);
    assert!(!client.external_selected());
}

// Verifies Enter transport error does not block emergency Damp or permanently brick DosoBody.
#[test]
fn doso_enter_error_recovers_and_damps() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        fail_next_enter: true,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    let entered = client.enter_external("phantom-session");
    assert!(!entered.ok && !entered.transport_ok);
    assert!(client.external_selected());

    // Emergency Damp must penetrate external_selected even before reconciliation.
    let damped = client.act(BodyAction::Damp);
    assert!(damped.ok && damped.accepted && damped.stop_confirmed);
    assert_eq!(srv.state.lock().unwrap().damp_calls, 1);

    // GetStatus reconciliation clears the phantom session when server is not in external mode.
    let ext = client.external_state();
    assert!(!ext.selected && ext.motor_disable_confirmed);
    assert!(!client.external_selected());
}

#[test]
fn doso_posture_control_end_to_end_via_bridge() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        fsm_kind: CMS_STATE_GROUNDED,
        query_owner: CONTROL_OWNER_NONE,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();
    let mut posture = PostureControl::new();

    let req = |id: &str, action: i32, profile: &str| PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "sdk".to_string(),
        request_id: id.to_string(),
        action,
        phase: 0,
        profile_name: profile.to_string(),
        external_session_id: String::new(),
    };

    let r1 = req("stand-1", CMD_STAND, "");
    let stand = posture.request(&r1, &mut BodyBridge::new(&mut client), "", false);
    assert!(stand.ack.accepted);
    // Replay must return cached ACK without issuing a second StandUp.
    let replay = posture.request(&r1, &mut BodyBridge::new(&mut client), "", false);
    assert!(replay.ack.accepted);

    let r2 = req("disable-1", CMD_DISABLE_MOTORS, "");
    assert!(
        posture
            .request(&r2, &mut BodyBridge::new(&mut client), "", false)
            .ack
            .accepted
    );

    let r3 = req("switch-1", CMD_SWITCH_PROFILE, "stair-test");
    assert!(
        posture
            .request(&r3, &mut BodyBridge::new(&mut client), "", false)
            .ack
            .accepted
    );

    let r4 = req("enable-1", CMD_ENABLE_MOTORS, "");
    assert!(
        posture
            .request(&r4, &mut BodyBridge::new(&mut client), "", false)
            .ack
            .accepted
    );

    let st = srv.state.lock().unwrap();
    assert_eq!(st.stand_calls, 1);
    assert_eq!(st.disable_calls, 1);
    assert_eq!(st.switch_calls, 1);
    assert_eq!(st.enable_calls, 1);
    assert_eq!(st.walk_calls, 0);
}

#[test]
fn doso_rejects_remote_host_without_tls() {
    let cfg = DriverConfig {
        robot: "doso".to_string(),
        host: "192.168.66.13".to_string(),
        port: 13145,
        ..DriverConfig::default()
    };
    let err = DosoBody::new(&cfg).err().expect("remote without TLS must fail");
    assert!(err.message.contains("mTLS"));
}

#[test]
fn doso_external_grpc_owner_unleased_and_preempt() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        query_owner: CONTROL_OWNER_GRPC,
        query_owner_id: Some("doso-app".to_string()),
        query_grpc_lease_active: true,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    // Another gRPC client ("doso-app") holds Brainstem's lease; driver has no token.
    let inspected = client.inspect_control();
    assert!(inspected.ok && inspected.transport_ok && !inspected.accepted);
    assert_eq!(inspected.state.owner, "grpc");
    assert_eq!(inspected.state.owner_id, "doso-app");
    assert!(!inspected.state.lease_valid);
    assert!(!inspected.state.control_assured);
    assert!(!inspected.state.ready);

    // stop() with empty lease_token must confirm stop while another gRPC client owns Brainstem.
    let stopped_other = client.stop();
    assert!(stopped_other.confirms_stop());
    assert_eq!(stopped_other.state.reason, "stop_confirmed");
    assert!(!stopped_other.state.lease_valid);

    // A stale lingtu-driver lease on Brainstem with empty local token must still fail closed.
    {
        let mut st = srv.state.lock().unwrap();
        st.query_owner_id = Some(K_DRIVER_MOTION_PRINCIPAL.to_string());
        st.query_grpc_lease_active = true;
    }
    let stale_stop = client.stop();
    assert!(!stale_stop.confirms_stop());
    assert_eq!(stale_stop.state.reason, "stop_unconfirmed");
    assert!(stale_stop.state.lease_valid);

    // Acquire our own lease, then get preempted by "doso-app" (still grpc_lease_active == true).
    assert!(client.refresh().ok);
    thread::sleep(Duration::from_millis(20));
    {
        let mut st = srv.state.lock().unwrap();
        st.reject_next = true;
        st.preempt_by_grpc_client = Some("doso-app".to_string());
    }
    let preempted = client.move_vel(Velocity {
        vx_mps: 0.2,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert!(!preempted.ok && preempted.transport_ok && !preempted.accepted);
    assert_eq!(preempted.state.reason, "preempted");
    assert_eq!(preempted.state.owner, "grpc");
    assert_eq!(preempted.state.owner_id, "doso-app");
    assert!(!preempted.state.lease_valid);
    assert!(!preempted.state.control_assured);

    // Preemption must have cleared our local lease token (follow-up move issues no RPC).
    let after = client.move_vel(Velocity::default());
    assert_eq!(after.calls, 0);
    assert_eq!(after.state.reason, "lease_missing");
}

// Lost local lease token after ReleaseControl transport error must still report server lease
// occupancy via inspect_control() until Brainstem confirms release.
#[test]
fn doso_lost_token_lease_truth() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        query_owner: CONTROL_OWNER_GRPC,
        query_owner_id: Some(K_DRIVER_MOTION_PRINCIPAL.to_string()),
        query_grpc_lease_active: true,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    assert!(client.refresh().ok);
    srv.state.lock().unwrap().fail_next_release = true;

    let failed = client.stop();
    assert!(!failed.ok && !failed.transport_ok && !failed.confirms_stop());
    assert_eq!(failed.state.reason, "release_transport_error");
    assert!(failed.state.lease_valid);
    assert!(!failed.state.control_assured);

    // Brainstem still holds lingtu-driver's lease: inspect_control() must not claim released.
    let inspected = client.inspect_control();
    assert!(inspected.ok && inspected.transport_ok);
    assert!(inspected.state.lease_valid);
    assert!(!inspected.state.control_assured);
    assert!(!inspected.state.ready);

    // Local motion remains blocked without token while preserving server lease truth.
    let blocked = client.move_vel(Velocity {
        vx_mps: 0.2,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert_eq!(blocked.calls, 0);
    assert!(!blocked.accepted && !blocked.state.control_assured);
    assert!(blocked.state.lease_valid);
    assert_eq!(blocked.state.reason, "lease_missing");

    // Once Brainstem clears the residual lease, inspect_control() and stop() confirm release.
    {
        let mut st = srv.state.lock().unwrap();
        st.query_owner = CONTROL_OWNER_NONE;
        st.query_owner_id = None;
        st.query_grpc_lease_active = false;
    }
    let cleared = client.inspect_control();
    assert!(cleared.ok && !cleared.state.lease_valid && !cleared.state.control_assured);
    let confirmed = client.stop();
    assert!(confirmed.confirms_stop());
    assert!(!confirmed.state.lease_valid);
}

// Rejected AcquireControl / RenewControlLease without ControlStatus must clear only the local
// token and never fabricate lease_valid=false before inspect_control() confirms server truth.
#[test]
fn doso_reject_no_status_keeps_lease() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        query_owner: CONTROL_OWNER_GRPC,
        query_owner_id: Some(K_DRIVER_MOTION_PRINCIPAL.to_string()),
        query_grpc_lease_active: true,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    assert!(client.refresh().ok);

    // 1) Renew rejection omitting status keeps lease_valid=true while clearing local token.
    srv.state.lock().unwrap().reject_renew_no_status = true;
    let renew_rej = client.refresh();
    assert!(!renew_rej.ok && renew_rej.transport_ok && !renew_rej.accepted);
    assert_eq!(renew_rej.state.reason, "preempted");
    assert!(renew_rej.state.lease_valid);
    assert!(!renew_rej.state.control_assured);
    assert!(!renew_rej.state.ready);
    assert!(!renew_rej.state.initial_zero_acknowledged);

    // Local token was cleared so move_vel issues zero RPCs while preserving lease_valid=true.
    let blocked = client.move_vel(Velocity::default());
    assert_eq!(blocked.calls, 0);
    assert_eq!(blocked.state.reason, "lease_missing");
    assert!(blocked.state.lease_valid);

    // 2) Acquire rejection omitting status also preserves lease_valid=true until server readback.
    srv.state.lock().unwrap().reject_acquire_no_status = true;
    let acq_rej = client.refresh();
    assert!(!acq_rej.ok && acq_rej.transport_ok && !acq_rej.accepted);
    assert_eq!(acq_rej.state.reason, "preempted");
    assert!(acq_rej.state.lease_valid);
    assert!(!acq_rej.state.control_assured);
    assert!(!acq_rej.state.ready);

    // 3) inspect_control() refreshes server truth once Brainstem releases the lease.
    assert!(client.inspect_control().state.lease_valid);
    {
        let mut st = srv.state.lock().unwrap();
        st.query_owner = CONTROL_OWNER_NONE;
        st.query_owner_id = None;
        st.query_grpc_lease_active = false;
    }
    let cleared = client.inspect_control();
    assert!(cleared.ok && !cleared.state.lease_valid && !cleared.state.control_assured);
}

// Explicit world -> body quaternion q_y(-15 deg) * q_z(-90 deg) (yaw=90, pitch=15, roll=0)
// must invert cleanly to body-frame roll~=0 deg, pitch~=15 deg, and composite tilt~=15 deg.
#[test]
fn doso_imu_world_to_body_yaw_pitch() {
    let (sp, cp) = (15.0_f64.to_radians() * 0.5).sin_cos();
    let (sy, cy) = (90.0_f64.to_radians() * 0.5).sin_cos();
    // Hamilton product q_y(-15 deg) * q_z(-90 deg) directly in protocol world -> body frame.
    let q_wb = [cp * cy, sp * sy, -sp * cy, -cp * sy];

    let srv = TestBrainstemServer::start(MockBrainstemState {
        query_owner: CONTROL_OWNER_NONE,
        imu_stream_enabled: true,
        imu_quat: Some(q_wb),
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();
    assert!(client.inspect_control().ok);

    let deadline = Instant::now() + Duration::from_secs(2);
    let mut attitude = None;
    while Instant::now() < deadline {
        let st = client.state();
        if let (Some(r), Some(p)) = (st.telemetry.roll_deg, st.telemetry.pitch_deg) {
            attitude = Some((r, p));
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    let (roll, pitch) = attitude.expect("fresh DOSO world -> body IMU");
    assert!(roll.abs() < 1e-3, "expected roll~=0 deg, got {roll}");
    assert!(
        (pitch - 15.0).abs() < 1e-3,
        "expected pitch~=15 deg, got {pitch}"
    );
}

// DOSO ListenImu feeds fresh roll/pitch telemetry and clears on zero quaternion or stale stream,
// while leaving chassis balance/tilt protection to Brainstem (health stays healthy).
#[test]
fn doso_imu_telemetry_stream_and_expiry() {
    let wait_attitude = |client: &DosoBody, pred: &dyn Fn(Option<(f64, f64)>) -> bool| {
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            let st = client.state();
            let rp = st.telemetry.roll_deg.zip(st.telemetry.pitch_deg);
            if pred(rp) {
                return rp;
            }
            thread::sleep(Duration::from_millis(10));
        }
        let st = client.state();
        st.telemetry.roll_deg.zip(st.telemetry.pitch_deg)
    };

    let srv = TestBrainstemServer::start(MockBrainstemState {
        query_owner: CONTROL_OWNER_NONE,
        imu_stream_enabled: true,
        imu_quat: Some(quat_from_rpy_deg(4.0, 35.0, 90.0)),
        imu_stream_period_ms: 15,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();
    let (roll, pitch) = wait_attitude(&client, &|rp| rp.is_some()).expect("fresh DOSO IMU");
    assert!((roll - 4.0).abs() < 1e-2, "roll={roll}");
    assert!((pitch - 35.0).abs() < 1e-2, "pitch={pitch}");
    assert!(client.inspect_control().ok);
    assert!(client.health().healthy, "IMU pitch alone must not mark driver unhealthy");

    // Zero quaternion immediately clears cached attitude.
    srv.state.lock().unwrap().imu_quat = Some([0.0, 0.0, 0.0, 0.0]);
    assert!(wait_attitude(&client, &|rp| rp.is_none()).is_none());

    // Recover valid attitude, then starve stream beyond 500 ms freshness window.
    {
        let mut st = srv.state.lock().unwrap();
        st.imu_quat = Some(quat_from_rpy_deg(2.0, 3.0, 0.0));
        st.imu_stream_period_ms = 800;
    }
    wait_attitude(&client, &|rp| rp.is_some()).expect("recovered DOSO IMU");
    thread::sleep(Duration::from_millis(550));
    let stale = client.state();
    assert!(stale.telemetry.roll_deg.is_none() && stale.telemetry.pitch_deg.is_none());
}

// ============================================================================
// Part 3: Go2 acquisition, tilt/stale safety, and 12-joint telemetry tests
// (ported from tests/drivers/real/motion/test_go2_{acquisition,joint_telemetry}.cpp)
// ============================================================================

struct MockGo2State {
    calls: Vec<&'static str>,
    enabled: bool,
    apply_setting: bool,
    stop_code: i32,
    move_code: i32,
    set_code: i32,
    failed_query: i32,
    queries: i32,
}

impl Default for MockGo2State {
    fn default() -> Self {
        Self {
            calls: Vec::new(),
            enabled: true,
            apply_setting: true,
            stop_code: 0,
            move_code: 0,
            set_code: 0,
            failed_query: 0,
            queries: 0,
        }
    }
}

struct MockGo2Transport {
    state: Arc<Mutex<MockGo2State>>,
}

impl Go2Transport for MockGo2Transport {
    fn stop_move(&mut self) -> i32 {
        let mut s = self.state.lock().unwrap();
        s.calls.push("stop");
        s.stop_code
    }

    fn move_vel(&mut self, _vx: f32, _vy: f32, _wz: f32) -> i32 {
        let mut s = self.state.lock().unwrap();
        s.calls.push("move");
        s.move_code
    }

    fn stand_up(&mut self) -> i32 {
        self.state.lock().unwrap().calls.push("stand_up");
        0
    }

    fn sit(&mut self) -> i32 {
        self.state.lock().unwrap().calls.push("sit");
        0
    }

    fn recovery_stand(&mut self) -> i32 {
        self.state.lock().unwrap().calls.push("recovery_stand");
        0
    }

    fn damp(&mut self) -> i32 {
        self.state.lock().unwrap().calls.push("damp");
        0
    }

    fn avoid_switch_get(&mut self) -> (i32, bool) {
        let mut s = self.state.lock().unwrap();
        s.calls.push("get");
        s.queries += 1;
        if s.queries == s.failed_query {
            return (42, true);
        }
        (0, s.enabled)
    }

    fn avoid_switch_set(&mut self, enabled: bool) -> i32 {
        let mut s = self.state.lock().unwrap();
        s.calls.push(if enabled { "enable" } else { "disable" });
        if s.set_code != 0 {
            return s.set_code;
        }
        if s.apply_setting {
            s.enabled = enabled;
        }
        0
    }
}

fn default_go2_sport() -> Go2SportSample {
    Go2SportSample {
        mode: 1,
        body_height: 0.3,
        ..Go2SportSample::default()
    }
}

fn make_mock_go2() -> (Go2Body<MockGo2Transport>, Arc<Mutex<MockGo2State>>, Arc<Go2Telemetry>) {
    let sdk = Arc::new(Mutex::new(MockGo2State::default()));
    let telemetry = Arc::new(Go2Telemetry::new());
    telemetry.on_sport(default_go2_sport());
    let cfg = DriverConfig {
        robot: "go2".to_string(),
        network_interface: "eth0".to_string(),
        ..DriverConfig::default()
    };
    let body = Go2Body::with_transport(
        &cfg,
        MockGo2Transport {
            state: Arc::clone(&sdk),
        },
        Arc::clone(&telemetry),
    );
    (body, sdk, telemetry)
}

#[test]
fn go2_timeout_and_rejection_codes() {
    let (mut body, sdk, _) = make_mock_go2();
    assert!(body.refresh().ok);
    sdk.lock().unwrap().stop_code = GO2_RPC_TIMEOUT;
    let stopped = body.stop();
    assert!(!stopped.confirms_stop());
    assert_eq!(stopped.state.reason, "stop_timeout:code=3104");

    let (mut body, sdk, _) = make_mock_go2();
    sdk.lock().unwrap().move_code = 42;
    let rejected = body.move_vel(Velocity {
        vx_mps: 0.5,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert!(!rejected.accepted && !rejected.transport_ok);
    assert_eq!(rejected.state.reason, "command_rejected:code=42");

    // Transient < 3 consecutive GO2_RPC_TIMEOUT keeps control_assured with reason "rpc_timeout".
    sdk.lock().unwrap().move_code = GO2_RPC_TIMEOUT;
    let t1 = body.move_vel(Velocity {
        vx_mps: 0.5,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert!(!t1.accepted && !t1.transport_ok && t1.state.control_assured);
    assert_eq!(t1.state.reason, "rpc_timeout");

    let t2 = body.move_vel(Velocity {
        vx_mps: 0.5,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert!(!t2.accepted && !t2.transport_ok && t2.state.control_assured);
    assert_eq!(t2.state.reason, "rpc_timeout");

    // 3rd consecutive timeout drops control_assured.
    let t3 = body.move_vel(Velocity {
        vx_mps: 0.5,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert!(!t3.accepted && !t3.transport_ok && !t3.state.control_assured);
    assert_eq!(t3.error, "rpc_timeout:code=3104");

    // Any successful RPC resets the consecutive timeout counter.
    assert!(body.move_vel(Velocity::default()).accepted);
    let t4 = body.move_vel(Velocity {
        vx_mps: 0.5,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert!(t4.state.control_assured && t4.state.reason == "rpc_timeout");
    assert_eq!(
        sdk.lock().unwrap().calls,
        vec!["move", "move", "move", "move", "stop", "move"]
    );
}

#[test]
fn go2_acquisition_hot_path_and_reacquire() {
    let (mut body, sdk, _) = make_mock_go2();
    let caps = body.capabilities();
    assert!(caps.stand && caps.sit && caps.recover && caps.damp && !caps.control_lease);
    let diag = body.diagnostics();
    assert_eq!(diag.name, "go2");
    assert_eq!(diag.protocol, "unitree_sdk2");
    assert_eq!(diag.target, "dds://eth0/rt/api/sport/request");

    assert!(body
        .move_vel(Velocity {
            vx_mps: 0.5,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        })
        .accepted);
    assert_eq!(sdk.lock().unwrap().calls, vec!["move"]);
    sdk.lock().unwrap().calls.clear();

    let acquired = body.refresh();
    assert!(acquired.state.ready && acquired.calls == 2);
    assert_eq!(sdk.lock().unwrap().calls, vec!["get", "disable"]);
    sdk.lock().unwrap().calls.clear();

    for _ in 0..100 {
        let r = body.refresh();
        assert!(r.ok && r.calls == 0);
    }

    assert!(body
        .move_vel(Velocity {
            vx_mps: 0.5,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        })
        .accepted);
    assert!(body.move_vel(Velocity::default()).accepted);
    assert_eq!(sdk.lock().unwrap().calls, vec!["move", "stop"]);

    // stop() must not reset factory_avoidance_attempted or require a blocking StopMove() on resume.
    assert!(body.stop().confirms_stop());
    sdk.lock().unwrap().enabled = true;
    sdk.lock().unwrap().calls.clear();
    assert!(body
        .move_vel(Velocity {
            vx_mps: 0.0,
            vy_mps: 0.0,
            yaw_rps: 0.25,
        })
        .accepted);
    assert_eq!(sdk.lock().unwrap().calls, vec!["move"]);
    sdk.lock().unwrap().calls.clear();
    let resumed = body.refresh();
    assert!(resumed.ok && resumed.calls == 0);
    assert!(sdk.lock().unwrap().calls.is_empty());

    // Already disabled avoidance skips SwitchSet.
    let (mut body2, sdk2, _) = make_mock_go2();
    sdk2.lock().unwrap().enabled = false;
    assert!(body2.refresh().ok);
    assert_eq!(sdk2.lock().unwrap().calls, vec!["get"]);
}

#[test]
fn go2_acquisition_best_effort_avoid_switch() {
    // Factory avoid_switch RPC failures or unsupported firmware must never block Go2 readiness.
    for failure in 1..=3 {
        let (mut body, sdk, _) = make_mock_go2();
        {
            let mut s = sdk.lock().unwrap();
            match failure {
                1 => s.failed_query = 1,
                2 => s.set_code = 42,
                3 => s.apply_setting = false,
                _ => unreachable!(),
            }
        }
        let res = body.refresh();
        assert!(res.ok && res.state.ready, "failure mode {failure} must not block ready");
        assert!(body.refresh().calls == 0);
    }
}

#[test]
fn go2_stale_state_and_posture_modes() {
    let (mut body, sdk, telemetry) = make_mock_go2();
    assert!(body.refresh().ok);
    thread::sleep(Duration::from_millis(550));
    let stale = body.refresh();
    assert!(!stale.ok && stale.accepted && stale.transport_ok);
    assert_eq!(stale.error, "sport_state_stale");
    sdk.lock().unwrap().calls.clear();
    assert!(body
        .move_vel(Velocity {
            vx_mps: 0.5,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        })
        .accepted);
    assert_eq!(sdk.lock().unwrap().calls, vec!["move"]);
    assert!(body.act(BodyAction::Stand).accepted);
    assert!(body.stop().confirms_stop());
    sdk.lock().unwrap().enabled = true;
    telemetry.on_sport(default_go2_sport());
    sdk.lock().unwrap().calls.clear();
    assert!(body.refresh().ok);
    assert!(sdk.lock().unwrap().calls.is_empty());

    // Tilted attitude (e.g. steep stairs) is reported as telemetry only; Sport controller owns balance.
    telemetry.on_sport(Go2SportSample {
        roll: 0.65,
        pitch: 0.70,
        ..default_go2_sport()
    });
    assert!(body.health().healthy);
    assert!(body.refresh().state.ready);
    assert!(body
        .move_vel(Velocity {
            vx_mps: 0.2,
            vy_mps: 0.0,
            yaw_rps: 0.0,
        })
        .ok);

    // Posture mapping for Standing/Lying/Damping/Recovering/Sitting.
    telemetry.on_sport(default_go2_sport());
    assert!(body.health().healthy && body.refresh().state.ready);
    assert_eq!(body.state().posture, Posture::Standing);
    telemetry.on_sport(Go2SportSample {
        mode: 5,
        ..default_go2_sport()
    });
    assert_eq!(body.state().posture, Posture::Lying);
    telemetry.on_sport(Go2SportSample {
        mode: 7,
        ..default_go2_sport()
    });
    assert_eq!(body.state().posture, Posture::Damping);
    telemetry.on_sport(Go2SportSample {
        mode: 8,
        ..default_go2_sport()
    });
    assert_eq!(body.state().posture, Posture::Recovering);
    assert!(!body.refresh().state.ready);
    telemetry.on_sport(Go2SportSample {
        mode: 10,
        ..default_go2_sport()
    });
    assert_eq!(body.state().posture, Posture::Sitting);
}

#[test]
fn go2_joint_telemetry_order_dedup_nan_and_expiry() {
    let (body, sdk, telemetry) = make_mock_go2();
    assert!(body.joint_state().is_none());
    assert!(sdk.lock().unwrap().calls.is_empty());

    let mut sample = Go2LowSample {
        tick: 42,
        ..Go2LowSample::default()
    };
    for i in 0..12 {
        sample.q[i] = (i as f32) * 0.125 - 1.0;
        sample.dq[i] = (i as f32) * -0.25;
        sample.tau_est[i] = (i as f32) * 0.5;
    }

    let before = wall_epoch_s();
    telemetry.on_low(sample);
    let first = body.joint_state().expect("fresh LowState exposed");
    assert_eq!(first.robot_model, "go2");
    assert_eq!(first.names, GO2_JOINT_NAMES);
    assert_eq!(first.position.len(), 12);
    assert_eq!(first.velocity.len(), 12);
    assert_eq!(first.effort.len(), 12);
    for i in 0..12 {
        assert_eq!(first.position[i], f64::from(sample.q[i]));
        assert_eq!(first.velocity[i], f64::from(sample.dq[i]));
        assert_eq!(first.effort[i], f64::from(sample.tau_est[i]));
    }
    assert!(first.stamp_s >= before && first.stamp_s <= wall_epoch_s());

    // Duplicate tick must not refresh timestamp or overwrite joint values.
    sample.q[0] = 0.375;
    telemetry.on_low(sample);
    let dup = body.joint_state().unwrap();
    assert_eq!(dup.stamp_s, first.stamp_s);
    assert_eq!(dup.position[0], first.position[0]);

    // New tick captures updated sample.
    sample.tick = 43;
    telemetry.on_low(sample);
    let second = body.joint_state().unwrap();
    assert_eq!(second.position[0], 0.375);

    // Non-finite motor reading is ignored without refreshing timestamp.
    sample.tick = 44;
    sample.q[1] = f32::NAN;
    telemetry.on_low(sample);
    assert_eq!(body.joint_state().unwrap().stamp_s, second.stamp_s);

    // 500 ms expiry hides stale joint telemetry; duplicate old tick must not revive it.
    thread::sleep(Duration::from_millis(550));
    assert!(body.joint_state().is_none());
    sample.tick = 43;
    sample.q[1] = 0.5;
    telemetry.on_low(sample);
    assert!(body.joint_state().is_none());

    // Fresh tick recovers telemetry with zero motion calls.
    sample.tick = 45;
    telemetry.on_low(sample);
    assert!(body.joint_state().is_some());
    assert!(sdk.lock().unwrap().calls.is_empty());
}

// Go2 body state surfaces real roll/pitch degrees, recoverability, BMS, and motor temp telemetry.
#[test]
fn go2_hardware_telemetry_projection() {
    let (body, _sdk, telemetry) = make_mock_go2();
    // Roll 0.70 rad (~40.1 deg) exceeds 30 + 8 deg hard-roll bypass for immediate fault projection.
    telemetry.on_sport(Go2SportSample {
        roll: 0.70,
        pitch: 0.20,
        ..default_go2_sport()
    });
    let mut low = Go2LowSample {
        tick: 99,
        battery_soc_pct: 64.0,
        battery_voltage_v: 29.4,
        battery_current_a: -3.2,
        max_motor_temp_c: 52.5,
        bms_valid: 1,
        ..Go2LowSample::default()
    };
    low.q[0] = 0.1;
    telemetry.on_low(low);

    let st = body.state();
    assert!((st.telemetry.roll_deg.unwrap() - 0.70_f64.to_degrees()).abs() < 1e-4);
    assert!((st.telemetry.pitch_deg.unwrap() - 0.20_f64.to_degrees()).abs() < 1e-4);
    assert_eq!(st.telemetry.battery_soc_pct, Some(64.0));
    assert!((st.telemetry.battery_voltage_v.unwrap() - 29.4).abs() < 1e-4);
    assert!((st.telemetry.battery_current_a.unwrap() - (-3.2)).abs() < 1e-4);
    assert!((st.telemetry.max_motor_temp_c.unwrap() - 52.5).abs() < 1e-4);
}

// Full runner loop forwards Go2 velocity cleanly even on steep stair pitch/roll.
#[test]
fn go2_runner_forwards_velocity_under_tilt() {
    struct Go2TiltBus {
        host: String,
        running: Arc<AtomicBool>,
        sdk: Arc<Mutex<MockGo2State>>,
        delivered: bool,
        published: Vec<(ControlState, bool, Vec<&'static str>)>,
    }

    impl DriverBus for Go2TiltBus {
        fn host_boot_id(&self) -> &str {
            &self.host
        }
        fn matched_cmd_writers(&self) -> u32 {
            1
        }
        fn take_latest(&mut self) -> ReadResult {
            if self.delivered {
                return ReadResult::default();
            }
            self.delivered = true;
            ReadResult {
                latest: Some(make_sample("go2_tilt", &self.host, 0.25)),
                valid_samples: 1,
            }
        }
        fn take_posture_request(&mut self) -> Option<PostureRequest> {
            None
        }
        fn take_external(&mut self) -> ExternalRead {
            ExternalRead::default()
        }
        fn write_control_state(
            &mut self,
            state: &ControlState,
            zero_output: bool,
            _stamp_s: f64,
        ) -> bool {
            let calls = self.sdk.lock().unwrap().calls.clone();
            self.published.push((state.clone(), zero_output, calls));
            self.running.store(false, Ordering::SeqCst);
            true
        }
        fn write_posture_ack(&mut self, _ack: &PostureAck, _stamp_s: f64) -> bool {
            true
        }
        fn write_external_state(&mut self, _state: &ExternalState, _stamp_s: f64) -> bool {
            true
        }
        fn write_joint_state(&mut self, _state: &JointState) -> bool {
            true
        }
    }

    let (mut body, sdk, telemetry) = make_mock_go2();
    assert!(body.refresh().state.ready);
    telemetry.on_sport(Go2SportSample {
        roll: 39.0_f32.to_radians(),
        pitch: 0.0,
        ..default_go2_sport()
    });
    sdk.lock().unwrap().calls.clear();

    let running = Arc::new(AtomicBool::new(true));
    let mut bus = Go2TiltBus {
        host: "test-host".to_string(),
        running: Arc::clone(&running),
        sdk: Arc::clone(&sdk),
        delivered: false,
        published: Vec::new(),
    };
    let status_file = std::env::temp_dir()
        .join(format!("lt_go2_tilt_{}.json", steady_now_ns()))
        .to_string_lossy()
        .into_owned();
    let cfg = DriverConfig {
        robot: "go2".to_string(),
        network_interface: "eth0".to_string(),
        poll_hz: 50.0,
        limits: Limits {
            max_linear_mps: 1.0,
            max_angular_rps: 1.0,
            command_timeout_ns: 200_000_000,
        },
        reconnect_delay_ms: 1000,
        status_file: status_file.clone(),
        ..DriverConfig::default()
    };

    let res = run_driver_loop(&cfg, &mut body, &mut bus, &running);
    let _ = std::fs::remove_file(&status_file);
    assert!(res.is_ok(), "go2 tilt loop failed: {res:?}");

    let (ctrl, zero_out, calls) = bus
        .published
        .first()
        .expect("control state published");
    assert!(!*zero_out);
    assert!(ctrl.ready);
    assert_eq!(calls.as_slice(), &["move"]);
}

// Go2 inspect_control reports truthful motors_enabled=false and exact fsm in lying (5),
// damped (7), and sitting (10) states while CMD_STAND still succeeds in phase 0;
// mid-recovery (8) and stale telemetry fail closed.
#[test]
fn go2_stand_from_grounded_modes() {
    for (idx, (mode, expected_fsm)) in [(5u8, "lying"), (7, "damping"), (10, "sitting")]
        .into_iter()
        .enumerate()
    {
        let (mut body, sdk, telemetry) = make_mock_go2();
        telemetry.on_sport(Go2SportSample {
            mode,
            ..default_go2_sport()
        });
        let inspected = body.inspect_control();
        assert!(inspected.ok && inspected.transport_ok && inspected.state.connected);
        assert!(
            !inspected.state.motors_enabled,
            "Go2 mode={mode} must report motors_enabled=false"
        );
        assert!(!inspected.state.ready && !inspected.state.control_assured);
        assert_eq!(inspected.state.fsm, expected_fsm);
        assert_eq!(inspected.state.owner, "none");
        assert!(inspected.state.owner_id.is_empty());

        let mut posture = PostureControl::new();
        let req = PostureRequest {
            producer_boot_id: "nav-boot".to_string(),
            client_id: "operator".to_string(),
            request_id: format!("go2-stand-{idx}"),
            action: CMD_STAND,
            phase: 0,
            profile_name: String::new(),
            external_session_id: String::new(),
        };
        let reply = posture.request(&req, &mut BodyBridge::new(&mut body), "", false);
        assert!(
            reply.ack.final_result && reply.ack.accepted,
            "CMD_STAND from Go2 mode={mode} failed: {:?}",
            reply.ack
        );
        assert_eq!(reply.ack.reason, "body_action_accepted");
        assert_eq!(sdk.lock().unwrap().calls, vec!["stand_up"]);
    }

    // Recovery transition (mode=8) reports transitioning + motors_enabled=false and rejects stand.
    let (mut body, sdk, telemetry) = make_mock_go2();
    telemetry.on_sport(Go2SportSample {
        mode: 8,
        ..default_go2_sport()
    });
    let rec_inspected = body.inspect_control();
    assert!(rec_inspected.ok && rec_inspected.state.connected);
    assert!(!rec_inspected.state.motors_enabled);
    assert_eq!(rec_inspected.state.fsm, "transitioning");
    let mut posture = PostureControl::new();
    let rec_req = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "operator".to_string(),
        request_id: "go2-stand-rec".to_string(),
        action: CMD_STAND,
        phase: 0,
        profile_name: String::new(),
        external_session_id: String::new(),
    };
    let rec_reply = posture.request(&rec_req, &mut BodyBridge::new(&mut body), "", false);
    assert!(rec_reply.ack.final_result && !rec_reply.ack.accepted);
    assert_eq!(rec_reply.ack.reason, "body_transition_active");
    assert!(sdk.lock().unwrap().calls.is_empty());

    // Stale sport telemetry reports disconnected/unknown/motors_enabled=false and fails closed.
    thread::sleep(Duration::from_millis(550));
    let stale_inspected = body.inspect_control();
    assert!(!stale_inspected.ok && stale_inspected.transport_ok);
    assert!(!stale_inspected.state.connected && !stale_inspected.state.motors_enabled);
    assert_eq!(stale_inspected.state.fsm, "unknown");
    let stale_req = PostureRequest {
        request_id: "go2-stand-stale".to_string(),
        ..rec_req
    };
    let stale_reply =
        posture.request(&stale_req, &mut BodyBridge::new(&mut body), "", false);
    assert!(stale_reply.ack.final_result && !stale_reply.ack.accepted);
    assert_eq!(stale_reply.ack.reason, "sport_state_stale");
}

// Go2 CMD_SIT from standing (mode=1) succeeds after stop(): phase 0 asks for
// stop_required, phase 1 stops and sits.
#[test]
fn go2_sit_from_standing_after_stop() {
    let (mut body, sdk, telemetry) = make_mock_go2();
    assert!(body.refresh().ok);
    let ready_snap = body.inspect_control();
    assert!(ready_snap.ok && ready_snap.state.ready && ready_snap.state.motors_enabled);
    assert_eq!(ready_snap.state.fsm, "standing");
    assert_eq!(ready_snap.state.owner, "driver");
    assert_eq!(ready_snap.state.owner_id, K_DRIVER_MOTION_PRINCIPAL);

    assert!(body.stop().confirms_stop());
    telemetry.on_sport(Go2SportSample {
        mode: 1,
        ..default_go2_sport()
    });
    let stopped_snap = body.inspect_control();
    assert!(stopped_snap.ok && stopped_snap.state.ready && stopped_snap.state.motors_enabled);
    assert_eq!(stopped_snap.state.fsm, "standing");
    sdk.lock().unwrap().calls.clear();

    let mut posture = PostureControl::new();
    let p0 = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "operator".to_string(),
        request_id: "go2-sit-1".to_string(),
        action: CMD_SIT,
        phase: 0,
        profile_name: String::new(),
        external_session_id: String::new(),
    };
    let r0 = posture.request(&p0, &mut BodyBridge::new(&mut body), "", false);
    assert!(!r0.ack.final_result, "standing CMD_SIT must require stop phase: {:?}", r0.ack);
    assert_eq!(r0.ack.reason, "stop_required");

    let p1 = PostureRequest { phase: 1, ..p0 };
    let r1 = posture.request(&p1, &mut BodyBridge::new(&mut body), "nav-boot", true);
    assert!(
        r1.ack.final_result && r1.ack.accepted,
        "phase 1 CMD_SIT failed: {:?}",
        r1.ack
    );
    assert_eq!(r1.ack.reason, "body_action_accepted");
    assert_eq!(sdk.lock().unwrap().calls, vec!["stop", "sit"]);
}

// Polling inspect_control while posture_control holds motion after CMD_DAMP must keep
// motors_enabled=false and fsm="damping" rather than overwriting safety telemetry.
#[test]
fn go2_damp_keeps_motors_off() {
    let (mut body, sdk, telemetry) = make_mock_go2();
    assert!(body.refresh().ok);
    sdk.lock().unwrap().calls.clear();

    let mut posture = PostureControl::new();
    let damp_req = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "gateway-estop".to_string(),
        request_id: "go2-damp-1".to_string(),
        action: CMD_DAMP,
        phase: 0,
        profile_name: String::new(),
        external_session_id: String::new(),
    };
    let damp_reply = posture.request(&damp_req, &mut BodyBridge::new(&mut body), "", false);
    assert!(damp_reply.ack.final_result && damp_reply.ack.accepted);
    assert!(posture.holds_motion());

    telemetry.on_sport(Go2SportSample {
        mode: 7,
        ..default_go2_sport()
    });
    let inspected = body.inspect_control();
    assert!(inspected.ok && inspected.state.connected);
    assert!(!inspected.state.motors_enabled);
    assert!(!inspected.state.ready);
    assert_eq!(inspected.state.fsm, "damping");
    posture.observe_control(&body.state(), &inspected.state);
    assert!(posture.holds_motion());

    let stand_req = PostureRequest {
        request_id: "go2-stand-after-damp".to_string(),
        action: CMD_STAND,
        ..damp_req
    };
    let stand_reply =
        posture.request(&stand_req, &mut BodyBridge::new(&mut body), "", false);
    assert!(stand_reply.ack.final_result && stand_reply.ack.accepted);
    assert_eq!(sdk.lock().unwrap().calls, vec!["damp", "stand_up"]);
}

// ============================================================================
// Part 4: P0-01 / P0-03 / P0-04 DosoBody telemetry, online switch & CMD_DAMP tests
// ============================================================================

#[test]
fn doso_telemetry_math_helpers() {
    // Pure +15 deg roll around X axis: q = (cos(7.5 deg), sin(7.5 deg), 0, 0).
    let half = (15.0_f64.to_radians()) * 0.5;
    let (roll, pitch) = quaternion_to_roll_pitch_deg(half.cos(), half.sin(), 0.0, 0.0).unwrap();
    assert!((roll - 15.0).abs() < 1e-4, "roll={roll}");
    assert!(pitch.abs() < 1e-4, "pitch={pitch}");

    // Pure +20 deg pitch around Y axis: q = (cos(10 deg), 0, sin(10 deg), 0).
    let half_p = (20.0_f64.to_radians()) * 0.5;
    let (roll2, pitch2) =
        quaternion_to_roll_pitch_deg(half_p.cos(), 0.0, half_p.sin(), 0.0).unwrap();
    assert!(roll2.abs() < 1e-4, "roll2={roll2}");
    assert!((pitch2 - 20.0).abs() < 1e-4, "pitch2={pitch2}");
    assert!(quaternion_to_roll_pitch_deg(0.0, 0.0, 0.0, 0.0).is_none());

    // 14S battery voltage curve: 43.0V -> 0%, 50.9V -> 50%, 58.8V -> 100%.
    assert_eq!(estimate_battery_soc_pct(43.0), Some(0.0));
    assert_eq!(estimate_battery_soc_pct(50.9), Some(50.0));
    assert_eq!(estimate_battery_soc_pct(58.8), Some(100.0));
    assert_eq!(estimate_battery_soc_pct(0.0), None);
}

#[test]
fn doso_telemetry_pipeline_motors_voltage_imu_height() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        telemetry_unimplemented: false,
        query_owner: CONTROL_OWNER_NONE,
        motor_states: vec![
            MotorState {
                id: 1,
                online: true,
                status_code: 0,
                temperature: 48.5,
                voltage: 51.2,
                ..Default::default()
            },
            MotorState {
                id: 2,
                online: true,
                status_code: 0,
                temperature: 61.0,
                voltage: 50.9,
                ..Default::default()
            },
            MotorState {
                id: 3,
                online: false,
                status_code: 0x80,
                temperature: 99.0, // offline motor must be ignored
                voltage: 0.0,
                ..Default::default()
            },
        ],
        voltages: vec![51.4, 50.9, 51.2],
        imu_quat: Some(quat_from_rpy_deg(12.0, 0.0, 0.0)),
        body_height: Some(BodyHeightStatus {
            supported: true,
            current_height_m: 0.34,
            target_height_m: 0.34,
            min_height_m: 0.22,
            max_height_m: 0.44,
            rate_mps: 0.15,
        }),
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    let dl = Instant::now() + Duration::from_secs(3);
    loop {
        let inspected = client.inspect_control();
        assert!(inspected.ok && inspected.transport_ok);
        let st = client.state();
        if st.telemetry.max_motor_temp_c.is_some()
            && st.telemetry.battery_voltage_v.is_some()
            && st.telemetry.roll_deg.is_some()
            && st.height_available
        {
            assert!((st.telemetry.max_motor_temp_c.unwrap() - 61.0).abs() < 1e-4);
            assert!((st.telemetry.battery_voltage_v.unwrap() - 50.9).abs() < 1e-4);
            assert!((st.telemetry.battery_soc_pct.unwrap() - 50.0).abs() < 0.2);
            assert!((st.telemetry.roll_deg.unwrap() - 12.0).abs() < 1e-2);
            assert!(st.telemetry.pitch_deg.unwrap().abs() < 1e-2);
            assert!((st.height_m - 0.34).abs() < 1e-4);
            assert_eq!(st.telemetry.hw_estop_active, Some(false));
            assert_eq!(st.telemetry.fault_recoverable, Some(true));
            assert!(
                !inspected.state.body_height_active,
                "BodyHeightStatus.supported alone must not flag body_height_active"
            );
            assert_eq!(inspected.state.body_height_m, Some(0.34));
            assert!(!inspected.state.critical_fault);
            assert!(client.health().healthy);
            break;
        }
        assert!(Instant::now() < dl, "timed out waiting for async DosoBody telemetry");
        thread::sleep(Duration::from_millis(25));
    }

    // Active height mode in ProfileInfo flags body_height_active=true.
    let srv_h = TestBrainstemServer::start(MockBrainstemState {
        telemetry_unimplemented: false,
        query_owner: CONTROL_OWNER_NONE,
        active_mode_id: "height".to_string(),
        ..MockBrainstemState::default()
    });
    let mut client_h = srv_h.client();
    let dl_h = Instant::now() + Duration::from_secs(3);
    loop {
        let inspected = client_h.inspect_control();
        if inspected.state.body_height_active {
            break;
        }
        assert!(Instant::now() < dl_h, "timed out waiting for height mode body_height_active");
        thread::sleep(Duration::from_millis(25));
    }
}

#[test]
fn doso_telemetry_overtemp_and_fatal_motor_fault() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        telemetry_unimplemented: false,
        query_owner: CONTROL_OWNER_NONE,
        motor_states: vec![MotorState {
            id: 4,
            online: true,
            status_code: 0x20, // fatal overcurrent/MOS bit
            temperature: 86.0, // >= 85 C critical overtemp
            voltage: 49.0,
            errors: vec![0x20],
            ..Default::default()
        }],
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    let dl = Instant::now() + Duration::from_secs(3);
    loop {
        let inspected = client.inspect_control();
        if inspected.state.telemetry.max_motor_temp_c.is_some() {
            // Brainstem ControlStatus.critical_motor_fault is authoritative; driver surfaces
            // temperature and fatal error flags as telemetry without synthetic fault overrides.
            assert!((inspected.state.telemetry.max_motor_temp_c.unwrap() - 86.0).abs() < 1e-4);
            assert!(!inspected.state.critical_fault);
            assert_eq!(inspected.state.telemetry.fault_recoverable, Some(false));
            let h = client.health();
            assert!(h.healthy);
            assert_eq!(h.reason, "healthy");
            break;
        }
        assert!(Instant::now() < dl, "timed out waiting for motor fault telemetry");
        thread::sleep(Duration::from_millis(25));
    }
}

#[test]
fn doso_telemetry_unimplemented_does_not_block_control() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        telemetry_unimplemented: true,
        query_owner: CONTROL_OWNER_NONE,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    let t0 = Instant::now();
    let refreshed = client.refresh();
    assert!(refreshed.ok && refreshed.state.ready);
    let moved = client.move_vel(Velocity {
        vx_mps: 0.25,
        vy_mps: 0.0,
        yaw_rps: 0.0,
    });
    assert!(moved.ok && moved.accepted);
    assert!(
        t0.elapsed() < Duration::from_secs(2),
        "telemetry failures must never block control loop"
    );
}

#[test]
fn doso_cmd_damp_overrides_yunzhuo_owner() {
    let srv = TestBrainstemServer::start(MockBrainstemState {
        telemetry_unimplemented: false,
        fsm_kind: CMS_STATE_STANDING,
        motors_enabled: true,
        query_owner: CONTROL_OWNER_YUNZHUO,
        ..MockBrainstemState::default()
    });
    let mut client = srv.client();

    // CMD_DAMP via PostureControl must execute Brainstem Damp even if yunzhuo owns control.
    let mut posture = PostureControl::new();
    let damp_req = PostureRequest {
        producer_boot_id: "nav-boot".to_string(),
        client_id: "gateway-estop".to_string(),
        request_id: "damp-estop-1".to_string(),
        action: CMD_DAMP,
        phase: 0,
        profile_name: String::new(),
        external_session_id: String::new(),
    };
    let reply = posture.request(&damp_req, &mut BodyBridge::new(&mut client), "", false);
    assert!(reply.ack.final_result && reply.ack.accepted);
    assert_eq!(reply.ack.reason, "motors_damped");
    assert_eq!(srv.state.lock().unwrap().damp_calls, 1);
    assert_eq!(client.state().posture, Posture::Damping);
    assert_eq!(client.state().telemetry.hw_estop_active, Some(false));
}

#[test]
fn doso_motor_power_off_sends_lease_auth_headers_without_self_lockout() {
    let mut init = MockBrainstemState::default();
    init.query_owner = CONTROL_OWNER_GRPC;
    init.query_grpc_lease_active = true;
    init.require_control_auth_on_disable = true;
    let srv = TestBrainstemServer::start(init);
    let mut client = srv.client();

    let acquired = client.refresh();
    assert!(acquired.ok, "acquire failed: {:?}", acquired.error);

    let disabled = client.motor_power(false);
    assert!(disabled.ok && disabled.accepted && disabled.stop_confirmed, "disable failed: {:?}", disabled.error);
    let st = srv.state.lock().unwrap();
    assert_eq!(st.disable_calls, 1);
    assert_eq!(st.release_calls, 1);
    assert_eq!(st.last_disable_token.as_deref(), Some("test-token"));
    assert_eq!(st.last_disable_client_id.as_deref(), Some(K_DRIVER_MOTION_PRINCIPAL));
    assert!(!st.motors_enabled);
}

// DosoBody declares explicit motor_power control, so CMD_STAND must remain rejected with
// motors_disabled whenever motors_enabled is false (both grounded and damped).
#[test]
fn doso_stand_requires_motors() {
    for (idx, fsm_kind) in [CMS_STATE_GROUNDED, CMS_STATE_DAMPING].into_iter().enumerate() {
        let srv = TestBrainstemServer::start(MockBrainstemState {
            fsm_kind,
            motors_enabled: false,
            query_owner: CONTROL_OWNER_NONE,
            ..MockBrainstemState::default()
        });
        let mut client = srv.client();
        let mut posture = PostureControl::new();
        let req = PostureRequest {
            producer_boot_id: "nav-boot".to_string(),
            client_id: "operator".to_string(),
            request_id: format!("doso-stand-off-{idx}"),
            action: CMD_STAND,
            phase: 0,
            profile_name: String::new(),
            external_session_id: String::new(),
        };
        let reply = posture.request(&req, &mut BodyBridge::new(&mut client), "", false);
        assert!(reply.ack.final_result && !reply.ack.accepted);
        assert_eq!(reply.ack.reason, "motors_disabled");
        assert_eq!(srv.state.lock().unwrap().stand_calls, 0);
    }
}

// 3 consecutive Go2 RPC timeouts must not stack a blocking StopMove() inside stop_output.
#[test]
fn go2_rpc_timeout_no_stop_pileup() {
    struct TimeoutBus {
        host: String,
        running: Arc<AtomicBool>,
        published: Vec<ControlState>,
    }

    impl DriverBus for TimeoutBus {
        fn host_boot_id(&self) -> &str {
            &self.host
        }
        fn matched_cmd_writers(&self) -> u32 {
            1
        }
        fn take_latest(&mut self) -> ReadResult {
            ReadResult {
                latest: Some(make_sample("go2_timeout", &self.host, 0.2)),
                valid_samples: 1,
            }
        }
        fn take_posture_request(&mut self) -> Option<PostureRequest> {
            None
        }
        fn take_external(&mut self) -> ExternalRead {
            ExternalRead::default()
        }
        fn write_control_state(
            &mut self,
            state: &ControlState,
            _zero_output: bool,
            _stamp_s: f64,
        ) -> bool {
            self.published.push(state.clone());
            if (!state.control_assured && state.reason.starts_with("rpc_timeout"))
                || self.published.len() >= 20
            {
                self.running.store(false, Ordering::SeqCst);
            }
            true
        }
        fn write_posture_ack(&mut self, _ack: &PostureAck, _stamp_s: f64) -> bool {
            true
        }
        fn write_external_state(&mut self, _state: &ExternalState, _stamp_s: f64) -> bool {
            true
        }
        fn write_joint_state(&mut self, _state: &JointState) -> bool {
            true
        }
    }

    let (mut body, sdk, _) = make_mock_go2();
    assert!(body.refresh().state.ready);
    sdk.lock().unwrap().calls.clear();
    sdk.lock().unwrap().move_code = GO2_RPC_TIMEOUT;

    let running = Arc::new(AtomicBool::new(true));
    let mut bus = TimeoutBus {
        host: "test-host".to_string(),
        running: Arc::clone(&running),
        published: Vec::new(),
    };
    let status_file = std::env::temp_dir()
        .join(format!("lt_go2_timeout_{}.json", steady_now_ns()))
        .to_string_lossy()
        .into_owned();
    let cfg = DriverConfig {
        robot: "go2".to_string(),
        network_interface: "eth0".to_string(),
        poll_hz: 100.0,
        limits: Limits {
            max_linear_mps: 1.0,
            max_angular_rps: 1.0,
            command_timeout_ns: 450_000_000,
        },
        reconnect_delay_ms: 1000,
        status_file: status_file.clone(),
        ..DriverConfig::default()
    };

    let res = run_driver_loop(&cfg, &mut body, &mut bus, &running);
    let _ = std::fs::remove_file(&status_file);
    assert!(res.is_ok(), "go2 timeout loop failed: {res:?}");

    // 3 timed-out moves + 1 shutdown stop only — zero redundant stop_move inside stop_output.
    assert_eq!(sdk.lock().unwrap().calls, vec!["move", "move", "move", "stop"]);
    assert!(bus.published.iter().any(|s| s.control_assured && s.reason == "rpc_timeout"));
    assert!(bus.published.iter().any(|s| !s.control_assured && s.reason == "rpc_timeout:code=3104"));
}

// End-to-end runner + DosoBody + mock Thunder4 Brainstem: online standing flat -> stairs -> flat
// switch with zero SitDown/Disable calls, plus safe fallback when stairs is unavailable.
#[test]
fn doso_runner_flat_stairs_flat_and_fallback() {
    use crate::runtime::proto::{
        ROBOT_MODE_AVAILABILITY_AVAILABLE, ROBOT_MODE_KIND_LOCOMOTION_PROFILE,
    };

    struct ProfileLoopBus {
        host: String,
        running: Arc<AtomicBool>,
        phase: u8,
        req_requirement: Option<&'static str>,
        req_task: &'static str,
        saw_stairs_ready: bool,
        saw_flat_restored: bool,
        saw_unsupported: bool,
        stairs_ready_at: Option<Instant>,
        started: Instant,
    }

    impl DriverBus for ProfileLoopBus {
        fn host_boot_id(&self) -> &str {
            &self.host
        }
        fn matched_cmd_writers(&self) -> u32 {
            1
        }
        fn take_latest(&mut self) -> ReadResult {
            let vx = if self.phase == 0 || self.phase == 2 {
                0.2
            } else {
                0.0
            };
            ReadResult {
                latest: Some(make_sample("prof_e2e", &self.host, vx)),
                valid_samples: 1,
            }
        }
        fn take_profile_request(&mut self, _wall_s: f64) -> Option<ProfileRequest> {
            self.req_requirement.map(|r| ProfileRequest {
                task_id: self.req_task.to_string(),
                requirement: r.to_string(),
            })
        }
        fn take_posture_request(&mut self) -> Option<PostureRequest> {
            None
        }
        fn take_external(&mut self) -> ExternalRead {
            ExternalRead::default()
        }
        fn write_control_state(&mut self, _state: &ControlState, _zero: bool, _stamp: f64) -> bool {
            if self.started.elapsed() > Duration::from_secs(8) {
                self.running.store(false, Ordering::SeqCst);
            }
            true
        }
        fn write_profile_state(&mut self, state: &ProfileStatus, _stamp_s: f64) -> bool {
            match self.phase {
                0 if state.phase == "ready"
                    && state.requirement == "stairs_up"
                    && state.active_profile == "thunder_stairs_v0_0_13" =>
                {
                    self.saw_stairs_ready = true;
                    self.stairs_ready_at = Some(Instant::now());
                    self.phase = 1;
                    // Immediately probe restore -> cancelled back to stairs_up mid-landing.
                    self.req_requirement = Some("restore");
                }
                1 => {
                    if let Some(t0) = self.stairs_ready_at {
                        if t0.elapsed() >= Duration::from_millis(250) && self.req_requirement == Some("restore") {
                            // Mid-landing jitter returns to stairs_up before debounce/dwell completes.
                            self.req_requirement = Some("stairs_up");
                        } else if t0.elapsed() >= Duration::from_millis(600) {
                            // Now enter flat upper landing and sustain restore.
                            self.phase = 2;
                            self.req_requirement = Some("restore");
                        }
                    }
                }
                2 if state.phase == "ready"
                    && state.requirement == "restore"
                    && state.active_profile == "thunder_flat_v1_0_0" =>
                {
                    self.saw_flat_restored = true;
                    self.running.store(false, Ordering::SeqCst);
                }
                10 if state.phase == "unsupported"
                    && state.reason == "stair_profile_not_installed" =>
                {
                    self.saw_unsupported = true;
                    self.running.store(false, Ordering::SeqCst);
                }
                _ => {}
            }
            true
        }
        fn write_posture_ack(&mut self, _: &PostureAck, _: f64) -> bool {
            true
        }
        fn write_external_state(&mut self, _: &ExternalState, _: f64) -> bool {
            true
        }
        fn write_joint_state(&mut self, _: &JointState) -> bool {
            true
        }
    }

    // Subcase A: Full online flat -> stairs -> flat on Thunder4-style Brainstem.
    let srv = TestBrainstemServer::start(MockBrainstemState {
        telemetry_unimplemented: false,
        fsm_kind: CMS_STATE_STANDING,
        motors_enabled: true,
        query_owner: CONTROL_OWNER_NONE,
        profile: "thunder_flat_v1_0_0".to_string(),
        active_mode_id: "flat".to_string(),
        allow_standing_profile_switch: true,
        mode_capabilities: vec![
            RobotModeCapability {
                id: "flat".to_string(),
                kind: ROBOT_MODE_KIND_LOCOMOTION_PROFILE,
                availability: ROBOT_MODE_AVAILABILITY_AVAILABLE,
                profile_id: "thunder_flat_v1_0_0".to_string(),
                ..Default::default()
            },
            RobotModeCapability {
                id: "stairs".to_string(),
                kind: ROBOT_MODE_KIND_LOCOMOTION_PROFILE,
                availability: ROBOT_MODE_AVAILABILITY_AVAILABLE,
                profile_id: "thunder_stairs_v0_0_13".to_string(),
                ..Default::default()
            },
        ],
        ..MockBrainstemState::default()
    });
    let mut body = srv.client();
    let status_file = std::env::temp_dir()
        .join(format!("lt_prof_e2e_{}.json", steady_now_ns()))
        .to_string_lossy()
        .into_owned();
    let cfg = DriverConfig {
        robot: "doso".to_string(),
        poll_hz: 50.0,
        stairs_up_profile: "stairs".to_string(),
        stairs_down_profile: "stairs".to_string(),
        status_file: status_file.clone(),
        ..DriverConfig::default()
    };
    let running = Arc::new(AtomicBool::new(true));
    let mut bus = ProfileLoopBus {
        host: "test-host".to_string(),
        running: Arc::clone(&running),
        phase: 0,
        req_requirement: Some("stairs_up"),
        req_task: "goal-stair-1",
        saw_stairs_ready: false,
        saw_flat_restored: false,
        saw_unsupported: false,
        stairs_ready_at: None,
        started: Instant::now(),
    };
    assert!(run_driver_loop(&cfg, &mut body, &mut bus, &running).is_ok());
    let _ = std::fs::remove_file(&status_file);
    assert!(bus.saw_stairs_ready, "never reached stairs ready");
    assert!(bus.saw_flat_restored, "never restored back to flat");
    let st = srv.state.lock().unwrap();
    assert_eq!(st.switch_calls, 2, "mid-landing jitter must not trigger extra switches");
    assert_eq!(st.sit_calls, 0, "online Brainstem switch must stay standing");
    assert_eq!(st.disable_calls, 0, "online Brainstem switch must keep motors enabled");
    assert_eq!(st.profile, "thunder_flat_v1_0_0");
    assert_eq!(st.active_mode_id, "flat");
    drop(st);

    // Subcase B: Brainstem without stairs profile falls back safely to unsupported.
    let srv_fb = TestBrainstemServer::start(MockBrainstemState {
        telemetry_unimplemented: false,
        fsm_kind: CMS_STATE_STANDING,
        motors_enabled: true,
        query_owner: CONTROL_OWNER_NONE,
        profile: "thunder_flat_v1_0_0".to_string(),
        active_mode_id: "flat".to_string(),
        allow_standing_profile_switch: true,
        mode_capabilities: vec![RobotModeCapability {
            id: "flat".to_string(),
            kind: ROBOT_MODE_KIND_LOCOMOTION_PROFILE,
            availability: ROBOT_MODE_AVAILABILITY_AVAILABLE,
            profile_id: "thunder_flat_v1_0_0".to_string(),
            ..Default::default()
        }],
        ..MockBrainstemState::default()
    });
    let mut body_fb = srv_fb.client();
    let status_fb = std::env::temp_dir()
        .join(format!("lt_prof_fb_{}.json", steady_now_ns()))
        .to_string_lossy()
        .into_owned();
    let cfg_fb = DriverConfig {
        status_file: status_fb.clone(),
        ..cfg
    };
    let running_fb = Arc::new(AtomicBool::new(true));
    let mut bus_fb = ProfileLoopBus {
        host: "test-host".to_string(),
        running: Arc::clone(&running_fb),
        phase: 10,
        req_requirement: Some("stairs_up"),
        req_task: "goal-stair-fb",
        saw_stairs_ready: false,
        saw_flat_restored: false,
        saw_unsupported: false,
        stairs_ready_at: None,
        started: Instant::now(),
    };
    assert!(run_driver_loop(&cfg_fb, &mut body_fb, &mut bus_fb, &running_fb).is_ok());
    let _ = std::fs::remove_file(&status_fb);
    assert!(bus_fb.saw_unsupported, "missing stairs profile must report unsupported");
    assert_eq!(srv_fb.state.lock().unwrap().switch_calls, 0);
}
