use super::*;
use lingtu_nav_rt::navd::OperatorAuthority;
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::session::BusSession;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::thread;

fn test_cfg(domain_id: i32, connect: Vec<String>) -> CliConfig {
    CliConfig {
        domain_id,
        connect,
        speed: 0.4,
        turn_rate: 0.5,
        rate_hz: 50.0,
        poll_hz: 100.0,
        input_timeout_ms: 350,
        lease_ttl_ms: 1500,
        ack_timeout_ms: 3000,
        status_timeout_ms: 1000,
        source_id: "test-keyboard".into(),
    }
}

#[test]
fn key_mapping_gears_and_diagonal_norm() {
    let mut st = KeyboardState::new(0.4, 0.7);
    assert_eq!(st.command(true, KeyBits::default()), TwistCmd::ZERO);
    assert_eq!(
        st.command(true, KeyBits(KeyBits::W)),
        TwistCmd {
            vx: 0.4,
            vy: 0.0,
            wz: 0.0
        }
    );
    assert_eq!(
        st.command(true, KeyBits(KeyBits::A)),
        TwistCmd {
            vx: 0.0,
            vy: 0.4,
            wz: 0.0
        }
    );
    assert_eq!(
        st.command(true, KeyBits(KeyBits::Q)),
        TwistCmd {
            vx: 0.0,
            vy: 0.0,
            wz: 0.7
        }
    );
    // Shift halves active speed within cap.
    let slow = st.command(true, KeyBits(KeyBits::W | KeyBits::SHIFT));
    assert!((slow.vx - 0.2).abs() < 1e-12);
    // Gear 1 scales to 40%, Gear 2 to 70%, Gear 3 back to 100%.
    let g1 = st.command(true, KeyBits(KeyBits::GEAR1 | KeyBits::W));
    assert!((g1.vx - 0.16).abs() < 1e-12);
    let g2 = st.command(true, KeyBits(KeyBits::GEAR2 | KeyBits::Q));
    assert!((g2.wz - 0.49).abs() < 1e-12);
    let g3 = st.command(true, KeyBits(KeyBits::GEAR3 | KeyBits::W));
    assert!((g3.vx - 0.4).abs() < 1e-12);
    // Opposite keys cancel.
    assert_eq!(
        st.command(true, KeyBits(KeyBits::MOTION_MASK)),
        TwistCmd::ZERO
    );
    // Diagonal speed stays capped to requested speed.
    let diag = st.command(true, KeyBits(KeyBits::W | KeyBits::A));
    assert!((diag.vx - diag.vy).abs() < 1e-12);
    assert!((diag.vx.hypot(diag.vy) - 0.4).abs() < 1e-12);
    assert_eq!(diag.wz, 0.0);
}

#[test]
fn arming_requires_release_after_start_focus_loss_and_space() {
    let mut st = KeyboardState::new(0.2, 0.35);
    assert_eq!(st.command(true, KeyBits(KeyBits::W)), TwistCmd::ZERO);
    assert_eq!(st.command(true, KeyBits::default()), TwistCmd::ZERO);
    assert_eq!(st.command(true, KeyBits(KeyBits::W)).vx, 0.2);

    // Focus loss disarms until keys are observed released while focused.
    assert_eq!(st.command(false, KeyBits(KeyBits::W)), TwistCmd::ZERO);
    assert_eq!(st.command(true, KeyBits(KeyBits::W)), TwistCmd::ZERO);
    assert_eq!(st.command(true, KeyBits::default()), TwistCmd::ZERO);
    assert_eq!(st.command(true, KeyBits(KeyBits::A)).vy, 0.2);

    // Space disarms immediately.
    assert_eq!(
        st.command(true, KeyBits(KeyBits::SPACE | KeyBits::A)),
        TwistCmd::ZERO
    );
    assert_eq!(st.command(true, KeyBits(KeyBits::A)), TwistCmd::ZERO);
}

#[test]
fn parse_cli_shorthand_and_validation() {
    let args: Vec<String> = [
        "--domain-id",
        "0",
        "--robot",
        "192.168.66.13",
        "--speed",
        "0.5",
        "--turn-rate",
        "0.6",
        "--status-timeout-ms",
        "1200",
    ]
    .iter()
    .map(|s| (*s).to_owned())
    .collect();
    let cfg = parse_cli(&args).expect("parse ok").expect("some cfg");
    assert_eq!(cfg.domain_id, 0);
    assert_eq!(cfg.connect, vec!["udp/192.168.66.13:17447"]);
    assert_eq!(cfg.speed, 0.5);
    assert_eq!(cfg.turn_rate, 0.6);
    assert_eq!(cfg.rate_hz, DEFAULT_RATE_HZ);
    assert_eq!(cfg.status_timeout_ms, 1200);

    let missing_domain = vec!["--robot".to_owned(), "192.168.66.13".to_owned()];
    assert!(parse_cli(&missing_domain).is_err());

    let bad_domain = vec!["--domain-id".to_owned(), "999".to_owned()];
    assert!(parse_cli(&bad_domain).is_err());
}

struct ScriptedKeys {
    frames: VecDeque<(bool, KeyBits)>,
}

impl KeySource for ScriptedKeys {
    fn snapshot(&mut self) -> (bool, KeyBits) {
        self.frames
            .pop_front()
            .unwrap_or((true, KeyBits(KeyBits::ESC)))
    }
}

// Verifies sample_stale disarms without calling reclaim, and Lost retries reclaim
// on temporary failure instead of crashing the keyboard loop.
#[test]
fn stale_disarms_locally_and_lost_retries_reclaim() {
    struct FlakySink {
        events: VecDeque<AuthorityEvent>,
        submitted: Vec<(TwistCmd, bool)>,
        reclaim_calls: usize,
    }
    impl MotionSink for FlakySink {
        fn submit(&mut self, cmd: TwistCmd, deadman: bool) {
            self.submitted.push((cmd, deadman));
        }
        fn poll_authority(&mut self) -> AuthorityEvent {
            self.events.pop_front().unwrap_or(AuthorityEvent::Ok)
        }
        fn reclaim(&mut self, _reason: &str) -> Result<(), String> {
            self.reclaim_calls += 1;
            if self.reclaim_calls == 1 {
                Err("operator control action=1 ACK timed out".into())
            } else {
                Ok(())
            }
        }
    }

    let mut keys = ScriptedKeys {
        frames: VecDeque::from([
            (true, KeyBits::default()),      // armed
            (true, KeyBits(KeyBits::W)),     // drive
            (true, KeyBits(KeyBits::W)),     // Stale hits -> disarmed, zero sent
            (true, KeyBits::default()),      // re-armed without reclaim
            (true, KeyBits(KeyBits::W)),     // drive again
            (true, KeyBits::default()),      // Lost hits -> reclaim #1 fails -> stays alive
            (true, KeyBits(KeyBits::ESC)),   // clean user exit while reconnecting
        ]),
    };
    let mut sink = FlakySink {
        events: VecDeque::from([
            AuthorityEvent::Ok,
            AuthorityEvent::Ok,
            AuthorityEvent::Stale,
            AuthorityEvent::Ok,
            AuthorityEvent::Ok,
            AuthorityEvent::Lost("link_timeout".into()),
            AuthorityEvent::Ok,
        ]),
        submitted: Vec::new(),
        reclaim_calls: 0,
    };
    let mut state = KeyboardState::new(0.4, 0.5);
    let mut timing = KeyboardTiming::default();
    let cfg = test_cfg(0, Vec::new());
    let stop = AtomicBool::new(false);

    let outcome =
        run_keyboard_loop(&mut keys, &mut sink, &mut state, &cfg, &stop, &mut timing, false)
            .expect("loop stays alive across transient reclaim failure");
    assert_eq!(outcome, LoopOutcome::UserExit);
    assert_eq!(sink.reclaim_calls, 1);
    assert!(
        sink.submitted.iter().any(|(c, d)| (c.vx - 0.4).abs() < 1e-6 && *d),
        "expected motion sample before and after stale recovery"
    );
}

// Verifies releasing a movement key schedules a redundant zero packet 10 ms later
// even when the keepalive period is much longer (50 ms).
#[test]
fn stop_edge_emits_redundant_zero_burst() {
    struct RecordingSink {
        submitted: Vec<TwistCmd>,
    }
    impl MotionSink for RecordingSink {
        fn submit(&mut self, cmd: TwistCmd, _deadman: bool) {
            self.submitted.push(cmd);
        }
        fn poll_authority(&mut self) -> AuthorityEvent {
            AuthorityEvent::Ok
        }
        fn reclaim(&mut self, _reason: &str) -> Result<(), String> {
            Ok(())
        }
    }

    let mut keys = ScriptedKeys {
        frames: VecDeque::from([
            (true, KeyBits::default()),
            (true, KeyBits(KeyBits::W)),
            (true, KeyBits::default()), // stop edge -> immediate zero
            (true, KeyBits::default()), // +10 ms -> redundant zero burst
            (true, KeyBits(KeyBits::ESC)),
        ]),
    };
    let mut sink = RecordingSink {
        submitted: Vec::new(),
    };
    let mut cfg = test_cfg(0, Vec::new());
    cfg.rate_hz = 10.0; // 100 ms keepalive so only stop-edge + 10 ms burst can fire
    let mut state = KeyboardState::new(0.4, 0.5);
    let mut timing = KeyboardTiming::default();
    let stop = AtomicBool::new(false);

    let _ = run_keyboard_loop(&mut keys, &mut sink, &mut state, &cfg, &stop, &mut timing, false)
        .expect("loop ok");

    let pos_idx = sink
        .submitted
        .iter()
        .position(|c| (c.vx - 0.4).abs() < 1e-6)
        .expect("saw non-zero drive");
    // After the drive sample: stop-edge zero, 10 ms burst zero, and ESC exit zero.
    let zeros_after = sink.submitted[pos_idx + 1..]
        .iter()
        .filter(|c| c.is_zero())
        .count();
    assert!(
        zeros_after >= 3,
        "expected stop-edge + redundant burst + exit zeros, got {:?}",
        sink.submitted
    );
}

// End-to-end Zenoh UDP test against real OperatorAuthority:
// 1. Pre-CLAIM TRANSIENT_LOCAL status from another source is ignored (no false preemption).
// 2. CLAIM, assisted-mode sample delivery, focus-loss zeroing, and confirmed HOLD/RELEASE stop.
// 3. Physical RC preemption exits cleanly with close_confirmed() == Ok(()).
#[test]
fn zenoh_udp_roundtrip_stale_replay_drive_and_rc_preemption() {
    let probe = std::net::UdpSocket::bind("127.0.0.1:0").expect("bind ephemeral udp");
    let port = probe.local_addr().expect("local addr").port();
    drop(probe);

    let domain = 199;
    let udp_locator = format!("udp/127.0.0.1:{port}");
    let server_json = format!(
        r#"{{
            scouting: {{ multicast: {{ enabled: false }}, gossip: {{ enabled: false }} }},
            transport: {{ shared_memory: {{ enabled: false }} }},
            listen: {{ endpoints: ["{udp_locator}"] }}
        }}"#
    );
    let server_bus = BusSession::open(domain, Some(&server_json)).expect("open server bus");
    let ctrl_sub = server_bus
        .declare_typed_subscriber::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )
        .expect("ctrl sub");
    let sample_sub = server_bus
        .declare_typed_subscriber::<msg::OperatorMotionSample>(
            topics::OPERATOR_MOTION_SAMPLE.wire_key,
            topics::OPERATOR_MOTION_SAMPLE.qos,
        )
        .expect("sample sub");
    let ack_pub = server_bus
        .declare_typed_publisher::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )
        .expect("ack pub");
    let status_pub = server_bus
        .declare_typed_publisher::<msg::OperatorMotionStatus>(
            topics::OPERATOR_MOTION_STATUS.wire_key,
            topics::OPERATOR_MOTION_STATUS.qos,
        )
        .expect("status pub");

    // Pre-populate TRANSIENT_LOCAL status with a previous web:teleop owner at seq=10
    // before the keyboard client even connects.
    let mut stale_pre_claim = msg::OperatorMotionStatus::default();
    stale_pre_claim.has_active_authority = true;
    stale_pre_claim.active_source_id = "web:teleop".to_owned();
    stale_pre_claim.active_source_epoch = 1;
    stale_pre_claim.final_output_sequence = 10;
    let _ = status_pub.publish(&stale_pre_claim);

    let server_done = Arc::new(AtomicBool::new(false));
    let srv_done_flag = Arc::clone(&server_done);
    let trigger_rc = Arc::new(AtomicBool::new(false));
    let srv_trigger_rc = Arc::clone(&trigger_rc);
    let seen_samples = Arc::new(Mutex::new(Vec::<(f64, f64, f64, bool)>::new()));
    let srv_samples = Arc::clone(&seen_samples);
    let final_has_auth = Arc::new(AtomicBool::new(true));
    let srv_final_auth = Arc::clone(&final_has_auth);

    let server_thread = thread::spawn(move || {
        let mut auth = OperatorAuthority::default();
        let start = Instant::now();
        let mut out_seq = 10u64;
        let mut rc_injected = false;
        while !srv_done_flag.load(Ordering::Relaxed) {
            let now_s = start.elapsed().as_secs_f64();
            while let Ok(Some((ctrl, _))) = ctrl_sub.take() {
                // Mirror navd: ACK carries current out_seq, then tick increments out_seq
                // before publishing the updated OperatorMotionStatus.
                let ack = auth.handle_control(
                    &ctrl,
                    now_s,
                    enums::NavigationControlMode::TELEOP_AVOID,
                    true,
                    false,
                    out_seq,
                );
                let _ = ack_pub.publish(&ack);
                out_seq += 1;
                let _ = status_pub.publish(&auth.status_msg(
                    Default::default(),
                    Default::default(),
                    out_seq,
                ));
            }
            while let Ok(Some((sample, _))) = sample_sub.take() {
                auth.handle_sample(&sample, now_s, 0.35, false);
                if let Ok(mut guard) = srv_samples.lock() {
                    guard.push((
                        sample.velocity.linear.x,
                        sample.velocity.linear.y,
                        sample.velocity.angular.z,
                        sample.manual_mode,
                    ));
                }
            }
            if !rc_injected && srv_trigger_rc.load(Ordering::Relaxed) {
                rc_injected = true;
                let rc_claim = msg::OperatorMotionControl {
                    source_id: "yunzhuo:rc".to_owned(),
                    source_epoch: 999,
                    source_sequence: 1,
                    request_id: "rc-1".to_owned(),
                    action: enums::OperatorMotionAction::CLAIM,
                    lease_ttl_ms: 1500,
                    ..Default::default()
                };
                let _ = auth.handle_control(
                    &rc_claim,
                    now_s,
                    enums::NavigationControlMode::TELEOP_AVOID,
                    true,
                    false,
                    out_seq,
                );
                out_seq += 1;
                let _ = status_pub.publish(&auth.status_msg(
                    Default::default(),
                    Default::default(),
                    out_seq,
                ));
            }
            thread::sleep(Duration::from_millis(5));
        }
        srv_final_auth.store(auth.has_authority, Ordering::Relaxed);
    });

    let cfg = test_cfg(domain, vec![udp_locator.clone()]);
    let mut stream = NativeOperatorStream::open(&cfg).expect("claim over udp");
    let mut keys = ScriptedKeys {
        frames: VecDeque::from([
            (true, KeyBits(KeyBits::W)),   // startup held key -> ignored (0)
            (true, KeyBits::default()),    // armed
            (true, KeyBits(KeyBits::W)),   // forward 0.4
            (true, KeyBits(KeyBits::W)),   // hold forward
            (false, KeyBits(KeyBits::W)),  // focus loss -> 0 + disarm
            (true, KeyBits(KeyBits::W)),   // still disarmed -> 0
            (true, KeyBits::default()),    // re-armed
            (true, KeyBits(KeyBits::A)),   // sideways 0.4
            (true, KeyBits(KeyBits::ESC)), // exit
        ]),
    };
    let stop = AtomicBool::new(false);
    let mut state = KeyboardState::new(cfg.speed, cfg.turn_rate);
    let mut timing = KeyboardTiming::default();
    let outcome =
        run_keyboard_loop(&mut keys, &mut stream, &mut state, &cfg, &stop, &mut timing, false)
            .expect("loop ok despite pre-CLAIM web:teleop TRANSIENT_LOCAL replay");
    assert_eq!(outcome, LoopOutcome::UserExit);
    stream.close_confirmed("test_done").expect("confirmed stop");

    // Second session: trigger physical RC preemption and verify close_confirmed succeeds.
    let mut stream2 = NativeOperatorStream::open(&cfg).expect("second claim");
    trigger_rc.store(true, Ordering::Relaxed);
    let mut wait_keys = ScriptedKeys {
        frames: VecDeque::from(vec![(true, KeyBits::default()); 60]),
    };
    let mut state2 = KeyboardState::new(cfg.speed, cfg.turn_rate);
    let mut timing2 = KeyboardTiming::default();
    let outcome2 = run_keyboard_loop(
        &mut wait_keys,
        &mut stream2,
        &mut state2,
        &cfg,
        &stop,
        &mut timing2,
        false,
    )
    .expect("preemption handled cleanly");
    assert_eq!(outcome2, LoopOutcome::Preempted("yunzhuo:rc".to_owned()));
    stream2.mark_preempted();
    stream2
        .close_confirmed("keyboard_preempted")
        .expect("preempted close must not fail with not_authority_owner");

    thread::sleep(Duration::from_millis(20));
    server_done.store(true, Ordering::Relaxed);
    server_thread.join().expect("server thread join");

    assert!(
        final_has_auth.load(Ordering::Relaxed),
        "physical RC authority must remain intact after keyboard exits"
    );
    let samples = seen_samples.lock().unwrap();
    assert!(
        samples.iter().all(|s| !s.3),
        "manual_mode must always be false"
    );
    assert!(
        samples.iter().any(|s| (s.0 - 0.4).abs() < 1e-6),
        "expected forward sample 0.4 over UDP, got {samples:?}"
    );
    assert!(
        samples.iter().any(|s| (s.1 - 0.4).abs() < 1e-6),
        "expected sideways sample 0.4 over UDP, got {samples:?}"
    );
}

#[test]
fn hud_line_fits_80_columns() {
    let st = KeyboardState::new(0.5, 0.6);
    let now = Instant::now();
    let status = StatusSnapshot {
        final_cmd: TwistCmd {
            vx: 0.35,
            vy: -0.10,
            wz: 0.45,
        },
        gate_reason: "sample_stale".to_owned(),
        last_rx: Some(now),
    };
    let line = format_hud_line(
        true,
        false,
        false,
        true,
        &st,
        TwistCmd {
            vx: 0.50,
            vy: 0.0,
            wz: -0.60,
        },
        &status,
        "",
        now,
    );
    assert!(
        line.len() <= 78,
        "HUD line exceeds 78 chars ({}): {line}",
        line.len()
    );
}

// Peer software preemption yields quietly instead of exiting, and reclaims on focus return.
#[test]
fn software_preemption_yields_and_reclaims_on_focus_return() {
    struct YieldSink {
        events: VecDeque<AuthorityEvent>,
        reclaims: u32,
        submitted: Vec<TwistCmd>,
    }
    impl MotionSink for YieldSink {
        fn submit(&mut self, cmd: TwistCmd, _deadman: bool) {
            self.submitted.push(cmd);
        }
        fn poll_authority(&mut self) -> AuthorityEvent {
            self.events.pop_front().unwrap_or(AuthorityEvent::Ok)
        }
        fn reclaim(&mut self, _reason: &str) -> Result<(), String> {
            self.reclaims += 1;
            Ok(())
        }
    }

    let mut keys = ScriptedKeys {
        frames: VecDeque::from([
            (true, KeyBits::default()),       // armed
            (false, KeyBits::default()),      // unfocused + peer preempted -> yield, no reclaim
            (false, KeyBits::default()),      // still unfocused -> must NOT reclaim
            (true, KeyBits::default()),       // focus regained -> reclaim once
            (true, KeyBits(KeyBits::ESC)),    // exit cleanly
        ]),
    };
    let mut sink = YieldSink {
        events: VecDeque::from([
            AuthorityEvent::Ok,
            AuthorityEvent::Preempted("web:42".to_owned()),
            AuthorityEvent::Ok,
            AuthorityEvent::Ok,
            AuthorityEvent::Ok,
        ]),
        reclaims: 0,
        submitted: Vec::new(),
    };
    let cfg = test_cfg(0, Vec::new());
    let mut state = KeyboardState::new(0.4, 0.5);
    let mut timing = KeyboardTiming::default();
    let stop = AtomicBool::new(false);

    let outcome =
        run_keyboard_loop(&mut keys, &mut sink, &mut state, &cfg, &stop, &mut timing, false)
            .expect("loop ok");
    assert_eq!(outcome, LoopOutcome::UserExit);
    assert_eq!(sink.reclaims, 1, "should reclaim exactly once on focus return");
}
