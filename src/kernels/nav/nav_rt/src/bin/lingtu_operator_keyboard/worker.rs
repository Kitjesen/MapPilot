use std::io::{self, Write};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use lingtu_nav_rt::client::{make_request_id, now_header, now_unix_ns};
use lingtu_zenoh_bus::generated::{enums, messages as msg, topics};
use lingtu_zenoh_bus::{BusSession, TypedPublisher, TypedSubscriber};

use super::*;

#[derive(Debug)]
pub(super) struct LatestSampleSlot {
    pub(super) cmd: TwistCmd,
    pub(super) deadman: bool,
    pub(super) generation: u64,
    pub(super) shutdown: bool,
}

#[derive(Debug)]
pub(super) struct WorkerStats {
    pub(super) samples_published: AtomicU64,
    pub(super) max_publish_us: AtomicU64,
}

impl WorkerStats {
    pub(super) fn new() -> Self {
        Self {
            samples_published: AtomicU64::new(0),
            max_publish_us: AtomicU64::new(0),
        }
    }

    pub(super) fn record_publish(&self, elapsed: Duration) {
        self.samples_published.fetch_add(1, Ordering::Relaxed);
        let us = elapsed.as_micros().min(u128::from(u64::MAX)) as u64;
        self.max_publish_us.fetch_max(us, Ordering::Relaxed);
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) enum AuthorityEvent {
    Ok,
    Stale,
    Preempted(String),
    Lost(String),
}

pub(super) fn is_physical_rc_source(source_id: &str) -> bool {
    let lower = source_id.trim().to_ascii_lowercase();
    lower.starts_with("yunzhuo:") || lower == "yunzhuo"
}

pub(super) struct NativeOperatorStream {
    pub(super) _session: BusSession,
    pub(super) ctrl_pub: TypedPublisher<msg::OperatorMotionControl>,
    pub(super) ack_sub: TypedSubscriber<msg::OperatorMotionAck>,
    pub(super) status_sub: TypedSubscriber<msg::OperatorMotionStatus>,
    pub(super) source_id: String,
    pub(super) source_epoch: Arc<AtomicU64>,
    pub(super) ctrl_seq: Arc<AtomicU64>,
    pub(super) lease_ttl_ms: u32,
    pub(super) ack_timeout: Duration,
    pub(super) status_timeout: Duration,
    pub(super) claim_output_seq: u64,
    pub(super) saw_own_status: bool,
    pub(super) last_status_rx: Instant,
    pub(super) status_snapshot: StatusSnapshot,
    pub(super) slot: Arc<(Mutex<LatestSampleSlot>, Condvar)>,
    pub(super) worker_stats: Arc<WorkerStats>,
    pub(super) worker: Option<JoinHandle<()>>,
    pub(super) claimed: bool,
    pub(super) closed: bool,
}

impl NativeOperatorStream {
    pub(super) fn open(cfg: &CliConfig) -> Result<Self, String> {
        let session = if cfg.connect.is_empty() {
            BusSession::open(cfg.domain_id, None)?
        } else {
            BusSession::open_remote(cfg.domain_id, &cfg.connect)?
        };
        let ctrl_pub = session.declare_typed_publisher::<msg::OperatorMotionControl>(
            topics::OPERATOR_MOTION_CONTROL.wire_key,
            topics::OPERATOR_MOTION_CONTROL.qos,
        )?;
        let sample_pub = session.declare_typed_publisher::<msg::OperatorMotionSample>(
            topics::OPERATOR_MOTION_SAMPLE.wire_key,
            topics::OPERATOR_MOTION_SAMPLE.qos,
        )?;
        let ack_sub = session.declare_typed_subscriber::<msg::OperatorMotionAck>(
            topics::OPERATOR_MOTION_ACK.wire_key,
            topics::OPERATOR_MOTION_ACK.qos,
        )?;
        let status_sub = session.declare_typed_subscriber::<msg::OperatorMotionStatus>(
            topics::OPERATOR_MOTION_STATUS.wire_key,
            topics::OPERATOR_MOTION_STATUS.qos,
        )?;

        let source_epoch = Arc::new(AtomicU64::new(now_unix_ns().max(1)));
        let ctrl_seq = Arc::new(AtomicU64::new(1));
        let slot = Arc::new((
            Mutex::new(LatestSampleSlot {
                cmd: TwistCmd::ZERO,
                deadman: true,
                generation: 0,
                shutdown: false,
            }),
            Condvar::new(),
        ));
        let worker_stats = Arc::new(WorkerStats::new());

        // Dedicated non-blocking publisher worker: the keyboard poll loop never
        // blocks on Zenoh serialization or socket I/O.
        let w_slot = Arc::clone(&slot);
        let w_stats = Arc::clone(&worker_stats);
        let w_seq = Arc::clone(&ctrl_seq);
        let w_epoch = Arc::clone(&source_epoch);
        let w_source_id = cfg.source_id.clone();
        let w_budget_ms = cfg.input_timeout_ms;
        let worker = thread::Builder::new()
            .name("keyboard-zenoh-tx".into())
            .spawn(move || {
                let mut last_gen = 0u64;
                loop {
                    let (cmd, deadman) = {
                        let (lock, cvar) = &*w_slot;
                        let mut guard = match lock.lock() {
                            Ok(g) => g,
                            Err(_) => return,
                        };
                        while !guard.shutdown && guard.generation == last_gen {
                            guard = match cvar.wait(guard) {
                                Ok(g) => g,
                                Err(_) => return,
                            };
                        }
                        if guard.shutdown {
                            return;
                        }
                        last_gen = guard.generation;
                        (guard.cmd, guard.deadman)
                    };
                    let seq = w_seq.fetch_add(1, Ordering::Relaxed) + 1;
                    let epoch = w_epoch.load(Ordering::Acquire);
                    let sample = msg::OperatorMotionSample {
                        header: now_header("base_link"),
                        source_id: w_source_id.clone(),
                        source_epoch: epoch,
                        source_sequence: seq,
                        request_id: format!("kb-sample-{seq}"),
                        deadman,
                        // Fixed assisted mode: keyboard never bypasses navd obstacle avoidance.
                        manual_mode: false,
                        velocity: msg::Twist {
                            linear: msg::Vector3 {
                                x: cmd.vx,
                                y: cmd.vy,
                                z: 0.0,
                            },
                            angular: msg::Vector3 {
                                x: 0.0,
                                y: 0.0,
                                z: cmd.wz,
                            },
                        },
                        freshness_budget_ms: w_budget_ms,
                        source_stamp_ns: now_unix_ns(),
                    };
                    let t0 = Instant::now();
                    let _ = sample_pub.publish(&sample);
                    w_stats.record_publish(t0.elapsed());
                }
            })
            .map_err(|e| format!("failed to spawn publisher thread: {e}"))?;

        let mut stream = Self {
            _session: session,
            ctrl_pub,
            ack_sub,
            status_sub,
            source_id: cfg.source_id.clone(),
            source_epoch,
            ctrl_seq,
            lease_ttl_ms: cfg.lease_ttl_ms,
            ack_timeout: Duration::from_millis(cfg.ack_timeout_ms),
            status_timeout: Duration::from_millis(cfg.status_timeout_ms),
            claim_output_seq: 0,
            saw_own_status: false,
            last_status_rx: Instant::now(),
            status_snapshot: StatusSnapshot::default(),
            slot,
            worker_stats,
            worker: Some(worker),
            claimed: false,
            closed: false,
        };
        stream.claim_with_timeout("keyboard_connect", stream.ack_timeout, false)?;
        Ok(stream)
    }

    pub(super) fn send_control_and_wait(
        &self,
        action: i32,
        reason: &str,
        timeout: Duration,
        abort_on_stop: bool,
    ) -> Result<msg::OperatorMotionAck, String> {
        let seq = self.ctrl_seq.fetch_add(1, Ordering::Relaxed) + 1;
        let epoch = self.source_epoch.load(Ordering::Acquire);
        let req_id = make_request_id("kb-ctrl");
        let req = msg::OperatorMotionControl {
            header: now_header("base_link"),
            source_id: self.source_id.clone(),
            source_epoch: epoch,
            source_sequence: seq,
            request_id: req_id.clone(),
            action,
            lease_ttl_ms: if action == enums::OperatorMotionAction::CLAIM {
                self.lease_ttl_ms
            } else {
                0
            },
            reason: reason.to_owned(),
        };
        let deadline = Instant::now() + timeout;
        let mut next_pub = Instant::now();
        while Instant::now() < deadline {
            if abort_on_stop && STOP_REQUESTED.load(Ordering::Relaxed) {
                return Err("stop_requested".to_owned());
            }
            if Instant::now() >= next_pub {
                self.ctrl_pub.publish(&req)?;
                next_pub = Instant::now() + Duration::from_millis(80);
            }
            if let Some((ack, _)) = self.ack_sub.wait_take(Duration::from_millis(20))? {
                if ack.request_id == req_id {
                    if !ack.accepted {
                        return Err(format!(
                            "operator control action={action} rejected: {}",
                            ack.reason
                        ));
                    }
                    return Ok(ack);
                }
            }
        }
        Err(format!("operator control action={action} ACK timed out"))
    }

    pub(super) fn claim_with_timeout(
        &mut self,
        reason: &str,
        timeout: Duration,
        bump_epoch: bool,
    ) -> Result<(), String> {
        if bump_epoch {
            // Advancing epoch ensures navd treats reclaim as a clean session and
            // discards any delayed pre-disconnect UDP samples.
            let prev = self.source_epoch.load(Ordering::Acquire);
            let next = prev.saturating_add(1).max(now_unix_ns().max(1));
            self.source_epoch.store(next, Ordering::Release);
        }
        while let Ok(Some(_)) = self.status_sub.take() {}
        let ack = self.send_control_and_wait(
            enums::OperatorMotionAction::CLAIM,
            reason,
            timeout,
            true,
        )?;
        self.claimed = true;
        self.claim_output_seq = ack.final_output_sequence;
        self.saw_own_status = false;
        self.last_status_rx = Instant::now();
        Ok(())
    }

    pub(super) fn submit(&self, cmd: TwistCmd, deadman: bool) {
        let (lock, cvar) = &*self.slot;
        if let Ok(mut guard) = lock.lock() {
            guard.cmd = cmd;
            guard.deadman = deadman;
            guard.generation = guard.generation.wrapping_add(1);
            cvar.notify_one();
        }
    }

    pub(super) fn check_link_timeout(&mut self) -> AuthorityEvent {
        if self.claimed && self.last_status_rx.elapsed() >= self.status_timeout {
            self.claimed = false;
            self.status_snapshot.gate_reason = "link_timeout".to_owned();
            return AuthorityEvent::Lost("link_timeout".to_owned());
        }
        AuthorityEvent::Ok
    }

    pub(super) fn poll_authority(&mut self) -> AuthorityEvent {
        let Ok(Some((status, _, _))) = self.status_sub.take_latest() else {
            return self.check_link_timeout();
        };
        let epoch = self.source_epoch.load(Ordering::Acquire);
        let is_ours = status.has_active_authority
            && status.active_source_id == self.source_id
            && status.active_source_epoch == epoch;

        // OperatorMotionStatus is TRANSIENT_LOCAL and navd publishes ACK before
        // updating status at tick end; ignore cached pre-CLAIM frames.
        if !self.saw_own_status {
            if is_ours {
                self.saw_own_status = true;
            } else if status.final_output_sequence <= self.claim_output_seq {
                return self.check_link_timeout();
            }
        }

        let now = Instant::now();
        self.last_status_rx = now;
        self.status_snapshot = StatusSnapshot {
            final_cmd: TwistCmd {
                vx: status.final_cmd_vel.linear.x,
                vy: status.final_cmd_vel.linear.y,
                wz: status.final_cmd_vel.angular.z,
            },
            gate_reason: if status.input_gate_reason.is_empty() {
                status.authority_reason.clone()
            } else {
                status.input_gate_reason.clone()
            },
            last_rx: Some(now),
        };

        if status.has_active_authority && status.active_source_id != self.source_id {
            self.claimed = false;
            return AuthorityEvent::Preempted(status.active_source_id);
        }
        if !is_ours {
            self.claimed = false;
            return AuthorityEvent::Lost(status.authority_reason);
        }
        if status.input_gate_reason == "sample_stale" {
            return AuthorityEvent::Stale;
        }
        AuthorityEvent::Ok
    }

    pub(super) fn worker_metrics(&self) -> (u64, f64) {
        let count = self.worker_stats.samples_published.load(Ordering::Relaxed);
        let max_ms = self.worker_stats.max_publish_us.load(Ordering::Relaxed) as f64 / 1000.0;
        (count, max_ms)
    }

    pub(super) fn mark_preempted(&mut self) {
        self.claimed = false;
    }

    pub(super) fn close_confirmed(&mut self, reason: &str) -> Result<(), String> {
        if self.closed {
            return Ok(());
        }
        self.closed = true;

        if self.claimed {
            // Double-tap zero/deadman-off before shutting down TX so a single UDP
            // drop cannot delay the stop ahead of the reliable HOLD/RELEASE handshake.
            self.submit(TwistCmd::ZERO, false);
            thread::sleep(STOP_BURST_DELAY);
            self.submit(TwistCmd::ZERO, false);
            thread::sleep(STOP_BURST_DELAY);
        }
        {
            let (lock, cvar) = &*self.slot;
            if let Ok(mut guard) = lock.lock() {
                guard.shutdown = true;
                cvar.notify_one();
            }
        }
        if let Some(handle) = self.worker.take() {
            let _ = handle.join();
        }

        if !self.claimed {
            return Ok(());
        }
        let hold_res = self.send_control_and_wait(
            enums::OperatorMotionAction::HOLD,
            reason,
            self.ack_timeout,
            false,
        );
        let rel_res = self.send_control_and_wait(
            enums::OperatorMotionAction::RELEASE,
            reason,
            self.ack_timeout,
            false,
        );
        self.claimed = false;
        hold_res?;
        rel_res?;
        Ok(())
    }
}

impl Drop for NativeOperatorStream {
    fn drop(&mut self) {
        if !self.closed {
            let _ = self.close_confirmed("keyboard_drop");
        }
    }
}

pub(super) trait MotionSink {
    fn submit(&mut self, cmd: TwistCmd, deadman: bool);
    fn poll_authority(&mut self) -> AuthorityEvent;
    fn reclaim(&mut self, reason: &str) -> Result<(), String>;
    fn status_snapshot(&self) -> StatusSnapshot {
        StatusSnapshot::default()
    }
}

impl MotionSink for NativeOperatorStream {
    fn submit(&mut self, cmd: TwistCmd, deadman: bool) {
        NativeOperatorStream::submit(self, cmd, deadman);
    }

    fn poll_authority(&mut self) -> AuthorityEvent {
        NativeOperatorStream::poll_authority(self)
    }

    fn reclaim(&mut self, reason: &str) -> Result<(), String> {
        self.claim_with_timeout(reason, RECLAIM_ACK_TIMEOUT, true)
    }

    fn status_snapshot(&self) -> StatusSnapshot {
        self.status_snapshot.clone()
    }
}

#[derive(Debug, PartialEq, Eq)]
pub(super) enum LoopOutcome {
    UserExit,
    Preempted(String),
}

pub(super) fn short_gate_label(raw: &str) -> String {
    match raw {
        "" => "wait".to_owned(),
        "active" => "ok".to_owned(),
        "sample_stale" => "stale".to_owned(),
        "link_timeout" => "offline".to_owned(),
        "lease_expired" => "expired".to_owned(),
        "waiting_sample" => "wait".to_owned(),
        "deadman_released" => "deadman".to_owned(),
        "estop_active" => "ESTOP".to_owned(),
        other => other.chars().take(7).collect(),
    }
}

pub(super) fn format_hud_line(
    focused: bool,
    armed: bool,
    needs_reclaim: bool,
    shift: bool,
    state: &KeyboardState,
    cmd: TwistCmd,
    status: &StatusSnapshot,
    lost_reason: &str,
    now: Instant,
) -> String {
    let tag = if needs_reclaim {
        if lost_reason.starts_with("yield:") {
            "YIELDED"
        } else {
            "RECONN"
        }
    } else if !focused {
        "NO-FOC"
    } else if armed {
        "ARMED"
    } else {
        "REL-KEY"
    };
    let shift_mark = if shift { "*" } else { "" };
    let cap = state.effective_speed(shift);
    let gate = if needs_reclaim && !lost_reason.is_empty() {
        short_gate_label(lost_reason.strip_prefix("yield:").unwrap_or(lost_reason))
    } else {
        short_gate_label(&status.gate_reason)
    };
    let rx_str = match status.last_rx {
        Some(t) => {
            let ms = now.saturating_duration_since(t).as_millis().min(9999);
            format!("{ms}ms")
        }
        None => "--".to_owned(),
    };
    format!(
        "[{tag:<7}] G{}{shift_mark}({cap:.2}) in({:+.2},{:+.2},{:+.2}) out({:+.2},{:+.2},{:+.2}) {gate} {rx_str}",
        state.gear,
        cmd.vx,
        cmd.vy,
        cmd.wz,
        status.final_cmd.vx,
        status.final_cmd.vy,
        status.final_cmd.wz,
    )
}

pub(super) fn parse_authority_owner_from_err(err: &str) -> Option<String> {
    let (_, rest) = err.split_once("authority_held_by:")?;
    let owner = rest.trim();
    if owner.is_empty() {
        None
    } else {
        Some(owner.to_owned())
    }
}

pub(super) fn parse_preempted_rc_from_err(err: &str) -> Option<String> {
    let owner = parse_authority_owner_from_err(err)?;
    if is_physical_rc_source(&owner) {
        Some(owner)
    } else {
        None
    }
}

pub(super) fn run_keyboard_loop<K: KeySource, S: MotionSink>(
    keys: &mut K,
    sink: &mut S,
    state: &mut KeyboardState,
    cfg: &CliConfig,
    stop_flag: &AtomicBool,
    timing: &mut KeyboardTiming,
    hud_enabled: bool,
) -> Result<LoopOutcome, String> {
    let poll_period = Duration::from_secs_f64(1.0 / cfg.poll_hz.max(20.0));
    let keepalive_period = Duration::from_secs_f64(1.0 / cfg.rate_hz.max(5.0));
    let timeout_budget = Duration::from_millis(u64::from(cfg.input_timeout_ms));

    // Always start with an explicit zero sample before reading keys.
    sink.submit(TwistCmd::ZERO, true);
    let mut last_send_at = Instant::now();
    let mut last_cmd = TwistCmd::ZERO;
    timing.send_calls += 1;

    let mut next_poll = Instant::now();
    let mut needs_reclaim = false;
    let mut yielded = false;
    let mut was_focused = false;
    let mut lost_reason = String::new();
    let mut next_reclaim_at = Instant::now();
    let mut stop_burst_due: Option<Instant> = None;
    let mut last_hud_at = Instant::now() - HUD_REFRESH_PERIOD;
    let mut last_hud_line = String::new();

    loop {
        if stop_flag.load(Ordering::Relaxed) {
            sink.submit(TwistCmd::ZERO, false);
            return Ok(LoopOutcome::UserExit);
        }

        match sink.poll_authority() {
            AuthorityEvent::Ok => {}
            AuthorityEvent::Stale => {
                // Keep authority alive by continuing zero samples while requiring
                // the operator to release movement keys before resuming.
                state.disarm();
                sink.submit(TwistCmd::ZERO, true);
                last_cmd = TwistCmd::ZERO;
                last_send_at = Instant::now();
                stop_burst_due = None;
                timing.send_calls += 1;
            }
            AuthorityEvent::Preempted(owner) => {
                state.disarm();
                if is_physical_rc_source(&owner) {
                    return Ok(LoopOutcome::Preempted(owner));
                }
                // Peer software controller (Web/App) took over: stop transmitting and wait
                // quietly until the operator returns focus or presses a key here.
                last_cmd = TwistCmd::ZERO;
                stop_burst_due = None;
                needs_reclaim = true;
                yielded = true;
                lost_reason = format!("yield:{owner}");
                next_reclaim_at = Instant::now();
            }
            AuthorityEvent::Lost(reason) => {
                state.disarm();
                sink.submit(TwistCmd::ZERO, true);
                last_cmd = TwistCmd::ZERO;
                last_send_at = Instant::now();
                stop_burst_due = None;
                lost_reason = reason;
                if !needs_reclaim {
                    needs_reclaim = true;
                    yielded = false;
                    next_reclaim_at = Instant::now();
                }
            }
        }

        let snap_start = Instant::now();
        let (focused, pressed) = keys.snapshot();
        let prev_focused = was_focused;
        was_focused = focused;
        let snap_end = Instant::now();
        timing.poll_ticks += 1;
        let snap_ms = snap_end.duration_since(snap_start).as_secs_f64() * 1000.0;
        if snap_ms > timing.max_snapshot_ms {
            timing.max_snapshot_ms = snap_ms;
        }

        if focused && pressed.has(KeyBits::ESC) {
            state.disarm();
            if !yielded {
                sink.submit(TwistCmd::ZERO, false);
                timing.send_calls += 1;
            }
            return Ok(LoopOutcome::UserExit);
        }

        if needs_reclaim {
            let should_reclaim = if yielded {
                let focus_regained = focused && !prev_focused && !pressed.has_motion();
                let intent_pressed = focused && (pressed.has(KeyBits::SPACE) || pressed.has_motion());
                (focus_regained || intent_pressed) && snap_end >= next_reclaim_at
            } else {
                // Re-claim only after all movement keys are observed released.
                !pressed.has_motion() && snap_end >= next_reclaim_at
            };
            if should_reclaim {
                match sink.reclaim("keyboard_reclaim") {
                    Ok(()) => {
                        needs_reclaim = false;
                        yielded = false;
                        lost_reason.clear();
                        state.disarm();
                        sink.submit(TwistCmd::ZERO, true);
                        last_cmd = TwistCmd::ZERO;
                        last_send_at = Instant::now();
                        stop_burst_due = None;
                        timing.send_calls += 1;
                    }
                    Err(e) => {
                        if stop_flag.load(Ordering::Relaxed) {
                            return Ok(LoopOutcome::UserExit);
                        }
                        if let Some(owner) = parse_preempted_rc_from_err(&e) {
                            state.disarm();
                            return Ok(LoopOutcome::Preempted(owner));
                        }
                        if let Some(owner) = parse_authority_owner_from_err(&e) {
                            yielded = true;
                            lost_reason = format!("yield:{owner}");
                        } else {
                            lost_reason = if e.contains("estop") {
                                "estop_active".to_owned()
                            } else {
                                "offline".to_owned()
                            };
                        }
                        next_reclaim_at = Instant::now() + RECLAIM_BACKOFF;
                    }
                }
            }
        } else {
            let since_last_send = snap_end.saturating_duration_since(last_send_at);
            let cmd = if since_last_send >= timeout_budget {
                // Delayed local tick must not resume previously held motion.
                state.disarm();
                TwistCmd::ZERO
            } else {
                state.command(focused, pressed)
            };

            let changed = cmd != last_cmd;
            let stop_edge = !last_cmd.is_zero() && cmd.is_zero();
            let burst_due = cmd.is_zero() && stop_burst_due.is_some_and(|t| snap_end >= t);
            let keepalive_due = since_last_send >= keepalive_period;

            if changed || burst_due || keepalive_due {
                let gap_ms = since_last_send.as_secs_f64() * 1000.0;
                if gap_ms > timing.max_send_gap_ms {
                    timing.max_send_gap_ms = gap_ms;
                }
                if since_last_send >= timeout_budget {
                    timing.gaps_ge_timeout += 1;
                }
                sink.submit(cmd, true);
                if stop_edge {
                    stop_burst_due = Some(snap_end + STOP_BURST_DELAY);
                } else if burst_due || !cmd.is_zero() {
                    stop_burst_due = None;
                }
                last_cmd = cmd;
                last_send_at = snap_end;
                timing.send_calls += 1;
            }
        }

        if hud_enabled && snap_end.saturating_duration_since(last_hud_at) >= HUD_REFRESH_PERIOD {
            let status = sink.status_snapshot();
            let line = format_hud_line(
                focused,
                state.armed,
                needs_reclaim,
                focused && pressed.has(KeyBits::SHIFT),
                state,
                last_cmd,
                &status,
                &lost_reason,
                snap_end,
            );
            if line != last_hud_line {
                let _ = write!(io::stdout(), "\r{line:<78}");
                let _ = io::stdout().flush();
                last_hud_line = line;
            }
            last_hud_at = snap_end;
        }

        next_poll += poll_period;
        let now = Instant::now();
        if next_poll <= now {
            let lateness_ms = now.duration_since(next_poll).as_secs_f64() * 1000.0;
            if lateness_ms > timing.max_wake_lateness_ms {
                timing.max_wake_lateness_ms = lateness_ms;
            }
            next_poll = now + poll_period;
        } else {
            thread::sleep(next_poll - now);
            let woke = Instant::now();
            if woke > next_poll {
                let lateness_ms = woke.duration_since(next_poll).as_secs_f64() * 1000.0;
                if lateness_ms > timing.max_wake_lateness_ms {
                    timing.max_wake_lateness_ms = lateness_ms;
                }
            }
        }
    }
}

