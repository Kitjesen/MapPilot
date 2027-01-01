use std::collections::VecDeque;

use crate::types::{
    is_active_run_state, is_terminal_run_state, safe_id, safe_task_id, validate_route,
    validate_task_event, ActionRequest, ArrivalSample, FailurePolicy, OutboxDiagnostics,
    OutboxRecordResult, Point, RestartTaskEventResult, Route, RunState, RunStatus, TaskEvent,
    TaskEventEnvelope, TaskEventKind,
};

pub const ARRIVAL_SAMPLE_MAX_AGE_S: f64 = 0.25;
pub const ARRIVAL_FUTURE_TOLERANCE_S: f64 = 0.05;
pub const ARRIVAL_MAX_SAMPLE_GAP_S: f64 = 0.30;
pub const STABLE_LINEAR_SPEED_MPS: f64 = 0.05;
pub const STABLE_ANGULAR_SPEED_RADPS: f64 = 0.10;
pub const STABLE_DURATION_S: f64 = 0.50;
pub const STABLE_SAMPLE_COUNT: usize = 3;
pub const SETTLING_TIMEOUT_S: f64 = 10.0;
pub const ACTION_TIMEOUT_S: f64 = 30.0;

pub const OUTBOX_DEFAULT_CAPACITY: usize = 1024;
pub const OUTBOX_DEFAULT_FLUSH_LIMIT: usize = 32;

fn restart_err(reason: impl Into<String>) -> RestartTaskEventResult {
    RestartTaskEventResult { reason: reason.into(), ..Default::default() }
}

fn non_empty_or(value: &[u8], fallback: &[u8]) -> Vec<u8> {
    if value.is_empty() { fallback } else { value }.to_vec()
}

fn prefixed(prefix: &[u8], suffix: &[u8]) -> Vec<u8> {
    [prefix, suffix].concat()
}

pub fn reconcile_task_event_after_restart(
    checkpoint: &TaskEvent,
    timestamp_s: f64,
) -> RestartTaskEventResult {
    let validation = validate_task_event(checkpoint);
    if !validation.ok {
        return restart_err(format!("invalid_checkpoint:{}", validation.reason));
    }
    if is_terminal_run_state(checkpoint.status.state) {
        return RestartTaskEventResult {
            ok: true,
            replayed_terminal: true,
            synthesized_transition: false,
            event: checkpoint.clone(),
            reason: "terminal_replay".to_string(),
        };
    }
    if !is_active_run_state(checkpoint.status.state) {
        return restart_err("checkpoint_state_not_recoverable");
    }
    if !timestamp_s.is_finite() || timestamp_s < 0.0 {
        return restart_err("restart_timestamp_invalid");
    }
    if checkpoint.sequence == u64::MAX {
        return restart_err("checkpoint_sequence_exhausted");
    }

    let mut restored = checkpoint.clone();
    restored.sequence += 1;
    restored.timestamp_s = timestamp_s;
    restored.kind = TaskEventKind::StateChanged as i32;
    restored.request_id = restored.status.request_id.clone();
    let cancelling = checkpoint.status.state == RunState::Cancelling as i32;
    let s = &mut restored.status;
    s.state = if cancelling { RunState::Cancelled } else { RunState::Paused } as i32;
    s.action_request_id.clear();
    (s.phase_started_at_s, s.stable_since_s, s.deadline_s) = (0.0, 0.0, 0.0);
    let waiting_loop = checkpoint.status.state == RunState::WaitingNextLoop as i32
        || checkpoint.status.reason.starts_with(b"loop_wait_pause_requested")
        || matches!(
            checkpoint.status.reason.as_slice(),
            b"loop_wait_paused" | b"restart_loop_wait_resume_required"
        );
    let reason: &[u8] = if cancelling {
        b"cancelled_after_restart"
    } else if waiting_loop {
        b"restart_loop_wait_resume_required"
    } else {
        b"restart_resume_required"
    };
    s.reason = reason.to_vec();

    let restored_validation = validate_task_event(&restored);
    if !restored_validation.ok {
        return restart_err(format!("restart_event_invalid:{}", restored_validation.reason));
    }
    RestartTaskEventResult {
        ok: true,
        replayed_terminal: false,
        synthesized_transition: true,
        event: restored,
        reason: "restart_reconciled".to_string(),
    }
}

pub struct TaskEventOutbox {
    boot_id: Vec<u8>,
    capacity: usize,
    next_sequence: u64,
    initialized: bool,
    recording_started: bool,
    sequence_exhausted: bool,
    pending: VecDeque<TaskEventEnvelope>,
    diagnostics: OutboxDiagnostics,
}

impl TaskEventOutbox {
    pub fn new(boot_id: Vec<u8>, capacity: usize) -> Result<Self, &'static str> {
        if boot_id.is_empty() {
            return Err("inspection task event outbox boot_id is required");
        }
        if capacity == 0 {
            return Err("inspection task event outbox capacity must be positive");
        }
        Ok(Self {
            boot_id,
            capacity,
            next_sequence: 1,
            initialized: false,
            recording_started: false,
            sequence_exhausted: false,
            pending: VecDeque::new(),
            diagnostics: OutboxDiagnostics::default(),
        })
    }

    pub fn initialize_next_sequence(&mut self, next_sequence: u64) -> bool {
        if next_sequence == 0
            || self.initialized
            || self.recording_started
            || !self.pending.is_empty()
            || next_sequence < self.next_sequence
        {
            return false;
        }
        self.next_sequence = next_sequence;
        self.initialized = true;
        self.sequence_exhausted = false;
        true
    }

    pub fn record(&mut self, event: &TaskEvent) -> OutboxRecordResult {
        self.recording_started = true;
        if !validate_task_event(event).ok {
            self.diagnostics.rejected_invalid += 1;
            return OutboxRecordResult::Invalid;
        }
        if self.sequence_exhausted || event.sequence != self.next_sequence {
            self.diagnostics.rejected_out_of_order += 1;
            return OutboxRecordResult::OutOfOrder;
        }
        if self.pending.len() >= self.capacity {
            self.diagnostics.rejected_backpressure += 1;
            return OutboxRecordResult::Backpressure;
        }

        self.pending.push_back(TaskEventEnvelope {
            boot_id: self.boot_id.clone(),
            sequence: event.sequence,
            event: event.clone(),
        });
        if event.sequence == u64::MAX {
            self.sequence_exhausted = true;
        } else {
            self.next_sequence += 1;
        }
        self.diagnostics.accepted += 1;
        self.diagnostics.pending = self.pending.len();
        OutboxRecordResult::Accepted
    }

    pub fn flush<F>(&mut self, max_events: usize, mut write: F) -> usize
    where
        F: FnMut(&TaskEventEnvelope) -> bool,
    {
        let mut delivered = 0usize;
        while delivered < max_events {
            let Some(front) = self.pending.front() else {
                break;
            };
            if !write(front) {
                self.diagnostics.delivery_failures += 1;
                break;
            }
            self.pending.pop_front();
            delivered += 1;
            self.diagnostics.delivered += 1;
        }
        self.diagnostics.pending = self.pending.len();
        delivered
    }

    pub fn diagnostics(&self) -> OutboxDiagnostics {
        self.diagnostics
    }

    pub fn next_sequence(&self) -> u64 {
        self.next_sequence
    }
}

#[derive(Clone, Copy)]
struct EventSeq(u64);

impl Default for EventSeq {
    fn default() -> Self {
        Self(1)
    }
}

#[derive(Clone, Default)]
pub struct Executor {
    route: Route,
    status: RunStatus,
    has_route: bool,
    goal_submitted: bool,
    dwell_deadline_s: f64,
    last_arrival_sample_s: f64,
    has_arrival_sample: bool,
    stable_sample_count: usize,
    action_request_serial: u64,
    action_started: bool,
    route_completion_pending: bool,
    pending_stop_reason: Vec<u8>,
    waiting_next_loop: bool,
    loop_wait_remaining_s: f64,
    task_events: VecDeque<TaskEvent>,
    next_task_event_sequence: EventSeq,
}

impl Executor {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn start(
        &mut self,
        route: Route,
        task_id: Vec<u8>,
        request_id: Vec<u8>,
        active_map_id: &[u8],
        active_map_content_epoch: i64,
        now_s: f64,
    ) -> Result<(), Vec<u8>> {
        self.status = RunStatus::default();
        self.has_route = false;
        self.route = Route::default();
        self.pending_stop_reason.clear();
        self.clear_loop_wait();
        self.reset_point_phase();
        self.status.state = RunState::Validating as i32;

        if !now_s.is_finite() {
            return self.fail_err(b"invalid_start_time", now_s);
        }
        let validation = validate_route(&route);
        if !validation.ok {
            return self.fail_err(validation.reason.as_bytes(), now_s);
        }
        if !safe_task_id(&task_id) || task_id.len() > 96 {
            return self.fail_err(b"invalid_task_id", now_s);
        }
        if !request_id.is_empty() && (!safe_task_id(&request_id) || request_id.len() > 96) {
            return self.fail_err(b"invalid_request_id", now_s);
        }
        if !request_id.is_empty() && task_id == request_id {
            return self.fail_err(b"task_id_must_differ_from_request_id", now_s);
        }

        self.route = route;
        self.has_route = true;
        self.status.task_id = task_id;
        self.status.request_id = request_id;
        self.status.map_id = self.route.map_id.clone();
        self.status.map_content_epoch = self.route.map_content_epoch;
        self.status.route_id = self.route.id.clone();
        self.status.route_revision = self.route.revision;
        self.status.point_count = validation.enabled_points;

        if !self.map_matches(active_map_id, active_map_content_epoch) {
            return self.fail_err(b"route_map_content_epoch_mismatch", now_s);
        }
        self.status.point_index = 0;
        self.status.loop_index = 0;
        self.status.retry_count = 0;
        self.goal_submitted = false;
        self.reset_point_phase();
        if !self.select_current_point() {
            return self.fail_err(b"route_has_no_enabled_points", now_s);
        }
        let req_id = self.status.request_id.clone();
        self.record_task_event(TaskEventKind::TaskAccepted, now_s, &req_id);
        if !self.begin_planning(now_s, b"route_started") {
            return Err(self.status.reason.clone());
        }
        Ok(())
    }

    pub fn restore(
        &mut self,
        route: Route,
        checkpoint: &TaskEvent,
        now_s: f64,
    ) -> RestartTaskEventResult {
        if self.has_route || !self.is_state(RunState::Idle) || !self.task_events.is_empty() {
            return restart_err("executor_not_fresh");
        }
        let mut recovery = reconcile_task_event_after_restart(checkpoint, now_s);
        if !recovery.ok {
            return recovery;
        }
        let validation = validate_route(&route);
        if !validation.ok {
            return restart_err(format!("restart_route_invalid:{}", validation.reason));
        }
        let saved = &checkpoint.status;
        if route.id != saved.route_id
            || route.revision != saved.route_revision
            || route.map_id != saved.map_id
            || route.map_content_epoch != saved.map_content_epoch
            || validation.enabled_points != saved.point_count
        {
            return restart_err("restart_route_mismatch");
        }
        if !is_terminal_run_state(saved.state)
            && (saved.point_index >= route.points.len()
                || !route.points[saved.point_index].enabled
                || (route.loop_count > 0 && saved.loop_index >= route.loop_count))
        {
            return restart_err("restart_route_progress_invalid");
        }
        if recovery.event.sequence >= u64::MAX - 1 {
            return restart_err("checkpoint_sequence_exhausted");
        }

        self.route = route;
        self.has_route = true;
        self.status = recovery.event.status.clone();
        self.goal_submitted = false;
        self.pending_stop_reason.clear();
        if !recovery.replayed_terminal {
            self.reset_point_phase();
        }
        // Starting above the saved cursor prevents delayed old evidence results from matching.
        self.action_request_serial = recovery.event.sequence;
        self.next_task_event_sequence = EventSeq(recovery.event.sequence + 1);

        let completed_point = saved.reason.starts_with(b"route_stop_unconfirmed:")
            || checkpoint.kind == TaskEventKind::EvidenceRecorded as i32
            || (checkpoint.kind == TaskEventKind::Milestone as i32
                && (saved.reason == b"point_completed"
                    || saved.reason.starts_with(b"point_skipped:")));
        let previous_loop = self.status.loop_index;
        if self.is_state(RunState::Paused) && completed_point {
            if !self.advance_point() {
                self.await_route_stop(saved.point_index, previous_loop);
            } else if previous_loop != self.status.loop_index && self.route.loop_interval_s > 0.0 {
                self.status.reason = b"restart_loop_wait_resume_required".to_vec();
            }
        }
        self.waiting_next_loop = self.is_state(RunState::Paused)
            && self.status.reason == b"restart_loop_wait_resume_required";
        if self.waiting_next_loop {
            // Explicit resume starts a complete configured interval after an endpoint restart.
            self.loop_wait_remaining_s = self.route.loop_interval_s;
        }
        recovery.event.status = self.status.clone();
        recovery
    }

    pub fn request_pause(&mut self, reason: &[u8], request_id: &[u8], now_s: f64) -> bool {
        if !self.active()
            || self.route_completion_pending
            || self.is_state(RunState::Paused)
            || self.is_stopping()
            || !self.set_request_id(request_id)
        {
            return false;
        }
        if self.is_state(RunState::WaitingNextLoop) {
            self.loop_wait_remaining_s = (self.status.deadline_s - now_s).max(0.0);
        }
        self.pending_stop_reason = non_empty_or(reason, b"paused");
        self.goal_submitted = false;
        self.reset_point_phase();
        let msg: &[u8] = if self.waiting_next_loop {
            b"loop_wait_pause_requested"
        } else {
            b"pause_requested"
        };
        self.enter_state(RunState::Pausing, msg, now_s, None, request_id);
        true
    }

    pub fn commit_pause(&mut self, now_s: f64) -> bool {
        if !self.is_state(RunState::Pausing) {
            return false;
        }
        let reason = if self.waiting_next_loop {
            b"loop_wait_paused".to_vec()
        } else {
            std::mem::take(&mut self.pending_stop_reason)
        };
        self.pending_stop_reason.clear();
        self.enter_state(RunState::Paused, reason, now_s, None, b"");
        true
    }

    pub fn request_cancel(&mut self, reason: &[u8], request_id: &[u8], now_s: f64) -> bool {
        if !self.active() || self.is_stopping() || !self.set_request_id(request_id) {
            return false;
        }
        self.clear_loop_wait();
        self.pending_stop_reason = non_empty_or(reason, b"cancelled");
        self.goal_submitted = false;
        self.reset_point_phase();
        self.enter_state(RunState::Cancelling, b"cancel_requested", now_s, None, request_id);
        true
    }

    pub fn commit_cancel(&mut self, now_s: f64) -> bool {
        if !self.is_state(RunState::Cancelling) {
            return false;
        }
        let reason = std::mem::take(&mut self.pending_stop_reason);
        self.enter_state(RunState::Cancelled, reason, now_s, None, b"");
        true
    }

    pub fn route_completion_pending(&self) -> bool {
        self.route_completion_pending
    }

    pub fn commit_route_completion(&mut self, now_s: f64) -> bool {
        if !self.route_completion_pending {
            return false;
        }
        self.route_completion_pending = false;
        self.status.point_index = self.status.point_count;
        self.status.loop_index = self.route.loop_count;
        self.status.action.clear();
        self.enter_state(RunState::Succeeded, b"route_complete", now_s, None, b"");
        true
    }

    pub fn mark_stop_confirmation_failed(&mut self, reason: &[u8], now_s: f64) {
        if self.route_completion_pending {
            let msg = prefixed(b"route_stop_unconfirmed:", reason);
            self.emit_event(TaskEventKind::StateChanged, msg, now_s, b"");
            return;
        }
        if !self.is_stopping() {
            return;
        }
        let base = non_empty_or(reason, b"stop_confirmation_unconfirmed");
        let full = if self.waiting_next_loop {
            prefixed(b"loop_wait_pause_requested:", &base)
        } else {
            base
        };
        self.emit_event(TaskEventKind::StopConfirmationFailed, full, now_s, b"");
    }

    pub fn pause(&mut self, reason: &[u8]) -> bool {
        self.request_pause(reason, b"", 0.0) && self.commit_pause(0.0)
    }

    pub fn resume(
        &mut self,
        active_map_id: &[u8],
        active_map_content_epoch: i64,
        now_s: f64,
        request_id: &[u8],
    ) -> bool {
        if !self.is_state(RunState::Paused)
            || self.route_completion_pending
            || !self.map_matches(active_map_id, active_map_content_epoch)
            || !self.set_request_id(request_id)
        {
            return false;
        }
        if self.waiting_next_loop {
            return self.begin_loop_wait(now_s, self.loop_wait_remaining_s);
        }
        self.begin_planning(now_s, b"resumed_replan_current_leg")
    }

    pub fn cancel(&mut self, reason: &[u8]) -> bool {
        self.request_cancel(reason, b"", 0.0) && self.commit_cancel(0.0)
    }

    pub fn pending_goal(&self) -> Option<&Point> {
        if self.route_completion_pending
            || !self.has_route
            || !self.is_state(RunState::Planning)
            || self.goal_submitted
            || self.status.point_index >= self.route.points.len()
        {
            return None;
        }
        Some(&self.route.points[self.status.point_index])
    }

    pub fn on_planning_started(&mut self, now_s: f64) -> bool {
        if !self.is_state(RunState::Planning) || self.goal_submitted || !now_s.is_finite() {
            return false;
        }
        self.goal_submitted = true;
        self.emit_event(TaskEventKind::Milestone, b"planning_started", now_s, b"");
        true
    }

    pub fn on_plan_ready(&mut self, now_s: f64) -> bool {
        if !self.is_state(RunState::Planning) || !self.goal_submitted || !now_s.is_finite() {
            return false;
        }
        self.enter_state(RunState::Navigating, b"leg_path_ready", now_s, Some(0.0), b"");
        true
    }

    pub fn on_leg_failed(&mut self, reason: &[u8], now_s: f64) {
        if self.is_state(RunState::Planning) {
            self.handle_point_failure(non_empty_or(reason, b"leg_failed"), now_s);
        }
    }

    pub fn on_navigation_failed(&mut self, reason: &[u8], now_s: f64) -> bool {
        if !self.is_state(RunState::Navigating) || !now_s.is_finite() {
            return false;
        }
        self.handle_point_failure(non_empty_or(reason, b"navigation_failed"), now_s);
        true
    }

    pub fn on_goal_reached(&mut self, now_s: f64) {
        if !self.is_state(RunState::Navigating)
            || self.status.point_index >= self.route.points.len()
            || !now_s.is_finite()
        {
            return;
        }
        self.goal_submitted = false;
        self.reset_point_phase();
        self.enter_state(RunState::Settling, b"point_reached_settling", now_s, Some(now_s + SETTLING_TIMEOUT_S), b"");
    }

    pub fn on_arrival_sample(&mut self, sample: ArrivalSample, now_s: f64) -> bool {
        if !self.is_state(RunState::Settling)
            || ![now_s, sample.sample_time_s, sample.linear_speed_mps, sample.angular_speed_radps]
                .iter()
                .all(|v| v.is_finite())
        {
            return false;
        }

        let previous_sample_s = self.last_arrival_sample_s;
        let had_previous_sample = self.has_arrival_sample;
        let monotonic = !had_previous_sample || sample.sample_time_s > previous_sample_s;
        let age_s = now_s - sample.sample_time_s;
        if !monotonic || !(-ARRIVAL_FUTURE_TOLERANCE_S..=ARRIVAL_SAMPLE_MAX_AGE_S).contains(&age_s)
        {
            self.reset_arrival_stability();
            return false;
        }
        self.last_arrival_sample_s = sample.sample_time_s;
        self.has_arrival_sample = true;
        if had_previous_sample && sample.sample_time_s - previous_sample_s > ARRIVAL_MAX_SAMPLE_GAP_S
        {
            self.reset_arrival_stability();
        }

        let stable = sample.linear_speed_mps.abs() <= STABLE_LINEAR_SPEED_MPS
            && sample.angular_speed_radps.abs() <= STABLE_ANGULAR_SPEED_RADPS;
        if !stable {
            self.reset_arrival_stability();
            return true;
        }

        if self.stable_sample_count == 0 {
            self.status.stable_since_s = sample.sample_time_s;
        }
        self.stable_sample_count += 1;
        if self.stable_sample_count >= STABLE_SAMPLE_COUNT
            && sample.sample_time_s - self.status.stable_since_s >= STABLE_DURATION_S
        {
            self.begin_dwell(now_s);
        }
        true
    }

    pub fn pending_action(&self) -> Option<ActionRequest> {
        if self.route_completion_pending
            || !self.has_route
            || !self.is_state(RunState::ActionPending)
            || self.action_started
            || self.status.action_request_id.is_empty()
            || self.status.point_index >= self.route.points.len()
        {
            return None;
        }
        Some(ActionRequest {
            request_id: self.status.action_request_id.clone(),
            task_id: self.status.task_id.clone(),
            route_id: self.status.route_id.clone(),
            route_revision: self.status.route_revision,
            point_index: self.status.point_index,
            action: self.status.action.clone(),
        })
    }

    fn action_ready(&self, started: bool, request_id: &[u8], now_s: f64) -> bool {
        self.is_state(RunState::ActionPending)
            && self.action_started == started
            && request_id == self.status.action_request_id.as_slice()
            && now_s.is_finite()
            && !(self.status.deadline_s > 0.0 && now_s >= self.status.deadline_s)
    }

    pub fn on_action_started(&mut self, request_id: &[u8], now_s: f64) -> bool {
        if !self.action_ready(false, request_id, now_s) {
            return false;
        }
        self.action_started = true;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = now_s + ACTION_TIMEOUT_S;
        self.emit_event(TaskEventKind::Milestone, b"point_action_started", now_s, request_id);
        true
    }

    pub fn on_action_result(
        &mut self,
        request_id: &[u8],
        success: bool,
        evidence_id: &[u8],
        reason: &[u8],
        now_s: f64,
    ) -> bool {
        if !self.action_ready(true, request_id, now_s) {
            return false;
        }
        if success {
            if !safe_id(evidence_id) {
                self.handle_point_failure(b"invalid_evidence_id".to_vec(), now_s);
                return true;
            }
            self.status.evidence_id = evidence_id.to_vec();
            self.emit_event(TaskEventKind::EvidenceRecorded, b"point_action_succeeded", now_s, request_id);
            self.reset_point_phase();
            self.advance_or_finish(now_s, true);
            return true;
        }
        self.handle_point_failure(non_empty_or(reason, b"action_failed"), now_s);
        true
    }

    pub fn tick(&mut self, now_s: f64) {
        if !now_s.is_finite() || self.route_completion_pending {
            return;
        }
        match RunState::from_i32(self.status.state) {
            Some(RunState::WaitingNextLoop) if now_s >= self.status.deadline_s => {
                let _ = self.begin_planning(now_s, b"next_loop");
            }
            Some(RunState::Settling)
                if self.status.deadline_s > 0.0 && now_s >= self.status.deadline_s =>
            {
                self.handle_point_failure(b"settling_timeout".to_vec(), now_s);
            }
            Some(RunState::Dwelling) if now_s >= self.dwell_deadline_s => {
                if self.status.action.is_empty() {
                    self.reset_point_phase();
                    self.advance_or_finish(now_s, true);
                } else {
                    self.begin_action(now_s);
                }
            }
            Some(RunState::ActionPending)
                if self.status.deadline_s > 0.0 && now_s >= self.status.deadline_s =>
            {
                self.handle_point_failure(b"action_timeout".to_vec(), now_s);
            }
            _ => {}
        }
    }

    pub fn on_map_changed(&mut self, active_map_id: &[u8], active_map_content_epoch: i64) {
        if self.active()
            && !self.is_stopping()
            && !self.map_matches(active_map_id, active_map_content_epoch)
        {
            self.fail(b"active_map_changed", self.status.phase_started_at_s);
        }
    }

    pub fn active(&self) -> bool {
        is_active_run_state(self.status.state)
    }

    pub fn route(&self) -> Option<&Route> {
        self.has_route.then_some(&self.route)
    }

    pub fn status(&self) -> &RunStatus {
        &self.status
    }

    pub fn flush_task_events<F>(&mut self, max_events: usize, mut accept: F) -> usize
    where
        F: FnMut(&TaskEvent) -> bool,
    {
        let mut delivered = 0usize;
        while delivered < max_events {
            let Some(front) = self.task_events.front() else {
                break;
            };
            if !accept(front) {
                break;
            }
            self.task_events.pop_front();
            delivered += 1;
        }
        delivered
    }

    pub fn take_task_events(&mut self) -> Vec<TaskEvent> {
        self.task_events.drain(..).collect()
    }

    pub fn set_next_task_event_sequence(&mut self, next_sequence: u64) -> bool {
        if !self.is_state(RunState::Idle)
            || self.has_route
            || !self.task_events.is_empty()
            || next_sequence == 0
            || next_sequence < self.next_task_event_sequence.0
            || next_sequence == u64::MAX
        {
            return false;
        }
        self.next_task_event_sequence = EventSeq(next_sequence);
        true
    }

    pub fn next_task_event_sequence(&self) -> u64 {
        self.next_task_event_sequence.0
    }

    pub fn pending_task_event_count(&self) -> usize {
        self.task_events.len()
    }

    fn is_state(&self, state: RunState) -> bool {
        self.status.state == state as i32
    }

    fn is_stopping(&self) -> bool {
        self.is_state(RunState::Pausing) || self.is_state(RunState::Cancelling)
    }

    fn map_matches(&self, map_id: &[u8], map_content_epoch: i64) -> bool {
        self.has_route
            && self.route.map_id.as_slice() == map_id
            && self.route.map_content_epoch == map_content_epoch
    }

    fn set_request_id(&mut self, request_id: &[u8]) -> bool {
        if request_id.is_empty() {
            return true;
        }
        if !safe_task_id(request_id)
            || request_id.len() > 96
            || request_id == self.status.task_id.as_slice()
        {
            return false;
        }
        self.status.request_id = request_id.to_vec();
        true
    }

    fn emit_event(
        &mut self,
        kind: TaskEventKind,
        reason: impl AsRef<[u8]>,
        now_s: f64,
        request_id: &[u8],
    ) {
        self.status.reason = reason.as_ref().to_vec();
        self.record_task_event(kind, now_s, request_id);
    }

    fn enter_state(
        &mut self,
        state: RunState,
        reason: impl AsRef<[u8]>,
        now_s: f64,
        deadline_s: Option<f64>,
        request_id: &[u8],
    ) {
        self.status.state = state as i32;
        if let Some(deadline) = deadline_s {
            self.status.phase_started_at_s = now_s;
            self.status.deadline_s = deadline;
        }
        self.emit_event(TaskEventKind::StateChanged, reason, now_s, request_id);
    }

    fn record_task_event(&mut self, kind: TaskEventKind, timestamp_s: f64, request_id: &[u8]) {
        if self.status.task_id.is_empty() {
            return;
        }
        let ts = if timestamp_s.is_finite() {
            timestamp_s
        } else if self.status.phase_started_at_s.is_finite() {
            self.status.phase_started_at_s
        } else {
            0.0
        };
        let seq = self.next_task_event_sequence.0;
        self.next_task_event_sequence.0 = seq.wrapping_add(1);
        self.task_events.push_back(TaskEvent {
            sequence: seq,
            timestamp_s: ts,
            kind: kind as i32,
            request_id: non_empty_or(request_id, &self.status.request_id),
            status: self.status.clone(),
        });
    }

    fn select_current_point(&mut self) -> bool {
        while self.status.point_index < self.route.points.len()
            && !self.route.points[self.status.point_index].enabled
        {
            self.status.point_index += 1;
        }
        if self.status.point_index >= self.route.points.len() {
            return false;
        }
        self.status.action = self.route.points[self.status.point_index].action.clone();
        true
    }

    fn begin_planning(&mut self, now_s: f64, reason: impl AsRef<[u8]>) -> bool {
        if !now_s.is_finite() {
            self.fail(b"invalid_transition_time", now_s);
            return false;
        }
        self.reset_point_phase();
        self.clear_loop_wait();
        self.goal_submitted = false;
        self.enter_state(RunState::Planning, reason, now_s, Some(0.0), b"");
        true
    }

    fn begin_loop_wait(&mut self, now_s: f64, remaining_s: f64) -> bool {
        if remaining_s == 0.0 {
            return self.begin_planning(now_s, b"next_loop");
        }
        if !now_s.is_finite() {
            return false;
        }
        self.reset_point_phase();
        self.goal_submitted = false;
        self.waiting_next_loop = true;
        self.loop_wait_remaining_s = remaining_s;
        self.enter_state(RunState::WaitingNextLoop, b"waiting_next_loop", now_s, Some(now_s + remaining_s), b"");
        true
    }

    fn begin_dwell(&mut self, now_s: f64) {
        self.dwell_deadline_s = now_s + self.route.points[self.status.point_index].dwell_s;
        self.stable_sample_count = 0;
        self.enter_state(RunState::Dwelling, b"point_settled_dwelling", now_s, Some(self.dwell_deadline_s), b"");
    }

    fn begin_action(&mut self, now_s: f64) {
        self.dwell_deadline_s = 0.0;
        self.action_started = false;
        self.action_request_serial += 1;
        let suffix = format!("-action-{}", self.action_request_serial);
        self.status.action_request_id = prefixed(&self.status.task_id, suffix.as_bytes());
        self.enter_state(RunState::ActionPending, b"point_action_pending", now_s, Some(now_s + ACTION_TIMEOUT_S), b"");
    }

    fn handle_point_failure(&mut self, reason: Vec<u8>, now_s: f64) {
        self.goal_submitted = false;
        self.reset_point_phase();
        if self.route.failure_policy == FailurePolicy::Retry as i32
            && self.status.retry_count < self.route.max_retries
        {
            self.status.retry_count += 1;
            let _ = self.begin_planning(now_s, reason);
            return;
        }
        if self.route.failure_policy == FailurePolicy::Skip as i32 {
            self.emit_event(TaskEventKind::Milestone, prefixed(b"point_skipped:", &reason), now_s, b"");
            self.advance_or_finish(now_s, false);
            return;
        }
        self.fail(reason, now_s);
    }

    fn clear_loop_wait(&mut self) {
        self.waiting_next_loop = false;
        self.loop_wait_remaining_s = 0.0;
    }

    fn reset_arrival_stability(&mut self) {
        self.stable_sample_count = 0;
        self.status.stable_since_s = 0.0;
    }

    fn reset_point_phase(&mut self) {
        self.dwell_deadline_s = 0.0;
        self.last_arrival_sample_s = 0.0;
        self.has_arrival_sample = false;
        self.stable_sample_count = 0;
        self.action_started = false;
        self.route_completion_pending = false;
        self.status.action_request_id.clear();
        (self.status.phase_started_at_s, self.status.stable_since_s, self.status.deadline_s) = (0.0, 0.0, 0.0);
    }

    fn advance_point(&mut self) -> bool {
        self.status.retry_count = 0;
        self.status.point_index += 1;
        if self.select_current_point() {
            return true;
        }
        self.status.loop_index += 1;
        if self.route.loop_count == 0 || self.status.loop_index < self.route.loop_count {
            self.status.point_index = 0;
            if self.select_current_point() {
                return true;
            }
        }
        false
    }

    fn advance_or_finish(&mut self, now_s: f64, completed: bool) {
        if completed {
            self.emit_event(TaskEventKind::Milestone, b"point_completed", now_s, b"");
        }
        self.reset_point_phase();
        let (prev_point, prev_loop) = (self.status.point_index, self.status.loop_index);
        if self.advance_point() {
            if prev_loop != self.status.loop_index && self.route.loop_interval_s > 0.0 {
                let _ = self.begin_loop_wait(now_s, self.route.loop_interval_s);
            } else {
                let reason: &[u8] = if prev_loop == self.status.loop_index {
                    b"next_point"
                } else {
                    b"next_loop"
                };
                let _ = self.begin_planning(now_s, reason);
            }
            return;
        }
        self.await_route_stop(prev_point, prev_loop);
    }

    fn await_route_stop(&mut self, last_point: usize, last_loop: u32) {
        self.status.point_index = last_point;
        self.status.loop_index = last_loop;
        self.status.reason = b"route_stop_requested".to_vec();
        self.route_completion_pending = true;
    }

    fn fail_err(&mut self, reason: impl AsRef<[u8]>, now_s: f64) -> Result<(), Vec<u8>> {
        self.fail(reason, now_s);
        Err(self.status.reason.clone())
    }

    fn fail(&mut self, reason: impl AsRef<[u8]>, now_s: f64) {
        self.reset_point_phase();
        self.goal_submitted = false;
        self.clear_loop_wait();
        self.pending_stop_reason.clear();
        self.enter_state(RunState::Failed, reason, now_s, None, b"");
    }
}
