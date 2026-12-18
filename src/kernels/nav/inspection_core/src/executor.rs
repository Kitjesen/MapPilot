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

pub fn reconcile_task_event_after_restart(
    checkpoint: &TaskEvent,
    timestamp_s: f64,
) -> RestartTaskEventResult {
    let validation = validate_task_event(checkpoint);
    if !validation.ok {
        return RestartTaskEventResult {
            reason: format!("invalid_checkpoint:{}", validation.reason),
            ..Default::default()
        };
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
        return RestartTaskEventResult {
            reason: "checkpoint_state_not_recoverable".to_string(),
            ..Default::default()
        };
    }
    if !timestamp_s.is_finite() || timestamp_s < 0.0 {
        return RestartTaskEventResult {
            reason: "restart_timestamp_invalid".to_string(),
            ..Default::default()
        };
    }
    if checkpoint.sequence == u64::MAX {
        return RestartTaskEventResult {
            reason: "checkpoint_sequence_exhausted".to_string(),
            ..Default::default()
        };
    }

    let mut restored = checkpoint.clone();
    restored.sequence += 1;
    restored.timestamp_s = timestamp_s;
    restored.kind = TaskEventKind::StateChanged as i32;
    restored.request_id = restored.status.request_id.clone();
    let cancelling = checkpoint.status.state == RunState::Cancelling as i32;
    restored.status.state = if cancelling {
        RunState::Cancelled as i32
    } else {
        RunState::Paused as i32
    };
    restored.status.action_request_id.clear();
    restored.status.phase_started_at_s = 0.0;
    restored.status.stable_since_s = 0.0;
    restored.status.deadline_s = 0.0;
    let waiting_loop = checkpoint.status.state == RunState::WaitingNextLoop as i32
        || checkpoint
            .status
            .reason
            .starts_with(b"loop_wait_pause_requested")
        || checkpoint.status.reason == b"loop_wait_paused"
        || checkpoint.status.reason == b"restart_loop_wait_resume_required";
    restored.status.reason = if cancelling {
        b"cancelled_after_restart".to_vec()
    } else if waiting_loop {
        b"restart_loop_wait_resume_required".to_vec()
    } else {
        b"restart_resume_required".to_vec()
    };

    let restored_validation = validate_task_event(&restored);
    if !restored_validation.ok {
        return RestartTaskEventResult {
            reason: format!("restart_event_invalid:{}", restored_validation.reason),
            ..Default::default()
        };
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

#[derive(Clone)]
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
    next_task_event_sequence: u64,
}

impl Default for Executor {
    fn default() -> Self {
        Self::new()
    }
}

impl Executor {
    pub fn new() -> Self {
        Self {
            route: Route::default(),
            status: RunStatus::default(),
            has_route: false,
            goal_submitted: false,
            dwell_deadline_s: 0.0,
            last_arrival_sample_s: 0.0,
            has_arrival_sample: false,
            stable_sample_count: 0,
            action_request_serial: 0,
            action_started: false,
            route_completion_pending: false,
            pending_stop_reason: Vec::new(),
            waiting_next_loop: false,
            loop_wait_remaining_s: 0.0,
            task_events: VecDeque::new(),
            next_task_event_sequence: 1,
        }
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
        self.waiting_next_loop = false;
        self.loop_wait_remaining_s = 0.0;
        self.reset_point_phase();
        self.status.state = RunState::Validating as i32;

        if !now_s.is_finite() {
            self.fail(b"invalid_start_time".to_vec(), now_s);
            return Err(self.status.reason.clone());
        }
        let validation = validate_route(&route);
        if !validation.ok {
            self.fail(validation.reason.as_bytes().to_vec(), now_s);
            return Err(validation.reason.as_bytes().to_vec());
        }
        if !safe_task_id(&task_id) || task_id.len() > 96 {
            self.fail(b"invalid_task_id".to_vec(), now_s);
            return Err(self.status.reason.clone());
        }
        if !request_id.is_empty() && (!safe_task_id(&request_id) || request_id.len() > 96) {
            self.fail(b"invalid_request_id".to_vec(), now_s);
            return Err(self.status.reason.clone());
        }
        if !request_id.is_empty() && task_id == request_id {
            self.fail(b"task_id_must_differ_from_request_id".to_vec(), now_s);
            return Err(self.status.reason.clone());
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
            self.fail(b"route_map_content_epoch_mismatch".to_vec(), now_s);
            return Err(self.status.reason.clone());
        }
        self.status.point_index = 0;
        self.status.loop_index = 0;
        self.status.retry_count = 0;
        self.goal_submitted = false;
        self.reset_point_phase();
        if !self.select_current_point() {
            self.fail(b"route_has_no_enabled_points".to_vec(), now_s);
            return Err(self.status.reason.clone());
        }
        let req_id = self.status.request_id.clone();
        self.record_task_event(TaskEventKind::TaskAccepted, now_s, &req_id);
        if !self.begin_planning(now_s, b"route_started".to_vec()) {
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
        if self.has_route
            || self.status.state != RunState::Idle as i32
            || !self.task_events.is_empty()
        {
            return RestartTaskEventResult {
                reason: "executor_not_fresh".to_string(),
                ..Default::default()
            };
        }
        let mut recovery = reconcile_task_event_after_restart(checkpoint, now_s);
        if !recovery.ok {
            return recovery;
        }
        let validation = validate_route(&route);
        if !validation.ok {
            return RestartTaskEventResult {
                reason: format!("restart_route_invalid:{}", validation.reason),
                ..Default::default()
            };
        }
        let saved = &checkpoint.status;
        if route.id != saved.route_id
            || route.revision != saved.route_revision
            || route.map_id != saved.map_id
            || route.map_content_epoch != saved.map_content_epoch
            || validation.enabled_points != saved.point_count
        {
            return RestartTaskEventResult {
                reason: "restart_route_mismatch".to_string(),
                ..Default::default()
            };
        }
        if !is_terminal_run_state(saved.state)
            && (saved.point_index >= route.points.len()
                || !route.points[saved.point_index].enabled
                || (route.loop_count > 0 && saved.loop_index >= route.loop_count))
        {
            return RestartTaskEventResult {
                reason: "restart_route_progress_invalid".to_string(),
                ..Default::default()
            };
        }
        if recovery.event.sequence >= u64::MAX - 1 {
            return RestartTaskEventResult {
                reason: "checkpoint_sequence_exhausted".to_string(),
                ..Default::default()
            };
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
        self.next_task_event_sequence = recovery.event.sequence + 1;

        let completed_point = saved.reason.starts_with(b"route_stop_unconfirmed:")
            || checkpoint.kind == TaskEventKind::EvidenceRecorded as i32
            || (checkpoint.kind == TaskEventKind::Milestone as i32
                && (saved.reason == b"point_completed"
                    || saved.reason.starts_with(b"point_skipped:")));
        let previous_loop = self.status.loop_index;
        if self.status.state == RunState::Paused as i32 && completed_point {
            if !self.advance_point() {
                self.await_route_stop(saved.point_index, previous_loop);
            } else if previous_loop != self.status.loop_index && self.route.loop_interval_s > 0.0 {
                self.status.reason = b"restart_loop_wait_resume_required".to_vec();
            }
        }
        self.waiting_next_loop = self.status.state == RunState::Paused as i32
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
            || self.status.state == RunState::Paused as i32
            || self.status.state == RunState::Pausing as i32
            || self.status.state == RunState::Cancelling as i32
        {
            return false;
        }
        if !self.set_request_id(request_id) {
            return false;
        }
        if self.status.state == RunState::WaitingNextLoop as i32 {
            let remaining = self.status.deadline_s - now_s;
            self.loop_wait_remaining_s = if remaining > 0.0 { remaining } else { 0.0 };
        }
        self.pending_stop_reason = if reason.is_empty() {
            b"paused".to_vec()
        } else {
            reason.to_vec()
        };
        self.status.state = RunState::Pausing as i32;
        self.status.reason = if self.waiting_next_loop {
            b"loop_wait_pause_requested".to_vec()
        } else {
            b"pause_requested".to_vec()
        };
        self.goal_submitted = false;
        self.reset_point_phase();
        self.record_task_event(TaskEventKind::StateChanged, now_s, request_id);
        true
    }

    pub fn commit_pause(&mut self, now_s: f64) -> bool {
        if self.status.state != RunState::Pausing as i32 {
            return false;
        }
        self.status.state = RunState::Paused as i32;
        self.status.reason = if self.waiting_next_loop {
            b"loop_wait_paused".to_vec()
        } else {
            self.pending_stop_reason.clone()
        };
        self.pending_stop_reason.clear();
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
        true
    }

    pub fn request_cancel(&mut self, reason: &[u8], request_id: &[u8], now_s: f64) -> bool {
        if !self.active()
            || self.status.state == RunState::Pausing as i32
            || self.status.state == RunState::Cancelling as i32
        {
            return false;
        }
        if !self.set_request_id(request_id) {
            return false;
        }
        self.waiting_next_loop = false;
        self.loop_wait_remaining_s = 0.0;
        self.pending_stop_reason = if reason.is_empty() {
            b"cancelled".to_vec()
        } else {
            reason.to_vec()
        };
        self.status.state = RunState::Cancelling as i32;
        self.status.reason = b"cancel_requested".to_vec();
        self.goal_submitted = false;
        self.reset_point_phase();
        self.record_task_event(TaskEventKind::StateChanged, now_s, request_id);
        true
    }

    pub fn commit_cancel(&mut self, now_s: f64) -> bool {
        if self.status.state != RunState::Cancelling as i32 {
            return false;
        }
        self.status.state = RunState::Cancelled as i32;
        self.status.reason = std::mem::take(&mut self.pending_stop_reason);
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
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
        self.status.state = RunState::Succeeded as i32;
        self.status.point_index = self.status.point_count;
        self.status.loop_index = self.route.loop_count;
        self.status.action.clear();
        self.status.reason = b"route_complete".to_vec();
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
        true
    }

    pub fn mark_stop_confirmation_failed(&mut self, reason: &[u8], now_s: f64) {
        if self.route_completion_pending {
            let mut full = b"route_stop_unconfirmed:".to_vec();
            full.extend_from_slice(reason);
            self.status.reason = full;
            self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
            return;
        }
        if self.status.state != RunState::Pausing as i32
            && self.status.state != RunState::Cancelling as i32
        {
            return;
        }
        let base = if reason.is_empty() {
            b"stop_confirmation_unconfirmed".to_vec()
        } else {
            reason.to_vec()
        };
        if self.waiting_next_loop {
            let mut full = b"loop_wait_pause_requested:".to_vec();
            full.extend_from_slice(&base);
            self.status.reason = full;
        } else {
            self.status.reason = base;
        }
        self.record_task_event(TaskEventKind::StopConfirmationFailed, now_s, b"");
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
        if self.status.state != RunState::Paused as i32
            || self.route_completion_pending
            || !self.map_matches(active_map_id, active_map_content_epoch)
        {
            return false;
        }
        if !self.set_request_id(request_id) {
            return false;
        }
        if self.waiting_next_loop {
            return self.begin_loop_wait(now_s, self.loop_wait_remaining_s);
        }
        self.begin_planning(now_s, b"resumed_replan_current_leg".to_vec())
    }

    pub fn cancel(&mut self, reason: &[u8]) -> bool {
        self.request_cancel(reason, b"", 0.0) && self.commit_cancel(0.0)
    }

    pub fn pending_goal(&self) -> Option<&Point> {
        if self.route_completion_pending {
            return None;
        }
        if !self.has_route
            || self.status.state != RunState::Planning as i32
            || self.goal_submitted
            || self.status.point_index >= self.route.points.len()
        {
            return None;
        }
        Some(&self.route.points[self.status.point_index])
    }

    pub fn on_planning_started(&mut self, now_s: f64) -> bool {
        if self.status.state != RunState::Planning as i32
            || self.goal_submitted
            || !now_s.is_finite()
        {
            return false;
        }
        self.goal_submitted = true;
        self.status.reason = b"planning_started".to_vec();
        self.record_task_event(TaskEventKind::Milestone, now_s, b"");
        true
    }

    pub fn on_plan_ready(&mut self, now_s: f64) -> bool {
        if self.status.state != RunState::Planning as i32
            || !self.goal_submitted
            || !now_s.is_finite()
        {
            return false;
        }
        self.status.state = RunState::Navigating as i32;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = 0.0;
        self.status.reason = b"leg_path_ready".to_vec();
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
        true
    }

    pub fn on_leg_failed(&mut self, reason: &[u8], now_s: f64) {
        if self.status.state != RunState::Planning as i32 {
            return;
        }
        let msg = if reason.is_empty() {
            b"leg_failed".to_vec()
        } else {
            reason.to_vec()
        };
        self.handle_point_failure(msg, now_s);
    }

    pub fn on_navigation_failed(&mut self, reason: &[u8], now_s: f64) -> bool {
        if self.status.state != RunState::Navigating as i32 || !now_s.is_finite() {
            return false;
        }
        let msg = if reason.is_empty() {
            b"navigation_failed".to_vec()
        } else {
            reason.to_vec()
        };
        self.handle_point_failure(msg, now_s);
        true
    }

    pub fn on_goal_reached(&mut self, now_s: f64) {
        if self.status.state != RunState::Navigating as i32
            || self.status.point_index >= self.route.points.len()
            || !now_s.is_finite()
        {
            return;
        }
        self.goal_submitted = false;
        self.reset_point_phase();
        self.status.state = RunState::Settling as i32;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = now_s + SETTLING_TIMEOUT_S;
        self.status.reason = b"point_reached_settling".to_vec();
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
    }

    pub fn on_arrival_sample(&mut self, sample: ArrivalSample, now_s: f64) -> bool {
        if self.status.state != RunState::Settling as i32
            || !now_s.is_finite()
            || !sample.sample_time_s.is_finite()
            || !sample.linear_speed_mps.is_finite()
            || !sample.angular_speed_radps.is_finite()
        {
            return false;
        }

        let previous_sample_s = self.last_arrival_sample_s;
        let had_previous_sample = self.has_arrival_sample;
        let monotonic = !had_previous_sample || sample.sample_time_s > previous_sample_s;
        let age_s = now_s - sample.sample_time_s;
        let fresh = (-ARRIVAL_FUTURE_TOLERANCE_S..=ARRIVAL_SAMPLE_MAX_AGE_S).contains(&age_s);
        if !monotonic || !fresh {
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
        if self.route_completion_pending {
            return None;
        }
        if !self.has_route
            || self.status.state != RunState::ActionPending as i32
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

    pub fn on_action_started(&mut self, request_id: &[u8], now_s: f64) -> bool {
        if self.status.state != RunState::ActionPending as i32
            || self.action_started
            || request_id != self.status.action_request_id.as_slice()
            || !now_s.is_finite()
            || (self.status.deadline_s > 0.0 && now_s >= self.status.deadline_s)
        {
            return false;
        }
        self.action_started = true;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = now_s + ACTION_TIMEOUT_S;
        self.status.reason = b"point_action_started".to_vec();
        self.record_task_event(TaskEventKind::Milestone, now_s, request_id);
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
        if self.status.state != RunState::ActionPending as i32
            || !self.action_started
            || request_id != self.status.action_request_id.as_slice()
            || !now_s.is_finite()
            || (self.status.deadline_s > 0.0 && now_s >= self.status.deadline_s)
        {
            return false;
        }
        if success {
            if !safe_id(evidence_id) {
                self.handle_point_failure(b"invalid_evidence_id".to_vec(), now_s);
                return true;
            }
            self.status.evidence_id = evidence_id.to_vec();
            self.status.reason = b"point_action_succeeded".to_vec();
            self.record_task_event(TaskEventKind::EvidenceRecorded, now_s, request_id);
            self.reset_point_phase();
            self.advance_or_finish(now_s, true);
            return true;
        }
        let msg = if reason.is_empty() {
            b"action_failed".to_vec()
        } else {
            reason.to_vec()
        };
        self.handle_point_failure(msg, now_s);
        true
    }

    pub fn tick(&mut self, now_s: f64) {
        if !now_s.is_finite() || self.route_completion_pending {
            return;
        }
        if self.status.state == RunState::WaitingNextLoop as i32 && now_s >= self.status.deadline_s
        {
            let _ = self.begin_planning(now_s, b"next_loop".to_vec());
            return;
        }
        if self.status.state == RunState::Settling as i32
            && self.status.deadline_s > 0.0
            && now_s >= self.status.deadline_s
        {
            self.handle_point_failure(b"settling_timeout".to_vec(), now_s);
            return;
        }
        if self.status.state == RunState::Dwelling as i32 && now_s >= self.dwell_deadline_s {
            if self.status.action.is_empty() {
                self.reset_point_phase();
                self.advance_or_finish(now_s, true);
            } else {
                self.begin_action(now_s);
            }
            return;
        }
        if self.status.state == RunState::ActionPending as i32
            && self.status.deadline_s > 0.0
            && now_s >= self.status.deadline_s
        {
            self.handle_point_failure(b"action_timeout".to_vec(), now_s);
        }
    }

    pub fn on_map_changed(&mut self, active_map_id: &[u8], active_map_content_epoch: i64) {
        if self.active()
            && self.status.state != RunState::Pausing as i32
            && self.status.state != RunState::Cancelling as i32
            && !self.map_matches(active_map_id, active_map_content_epoch)
        {
            let phase_start = self.status.phase_started_at_s;
            self.fail(b"active_map_changed".to_vec(), phase_start);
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
        if max_events == 0 {
            return 0;
        }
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
        if self.status.state != RunState::Idle as i32
            || self.has_route
            || !self.task_events.is_empty()
            || next_sequence == 0
            || next_sequence < self.next_task_event_sequence
            || next_sequence == u64::MAX
        {
            return false;
        }
        self.next_task_event_sequence = next_sequence;
        true
    }

    pub fn next_task_event_sequence(&self) -> u64 {
        self.next_task_event_sequence
    }

    pub fn pending_task_event_count(&self) -> usize {
        self.task_events.len()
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

    fn record_task_event(&mut self, kind: TaskEventKind, timestamp_s: f64, request_id: &[u8]) {
        if self.status.task_id.is_empty() {
            return;
        }
        let safe_timestamp = if timestamp_s.is_finite() {
            timestamp_s
        } else {
            self.status.phase_started_at_s
        };
        let ts = if safe_timestamp.is_finite() {
            safe_timestamp
        } else {
            0.0
        };
        let seq = self.next_task_event_sequence;
        self.next_task_event_sequence = self.next_task_event_sequence.wrapping_add(1);
        let req_id = if request_id.is_empty() {
            self.status.request_id.clone()
        } else {
            request_id.to_vec()
        };
        self.task_events.push_back(TaskEvent {
            sequence: seq,
            timestamp_s: ts,
            kind: kind as i32,
            request_id: req_id,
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

    fn begin_planning(&mut self, now_s: f64, reason: Vec<u8>) -> bool {
        if !now_s.is_finite() {
            self.fail(b"invalid_transition_time".to_vec(), now_s);
            return false;
        }
        self.reset_point_phase();
        self.waiting_next_loop = false;
        self.loop_wait_remaining_s = 0.0;
        self.goal_submitted = false;
        self.status.state = RunState::Planning as i32;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = 0.0;
        self.status.reason = reason;
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
        true
    }

    fn begin_loop_wait(&mut self, now_s: f64, remaining_s: f64) -> bool {
        if remaining_s == 0.0 {
            return self.begin_planning(now_s, b"next_loop".to_vec());
        }
        if !now_s.is_finite() {
            return false;
        }
        self.reset_point_phase();
        self.goal_submitted = false;
        self.waiting_next_loop = true;
        self.loop_wait_remaining_s = remaining_s;
        self.status.state = RunState::WaitingNextLoop as i32;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = now_s + remaining_s;
        self.status.reason = b"waiting_next_loop".to_vec();
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
        true
    }

    fn begin_dwell(&mut self, now_s: f64) {
        let dwell_s = self.route.points[self.status.point_index].dwell_s;
        self.dwell_deadline_s = now_s + dwell_s;
        self.status.state = RunState::Dwelling as i32;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = self.dwell_deadline_s;
        self.status.reason = b"point_settled_dwelling".to_vec();
        self.stable_sample_count = 0;
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
    }

    fn begin_action(&mut self, now_s: f64) {
        self.dwell_deadline_s = 0.0;
        self.action_started = false;
        self.status.state = RunState::ActionPending as i32;
        self.status.phase_started_at_s = now_s;
        self.status.deadline_s = now_s + ACTION_TIMEOUT_S;
        self.action_request_serial += 1;
        let mut req_id = self.status.task_id.clone();
        req_id.extend_from_slice(b"-action-");
        req_id.extend_from_slice(self.action_request_serial.to_string().as_bytes());
        self.status.action_request_id = req_id;
        self.status.reason = b"point_action_pending".to_vec();
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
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
            let mut msg = b"point_skipped:".to_vec();
            msg.extend_from_slice(&reason);
            self.status.reason = msg;
            self.record_task_event(TaskEventKind::Milestone, now_s, b"");
            self.advance_or_finish(now_s, false);
            return;
        }
        self.fail(reason, now_s);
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
        self.status.phase_started_at_s = 0.0;
        self.status.stable_since_s = 0.0;
        self.status.deadline_s = 0.0;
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
            self.status.reason = b"point_completed".to_vec();
            self.record_task_event(TaskEventKind::Milestone, now_s, b"");
        }
        self.reset_point_phase();
        let previous_point = self.status.point_index;
        let previous_loop = self.status.loop_index;
        if self.advance_point() {
            if previous_loop != self.status.loop_index && self.route.loop_interval_s > 0.0 {
                let _ = self.begin_loop_wait(now_s, self.route.loop_interval_s);
            } else {
                let reason = if previous_loop == self.status.loop_index {
                    b"next_point".to_vec()
                } else {
                    b"next_loop".to_vec()
                };
                let _ = self.begin_planning(now_s, reason);
            }
            return;
        }
        self.await_route_stop(previous_point, previous_loop);
    }

    fn await_route_stop(&mut self, last_point: usize, last_loop: u32) {
        self.status.point_index = last_point;
        self.status.loop_index = last_loop;
        self.status.reason = b"route_stop_requested".to_vec();
        self.route_completion_pending = true;
    }

    fn fail(&mut self, reason: Vec<u8>, now_s: f64) {
        self.reset_point_phase();
        self.status.state = RunState::Failed as i32;
        self.status.reason = reason;
        self.goal_submitted = false;
        self.waiting_next_loop = false;
        self.loop_wait_remaining_s = 0.0;
        self.pending_stop_reason.clear();
        self.record_task_event(TaskEventKind::StateChanged, now_s, b"");
    }
}
