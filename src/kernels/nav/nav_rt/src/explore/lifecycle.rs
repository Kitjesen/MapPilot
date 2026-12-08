use std::collections::VecDeque;

use lingtu_zenoh_bus::generated::{enums, messages as msg};

use super::*;

#[derive(Clone, Debug, Default)]
pub struct OutboxStats {
    pub accepted: u64,
    pub rejected_invalid: u64,
    pub rejected_backpressure: u64,
    pub delivered: u64,
    pub delivery_failures: u64,
    pub pending: usize,
}

pub struct RunEventOutbox {
    boot_id: String,
    capacity: usize,
    next_seq: u64,
    pending: VecDeque<msg::ExplorationRunEvent>,
    stats: OutboxStats,
}

impl RunEventOutbox {
    pub fn new(boot_id: String, capacity: usize) -> Self {
        Self {
            boot_id,
            capacity: capacity.max(1),
            next_seq: 1,
            pending: VecDeque::new(),
            stats: OutboxStats::default(),
        }
    }

    pub fn boot_id(&self) -> &str {
        &self.boot_id
    }

    pub fn stats(&self) -> &OutboxStats {
        &self.stats
    }

    pub fn can_record(&self, count: usize) -> bool {
        self.pending.len() <= self.capacity && count <= self.capacity - self.pending.len()
    }

    pub fn can_record_motion_stop(&self, count: usize) -> bool {
        let normal_rem = self.capacity.saturating_sub(self.pending.len());
        let reserve_used = self.pending.len().saturating_sub(self.capacity);
        let reserve_rem = MOTION_STOP_RESERVE.saturating_sub(reserve_used);
        count <= normal_rem + reserve_rem
    }

    pub fn push(&mut self, mut ev: msg::ExplorationRunEvent, motion_stop: bool) -> bool {
        if !ev.timestamp_s.is_finite()
            || ev.timestamp_s <= 0.0
            || ev.frame_id != "map"
            || !valid_run_id(&ev.exploration_run_id)
            || ev.start_request_id.is_empty()
            || ev.command_request_id.is_empty()
            || ev.product_session_id.is_empty()
            || ev.reason.is_empty()
            || self.next_seq == 0
        {
            self.stats.rejected_invalid += 1;
            return false;
        }
        let ok_cap = if motion_stop {
            self.can_record_motion_stop(1)
        } else {
            self.can_record(1)
        };
        if !ok_cap {
            self.stats.rejected_backpressure += 1;
            return false;
        }
        ev.boot_id = self.boot_id.clone();
        ev.event_sequence = self.next_seq;
        self.next_seq = self.next_seq.checked_add(1).unwrap_or(0);
        self.pending.push_back(ev);
        self.stats.accepted += 1;
        self.stats.pending = self.pending.len();
        true
    }

    pub fn flush<F>(&mut self, max_events: usize, mut send: F) -> usize
    where
        F: FnMut(&msg::ExplorationRunEvent) -> bool,
    {
        let mut delivered = 0usize;
        while delivered < max_events {
            let Some(front) = self.pending.front() else {
                break;
            };
            if !send(front) {
                self.stats.delivery_failures += 1;
                break;
            }
            self.pending.pop_front();
            delivered += 1;
            self.stats.delivered += 1;
        }
        self.stats.pending = self.pending.len();
        delivered
    }
}

#[derive(Clone, Debug, Default)]
pub struct RunBinding {
    pub exploration_run_id: String,
    pub start_request_id: String,
    pub product_session_id: String,
    pub route: String,
    pub map_id: String,
    pub map_content_epoch: i64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PendingTerminal {
    None,
    Paused,
    Cancelled,
    Failed,
}

pub struct RunLifecycle {
    binding: RunBinding,
    active: bool,
    state: i32,
    pending_terminal: PendingTerminal,
    pending_cmd_req_id: String,
    pending_reason: String,
    stop_failure_recorded: bool,
}

impl Default for RunLifecycle {
    fn default() -> Self {
        Self {
            binding: RunBinding::default(),
            active: false,
            state: 0,
            pending_terminal: PendingTerminal::None,
            pending_cmd_req_id: String::new(),
            pending_reason: String::new(),
            stop_failure_recorded: false,
        }
    }
}

impl RunLifecycle {
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn stop_confirmation_pending(&self) -> bool {
        self.active && self.pending_terminal != PendingTerminal::None
    }

    fn make_event(
        &self,
        kind: i32,
        state: i32,
        cmd_req_id: &str,
        timestamp_s: f64,
        reason: &str,
        stop_confirmed: bool,
        stop_reason: &str,
    ) -> msg::ExplorationRunEvent {
        msg::ExplorationRunEvent {
            timestamp_s,
            frame_id: "map".into(),
            boot_id: String::new(),
            event_sequence: 0,
            kind,
            exploration_run_id: self.binding.exploration_run_id.clone(),
            start_request_id: self.binding.start_request_id.clone(),
            command_request_id: cmd_req_id.to_owned(),
            product_session_id: self.binding.product_session_id.clone(),
            state,
            route: self.binding.route.clone(),
            map_id: self.binding.map_id.clone(),
            map_content_epoch: self.binding.map_content_epoch,
            reason: reason.to_owned(),
            motion_stop_confirmed: stop_confirmed,
            motion_stop_reason: stop_reason.to_owned(),
        }
    }

    pub fn start(&mut self, outbox: &mut RunEventOutbox, binding: RunBinding, now_s: f64, reason: &str) -> bool {
        let Some(route) = Route::parse(&binding.route) else {
            return false;
        };
        if self.active
            || !valid_run_id(&binding.exploration_run_id)
            || binding.start_request_id.is_empty()
            || binding.product_session_id.is_empty()
            || !canonical_route_map_id(route, &binding.map_id, binding.map_content_epoch)
            || !outbox.can_record(2)
        {
            return false;
        }
        self.binding = binding;
        let e1 = self.make_event(
            enums::ExplorationRunEventKind::ADMITTED,
            enums::ExplorationRunState::ADMITTED,
            &self.binding.start_request_id,
            now_s,
            reason,
            false,
            "",
        );
        let e2 = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::RUNNING,
            &self.binding.start_request_id,
            now_s,
            "exploration_running",
            false,
            "",
        );
        if !outbox.push(e1, false) || !outbox.push(e2, false) {
            return false;
        }
        self.active = true;
        self.state = enums::ExplorationRunState::RUNNING;
        self.pending_terminal = PendingTerminal::None;
        self.pending_cmd_req_id.clear();
        self.pending_reason.clear();
        self.stop_failure_recorded = false;
        true
    }

    fn finish_without_motion(
        &mut self,
        outbox: &mut RunEventOutbox,
        state: i32,
        cmd_req_id: &str,
        now_s: f64,
        reason: &str,
        motion_stop: bool,
    ) -> bool {
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            state,
            cmd_req_id,
            now_s,
            reason,
            true,
            "no_pending_motion",
        );
        if !outbox.push(ev, motion_stop) {
            return false;
        }
        self.state = state;
        self.pending_terminal = PendingTerminal::None;
        self.pending_cmd_req_id.clear();
        self.pending_reason.clear();
        self.stop_failure_recorded = false;
        if is_terminal_run_state(state) {
            self.active = false;
        }
        true
    }

    pub fn pause(
        &mut self,
        outbox: &mut RunEventOutbox,
        cmd_req_id: &str,
        now_s: f64,
        reason: &str,
        motion_pending: bool,
    ) -> bool {
        if !self.active || self.state != enums::ExplorationRunState::RUNNING || cmd_req_id.is_empty() {
            return false;
        }
        if !motion_pending {
            return self.finish_without_motion(
                outbox,
                enums::ExplorationRunState::PAUSED,
                cmd_req_id,
                now_s,
                reason,
                true,
            );
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::PAUSING,
            cmd_req_id,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = enums::ExplorationRunState::PAUSING;
        self.pending_terminal = PendingTerminal::Paused;
        self.pending_cmd_req_id = cmd_req_id.to_owned();
        self.pending_reason = reason.to_owned();
        self.stop_failure_recorded = false;
        true
    }

    pub fn resume(&mut self, outbox: &mut RunEventOutbox, cmd_req_id: &str, now_s: f64, reason: &str) -> bool {
        if !self.active
            || self.state != enums::ExplorationRunState::PAUSED
            || self.stop_confirmation_pending()
            || cmd_req_id.is_empty()
        {
            return false;
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::RUNNING,
            cmd_req_id,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, false) {
            return false;
        }
        self.state = enums::ExplorationRunState::RUNNING;
        true
    }

    pub fn cancel(
        &mut self,
        outbox: &mut RunEventOutbox,
        cmd_req_id: &str,
        now_s: f64,
        reason: &str,
        motion_pending: bool,
    ) -> bool {
        if !self.active || cmd_req_id.is_empty() {
            return false;
        }
        if self.stop_confirmation_pending() {
            self.pending_terminal = PendingTerminal::Cancelled;
            self.pending_cmd_req_id = cmd_req_id.to_owned();
            self.pending_reason = reason.to_owned();
            return true;
        }
        if !motion_pending {
            return self.finish_without_motion(
                outbox,
                enums::ExplorationRunState::CANCELLED,
                cmd_req_id,
                now_s,
                reason,
                true,
            );
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::CANCELLING,
            cmd_req_id,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = enums::ExplorationRunState::CANCELLING;
        self.pending_terminal = PendingTerminal::Cancelled;
        self.pending_cmd_req_id = cmd_req_id.to_owned();
        self.pending_reason = reason.to_owned();
        self.stop_failure_recorded = false;
        true
    }

    pub fn complete(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str) -> bool {
        if !self.active
            || self.state != enums::ExplorationRunState::RUNNING
            || self.stop_confirmation_pending()
        {
            return false;
        }
        let start_req = self.binding.start_request_id.clone();
        self.finish_without_motion(
            outbox,
            enums::ExplorationRunState::COMPLETED,
            &start_req,
            now_s,
            reason,
            false,
        )
    }

    pub fn fail(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str, motion_pending: bool) -> bool {
        if !self.active {
            return false;
        }
        let start_req = self.binding.start_request_id.clone();
        if !motion_pending {
            return self.finish_without_motion(
                outbox,
                enums::ExplorationRunState::FAILED,
                &start_req,
                now_s,
                reason,
                true,
            );
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            enums::ExplorationRunState::CANCELLING,
            &start_req,
            now_s,
            reason,
            false,
            "",
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = enums::ExplorationRunState::CANCELLING;
        self.pending_terminal = PendingTerminal::Failed;
        self.pending_cmd_req_id = start_req;
        self.pending_reason = reason.to_owned();
        self.stop_failure_recorded = false;
        true
    }

    pub fn confirm_motion_stop(
        &mut self,
        outbox: &mut RunEventOutbox,
        now_s: f64,
        stop_reason: &str,
    ) -> bool {
        if !self.active || self.pending_terminal == PendingTerminal::None || stop_reason.is_empty() {
            return false;
        }
        let target = match self.pending_terminal {
            PendingTerminal::Paused => enums::ExplorationRunState::PAUSED,
            PendingTerminal::Cancelled => enums::ExplorationRunState::CANCELLED,
            PendingTerminal::Failed => enums::ExplorationRunState::FAILED,
            PendingTerminal::None => return false,
        };
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STATE_CHANGED,
            target,
            &self.pending_cmd_req_id,
            now_s,
            &self.pending_reason,
            true,
            stop_reason,
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.state = target;
        self.pending_terminal = PendingTerminal::None;
        self.pending_cmd_req_id.clear();
        self.pending_reason.clear();
        self.stop_failure_recorded = false;
        if is_terminal_run_state(target) {
            self.active = false;
        }
        true
    }

    pub fn record_stop_failure(&mut self, outbox: &mut RunEventOutbox, now_s: f64, reason: &str) -> bool {
        if !self.active || self.pending_terminal == PendingTerminal::None || reason.is_empty() {
            return false;
        }
        if self.stop_failure_recorded {
            return true;
        }
        let ev = self.make_event(
            enums::ExplorationRunEventKind::STOP_CONFIRMATION_FAILED,
            self.state,
            &self.pending_cmd_req_id,
            now_s,
            reason,
            false,
            reason,
        );
        if !outbox.push(ev, true) {
            return false;
        }
        self.stop_failure_recorded = true;
        true
    }
}

// ============================================================================
// Goal Command Lane (Route::Map) & Segment Correlation (Route::Live)
// ============================================================================

