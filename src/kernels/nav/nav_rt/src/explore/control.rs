use std::collections::{HashMap, VecDeque};

use lingtu_zenoh_bus::generated::enums;

use super::*;

#[derive(Clone, Debug)]
pub struct ControlInput {
    pub request_id: String,
    pub exploration_run_id: String,
    pub kind: i32,
    pub product_session_id: String,
    pub expected_product_session_id: String,
    pub reason: String,
    pub frame_id: String,
    pub stamp_s: f64,
    pub now_s: f64,
    pub max_age_s: f64,
    pub future_tolerance_s: f64,
    pub inputs_ready: bool,
    pub snapshot_ready: bool,
    pub goal_pending: bool,
    pub cancellation_pending: bool,
    pub event_capacity_ready: bool,
    pub has_directed_target: bool,
    pub directed_target_x: f64,
    pub directed_target_y: f64,
    pub directed_target_ttl_s: f64,
    pub max_directed_target_ttl_s: f64,
}

#[derive(Clone, Debug, Default)]
pub struct ControlOutcome {
    pub accepted: bool,
    pub duplicate: bool,
    pub reason: String,
    pub exploration_run_id: String,
    pub product_session_id: String,
    pub intent_revision: u64,
    pub reset_planner: bool,
    pub clear_queue: bool,
    pub clear_history: bool,
    pub request_cancel: bool,
    pub cancel_reason: String,
    pub set_directed_target: bool,
    pub clear_directed_target: bool,
}

#[derive(Clone, Debug)]
struct CachedAck {
    kind: i32,
    run_id: String,
    session_id: String,
    has_target: bool,
    target_x: f64,
    target_y: f64,
    target_ttl: f64,
    accepted: bool,
    reason: String,
    intent_revision: u64,
}

fn same_f64(a: f64, b: f64) -> bool {
    a == b || (a.is_nan() && b.is_nan())
}

pub struct ExploreControl {
    cache_limit: usize,
    ack_cache: HashMap<String, CachedAck>,
    ack_order: VecDeque<String>,
    used_run_ids: HashSet<String>,
    active: bool,
    paused: bool,
    run_id: String,
    session_id: String,
    last_start_req: String,
    last_start_run: String,
    last_start_session: String,
}

impl ExploreControl {
    pub fn new(cache_limit: usize) -> Self {
        Self {
            cache_limit: cache_limit.max(1),
            ack_cache: HashMap::new(),
            ack_order: VecDeque::new(),
            used_run_ids: HashSet::new(),
            active: false,
            paused: false,
            run_id: String::new(),
            session_id: String::new(),
            last_start_req: String::new(),
            last_start_run: String::new(),
            last_start_session: String::new(),
        }
    }

    pub fn active(&self) -> bool {
        self.active
    }
    pub fn paused(&self) -> bool {
        self.paused
    }
    pub fn running(&self) -> bool {
        self.active && !self.paused
    }
    pub fn run_id(&self) -> &str {
        &self.run_id
    }
    pub fn session_id(&self) -> &str {
        &self.session_id
    }

    pub fn complete(&mut self) -> bool {
        if !self.active {
            return false;
        }
        self.active = false;
        self.paused = false;
        true
    }

    pub fn record_intent_outcome(&mut self, req_id: &str, accepted: bool, reason: &str, rev: u64) {
        if let Some(rec) = self.ack_cache.get_mut(req_id) {
            rec.accepted = accepted;
            rec.reason = reason.to_owned();
            rec.intent_revision = rev;
        }
    }

    pub fn record_intent_revision(&mut self, req_id: &str, rev: u64) {
        if let Some(rec) = self.ack_cache.get_mut(req_id) {
            rec.intent_revision = rev;
        }
    }

    fn finish(&mut self, req: &ControlInput, accepted: bool, reason: &str, mut out: ControlOutcome) -> ControlOutcome {
        out.accepted = accepted;
        out.reason = reason.to_owned();
        out.exploration_run_id = req.exploration_run_id.clone();
        out.product_session_id = req.product_session_id.clone();
        if !req.request_id.is_empty() {
            if !self.ack_cache.contains_key(&req.request_id) {
                self.ack_order.push_back(req.request_id.clone());
            }
            self.ack_cache.insert(
                req.request_id.clone(),
                CachedAck {
                    kind: req.kind,
                    run_id: req.exploration_run_id.clone(),
                    session_id: req.product_session_id.clone(),
                    has_target: req.has_directed_target,
                    target_x: req.directed_target_x,
                    target_y: req.directed_target_y,
                    target_ttl: req.directed_target_ttl_s,
                    accepted,
                    reason: out.reason.clone(),
                    intent_revision: out.intent_revision,
                },
            );
            while self.ack_order.len() > self.cache_limit {
                if let Some(old) = self.ack_order.pop_front() {
                    self.ack_cache.remove(&old);
                }
            }
        }
        out
    }

    fn start_session_err(req: &ControlInput) -> Option<&'static str> {
        if req.product_session_id.is_empty() {
            Some("exploration_product_session_id_empty")
        } else if req.expected_product_session_id.is_empty() {
            Some("exploration_product_session_unverified")
        } else if req.product_session_id != req.expected_product_session_id {
            Some("exploration_product_session_mismatch")
        } else {
            None
        }
    }

    fn active_session_err(&self, req: &ControlInput) -> Option<&'static str> {
        if req.exploration_run_id != self.run_id {
            Some("exploration_run_mismatch")
        } else if req.product_session_id.is_empty() {
            Some("exploration_product_session_id_empty")
        } else if req.product_session_id != self.session_id {
            Some("exploration_product_session_mismatch")
        } else {
            None
        }
    }

    pub fn apply(&mut self, req: &ControlInput) -> ControlOutcome {
        if req.request_id.is_empty() {
            return self.finish(req, false, "exploration_request_id_empty", ControlOutcome::default());
        }
        if let Some(cached) = self.ack_cache.get(&req.request_id) {
            let mut dup = ControlOutcome {
                duplicate: true,
                exploration_run_id: req.exploration_run_id.clone(),
                product_session_id: req.product_session_id.clone(),
                intent_revision: cached.intent_revision,
                ..Default::default()
            };
            if cached.kind != req.kind {
                dup.reason = "duplicate_request_id_kind_mismatch".into();
            } else if req.exploration_run_id != cached.run_id {
                dup.reason = "duplicate_request_id_run_mismatch".into();
            } else if req.kind == enums::ExplorationCommandKind::START {
                if let Some(err) = Self::start_session_err(req) {
                    dup.reason = err.into();
                } else if req.product_session_id != cached.session_id {
                    dup.reason = "duplicate_request_id_product_session_mismatch".into();
                } else {
                    dup.accepted = cached.accepted;
                    dup.reason = cached.reason.clone();
                }
            } else if req.product_session_id != cached.session_id {
                dup.reason = "duplicate_request_id_product_session_mismatch".into();
            } else if req.kind == enums::ExplorationCommandKind::SET_DIRECTED_TARGET
                && (req.has_directed_target != cached.has_target
                    || !same_f64(req.directed_target_x, cached.target_x)
                    || !same_f64(req.directed_target_y, cached.target_y)
                    || !same_f64(req.directed_target_ttl_s, cached.target_ttl))
            {
                dup.reason = "duplicate_request_id_directed_target_mismatch".into();
            } else {
                dup.accepted = cached.accepted;
                dup.reason = cached.reason.clone();
            }
            return dup;
        }
        if req.kind == enums::ExplorationCommandKind::START
            && !self.last_start_req.is_empty()
            && req.request_id == self.last_start_req
        {
            let mut dup = ControlOutcome {
                duplicate: true,
                exploration_run_id: req.exploration_run_id.clone(),
                product_session_id: req.product_session_id.clone(),
                ..Default::default()
            };
            if let Some(err) = Self::start_session_err(req) {
                dup.reason = err.into();
            } else if req.exploration_run_id != self.last_start_run {
                dup.reason = "duplicate_request_id_run_mismatch".into();
            } else if req.product_session_id != self.last_start_session {
                dup.reason = "duplicate_request_id_product_session_mismatch".into();
            } else {
                dup.accepted = true;
                dup.reason = "exploration_start_admitted".into();
            }
            return dup;
        }

        if !(enums::ExplorationCommandKind::START..=enums::ExplorationCommandKind::CONFIGURE_ROUTE)
            .contains(&req.kind)
        {
            return self.finish(req, false, "unknown_exploration_command", ControlOutcome::default());
        }
        if req.frame_id != "map" {
            return self.finish(req, false, "exploration_command_frame_must_be_map", ControlOutcome::default());
        }
        if !stamp_fresh(req.stamp_s, req.now_s, req.max_age_s, req.future_tolerance_s) {
            return self.finish(req, false, "exploration_command_stamp_stale", ControlOutcome::default());
        }
        if !valid_run_id(&req.exploration_run_id) {
            return self.finish(req, false, "exploration_run_id_invalid", ControlOutcome::default());
        }
        if req.exploration_run_id == req.request_id {
            return self.finish(req, false, "exploration_run_id_matches_request_id", ControlOutcome::default());
        }
        if req.request_id.len() > 128
            || req.product_session_id.len() > 128
            || req.expected_product_session_id.len() > 128
            || req.reason.len() > 256
        {
            return self.finish(req, false, "exploration_command_field_too_long", ControlOutcome::default());
        }

        let is_lifecycle = matches!(
            req.kind,
            enums::ExplorationCommandKind::START
                | enums::ExplorationCommandKind::PAUSE
                | enums::ExplorationCommandKind::RESUME
                | enums::ExplorationCommandKind::STOP
        );
        if is_lifecycle && !req.event_capacity_ready {
            return ControlOutcome {
                reason: "exploration_event_outbox_backpressure".into(),
                exploration_run_id: req.exploration_run_id.clone(),
                product_session_id: req.product_session_id.clone(),
                ..Default::default()
            };
        }

        match req.kind {
            enums::ExplorationCommandKind::START => {
                if let Some(err) = Self::start_session_err(req) {
                    return self.finish(req, false, err, ControlOutcome::default());
                }
                if self.active {
                    let msg = if req.product_session_id != self.session_id {
                        "exploration_product_session_conflict"
                    } else {
                        "exploration_start_conflict"
                    };
                    return self.finish(req, false, msg, ControlOutcome::default());
                }
                if self.used_run_ids.contains(&req.exploration_run_id) {
                    return self.finish(req, false, "exploration_run_id_reuse", ControlOutcome::default());
                }
                if req.goal_pending || req.cancellation_pending {
                    return self.finish(req, false, "exploration_stop_in_progress", ControlOutcome::default());
                }
                if !req.inputs_ready {
                    return self.finish(req, false, "exploration_inputs_not_ready", ControlOutcome::default());
                }
                self.active = true;
                self.paused = false;
                self.session_id = req.product_session_id.clone();
                self.run_id = req.exploration_run_id.clone();
                self.last_start_req = req.request_id.clone();
                self.last_start_session = req.product_session_id.clone();
                self.last_start_run = req.exploration_run_id.clone();
                self.used_run_ids.insert(req.exploration_run_id.clone());
                self.finish(
                    req,
                    true,
                    "exploration_start_admitted",
                    ControlOutcome {
                        reset_planner: true,
                        clear_queue: true,
                        clear_history: true,
                        clear_directed_target: true,
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::PAUSE => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if let Some(err) = self.active_session_err(req) {
                    return self.finish(req, false, err, ControlOutcome::default());
                }
                if self.paused {
                    return self.finish(req, true, "exploration_already_paused", ControlOutcome::default());
                }
                self.paused = true;
                self.finish(
                    req,
                    true,
                    "exploration_pause_admitted",
                    ControlOutcome {
                        clear_queue: true,
                        request_cancel: req.goal_pending,
                        cancel_reason: "exploration_paused".into(),
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::RESUME => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if let Some(err) = self.active_session_err(req) {
                    return self.finish(req, false, err, ControlOutcome::default());
                }
                if !self.paused {
                    return self.finish(req, true, "exploration_already_running", ControlOutcome::default());
                }
                if req.goal_pending || req.cancellation_pending {
                    return self.finish(req, false, "exploration_pause_in_progress", ControlOutcome::default());
                }
                if !req.inputs_ready {
                    return self.finish(req, false, "exploration_inputs_not_ready", ControlOutcome::default());
                }
                self.paused = false;
                self.finish(req, true, "exploration_resume_admitted", ControlOutcome::default())
            }
            enums::ExplorationCommandKind::STOP => {
                if self.active || req.goal_pending || req.cancellation_pending || !self.session_id.is_empty() {
                    if let Some(err) = self.active_session_err(req) {
                        return self.finish(req, false, err, ControlOutcome::default());
                    }
                }
                if !self.active && (req.goal_pending || req.cancellation_pending) {
                    return self.finish(req, true, "exploration_stop_in_progress", ControlOutcome::default());
                }
                if !self.active && !self.paused && !req.goal_pending && !req.cancellation_pending {
                    return self.finish(req, true, "exploration_already_stopped", ControlOutcome::default());
                }
                self.active = false;
                self.paused = false;
                let cancel_reason = if req.reason.is_empty() {
                    "exploration_stopped".to_owned()
                } else {
                    req.reason.clone()
                };
                self.finish(
                    req,
                    true,
                    "exploration_stop_admitted",
                    ControlOutcome {
                        reset_planner: true,
                        clear_queue: true,
                        clear_history: true,
                        clear_directed_target: true,
                        request_cancel: req.goal_pending,
                        cancel_reason,
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::SET_DIRECTED_TARGET => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if req.exploration_run_id != self.run_id {
                    return self.finish(req, false, "directed_target_run_mismatch", ControlOutcome::default());
                }
                if req.product_session_id.is_empty() || req.product_session_id != self.session_id {
                    return self.finish(
                        req,
                        false,
                        "directed_target_product_session_mismatch",
                        ControlOutcome::default(),
                    );
                }
                if !req.snapshot_ready {
                    return self.finish(req, false, "exploration_snapshot_not_ready", ControlOutcome::default());
                }
                if !req.has_directed_target
                    || !req.directed_target_x.is_finite()
                    || !req.directed_target_y.is_finite()
                    || req.directed_target_x.abs() > MAX_COORD_M
                    || req.directed_target_y.abs() > MAX_COORD_M
                    || !req.directed_target_ttl_s.is_finite()
                    || !req.max_directed_target_ttl_s.is_finite()
                    || req.directed_target_ttl_s <= 0.0
                    || req.max_directed_target_ttl_s <= 0.0
                    || req.directed_target_ttl_s > req.max_directed_target_ttl_s
                {
                    return self.finish(req, false, "directed_target_invalid", ControlOutcome::default());
                }
                self.finish(
                    req,
                    true,
                    "directed_exploration_target_set",
                    ControlOutcome {
                        set_directed_target: true,
                        clear_queue: true,
                        request_cancel: req.goal_pending,
                        cancel_reason: "directed_exploration_retarget".into(),
                        ..Default::default()
                    },
                )
            }
            enums::ExplorationCommandKind::CLEAR_DIRECTED_TARGET => {
                if !self.active {
                    return self.finish(req, false, "exploration_not_active", ControlOutcome::default());
                }
                if req.exploration_run_id != self.run_id {
                    return self.finish(req, false, "directed_target_run_mismatch", ControlOutcome::default());
                }
                if req.product_session_id.is_empty() || req.product_session_id != self.session_id {
                    return self.finish(
                        req,
                        false,
                        "directed_target_product_session_mismatch",
                        ControlOutcome::default(),
                    );
                }
                self.finish(
                    req,
                    true,
                    "directed_exploration_target_cleared",
                    ControlOutcome {
                        clear_directed_target: true,
                        clear_queue: true,
                        request_cancel: req.goal_pending,
                        cancel_reason: "directed_exploration_target_cleared".into(),
                        ..Default::default()
                    },
                )
            }
            _ => self.finish(req, false, "unknown_exploration_command", ControlOutcome::default()),
        }
    }
}

// ============================================================================
// Run Event Outbox & Lifecycle
// ============================================================================

