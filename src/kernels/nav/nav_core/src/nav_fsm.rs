//! Deterministic navigation goal/replan/recovery FSM (`NavFsm`).
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only) owning goal phase
//! transitions, backoff timing, progress-anchored recovery budgets, persistent
//! dead-end `blocked_regions`, and near-start `deferred_blockage` promotion.

pub const LT_NAV_STATE_IDLE: i32 = 0;
pub const LT_NAV_STATE_PLANNING: i32 = 1;
pub const LT_NAV_STATE_CONTROLLING: i32 = 2;
pub const LT_NAV_STATE_RECOVERING: i32 = 3;
pub const LT_NAV_STATE_PAUSED: i32 = 4;
pub const LT_NAV_STATE_CANCELLED: i32 = 5;

pub const LT_NAV_ACTION_NONE: i32 = 0;
pub const LT_NAV_ACTION_HOLD: i32 = 1;
pub const LT_NAV_ACTION_START_REPLAN: i32 = 2;
pub const LT_NAV_ACTION_START_RECOVERY: i32 = 3;
pub const LT_NAV_ACTION_FAIL: i32 = 4;
pub const LT_NAV_ACTION_CANCEL: i32 = 5;
pub const LT_NAV_ACTION_REJECT: i32 = 6;
pub const LT_NAV_ACTION_IGNORE: i32 = 7;

pub const LT_TRIGGER_LOCAL_PLANNING_BLOCKED: i32 = 0;
pub const LT_TRIGGER_UNLOCATED_BLOCKED: i32 = 1;
pub const LT_TRIGGER_RECOVERY_DONE: i32 = 2;

pub const LT_FSM_CFG_OK: i32 = 0;
pub const LT_FSM_CFG_ERR_BACKOFF: i32 = 1;
pub const LT_FSM_CFG_ERR_PROGRESS_RESET: i32 = 2;
pub const LT_FSM_CFG_ERR_MAX_RECOVERIES: i32 = 3;

const MAX_REPLANS_BEFORE_RECOVERY: i32 = 3;
const DEFAULT_BLOCK_RADIUS_M: f64 = 0.3;
const MIN_BLOCK_RADIUS_M: f64 = 0.05;
const START_MARGIN_M: f64 = 0.45;
const BLOCK_HALF_HEIGHT_M: f64 = 1.0;
const MERGE_DISTANCE_M: f64 = 0.15;

pub fn nav_state_cstr(state: i32) -> &'static [u8] {
    match state {
        LT_NAV_STATE_IDLE => b"Idle\0",
        LT_NAV_STATE_PLANNING => b"Planning\0",
        LT_NAV_STATE_CONTROLLING => b"Controlling\0",
        LT_NAV_STATE_RECOVERING => b"Recovering\0",
        LT_NAV_STATE_PAUSED => b"Paused\0",
        LT_NAV_STATE_CANCELLED => b"Cancelled\0",
        _ => b"Unknown\0",
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavFsmConfig {
    pub backoff_s: f64,
    pub progress_reset_m: f64,
    pub max_recoveries: i32,
    pub _pad: i32,
}

impl Default for LtNavFsmConfig {
    fn default() -> Self {
        Self {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 0,
            _pad: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavFsmBlockedRegion {
    pub center_x: f64,
    pub center_y: f64,
    pub center_z: f64,
    pub radius_xy_m: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MapIdentity {
    pub map_id: String,
    pub content_epoch: i64,
    pub frame_id: String,
}

impl MapIdentity {
    pub fn valid(&self) -> bool {
        !self.map_id.is_empty() && self.content_epoch > 0 && !self.frame_id.is_empty()
    }

    pub fn same_map(&self, other: &Self) -> bool {
        self.map_id == other.map_id && self.content_epoch == other.content_epoch
    }
}

#[derive(Clone, Debug)]
pub struct NavGoal {
    pub task_id: String,
    pub request_id: String,
    pub active_goal_epoch: u64,
    pub map_identity: MapIdentity,
}

#[derive(Clone, Debug)]
pub struct GoalReplanIdentity {
    pub task_id: String,
    pub request_id: String,
    pub map_identity: MapIdentity,
}

impl GoalReplanIdentity {
    fn same_blocked_goal(&self, other: &Self) -> bool {
        self.task_id == other.task_id
            && self.request_id == other.request_id
            && self.map_identity.same_map(&other.map_identity)
    }
}

#[derive(Clone, Debug)]
struct DeferredBlockage {
    center: [f64; 3],
    desired_radius_m: f64,
    obstacle_generation: u64,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NavTransitionLog {
    pub prev_state: i32,
    pub next_state: i32,
    pub recoveries: i32,
    pub max_recoveries: i32,
    pub reason: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NavDecision {
    pub action: i32,
    pub reason: String,
}

#[derive(Clone, Debug)]
pub struct NavFsmSnapshot {
    pub state: i32,
    pub backoff_pending: bool,
    pub replan_in_flight: bool,
    pub recoveries: i32,
    pub max_recoveries: i32,
    pub task_id: String,
    pub request_id: String,
    pub active_goal_epoch: u64,
    pub map_identity: Option<MapIdentity>,
    pub deadline_s: f64,
    pub reason: String,
}

#[derive(Clone, Debug)]
pub struct NavOverlay {
    pub revision: u64,
    pub frame_epoch: u64,
    pub obstacle_generation: u64,
    pub blocked_regions: Vec<LtNavFsmBlockedRegion>,
}

pub fn validate_fsm_config(cfg: &LtNavFsmConfig) -> i32 {
    if !cfg.backoff_s.is_finite() || cfg.backoff_s < 0.0 {
        return LT_FSM_CFG_ERR_BACKOFF;
    }
    if !cfg.progress_reset_m.is_finite() || cfg.progress_reset_m <= 0.0 {
        return LT_FSM_CFG_ERR_PROGRESS_RESET;
    }
    if cfg.max_recoveries < 0 {
        return LT_FSM_CFG_ERR_MAX_RECOVERIES;
    }
    LT_FSM_CFG_OK
}

#[derive(Clone, Debug)]
pub struct NavFsm {
    config: LtNavFsmConfig,
    state: i32,
    backoff_pending: bool,
    replan_in_flight: bool,
    recoveries: i32,
    replans_at_anchor: i32,
    anchor: Option<[f64; 3]>,

    task_id: String,
    request_id: String,
    active_goal_epoch: u64,
    map_identity: Option<MapIdentity>,
    has_goal: bool,
    deadline_s: f64,
    last_time_s: Option<f64>,
    reason: String,

    blocked_goal: Option<GoalReplanIdentity>,
    blocked_regions: Vec<LtNavFsmBlockedRegion>,
    blocked_obstacle_generation: u64,
    deferred_blockage: Option<DeferredBlockage>,
    overlay_revision: u64,

    transitions: Vec<NavTransitionLog>,
}

impl NavFsm {
    pub fn new(config: LtNavFsmConfig) -> Result<Self, i32> {
        let rc = validate_fsm_config(&config);
        if rc != LT_FSM_CFG_OK {
            return Err(rc);
        }
        Ok(Self {
            config,
            state: LT_NAV_STATE_IDLE,
            backoff_pending: false,
            replan_in_flight: false,
            recoveries: 0,
            replans_at_anchor: 0,
            anchor: None,
            task_id: String::new(),
            request_id: String::new(),
            active_goal_epoch: 0,
            map_identity: None,
            has_goal: false,
            deadline_s: 0.0,
            last_time_s: None,
            reason: "idle".to_string(),
            blocked_goal: None,
            blocked_regions: Vec::new(),
            blocked_obstacle_generation: 0,
            deferred_blockage: None,
            overlay_revision: 0,
            transitions: Vec::new(),
        })
    }

    pub fn take_transitions(&mut self) -> Vec<NavTransitionLog> {
        std::mem::take(&mut self.transitions)
    }

    pub fn recovering(&self) -> bool {
        self.state == LT_NAV_STATE_RECOVERING
    }

    pub fn recovery_enabled(&self) -> bool {
        self.config.max_recoveries > 0
    }

    pub fn attempt_active(&self) -> bool {
        self.state == LT_NAV_STATE_RECOVERING
            || (self.state == LT_NAV_STATE_PLANNING
                && (self.backoff_pending || self.replan_in_flight))
    }

    pub fn snapshot(&self) -> NavFsmSnapshot {
        NavFsmSnapshot {
            state: self.state,
            backoff_pending: self.backoff_pending,
            replan_in_flight: self.replan_in_flight,
            recoveries: self.recoveries,
            max_recoveries: self.config.max_recoveries,
            task_id: self.task_id.clone(),
            request_id: self.request_id.clone(),
            active_goal_epoch: self.active_goal_epoch,
            map_identity: self.map_identity.clone(),
            deadline_s: self.deadline_s,
            reason: self.reason.clone(),
        }
    }

    fn set_state(&mut self, next: i32, reason: &str) {
        let prev = self.state;
        self.state = next;
        self.reason.clear();
        self.reason.push_str(reason);
        if prev != next && self.config.max_recoveries > 0 {
            self.transitions.push(NavTransitionLog {
                prev_state: prev,
                next_state: next,
                recoveries: self.recoveries,
                max_recoveries: self.config.max_recoveries,
                reason: self.reason.clone(),
            });
        }
    }

    fn valid_goal(goal: &NavGoal) -> bool {
        !goal.task_id.is_empty()
            && !goal.request_id.is_empty()
            && goal.active_goal_epoch > 0
            && goal.map_identity.valid()
    }

    fn same_key(&self, goal: &NavGoal) -> bool {
        self.has_goal && self.task_id == goal.task_id && self.request_id == goal.request_id
    }

    fn same_token(&self, goal: &NavGoal) -> bool {
        self.same_key(goal)
            && self.active_goal_epoch == goal.active_goal_epoch
            && self
                .map_identity
                .as_ref()
                .is_some_and(|m| m.same_map(&goal.map_identity))
    }

    fn valid_time(&mut self, now_s: f64) -> bool {
        if !now_s.is_finite() {
            self.cancel_attempt("invalid_time");
            return false;
        }
        if let Some(last) = self.last_time_s {
            if now_s < last {
                self.cancel_attempt("clock_regression");
                return false;
            }
        }
        self.last_time_s = Some(now_s);
        true
    }

    fn bind_goal(&mut self, goal: &NavGoal) {
        self.task_id = goal.task_id.clone();
        self.request_id = goal.request_id.clone();
        self.active_goal_epoch = goal.active_goal_epoch;
        self.map_identity = Some(goal.map_identity.clone());
        self.has_goal = true;
    }

    fn clear_blockages(&mut self) {
        self.blocked_regions.clear();
        self.blocked_obstacle_generation = 0;
        self.deferred_blockage = None;
    }

    fn reset_attempt_state(&mut self) {
        self.backoff_pending = false;
        self.replan_in_flight = false;
        self.recoveries = 0;
        self.replans_at_anchor = 0;
        self.anchor = None;
        self.deadline_s = 0.0;
        self.blocked_goal = None;
        self.clear_blockages();
    }

    fn cancel_attempt(&mut self, reason: &str) {
        self.backoff_pending = false;
        self.replan_in_flight = false;
        self.deadline_s = 0.0;
        if self.has_goal {
            self.set_state(LT_NAV_STATE_CANCELLED, reason);
        } else {
            self.set_state(LT_NAV_STATE_IDLE, reason);
        }
    }

    fn clear_goal(&mut self) {
        self.task_id.clear();
        self.request_id.clear();
        self.active_goal_epoch = 0;
        self.map_identity = None;
        self.has_goal = false;
    }

    fn decision(&self, action: i32) -> NavDecision {
        NavDecision {
            action,
            reason: self.reason.clone(),
        }
    }

    fn start_recovery_or_fail(&mut self, exhausted_reason: &str) -> NavDecision {
        if self.recoveries >= self.config.max_recoveries {
            self.cancel_attempt(exhausted_reason);
            return self.decision(LT_NAV_ACTION_FAIL);
        }
        self.recoveries += 1;
        self.replans_at_anchor = 0;
        if self.recoveries == self.config.max_recoveries {
            self.clear_blockages();
        }
        self.backoff_pending = false;
        self.replan_in_flight = false;
        self.deadline_s = 0.0;
        self.set_state(LT_NAV_STATE_RECOVERING, "start_rotate_recovery");
        self.decision(LT_NAV_ACTION_START_RECOVERY)
    }

    pub fn observe_goal(&mut self, goal: &NavGoal, now_s: f64) -> NavDecision {
        if !self.valid_time(now_s) {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !Self::valid_goal(goal) {
            self.cancel_attempt("invalid_goal_identity");
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !self.has_goal {
            self.bind_goal(goal);
            self.reset_attempt_state();
            self.set_state(LT_NAV_STATE_CONTROLLING, "new_goal_observed");
            return self.decision(LT_NAV_ACTION_NONE);
        }
        if !self.same_key(goal) {
            let superseded_active = self.attempt_active();
            self.bind_goal(goal);
            self.reset_attempt_state();
            self.set_state(
                LT_NAV_STATE_CONTROLLING,
                if superseded_active {
                    "superseded_by_new_goal"
                } else {
                    "new_goal_observed"
                },
            );
            return self.decision(if superseded_active {
                LT_NAV_ACTION_CANCEL
            } else {
                LT_NAV_ACTION_NONE
            });
        }
        let same_map = self
            .map_identity
            .as_ref()
            .is_some_and(|m| m.same_map(&goal.map_identity));
        if !same_map {
            if self.attempt_active() {
                self.cancel_attempt("map_identity_changed");
                self.map_identity = Some(goal.map_identity.clone());
                self.active_goal_epoch = goal.active_goal_epoch;
                return self.decision(LT_NAV_ACTION_CANCEL);
            }
            self.map_identity = Some(goal.map_identity.clone());
            self.active_goal_epoch = goal.active_goal_epoch;
            self.clear_blockages();
            if self.state == LT_NAV_STATE_PAUSED {
                self.set_state(LT_NAV_STATE_CONTROLLING, "map_identity_advanced");
            } else {
                self.reason = "map_identity_advanced".to_string();
            }
            return self.decision(LT_NAV_ACTION_NONE);
        }
        if goal.active_goal_epoch != self.active_goal_epoch {
            if self.attempt_active() {
                self.cancel_attempt("active_goal_epoch_changed");
                self.active_goal_epoch = goal.active_goal_epoch;
                return self.decision(LT_NAV_ACTION_CANCEL);
            }
            self.active_goal_epoch = goal.active_goal_epoch;
            if self.state == LT_NAV_STATE_PAUSED {
                self.set_state(LT_NAV_STATE_CONTROLLING, "active_goal_epoch_advanced");
            } else {
                self.reason = "active_goal_epoch_advanced".to_string();
            }
            return self.decision(LT_NAV_ACTION_NONE);
        }
        if self.state == LT_NAV_STATE_PAUSED {
            if self.backoff_pending || self.replan_in_flight {
                self.set_state(LT_NAV_STATE_PLANNING, "resumed_to_planning");
            } else {
                self.set_state(LT_NAV_STATE_CONTROLLING, "resumed_to_controlling");
            }
            return self.decision(LT_NAV_ACTION_NONE);
        }
        self.reason = "goal_unchanged".to_string();
        self.decision(LT_NAV_ACTION_NONE)
    }

    pub fn observe_progress(&mut self, pos: [f64; 3]) {
        if self.state != LT_NAV_STATE_CONTROLLING || !pos[0].is_finite() || !pos[1].is_finite() {
            return;
        }
        let Some(anchor) = self.anchor else {
            return;
        };
        if (pos[0] - anchor[0]).hypot(pos[1] - anchor[1]) >= self.config.progress_reset_m {
            self.recoveries = 0;
            self.replans_at_anchor = 0;
            self.anchor = None;
            // Retain blocked_regions while detouring for the active goal/map.
        }
    }

    pub fn on_trigger(
        &mut self,
        goal: &NavGoal,
        kind: i32,
        pos: Option<[f64; 3]>,
        now_s: f64,
        stop_confirmed: bool,
        trigger_reason: &str,
    ) -> NavDecision {
        if self.anchor.is_none() {
            if let Some(p) = pos {
                if p[0].is_finite() && p[1].is_finite() {
                    self.anchor = Some(p);
                }
            }
        }
        if kind == LT_TRIGGER_RECOVERY_DONE {
            let min_backoff = if trigger_reason == "recovery_surrounded_blocked" {
                1.0
            } else {
                0.0
            };
            let armed = self.arm_replan(goal, now_s, stop_confirmed, min_backoff);
            if armed.action == LT_NAV_ACTION_HOLD && armed.reason == "backoff_pending" {
                if let Some(p) = pos {
                    if p[0].is_finite() && p[1].is_finite() {
                        self.anchor = Some(p);
                    } else {
                        self.anchor = None;
                    }
                } else {
                    self.anchor = None;
                }
            }
            return armed;
        }

        let escalate_to_recovery = kind == LT_TRIGGER_UNLOCATED_BLOCKED
            || (self.config.max_recoveries > 0
                && self.replans_at_anchor >= MAX_REPLANS_BEFORE_RECOVERY);
        if !escalate_to_recovery {
            return self.arm_replan(goal, now_s, stop_confirmed, 0.0);
        }

        if !self.valid_time(now_s) {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !Self::valid_goal(goal) {
            self.cancel_attempt("invalid_goal_identity");
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !self.has_goal || !self.same_key(goal) {
            self.bind_goal(goal);
            self.reset_attempt_state();
            self.set_state(LT_NAV_STATE_CONTROLLING, "new_goal_observed");
        }
        if !self.same_token(goal) {
            let same_map = goal.map_identity.valid()
                && self
                    .map_identity
                    .as_ref()
                    .is_some_and(|m| m.same_map(&goal.map_identity));
            self.cancel_attempt(if same_map {
                "stale_active_goal_epoch"
            } else {
                "stale_map_identity"
            });
            return self.decision(LT_NAV_ACTION_CANCEL);
        }
        if self.state == LT_NAV_STATE_CANCELLED {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if self.state == LT_NAV_STATE_RECOVERING {
            self.reason = "recovery_already_active".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }
        if self.config.max_recoveries <= 0 {
            self.cancel_attempt("unlocated_blockage");
            return self.decision(LT_NAV_ACTION_FAIL);
        }
        self.start_recovery_or_fail("recovery_retries_exhausted")
    }

    pub fn arm_replan(
        &mut self,
        goal: &NavGoal,
        now_s: f64,
        stop_confirmed: bool,
        min_backoff_s: f64,
    ) -> NavDecision {
        if !self.valid_time(now_s) {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !Self::valid_goal(goal) {
            self.cancel_attempt("invalid_goal_identity");
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !self.has_goal || !self.same_key(goal) {
            self.bind_goal(goal);
            self.reset_attempt_state();
            self.set_state(LT_NAV_STATE_CONTROLLING, "new_goal_observed");
        }
        if !self.same_token(goal) {
            let same_map = goal.map_identity.valid()
                && self
                    .map_identity
                    .as_ref()
                    .is_some_and(|m| m.same_map(&goal.map_identity));
            self.cancel_attempt(if same_map {
                "stale_active_goal_epoch"
            } else {
                "stale_map_identity"
            });
            return self.decision(LT_NAV_ACTION_CANCEL);
        }
        if self.state == LT_NAV_STATE_CANCELLED {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if self.state == LT_NAV_STATE_PLANNING && self.backoff_pending {
            self.reason = "backoff_already_pending".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }
        if self.state == LT_NAV_STATE_PLANNING && self.replan_in_flight {
            self.reason = "replan_already_in_flight".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }
        if !stop_confirmed {
            self.reason = "stop_pending".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }
        let backoff_s = if min_backoff_s.is_finite() && min_backoff_s > self.config.backoff_s {
            min_backoff_s
        } else {
            self.config.backoff_s
        };
        if (backoff_s > 0.0 && now_s == f64::MAX) || now_s > f64::MAX - backoff_s {
            self.cancel_attempt("deadline_overflow");
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        self.deadline_s = now_s + backoff_s;
        self.backoff_pending = true;
        self.replan_in_flight = false;
        self.set_state(LT_NAV_STATE_PLANNING, "backoff_pending");
        self.decision(LT_NAV_ACTION_HOLD)
    }

    pub fn tick_planning(&mut self, goal: &NavGoal, now_s: f64) -> NavDecision {
        if !self.valid_time(now_s) {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !self.has_goal || !self.same_key(goal) {
            self.reason = "tick_for_unknown_goal".to_string();
            return self.decision(LT_NAV_ACTION_IGNORE);
        }
        if !self.same_token(goal) {
            let same_map = goal.map_identity.valid()
                && self
                    .map_identity
                    .as_ref()
                    .is_some_and(|m| m.same_map(&goal.map_identity));
            self.cancel_attempt(if same_map {
                "stale_active_goal_epoch"
            } else {
                "stale_map_identity"
            });
            return self.decision(LT_NAV_ACTION_CANCEL);
        }
        if self.state != LT_NAV_STATE_PLANNING || !self.backoff_pending {
            self.reason = "no_pending_replan".to_string();
            return self.decision(LT_NAV_ACTION_NONE);
        }
        if now_s < self.deadline_s {
            self.reason = "backoff_pending".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }
        self.backoff_pending = false;
        self.replan_in_flight = true;
        self.set_state(LT_NAV_STATE_PLANNING, "start_replan");
        self.decision(LT_NAV_ACTION_START_REPLAN)
    }

    pub fn on_plan_done(&mut self, goal: &NavGoal, now_s: f64, success: bool) -> NavDecision {
        if !self.valid_time(now_s) {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !self.has_goal || !self.same_key(goal) || !self.same_token(goal) || !self.replan_in_flight
        {
            self.reason = "stale_replan_completion".to_string();
            return self.decision(LT_NAV_ACTION_IGNORE);
        }
        self.replan_in_flight = false;
        self.backoff_pending = false;
        self.deadline_s = 0.0;
        if success {
            self.set_state(LT_NAV_STATE_CONTROLLING, "replan_completed");
            return self.decision(LT_NAV_ACTION_NONE);
        }
        if self.config.max_recoveries > 0 {
            return self.start_recovery_or_fail("recovery_retries_exhausted");
        }
        let armed = self.arm_replan(goal, now_s, true, 0.0);
        if armed.action != LT_NAV_ACTION_HOLD {
            return armed;
        }
        self.reason = "replan_waiting".to_string();
        self.decision(LT_NAV_ACTION_HOLD)
    }

    pub fn sync_paused(&mut self, has_goal: bool, now_s: f64, planner_busy: bool) -> bool {
        let was_recovering = self.state == LT_NAV_STATE_RECOVERING;
        if now_s.is_finite() {
            self.last_time_s = Some(match self.last_time_s {
                Some(last) => last.max(now_s),
                None => now_s,
            });
        }
        if was_recovering {
            self.backoff_pending = true;
            self.replan_in_flight = false;
            if now_s.is_finite() {
                self.deadline_s = now_s + self.config.backoff_s;
            }
        }
        if self.replan_in_flight && !planner_busy && has_goal {
            self.replan_in_flight = false;
            self.backoff_pending = true;
            if now_s.is_finite() {
                self.deadline_s = now_s + self.config.backoff_s;
            }
        }
        if self.state != LT_NAV_STATE_CANCELLED {
            self.set_state(LT_NAV_STATE_PAUSED, "task_paused");
        }
        was_recovering
    }

    pub fn cancel(&mut self, goal: &NavGoal, now_s: f64, reason: &str) -> NavDecision {
        if !self.valid_time(now_s) {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !self.has_goal || !self.same_key(goal) {
            self.reason = "cancel_for_unknown_goal".to_string();
            return self.decision(LT_NAV_ACTION_IGNORE);
        }
        self.cancel_attempt(if reason.is_empty() { "cancelled" } else { reason });
        self.decision(LT_NAV_ACTION_CANCEL)
    }

    pub fn reset(&mut self) {
        self.clear_goal();
        self.reset_attempt_state();
        self.state = LT_NAV_STATE_IDLE;
        self.last_time_s = None;
        self.reason = "reset".to_string();
    }

    #[allow(clippy::too_many_arguments)]
    pub fn record_blockage(
        &mut self,
        trigger_goal: &GoalReplanIdentity,
        blocked_point: Option<[f64; 3]>,
        blocked_radius_m: Option<f64>,
        obstacle_generation: u64,
        robot_pos: [f64; 3],
        robot_radius_m: f64,
        body_offset_m: f64,
    ) {
        if !self
            .blocked_goal
            .as_ref()
            .is_some_and(|bg| bg.same_blocked_goal(trigger_goal))
        {
            self.blocked_goal = Some(trigger_goal.clone());
            self.clear_blockages();
        }

        let reach = robot_radius_m + body_offset_m;
        let insert_region = |regions: &mut Vec<LtNavFsmBlockedRegion>,
                             gen_out: &mut u64,
                             point: [f64; 3],
                             desired: f64,
                             obs_gen: u64|
         -> bool {
            let clearance =
                (point[0] - robot_pos[0]).hypot(point[1] - robot_pos[1]) - reach - START_MARGIN_M;
            let radius = desired.min(clearance);
            if !radius.is_finite() || radius < MIN_BLOCK_RADIUS_M {
                return false;
            }
            if obs_gen != 0 {
                *gen_out = obs_gen;
            }
            let candidate = LtNavFsmBlockedRegion {
                center_x: point[0],
                center_y: point[1],
                center_z: point[2],
                radius_xy_m: radius,
                min_z: point[2] - BLOCK_HALF_HEIGHT_M,
                max_z: point[2] + BLOCK_HALF_HEIGHT_M,
            };
            for existing in regions.iter_mut() {
                if (existing.center_x - candidate.center_x)
                    .hypot(existing.center_y - candidate.center_y)
                    <= MERGE_DISTANCE_M
                {
                    existing.radius_xy_m = existing.radius_xy_m.max(candidate.radius_xy_m);
                    existing.min_z = existing.min_z.min(candidate.min_z);
                    existing.max_z = existing.max_z.max(candidate.max_z);
                    return true;
                }
            }
            regions.push(candidate);
            true
        };

        if let Some(def) = self.deferred_blockage.clone() {
            if insert_region(
                &mut self.blocked_regions,
                &mut self.blocked_obstacle_generation,
                def.center,
                def.desired_radius_m,
                def.obstacle_generation,
            ) {
                self.deferred_blockage = None;
            }
        }

        let Some(point) = blocked_point else {
            return;
        };

        let desired = match blocked_radius_m {
            Some(r) if r.is_finite() && r > 0.0 => r,
            _ => DEFAULT_BLOCK_RADIUS_M,
        };
        self.replans_at_anchor += 1;
        if !insert_region(
            &mut self.blocked_regions,
            &mut self.blocked_obstacle_generation,
            point,
            desired,
            obstacle_generation,
        ) {
            self.deferred_blockage = Some(DeferredBlockage {
                center: point,
                desired_radius_m: desired,
                obstacle_generation,
            });
        }
    }

    pub fn build_overlay(&mut self, frame_epoch: u64, obstacle_generation: u64) -> NavOverlay {
        let effective_gen = if obstacle_generation != 0 {
            obstacle_generation
        } else {
            self.blocked_obstacle_generation
        };
        if self.blocked_regions.is_empty() || effective_gen == 0 {
            return NavOverlay {
                revision: 0,
                frame_epoch: 0,
                obstacle_generation: 0,
                blocked_regions: Vec::new(),
            };
        }
        self.overlay_revision += 1;
        NavOverlay {
            revision: self.overlay_revision,
            frame_epoch,
            obstacle_generation: effective_gen,
            blocked_regions: self.blocked_regions.clone(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn goal(task: &str, epoch: u64, map_epoch: i64) -> NavGoal {
        NavGoal {
            task_id: task.to_string(),
            request_id: "req-1".to_string(),
            active_goal_epoch: epoch,
            map_identity: MapIdentity {
                map_id: "map-a".to_string(),
                content_epoch: map_epoch,
                frame_id: "map".to_string(),
            },
        }
    }

    fn trigger_id(task: &str, map_epoch: i64) -> GoalReplanIdentity {
        GoalReplanIdentity {
            task_id: task.to_string(),
            request_id: "req-1".to_string(),
            map_identity: MapIdentity {
                map_id: "map-a".to_string(),
                content_epoch: map_epoch,
                frame_id: "map".to_string(),
            },
        }
    }

    // Verifies near-start blockages count toward 3 replans, defer, promote after backup, and re-anchor progress.
    // A near-start blockage escalates, is promoted to a region, and re-anchors progress.
    #[test]
    fn deferred_blockage() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g = goal("t1", 1, 1);
        let tid = trigger_id("t1", 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        // 2 near-start blockages arm replans; 3rd escalates to Recovering.
        for (i, t) in [(1, 2.0), (2, 4.0)] {
            fsm.record_blockage(&tid, Some([0.3, 0.0, 0.0]), Some(0.5), i, [0.0, 0.0, 0.0], 0.32, 0.23);
            let d = fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0, 0.0, 0.0]), t, true, "");
            assert_eq!(d.action, LT_NAV_ACTION_HOLD);
            assert_eq!(fsm.tick_planning(&g, t + 0.6).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, t + 0.7, true).action, LT_NAV_ACTION_NONE);
        }
        fsm.record_blockage(&tid, Some([0.3, 0.0, 0.0]), Some(0.5), 3, [0.0, 0.0, 0.0], 0.32, 0.23);
        let d3 = fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0, 0.0, 0.0]), 6.0, true, "");
        assert_eq!(d3.action, LT_NAV_ACTION_START_RECOVERY);
        assert!(fsm.recovering());

        // Recovery backs out to (-1.5, 0) -> deferred blockage promotes and anchor updates to (-1.5, 0).
        let backed = [-1.5, 0.0, 0.0];
        fsm.record_blockage(&tid, None, None, 0, backed, 0.32, 0.23);
        let ov = fsm.build_overlay(1, 0);
        assert_eq!(ov.blocked_regions.len(), 1);
        assert_eq!(ov.obstacle_generation, 3);

        let d_done = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some(backed), 8.0, true, "escape_recovery_done");
        assert_eq!(d_done.action, LT_NAV_ACTION_HOLD);
        assert_eq!(fsm.tick_planning(&g, 8.6).action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(fsm.on_plan_done(&g, 8.7, true).action, LT_NAV_ACTION_NONE);

        // First Controlling tick at backed pose must NOT reset recoveries.
        fsm.observe_progress(backed);
        assert_eq!(fsm.snapshot().recoveries, 1);

        // Subsequent >=0.5m travel resets recoveries while preserving blocked_regions.
        fsm.observe_progress([-1.5, 0.8, 0.0]);
        assert_eq!(fsm.snapshot().recoveries, 0);
        assert_eq!(fsm.build_overlay(1, 0).blocked_regions.len(), 1);
    }

    // Verifies recovery_surrounded_blocked enforces >= 1.0 s backoff.
    // recovery_surrounded_blocked waits at least 1 s before the next attempt.
    #[test]
    fn surrounded_backoff() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.2,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g = goal("t2", 1, 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);
        let d = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some([0.0; 3]), 2.0, true, "");
        assert_eq!(d.action, LT_NAV_ACTION_START_RECOVERY);
        let d2 = fsm.on_trigger(
            &g,
            LT_TRIGGER_RECOVERY_DONE,
            Some([0.0; 3]),
            3.0,
            true,
            "recovery_surrounded_blocked",
        );
        assert_eq!(d2.action, LT_NAV_ACTION_HOLD);
        assert_eq!(fsm.tick_planning(&g, 3.8).action, LT_NAV_ACTION_HOLD);
        assert_eq!(fsm.tick_planning(&g, 4.05).action, LT_NAV_ACTION_START_REPLAN);
    }
}
