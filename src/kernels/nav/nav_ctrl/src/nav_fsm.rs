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
const FAILED_REPLANS_BEFORE_RECOVERY: i32 = 2;
const MAX_CONSECUTIVE_FAILED_REPLANS: i32 = 3;
const MAX_STAGNANT_REPLANS: i32 = 8;
const SURROUNDED_RECOVERY_HOLD_S: f64 = 0.15;
/// Upper bound on temporary blockage lifetime so passing pedestrians cannot
/// wall off corridors for minutes when callers pass a large TTL.
pub const DEFAULT_BLOCKAGE_TTL_S: f64 = 20.0;
/// Shorter lifetime for unpromoted near-start `deferred_blockage` entries.
const DEFERRED_BLOCKAGE_TTL_S: f64 = 8.0;
const DEFAULT_BLOCK_RADIUS_M: f64 = 0.3;
const MIN_BLOCK_RADIUS_M: f64 = 0.05;
const START_MARGIN_M: f64 = 0.05;
const BLOCK_HALF_HEIGHT_M: f64 = 0.45;
const MERGE_DISTANCE_M: f64 = 0.15;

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
            backoff_s: 0.0,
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
    recorded_at_s: Option<f64>,
}

#[derive(Clone, Copy, Debug)]
struct TrackedBlockage {
    region: LtNavFsmBlockedRegion,
    recorded_at_s: Option<f64>,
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
    stagnant_replans: i32,
    best_goal_dist_m: Option<f64>,
    consecutive_failed_replans: i32,
    anchor: Option<[f64; 3]>,
    stuck_poses: Vec<[f64; 3]>,
    corridor_origin: Option<[f64; 2]>,
    corridor_max_dist_m: f64,

    task_id: String,
    request_id: String,
    active_goal_epoch: u64,
    map_identity: Option<MapIdentity>,
    has_goal: bool,
    deadline_s: f64,
    last_time_s: Option<f64>,
    reason: String,

    blocked_goal: Option<GoalReplanIdentity>,
    blocked_regions: Vec<TrackedBlockage>,
    blocked_obstacle_generation: u64,
    deferred_blockage: Option<DeferredBlockage>,
    overlay_revision: u64,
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
            stagnant_replans: 0,
            best_goal_dist_m: None,
            consecutive_failed_replans: 0,
            anchor: None,
            stuck_poses: Vec::new(),
            corridor_origin: None,
            corridor_max_dist_m: 0.0,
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
        })
    }

    pub fn state(&self) -> i32 {
        self.state
    }

    pub fn recovering(&self) -> bool {
        self.state == LT_NAV_STATE_RECOVERING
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
        self.state = next;
        self.reason.clear();
        self.reason.push_str(reason);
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
        self.stagnant_replans = 0;
        self.best_goal_dist_m = None;
        self.consecutive_failed_replans = 0;
        self.anchor = None;
        self.stuck_poses.clear();
        self.corridor_origin = None;
        self.corridor_max_dist_m = 0.0;
        self.deadline_s = 0.0;
        self.blocked_goal = None;
        self.clear_blockages();
    }

    fn record_stuck_pose(&mut self, pos: Option<[f64; 3]>) {
        let Some(p) = pos.filter(|p| p[0].is_finite() && p[1].is_finite()) else {
            return;
        };
        if self.corridor_origin.is_none() {
            self.corridor_origin = Some([p[0], p[1]]);
        }
        let p3 = [p[0], p[1], if p[2].is_finite() { p[2] } else { 0.0 }];
        if self
            .stuck_poses
            .iter()
            .any(|s| (p3[0] - s[0]).hypot(p3[1] - s[1]).hypot(p3[2] - s[2]) < 0.25)
        {
            return;
        }
        if self.stuck_poses.len() >= 4 {
            self.stuck_poses.remove(0);
        }
        self.stuck_poses.push(p3);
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
        self.consecutive_failed_replans = 0;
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
            let newer_map = self.map_identity.as_ref().is_none_or(|m| {
                m.map_id != goal.map_identity.map_id
                    || goal.map_identity.content_epoch > m.content_epoch
            });
            let was_active = self.attempt_active();
            self.clear_blockages();
            self.blocked_goal = None;
            if was_active {
                self.cancel_attempt("map_identity_changed");
                self.map_identity = Some(goal.map_identity.clone());
                self.active_goal_epoch = goal.active_goal_epoch;
                return self.decision(LT_NAV_ACTION_CANCEL);
            }
            if self.state == LT_NAV_STATE_CANCELLED {
                if newer_map {
                    self.map_identity = Some(goal.map_identity.clone());
                    self.active_goal_epoch = goal.active_goal_epoch;
                    self.reset_attempt_state();
                    self.set_state(LT_NAV_STATE_CONTROLLING, "map_identity_advanced");
                    return self.decision(LT_NAV_ACTION_NONE);
                }
                self.reason = "stale_map_identity".to_string();
                return self.decision(LT_NAV_ACTION_REJECT);
            }
            self.map_identity = Some(goal.map_identity.clone());
            self.active_goal_epoch = goal.active_goal_epoch;
            if self.state == LT_NAV_STATE_PAUSED {
                self.backoff_pending = false;
                self.replan_in_flight = false;
                self.deadline_s = 0.0;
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
            if self.state == LT_NAV_STATE_CANCELLED {
                if goal.active_goal_epoch > self.active_goal_epoch {
                    self.active_goal_epoch = goal.active_goal_epoch;
                    self.reset_attempt_state();
                    self.set_state(LT_NAV_STATE_CONTROLLING, "active_goal_epoch_advanced");
                    return self.decision(LT_NAV_ACTION_NONE);
                }
                self.reason = "stale_active_goal_epoch".to_string();
                return self.decision(LT_NAV_ACTION_REJECT);
            }
            self.active_goal_epoch = goal.active_goal_epoch;
            if self.state == LT_NAV_STATE_PAUSED {
                self.backoff_pending = false;
                self.replan_in_flight = false;
                self.deadline_s = 0.0;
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

    /// Tracks 3D progress toward `goal_pos`; every `>= progress_reset_m` improvement
    /// ratchets `best_goal_dist_m` and clears `stagnant_replans` so long-distance trips
    /// never hit a lifetime replan cap.
    pub fn observe_progress_toward(&mut self, pos: [f64; 3], goal_pos: [f64; 3]) {
        if self.state != LT_NAV_STATE_CONTROLLING || !pos[0].is_finite() || !pos[1].is_finite() {
            return;
        }
        let dist_3d = |a: [f64; 3], b: [f64; 3]| {
            let dz = if a[2].is_finite() && b[2].is_finite() {
                a[2] - b[2]
            } else {
                0.0
            };
            (a[0] - b[0]).hypot(a[1] - b[1]).hypot(dz)
        };
        if goal_pos[0].is_finite() && goal_pos[1].is_finite() {
            let dist = dist_3d(pos, goal_pos);
            match self.best_goal_dist_m {
                None => self.best_goal_dist_m = Some(dist),
                Some(best) if dist <= best - self.config.progress_reset_m => {
                    self.best_goal_dist_m = Some(dist);
                    self.stagnant_replans = 0;
                }
                Some(_) => {}
            }
        }
        let Some(anchor) = self.anchor else {
            return;
        };
        let cleared_anchor = dist_3d(pos, anchor) >= self.config.progress_reset_m;
        let cleared_stuck = self
            .stuck_poses
            .iter()
            .all(|s| dist_3d(pos, *s) >= self.config.progress_reset_m);
        if cleared_anchor && cleared_stuck {
            // Stop resetting recovery/replan budgets only when replans stop making net
            // progress toward the goal (e.g. pacing inside a sealed room).
            let stagnant =
                self.best_goal_dist_m.is_some() && self.stagnant_replans >= MAX_STAGNANT_REPLANS;
            if !stagnant {
                self.recoveries = 0;
                self.replans_at_anchor = 0;
                self.consecutive_failed_replans = 0;
            }
            self.anchor = None;
            self.stuck_poses.clear();
            self.corridor_origin = None;
            self.corridor_max_dist_m = 0.0;
            self.deferred_blockage = None;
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
        // Validate time, goal identity, token, expected state, and stop confirmation
        // BEFORE mutating anchor, recovery counters, or corridor progress state.
        if !self.valid_time(now_s) {
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        if !Self::valid_goal(goal) {
            self.cancel_attempt("invalid_goal_identity");
            return self.decision(LT_NAV_ACTION_REJECT);
        }
        let valid_pos = pos.filter(|p| p[0].is_finite() && p[1].is_finite());

        if kind == LT_TRIGGER_RECOVERY_DONE {
            if !self.has_goal || !self.same_key(goal) {
                self.reason = "recovery_done_for_unknown_goal".to_string();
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
            if self.state == LT_NAV_STATE_CANCELLED {
                return self.decision(LT_NAV_ACTION_REJECT);
            }
            if self.state != LT_NAV_STATE_RECOVERING {
                self.reason = "not_recovering".to_string();
                return self.decision(LT_NAV_ACTION_IGNORE);
            }
            if !stop_confirmed {
                self.reason = "stop_pending".to_string();
                return self.decision(LT_NAV_ACTION_HOLD);
            }
            let min_backoff = if trigger_reason == "recovery_surrounded_blocked" {
                SURROUNDED_RECOVERY_HOLD_S
            } else {
                0.0
            };
            let backoff_s = if min_backoff > self.config.backoff_s {
                min_backoff
            } else {
                self.config.backoff_s
            };
            if (backoff_s > 0.0 && now_s == f64::MAX) || now_s > f64::MAX - backoff_s {
                self.cancel_attempt("deadline_overflow");
                return self.decision(LT_NAV_ACTION_REJECT);
            }

            let moved_from_anchor_m = self
                .anchor
                .zip(valid_pos)
                .map_or(0.0, |(a, p)| (p[0] - a[0]).hypot(p[1] - a[1]));
            let dist_origin = self
                .corridor_origin
                .zip(valid_pos)
                .map_or(0.0, |(o, p)| (p[0] - o[0]).hypot(p[1] - o[1]));
            // Keep dead-end backup re-anchoring and reject short recovery ping-pong; reset
            // only on genuine multi-meter monotonic escape along a narrow corridor.
            let near_anchor_blockage = self.deferred_blockage.is_some()
                || self.anchor.is_some_and(|a| {
                    self.blocked_regions.iter().any(|b| {
                        (b.region.center_x - a[0]).hypot(b.region.center_y - a[1])
                            <= b.region.radius_xy_m + 1.5
                    })
                });
            let monotonic_corridor = dist_origin >= self.corridor_max_dist_m + 1.5;
            let reset_budget = trigger_reason == "escape_recovery_done"
                && moved_from_anchor_m >= self.config.progress_reset_m.max(2.0)
                && !near_anchor_blockage
                && monotonic_corridor;
            if reset_budget {
                self.corridor_max_dist_m = dist_origin;
                self.recoveries = 0;
                self.replans_at_anchor = 0;
                self.consecutive_failed_replans = 0;
                self.anchor = None;
            } else {
                self.anchor = valid_pos;
            }
            self.deadline_s = now_s + backoff_s;
            self.backoff_pending = true;
            self.replan_in_flight = false;
            self.set_state(LT_NAV_STATE_PLANNING, "backoff_pending");
            return self.decision(LT_NAV_ACTION_HOLD);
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
        if self.state == LT_NAV_STATE_PAUSED {
            self.reason = "task_paused".to_string();
            return self.decision(LT_NAV_ACTION_IGNORE);
        }
        if self.state == LT_NAV_STATE_RECOVERING {
            self.reason = "recovery_already_active".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }
        if self.replan_in_flight {
            self.reason = "replan_already_in_flight".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }

        let escalate_to_recovery = kind == LT_TRIGGER_UNLOCATED_BLOCKED
            || (self.config.max_recoveries > 0
                && self.replans_at_anchor + 1 >= MAX_REPLANS_BEFORE_RECOVERY);
        if !escalate_to_recovery && self.state == LT_NAV_STATE_PLANNING && self.backoff_pending {
            self.reason = "backoff_already_pending".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }
        if !stop_confirmed {
            self.reason = "stop_pending".to_string();
            return self.decision(LT_NAV_ACTION_HOLD);
        }

        if !escalate_to_recovery {
            let backoff_s = self.config.backoff_s;
            if (backoff_s > 0.0 && now_s == f64::MAX) || now_s > f64::MAX - backoff_s {
                self.cancel_attempt("deadline_overflow");
                return self.decision(LT_NAV_ACTION_REJECT);
            }
            if self.anchor.is_none() {
                self.anchor = valid_pos;
            }
            self.deadline_s = now_s + backoff_s;
            self.backoff_pending = true;
            self.replan_in_flight = false;
            self.set_state(LT_NAV_STATE_PLANNING, "backoff_pending");
            return self.decision(LT_NAV_ACTION_HOLD);
        }

        if self.config.max_recoveries <= 0 {
            self.cancel_attempt("unlocated_blockage");
            return self.decision(LT_NAV_ACTION_FAIL);
        }
        if self.anchor.is_none() {
            self.anchor = valid_pos;
        }
        self.record_stuck_pose(valid_pos);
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
        self.replans_at_anchor += 1;
        self.stagnant_replans += 1;
        self.set_state(LT_NAV_STATE_PLANNING, "start_replan");
        self.decision(LT_NAV_ACTION_START_REPLAN)
    }

    pub fn on_plan_done(&mut self, goal: &NavGoal, now_s: f64, success: bool) -> NavDecision {
        self.on_plan_done_with_recovery(goal, now_s, success, true)
    }

    pub fn on_plan_done_with_recovery(
        &mut self,
        goal: &NavGoal,
        now_s: f64,
        ok: bool,
        allow_recovery: bool,
    ) -> NavDecision {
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
        if ok {
            self.consecutive_failed_replans = 0;
            self.set_state(LT_NAV_STATE_CONTROLLING, "replan_completed");
            return self.decision(LT_NAV_ACTION_NONE);
        }
        self.consecutive_failed_replans += 1;
        if allow_recovery
            && self.config.max_recoveries > 0
            && self.consecutive_failed_replans >= FAILED_REPLANS_BEFORE_RECOVERY
        {
            self.record_stuck_pose(self.anchor);
            return self.start_recovery_or_fail("recovery_retries_exhausted");
        }
        if self.consecutive_failed_replans >= MAX_CONSECUTIVE_FAILED_REPLANS {
            self.cancel_attempt("replan_retries_exhausted");
            return self.decision(LT_NAV_ACTION_FAIL);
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

    pub fn reset(&mut self) {
        self.clear_goal();
        self.reset_attempt_state();
        self.state = LT_NAV_STATE_IDLE;
        self.last_time_s = None;
        self.reason = "reset".to_string();
    }

    #[allow(clippy::too_many_arguments)]
    pub fn record_blockage_at(
        &mut self,
        trigger_goal: &GoalReplanIdentity,
        blocked_point: Option<[f64; 3]>,
        blocked_radius_m: Option<f64>,
        obstacle_generation: u64,
        robot_pos: [f64; 3],
        robot_radius_m: f64,
        body_offset_m: f64,
        now_s: f64,
    ) {
        if !self
            .blocked_goal
            .as_ref()
            .is_some_and(|bg| bg.same_blocked_goal(trigger_goal))
        {
            self.blocked_goal = Some(trigger_goal.clone());
            self.clear_blockages();
        }

        let _ = body_offset_m;
        let recorded_at = if now_s.is_finite() {
            self.last_time_s = Some(match self.last_time_s {
                Some(last) => last.max(now_s),
                None => now_s,
            });
            Some(now_s)
        } else {
            self.last_time_s
        };
        let insert_region = |regions: &mut Vec<TrackedBlockage>,
                             gen_out: &mut u64,
                             point: [f64; 3],
                             desired: f64,
                             obs_gen: u64,
                             stamp_s: Option<f64>|
         -> bool {
            // Match mls_core square AABB inflation (center +/- (radius + robot_radius_m))
            // so 45-deg diagonal blockages never overlap the robot start pose.
            let dx = point[0] - robot_pos[0];
            let dy = point[1] - robot_pos[1];
            if !dx.is_finite() || !dy.is_finite() {
                return false;
            }
            let dist_linf = dx.abs().max(dy.abs());
            let clearance = dist_linf - robot_radius_m - START_MARGIN_M;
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
                let z_overlaps = existing.region.min_z <= candidate.max_z
                    && existing.region.max_z >= candidate.min_z;
                if z_overlaps
                    && (existing.region.center_x - candidate.center_x)
                        .hypot(existing.region.center_y - candidate.center_y)
                        <= MERGE_DISTANCE_M
                {
                    existing.region.radius_xy_m =
                        existing.region.radius_xy_m.max(candidate.radius_xy_m);
                    existing.region.min_z = existing.region.min_z.min(candidate.min_z);
                    existing.region.max_z = existing.region.max_z.max(candidate.max_z);
                    if stamp_s.is_some() {
                        existing.recorded_at_s = stamp_s;
                    }
                    return true;
                }
            }
            regions.push(TrackedBlockage {
                region: candidate,
                recorded_at_s: stamp_s,
            });
            true
        };

        if let Some(def) = self.deferred_blockage.clone() {
            let stale = recorded_at
                .zip(def.recorded_at_s)
                .is_some_and(|(now, t0)| now - t0 >= DEFERRED_BLOCKAGE_TTL_S);
            if stale
                || insert_region(
                    &mut self.blocked_regions,
                    &mut self.blocked_obstacle_generation,
                    def.center,
                    def.desired_radius_m,
                    def.obstacle_generation,
                    def.recorded_at_s.or(recorded_at),
                )
            {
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
        if !insert_region(
            &mut self.blocked_regions,
            &mut self.blocked_obstacle_generation,
            point,
            desired,
            obstacle_generation,
            recorded_at,
        ) {
            self.deferred_blockage = Some(DeferredBlockage {
                center: point,
                desired_radius_m: desired,
                obstacle_generation,
                recorded_at_s: recorded_at,
            });
        }
    }

    pub fn has_blockages(&self) -> bool {
        !self.blocked_regions.is_empty() || self.deferred_blockage.is_some()
    }

    /// Expire out-of-sight temporary blockages older than `ttl_s` (capped at `DEFAULT_BLOCKAGE_TTL_S`).
    pub fn prune_expired_blockages(&mut self, now_s: f64, ttl_s: f64) -> usize {
        if !now_s.is_finite() || !ttl_s.is_finite() || ttl_s <= 0.0 {
            return 0;
        }
        let effective_ttl = ttl_s.min(DEFAULT_BLOCKAGE_TTL_S);
        let deferred_ttl = effective_ttl.min(DEFERRED_BLOCKAGE_TTL_S);
        let before = self.blocked_regions.len();
        self.blocked_regions
            .retain(|b| b.recorded_at_s.is_none_or(|t| now_s - t < effective_ttl));
        let mut removed = before - self.blocked_regions.len();
        if let Some(ref def) = self.deferred_blockage {
            if def.recorded_at_s.is_some_and(|t| now_s - t >= deferred_ttl) {
                self.deferred_blockage = None;
                removed += 1;
            }
        }
        if self.blocked_regions.is_empty() {
            self.blocked_obstacle_generation = 0;
        }
        removed
    }

    /// Retain only temporary blockages still corroborated by live 3D evidence.
    pub fn prune_blockages<F: FnMut(&LtNavFsmBlockedRegion) -> bool>(&mut self, mut keep: F) -> usize {
        let before = self.blocked_regions.len();
        self.blocked_regions.retain(|b| keep(&b.region));
        let mut removed = before - self.blocked_regions.len();
        if let Some(ref def) = self.deferred_blockage {
            let probe = LtNavFsmBlockedRegion {
                center_x: def.center[0],
                center_y: def.center[1],
                center_z: def.center[2],
                radius_xy_m: def.desired_radius_m,
                min_z: def.center[2] - BLOCK_HALF_HEIGHT_M,
                max_z: def.center[2] + BLOCK_HALF_HEIGHT_M,
            };
            if !keep(&probe) {
                self.deferred_blockage = None;
                removed += 1;
            }
        }
        if self.blocked_regions.is_empty() {
            self.blocked_obstacle_generation = 0;
        }
        removed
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
            blocked_regions: self.blocked_regions.iter().map(|b| b.region).collect(),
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
            fsm.record_blockage_at(&tid, Some([0.3, 0.0, 0.0]), Some(0.5), i, [0.0, 0.0, 0.0], 0.32, 0.23, t);
            let d = fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0, 0.0, 0.0]), t, true, "");
            assert_eq!(d.action, LT_NAV_ACTION_HOLD);
            assert_eq!(fsm.tick_planning(&g, t + 0.6).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, t + 0.7, true).action, LT_NAV_ACTION_NONE);
        }
        fsm.record_blockage_at(&tid, Some([0.3, 0.0, 0.0]), Some(0.5), 3, [0.0, 0.0, 0.0], 0.32, 0.23, 6.0);
        let d3 = fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0, 0.0, 0.0]), 6.0, true, "");
        assert_eq!(d3.action, LT_NAV_ACTION_START_RECOVERY);
        assert!(fsm.recovering());

        // Recovery backs out to (-1.5, 0) -> deferred blockage promotes and anchor updates to (-1.5, 0).
        let backed = [-1.5, 0.0, 0.0];
        fsm.record_blockage_at(&tid, None, None, 0, backed, 0.32, 0.23, 8.0);
        let ov = fsm.build_overlay(1, 0);
        assert_eq!(ov.blocked_regions.len(), 1);
        assert_eq!(ov.obstacle_generation, 3);

        let d_done = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some(backed), 8.0, true, "escape_recovery_done");
        assert_eq!(d_done.action, LT_NAV_ACTION_HOLD);
        assert_eq!(fsm.tick_planning(&g, 8.6).action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(fsm.on_plan_done(&g, 8.7, true).action, LT_NAV_ACTION_NONE);

        // First Controlling tick at backed pose must NOT reset recoveries.
        fsm.observe_progress_toward(backed, [10.0, 0.0, 0.0]);
        assert_eq!(fsm.snapshot().recoveries, 1);

        // Subsequent >=0.5m travel resets recoveries while preserving blocked_regions.
        fsm.observe_progress_toward([-1.5, 0.8, 0.0], [10.0, 0.0, 0.0]);
        assert_eq!(fsm.snapshot().recoveries, 0);
        assert_eq!(fsm.build_overlay(1, 0).blocked_regions.len(), 1);
    }

    // Verifies recovery_surrounded_blocked enforces a short 0.15 s hold without a 1.0 s dead-stop.
    #[test]
    fn surrounded_backoff() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.0,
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
        assert_eq!(fsm.tick_planning(&g, 3.10).action, LT_NAV_ACTION_HOLD);
        assert_eq!(fsm.tick_planning(&g, 3.16).action, LT_NAV_ACTION_START_REPLAN);
    }

    // Ray-cleared dynamic obstacles drop out of temporary blockages while real ones stay.
    #[test]
    fn prune_blockages_drops_cleared_ghosts() {
        let mut fsm = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        let tid = trigger_id("t3", 1);
        fsm.record_blockage_at(&tid, Some([2.0, 0.0, 0.0]), Some(0.30), 1, [0.0; 3], 0.30, 0.15, f64::NAN);
        fsm.record_blockage_at(&tid, Some([3.0, 1.0, 0.0]), Some(0.30), 2, [0.0; 3], 0.30, 0.15, f64::NAN);
        assert_eq!(fsm.build_overlay(1, 2).blocked_regions.len(), 2);

        let removed = fsm.prune_blockages(|r| (r.center_x - 2.0).abs() > 0.11);
        assert_eq!(removed, 1);
        let ov = fsm.build_overlay(2, 3);
        assert_eq!(ov.blocked_regions.len(), 1);
        assert!((ov.blocked_regions[0].center_x - 3.0).abs() < 1e-6);

        // Out-of-sight blockages also expire cleanly after TTL.
        let g = goal("t3", 1, 1);
        assert_eq!(fsm.observe_goal(&g, 10.0).action, LT_NAV_ACTION_NONE);
        fsm.record_blockage_at(&tid, Some([5.0, 0.0, 0.0]), Some(0.30), 4, [0.0; 3], 0.30, 0.15, 10.0);
        assert_eq!(fsm.prune_expired_blockages(20.0, 25.0), 0);
        assert_eq!(fsm.prune_expired_blockages(36.0, 25.0), 1);
        assert!(!fsm.has_blockages());
    }

    // Multi-leg narrow-corridor escape progress resets recovery retries instead of aborting.
    #[test]
    fn corridor_escape_resets_budget() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g = goal("corridor", 1, 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        // 4 consecutive 3.0 m escape legs (> max_recoveries = 3) must all succeed without abort.
        let mut t = 2.0;
        for leg in 0..4 {
            let start = [-(leg as f64) * 3.0, 0.0, 0.0];
            let end = [-((leg + 1) as f64) * 3.0, 0.0, 0.0];
            let d_rec = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some(start), t, true, "local_stuck");
            assert_eq!(d_rec.action, LT_NAV_ACTION_START_RECOVERY, "leg {leg} must enter recovery");
            assert_eq!(fsm.snapshot().recoveries, 1);

            let d_done = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some(end), t + 5.0, true, "escape_recovery_done");
            assert_eq!(d_done.action, LT_NAV_ACTION_HOLD);
            assert_eq!(fsm.snapshot().recoveries, 0, "leg {leg} progress must reset recoveries");
            assert_eq!(fsm.tick_planning(&g, t + 5.6).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, t + 5.7, true).action, LT_NAV_ACTION_NONE);
            t += 6.0;
        }

        // Zero-progress retries at the same pose must still exhaust max_recoveries.
        let stuck = [-12.0, 0.0, 0.0];
        for _ in 0..3 {
            let d = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some(stuck), t, true, "local_stuck");
            assert_eq!(d.action, LT_NAV_ACTION_START_RECOVERY);
            let _ = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some(stuck), t + 1.0, true, "escape_recovery_done");
            assert_eq!(fsm.tick_planning(&g, t + 1.6).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, t + 1.7, true).action, LT_NAV_ACTION_NONE);
            t += 2.0;
        }
        let d_fail = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some(stuck), t, true, "local_stuck");
        assert_eq!(d_fail.action, LT_NAV_ACTION_FAIL);
        assert_eq!(d_fail.reason, "recovery_retries_exhausted");
    }

    // Short backups plus returning to the stuck pose must not reset recovery retries endlessly.
    #[test]
    fn short_backup_pingpong_fails() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g = goal("pingpong", 1, 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        let stuck = [0.0, 0.0, 0.0];
        let backed = [-0.60, 0.0, 0.0];
        let mut t = 2.0;
        for (attempt, reason) in [
            (1, "escape_recovery_done"),
            (2, "recovery_escaped_done"),
            (3, "escape_recovery_done"),
        ] {
            let d_rec = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some(stuck), t, true, "local_stuck");
            assert_eq!(d_rec.action, LT_NAV_ACTION_START_RECOVERY);
            assert_eq!(fsm.snapshot().recoveries, attempt);

            let d_done = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some(backed), t + 1.0, true, reason);
            assert_eq!(d_done.action, LT_NAV_ACTION_HOLD);
            assert_eq!(fsm.snapshot().recoveries, attempt);
            assert_eq!(fsm.tick_planning(&g, t + 1.6).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, t + 1.7, true).action, LT_NAV_ACTION_NONE);

            // Driving back to the stuck pose must NOT reset recoveries even though >= 0.5 m from anchor.
            fsm.observe_progress_toward(stuck, [10.0, 0.0, 0.0]);
            assert_eq!(fsm.snapshot().recoveries, attempt);
            t += 3.0;
        }

        let d_fail = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some(stuck), t, true, "local_stuck");
        assert_eq!(d_fail.action, LT_NAV_ACTION_FAIL);
        assert_eq!(d_fail.reason, "recovery_retries_exhausted");
    }

    // Lateral detour clearing both anchor and all recorded stuck poses resets retry budget while keeping regions.
    #[test]
    fn detour_clears_stuck_resets_budget() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g = goal("detour", 1, 1);
        let tid = trigger_id("detour", 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        fsm.record_blockage_at(&tid, Some([1.2, 0.0, 0.0]), Some(0.35), 1, [0.0; 3], 0.31, 0.17, 1.0);
        for (i, pose) in [(1, [0.0, 0.0, 0.0]), (2, [-0.45, 0.0, 0.0])] {
            let d = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some(pose), (i * 3) as f64, true, "stuck");
            assert_eq!(d.action, LT_NAV_ACTION_START_RECOVERY);
            assert_eq!(fsm.snapshot().recoveries, i);
            let _ = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some(pose), (i * 3) as f64 + 1.0, true, "rotate_recovery_done");
            assert_eq!(fsm.tick_planning(&g, (i * 3) as f64 + 1.6).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, (i * 3) as f64 + 1.7, true).action, LT_NAV_ACTION_NONE);
        }

        // Still within 0.5 m of one stuck pose -> retries must remain non-zero.
        fsm.observe_progress_toward([-0.40, 0.10, 0.0], [10.0, 0.0, 0.0]);
        assert_eq!(fsm.snapshot().recoveries, 2);

        // Moving cleanly out of every stuck pose (>= 0.5 m) resets retries and retains blocked_regions.
        fsm.observe_progress_toward([0.0, -1.2, 0.0], [10.0, 0.0, 0.0]);
        assert_eq!(fsm.snapshot().recoveries, 0);
        assert_eq!(fsm.build_overlay(1, 1).blocked_regions.len(), 1);
    }

    // Backing > 2 m once resets monotonically, but oscillating back and repeating > 2 m hits exhaustion.
    #[test]
    fn corridor_pingpong_exhausts_budget() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g = goal("osc", 1, 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        // First 2.2 m monotonic escape resets recoveries.
        assert_eq!(
            fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some([0.0, 0.0, 0.0]), 2.0, true, "stuck").action,
            LT_NAV_ACTION_START_RECOVERY
        );
        assert_eq!(
            fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some([-2.2, 0.0, 0.0]), 4.0, true, "escape_recovery_done").action,
            LT_NAV_ACTION_HOLD
        );
        assert_eq!(fsm.snapshot().recoveries, 0);
        assert_eq!(fsm.tick_planning(&g, 4.6).action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(fsm.on_plan_done(&g, 4.7, true).action, LT_NAV_ACTION_NONE);

        // Returning to same backed corridor distance without monotonic net growth exhausts budget.
        let mut t = 6.0;
        for attempt in 1..=3 {
            assert_eq!(
                fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some([-0.1, 0.0, 0.0]), t, true, "stuck").action,
                LT_NAV_ACTION_START_RECOVERY
            );
            assert_eq!(fsm.snapshot().recoveries, attempt);
            let _ = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some([-2.2, 0.0, 0.0]), t + 2.0, true, "escape_recovery_done");
            assert_eq!(fsm.snapshot().recoveries, attempt);
            assert_eq!(fsm.tick_planning(&g, t + 2.6).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, t + 2.7, true).action, LT_NAV_ACTION_NONE);
            t += 4.0;
        }
        let d_fail = fsm.on_trigger(&g, LT_TRIGGER_UNLOCATED_BLOCKED, Some([-0.1, 0.0, 0.0]), t, true, "stuck");
        assert_eq!(d_fail.action, LT_NAV_ACTION_FAIL);
        assert_eq!(d_fail.reason, "recovery_retries_exhausted");
    }

    // record_blockage_at timestamps for TTL pruning, and stacked multi-floor regions do not fuse.
    #[test]
    fn record_blockage_at_and_z_overlap_merge() {
        let mut fsm = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        let tid = trigger_id("multi", 1);
        fsm.record_blockage_at(&tid, Some([2.0, 0.0, 0.5]), Some(0.35), 1, [0.0; 3], 0.30, 0.15, 5.0);
        // Upper floor directly above (same XY, z = 3.5 -> min_z 2.5 > max_z 1.5) stays distinct.
        fsm.record_blockage_at(&tid, Some([2.0, 0.0, 3.5]), Some(0.35), 2, [0.0; 3], 0.30, 0.15, 6.0);
        assert_eq!(fsm.build_overlay(1, 2).blocked_regions.len(), 2);

        // Same floor overlapping Z merges cleanly into the lower-floor entry.
        fsm.record_blockage_at(&tid, Some([2.05, 0.0, 0.8]), Some(0.40), 3, [0.0; 3], 0.30, 0.15, 7.0);
        assert_eq!(fsm.build_overlay(2, 3).blocked_regions.len(), 2);

        // TTL expiry removes stamped regions recorded via record_blockage_at without observe_goal.
        assert_eq!(fsm.prune_expired_blockages(20.0, 25.0), 0);
        assert_eq!(fsm.prune_expired_blockages(35.0, 25.0), 2);
        assert!(!fsm.has_blockages());
    }

    // Map change clears blockages during active attempts, and CANCELLED recovers on newer epoch/map.
    #[test]
    fn cancelled_recovers_and_map_change_clears_active() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g1 = goal("t-map", 1, 1);
        let tid1 = trigger_id("t-map", 1);
        assert_eq!(fsm.observe_goal(&g1, 1.0).action, LT_NAV_ACTION_NONE);
        fsm.record_blockage_at(&tid1, Some([2.0, 0.0, 0.5]), Some(0.35), 1, [0.0; 3], 0.30, 0.15, 1.5);
        assert!(fsm.has_blockages());
        assert_eq!(
            fsm.on_trigger(&g1, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0; 3]), 2.0, true, "").action,
            LT_NAV_ACTION_HOLD
        );
        assert!(fsm.attempt_active());

        // Map content epoch advances during active attempt -> cancels and clears stale blockages.
        let g_map2 = goal("t-map", 1, 2);
        assert_eq!(fsm.observe_goal(&g_map2, 2.5).action, LT_NAV_ACTION_CANCEL);
        assert!(!fsm.has_blockages());
        assert_eq!(fsm.snapshot().state, LT_NAV_STATE_CANCELLED);

        // Newer active_goal_epoch recovers cleanly from CANCELLED back to CONTROLLING.
        let g_ep2 = goal("t-map", 2, 2);
        assert_eq!(fsm.observe_goal(&g_ep2, 3.0).action, LT_NAV_ACTION_NONE);
        assert_eq!(fsm.snapshot().state, LT_NAV_STATE_CONTROLLING);

        // Newer map_identity also recovers cleanly from CANCELLED back to CONTROLLING.
        fsm.cancel_attempt("manual");
        assert_eq!(fsm.snapshot().state, LT_NAV_STATE_CANCELLED);
        let g_map3 = goal("t-map", 2, 3);
        assert_eq!(fsm.observe_goal(&g_map3, 4.0).action, LT_NAV_ACTION_NONE);
        assert_eq!(fsm.snapshot().state, LT_NAV_STATE_CONTROLLING);
    }

    // on_trigger validates state/stop_confirmed before mutating and never preempts in-flight replans.
    #[test]
    fn on_trigger_validates_before_mutating_and_protects_inflight() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.5,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        let g = goal("t-val", 1, 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        // stop_confirmed == false must HOLD without anchoring or mutating state.
        let d_unstopped = fsm.on_trigger(
            &g,
            LT_TRIGGER_LOCAL_PLANNING_BLOCKED,
            Some([1.0, 2.0, 0.0]),
            2.0,
            false,
            "still_moving",
        );
        assert_eq!(d_unstopped.action, LT_NAV_ACTION_HOLD);
        assert_eq!(d_unstopped.reason, "stop_pending");
        assert!(fsm.anchor.is_none());

        // Arm and start a replan (replan_in_flight == true).
        assert_eq!(
            fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0; 3]), 2.5, true, "").action,
            LT_NAV_ACTION_HOLD
        );
        assert_eq!(fsm.tick_planning(&g, 3.1).action, LT_NAV_ACTION_START_REPLAN);
        assert!(fsm.snapshot().replan_in_flight);

        // Unlocated trigger during in-flight replan must HOLD, never preempt into RECOVERING.
        let d_in_flight = fsm.on_trigger(
            &g,
            LT_TRIGGER_UNLOCATED_BLOCKED,
            Some([0.0; 3]),
            3.2,
            true,
            "stuck",
        );
        assert_eq!(d_in_flight.action, LT_NAV_ACTION_HOLD);
        assert_eq!(d_in_flight.reason, "replan_already_in_flight");
        assert!(!fsm.recovering());
        assert!(fsm.snapshot().replan_in_flight);
    }

    // max_recoveries == 0 caps consecutive failed replans at 3, and allow_recovery == false
    // never enters RotateRecovery on blocked stairs.
    #[test]
    fn failed_replan_cap_and_stair_no_recovery() {
        // 1. max_recoveries == 0 caps failed replans at 3 instead of looping forever.
        let mut fsm0 = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.2,
            progress_reset_m: 0.5,
            max_recoveries: 0,
            _pad: 0,
        })
        .unwrap();
        let g = goal("t-cap", 1, 1);
        assert_eq!(fsm0.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);
        assert_eq!(
            fsm0.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0; 3]), 2.0, true, "").action,
            LT_NAV_ACTION_HOLD
        );
        let mut t = 2.5;
        for attempt in 1..=3 {
            assert_eq!(fsm0.tick_planning(&g, t).action, LT_NAV_ACTION_START_REPLAN);
            let done = fsm0.on_plan_done(&g, t + 0.1, false);
            if attempt < 3 {
                assert_eq!(done.action, LT_NAV_ACTION_HOLD);
            } else {
                assert_eq!(done.action, LT_NAV_ACTION_FAIL);
                assert_eq!(done.reason, "replan_retries_exhausted");
            }
            t += 0.5;
        }

        // 2. allow_recovery == false (stairs) with max_recoveries = 3 never enters START_RECOVERY.
        let mut fsm_stair = NavFsm::new(LtNavFsmConfig {
            backoff_s: 0.2,
            progress_reset_m: 0.5,
            max_recoveries: 3,
            _pad: 0,
        })
        .unwrap();
        assert_eq!(fsm_stair.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);
        assert_eq!(
            fsm_stair
                .on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0; 3]), 2.0, true, "")
                .action,
            LT_NAV_ACTION_HOLD
        );
        let mut ts = 2.5;
        for attempt in 1..=3 {
            assert_eq!(fsm_stair.tick_planning(&g, ts).action, LT_NAV_ACTION_START_REPLAN);
            let done = fsm_stair.on_plan_done_with_recovery(&g, ts + 0.1, false, false);
            assert!(!fsm_stair.recovering());
            if attempt < 3 {
                assert_eq!(done.action, LT_NAV_ACTION_HOLD);
            } else {
                assert_eq!(done.action, LT_NAV_ACTION_FAIL);
                assert_eq!(done.reason, "replan_retries_exhausted");
            }
            ts += 0.5;
        }
    }

    // Progress toward the goal resets stagnant replan count with no lifetime cap;
    // pacing in a sealed room with no net goal progress terminates with FAIL.
    #[test]
    fn sealed_goal_caps_resets() {
        let cfg = LtNavFsmConfig {
            backoff_s: 0.2,
            progress_reset_m: 0.5,
            max_recoveries: 1,
            _pad: 0,
        };

        // 1. Long-distance mission making net progress across 15 replans (> MAX_STAGNANT_REPLANS).
        let mut long_fsm = NavFsm::new(cfg).unwrap();
        let g_long = goal("long", 1, 1);
        let long_goal_xyz = [30.0, 0.0, 0.0];
        assert_eq!(long_fsm.observe_goal(&g_long, 1.0).action, LT_NAV_ACTION_NONE);
        let mut t = 2.0;
        for i in 0..15 {
            let pos = [i as f64, 0.0, 0.0];
            let dec = long_fsm.on_trigger(&g_long, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some(pos), t, true, "obs");
            assert_ne!(dec.action, LT_NAV_ACTION_FAIL, "replan {i} with real progress must not fail");
            if dec.action == LT_NAV_ACTION_START_RECOVERY {
                let d2 = long_fsm.on_trigger(&g_long, LT_TRIGGER_RECOVERY_DONE, Some(pos), t + 0.5, true, "done");
                assert_eq!(d2.action, LT_NAV_ACTION_HOLD);
                t += 0.5;
            }
            assert_eq!(long_fsm.tick_planning(&g_long, t + 0.3).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(long_fsm.on_plan_done(&g_long, t + 0.4, true).action, LT_NAV_ACTION_NONE);
            long_fsm.observe_progress_toward([pos[0] + 0.8, 0.0, 0.0], long_goal_xyz);
            t += 1.0;
        }

        // 2. Sealed-room pacing moves > progress_reset_m per loop without closing distance to goal.
        let mut fsm = NavFsm::new(cfg).unwrap();
        let g = goal("sealed", 1, 1);
        let sealed_goal_xyz = [10.0, 0.0, 0.0];
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);
        let corners = [
            [2.0, -2.0, 0.0],
            [2.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
            [0.0, -2.0, 0.0],
        ];
        let mut t = 2.0;
        let mut failed = false;
        for i in 0..25 {
            let pos = corners[i % corners.len()];
            let next = corners[(i + 1) % corners.len()];
            let dec = fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some(pos), t, true, "wall");
            if dec.action == LT_NAV_ACTION_FAIL {
                failed = true;
                break;
            }
            if dec.action == LT_NAV_ACTION_START_RECOVERY {
                let d2 = fsm.on_trigger(&g, LT_TRIGGER_RECOVERY_DONE, Some(pos), t + 0.5, true, "done");
                assert_eq!(d2.action, LT_NAV_ACTION_HOLD);
                t += 0.5;
            }
            assert_eq!(fsm.tick_planning(&g, t + 0.3).action, LT_NAV_ACTION_START_REPLAN);
            assert_eq!(fsm.on_plan_done(&g, t + 0.4, true).action, LT_NAV_ACTION_NONE);
            fsm.observe_progress_toward(next, sealed_goal_xyz);
            t += 1.0;
        }
        assert!(failed, "sealed goal with zero net goal progress must terminate with FAIL");
    }

    // Advancing map_identity or active_goal_epoch from PAUSED clears stale backoff/in-flight flags.
    #[test]
    fn paused_advance_clears_attempt() {
        let mut fsm = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        let g1 = goal("t1", 1, 1);
        assert_eq!(fsm.observe_goal(&g1, 1.0).action, LT_NAV_ACTION_NONE);
        assert_eq!(
            fsm.arm_replan(&g1, 2.0, true, 0.5).action,
            LT_NAV_ACTION_HOLD
        );
        fsm.sync_paused(true, 2.1, false);
        assert_eq!(fsm.state(), LT_NAV_STATE_PAUSED);

        let g2 = goal("t1", 2, 1);
        assert_eq!(fsm.observe_goal(&g2, 2.2).action, LT_NAV_ACTION_NONE);
        let snap = fsm.snapshot();
        assert_eq!(snap.state, LT_NAV_STATE_CONTROLLING);
        assert!(!snap.backoff_pending);
        assert!(!snap.replan_in_flight);
        assert_eq!(snap.deadline_s, 0.0);

        // Same check for map_identity epoch advance from PAUSED.
        assert_eq!(
            fsm.arm_replan(&g2, 3.0, true, 0.5).action,
            LT_NAV_ACTION_HOLD
        );
        fsm.sync_paused(true, 3.1, false);
        let g3 = goal("t1", 2, 2);
        assert_eq!(fsm.observe_goal(&g3, 3.2).action, LT_NAV_ACTION_NONE);
        let snap2 = fsm.snapshot();
        assert_eq!(snap2.state, LT_NAV_STATE_CONTROLLING);
        assert!(!snap2.backoff_pending);
        assert!(!snap2.replan_in_flight);
        assert_eq!(snap2.deadline_s, 0.0);
    }

    // Default backoff is 0 s, and a single transient replan failure retries before escalating to recovery.
    #[test]
    fn replan_fail_needs_two_before_recovery() {
        let def_cfg = LtNavFsmConfig::default();
        assert_eq!(def_cfg.backoff_s, 0.0);

        let mut fsm = NavFsm::new(LtNavFsmConfig {
            max_recoveries: 3,
            ..def_cfg
        })
        .unwrap();
        let g = goal("t-retry", 1, 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        // Zero default backoff starts replan immediately on the next tick.
        assert_eq!(
            fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0; 3]), 2.0, true, "").action,
            LT_NAV_ACTION_HOLD
        );
        assert_eq!(fsm.tick_planning(&g, 2.02).action, LT_NAV_ACTION_START_REPLAN);

        // 1st replan failure holds for a quick retry rather than jumping into RotateRecovery.
        let fail1 = fsm.on_plan_done(&g, 2.10, false);
        assert_eq!(fail1.action, LT_NAV_ACTION_HOLD);
        assert_eq!(fail1.reason, "replan_waiting");
        assert!(!fsm.recovering());
        assert_eq!(fsm.snapshot().recoveries, 0);

        // Retry succeeds -> back to CONTROLLING with zero recoveries consumed.
        assert_eq!(fsm.tick_planning(&g, 2.12).action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(fsm.on_plan_done(&g, 2.20, true).action, LT_NAV_ACTION_NONE);
        assert_eq!(fsm.state(), LT_NAV_STATE_CONTROLLING);
        assert_eq!(fsm.snapshot().recoveries, 0);

        // Advance past anchor before next blockage, then two consecutive replan failures escalate.
        fsm.observe_progress_toward([1.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        assert_eq!(
            fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([1.0, 0.0, 0.0]), 3.0, true, "").action,
            LT_NAV_ACTION_HOLD
        );
        assert_eq!(fsm.tick_planning(&g, 3.02).action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(fsm.on_plan_done(&g, 3.10, false).action, LT_NAV_ACTION_HOLD);
        assert_eq!(fsm.tick_planning(&g, 3.12).action, LT_NAV_ACTION_START_REPLAN);
        let fail2 = fsm.on_plan_done(&g, 3.20, false);
        assert_eq!(fail2.action, LT_NAV_ACTION_START_RECOVERY);
        assert!(fsm.recovering());
        assert_eq!(fsm.snapshot().recoveries, 1);
    }

    // Large caller TTLs cap at DEFAULT_BLOCKAGE_TTL_S, and stale deferred blockages expire without promoting.
    #[test]
    fn blockage_ttl_cap_and_deferred_decay() {
        let mut fsm = NavFsm::new(LtNavFsmConfig {
            max_recoveries: 3,
            ..LtNavFsmConfig::default()
        })
        .unwrap();
        let g = goal("t-ttl", 1, 1);
        let tid = trigger_id("t-ttl", 1);
        assert_eq!(fsm.observe_goal(&g, 1.0).action, LT_NAV_ACTION_NONE);

        // Regular blocked region recorded at t=5 expires by t=25.5 even if caller asks for 120 s TTL.
        fsm.record_blockage_at(&tid, Some([2.0, 0.0, 0.0]), Some(0.35), 1, [0.0; 3], 0.30, 0.15, 5.0);
        assert_eq!(fsm.prune_expired_blockages(24.0, 120.0), 0);
        assert_eq!(fsm.prune_expired_blockages(25.5, 120.0), 1);
        assert!(!fsm.has_blockages());

        // Near-start deferred blockage expires after DEFERRED_BLOCKAGE_TTL_S and will not promote later.
        fsm.record_blockage_at(&tid, Some([0.3, 0.0, 0.0]), Some(0.5), 2, [0.0; 3], 0.32, 0.23, 30.0);
        assert!(fsm.has_blockages());
        assert_eq!(fsm.build_overlay(1, 2).blocked_regions.len(), 0);
        fsm.record_blockage_at(&tid, None, None, 0, [-1.5, 0.0, 0.0], 0.32, 0.23, 39.0);
        assert!(!fsm.has_blockages());
        assert_eq!(fsm.build_overlay(2, 2).blocked_regions.len(), 0);

        // Moving past anchor/stuck poses clears any pending near-start deferred blockage.
        fsm.record_blockage_at(&tid, Some([0.3, 0.0, 0.0]), Some(0.5), 3, [0.0; 3], 0.32, 0.23, 40.0);
        assert_eq!(
            fsm.on_trigger(&g, LT_TRIGGER_LOCAL_PLANNING_BLOCKED, Some([0.0; 3]), 40.0, true, "").action,
            LT_NAV_ACTION_HOLD
        );
        assert_eq!(fsm.tick_planning(&g, 40.02).action, LT_NAV_ACTION_START_REPLAN);
        assert_eq!(fsm.on_plan_done(&g, 40.05, true).action, LT_NAV_ACTION_NONE);
        fsm.observe_progress_toward([0.8, 0.0, 0.0], [10.0, 0.0, 0.0]);
        assert!(!fsm.has_blockages());
    }

    // Nose-front blockages at 0.42..0.98 m create blocked regions immediately, while core-footprint
    // hits <= robot_radius_m + START_MARGIN_M still defer cleanly and promote after backing away.
    #[test]
    fn near_front_blockage_recorded() {
        let mut fsm = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        let tid = trigger_id("t-near", 1);

        // Nose-front obstacle at 0.50 m (r=0.31, body_offset=0.23 -> clearance = 0.14 m >= 0.05).
        fsm.record_blockage_at(&tid, Some([0.50, 0.0, 0.4]), Some(0.30), 1, [0.0, 0.0, 0.4], 0.31, 0.23, 2.0);
        let ov1 = fsm.build_overlay(1, 0);
        assert_eq!(ov1.blocked_regions.len(), 1);
        assert!((ov1.blocked_regions[0].radius_xy_m - 0.14).abs() < 1e-6);

        // Mid-range nose obstacle at 0.85 m (previously dropped under 0.98 m threshold) gets full radius.
        fsm.record_blockage_at(&tid, Some([0.85, 0.0, 0.4]), Some(0.30), 2, [0.0, 0.0, 0.4], 0.31, 0.23, 2.5);
        let ov2 = fsm.build_overlay(2, 0);
        assert_eq!(ov2.blocked_regions.len(), 2);
        assert!((ov2.blocked_regions[1].radius_xy_m - 0.30).abs() < 1e-6);

        // Core-footprint hit at 0.35 m (<= 0.31 + 0.05) still defers and promotes on backup.
        let mut fsm_def = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        fsm_def.record_blockage_at(&tid, Some([0.35, 0.0, 0.4]), Some(0.30), 3, [0.0, 0.0, 0.4], 0.31, 0.23, 3.0);
        assert!(fsm_def.has_blockages());
        assert_eq!(fsm_def.build_overlay(1, 0).blocked_regions.len(), 0);
        fsm_def.record_blockage_at(&tid, None, None, 0, [-0.50, 0.0, 0.4], 0.31, 0.23, 4.0);
        assert_eq!(fsm_def.build_overlay(2, 0).blocked_regions.len(), 1);
    }

    // 45-deg diagonal blockages clamp by L-infinity distance so mls_core square AABB
    // inflation (center +/- (radius + robot_radius_m)) never self-blocks the start pose.
    #[test]
    fn diag_blockage_clears_start_linf() {
        let mut fsm = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        let tid = trigger_id("t-diag", 1);
        let robot_radius = 0.31;

        fsm.record_blockage_at(
            &tid,
            Some([0.50, 0.50, 0.4]),
            Some(0.30),
            1,
            [0.0, 0.0, 0.4],
            robot_radius,
            0.23,
            2.0,
        );
        let ov = fsm.build_overlay(1, 0);
        assert_eq!(ov.blocked_regions.len(), 1);
        let r = ov.blocked_regions[0].radius_xy_m;
        assert!((r - 0.14).abs() < 1e-6, "expected L-inf clamped radius 0.14, got {r}");
        assert!(
            r < 0.50_f64.max(0.50) - robot_radius,
            "inflated AABB must stay strictly outside start pose in L-inf"
        );

        // Closer 45-deg point (L-inf=0.38, Euclidean=0.537) must defer instead of self-blocking.
        let mut fsm_close = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        fsm_close.record_blockage_at(
            &tid,
            Some([0.38, 0.38, 0.4]),
            Some(0.30),
            2,
            [0.0, 0.0, 0.4],
            robot_radius,
            0.23,
            3.0,
        );
        assert!(fsm_close.has_blockages());
        assert!(fsm_close.build_overlay(1, 0).blocked_regions.is_empty());

        // Negative-dx 45-deg quadrant from offset robot pose applies identical L-inf clamping.
        let mut fsm_quad = NavFsm::new(LtNavFsmConfig::default()).unwrap();
        fsm_quad.record_blockage_at(
            &tid,
            Some([0.50, -1.50, 0.4]),
            Some(0.30),
            3,
            [1.0, -2.0, 0.4],
            robot_radius,
            0.23,
            4.0,
        );
        let ov_q = fsm_quad.build_overlay(1, 0);
        assert_eq!(ov_q.blocked_regions.len(), 1);
        assert!((ov_q.blocked_regions[0].radius_xy_m - 0.14).abs() < 1e-6);
    }
}
