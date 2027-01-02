//! Deterministic pure-Rust VisualServo & Person-Following state machine (`FollowEngine`).

mod navigation;
mod selection;

use crate::candidates::{PersonEvidence, PersonReviewCache};
use crate::codec::crop_bgr;
use crate::motion::{BreadcrumbTrail, FollowGoalPolicy, LostTargetSearch, StandoffHysteresis};
use crate::person_tracker::{cosine_dot, normalize_vec, PersonTracker};
use crate::tasks::FollowTaskLedger;
use crate::types::{
    is_person_label, CandidateSnapshot, Detection3D, FollowAction, FollowConfig, ImageBgr,
    SemanticObservation,
};
use serde_json::{json, Value};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;
use uuid::Uuid;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ServoMode {
    Idle,
    Find,
    Follow,
}

impl ServoMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Find => "find",
            Self::Follow => "follow",
        }
    }
}

#[derive(Debug, Clone)]
pub struct FollowSelectionPreview {
    pub generation: u64,
    pub observation_sequence: u64,
    pub source_ts: f64,
    pub width: u32,
    pub height: u32,
    pub image: String,
    pub candidates: Vec<Value>,
    pub suggested_target_id: String,
    pub review_state: String,
    pub evidence: HashMap<String, PersonEvidence>,
}

#[derive(Debug, Clone)]
struct VerifyFlight {
    request_id: u64,
    generation: u64,
    candidate_id: String,
    source_ts: Option<f64>,
    deadline_mono: f64,
}

#[derive(Debug)]
pub struct FollowEngine {
    pub config: FollowConfig,
    tracker: PersonTracker,
    goal_policy: FollowGoalPolicy,
    lost_search: LostTargetSearch,
    tasks: FollowTaskLedger,
    reviews: PersonReviewCache,

    mode: ServoMode,
    target_label: String,
    target_id: Option<String>,
    robot_pose: [f64; 3],
    robot_ground_z: f64,

    latest_detections: Vec<Detection3D>,
    latest_observation: Option<SemanticObservation>,
    latest_detection_ts: f64,
    observation_boundary: Option<(i64, String, i64)>,
    latest_observation_sequence: u64,
    latest_observation_source_ts: f64,
    motion_observation_ready: bool,
    observation_reason: String,
    target_last_seen: f64,
    target_visible: bool,
    last_perception_time: f64,
    last_fresh_pos_mono: f64,
    latest_bgr: Option<Arc<ImageBgr>>,
    latest_bgr_ts: f64,

    last_status_time: f64,
    last_follow_available: Option<bool>,
    goal_published: bool,
    navigation_tasks: HashSet<String>,
    navigation_task_id: Option<String>,
    navigation_state: String,
    navigation_reason: String,
    goal_requests: HashMap<String, String>,

    follow_task_id: String,
    selection_preview: Option<FollowSelectionPreview>,
    follow_select_pending: bool,
    follow_select_running: bool,
    verify_flight: Option<VerifyFlight>,
    next_vlm_request_id: u64,
    last_auto_vlm_launch_mono: f64,
    lost_episode_deadline: Option<f64>,
    lost_episode_pause_used: bool,
    lost_episode_pause_until: Option<f64>,
    lost_episode_anchor_yaw: Option<f64>,
    breadcrumb_trail: BreadcrumbTrail,
    standoff_hysteresis: StandoffHysteresis,
    follow_select_method: String,
    follow_reference_crop: Option<ImageBgr>,
    intent_generation: u64,

    has_vlm: bool,
    detector_ready: bool,
    visual_tasks_ready: bool,
    estop_active: bool,
}

impl FollowEngine {
    pub fn new(config: FollowConfig) -> Self {
        let rate = config.goal_rate_hz.max(0.1);
        let goal_interval_s = 1.0 / rate;
        let mut tracker = PersonTracker::new(
            config.follow_distance,
            config.lost_timeout_s,
            config.dino_min_similarity,
            config.dino_margin,
        );
        tracker.set_tri_zone_policy(
            config.dino_vlm_min_similarity,
            config.vlm_commit_window_s,
            true,
        );
        tracker.set_auto_vlm_enabled(false);
        let goal_policy = FollowGoalPolicy::new(
            goal_interval_s,
            config.goal_deadband_m,
            config.goal_yaw_deadband_rad,
        );
        let lost_search = LostTargetSearch::new(
            config.lost_search_enabled,
            config.lost_search_timeout_s,
            config.lost_search_step_rad.max(10.0_f64.to_radians()),
            config.lost_search_max_angle_rad.max(0.0),
            config.lost_search_step_dwell_s,
            config.lost_search_yaw_tol_rad,
        );
        let reviews = PersonReviewCache::new(config.lost_timeout_s);
        let tasks = FollowTaskLedger::new(config.task_retention);
        let standoff_hysteresis = StandoffHysteresis::new(config.standoff_resume_margin_m);

        Self {
            config,
            tracker,
            goal_policy,
            lost_search,
            tasks,
            reviews,
            mode: ServoMode::Idle,
            target_label: String::new(),
            target_id: None,
            robot_pose: [0.0, 0.0, 0.0],
            robot_ground_z: 0.0,
            latest_detections: Vec::new(),
            latest_observation: None,
            latest_detection_ts: 0.0,
            observation_boundary: None,
            latest_observation_sequence: 0,
            latest_observation_source_ts: 0.0,
            motion_observation_ready: false,
            observation_reason: "waiting_perception".to_owned(),
            target_last_seen: 0.0,
            target_visible: false,
            last_perception_time: 0.0,
            last_fresh_pos_mono: 0.0,
            latest_bgr: None,
            latest_bgr_ts: 0.0,
            last_status_time: 0.0,
            last_follow_available: None,
            goal_published: false,
            navigation_tasks: HashSet::new(),
            navigation_task_id: None,
            navigation_state: "idle".to_owned(),
            navigation_reason: String::new(),
            goal_requests: HashMap::new(),
            follow_task_id: String::new(),
            selection_preview: None,
            follow_select_pending: false,
            follow_select_running: false,
            verify_flight: None,
            next_vlm_request_id: 0,
            last_auto_vlm_launch_mono: 0.0,
            lost_episode_deadline: None,
            lost_episode_pause_used: false,
            lost_episode_pause_until: None,
            lost_episode_anchor_yaw: None,
            breadcrumb_trail: BreadcrumbTrail::default(),
            standoff_hysteresis,
            follow_select_method: String::new(),
            follow_reference_crop: None,
            intent_generation: 0,
            has_vlm: false,
            detector_ready: false,
            visual_tasks_ready: true,
            estop_active: false,
        }
    }

    pub fn set_capabilities(
        &mut self,
        detector_ready: bool,
        has_clip: bool,
        has_dino: bool,
        has_vlm: bool,
    ) {
        self.detector_ready = detector_ready;
        self.has_vlm = has_vlm;
        self.tracker.set_capabilities(has_clip, has_dino);
        self.tracker.set_auto_vlm_enabled(has_vlm);
        if !has_vlm && self.verify_flight.is_some() {
            self.clear_identity_verification();
            self.tracker.clear_pending_identity_infra();
        }
    }

    pub fn has_verify_in_flight(&self) -> bool {
        self.verify_flight.is_some()
    }

    pub fn set_visual_tasks_ready(&mut self, ready: bool) {
        self.visual_tasks_ready = ready;
    }

    pub fn detector_ready(&self) -> bool {
        self.detector_ready
    }

    pub fn can_select_follow_target(&self) -> bool {
        self.tracker.has_image_selector() || self.has_vlm
    }

    pub fn is_active_follow(&self) -> bool {
        let task = self.tasks.get(&self.follow_task_id);
        self.mode == ServoMode::Follow
            || (!self.follow_task_id.is_empty() && task.is_some_and(|t| !t.terminal))
    }

    pub fn is_search_active(&self) -> bool {
        self.lost_search.active
    }

    pub fn active_follow_ref(&self) -> Option<(String, String)> {
        if self.is_active_follow() && !self.follow_task_id.is_empty() {
            Some((
                self.follow_task_id.clone(),
                self.config.product_session_id.clone(),
            ))
        } else {
            None
        }
    }

    pub fn product_session_id(&self) -> &str {
        &self.config.product_session_id
    }

    pub fn tracker(&self) -> &PersonTracker {
        &self.tracker
    }

    pub fn tracker_mut(&mut self) -> &mut PersonTracker {
        &mut self.tracker
    }

    fn follow_receipt(
        &self,
        accepted: bool,
        request_id: &str,
        reason: &str,
        task_id: Option<&str>,
    ) -> Value {
        let mut out = json!({
            "accepted": accepted,
            "request_id": request_id,
            "reason": reason,
            "product_session_id": self.config.product_session_id,
            "execution_confirmed": false,
        });
        if let Some(tid) = task_id.and_then(|id| self.tasks.get(id)) {
            if let Some(obj) = out.as_object_mut() {
                obj.insert("follow_task_id".to_owned(), json!(tid.follow_task_id));
                obj.insert("state".to_owned(), json!(tid.state));
                obj.insert("terminal".to_owned(), json!(tid.terminal));
                obj.insert(
                    "confirmation_required".to_owned(),
                    json!(tid.confirmation_required),
                );
            }
        }
        out
    }

    fn validate_follow_start(
        &self,
        description: &str,
        target_id: &str,
        request_id: &str,
        client_id: &str,
        require_confirmation: bool,
    ) -> Option<Value> {
        if !request_id.is_empty() && !client_id.is_empty() {
            if let Some(task) = self.tasks.find_request(request_id, client_id) {
                if (
                    task.target.as_str(),
                    task.target_id.as_str(),
                    task.require_confirmation,
                ) != (description, target_id, require_confirmation)
                {
                    return Some(self.follow_receipt(
                        false,
                        request_id,
                        "request_id_conflict",
                        None,
                    ));
                }
                return Some(self.follow_receipt(
                    true,
                    request_id,
                    "replayed",
                    Some(&task.follow_task_id),
                ));
            }
        }
        if description.is_empty() && target_id.is_empty() {
            return Some(self.follow_receipt(false, request_id, "follow_target_required", None));
        }
        if !require_confirmation
            && target_id.is_empty()
            && Self::is_unbound_person_reference(description)
        {
            return Some(self.follow_receipt(false, request_id, "follow_target_ambiguous", None));
        }
        if !self.visual_tasks_ready {
            return Some(self.follow_receipt(false, request_id, "recovering_visual_tasks", None));
        }
        if let Some(cur) = self.tasks.get(&self.follow_task_id) {
            if !cur.terminal {
                return Some(self.follow_receipt(
                    false,
                    request_id,
                    "follow_busy",
                    Some(&cur.follow_task_id),
                ));
            }
        }
        if !self.navigation_tasks.is_empty() || self.mode != ServoMode::Idle {
            return Some(self.follow_receipt(false, request_id, "visual_servo_busy", None));
        }
        None
    }

    pub fn precheck_start_follow(
        &self,
        description: &str,
        target_id: &str,
        request_id: &str,
        client_id: &str,
        require_confirmation: bool,
    ) -> Option<Value> {
        self.validate_follow_start(
            description.trim(),
            target_id.trim(),
            request_id,
            client_id,
            require_confirmation,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn start_follow(
        &mut self,
        description: &str,
        target_id: &str,
        request_id: &str,
        client_id: &str,
        require_confirmation: bool,
        prepared: Option<&[CandidateSnapshot]>,
        now_wall: f64,
        now_mono: f64,
    ) -> (Value, Vec<FollowAction>) {
        let desc = description.trim();
        let tid = target_id.trim();
        if let Some(early) =
            self.validate_follow_start(desc, tid, request_id, client_id, require_confirmation)
        {
            return (early, Vec::new());
        }

        let mut actions = Vec::new();
        self.intent_generation += 1;
        self.reset_tracking_state();
        self.goal_requests.clear();
        self.navigation_task_id = None;
        self.navigation_state = "idle".to_owned();
        self.navigation_reason.clear();

        let f_id = Uuid::new_v4().simple().to_string();
        let req_id = if request_id.is_empty() {
            Uuid::new_v4().simple().to_string()
        } else {
            request_id.to_owned()
        };
        self.follow_task_id = f_id.clone();
        self.tasks.create(
            f_id.clone(),
            self.config.product_session_id.clone(),
            req_id.clone(),
            client_id.to_owned(),
            desc.to_owned(),
            tid.to_owned(),
            require_confirmation,
            now_wall,
        );
        self.mode = ServoMode::Follow;
        self.target_label = desc.to_owned();
        self.target_id = (!tid.is_empty()).then(|| tid.to_owned());
        self.tracker.set_description(desc);
        self.follow_select_pending = true;
        self.push_status(&mut actions, true, now_wall, now_mono);
        let receipt = self.follow_receipt(true, &req_id, "accepted", Some(&f_id));

        if !tid.is_empty() {
            let owned_snaps;
            let snaps = match prepared {
                Some(s) => s,
                None => {
                    owned_snaps = self.snapshot_filtered_detections();
                    &owned_snaps
                }
            };
            self.tick_follow(&mut actions, false, snaps, now_wall, now_mono);
        }
        (receipt, actions)
    }

    pub fn start_find(
        &mut self,
        target: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> (bool, String, Vec<FollowAction>) {
        if let Some(t) = self.tasks.get(&self.follow_task_id) {
            if !t.terminal {
                return (
                    false,
                    "Cancel the active Follow before starting another visual task".to_owned(),
                    Vec::new(),
                );
            }
        }
        self.follow_task_id.clear();
        let label = target.trim();
        if self.mode == ServoMode::Find && self.target_label == label && self.target_id.is_none() {
            return (true, "ok".to_owned(), Vec::new());
        }
        let mut actions = Vec::new();
        self.intent_generation += 1;
        if self.goal_published || !self.navigation_tasks.is_empty() {
            self.cancel_navigation_goal(&mut actions, "visual_servo_target_changed");
        }
        self.reset_tracking_state();
        if self.navigation_tasks.is_empty() {
            self.navigation_state = "idle".to_owned();
            self.navigation_reason.clear();
        }
        self.mode = ServoMode::Find;
        self.target_label = label.to_owned();
        self.push_status(&mut actions, true, now_wall, now_mono);
        (true, "ok".to_owned(), actions)
    }

    pub fn stop_servo(
        &mut self,
        follow_task_id: &str,
        product_session_id: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> (Value, Vec<FollowAction>) {
        if !follow_task_id.is_empty() {
            return self.cancel_follow_task(
                follow_task_id,
                product_session_id,
                "operator_cancel",
                "",
                now_wall,
                now_mono,
            );
        }
        if let Some(t) = self.tasks.get(&self.follow_task_id) {
            if !t.terminal {
                return (
                    self.follow_receipt(false, "", "follow_task_reference_required", None),
                    Vec::new(),
                );
            }
        }
        let mut actions = Vec::new();
        self.cancel_tracking(&mut actions, "visual_servo_stop", true, now_wall, now_mono);
        (
            json!({
                "accepted": true,
                "reason": "stop_requested",
                "execution_confirmed": false,
            }),
            actions,
        )
    }

    pub fn get_follow_task(
        &self,
        follow_task_id: &str,
        product_session_id: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> Value {
        if product_session_id != self.config.product_session_id {
            return json!({"found": false, "reason": "product_session_mismatch"});
        }
        let Some(task) = self.tasks.get(follow_task_id) else {
            return json!({"found": false, "reason": "follow_task_not_found"});
        };
        let current = follow_task_id == self.follow_task_id && !task.terminal;
        let details = current.then(|| self.build_status(now_wall, now_mono));
        let phase = if current { self.runtime_state() } else { "" };
        let reason = if current {
            if !self.navigation_reason.is_empty() {
                self.navigation_reason.clone()
            } else {
                self.tracking_reason(now_mono)
            }
        } else {
            String::new()
        };
        self.tasks
            .snapshot(follow_task_id, current, details.as_ref(), phase, &reason)
            .unwrap_or_else(|| json!({"found": false, "reason": "follow_task_not_found"}))
    }

    pub fn cancel_follow_task(
        &mut self,
        follow_task_id: &str,
        product_session_id: &str,
        reason: &str,
        request_id: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> (Value, Vec<FollowAction>) {
        let req_id = if request_id.is_empty() {
            Uuid::new_v4().simple().to_string()
        } else {
            request_id.to_owned()
        };
        if product_session_id != self.config.product_session_id {
            return (
                self.follow_receipt(false, &req_id, "product_session_mismatch", None),
                Vec::new(),
            );
        }
        let Some(task) = self.tasks.get_mut(follow_task_id) else {
            return (
                self.follow_receipt(false, &req_id, "follow_task_not_found", None),
                Vec::new(),
            );
        };
        if task.terminal {
            return (
                self.follow_receipt(true, &req_id, "already_terminal", Some(follow_task_id)),
                Vec::new(),
            );
        }
        let mut actions = Vec::new();
        if task.state == "cancelling" {
            let needs_retry = self.navigation_state == "unknown"
                || task
                    .children
                    .values()
                    .any(|c| c.cancel_state.as_deref() == Some("unknown") && !c.terminal);
            if needs_retry {
                self.cancel_navigation_goal(&mut actions, reason);
            }
            return (
                self.follow_receipt(true, &req_id, "cancel_requested", Some(follow_task_id)),
                actions,
            );
        }
        task.state = "cancelling".to_owned();
        task.reason = reason.to_owned();
        self.cancel_tracking(&mut actions, reason, true, now_wall, now_mono);
        (
            self.follow_receipt(true, &req_id, "cancel_requested", Some(follow_task_id)),
            actions,
        )
    }

    pub fn cancel_for_estop(
        &mut self,
        reason: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> (Value, Vec<FollowAction>) {
        self.estop_active = true;
        let active_task = self
            .tasks
            .get(&self.follow_task_id)
            .is_some_and(|t| !t.terminal);
        if !active_task
            && self.mode == ServoMode::Idle
            && self.navigation_tasks.is_empty()
            && !self.goal_published
        {
            return (
                json!({
                    "cancelled": false,
                    "reason": "idle",
                    "follow_task_id": if self.follow_task_id.is_empty() { Value::Null } else { json!(self.follow_task_id) },
                }),
                Vec::new(),
            );
        }
        if let Some(task) = self.tasks.get_mut(&self.follow_task_id) {
            if !task.terminal {
                task.state = "cancelling".to_owned();
                task.reason = reason.to_owned();
            }
        }
        let mut actions = Vec::new();
        self.cancel_tracking(&mut actions, reason, true, now_wall, now_mono);
        (
            json!({
                "cancelled": true,
                "reason": reason,
                "follow_task_id": if self.follow_task_id.is_empty() { Value::Null } else { json!(self.follow_task_id) },
            }),
            actions,
        )
    }

    pub fn cancel_for_mode_switch(
        &mut self,
        reason: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> (bool, Vec<FollowAction>) {
        let active_follow = self
            .tasks
            .get(&self.follow_task_id)
            .is_some_and(|t| !t.terminal);
        if self.mode == ServoMode::Idle && !active_follow && self.navigation_tasks.is_empty() {
            return (false, Vec::new());
        }
        if let Some(task) = self.tasks.get_mut(&self.follow_task_id) {
            if !task.terminal {
                task.state = "cancelling".to_owned();
                task.reason = reason.to_owned();
            }
        }
        let mut actions = Vec::new();
        self.cancel_tracking(&mut actions, reason, true, now_wall, now_mono);
        (true, actions)
    }

    pub fn tick_watchdog(&mut self, now_wall: f64, now_mono: f64) -> Vec<FollowAction> {
        let mut actions = Vec::new();
        let expired = self.expire_verification(now_mono);
        if (!self.goal_published && self.navigation_tasks.is_empty())
            || self.last_perception_time <= 0.0
            || now_mono - self.last_perception_time <= self.config.lost_timeout_s
        {
            if expired {
                self.push_status(&mut actions, true, now_wall, now_mono);
            }
            return actions;
        }
        self.intent_generation += 1;
        self.reset_follow_episode();
        self.target_visible = false;
        self.cancel_navigation_goal(&mut actions, "visual_servo_perception_stale");
        self.latest_detections.clear();
        self.latest_detection_ts = 0.0;
        self.motion_observation_ready = false;
        self.observation_reason = "visual_servo_perception_stale".to_owned();
        self.latest_observation = None;
        self.reviews.clear();
        if self.mode == ServoMode::Follow {
            if self.tracker.has_identity_reference() {
                self.tracker.invalidate_reacquisition();
            } else {
                self.tracker.reset();
                self.tracker.set_description(&self.target_label.clone());
                self.follow_select_pending = true;
                self.follow_select_method.clear();
            }
        }
        self.last_perception_time = 0.0;
        self.push_status(&mut actions, true, now_wall, now_mono);
        actions
    }

    pub fn prepare_context(
        &self,
    ) -> (
        u64,
        u64,
        bool,
        Vec<CandidateSnapshot>,
        Option<ImageBgr>,
        Option<String>,
    ) {
        let should_run = self.mode == ServoMode::Follow
            && !self
                .tasks
                .get(&self.follow_task_id)
                .is_some_and(|t| t.confirmation_required)
            && !self.follow_select_running;
        let snaps = self.snapshot_filtered_detections();
        let frame = if should_run && self.selection_image_matches() {
            self.latest_bgr.as_ref().map(|arc| (**arc).clone())
        } else {
            None
        };
        let desc = (self.follow_select_pending && self.target_id.is_none())
            .then(|| self.target_label.clone());
        (
            self.intent_generation,
            self.latest_observation_sequence,
            should_run,
            snaps,
            frame,
            desc,
        )
    }

    /// Ingest one observation synchronously or with pre-extracted `prepared` snapshots.
    pub fn on_observation(
        &mut self,
        mut observation: SemanticObservation,
        prepared: Option<&[CandidateSnapshot]>,
        now_wall: f64,
        now_mono: f64,
    ) -> Vec<FollowAction> {
        if observation.product_session_id != self.config.product_session_id {
            return Vec::new();
        }
        self.expire_verification(now_mono);
        if observation.sequence <= self.latest_observation_sequence {
            return Vec::new();
        }
        self.latest_observation_sequence = observation.sequence;

        let mut actions = Vec::new();
        let boundary = (
            observation.source_generation,
            observation.map_id.clone(),
            observation.content_epoch,
        );
        if self.observation_boundary.as_ref() != Some(&boundary) {
            let reason = if observation.reason.is_empty() {
                "visual_observation_context_changed".to_owned()
            } else {
                observation.reason.clone()
            };
            self.change_observation_context(&mut actions, boundary, &reason, now_wall, now_mono);
        }

        if !observation.status.is_usable() {
            self.intent_generation += 1;
            self.reset_follow_episode();
            self.target_visible = false;
            self.motion_observation_ready = false;
            self.observation_reason = if observation.reason.is_empty() {
                observation.status.as_str().to_owned()
            } else {
                observation.reason
            };
            self.latest_observation = None;
            self.reviews.clear();
            let cancel_reason = if self.observation_reason.is_empty() {
                "visual_observation_unavailable".to_owned()
            } else {
                self.observation_reason.clone()
            };
            self.cancel_navigation_goal(&mut actions, &cancel_reason);
            if self.mode == ServoMode::Follow {
                self.tracker.invalidate_reacquisition();
            }
            self.last_perception_time = 0.0;
            self.push_status(&mut actions, true, now_wall, now_mono);
            return actions;
        }

        let source_ts = observation.source_ts;
        if !source_ts.is_finite() || source_ts <= 0.0 {
            return actions;
        }
        if self.latest_observation_source_ts > 0.0 && source_ts <= self.latest_observation_source_ts
        {
            return actions;
        }
        self.latest_observation_source_ts = source_ts;

        let prev_single_id = self.single_person_id(now_mono);
        self.last_perception_time = now_mono;
        self.observation_reason.clear();
        self.latest_bgr = observation.image.take().map(Arc::new);
        self.latest_bgr_ts = if self.latest_bgr.is_some() {
            source_ts
        } else {
            0.0
        };
        self.latest_detections = std::mem::take(&mut observation.detections);
        self.latest_detection_ts = if self.latest_detections.is_empty() {
            0.0
        } else {
            source_ts
        };
        let pose_valid = observation
            .robot_pose
            .as_ref()
            .is_some_and(|p| p.frame_id == "map");
        if let Some(ref pose) = observation.robot_pose {
            if pose_valid {
                self.robot_pose = [pose.x, pose.y, pose.yaw];
                self.robot_ground_z = pose.z;
            }
        }
        self.motion_observation_ready = pose_valid;
        self.latest_observation = Some(observation);

        if (self.mode == ServoMode::Follow
            || !self.follow_task_id.is_empty()
            || self.reviews.has_cached())
            && (self.tracker.current_obj_id().is_none()
                || self.selection_preview.is_some()
                || self.follow_select_pending
                || self.reviews.has_rejected())
        {
            self.reviews.update(
                &self.latest_detections,
                self.latest_bgr.as_deref(),
                source_ts,
                pose_valid,
                now_mono,
            );
        }

        let cur_single_id = self.single_person_id(now_mono);
        let single_confirmed = cur_single_id.is_some() && cur_single_id == prev_single_id;

        match self.mode {
            ServoMode::Find => self.tick_find(&mut actions, now_wall, now_mono),
            ServoMode::Follow => {
                if self.target_id.is_some()
                    || !self.follow_select_pending
                    || single_confirmed
                    || self.selection_image_matches()
                {
                    if self
                        .tasks
                        .get(&self.follow_task_id)
                        .is_some_and(|t| t.confirmation_required)
                    {
                        self.push_status(&mut actions, false, now_wall, now_mono);
                    } else if self.follow_select_running {
                        self.target_visible = false;
                        self.push_status(&mut actions, false, now_wall, now_mono);
                    } else {
                        let owned_snaps;
                        let snaps = match prepared {
                            Some(s) => s,
                            None => {
                                owned_snaps = self.snapshot_filtered_detections();
                                &owned_snaps
                            }
                        };
                        self.tick_follow(&mut actions, single_confirmed, snaps, now_wall, now_mono);
                    }
                }
            }
            ServoMode::Idle => {
                if self.last_follow_available != Some(self.can_select_follow_target()) {
                    self.push_status(&mut actions, true, now_wall, now_mono);
                }
            }
        }
        actions
    }

    pub fn get_servo_status(&self, now_wall: f64, now_mono: f64) -> Value {
        self.build_status(now_wall, now_mono)
    }

    pub fn build_status(&self, now_wall: f64, now_mono: f64) -> Value {
        let task = self.tasks.get(&self.follow_task_id);
        let select_state = if self.follow_select_running || self.follow_select_pending {
            "selecting"
        } else {
            self.follow_select_method.as_str()
        };
        let person = self.tracker.status_json();
        let robot_position = [self.robot_pose[0], self.robot_pose[1], self.robot_ground_z];
        let goal_position = self.goal_policy.last_position;
        let distance_m = person
            .get("position")
            .and_then(Value::as_array)
            .and_then(|arr| {
                let px = arr.first()?.as_f64()?;
                let py = arr.get(1)?.as_f64()?;
                Some((px - robot_position[0]).hypot(py - robot_position[1]))
            });
        let active_task = task.is_some_and(|t| !t.terminal);
        let available_operations: Vec<&str> = if active_task {
            vec!["query", "cancel"]
        } else if self.mode == ServoMode::Idle && self.navigation_tasks.is_empty() {
            vec!["find", "follow"]
        } else {
            vec!["query", "stop"]
        };

        json!({
            "follow_task_id": if self.follow_task_id.is_empty() { Value::Null } else { json!(self.follow_task_id) },
            "product_session_id": self.config.product_session_id,
            "task_state": task.map(|t| json!(t.state)).unwrap_or(Value::Null),
            "task_terminal": task.map(|t| json!(t.terminal)).unwrap_or(Value::Null),
            "available_operations": available_operations,
            "follow_capabilities": {
                "supported_operations": ["start", "query", "cancel"],
                "retention": self.tasks.retention_label(),
                "resume_after_restart": false,
            },
            "ts": now_wall,
            "frame_id": "map",
            "mode": self.mode.as_str(),
            "target": self.target_label,
            "target_id": self.target_id,
            "target_identity_id": person.get("identity_id").cloned().unwrap_or(Value::Null),
            "native_track_id": person.get("native_track_id").cloned().unwrap_or(Value::Null),
            "select": select_state,
            "follow_available": self.can_select_follow_target(),
            "detector_ready": self.detector_ready,
            "target_visible": self.target_visible,
            "search_active": self.lost_search.active,
            "verify_in_flight": self.verify_flight.is_some(),
            "standoff_state": self.standoff_hysteresis.state().as_str(),
            "breadcrumb_len": self.breadcrumb_trail.len(),
            "state": self.runtime_state(),
            "reason": self.tracking_reason(now_mono),
            "navigation_state": self.navigation_state,
            "navigation_task_id": self.navigation_task_id,
            "navigation_reason": self.navigation_reason,
            "goal_rate_hz": 1.0 / self.goal_policy.goal_interval_s,
            "robot_position": robot_position,
            "goal_position": goal_position,
            "distance_m": distance_m,
            "desired_distance_m": self.tracker.follow_distance,
            "person": if person.is_null() { Value::Null } else { person },
        })
    }

    fn change_observation_context(
        &mut self,
        actions: &mut Vec<FollowAction>,
        boundary: (i64, String, i64),
        reason: &str,
        now_wall: f64,
        now_mono: f64,
    ) {
        let previous = self.observation_boundary.clone();
        if let Some(prev) = previous {
            self.intent_generation += 1;
            self.reset_follow_episode();
            self.cancel_navigation_goal(actions, reason);
            self.target_visible = false;
            self.target_last_seen = 0.0;
            if self.mode == ServoMode::Follow {
                let awaiting_pick = (prev.0 == 0 && !self.tracker.target_selected())
                    || self
                        .tasks
                        .get(&self.follow_task_id)
                        .is_some_and(|t| t.confirmation_required);
                if awaiting_pick {
                    self.selection_preview = None;
                } else if !self.tracker.reset_observation_context() {
                    if let Some(t) = self.tasks.get_mut(&self.follow_task_id) {
                        if !t.terminal {
                            t.state = "cancelling".to_owned();
                            t.reason = "identity_reference_unavailable".to_owned();
                        }
                    }
                    self.reset_tracking_state();
                    self.finish_follow_cancel(actions, now_wall, now_mono);
                    self.push_status(actions, true, now_wall, now_mono);
                }
            }
        }
        self.observation_boundary = Some(boundary);
        self.latest_observation = None;
        self.reviews.clear();
        self.latest_observation_source_ts = 0.0;
        self.latest_detections.clear();
        self.latest_detection_ts = 0.0;
        self.latest_bgr = None;
        self.latest_bgr_ts = 0.0;
        self.last_perception_time = 0.0;
        self.motion_observation_ready = false;
        self.observation_reason = reason.to_owned();
    }

    fn tick_follow(
        &mut self,
        actions: &mut Vec<FollowAction>,
        single_person_confirmed: bool,
        scene_objects: &[CandidateSnapshot],
        now_wall: f64,
        now_mono: f64,
    ) {
        let matched_bgr = self
            .selection_image_matches()
            .then(|| self.latest_bgr.clone())
            .flatten();
        let mut selected_from_current_frame = false;

        if let Some(ref tid) = self.target_id.clone() {
            if !self.tracker.target_selected() {
                let fresh = self.last_perception_time > 0.0
                    && now_mono - self.last_perception_time <= self.config.lost_timeout_s;
                let matching_id: Vec<&CandidateSnapshot> = if fresh {
                    scene_objects.iter().filter(|o| o.id == *tid).collect()
                } else {
                    Vec::new()
                };
                let exact: Vec<&CandidateSnapshot> = matching_id
                    .iter()
                    .copied()
                    .filter(|o| is_person_label(&o.label))
                    .collect();
                if exact.is_empty() {
                    if !matching_id.is_empty() {
                        self.cancel_tracking(
                            actions,
                            "target_id_not_person",
                            false,
                            now_wall,
                            now_mono,
                        );
                        self.observation_reason = "target_id_not_person".to_owned();
                        self.push_status(actions, true, now_wall, now_mono);
                        return;
                    }
                    let people: Vec<&CandidateSnapshot> = scene_objects
                        .iter()
                        .filter(|o| is_person_label(&o.label))
                        .collect();
                    if fresh && !people.is_empty() && people.iter().all(|p| p.id.trim().is_empty())
                    {
                        self.cancel_tracking(
                            actions,
                            "target_id_unavailable",
                            false,
                            now_wall,
                            now_mono,
                        );
                        self.observation_reason = "target_id_unavailable".to_owned();
                        self.push_status(actions, true, now_wall, now_mono);
                        return;
                    }
                    self.target_visible = false;
                    self.push_status(actions, false, now_wall, now_mono);
                    return;
                }
                let obj = exact[0];
                let crop = matched_bgr
                    .as_ref()
                    .and_then(|img| crop_bgr(img, obj.bbox, 10));
                if self.tracker.has_dino_encoder() && crop.is_none() && obj.dino_feature.is_none() {
                    self.target_visible = false;
                    self.push_status(actions, false, now_wall, now_mono);
                    return;
                }
                self.tracker.lock_target_with_context(
                    obj,
                    crop.as_ref(),
                    scene_objects,
                    now_wall,
                    now_mono,
                );
                self.follow_select_pending = false;
                self.follow_select_method = "id".to_owned();
                selected_from_current_frame = true;
            }
        } else if !self.follow_select_method.is_empty()
            && self.tracker.is_lost(now_mono)
            && !self.lost_search.active
        {
            self.cancel_navigation_goal(actions, "visual_servo_target_lost");
            if !self.tracker.has_identity_reference() {
                self.lost_search.reset();
                self.tracker.reset();
                self.tracker.set_description(&self.target_label.clone());
                self.follow_select_pending = true;
                self.follow_select_method.clear();
            }
        }

        if self.target_id.is_none() && self.follow_select_pending && !self.follow_select_running {
            let can_lock_single_no_img = single_person_confirmed
                && self.is_generic_person_target()
                && !self.has_vlm
                && !self.tracker.has_image_selector()
                && !self.tracker.has_dino_encoder();
            if matched_bgr.is_none() && !can_lock_single_no_img {
                self.target_visible = false;
                self.push_status(actions, false, now_wall, now_mono);
                return;
            }
            self.try_select_follow_target(
                actions,
                scene_objects,
                matched_bgr.as_deref(),
                single_person_confirmed,
                now_wall,
                now_mono,
            );
            selected_from_current_frame =
                !self.follow_select_pending && self.tracker.target_selected();
        }

        if self.follow_select_pending
            || self.follow_select_running
            || !self.tracker.target_selected()
        {
            self.target_visible = false;
            self.push_status(actions, false, now_wall, now_mono);
            return;
        }

        self.target_visible = selected_from_current_frame
            || self
                .tracker
                .update(scene_objects, matched_bgr.as_deref(), now_wall, now_mono);

        if self.target_visible {
            self.tick_visible_motion(actions, now_mono);
        } else {
            self.tick_lost_search(actions, now_mono);
        }
        self.push_status(actions, false, now_wall, now_mono);
    }

    fn reset_tracking_state(&mut self) {
        self.tracker.reset();
        self.selection_preview = None;
        self.mode = ServoMode::Idle;
        self.target_label.clear();
        self.target_id = None;
        self.follow_select_pending = false;
        self.reset_follow_episode();
        self.follow_select_method.clear();
        self.follow_reference_crop = None;
        self.target_visible = false;
        self.target_last_seen = 0.0;
        self.goal_policy.clear(false);
    }

    fn cancel_tracking(
        &mut self,
        actions: &mut Vec<FollowAction>,
        reason: &str,
        publish_status: bool,
        now_wall: f64,
        now_mono: f64,
    ) {
        self.intent_generation += 1;
        if let Some(task) = self.tasks.get_mut(&self.follow_task_id) {
            if !task.terminal {
                task.state = "cancelling".to_owned();
                if task.reason.is_empty() {
                    task.reason = reason.to_owned();
                }
            }
        }
        self.reset_tracking_state();
        self.cancel_navigation_goal(actions, reason);
        self.finish_follow_cancel(actions, now_wall, now_mono);
        if publish_status {
            self.push_status(actions, true, now_wall, now_mono);
        }
    }

    fn push_status(
        &mut self,
        actions: &mut Vec<FollowAction>,
        force: bool,
        now_wall: f64,
        now_mono: f64,
    ) {
        if !force && self.last_status_time > 0.0 && now_mono - self.last_status_time < 0.5 {
            return;
        }
        self.last_status_time = now_mono;
        let payload = self.build_status(now_wall, now_mono);
        self.last_follow_available = payload.get("follow_available").and_then(Value::as_bool);
        actions.push(FollowAction::PublishStatus(payload));
    }

    fn runtime_state(&self) -> &'static str {
        if self.mode == ServoMode::Idle {
            return if self.navigation_tasks.is_empty() {
                "idle"
            } else {
                "stopping"
            };
        }
        if matches!(
            self.navigation_state.as_str(),
            "failed" | "rejected" | "unknown"
        ) {
            return "failed";
        }
        if self.mode == ServoMode::Find {
            return if self.target_visible {
                "approaching"
            } else {
                "searching"
            };
        }
        if self
            .tasks
            .get(&self.follow_task_id)
            .is_some_and(|t| t.confirmation_required)
            && self.selection_image_matches()
        {
            return "awaiting_confirmation";
        }
        if self.follow_select_pending
            || self.follow_select_running
            || !self.tracker.target_selected()
        {
            return "selecting";
        }
        if self.lost_search.active {
            return "searching";
        }
        if self.tracker.has_identity_reference() && !self.target_visible {
            return "reacquiring";
        }
        if self.target_visible {
            "following"
        } else {
            "lost"
        }
    }

    fn tracking_reason(&self, now_mono: f64) -> String {
        if self.mode == ServoMode::Idle {
            return String::new();
        }
        let person = self.tracker.status_json();
        if self.last_perception_time <= 0.0
            || now_mono - self.last_perception_time > self.config.lost_timeout_s
        {
            if !self.observation_reason.is_empty() {
                return self.observation_reason.clone();
            }
            return if !person.is_null()
                || self.navigation_reason == "visual_servo_perception_stale"
            {
                "visual_servo_perception_stale"
            } else {
                "waiting_perception"
            }
            .to_owned();
        }
        if self.mode == ServoMode::Find {
            return if self.target_visible {
                ""
            } else {
                "target_not_visible"
            }
            .to_owned();
        }
        if self.follow_select_running {
            return "target_selection_running".to_owned();
        }
        if self.follow_select_method == "unavailable" {
            return "target_selection_unavailable".to_owned();
        }
        if !self.tracker.target_selected() {
            let people: Vec<&Detection3D> = self
                .reviews
                .filter_detections(&self.latest_detections)
                .into_iter()
                .filter(|d| {
                    is_person_label(&d.label)
                        && self.target_id.as_ref().is_none_or(|tid| d.id == *tid)
                })
                .collect();
            if people.is_empty() {
                return "target_not_visible".to_owned();
            }
            if !self.selection_image_matches()
                && (self.tracker.has_dino_encoder()
                    || self.tracker.has_image_selector()
                    || self.has_vlm
                    || (self.target_id.is_none() && people.len() > 1))
            {
                return "waiting_selection_image".to_owned();
            }
            return "selecting_target".to_owned();
        }
        if self.target_visible {
            return String::new();
        }
        if self.verify_flight.is_some() {
            return "identity_verification_running".to_owned();
        }
        let obs_reason = person
            .get("observation_reason")
            .and_then(Value::as_str)
            .unwrap_or("");
        if !obs_reason.is_empty() {
            return obs_reason.to_owned();
        }
        let event = person
            .get("dino_event")
            .and_then(Value::as_str)
            .unwrap_or("");
        if event == "awaiting_identity_verification" && !self.has_vlm {
            return "identity_verification_unavailable".to_owned();
        }
        if !event.is_empty()
            && !matches!(
                event,
                "disabled" | "ready" | "locked" | "matched" | "identity_verified"
            )
        {
            return event.to_owned();
        }
        "target_not_visible".to_owned()
    }

    fn reset_follow_episode(&mut self) {
        self.follow_select_running = false;
        self.clear_identity_verification();
        self.clear_lost_episode();
        self.breadcrumb_trail.clear();
        self.standoff_hysteresis.reset();
        self.last_fresh_pos_mono = 0.0;
        self.lost_search.reset();
    }
}

pub fn cosine_similarity(a: &[f32], b: &[f32]) -> f64 {
    let Some(na) = normalize_vec(a) else {
        return 0.0;
    };
    let Some(nb) = normalize_vec(b) else {
        return 0.0;
    };
    cosine_dot(&na, &nb)
}
