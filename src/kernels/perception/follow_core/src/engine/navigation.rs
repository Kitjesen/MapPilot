use super::{FollowEngine, ServoMode};
use crate::motion::{wrap_angle, FollowGoalPolicy, SearchAction, StandoffState, TrailGoal};
use crate::tasks::ChildNavTask;
use crate::types::{FollowAction, GoalAdmissionUpdate, NavGoalUpdate, NavStateUpdate};
use serde_json::json;
use uuid::Uuid;

impl FollowEngine {
    pub fn on_navigation_state(
        &mut self,
        update: &NavStateUpdate,
        now_wall: f64,
        now_mono: f64,
    ) -> Vec<FollowAction> {
        let estop = is_estop_state(update);
        self.estop_active = estop;
        if estop {
            self.cancel_for_estop("estop", now_wall, now_mono).1
        } else {
            Vec::new()
        }
    }

    pub fn on_goal_admission(
        &mut self,
        status: &GoalAdmissionUpdate,
        now_wall: f64,
        now_mono: f64,
    ) -> Vec<FollowAction> {
        if status.action != "visual_servo" && status.action != "visual_servo_stop" {
            return Vec::new();
        }
        if !self.navigation_tasks.contains(&status.task_id) {
            return Vec::new();
        }
        let mut actions = Vec::new();
        if status.action == "visual_servo_stop" {
            if let Some(task) = self.tasks.get_mut(&self.follow_task_id) {
                if let Some(child) = task.children.get_mut(&status.task_id) {
                    child.cancel_state = Some(
                        if status.accepted {
                            "requested"
                        } else {
                            "unknown"
                        }
                        .to_owned(),
                    );
                    child.cancel_reason = Some(status.reason.clone());
                }
            }
            if self.navigation_task_id.as_deref() == Some(status.task_id.as_str()) {
                self.navigation_state = if status.accepted {
                    "cancel_requested"
                } else {
                    "unknown"
                }
                .to_owned();
                self.navigation_reason = status.reason.clone();
            }
            self.push_status(&mut actions, true, now_wall, now_mono);
            return actions;
        }

        if self.goal_requests.get(&status.task_id).map(String::as_str)
            != Some(status.request_id.as_str())
        {
            return Vec::new();
        }
        if let Some(task) = self.tasks.get(&self.follow_task_id) {
            if task
                .children
                .get(&status.task_id)
                .is_some_and(|c| c.native_status.is_some())
            {
                return Vec::new();
            }
        }
        let state = if !status.state.is_empty() {
            status.state.to_ascii_lowercase()
        } else if status.accepted {
            "accepted".to_owned()
        } else {
            "rejected".to_owned()
        };
        let unconfirmed = status.admission_unconfirmed || state == "unknown";
        if let Some(task) = self.tasks.get_mut(&self.follow_task_id) {
            if let Some(child) = task.children.get_mut(&status.task_id) {
                child.state = state.clone();
                child.reason = status.reason.clone();
                child.accepted = Some(status.accepted);
                child.terminal = !status.accepted && !unconfirmed;
            }
        }
        if !status.accepted && !unconfirmed {
            self.navigation_tasks.remove(&status.task_id);
            self.goal_requests.remove(&status.task_id);
            self.tasks.trim_child_history(&self.follow_task_id);
        }
        if self.navigation_task_id.as_deref() == Some(status.task_id.as_str()) {
            self.navigation_state = state;
            self.navigation_reason = status.reason.clone();
            if !status.accepted {
                self.goal_published = false;
                self.goal_policy.clear(true);
            }
        }
        if !status.accepted && is_estop_reason(&status.reason) {
            let reason = if status.reason.is_empty() {
                "estop".to_owned()
            } else {
                status.reason.clone()
            };
            let (_, estop_actions) = self.cancel_for_estop(&reason, now_wall, now_mono);
            return estop_actions;
        }
        if status.accepted && self.mode == ServoMode::Idle {
            actions.push(FollowAction::CancelGoals {
                task_ids: vec![status.task_id.clone()],
                reason: "visual_servo_stop".to_owned(),
                product_session_id: self.config.product_session_id.clone(),
            });
        }
        self.finish_follow_cancel(&mut actions, now_wall, now_mono);
        self.push_status(&mut actions, true, now_wall, now_mono);
        actions
    }

    pub fn on_navigation_goal_status(
        &mut self,
        status: &NavGoalUpdate,
        now_wall: f64,
        now_mono: f64,
    ) -> Vec<FollowAction> {
        if !self.navigation_tasks.contains(&status.task_id) {
            return Vec::new();
        }
        let state = status.state_name.to_ascii_lowercase();
        let mut actions = Vec::new();
        if let Some(task) = self.tasks.get_mut(&self.follow_task_id) {
            if let Some(child) = task.children.get_mut(&status.task_id) {
                child.state = state.clone();
                child.reason = status.reason.clone();
                child.terminal = status.terminal;
                child.native_status = Some(json!({
                    "state": state,
                    "reason": status.reason,
                    "terminal": status.terminal,
                    "ts": status.ts,
                    "request_id": status.request_id,
                }));
            }
        }
        if self.navigation_task_id.as_deref() == Some(status.task_id.as_str()) {
            self.navigation_state = state.clone();
            self.navigation_reason = status.reason.clone();
            if status.terminal {
                self.navigation_task_id = None;
                self.goal_published = false;
                if state != "reached" {
                    self.goal_policy.clear(state == "failed");
                }
            }
        }
        if status.terminal {
            self.navigation_tasks.remove(&status.task_id);
            self.goal_requests.remove(&status.task_id);
            self.tasks.trim_child_history(&self.follow_task_id);
        }
        if status.terminal && is_estop_reason(&status.reason) {
            let reason = if status.reason.is_empty() {
                "estop".to_owned()
            } else {
                status.reason.clone()
            };
            let (_, estop_actions) = self.cancel_for_estop(&reason, now_wall, now_mono);
            return estop_actions;
        }
        self.finish_follow_cancel(&mut actions, now_wall, now_mono);
        self.push_status(&mut actions, true, now_wall, now_mono);
        actions
    }

    pub(super) fn tick_find(
        &mut self,
        actions: &mut Vec<FollowAction>,
        now_wall: f64,
        now_mono: f64,
    ) {
        let lower = self.target_label.to_ascii_lowercase();
        let target = self
            .latest_detections
            .iter()
            .filter(|d| {
                !d.label.is_empty() && {
                    let dl = d.label.to_ascii_lowercase();
                    dl.contains(&lower) || lower.contains(&dl)
                }
            })
            .max_by(|a, b| a.confidence.total_cmp(&b.confidence))
            .cloned();

        let Some(det) = target else {
            self.target_visible = false;
            if (self.goal_published || !self.navigation_tasks.is_empty())
                && self.navigation_state != "cancel_requested"
            {
                if !self.motion_observation_ready
                    && self.last_fresh_pos_mono > 0.0
                    && now_mono - self.last_fresh_pos_mono >= self.config.missing_grace_s
                {
                    self.cancel_navigation_goal(actions, "visual_servo_position_stale");
                } else if self.target_last_seen > 0.0
                    && now_mono - self.target_last_seen > self.config.lost_timeout_s
                {
                    self.cancel_navigation_goal(actions, "visual_servo_target_lost");
                }
            }
            self.push_status(actions, false, now_wall, now_mono);
            return;
        };

        self.target_visible = true;
        self.target_last_seen = now_mono;
        let fresh_pos = det
            .position
            .filter(|p| self.motion_observation_ready && p.iter().all(|v| v.is_finite()));
        let Some(pos) = fresh_pos else {
            if self.last_fresh_pos_mono > 0.0
                && now_mono - self.last_fresh_pos_mono >= self.config.missing_grace_s
                && (self.goal_published || !self.navigation_tasks.is_empty())
                && self.navigation_state != "cancel_requested"
            {
                self.cancel_navigation_goal(actions, "visual_servo_position_stale");
            }
            self.push_status(actions, false, now_wall, now_mono);
            return;
        };
        self.last_fresh_pos_mono = now_mono;
        let dist = (pos[0] - self.robot_pose[0]).hypot(pos[1] - self.robot_pose[1]);
        if dist <= self.config.target_distance {
            self.cancel_tracking(actions, "visual_servo_stop", true, now_wall, now_mono);
            return;
        }
        let standoff = FollowGoalPolicy::standoff_position(
            self.robot_pose,
            self.robot_ground_z,
            pos,
            self.config.target_distance,
        );
        self.publish_goal_from_3d(actions, standoff, None, now_mono);
        self.push_status(actions, false, now_wall, now_mono);
    }

    pub(super) fn tick_lost_search(&mut self, actions: &mut Vec<FollowAction>, now_mono: f64) {
        self.start_identity_verification(actions, now_mono);
        if self.tracker.pending_identity_meta().is_none() && self.verify_flight.is_some() {
            self.clear_identity_verification();
        }
        let last_seen = self.tracker.last_seen_mono();
        let search_start = if last_seen > 0.0 {
            last_seen + self.config.missing_grace_s
        } else {
            now_mono
        };
        if now_mono < search_start {
            return;
        }
        self.breadcrumb_trail.clear();
        self.standoff_hysteresis.reset();
        let deadline = *self
            .lost_episode_deadline
            .get_or_insert(search_start + self.config.lost_search_timeout_s);
        if now_mono >= deadline {
            if !self.lost_search.completed {
                self.lost_search.active = false;
                self.lost_search.completed = true;
                self.cancel_navigation_goal(actions, "visual_servo_search_exhausted");
            }
            return;
        }

        let live_verify = self
            .verify_flight
            .as_ref()
            .filter(|f| now_mono < f.deadline_mono);
        if let Some(flight) = live_verify {
            if !self.lost_episode_pause_used {
                self.lost_episode_pause_used = true;
                self.lost_episode_pause_until =
                    Some((now_mono + self.config.vlm_verify_timeout_s).min(flight.deadline_mono));
            }
        }
        let pause = live_verify.is_some()
            && self
                .lost_episode_pause_until
                .is_some_and(|until| now_mono < until);
        let has_goal = self.goal_published || !self.navigation_tasks.is_empty();
        let was_active = self.lost_search.active;
        if !was_active && has_goal {
            if self.navigation_state != "cancel_requested" {
                self.cancel_navigation_goal(actions, "visual_servo_target_lost");
            }
            return;
        }
        match self.lost_search.tick(
            now_mono,
            self.robot_pose,
            self.motion_observation_ready,
            has_goal,
            pause,
        ) {
            SearchAction::Pause => {
                self.cancel_navigation_goal(actions, "visual_servo_search_paused")
            }
            SearchAction::Exhausted => {
                self.cancel_navigation_goal(actions, "visual_servo_search_exhausted")
            }
            SearchAction::Rotate(yaw) => {
                let goal = [self.robot_pose[0], self.robot_pose[1], self.robot_ground_z];
                if self.publish_goal_from_3d(actions, goal, Some(yaw), now_mono) {
                    self.lost_search.record_goal_sent(yaw, now_mono);
                }
            }
            SearchAction::None => {}
        }
    }

    pub(super) fn tick_visible_motion(&mut self, actions: &mut Vec<FollowAction>, now_mono: f64) {
        if self.verify_flight.is_some() {
            self.clear_identity_verification();
        }
        self.clear_lost_episode();
        if self.target_id.is_some() {
            if let Some(tid) = self.tracker.current_obj_id().filter(|s| !s.is_empty()) {
                self.target_id = Some(tid.to_owned());
            }
        }

        let person_pos = self.tracker.get_person_position(now_mono);
        let vel = self.tracker.current_velocity();
        let img_w = self.latest_bgr.as_ref().map(|i| i.width as f64);
        self.lost_search.record_visible(
            self.robot_pose,
            person_pos,
            vel,
            self.tracker.current_bbox(),
            img_w,
        );

        let fresh_pos = person_pos.filter(|p| {
            self.motion_observation_ready
                && self.robot_ground_z.is_finite()
                && self.tracker.current_frame_has_position()
                && p.iter().all(|v| v.is_finite())
        });
        let Some(pp) = fresh_pos else {
            if self.last_fresh_pos_mono > 0.0
                && now_mono - self.last_fresh_pos_mono >= self.config.missing_grace_s
                && (self.goal_published || !self.navigation_tasks.is_empty())
                && self.navigation_state != "cancel_requested"
            {
                self.cancel_navigation_goal(actions, "visual_servo_position_stale");
            }
            return;
        };
        self.last_fresh_pos_mono = now_mono;
        self.breadcrumb_trail.push(pp, now_mono);
        let (standoff_state, _) = self.standoff_hysteresis.update(
            [self.robot_pose[0], self.robot_pose[1]],
            [pp[0], pp[1]],
            self.config.follow_distance,
        );
        let dx = pp[0] - self.robot_pose[0];
        let dy = pp[1] - self.robot_pose[1];
        let face_yaw = if dx.hypot(dy) > 1e-3 {
            dy.atan2(dx)
        } else {
            self.robot_pose[2]
        };
        if standoff_state == StandoffState::Hold {
            let active_distant_goal = (self.goal_published || !self.navigation_tasks.is_empty())
                && self.goal_policy.last_position.is_some_and(|lp| {
                    (lp[0] - self.robot_pose[0]).hypot(lp[1] - self.robot_pose[1])
                        > self.config.goal_deadband_m
                });
            if active_distant_goal {
                if self.navigation_state != "cancel_requested" {
                    self.cancel_navigation_goal(actions, "visual_servo_standoff_hold");
                }
            } else if !self.goal_published && self.navigation_tasks.is_empty() {
                let target_yaw = wrap_angle(face_yaw);
                if wrap_angle(target_yaw - self.robot_pose[2]).abs()
                    >= self.config.goal_yaw_deadband_rad
                {
                    self.publish_goal_from_3d(
                        actions,
                        [self.robot_pose[0], self.robot_pose[1], self.robot_ground_z],
                        Some(target_yaw),
                        now_mono,
                    );
                }
            }
        } else {
            match self.breadcrumb_trail.next_goal(
                self.robot_pose,
                self.robot_ground_z,
                self.config.follow_distance,
            ) {
                TrailGoal::Waypoint(wp) => {
                    let wp_yaw = FollowGoalPolicy::resolve_yaw(self.robot_pose, wp, Some(face_yaw));
                    self.publish_goal_from_3d(actions, wp, Some(wp_yaw), now_mono);
                }
                TrailGoal::TooShort if self.breadcrumb_trail.is_z_safe(pp, self.robot_ground_z) => {
                    if let Some(wp) =
                        self.tracker
                            .get_follow_waypoint(self.robot_pose, now_mono, 0.3)
                    {
                        if wp[0].is_finite() && wp[1].is_finite() {
                            self.publish_goal_from_3d(
                                actions,
                                [wp[0], wp[1], self.robot_ground_z],
                                Some(face_yaw),
                                now_mono,
                            );
                        }
                    }
                }
                TrailGoal::TooShort | TrailGoal::CrossFloorBlocked => {}
            }
        }
    }

    pub(super) fn clear_lost_episode(&mut self) {
        self.lost_episode_deadline = None;
        self.lost_episode_pause_used = false;
        self.lost_episode_pause_until = None;
    }

    pub(super) fn cancel_navigation_goal(&mut self, actions: &mut Vec<FollowAction>, reason: &str) {
        if !self.goal_published && self.navigation_tasks.is_empty() {
            return;
        }
        let mut task_ids: Vec<String> = self.navigation_tasks.iter().cloned().collect();
        task_ids.sort();
        self.goal_published = false;
        if !self.navigation_tasks.is_empty() {
            self.navigation_state = "cancel_requested".to_owned();
            self.navigation_reason = reason.to_owned();
        }
        self.goal_policy.clear(false);
        if !task_ids.is_empty() {
            actions.push(FollowAction::CancelGoals {
                task_ids,
                reason: reason.to_owned(),
                product_session_id: self.config.product_session_id.clone(),
            });
        }
    }

    pub(super) fn finish_follow_cancel(
        &mut self,
        actions: &mut Vec<FollowAction>,
        now_wall: f64,
        now_mono: f64,
    ) {
        let can_finish = self
            .tasks
            .get(&self.follow_task_id)
            .is_some_and(|t| t.state == "cancelling")
            && self.navigation_tasks.is_empty();
        if !can_finish {
            return;
        }
        let details = self.build_status(now_wall, now_mono);
        let reason = self
            .tasks
            .get(&self.follow_task_id)
            .map(|t| t.reason.clone())
            .unwrap_or_default();
        if self
            .tasks
            .finish_cancel(&self.follow_task_id, details, now_wall)
        {
            let terminated_id = std::mem::take(&mut self.follow_task_id);
            actions.push(FollowAction::TaskTerminated {
                follow_task_id: terminated_id,
                reason,
            });
        }
    }

    fn publish_goal_from_3d(
        &mut self,
        actions: &mut Vec<FollowAction>,
        pos: [f64; 3],
        yaw: Option<f64>,
        now_mono: f64,
    ) -> bool {
        if self.estop_active {
            return false;
        }
        if let Some(t) = self.tasks.get(&self.follow_task_id) {
            if !t.terminal && t.confirmation_required {
                return false;
            }
        }
        if !self.navigation_tasks.is_empty()
            && (self.navigation_state == "unknown" || self.navigation_state == "cancel_requested")
        {
            return false;
        }
        let resolved_yaw = wrap_angle(FollowGoalPolicy::resolve_yaw(self.robot_pose, pos, yaw));
        if !self.goal_policy.should_publish(pos, resolved_yaw, now_mono) {
            return false;
        }
        self.goal_policy
            .record_published(pos, resolved_yaw, now_mono);
        self.goal_published = true;
        let task_id = Uuid::new_v4().simple().to_string();
        let request_id = Uuid::new_v4().simple().to_string();
        self.goal_requests
            .insert(task_id.clone(), request_id.clone());
        self.navigation_tasks.insert(task_id.clone());
        self.navigation_task_id = Some(task_id.clone());
        self.navigation_state = "submitting".to_owned();
        self.navigation_reason.clear();

        if self
            .tasks
            .get(&self.follow_task_id)
            .is_some_and(|t| !t.terminal)
        {
            self.tasks.add_child(
                &self.follow_task_id.clone(),
                task_id.clone(),
                ChildNavTask {
                    request_id: request_id.clone(),
                    state: "submitting".to_owned(),
                    terminal: false,
                    accepted: None,
                    reason: String::new(),
                    cancel_state: None,
                    cancel_reason: None,
                    native_status: None,
                },
            );
        }

        actions.push(FollowAction::PublishGoal {
            x: pos[0],
            y: pos[1],
            z: pos[2],
            yaw: resolved_yaw,
            task_id,
            request_id,
            product_session_id: self.config.product_session_id.clone(),
        });
        true
    }
}

#[inline]
fn is_estop_reason(reason: &str) -> bool {
    let text = reason.trim().to_ascii_lowercase();
    matches!(
        text.as_str(),
        "estop" | "estop_active" | "estop_latched" | "safety_stop"
    ) || text.starts_with("estop_")
}

#[inline]
fn is_estop_state(update: &NavStateUpdate) -> bool {
    update.authority.trim().eq_ignore_ascii_case("estop") || is_estop_reason(&update.hold_reason)
}
