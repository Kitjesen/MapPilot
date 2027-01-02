//! Follow goal rate/deadband policy and bounded in-place lost-target search.

use std::f64::consts::PI;

#[inline]
pub fn wrap_angle(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

#[derive(Debug, Clone)]
pub struct FollowGoalPolicy {
    pub goal_interval_s: f64,
    pub deadband_m: f64,
    pub yaw_deadband_rad: f64,
    pub last_position: Option<[f64; 3]>,
    pub last_yaw: Option<f64>,
    pub last_time: f64,
}

impl FollowGoalPolicy {
    pub fn new(goal_interval_s: f64, deadband_m: f64, yaw_deadband_rad: f64) -> Self {
        Self {
            goal_interval_s,
            deadband_m,
            yaw_deadband_rad,
            last_position: None,
            last_yaw: None,
            last_time: 0.0,
        }
    }

    /// Compute map-frame standoff point keeping `distance` metres behind `target`.
    pub fn standoff_position(
        robot_pose: [f64; 3],
        robot_ground_z: f64,
        target: [f64; 3],
        distance: f64,
    ) -> [f64; 3] {
        let [rx, ry, _] = robot_pose;
        let dx = target[0] - rx;
        let dy = target[1] - ry;
        let target_distance = dx.hypot(dy);
        if target_distance <= distance || target_distance < 1e-6 {
            return [rx, ry, robot_ground_z];
        }
        let travel = target_distance - distance;
        [
            rx + dx / target_distance * travel,
            ry + dy / target_distance * travel,
            robot_ground_z,
        ]
    }

    pub fn resolve_yaw(robot_pose: [f64; 3], position: [f64; 3], yaw: Option<f64>) -> f64 {
        match yaw {
            Some(y) => y,
            None => (position[1] - robot_pose[1]).atan2(position[0] - robot_pose[0]),
        }
    }

    pub fn should_publish(&self, position: [f64; 3], yaw: f64, now_mono: f64) -> bool {
        if self.last_time > 0.0 && now_mono - self.last_time < self.goal_interval_s {
            return false;
        }
        if let Some(last) = self.last_position {
            let moved = (position[0] - last[0]).hypot(position[1] - last[1]);
            let yaw_delta = match self.last_yaw {
                Some(ly) => wrap_angle(yaw - ly).abs(),
                None => f64::INFINITY,
            };
            if moved < self.deadband_m && yaw_delta < self.yaw_deadband_rad {
                return false;
            }
        }
        true
    }

    pub fn record_published(&mut self, position: [f64; 3], yaw: f64, now_mono: f64) {
        self.last_position = Some(position);
        self.last_yaw = Some(yaw);
        self.last_time = now_mono;
    }

    pub fn clear(&mut self, keep_rate_limit: bool) {
        self.last_position = None;
        self.last_yaw = None;
        if !keep_rate_limit {
            self.last_time = 0.0;
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SearchAction {
    None,
    Pause,
    Exhausted,
    Rotate(f64),
}

#[derive(Debug, Clone)]
pub struct LostTargetSearch {
    pub enabled: bool,
    pub timeout_s: f64,
    pub step_rad: f64,
    pub max_angle_rad: f64,
    pub step_dwell_s: f64,
    pub yaw_tolerance_rad: f64,
    pub active: bool,
    pub paused: bool,
    pub completed: bool,
    pub started_at: f64,
    pub step_started_at: f64,
    pub step: i64,
    pub anchor_yaw: f64,
    pub goal_yaw: Option<f64>,
    pub last_bearing_rad: Option<f64>,
    pub exit_sign: i32,
}

impl LostTargetSearch {
    pub fn new(
        enabled: bool,
        timeout_s: f64,
        step_rad: f64,
        max_angle_rad: f64,
        step_dwell_s: f64,
        yaw_tolerance_rad: f64,
    ) -> Self {
        Self {
            enabled,
            timeout_s: timeout_s.max(0.0),
            step_rad,
            max_angle_rad: max_angle_rad.max(0.0),
            step_dwell_s,
            yaw_tolerance_rad,
            active: false,
            paused: false,
            completed: false,
            started_at: 0.0,
            step_started_at: 0.0,
            step: 0,
            anchor_yaw: 0.0,
            goal_yaw: None,
            last_bearing_rad: None,
            exit_sign: 1,
        }
    }

    pub fn clear_search(&mut self) {
        self.active = false;
        self.paused = false;
        self.completed = false;
        self.started_at = 0.0;
        self.step_started_at = 0.0;
        self.step = 0;
        self.anchor_yaw = 0.0;
        self.goal_yaw = None;
    }

    pub fn reset(&mut self) {
        self.clear_search();
        self.last_bearing_rad = None;
        self.exit_sign = 1;
    }

    pub fn record_visible(
        &mut self,
        robot_pose: [f64; 3],
        person_position: Option<[f64; 3]>,
        velocity: Option<[f64; 2]>,
        bbox: Option<[f64; 4]>,
        image_width: Option<f64>,
    ) {
        self.clear_search();
        let Some(pos) = person_position else {
            return;
        };
        let [rx, ry, ryaw] = robot_pose;
        let bearing = (pos[1] - ry).atan2(pos[0] - rx);
        self.last_bearing_rad = Some(bearing);

        if let Some([vx, vy]) = velocity {
            let lateral_v = -ryaw.sin() * vx + ryaw.cos() * vy;
            if lateral_v.abs() >= 0.15 {
                self.exit_sign = if lateral_v > 0.0 { 1 } else { -1 };
                return;
            }
        }

        if let (Some(b), Some(w)) = (bbox, image_width) {
            if w > 1.0 {
                let center_x = 0.5 * (b[0] + b[2]);
                if center_x < 0.45 * w {
                    self.exit_sign = 1;
                    return;
                }
                if center_x > 0.55 * w {
                    self.exit_sign = -1;
                    return;
                }
            }
        }

        let rel = wrap_angle(bearing - ryaw);
        if rel.abs() > 0.05 {
            self.exit_sign = if rel > 0.0 { 1 } else { -1 };
        }
    }

    pub fn tick(
        &mut self,
        now_mono: f64,
        robot_pose: [f64; 3],
        motion_ready: bool,
        has_active_goal: bool,
        paused: bool,
    ) -> SearchAction {
        let Some(last_bearing) = self.last_bearing_rad else {
            return SearchAction::None;
        };
        if !self.enabled
            || self.completed
            || self.timeout_s <= 0.0
            || self.max_angle_rad <= 0.0
            || !motion_ready
        {
            return SearchAction::None;
        }

        if paused {
            if self.active {
                self.active = false;
                self.paused = true;
                self.goal_yaw = None;
                return SearchAction::Pause;
            }
            return SearchAction::None;
        }

        if !self.active {
            if has_active_goal {
                return SearchAction::None;
            }
            self.active = true;
            if self.paused {
                // Resume mid-sweep preserving step, anchor_yaw, and episode started_at.
                self.paused = false;
                self.step_started_at = now_mono;
                self.goal_yaw = None;
            } else {
                self.started_at = now_mono;
                self.step_started_at = now_mono;
                self.anchor_yaw = robot_pose[2];
                self.goal_yaw = None;
                let bearing_err = wrap_angle(last_bearing - robot_pose[2]).abs();
                self.step = if bearing_err > 15.0 * PI / 180.0 { 0 } else { 1 };
            }
        }

        if now_mono - self.started_at >= self.timeout_s {
            self.active = false;
            self.paused = false;
            self.completed = true;
            return SearchAction::Exhausted;
        }

        let ryaw = robot_pose[2];
        if let Some(goal_yaw) = self.goal_yaw {
            let yaw_err = wrap_angle(goal_yaw - ryaw).abs();
            let step_elapsed = now_mono - self.step_started_at;
            if yaw_err <= self.yaw_tolerance_rad || step_elapsed >= self.step_dwell_s {
                if self.step == 0 {
                    // Anchor subsequent sweep steps from last_bearing rather than snapping back.
                    self.anchor_yaw = last_bearing;
                }
                self.step += 1;
                self.step_started_at = now_mono;
                self.goal_yaw = None;
            }
        }

        let target_yaw = if self.step == 0 {
            last_bearing
        } else {
            let offset = (self.step as f64) * self.step_rad;
            if offset > self.max_angle_rad + 1e-6 {
                self.active = false;
                self.paused = false;
                self.completed = true;
                return SearchAction::Exhausted;
            }
            wrap_angle(self.anchor_yaw + (self.exit_sign as f64) * offset)
        };

        if self.goal_yaw.is_none() {
            SearchAction::Rotate(target_yaw)
        } else {
            SearchAction::None
        }
    }

    pub fn record_goal_sent(&mut self, target_yaw: f64, now_mono: f64) {
        self.goal_yaw = Some(target_yaw);
        self.step_started_at = now_mono;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StandoffState {
    Advance,
    Hold,
}

impl StandoffState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Advance => "advance",
            Self::Hold => "hold",
        }
    }
}

/// Dual-threshold standoff hysteresis (local design adapting fixed-rate opennav_docking@9d7819a).
#[derive(Debug, Clone)]
pub struct StandoffHysteresis {
    resume_margin_m: f64,
    state: StandoffState,
}

impl StandoffHysteresis {
    pub fn new(resume_margin_m: f64) -> Self {
        Self {
            resume_margin_m: if resume_margin_m.is_finite() {
                resume_margin_m.max(0.0)
            } else {
                0.25
            },
            state: StandoffState::Advance,
        }
    }

    pub fn state(&self) -> StandoffState {
        self.state
    }

    pub fn reset(&mut self) {
        self.state = StandoffState::Advance;
    }

    /// Update state using actual XY robot-to-person distance; returns `(state, entered_hold)`.
    pub fn update(
        &mut self,
        robot_xy: [f64; 2],
        target_xy: [f64; 2],
        follow_distance: f64,
    ) -> (StandoffState, bool) {
        let dist = (target_xy[0] - robot_xy[0]).hypot(target_xy[1] - robot_xy[1]);
        if !dist.is_finite() {
            return (self.state, false);
        }
        let prev = self.state;
        if dist <= follow_distance {
            self.state = StandoffState::Hold;
        } else if dist >= follow_distance + self.resume_margin_m {
            self.state = StandoffState::Advance;
        }
        (self.state, prev != StandoffState::Hold && self.state == StandoffState::Hold)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TrailGoal {
    Waypoint([f64; 3]),
    TooShort,
    CrossFloorBlocked,
}

/// Arc-length breadcrumb path for corner-following without corner-cutting.
#[derive(Debug, Clone, Default)]
pub struct BreadcrumbTrail {
    points: Vec<([f64; 3], f64)>,
    cursor: usize,
    last_ts: f64,
    anchor_z: Option<f64>,
}

impl BreadcrumbTrail {
    pub const MAX_POINTS: usize = 32;
    pub const MAX_AGE_S: f64 = 8.0;
    pub const MIN_STEP_M: f64 = 0.20;
    pub const MAX_GAP_S: f64 = 0.5;
    pub const REACH_RADIUS_M: f64 = 0.25;
    pub const MIN_Z_OFFSET_M: f64 = -0.8;
    pub const MAX_Z_OFFSET_M: f64 = 2.2;
    pub const MAX_ANCHOR_Z_STEP_M: f64 = 1.2;
    pub const MAX_CHORD_DEV_M: f64 = 0.15;

    pub(crate) fn is_z_safe(&self, pt: [f64; 3], robot_ground_z: f64) -> bool {
        let dz = pt[2] - robot_ground_z;
        let anchor_jump = self
            .anchor_z
            .is_some_and(|az| (pt[2] - az).abs() > Self::MAX_ANCHOR_Z_STEP_M);
        (Self::MIN_Z_OFFSET_M..=Self::MAX_Z_OFFSET_M).contains(&dz) && !anchor_jump
    }

    pub fn clear(&mut self) {
        self.points.clear();
        self.cursor = 0;
        self.last_ts = 0.0;
        self.anchor_z = None;
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    pub fn push(&mut self, pos: [f64; 3], now_mono: f64) {
        if !pos.iter().all(|v| v.is_finite()) || !now_mono.is_finite() || now_mono <= 0.0 {
            return;
        }
        if self.last_ts > 0.0 && (now_mono - self.last_ts > Self::MAX_GAP_S || now_mono < self.last_ts) {
            self.clear();
        }
        while let Some(&(_, ts)) = self.points.first() {
            if now_mono - ts <= Self::MAX_AGE_S {
                break;
            }
            if self.cursor == 0 {
                // Dropping an unconsumed corner would risk cutting a straight chord; reset trail instead.
                self.clear();
                break;
            }
            self.points.remove(0);
            self.cursor -= 1;
        }
        let far_enough = self
            .points
            .last()
            .is_none_or(|&(lp, _)| (pos[0] - lp[0]).hypot(pos[1] - lp[1]) >= Self::MIN_STEP_M);
        if far_enough {
            if self.points.len() >= Self::MAX_POINTS {
                if self.cursor == 0 {
                    self.clear();
                } else {
                    self.points.remove(0);
                    self.cursor -= 1;
                }
            }
            if self.anchor_z.is_none() {
                self.anchor_z = Some(pos[2]);
            }
            self.points.push((pos, now_mono));
        }
        self.last_ts = now_mono;
    }

    pub fn next_goal(
        &mut self,
        robot_pose: [f64; 3],
        robot_ground_z: f64,
        follow_distance: f64,
    ) -> TrailGoal {
        let mut accum = 0.0_f64;
        let mut cutoff = None;
        for (i, segment) in self.points.windows(2).enumerate().rev() {
            let p0 = segment[0].0;
            let p1 = segment[1].0;
            let seg_len = (p1[0] - p0[0]).hypot(p1[1] - p0[1]);
            if accum + seg_len >= follow_distance {
                let need = (follow_distance - accum).max(0.0);
                let alpha = if seg_len > 1e-9 {
                    ((seg_len - need) / seg_len).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let point = [
                    p0[0] + alpha * (p1[0] - p0[0]),
                    p0[1] + alpha * (p1[1] - p0[1]),
                    p0[2] + alpha * (p1[2] - p0[2]),
                ];
                cutoff = Some((i, point));
                break;
            }
            accum += seg_len;
        }
        let Some((cutoff_seg_idx, cutoff_pt)) = cutoff else {
            return match self.points.last() {
                Some(&(point, _)) if !self.is_z_safe(point, robot_ground_z) => TrailGoal::CrossFloorBlocked,
                _ => TrailGoal::TooShort,
            };
        };

        while self.cursor <= cutoff_seg_idx {
            let wp = self.points[self.cursor].0;
            let near =
                (wp[0] - robot_pose[0]).hypot(wp[1] - robot_pose[1]) <= Self::REACH_RADIUS_M;
            let passed = self.cursor + 1 < self.points.len() && {
                let next = self.points[self.cursor + 1].0;
                let out_dot = (robot_pose[0] - wp[0]) * (next[0] - wp[0])
                    + (robot_pose[1] - wp[1]) * (next[1] - wp[1]);
                // Require crossing the incoming half-plane too so lateral offsets never cut corners.
                let in_ok = self.cursor == 0 || {
                    let prev = self.points[self.cursor - 1].0;
                    (robot_pose[0] - wp[0]) * (wp[0] - prev[0])
                        + (robot_pose[1] - wp[1]) * (wp[1] - prev[1])
                        >= 0.0
                };
                out_dot > 0.0 && in_ok
            };
            if near || passed {
                self.cursor += 1;
            } else {
                break;
            }
        }

        if self.cursor > cutoff_seg_idx {
            if !self.is_z_safe(cutoff_pt, robot_ground_z) {
                return TrailGoal::CrossFloorBlocked;
            }
            return TrailGoal::Waypoint([cutoff_pt[0], cutoff_pt[1], robot_ground_z]);
        }

        let mut target = self.points[self.cursor].0;
        if !self.is_z_safe(target, robot_ground_z) {
            return TrailGoal::CrossFloorBlocked;
        }

        // Advance lookahead along the trail as far as chord deviation <= MAX_CHORD_DEV_M without cutting corners.
        let a = [robot_pose[0], robot_pose[1]];
        let candidates = ((self.cursor + 1)..=cutoff_seg_idx)
            .map(|idx| (self.points[idx].0, idx))
            .chain(std::iter::once((cutoff_pt, cutoff_seg_idx + 1)));

        for (cand, inter_end) in candidates {
            if !self.is_z_safe(cand, robot_ground_z) {
                break;
            }
            let dx = cand[0] - a[0];
            let dy = cand[1] - a[1];
            let len = dx.hypot(dy);
            if len <= 1e-6 {
                continue;
            }
            let valid = self.points[self.cursor..inter_end].iter().all(|&(p, _)| {
                let px = p[0] - a[0];
                let py = p[1] - a[1];
                let proj = (px * dx + py * dy) / len;
                let perp = (px * dy - py * dx).abs() / len;
                (-Self::MAX_CHORD_DEV_M..=len + Self::MAX_CHORD_DEV_M).contains(&proj)
                    && perp <= Self::MAX_CHORD_DEV_M
            });
            if valid {
                target = cand;
            } else {
                break;
            }
        }

        TrailGoal::Waypoint([target[0], target[1], robot_ground_z])
    }
}
