//! Clean Nav2-style atomic 3D recovery (`RotateRecovery`: `BackUp` / sidestep + goal-directed `Spin`)
//! and outer static-blockage timer (`BlockageGate`) for LingTu navigation.
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only).
//! Preserves all physical 3D safety invariants:
//! - Never runs on steep stairs (`on_stair` veto).
//! - Never backs or steps off real cliffs (`escape_clear_supported` / `has_lower_surface_below`).
//! - Never rotates into closing pedestrians (`turn_clear_horizon`).
//! - Never blindly spins 180 deg past `goal_hint` or blocks MPPI's verified `cmd_wz`.

use std::f64::consts::PI;

use crate::control::LtNavTwist;
use crate::nav_gates::ActuatorModel;
use lingtu_nav_geom::scan_grid::{normalize_angle, ScanGridView};

// Quadruped escape directions: lateral sidesteps, forward-obliques, rear-obliques, reverse.
const ESCAPE_ANGLES_DEG: [f64; 8] = [90.0, -90.0, 45.0, -45.0, 135.0, -135.0, 180.0, 0.0];
const DEG_TO_RAD: f64 = PI / 180.0;

pub const LT_RECOVERY_STATUS_IDLE: i32 = 0;
pub const LT_RECOVERY_STATUS_RUNNING: i32 = 1;
pub const LT_RECOVERY_STATUS_DONE: i32 = 2;
pub const LT_RECOVERY_STATUS_BLOCKED: i32 = 3;
pub const LT_RECOVERY_STATUS_TIMEOUT: i32 = 4;

pub const LT_RECOVERY_PHASE_IDLE: i32 = 0;
pub const LT_RECOVERY_PHASE_ESCAPE_TRANSLATE: i32 = 1;
pub const LT_RECOVERY_PHASE_ROTATE: i32 = 2;

pub const LT_RECOVERY_REASON_IDLE: i32 = 0;
pub const LT_RECOVERY_REASON_INVALID_INPUT: i32 = 1;
pub const LT_RECOVERY_REASON_CLOCK_REGRESSION: i32 = 2;
pub const LT_RECOVERY_REASON_ESCAPE_RUNNING: i32 = 3;
pub const LT_RECOVERY_REASON_ROTATE_RUNNING: i32 = 4;
pub const LT_RECOVERY_REASON_ESCAPE_DONE: i32 = 5;
pub const LT_RECOVERY_REASON_ESCAPED_DONE: i32 = 6;
pub const LT_RECOVERY_REASON_ROTATE_DONE: i32 = 7;
pub const LT_RECOVERY_REASON_ESCAPE_TIMEOUT: i32 = 8;
pub const LT_RECOVERY_REASON_ROTATE_TIMEOUT: i32 = 9;
pub const LT_RECOVERY_REASON_SURROUNDED_BLOCKED: i32 = 10;
pub const LT_RECOVERY_REASON_TURN_BLOCKED: i32 = 11;

pub fn recovery_reason_cstr(code: i32) -> &'static [u8] {
    match code {
        LT_RECOVERY_REASON_IDLE => b"idle\0",
        LT_RECOVERY_REASON_INVALID_INPUT => b"recovery_invalid_input\0",
        LT_RECOVERY_REASON_CLOCK_REGRESSION => b"recovery_clock_regression\0",
        LT_RECOVERY_REASON_ESCAPE_RUNNING => b"escape_recovery_running\0",
        LT_RECOVERY_REASON_ROTATE_RUNNING => b"rotate_recovery_running\0",
        LT_RECOVERY_REASON_ESCAPE_DONE => b"escape_recovery_done\0",
        LT_RECOVERY_REASON_ESCAPED_DONE => b"recovery_escaped_done\0",
        LT_RECOVERY_REASON_ROTATE_DONE => b"rotate_recovery_done\0",
        LT_RECOVERY_REASON_ESCAPE_TIMEOUT => b"escape_recovery_timeout\0",
        LT_RECOVERY_REASON_ROTATE_TIMEOUT => b"rotate_recovery_timeout\0",
        LT_RECOVERY_REASON_SURROUNDED_BLOCKED => b"recovery_surrounded_blocked\0",
        LT_RECOVERY_REASON_TURN_BLOCKED => b"recovery_turn_blocked\0",
        _ => b"unknown\0",
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavRecoveryConfig {
    pub rotate_speed: f64,
    pub rotate_angle: f64,
    pub timeout_s: f64,
    pub check_step: f64,
    pub translation_speed: f64,
    pub min_rotate_speed: f64,
    pub escape_distance_m: f64,
    pub early_exit_angle_rad: f64,
    pub escape_timeout_s: f64,
}

impl Default for LtNavRecoveryConfig {
    fn default() -> Self {
        Self {
            rotate_speed: 0.55,
            rotate_angle: 0.5 * PI,
            timeout_s: 8.0,
            check_step: 0.25,
            translation_speed: 0.25,
            min_rotate_speed: 0.35,
            escape_distance_m: 0.35,
            early_exit_angle_rad: 0.45,
            escape_timeout_s: 3.5,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavRecoveryStep {
    pub status: i32,
    pub phase: i32,
    pub reason_code: i32,
    pub _pad: i32,
    pub cmd: LtNavTwist,
}

#[inline]
fn clamp_safe(v: f64, lo: f64, hi: f64) -> f64 {
    if !v.is_finite() || lo >= hi { lo } else { v.clamp(lo, hi) }
}

#[inline]
fn max_finite(v: f64, lo: f64) -> f64 {
    if v.is_finite() && v > lo { v } else { lo }
}

#[inline]
fn recovery_step(status: i32, phase: i32, reason_code: i32, cmd: LtNavTwist) -> LtNavRecoveryStep {
    LtNavRecoveryStep { status, phase, reason_code, _pad: 0, cmd }
}

#[inline]
fn finite_pose(pos: [f64; 3], yaw: f64) -> bool {
    pos[0].is_finite() && pos[1].is_finite() && pos[2].is_finite() && yaw.is_finite()
}

/// Atomic 3D recovery executor:
/// 1. If in-place rotation toward goal/open space is clear -> goal-directed `Spin` (exits early
///    as soon as aligned with goal or clear ahead; never spins 180 deg past the path).
/// 2. Otherwise -> single cliff-safe, obstacle-clear `BackUp` / sidestep (`0.25..0.35 m`), then
///    returns control cleanly to MPPI.
#[derive(Clone, Debug)]
pub struct RotateRecovery {
    config: LtNavRecoveryConfig,
    drive: Option<(ActuatorModel, f64)>,
    escape_speed: f64,
    active: bool,
    phase: i32,
    dir: i32,
    next_dir: i32,
    attempt_count: i32,
    start_time_s: f64,
    last_yaw: f64,
    accumulated_angle: f64,
    target_angle: f64,
    escape_start_pos: [f64; 3],
    escape_world_dx: f64,
    escape_world_dy: f64,
    escape_target_dist_m: f64,
    goal_hint: Option<[f64; 3]>,
}

impl RotateRecovery {
    pub fn new(mut config: LtNavRecoveryConfig) -> Self {
        config.rotate_speed = max_finite(config.rotate_speed, 0.05);
        config.rotate_angle = max_finite(config.rotate_angle, 0.05);
        config.timeout_s = max_finite(config.timeout_s, 0.1);
        config.check_step = max_finite(config.check_step, 0.05);
        config.translation_speed = max_finite(config.translation_speed, 0.0);
        config.min_rotate_speed = clamp_safe(config.min_rotate_speed, 0.0, config.rotate_speed);
        config.escape_distance_m = clamp_safe(config.escape_distance_m, 0.10, 0.48);
        config.early_exit_angle_rad = max_finite(config.early_exit_angle_rad, 0.05);
        config.escape_timeout_s = max_finite(config.escape_timeout_s, 0.1);
        Self {
            config,
            drive: None,
            escape_speed: config.translation_speed,
            active: false,
            phase: LT_RECOVERY_PHASE_IDLE,
            dir: 1,
            next_dir: 1,
            attempt_count: 0,
            start_time_s: 0.0,
            last_yaw: 0.0,
            accumulated_angle: 0.0,
            target_angle: config.rotate_angle,
            escape_start_pos: [0.0; 3],
            escape_world_dx: 0.0,
            escape_world_dy: 0.0,
            escape_target_dist_m: 0.0,
            goal_hint: None,
        }
    }

    pub fn set_drive(&mut self, actuator: &ActuatorModel, max_lateral_mps: f64) {
        self.drive = Some((*actuator, max_lateral_mps.max(0.0)));
    }

    pub fn set_goal_hint(&mut self, goal_xyz: Option<[f64; 3]>) {
        self.goal_hint = goal_xyz.filter(|g| g.iter().all(|v| v.is_finite()));
    }

    pub fn needs_hit_bounds(&self) -> bool {
        self.active
    }

    pub fn reset(&mut self) {
        self.active = false;
        self.phase = LT_RECOVERY_PHASE_IDLE;
        self.start_time_s = 0.0;
        self.last_yaw = 0.0;
        self.accumulated_angle = 0.0;
        self.target_angle = self.config.rotate_angle;
        self.escape_target_dist_m = 0.0;
    }

    pub fn reset_history(&mut self) {
        self.reset();
        self.next_dir = 1;
        self.attempt_count = 0;
        self.goal_hint = None;
    }

    fn finish(&mut self, status: i32, reason_code: i32) -> LtNavRecoveryStep {
        self.attempt_count += 1;
        self.next_dir = -self.next_dir;
        self.reset();
        recovery_step(status, LT_RECOVERY_PHASE_IDLE, reason_code, LtNavTwist::default())
    }

    #[inline]
    fn yaw_speed(&self, max_yaw_rate: f64) -> f64 {
        let cap = if max_yaw_rate.is_finite() && max_yaw_rate > 0.0 {
            self.config.rotate_speed.min(max_yaw_rate)
        } else {
            self.config.rotate_speed
        };
        cap.max(0.15)
    }

    fn yaw_cmd(&self, max_yaw_rate: f64, remaining: f64) -> f64 {
        let cap = self.yaw_speed(max_yaw_rate);
        let floor = match self.drive {
            Some((act, _)) => act.min_turn_rate(cap).max(self.config.min_rotate_speed),
            None => self.config.min_rotate_speed,
        }
        .min(cap);
        let mag = clamp_safe(cap * clamp_safe(remaining / 0.35, 0.25, 1.0), floor, cap);
        (self.dir as f64) * mag
    }

    fn goal_err(&self, pos: [f64; 3], yaw: f64) -> Option<f64> {
        let g = self.goal_hint?;
        let (dx, dy) = (g[0] - pos[0], g[1] - pos[1]);
        (dx.hypot(dy) > 0.10).then(|| normalize_angle(dy.atan2(dx) - yaw))
    }

    fn forward_open(grid: Option<&ScanGridView<'_>>, pos: [f64; 3], yaw: f64, support_height_m: f64) -> bool {
        let Some(g) = grid else { return false };
        let ahead = [pos[0] + 0.50 * yaw.cos(), pos[1] + 0.50 * yaw.sin(), pos[2]];
        if g.has_lower_surface_below(ahead, support_height_m, 0.30) {
            return false;
        }
        g.pose_clear(ahead, yaw)
    }

    fn escape_cmd(&self, yaw: f64, wx: f64, wy: f64) -> LtNavTwist {
        let (s, c) = yaw.sin_cos();
        let (bx, by) = (c * wx + s * wy, c * wy - s * wx);
        let max_vy = self.drive.map_or(self.escape_speed, |(_, mv)| mv);
        let vx = self.escape_speed * bx;
        let vy = (self.escape_speed * by).clamp(-max_vy, max_vy);
        LtNavTwist { vx, vy, wz: 0.0 }
    }

    fn pick_escape_dir(
        &self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        support_height_m: f64,
        unlock_turn: Option<(i32, f64, f64)>,
    ) -> Option<(f64, f64, f64)> {
        let g = grid?;
        let goal_unit = self.goal_hint.and_then(|gh| {
            let (dx, dy) = (gh[0] - pos[0], gh[1] - pos[1]);
            let d = dx.hypot(dy);
            (d > 0.10).then_some((dx / d, dy / d))
        });
        let shift = (self.attempt_count.unsigned_abs() as usize) % ESCAPE_ANGLES_DEG.len();
        let mut best: Option<(f64, f64, f64, f64)> = None;
        for dist in [
            self.config.escape_distance_m,
            self.config.escape_distance_m.min(0.22),
            self.config.escape_distance_m.min(0.14),
        ] {
            for offset in 0..ESCAPE_ANGLES_DEG.len() {
                let deg = ESCAPE_ANGLES_DEG[(offset + shift) % ESCAPE_ANGLES_DEG.len()];
                let ang = yaw + deg * DEG_TO_RAD;
                let (wy, wx) = ang.sin_cos();
                let target = [pos[0] + dist * wx, pos[1] + dist * wy, pos[2]];
                if !g.escape_clear_supported(pos, yaw, target, support_height_m) {
                    continue;
                }
                let goal_dot = goal_unit.map_or(0.0, |(gx, gy)| wx * gx + wy * gy);
                let opens_fwd = if Self::forward_open(grid, target, yaw, support_height_m) {
                    0.55
                } else {
                    0.0
                };
                let unlocks_turn = match unlock_turn {
                    Some((dir, rad, dur))
                        if g.turn_clear_horizon(target, yaw, yaw + (dir as f64) * rad, dur) =>
                    {
                        0.80
                    }
                    _ => 0.0,
                };
                // Prefer steps that unblock the desired turn or open a forward lane, then goal-aligned steps.
                let score =
                    unlocks_turn + opens_fwd + dist + 0.6 * goal_dot + if deg.abs() < 120.0 { 0.15 } else { 0.0 };
                if best.is_none_or(|(bs, _, _, _)| score > bs) {
                    best = Some((score, wx, wy, dist));
                }
            }
        }
        best.map(|(_, wx, wy, d)| (wx, wy, d))
    }

    pub fn step(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        max_yaw_rate: f64,
        now_s: f64,
        max_linear_speed: f64,
    ) -> LtNavRecoveryStep {
        self.step_with_context(grid, pos, yaw, max_yaw_rate, now_s, max_linear_speed, 0.38, false)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step_with_context(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        max_yaw_rate: f64,
        now_s: f64,
        max_linear_speed: f64,
        support_height_m: f64,
        on_stair: bool,
    ) -> LtNavRecoveryStep {
        if !finite_pose(pos, yaw) || !now_s.is_finite() {
            self.reset();
            return recovery_step(
                LT_RECOVERY_STATUS_BLOCKED,
                LT_RECOVERY_PHASE_IDLE,
                LT_RECOVERY_REASON_INVALID_INPUT,
                LtNavTwist::default(),
            );
        }
        if on_stair {
            self.reset();
            return recovery_step(
                LT_RECOVERY_STATUS_BLOCKED,
                LT_RECOVERY_PHASE_IDLE,
                LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
                LtNavTwist::default(),
            );
        }
        let lin_cap = if max_linear_speed.is_finite() { max_linear_speed.max(0.0) } else { 0.0 };
        self.escape_speed = self.config.translation_speed.min(lin_cap);
        let linear_enabled = self.escape_speed > 0.02;
        let step_rad = self.config.check_step.min(0.35);
        let yaw_spd = self.yaw_speed(max_yaw_rate);
        let step_dur = (step_rad / yaw_spd).clamp(0.0, 2.0);

        if !self.active {
            self.start_time_s = now_s;
            self.last_yaw = yaw;
            self.accumulated_angle = 0.0;

            // Choose turn direction toward goal_hint when available, else alternate.
            let goal_err = self.goal_err(pos, yaw);
            let pref = match goal_err {
                Some(e) if e.abs() > 0.20 => if e >= 0.0 { 1 } else { -1 },
                _ => self.next_dir,
            };
            let pref_ok = grid.is_some_and(|g| {
                g.turn_clear_horizon(pos, yaw, yaw + (pref as f64) * step_rad, step_dur)
            });
            let opp_ok = grid.is_some_and(|g| {
                g.turn_clear_horizon(pos, yaw, yaw - (pref as f64) * step_rad, step_dur)
            });
            let pose_ok = grid.is_some_and(|g| g.pose_clear(pos, yaw));

            // If grazing an obstacle or in-place turn is blocked -> atomic BackUp / sidestep first.
            if linear_enabled && (!pose_ok || (!pref_ok && !opp_ok)) {
                if let Some((wx, wy, dist)) = self.pick_escape_dir(
                    grid, pos, yaw, support_height_m, Some((pref, step_rad, step_dur)),
                ) {
                    self.active = true;
                    self.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                    self.escape_start_pos = pos;
                    self.escape_world_dx = wx;
                    self.escape_world_dy = wy;
                    self.escape_target_dist_m = dist;
                    return recovery_step(
                        LT_RECOVERY_STATUS_RUNNING,
                        LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
                        LT_RECOVERY_REASON_ESCAPE_RUNNING,
                        self.escape_cmd(yaw, wx, wy),
                    );
                }
            }

            // If already facing the corridor/doorway, sidestep/escape into an open lane first
            // instead of spinning +-90 deg away from the doorway; fall back to spin every 3rd try.
            if let Some(e) = goal_err {
                let fwd_open = Self::forward_open(grid, pos, yaw, support_height_m);
                if e.abs() <= 0.60 && (fwd_open || self.attempt_count % 3 != 2) {
                    if linear_enabled {
                        if let Some((wx, wy, dist)) = self.pick_escape_dir(grid, pos, yaw, support_height_m, None) {
                            self.active = true;
                            self.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                            self.escape_start_pos = pos;
                            self.escape_world_dx = wx;
                            self.escape_world_dy = wy;
                            self.escape_target_dist_m = dist;
                            return recovery_step(
                                LT_RECOVERY_STATUS_RUNNING,
                                LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
                                LT_RECOVERY_REASON_ESCAPE_RUNNING,
                                self.escape_cmd(yaw, wx, wy),
                            );
                        }
                    }
                    if fwd_open && self.attempt_count == 0 {
                        return self.finish(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ROTATE_DONE);
                    }
                }
            }

            // Start goal-directed Spin (never spin further than needed to align with goal!).
            if !pref_ok && !opp_ok {
                return self.finish(LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_REASON_SURROUNDED_BLOCKED);
            }
            self.dir = if pref_ok { pref } else { -pref };
            self.target_angle = match goal_err {
                Some(e) if (e * (self.dir as f64)) > 0.0 => e.abs().clamp(0.35, PI),
                _ => self.config.rotate_angle,
            };
            self.active = true;
            self.phase = LT_RECOVERY_PHASE_ROTATE;
            let wz = self.yaw_cmd(max_yaw_rate, self.target_angle);
            return recovery_step(
                LT_RECOVERY_STATUS_RUNNING,
                LT_RECOVERY_PHASE_ROTATE,
                LT_RECOVERY_REASON_ROTATE_RUNNING,
                LtNavTwist { vx: 0.0, vy: 0.0, wz },
            );
        }

        if now_s < self.start_time_s {
            return self.finish(LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_REASON_CLOCK_REGRESSION);
        }

        if self.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE {
            let moved = (pos[0] - self.escape_start_pos[0]) * self.escape_world_dx
                + (pos[1] - self.escape_start_pos[1]) * self.escape_world_dy;
            if moved >= self.escape_target_dist_m {
                return self.finish(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
            }
            if now_s - self.start_time_s >= self.config.escape_timeout_s {
                return if moved >= 0.10 {
                    self.finish(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE)
                } else {
                    self.finish(LT_RECOVERY_STATUS_TIMEOUT, LT_RECOVERY_REASON_ESCAPE_TIMEOUT)
                };
            }
            let rem = (self.escape_target_dist_m - moved.max(0.0)).clamp(0.05, 0.48);
            let check_pos = [
                pos[0] + rem * self.escape_world_dx,
                pos[1] + rem * self.escape_world_dy,
                pos[2],
            ];
            let clear = grid.is_some_and(|g| {
                g.escape_clear_supported(pos, yaw, check_pos, support_height_m)
            });
            if !clear {
                return if moved >= 0.10 {
                    self.finish(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE)
                } else {
                    self.finish(LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_REASON_SURROUNDED_BLOCKED)
                };
            }
            return recovery_step(
                LT_RECOVERY_STATUS_RUNNING,
                LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
                LT_RECOVERY_REASON_ESCAPE_RUNNING,
                self.escape_cmd(yaw, self.escape_world_dx, self.escape_world_dy),
            );
        }

        // Phase: goal-directed Spin.
        let delta = normalize_angle(yaw - self.last_yaw);
        self.last_yaw = yaw;
        self.accumulated_angle += (self.dir as f64) * delta;
        let remaining = self.target_angle - self.accumulated_angle;
        if remaining <= 0.05 {
            return self.finish(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ROTATE_DONE);
        }
        // Exit immediately once aligned with goal and forward space is clear (never overshoot past goal!).
        if let Some(e) = self.goal_err(pos, yaw) {
            if e.abs() <= 0.35 && Self::forward_open(grid, pos, yaw, support_height_m) {
                return self.finish(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ROTATE_DONE);
            }
        } else if self.accumulated_angle >= self.config.early_exit_angle_rad
            && Self::forward_open(grid, pos, yaw, support_height_m)
        {
            return self.finish(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ROTATE_DONE);
        }
        if now_s - self.start_time_s >= self.config.timeout_s {
            return self.finish(LT_RECOVERY_STATUS_TIMEOUT, LT_RECOVERY_REASON_ROTATE_TIMEOUT);
        }
        let check_rad = step_rad.min(remaining).max(0.05);
        let check_dur = (remaining / yaw_spd).clamp(0.0, 2.0);
        let next_clear = grid.is_some_and(|g| {
            g.turn_clear_horizon(pos, yaw, yaw + (self.dir as f64) * check_rad, check_dur)
        });
        if !next_clear {
            // If a wall blocks mid-spin on a narrow landing, step clear of the wall to unlock
            // the turn instead of aborting and oscillating +-8 deg between spin attempts.
            if linear_enabled {
                if let Some((wx, wy, dist)) = self.pick_escape_dir(
                    grid, pos, yaw, support_height_m, Some((self.dir, check_rad, check_dur)),
                ) {
                    self.start_time_s = now_s;
                    self.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                    self.escape_start_pos = pos;
                    self.escape_world_dx = wx;
                    self.escape_world_dy = wy;
                    self.escape_target_dist_m = dist;
                    return recovery_step(
                        LT_RECOVERY_STATUS_RUNNING,
                        LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
                        LT_RECOVERY_REASON_ESCAPE_RUNNING,
                        self.escape_cmd(yaw, wx, wy),
                    );
                }
            }
            return self.finish(LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_REASON_TURN_BLOCKED);
        }
        let wz = self.yaw_cmd(max_yaw_rate, remaining);
        recovery_step(
            LT_RECOVERY_STATUS_RUNNING,
            LT_RECOVERY_PHASE_ROTATE,
            LT_RECOVERY_REASON_ROTATE_RUNNING,
            LtNavTwist { vx: 0.0, vy: 0.0, wz },
        )
    }
}

// ============================================================================
// BlockageGate (slim outer static-blockage timer; zero redundant pure-yaw sweep veto)
// ============================================================================

pub const LT_LOCAL_PLAN_STATUS_OK: i32 = 0;
pub const LT_LOCAL_PLAN_STATUS_READY: i32 = 0;
pub const LT_LOCAL_PLAN_STATUS_BLOCKED: i32 = 1;
pub const LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP: i32 = 2;

pub const LT_BLOCKAGE_ACTION_CONTINUE: i32 = 0;
pub const LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP: i32 = 1;
pub const LT_BLOCKAGE_ACTION_REPLAN_LOCATED: i32 = 2;
pub const LT_BLOCKAGE_ACTION_REPLAN_STUCK: i32 = 3;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavBlockageGateInput {
    pub timestamp_s: f64,
    pub local_block_replan_timeout_s: f64,
    pub recovery_check_step: f64,
    pub heading_error_threshold: f64,
    pub direction_error: f64,
    pub heading_error_rad: f64,
    pub robot_pos: [f64; 3],
    pub robot_yaw: f64,
    pub cmd_vx: f64,
    pub cmd_vy: f64,
    pub cmd_wz: f64,
    pub body_vx: f64,
    pub body_vy: f64,
    pub voxel_resolution: f64,
    pub prediction_count: u64,
    pub plan_status: i32,
    pub body_velocity_valid: u8,
    pub plan_ready: u8,
    pub local_plan_failed: u8,
    pub near_field_stop: u8,
    pub has_stair_override: u8,
    pub execution_frozen: u8,
    pub _pad: [u8; 6],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtNavBlockageGateOutput {
    pub action: i32,
    pub effective_near_field_stop: u8,
    pub align_turn_blocked: u8,
    pub has_blocked_span: u8,
    pub _pad: u8,
    pub cmd_wz: f64,
    pub blocked_center: [f64; 3],
    pub blocked_radius_m: f64,
}

#[derive(Clone, Debug)]
pub struct BlockageGate {
    blocked_accum_s: f64,
    last_tick_s: f64,
    was_blocked: bool,
    dynamic_pause_since_s: f64,
}

impl Default for BlockageGate {
    fn default() -> Self {
        Self {
            blocked_accum_s: 0.0,
            last_tick_s: -1.0,
            was_blocked: false,
            dynamic_pause_since_s: -1.0,
        }
    }
}

impl BlockageGate {
    pub fn reset(&mut self) {
        self.last_tick_s = -1.0;
        self.clear_blocked_timer();
    }

    pub fn clear_blocked_timer(&mut self) {
        self.blocked_accum_s = 0.0;
        self.was_blocked = false;
        self.dynamic_pause_since_s = -1.0;
    }

    pub fn step(
        &mut self,
        input: &LtNavBlockageGateInput,
        _turn_grid: Option<&ScanGridView<'_>>,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, plan_grid, route_xyz, false)
    }

    pub fn step_turn_blocked_with_grid(
        &mut self,
        input: &LtNavBlockageGateInput,
        pred_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, pred_grid, route_xyz, true)
    }

    fn step_inner(
        &mut self,
        input: &LtNavBlockageGateInput,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
        force_turn_blocked: bool,
    ) -> LtNavBlockageGateOutput {
        let mut out = LtNavBlockageGateOutput {
            action: if force_turn_blocked {
                LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP
            } else {
                LT_BLOCKAGE_ACTION_CONTINUE
            },
            effective_near_field_stop: u8::from(input.near_field_stop != 0 || force_turn_blocked),
            align_turn_blocked: u8::from(force_turn_blocked),
            has_blocked_span: 0,
            _pad: 0,
            cmd_wz: if force_turn_blocked { 0.0 } else { input.cmd_wz },
            blocked_center: [0.0; 3],
            blocked_radius_m: 0.0,
        };

        let ts = input.timestamp_s;
        if ts.is_finite() && self.last_tick_s >= 0.0 && ts < self.last_tick_s {
            self.clear_blocked_timer();
            self.last_tick_s = ts;
        }
        let raw_dt = if ts.is_finite() && self.last_tick_s >= 0.0 {
            (ts - self.last_tick_s).max(0.0)
        } else {
            0.0
        };

        const DYNAMIC_PAUSE_MAX_S: f64 = 4.0;
        let dynamic_pause_active = if input.prediction_count > 0 {
            if ts.is_finite() {
                if self.dynamic_pause_since_s < 0.0 || ts < self.dynamic_pause_since_s {
                    self.dynamic_pause_since_s = ts;
                }
                (ts - self.dynamic_pause_since_s) < DYNAMIC_PAUSE_MAX_S
            } else {
                true
            }
        } else {
            self.dynamic_pause_since_s = -1.0;
            false
        };

        if dynamic_pause_active {
            self.was_blocked = false;
        } else if input.plan_ready != 0 && !force_turn_blocked {
            self.was_blocked = false;
            self.blocked_accum_s = (self.blocked_accum_s - 0.5 * raw_dt.clamp(0.0, 2.0)).max(0.0);
        } else if input.local_plan_failed != 0 || force_turn_blocked {
            let dt = if self.was_blocked { raw_dt.clamp(0.0, 2.0) } else { raw_dt.clamp(0.0, 0.02) };
            self.blocked_accum_s += dt;
            self.was_blocked = true;
            let timeout_s = input.local_block_replan_timeout_s;
            if timeout_s > 0.0 && self.blocked_accum_s >= timeout_s {
                if !force_turn_blocked && input.has_stair_override == 0 {
                    if let Some(pg) = plan_grid {
                        if let Some((center, radius)) = pg.blocked_reference_span(
                            input.robot_pos,
                            route_xyz,
                            input.voxel_resolution,
                        ) {
                            self.clear_blocked_timer();
                            if ts.is_finite() {
                                self.last_tick_s = ts;
                            }
                            out.action = LT_BLOCKAGE_ACTION_REPLAN_LOCATED;
                            out.has_blocked_span = 1;
                            out.blocked_center = center;
                            out.blocked_radius_m = radius;
                            return out;
                        }
                    }
                }
                let stair_unstick = input.has_stair_override != 0
                    && self.blocked_accum_s >= (timeout_s * 2.5).max(3.5);
                if (input.has_stair_override == 0 || stair_unstick)
                    && (input.plan_status == LT_LOCAL_PLAN_STATUS_BLOCKED
                        || input.plan_status == LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
                        || force_turn_blocked)
                {
                    self.clear_blocked_timer();
                    if ts.is_finite() {
                        self.last_tick_s = ts;
                    }
                    out.action = LT_BLOCKAGE_ACTION_REPLAN_STUCK;
                    return out;
                }
            }
        } else {
            self.was_blocked = false;
        }

        if ts.is_finite() {
            self.last_tick_s = ts;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};

    fn make_grid(
        inflated: &[u8],
        measured: &[u8],
        sx: i32,
        sy: i32,
        sz: i32,
        res: f64,
        pos: [f64; 3],
        preds: Vec<LtScanPrediction>,
    ) -> ScanGrid {
        let cfg = LtScanGridConfig {
            valid: 1, check_obstacle: 1, collision_valid: 1, allow_boundary_departure: 1,
            configured_resolution: res, cylinder_offset: 0.17, cylinder_radius: 0.30,
            clearance_below: 0.05, clearance_above: 0.35, heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.0, heading_sweep_padding: 0.0,
            robot_yaw: 0.0, robot_pos: pos, prediction_age_s: 0.0, prediction_horizon_s: 2.0,
            size_x: sx, size_y: sy, size_z: sz, resolution: res,
            aabb_min: [-2.0, -2.0, -0.5],
            aabb_max: [-2.0 + sx as f64 * res, -2.0 + sy as f64 * res, -0.5 + sz as f64 * res],
            grid_from_planning_translation: [0.0; 3], grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0, grid_from_planning_sin: 0.0,
            inflated_bits: inflated.as_ptr(), inflated_bytes: inflated.len(),
            measured_bits: measured.as_ptr(), measured_bytes: measured.len(),
            body_headings: std::ptr::null(), body_headings_count: 0,
            no_go_boxes: std::ptr::null(), no_go_count: 0,
            predictions: std::ptr::null(), prediction_count: 0,
        };
        ScanGrid::from_parts(&cfg, Vec::new(), preds)
    }

    #[test]
    fn stair_context_blocks_rotate_recovery() {
        let (sx, sy, sz) = (40, 40, 20);
        let zeros = vec![0u8; (sx * sy * sz) as usize / 8 + 1];
        let g = make_grid(&zeros, &zeros, sx, sy, sz, 0.10, [0.0, 0.0, 0.4], Vec::new());
        let v = g.view(ScanBitmaps { inflated: &zeros, measured: &zeros });
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let st = rec.step_with_context(Some(&v), [0.0, 0.0, 0.4], 0.0, 1.0, 1.0, 0.25, 0.38, true);
        assert_eq!(st.status, LT_RECOVERY_STATUS_BLOCKED);
        assert_eq!(st.reason_code, LT_RECOVERY_REASON_SURROUNDED_BLOCKED);
    }

    #[test]
    fn goal_directed_spin_stops_at_goal_heading() {
        let (sx, sy, sz) = (40, 40, 20);
        let zeros = vec![0u8; (sx * sy * sz) as usize / 8 + 1];
        let g = make_grid(&zeros, &zeros, sx, sy, sz, 0.10, [0.0, 0.0, 0.4], Vec::new());
        let v = g.view(ScanBitmaps { inflated: &zeros, measured: &zeros });
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        // Goal at -90 deg; robot starts at -45 deg -> must turn CW (-1) and exit near -90 deg, NOT spin 180 deg away.
        rec.set_goal_hint(Some([0.0, -3.0, 0.4]));
        let s0 = rec.step(Some(&v), [0.0, 0.0, 0.4], -0.78, 1.0, 1.0, 0.25);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert!(s0.cmd.wz < 0.0, "must rotate CW toward goal (-90 deg), got {}", s0.cmd.wz);
        let s1 = rec.step(Some(&v), [0.0, 0.0, 0.4], -1.45, 1.0, 2.0, 0.25);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_DONE);
    }

    #[test]
    fn turn_horizon_detects_closing_actor() {
        let (sx, sy, sz) = (40, 40, 20);
        let zeros = vec![0u8; (sx * sy * sz) as usize / 8 + 1];
        let closing = vec![LtScanPrediction {
            start_x: 0.45, start_y: 0.0, end_x: 0.0, end_y: 0.0,
            radius: 0.35, min_z: 0.0, max_z: 1.5,
        }];
        let g = make_grid(&zeros, &zeros, sx, sy, sz, 0.10, [0.0, 0.0, 0.4], closing);
        let v = g.view(ScanBitmaps { inflated: &zeros, measured: &zeros });
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let st = rec.step(Some(&v), [0.0, 0.0, 0.4], 0.0, 1.0, 1.0, 0.0);
        assert_eq!(st.status, LT_RECOVERY_STATUS_BLOCKED);
    }

    #[test]
    fn closed_loop_rear_cliff_veto() {
        let (sx, sy, sz) = (40, 40, 20);
        let bytes = (sx * sy * sz) as usize / 8 + 1;
        let zeros = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], ix: i32, iy: i32, iz: i32| {
            let lin = (iz * sy * sx + iy * sx + ix) as usize;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        // Floor at z = 0.0 (iz = 5) for x >= -0.1 (ix >= 19), cliff drop to z = -0.45 (iz = 0) behind x < -0.1.
        for iy in 5..35 {
            for ix in 19..35 {
                set_bit(&mut meas, ix, iy, 5);
            }
            for ix in 5..19 {
                set_bit(&mut meas, ix, iy, 0);
            }
        }
        let g = make_grid(&zeros, &meas, sx, sy, sz, 0.10, [0.0, 0.0, 0.4], Vec::new());
        let v = g.view(ScanBitmaps { inflated: &zeros, measured: &meas });
        assert!(v.has_lower_surface_below([-0.35, 0.0, 0.4], 0.4, 0.25));
        assert!(!v.escape_clear_supported([0.0, 0.0, 0.4], 0.0, [-0.35, 0.0, 0.4], 0.4));
    }

    // When 0.35 m and 0.22 m escapes and in-place turns are blocked by narrow jambs,
    // a clear 0.14 m escape step succeeds instead of reporting SURROUNDED_BLOCKED.
    #[test]
    fn short_escape_step_succeeds() {
        use lingtu_nav_geom::scan_grid::BodyProfile3d;
        let (sx, sy, sz) = (80, 80, 32);
        let res = 0.05;
        let bytes = (sx * sy * sz) as usize / 8 + 1;
        let zeros = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], ix: i32, iy: i32, iz: i32| {
            let lin = (iz * sy * sx + iy * sx + ix) as usize;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        // Flat support floor at z = 0.025 (iz = 10 for aabb_min.z = -0.5, res = 0.05).
        for iy in 4..76 {
            for ix in 4..76 {
                set_bit(&mut sup, ix, iy, 10);
            }
        }
        // Default BodyProfile3d: half_length <= 0.52 m, half_width <= 0.31 m.
        // Side walls at y = +-0.375 (iy=32, 47) clear yaw=0 but block +-0.25 rad turns
        // (corner swings to y=0.42) and lateral escapes; rear wall at x = -0.575 (ix=28)
        // blocks reverse; front wall at x = +0.725 (ix=54) blocks +0.22 m/+0.35 m while
        // leaving +0.14 m clear (front at +0.66 < +0.70).
        for iz in 14..26 {
            for iy in 28..52 {
                set_bit(&mut obs, 28, iy, iz);
                set_bit(&mut obs, 54, iy, iz);
            }
            for ix in 28..=54 {
                set_bit(&mut obs, ix, 32, iz);
                set_bit(&mut obs, ix, 47, iz);
            }
        }
        let profile = BodyProfile3d::default();
        let pos = [0.0, 0.0, 0.025 + profile.support_height_m];
        let g = make_grid(&zeros, &zeros, sx, sy, sz, res, pos, Vec::new())
            .with_body_profile(profile);
        let v = g
            .view(ScanBitmaps { inflated: &zeros, measured: &zeros })
            .with_surface_layers(&sup, &obs, &zeros);
        assert!(
            !v.escape_clear_supported(pos, 0.0, [0.22, 0.0, pos[2]], profile.support_height_m),
            "0.22 m escape must be blocked by front jamb"
        );
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let st = rec.step_with_context(
            Some(&v),
            pos,
            0.0,
            1.0,
            1.0,
            0.25,
            profile.support_height_m,
            false,
        );
        assert_eq!(st.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(st.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(st.cmd.vx > 0.0, "expected +x 0.14 m escape, got {:?}", st.cmd);
    }

    // Off-center in front of a doorway jamb while facing the goal: sidestep into the open
    // doorway instead of spinning +-90 deg away from it.
    #[test]
    fn facing_doorway_sidesteps_to_open() {
        let (sx, sy, sz) = (40, 40, 20);
        let bytes = (sx * sy * sz) as usize / 8 + 1;
        let mut inf = vec![0u8; bytes];
        let zeros = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], ix: i32, iy: i32, iz: i32| {
            let lin = (iz * sy * sx + iy * sx + ix) as usize;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        // Doorway wall at x = 0.50 (ix = 25) blocking y <= +0.10 (iy <= 21), open for y >= +0.20 (iy >= 22).
        for iz in 5..15 {
            for iy in 0..=21 {
                set_bit(&mut inf, 25, iy, iz);
            }
        }
        let pos = [0.0, 0.0, 0.4];
        let g = make_grid(&inf, &zeros, sx, sy, sz, 0.10, pos, Vec::new());
        let v = g.view(ScanBitmaps { inflated: &inf, measured: &zeros });
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([3.0, 0.0, 0.4]));
        let st = rec.step(Some(&v), pos, 0.0, 1.0, 1.0, 0.25);
        assert_eq!(st.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(st.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(st.cmd.vy > 0.05, "expected +y sidestep into open doorway, got {:?}", st.cmd);
    }

    // Mid-spin wall contact on a narrow landing transitions cleanly into escape translation
    // to step off the wall and unlock the turn rather than aborting with TURN_BLOCKED.
    #[test]
    fn mid_spin_wall_escapes_turn() {
        use lingtu_nav_geom::scan_grid::BodyProfile3d;
        let (sx, sy, sz) = (80, 80, 32);
        let res = 0.05;
        let bytes = (sx * sy * sz) as usize / 8 + 1;
        let zeros = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let set_bit = |buf: &mut [u8], ix: i32, iy: i32, iz: i32| {
            let lin = (iz * sy * sx + iy * sx + ix) as usize;
            buf[lin >> 3] |= 1u8 << (lin & 7);
        };
        for iy in 4..76 {
            for ix in 4..76 {
                set_bit(&mut sup, ix, iy, 10);
            }
        }
        // Wall at y = +0.525 m (iy = 50): clear at yaw = 0 and initial +0.35 rad CCW check,
        // then blocks further CCW spin once yaw reaches +0.40 rad (front corner swings to y = 0.50 m).
        for iz in 14..26 {
            for ix in 16..64 {
                set_bit(&mut obs, ix, 50, iz);
            }
        }
        let profile = BodyProfile3d::default();
        let pos = [0.0, 0.0, 0.025 + profile.support_height_m];
        let g = make_grid(&zeros, &zeros, sx, sy, sz, res, pos, Vec::new())
            .with_body_profile(profile);
        let v = g
            .view(ScanBitmaps { inflated: &zeros, measured: &zeros })
            .with_surface_layers(&sup, &obs, &zeros);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([-2.0, 2.0, pos[2]]));
        let s0 = rec.step_with_context(Some(&v), pos, 0.0, 1.0, 1.0, 0.25, profile.support_height_m, false);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ROTATE);
        let s1 = rec.step_with_context(Some(&v), pos, 0.40, 1.0, 1.6, 0.25, profile.support_height_m, false);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(
            s1.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
            "mid-spin wall block must step away from wall to unlock turn, got {s1:?}"
        );
        assert!(s1.cmd.vy < -0.02, "expected -y step off +y wall, got {:?}", s1.cmd);
    }
}
