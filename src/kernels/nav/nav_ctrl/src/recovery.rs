//! Deterministic two-phase 3D recovery executor (`RotateRecovery`) and
//! pure-yaw/static-blockage gate (`BlockageGate`) for LingTu navigation.
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only) operating directly on
//! [`ScanGridView`] without repeated FFI grid allocations.

use std::f64::consts::PI;

use crate::control::LtNavTwist;
use lingtu_nav_geom::scan_grid::{normalize_angle, ScanGridView};

// Prefer lateral sidestep and forward-diagonal over blind reverse for quadrupeds.
const ESCAPE_ANGLES_DEG: [f64; 8] = [90.0, -90.0, 45.0, -45.0, 150.0, -150.0, 0.0, 180.0];
const DEG_TO_RAD: f64 = PI / 180.0;
const SURROUNDED_DWELL_S: f64 = 0.80;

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
    pub min_translation_speed: f64,
    pub min_rotate_speed: f64,
    pub escape_distance_m: f64,
    pub early_exit_angle_rad: f64,
    pub escape_timeout_s: f64,
}

impl Default for LtNavRecoveryConfig {
    fn default() -> Self {
        Self {
            rotate_speed: 0.5,
            rotate_angle: PI,
            timeout_s: 10.0,
            check_step: 0.25,
            translation_speed: 0.25,
            min_translation_speed: 0.18,
            min_rotate_speed: 0.35,
            escape_distance_m: 0.35,
            early_exit_angle_rad: 0.60,
            escape_timeout_s: 4.0,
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
    if !v.is_finite() {
        return lo;
    }
    if lo >= hi {
        return lo;
    }
    v.clamp(lo, hi)
}

#[inline]
fn max_finite(v: f64, lo: f64) -> f64 {
    if v.is_finite() && v > lo {
        v
    } else {
        lo
    }
}

#[inline]
fn wrap_angle(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

#[inline]
fn finite_pose(pos: [f64; 3], yaw: f64) -> bool {
    pos[0].is_finite() && pos[1].is_finite() && pos[2].is_finite() && yaw.is_finite()
}

fn yaw_rate_command(config: &LtNavRecoveryConfig, max_yaw_rate: f64, remaining: f64, dir: i32) -> f64 {
    let speed_cap = if max_yaw_rate.is_finite() && max_yaw_rate > 0.0 {
        config.rotate_speed.min(max_yaw_rate)
    } else {
        config.rotate_speed
    };
    let floor_speed = speed_cap.min(config.min_rotate_speed);
    let slow_scale = clamp_safe(remaining / 0.35, 0.25, 1.0);
    let mag = clamp_safe(speed_cap * slow_scale, floor_speed, speed_cap);
    (dir as f64) * mag
}

struct EscapeCandidate {
    dir_index: usize,
    world_dx: f64,
    world_dy: f64,
    distance_m: f64,
}

#[derive(Clone, Debug)]
pub struct RotateRecovery {
    config: LtNavRecoveryConfig,
    active: bool,
    phase: i32,
    flipped: bool,
    moved_or_rotated: bool,
    turn_open_at_escape_start: bool,
    bilateral_slot_escape: bool,
    dir: i32,
    next_dir: i32,
    attempt_count: i32,
    escape_shift: i32,
    last_attempt_pos: Option<[f64; 3]>,
    start_time_s: f64,
    phase_start_time_s: f64,
    last_yaw: f64,
    accumulated_angle: f64,
    escape_start_pos: [f64; 3],
    escape_world_dx: f64,
    escape_world_dy: f64,
    escape_target_dist_m: f64,
    escape_leg_moved_m: f64,
    prior_escape_moved_m: f64,
    last_dir_reset_moved_m: f64,
    first_escape_dir: Option<[f64; 2]>,
    tried_escape_dirs: [bool; 8],
    last_escape_dir_idx: Option<usize>,
    goal_hint: Option<[f64; 3]>,
}

impl RotateRecovery {
    pub fn new(mut config: LtNavRecoveryConfig) -> Self {
        config.rotate_speed = max_finite(config.rotate_speed, 0.05);
        config.rotate_angle = max_finite(config.rotate_angle, 0.05);
        config.timeout_s = max_finite(config.timeout_s, 0.1);
        config.check_step = max_finite(config.check_step, 0.05);
        config.translation_speed = max_finite(config.translation_speed, 0.0);
        config.min_translation_speed =
            clamp_safe(config.min_translation_speed, 0.0, config.translation_speed);
        config.min_rotate_speed = clamp_safe(config.min_rotate_speed, 0.0, config.rotate_speed);
        // Keep single-step probe within Grid::boundary_departure_free's 0.5 m ceiling.
        config.escape_distance_m = clamp_safe(config.escape_distance_m, 0.10, 0.48);
        config.early_exit_angle_rad = max_finite(config.early_exit_angle_rad, 0.05);
        config.escape_timeout_s = max_finite(config.escape_timeout_s, 0.1);

        Self {
            config,
            active: false,
            phase: LT_RECOVERY_PHASE_IDLE,
            flipped: false,
            moved_or_rotated: false,
            turn_open_at_escape_start: false,
            bilateral_slot_escape: false,
            dir: 1,
            next_dir: 1,
            attempt_count: 0,
            escape_shift: 0,
            last_attempt_pos: None,
            start_time_s: 0.0,
            phase_start_time_s: 0.0,
            last_yaw: 0.0,
            accumulated_angle: 0.0,
            escape_start_pos: [0.0; 3],
            escape_world_dx: 0.0,
            escape_world_dy: 0.0,
            escape_target_dist_m: 0.0,
            escape_leg_moved_m: 0.0,
            prior_escape_moved_m: 0.0,
            last_dir_reset_moved_m: 0.0,
            first_escape_dir: None,
            tried_escape_dirs: [false; 8],
            last_escape_dir_idx: None,
            goal_hint: None,
        }
    }

    pub fn set_goal_hint(&mut self, goal_xyz: Option<[f64; 3]>) {
        self.goal_hint = goal_xyz.filter(|g| g.iter().all(|v| v.is_finite()));
    }

    pub fn active(&self) -> bool {
        self.active
    }

    pub fn phase(&self) -> i32 {
        self.phase
    }

    pub fn reset(&mut self) {
        self.active = false;
        self.phase = LT_RECOVERY_PHASE_IDLE;
        self.flipped = false;
        self.moved_or_rotated = false;
        self.turn_open_at_escape_start = false;
        self.bilateral_slot_escape = false;
        self.start_time_s = 0.0;
        self.phase_start_time_s = 0.0;
        self.last_yaw = 0.0;
        self.accumulated_angle = 0.0;
        self.escape_start_pos = [0.0; 3];
        self.escape_world_dx = 0.0;
        self.escape_world_dy = 0.0;
        self.escape_target_dist_m = 0.0;
        self.escape_leg_moved_m = 0.0;
        self.prior_escape_moved_m = 0.0;
        self.last_dir_reset_moved_m = 0.0;
        self.first_escape_dir = None;
        self.tried_escape_dirs = [false; 8];
    }

    pub fn reset_history(&mut self) {
        self.reset();
        self.next_dir = 1;
        self.attempt_count = 0;
        self.escape_shift = 0;
        self.last_attempt_pos = None;
        self.last_escape_dir_idx = None;
        self.goal_hint = None;
    }

    fn finish_attempt(&mut self, status: i32, reason_code: i32) -> LtNavRecoveryStep {
        self.attempt_count += 1;
        // Advance escape_shift even after a full escape leg so retries explore new headings.
        self.escape_shift = (self.escape_shift + 1) % (ESCAPE_ANGLES_DEG.len() as i32);
        self.reset();
        LtNavRecoveryStep {
            status,
            phase: LT_RECOVERY_PHASE_IDLE,
            reason_code,
            _pad: 0,
            cmd: LtNavTwist::default(),
        }
    }

    fn total_escape_moved(&self, pos: [f64; 3]) -> f64 {
        if self.phase != LT_RECOVERY_PHASE_ESCAPE_TRANSLATE {
            return self.prior_escape_moved_m;
        }
        let dx = pos[0] - self.escape_start_pos[0];
        let dy = pos[1] - self.escape_start_pos[1];
        self.prior_escape_moved_m + self.escape_leg_moved_m.max(dx.hypot(dy))
    }

    #[inline]
    fn grid_turn_clear(grid: Option<&ScanGridView<'_>>, pos: [f64; 3], yaw: f64, target_yaw: f64) -> bool {
        grid.is_some_and(|g| g.turn_clear(pos, yaw, target_yaw))
    }

    #[inline]
    fn grid_pose_clear(grid: Option<&ScanGridView<'_>>, pos: [f64; 3], yaw: f64) -> bool {
        grid.is_some_and(|g| g.pose_clear(pos, yaw))
    }

    #[inline]
    fn grid_escape_clear(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        target: [f64; 3],
    ) -> bool {
        grid.is_some_and(|g| g.escape_clear(pos, yaw, target))
    }

    fn turn_direction_open(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        target_yaw: f64,
    ) -> bool {
        if !Self::grid_turn_clear(grid, pos, yaw, target_yaw) {
            return false;
        }
        let exit_probe = [
            pos[0] + 0.35 * target_yaw.cos(),
            pos[1] + 0.35 * target_yaw.sin(),
            pos[2],
        ];
        Self::grid_escape_clear(grid, pos, target_yaw, exit_probe)
    }

    fn any_turn_open(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        turn_probe: f64,
    ) -> bool {
        Self::turn_direction_open(grid, pos, yaw, yaw + turn_probe)
            || Self::turn_direction_open(grid, pos, yaw, yaw - turn_probe)
    }

    fn begin_escape_leg(&mut self, cand: EscapeCandidate, pos: [f64; 3], turn_open: bool) {
        self.active = true;
        self.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
        self.turn_open_at_escape_start = turn_open;
        self.escape_start_pos = pos;
        self.escape_world_dx = cand.world_dx;
        self.escape_world_dy = cand.world_dy;
        self.escape_target_dist_m = cand.distance_m;
        self.escape_leg_moved_m = 0.0;
        self.tried_escape_dirs[cand.dir_index] = true;
        self.last_escape_dir_idx = Some(cand.dir_index);
    }

    fn select_next_after_progress(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        turn_probe: f64,
        total_moved: f64,
    ) -> Option<EscapeCandidate> {
        self.prior_escape_moved_m = total_moved;
        self.escape_leg_moved_m = 0.0;
        if let Some(cand) = self.select_escape_direction(grid, pos, yaw, false, turn_probe) {
            return Some(cand);
        }
        if total_moved - self.last_dir_reset_moved_m >= 0.30 {
            self.tried_escape_dirs = [false; 8];
            if let Some(last) = self.last_escape_dir_idx {
                self.tried_escape_dirs[last] = true;
            }
            self.last_dir_reset_moved_m = total_moved;
            return self.select_escape_direction(grid, pos, yaw, false, turn_probe);
        }
        None
    }

    fn in_bilateral_slot(grid: Option<&ScanGridView<'_>>, pos: [f64; 3], yaw: f64) -> bool {
        let left_ang = yaw + 0.5 * PI;
        let right_ang = yaw - 0.5 * PI;
        let left_probe = [
            pos[0] + 0.30 * left_ang.cos(),
            pos[1] + 0.30 * left_ang.sin(),
            pos[2],
        ];
        let right_probe = [
            pos[0] + 0.30 * right_ang.cos(),
            pos[1] + 0.30 * right_ang.sin(),
            pos[2],
        ];
        !Self::grid_escape_clear(grid, pos, yaw, left_probe)
            && !Self::grid_escape_clear(grid, pos, yaw, right_probe)
    }

    fn side_exit_score(grid: Option<&ScanGridView<'_>>, pos: [f64; 3], yaw: f64, sign: i32) -> i32 {
        let mut score = 0;
        for (angle_rad, dist_m) in [
            (0.785, 0.60),
            (0.5 * PI, 0.60),
            (0.5 * PI, 1.00),
            (0.5 * PI, 1.45),
            (2.20, 0.80),
        ] {
            let target_yaw = yaw + (sign as f64) * angle_rad;
            let target = [
                pos[0] + dist_m * target_yaw.cos(),
                pos[1] + dist_m * target_yaw.sin(),
                pos[2],
            ];
            if Self::grid_escape_clear(grid, pos, target_yaw, target) {
                score += 1;
            }
        }
        score
    }

    fn escape_gait_bias(deg: f64, goal_dot: f64, bilateral_slot: bool) -> f64 {
        let adeg = deg.abs();
        if (adeg - 90.0).abs() < 1.0 {
            0.35
        } else if adeg < 1.0 {
            // Keep dead-ahead slightly below obliques when stepping away from a front blockage.
            if bilateral_slot { -0.30 } else { -0.15 }
        } else if adeg <= 50.0 {
            0.25
        } else if adeg <= 155.0 {
            if bilateral_slot { -0.15 } else { -0.10 }
        } else if bilateral_slot {
            0.25
        } else if goal_dot >= 0.50 {
            0.0
        } else {
            -0.45
        }
    }

    fn escape_step_result(&self, yaw: f64, max_linear_speed: f64) -> LtNavRecoveryStep {
        let speed_cap = if max_linear_speed.is_finite() && max_linear_speed > 0.0 {
            self.config.translation_speed.min(max_linear_speed)
        } else {
            self.config.translation_speed
        };
        let floor_speed = speed_cap.min(self.config.min_translation_speed);
        let speed = clamp_safe(speed_cap, floor_speed, self.config.translation_speed);
        let c = yaw.cos();
        let s = yaw.sin();
        let vx = speed * (c * self.escape_world_dx + s * self.escape_world_dy);
        let vy = speed * (-s * self.escape_world_dx + c * self.escape_world_dy);
        LtNavRecoveryStep {
            status: LT_RECOVERY_STATUS_RUNNING,
            phase: LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
            reason_code: LT_RECOVERY_REASON_ESCAPE_RUNNING,
            _pad: 0,
            cmd: LtNavTwist { vx, vy, wz: 0.0 },
        }
    }

    fn goal_unit_xy(&self, pos: [f64; 3]) -> Option<(f64, f64, f64)> {
        let g = self.goal_hint?;
        let dx = g[0] - pos[0];
        let dy = g[1] - pos[1];
        let dist = dx.hypot(dy);
        (dist > 0.05).then_some((dx / dist, dy / dist, dist))
    }

    fn preferred_turn_dir(&self, pos: [f64; 3], yaw: f64) -> i32 {
        if let Some((gx, gy, _)) = self.goal_unit_xy(pos) {
            let err = wrap_angle(gy.atan2(gx) - yaw);
            if err.abs() > 0.20 && err.abs() < PI - 0.15 {
                return if err >= 0.0 { 1 } else { -1 };
            }
        }
        self.next_dir
    }

    fn select_escape_direction(
        &self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        turn_open: bool,
        turn_probe: f64,
    ) -> Option<EscapeCandidate> {
        let start_clear = Self::grid_pose_clear(grid, pos, yaw);
        let open_probe = if start_clear {
            self.config.escape_distance_m.max(0.70)
        } else {
            self.config.escape_distance_m.max(0.48)
        };
        let probe_distances = [
            open_probe,
            self.config.escape_distance_m,
            self.config.escape_distance_m.min(0.25),
            self.config.escape_distance_m.min(0.18),
            self.config.escape_distance_m.min(0.10),
        ];
        let dir_clear = |wx: f64, wy: f64, dist: f64| -> Option<[f64; 3]> {
            let target = [pos[0] + dist * wx, pos[1] + dist * wy, pos[2]];
            if !Self::grid_escape_clear(grid, pos, yaw, target) {
                return None;
            }
            if start_clear {
                let mid = [pos[0] + 0.5 * dist * wx, pos[1] + 0.5 * dist * wy, pos[2]];
                if !Self::grid_escape_clear(grid, pos, yaw, mid) {
                    return None;
                }
            }
            Some(target)
        };
        let goal_vec = self.goal_unit_xy(pos);
        let bilateral_slot = Self::in_bilateral_slot(grid, pos, yaw);

        // Priority 1: when in-place turning is blocked, prefer the shortest 3D-clear
        // step that opens a safe in-place turn (e.g. sidestepping off one wall or
        // stepping out of a narrow slot into a wider bay) so forward LiDAR faces travel.
        if !turn_open {
            let bay_probes = [
                self.config.escape_distance_m.min(0.25),
                self.config.escape_distance_m,
                open_probe,
            ];
            let mut prev_dist = -1.0_f64;
            for dist in bay_probes {
                if dist <= 0.05 || (prev_dist > 0.0 && (dist - prev_dist).abs() < 1e-3) {
                    continue;
                }
                prev_dist = dist;
                let mut best: Option<(f64, EscapeCandidate)> = None;
                for (idx, &deg) in ESCAPE_ANGLES_DEG.iter().enumerate() {
                    if self.tried_escape_dirs[idx] {
                        continue;
                    }
                    let world_angle = yaw + deg * DEG_TO_RAD;
                    let wx = world_angle.cos();
                    let wy = world_angle.sin();
                    let Some(target) = dir_clear(wx, wy, dist) else {
                        continue;
                    };
                    if !Self::any_turn_open(grid, target, yaw, turn_probe) {
                        continue;
                    }
                    let goal_dot = goal_vec.map_or(0.0, |(gx, gy, _)| wx * gx + wy * gy);
                    let score = goal_dot + Self::escape_gait_bias(deg, goal_dot, bilateral_slot);
                    if best.as_ref().is_none_or(|(bs, _)| score > *bs + 1e-6) {
                        best = Some((
                            score,
                            EscapeCandidate {
                                dir_index: idx,
                                world_dx: wx,
                                world_dy: wy,
                                distance_m: dist.min(self.config.escape_distance_m),
                            },
                        ));
                    }
                }
                if let Some((_, cand)) = best {
                    return Some(cand);
                }
            }

            // Priority 2: inside a sustained narrow corridor with no nearby turn bay,
            // translate directly along the 3D-clear direction best aligned with the goal
            // without overshooting a close behind/side target.
            if let Some((gx, gy, gdist)) = goal_vec {
                let min_corridor_dist = gdist.min(0.60);
                let mut best: Option<(f64, EscapeCandidate)> = None;
                let mut prev_dist = -1.0_f64;
                for dist in probe_distances {
                    if dist <= 0.05
                        || dist + 1e-6 < min_corridor_dist
                        || (prev_dist > 0.0 && (dist - prev_dist).abs() < 1e-3)
                    {
                        continue;
                    }
                    prev_dist = dist;
                    for (idx, &deg) in ESCAPE_ANGLES_DEG.iter().enumerate() {
                        if self.tried_escape_dirs[idx] {
                            continue;
                        }
                        let world_angle = yaw + deg * DEG_TO_RAD;
                        let wx = world_angle.cos();
                        let wy = world_angle.sin();
                        if let Some([ex, ey]) = self.first_escape_dir {
                            if wx * ex + wy * ey < -0.25 {
                                continue;
                            }
                        }
                        let dot = wx * gx + wy * gy;
                        if dot <= 0.35 || dir_clear(wx, wy, dist).is_none() {
                            continue;
                        }
                        let step_dist = dist.min(self.config.escape_distance_m).min(gdist.max(0.10));
                        let score = dot * 2.0 + dist;
                        if best.as_ref().is_none_or(|(bs, _)| score > *bs + 1e-6) {
                            best = Some((
                                score,
                                EscapeCandidate {
                                    dir_index: idx,
                                    world_dx: wx,
                                    world_dy: wy,
                                    distance_m: step_dist,
                                },
                            ));
                        }
                    }
                    if best.is_some() {
                        break;
                    }
                }
                if let Some((_, cand)) = best {
                    return Some(cand);
                }
            }
        }

        // Priority 3: unified quadruped-first scoring across untried directions
        // (clear margin / turn bay / forward runway / local path alignment), preferring
        // sidestep and forward-oblique steps over blind 180-deg reversing.
        let n_dirs = ESCAPE_ANGLES_DEG.len();
        let shift = if self.escape_shift > 0 {
            (self.escape_shift as usize) % n_dirs
        } else {
            0
        };
        let mut prev_dist = -1.0_f64;
        for dist in probe_distances {
            if dist <= 0.05 || (prev_dist > 0.0 && (dist - prev_dist).abs() < 1e-3) {
                continue;
            }
            prev_dist = dist;
            let mut best: Option<(f64, EscapeCandidate)> = None;
            for offset in 0..n_dirs {
                let idx = (offset + shift) % n_dirs;
                if self.tried_escape_dirs[idx] {
                    continue;
                }
                let deg = ESCAPE_ANGLES_DEG[idx];
                let world_angle = yaw + deg * DEG_TO_RAD;
                let wx = world_angle.cos();
                let wy = world_angle.sin();
                // Do not reverse back toward start once an escape leg already displaced >= 0.08 m.
                if let Some([ex, ey]) = self.first_escape_dir {
                    if wx * ex + wy * ey < -0.25 {
                        continue;
                    }
                }
                let Some(target) = dir_clear(wx, wy, dist) else {
                    continue;
                };
                let goal_dot = goal_vec.map_or(0.0, |(gx, gy, _)| wx * gx + wy * gy);
                let pose_bonus = if Self::grid_pose_clear(grid, target, yaw) {
                    1.5
                } else {
                    0.0
                };
                let turn_bonus = if Self::any_turn_open(grid, target, yaw, turn_probe) {
                    1.0
                } else {
                    0.0
                };
                let ahead_target = [target[0] + 0.45 * wx, target[1] + 0.45 * wy, target[2]];
                let runway_bonus = if Self::grid_escape_clear(grid, target, yaw, ahead_target) {
                    0.40
                } else {
                    0.0
                };
                let repeat_penalty = if self.attempt_count > 0 && self.last_escape_dir_idx == Some(idx) {
                    -0.60
                } else {
                    0.0
                };
                let shift_tiebreak = if offset == 0 { 0.05 } else { 0.0 };
                let score = pose_bonus
                    + turn_bonus
                    + runway_bonus
                    + 0.80 * goal_dot
                    + Self::escape_gait_bias(deg, goal_dot, bilateral_slot)
                    + repeat_penalty
                    + shift_tiebreak;
                if best.as_ref().is_none_or(|(bs, _)| score > *bs + 1e-6) {
                    best = Some((
                        score,
                        EscapeCandidate {
                            dir_index: idx,
                            world_dx: wx,
                            world_dy: wy,
                            distance_m: dist.min(self.config.escape_distance_m),
                        },
                    ));
                }
            }
            if let Some((_, cand)) = best {
                return Some(cand);
            }
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    fn enter_rotate_phase(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        base_step: f64,
        max_yaw_rate: f64,
        now_s: f64,
        from_escape_timeout: bool,
    ) -> LtNavRecoveryStep {
        let escaped_m = self.total_escape_moved(pos);
        self.prior_escape_moved_m = escaped_m;
        self.escape_leg_moved_m = 0.0;

        let clear_score = |sign: i32| -> i32 {
            if !Self::grid_turn_clear(grid, pos, yaw, yaw + (sign as f64) * base_step) {
                return 0;
            }
            let mut score = 1;
            for probe in [0.25, 0.55, 0.90, 1.25, 0.5 * PI] {
                if probe <= base_step + 1e-6 {
                    continue;
                }
                if Self::grid_turn_clear(grid, pos, yaw, yaw + (sign as f64) * probe) {
                    score += 1;
                } else {
                    break;
                }
            }
            score
        };

        let preferred = self.preferred_turn_dir(pos, yaw);
        let pref_score = clear_score(preferred);
        let opp_score = clear_score(-preferred);
        if pref_score == 0 && opp_score == 0 {
            if escaped_m >= 0.10 {
                return self.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
            }
            if from_escape_timeout {
                return self.finish_attempt(
                    LT_RECOVERY_STATUS_TIMEOUT,
                    LT_RECOVERY_REASON_ESCAPE_TIMEOUT,
                );
            }
            return self.finish_attempt(
                LT_RECOVERY_STATUS_BLOCKED,
                LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
            );
        }

        let straight_or_no_goal = self
            .goal_unit_xy(pos)
            .is_none_or(|(gx, gy, _)| wrap_angle(gy.atan2(gx) - yaw).abs() <= 0.20);
        if pref_score >= 2 && opp_score >= 2 {
            // Both turn directions have enough local clearance: prefer the side that actually
            // opens into a deeper exit corridor instead of a marginal turn-angle tiebreaker.
            let pref_exit = Self::side_exit_score(grid, pos, yaw, preferred);
            let opp_exit = Self::side_exit_score(grid, pos, yaw, -preferred);
            if opp_exit != pref_exit {
                let take_opp = (straight_or_no_goal && opp_exit > pref_exit)
                    || (pref_exit == 0 && opp_exit > 0)
                    || (opp_exit >= pref_exit + 2);
                self.dir = if take_opp { -preferred } else { preferred };
                self.flipped = false;
            } else if opp_score > pref_score {
                self.dir = -preferred;
                self.flipped = false;
            } else {
                self.dir = preferred;
                self.flipped = false;
            }
        } else if opp_score > pref_score {
            self.dir = -preferred;
            self.flipped = pref_score == 0;
        } else {
            self.dir = preferred;
            self.flipped = false;
        }
        self.next_dir = -self.dir;
        self.active = true;
        self.phase = LT_RECOVERY_PHASE_ROTATE;
        self.phase_start_time_s = now_s;
        self.last_yaw = yaw;
        self.accumulated_angle = 0.0;

        let wz = yaw_rate_command(&self.config, max_yaw_rate, self.config.rotate_angle, self.dir);
        LtNavRecoveryStep {
            status: LT_RECOVERY_STATUS_RUNNING,
            phase: LT_RECOVERY_PHASE_ROTATE,
            reason_code: LT_RECOVERY_REASON_ROTATE_RUNNING,
            _pad: 0,
            cmd: LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz,
            },
        }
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
        if !finite_pose(pos, yaw) || !now_s.is_finite() {
            self.reset();
            return LtNavRecoveryStep {
                status: LT_RECOVERY_STATUS_BLOCKED,
                phase: LT_RECOVERY_PHASE_IDLE,
                reason_code: LT_RECOVERY_REASON_INVALID_INPUT,
                _pad: 0,
                cmd: LtNavTwist::default(),
            };
        }

        let base_step = self.config.check_step.min(self.config.rotate_angle);
        let turn_probe = self
            .config
            .rotate_angle
            .min(base_step.max(self.config.early_exit_angle_rad.max(0.5 * PI)));
        let linear_enabled = self.config.translation_speed > 1e-6
            && (!max_linear_speed.is_finite()
                || max_linear_speed <= 0.0
                || max_linear_speed > 1e-6);

        if !self.active {
            if let Some(last_pos) = self.last_attempt_pos {
                if (pos[0] - last_pos[0]).hypot(pos[1] - last_pos[1]) >= 0.80 {
                    self.attempt_count = 0;
                    self.escape_shift = 0;
                    self.last_escape_dir_idx = None;
                }
            }
            self.last_attempt_pos = Some(pos);
            self.start_time_s = now_s;
            self.phase_start_time_s = now_s;
            self.prior_escape_moved_m = 0.0;
            self.escape_leg_moved_m = 0.0;
            self.moved_or_rotated = false;
            self.tried_escape_dirs = [false; 8];

            let turn_open = Self::any_turn_open(grid, pos, yaw, turn_probe);
            let pose_clear = Self::grid_pose_clear(grid, pos, yaw);
            // Turn-first: rotate in place whenever pose and turn sweep are clear;
            // translate first only when grazing an obstacle, turn-locked, or retrying.
            let need_escape =
                linear_enabled && (!turn_open || !pose_clear || self.attempt_count > 0);

            if need_escape {
                self.bilateral_slot_escape |= Self::in_bilateral_slot(grid, pos, yaw);
                if let Some(cand) =
                    self.select_escape_direction(grid, pos, yaw, turn_open, turn_probe)
                {
                    self.begin_escape_leg(cand, pos, turn_open);
                } else if !turn_open && grid.is_some() {
                    // Wait briefly for transient narrow-corridor voxel jitter to clear before failing.
                    self.active = true;
                    self.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                    self.turn_open_at_escape_start = false;
                    self.escape_start_pos = pos;
                    self.escape_world_dx = 0.0;
                    self.escape_world_dy = 0.0;
                    self.escape_target_dist_m = 0.0;
                    self.escape_leg_moved_m = 0.0;
                } else {
                    return self.enter_rotate_phase(
                        grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                    );
                }
            } else {
                return self.enter_rotate_phase(
                    grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                );
            }
        }

        if now_s < self.start_time_s {
            self.reset();
            return LtNavRecoveryStep {
                status: LT_RECOVERY_STATUS_BLOCKED,
                phase: LT_RECOVERY_PHASE_IDLE,
                reason_code: LT_RECOVERY_REASON_CLOCK_REGRESSION,
                _pad: 0,
                cmd: LtNavTwist::default(),
            };
        }

        if self.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE {
            if self.escape_target_dist_m <= 0.0 {
                if let Some(cand) =
                    self.select_escape_direction(grid, pos, yaw, false, turn_probe)
                {
                    self.phase_start_time_s = now_s;
                    self.begin_escape_leg(cand, pos, false);
                } else if Self::any_turn_open(grid, pos, yaw, turn_probe) {
                    return self.enter_rotate_phase(
                        grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                    );
                } else {
                    let dwell = SURROUNDED_DWELL_S
                        .min(self.config.escape_timeout_s)
                        .min(self.config.timeout_s);
                    if now_s - self.start_time_s >= dwell {
                        return self.enter_rotate_phase(
                            grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                        );
                    }
                    return LtNavRecoveryStep {
                        status: LT_RECOVERY_STATUS_RUNNING,
                        phase: LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
                        reason_code: LT_RECOVERY_REASON_ESCAPE_RUNNING,
                        _pad: 0,
                        cmd: LtNavTwist::default(),
                    };
                }
            }

            let dx = pos[0] - self.escape_start_pos[0];
            let dy = pos[1] - self.escape_start_pos[1];
            let along_moved = dx * self.escape_world_dx + dy * self.escape_world_dy;
            self.escape_leg_moved_m = self.escape_leg_moved_m.max(along_moved.max(0.0));
            let total_moved = self.total_escape_moved(pos);
            if total_moved >= 0.08 {
                self.moved_or_rotated = true;
                if self.first_escape_dir.is_none() {
                    self.first_escape_dir = Some([self.escape_world_dx, self.escape_world_dy]);
                }
            }

            let turn_now_open = Self::any_turn_open(grid, pos, yaw, turn_probe);
            let min_straight_finish = self.config.escape_distance_m.min(0.15);
            let net_disp = self
                .last_attempt_pos
                .map(|o| (pos[0] - o[0]).hypot(pos[1] - o[1]))
                .unwrap_or(total_moved);

            // Fail closed on enclosed-box oscillation where cumulative leg distance grows
            // while net displacement from attempt start stays trapped (< 0.25 m) with no turn exit.
            if !turn_now_open && now_s - self.start_time_s >= 4.5 && net_disp < 0.25 {
                return self.finish_attempt(
                    LT_RECOVERY_STATUS_BLOCKED,
                    LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
                );
            }

            let total_timeout =
                if self.bilateral_slot_escape && self.moved_or_rotated && net_disp >= 0.45 {
                    2.0 * self.config.timeout_s
                } else {
                    self.config.timeout_s
                };
            if now_s - self.start_time_s >= total_timeout {
                if net_disp >= 0.20 {
                    return self
                        .finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
                }
                return self.finish_attempt(
                    LT_RECOVERY_STATUS_TIMEOUT,
                    LT_RECOVERY_REASON_ESCAPE_TIMEOUT,
                );
            }
            if now_s - self.phase_start_time_s >= self.config.escape_timeout_s {
                if !turn_now_open && total_moved >= min_straight_finish {
                    return self
                        .finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
                }
                return self.enter_rotate_phase(
                    grid, pos, yaw, base_step, max_yaw_rate, now_s, true,
                );
            }

            let turn_just_opened = !self.turn_open_at_escape_start
                && along_moved >= self.config.escape_distance_m
                && turn_now_open
                && Self::grid_pose_clear(grid, pos, yaw);
            if turn_just_opened {
                return self.enter_rotate_phase(
                    grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                );
            }
            if along_moved >= self.escape_target_dist_m {
                let bilateral_slot_now = Self::in_bilateral_slot(grid, pos, yaw);
                self.bilateral_slot_escape |= bilateral_slot_now;
                let max_escape_m = if self.bilateral_slot_escape {
                    (4.0 * self.config.escape_distance_m).max(3.0)
                } else {
                    (2.0 * self.config.escape_distance_m).min(0.70)
                };
                // If an open side appeared while backing out near an obstacle corner,
                // prefer switching to a non-reverse step instead of extending reverse.
                let is_reversing =
                    yaw.cos() * self.escape_world_dx + yaw.sin() * self.escape_world_dy < -0.5;
                if !turn_now_open
                    && !bilateral_slot_now
                    && is_reversing
                    && total_moved + 0.10 < max_escape_m
                {
                    if let Some(next) =
                        self.select_escape_direction(grid, pos, yaw, false, turn_probe)
                    {
                        let next_fwd_dot =
                            yaw.cos() * next.world_dx + yaw.sin() * next.world_dy;
                        let next_target = [
                            pos[0] + next.distance_m * next.world_dx,
                            pos[1] + next.distance_m * next.world_dy,
                            pos[2],
                        ];
                        if next_fwd_dot > -0.5
                            && Self::any_turn_open(grid, next_target, yaw, turn_probe)
                        {
                            self.prior_escape_moved_m = total_moved;
                            self.escape_leg_moved_m = 0.0;
                            self.begin_escape_leg(next, pos, false);
                            return self.escape_step_result(yaw, max_linear_speed);
                        }
                    }
                }
                // Cap narrow-corridor extension at remaining goal distance when moving toward goal.
                let goal_rem_m = self.goal_hint.and_then(|g| {
                    let sdx = g[0] - self.escape_start_pos[0];
                    let sdy = g[1] - self.escape_start_pos[1];
                    let sdist = sdx.hypot(sdy);
                    let leg_dot = sdx * self.escape_world_dx + sdy * self.escape_world_dy;
                    (sdist > 0.05 && leg_dot / sdist > 0.70).then(|| {
                        (g[0] - pos[0]) * self.escape_world_dx
                            + (g[1] - pos[1]) * self.escape_world_dy
                    })
                });
                let budget_rem = (max_escape_m - total_moved).max(0.0);
                let max_ext = match goal_rem_m {
                    Some(rem) if rem <= 0.08 => 0.0,
                    Some(rem) => rem.min(0.25).min(budget_rem),
                    None => 0.25_f64.min(budget_rem),
                };
                if !turn_now_open && max_ext > 0.05 && total_moved + 0.05 < max_escape_m {
                    let step_ext = max_ext;
                    let ext_target = [
                        pos[0] + step_ext * self.escape_world_dx,
                        pos[1] + step_ext * self.escape_world_dy,
                        pos[2],
                    ];
                    if Self::grid_escape_clear(grid, pos, yaw, ext_target) {
                        self.escape_target_dist_m = along_moved + step_ext;
                        if self.bilateral_slot_escape {
                            self.phase_start_time_s = now_s;
                        }
                    } else {
                        if let Some(next) = self.select_next_after_progress(
                            grid,
                            pos,
                            yaw,
                            turn_probe,
                            total_moved,
                        ) {
                            self.begin_escape_leg(next, pos, false);
                            if self.bilateral_slot_escape {
                                self.phase_start_time_s = now_s;
                            }
                        } else if !turn_now_open && total_moved >= min_straight_finish {
                            return self.finish_attempt(
                                LT_RECOVERY_STATUS_DONE,
                                LT_RECOVERY_REASON_ESCAPE_DONE,
                            );
                        } else {
                            return self.enter_rotate_phase(
                                grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                            );
                        }
                    }
                } else if !turn_now_open && total_moved >= min_straight_finish {
                    return self
                        .finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
                } else {
                    return self.enter_rotate_phase(
                        grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                    );
                }
            }

            let remaining_dist = (self.escape_target_dist_m - along_moved.max(0.0)).max(0.0);
            let lookahead = remaining_dist.min(0.48);
            let check_pos = [
                pos[0] + lookahead * self.escape_world_dx,
                pos[1] + lookahead * self.escape_world_dy,
                pos[2],
            ];
            if lookahead > 1e-6 && !Self::grid_escape_clear(grid, pos, yaw, check_pos) {
                if let Some(next) = self.select_next_after_progress(
                    grid,
                    pos,
                    yaw,
                    turn_probe,
                    total_moved,
                ) {
                    self.begin_escape_leg(next, pos, false);
                } else if !turn_now_open && total_moved >= min_straight_finish {
                    return self
                        .finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
                } else {
                    return self.enter_rotate_phase(
                        grid, pos, yaw, base_step, max_yaw_rate, now_s, false,
                    );
                }
            }

            return self.escape_step_result(yaw, max_linear_speed);
        }

        // Phase B: Deadband-safe in-place rotation with early exit.
        let delta = wrap_angle(yaw - self.last_yaw);
        self.last_yaw = yaw;
        self.accumulated_angle += ((self.dir as f64) * delta).max(0.0);
        if self.accumulated_angle >= 0.15 {
            self.moved_or_rotated = true;
        }

        let remaining = self.config.rotate_angle - self.accumulated_angle;
        let escaped_m = self.prior_escape_moved_m;
        if remaining <= 0.02 {
            return self.finish_attempt(
                LT_RECOVERY_STATUS_DONE,
                if escaped_m >= 0.08 {
                    LT_RECOVERY_REASON_ESCAPED_DONE
                } else {
                    LT_RECOVERY_REASON_ROTATE_DONE
                },
            );
        }

        let step_check = self.config.check_step.min(remaining).max(0.05);
        let next_step_clear =
            Self::grid_turn_clear(grid, pos, yaw, yaw + (self.dir as f64) * step_check);

        let min_early = if escaped_m >= 0.20 {
            self.config.early_exit_angle_rad.min(0.45)
        } else {
            self.config.early_exit_angle_rad
        };
        let ahead = [pos[0] + 0.60 * yaw.cos(), pos[1] + 0.60 * yaw.sin(), pos[2]];
        // Keep rotating decisively when actively closing toward goal_hint outside SCAN's
        // forward cone (45 deg), instead of quitting halfway sideways and bouncing back.
        let keep_aligning_to_goal = next_step_clear
            && self.goal_unit_xy(pos).is_some_and(|(gx, gy, _)| {
                let goal_err = wrap_angle(gy.atan2(gx) - yaw);
                goal_err.abs() > 0.785 && (self.dir as f64) * goal_err > 0.0
            });
        if self.accumulated_angle >= min_early
            && !keep_aligning_to_goal
            && Self::grid_escape_clear(grid, pos, yaw, ahead)
        {
            return self.finish_attempt(
                LT_RECOVERY_STATUS_DONE,
                if escaped_m >= 0.08 {
                    LT_RECOVERY_REASON_ESCAPED_DONE
                } else {
                    LT_RECOVERY_REASON_ROTATE_DONE
                },
            );
        }

        let total_timeout = if self.bilateral_slot_escape && self.moved_or_rotated {
            2.0 * self.config.timeout_s
        } else {
            self.config.timeout_s
        };
        if now_s - self.phase_start_time_s >= self.config.timeout_s
            || now_s - self.start_time_s >= total_timeout
        {
            return self.finish_attempt(
                LT_RECOVERY_STATUS_TIMEOUT,
                LT_RECOVERY_REASON_ROTATE_TIMEOUT,
            );
        }

        if !next_step_clear {
            // Only flip mid-turn if the opposite sweep genuinely clears past our starting
            // heading; checking just step_check would wag back into the angle we came from.
            let flip_probe = (self.accumulated_angle
                + self.config.early_exit_angle_rad.max(step_check))
            .min(self.config.rotate_angle);
            if !self.flipped
                && (self.accumulated_angle < 0.85
                    || Self::side_exit_score(grid, pos, yaw, -self.dir) > 0)
                && Self::grid_turn_clear(grid, pos, yaw, yaw - (self.dir as f64) * flip_probe)
            {
                self.dir = -self.dir;
                self.flipped = true;
                self.accumulated_angle = 0.0;
                self.phase_start_time_s = now_s;
            } else {
                // Resume linear escape if rotation stalled inside a slot before clearing an exit.
                let bilateral_slot_now = Self::in_bilateral_slot(grid, pos, yaw);
                self.bilateral_slot_escape |= bilateral_slot_now;
                let max_escape_m = if self.bilateral_slot_escape {
                    (4.0 * self.config.escape_distance_m).max(3.0)
                } else {
                    (2.0 * self.config.escape_distance_m).min(0.70)
                };
                if linear_enabled
                    && (!self.moved_or_rotated || !Self::grid_escape_clear(grid, pos, yaw, ahead))
                    && escaped_m + 0.15 < max_escape_m
                    && now_s - self.start_time_s + 0.30 < total_timeout
                {
                    if self.bilateral_slot_escape {
                        self.tried_escape_dirs = [false; 8];
                    }
                    if let Some(cand) =
                        self.select_escape_direction(grid, pos, yaw, false, turn_probe)
                    {
                        self.phase_start_time_s = now_s;
                        self.begin_escape_leg(cand, pos, false);
                        return self.escape_step_result(yaw, max_linear_speed);
                    }
                }
                if escaped_m >= 0.10 {
                    return self
                        .finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
                } else if self.moved_or_rotated {
                    return self.finish_attempt(
                        LT_RECOVERY_STATUS_BLOCKED,
                        LT_RECOVERY_REASON_TURN_BLOCKED,
                    );
                } else {
                    return self.finish_attempt(
                        LT_RECOVERY_STATUS_BLOCKED,
                        LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
                    );
                }
            }
        }

        let wz = yaw_rate_command(&self.config, max_yaw_rate, remaining, self.dir);
        LtNavRecoveryStep {
            status: LT_RECOVERY_STATUS_RUNNING,
            phase: LT_RECOVERY_PHASE_ROTATE,
            reason_code: LT_RECOVERY_REASON_ROTATE_RUNNING,
            _pad: 0,
            cmd: LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz,
            },
        }
    }
}

// ============================================================================
// Executor Pure-Yaw Alignment Clearance Gate & Static Blockage Escalator
// ============================================================================

pub const LT_LOCAL_PLAN_STATUS_READY: i32 = 0;
pub const LT_LOCAL_PLAN_STATUS_PENDING: i32 = 1;
pub const LT_LOCAL_PLAN_STATUS_BLOCKED: i32 = 2;
pub const LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP: i32 = 3;
pub const LT_LOCAL_PLAN_STATUS_NO_PATH: i32 = 4;

pub const LT_BLOCKAGE_ACTION_CONTINUE: i32 = 0;
pub const LT_BLOCKAGE_ACTION_REPLAN_LOCATED: i32 = 1;
pub const LT_BLOCKAGE_ACTION_REPLAN_STUCK: i32 = 2;
pub const LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP: i32 = 3;
/// Timeout expired on a non-align blockage and caller did not supply `plan_grid`;
/// caller should build `plan_grid` and query `blocked_reference_span`.
pub const LT_BLOCKAGE_ACTION_NEED_SPAN: i32 = 4;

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
    pub stair_ordinary: u8,
    pub execution_frozen: u8,
    pub awaiting_trajectory: u8,
    pub has_reference_route: u8,
    pub _pad: [u8; 3],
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
    align_flip_dir: i32,
    blocked_since_s: f64,
    clear_since_s: f64,
}

impl Default for BlockageGate {
    fn default() -> Self {
        Self {
            align_flip_dir: 0,
            blocked_since_s: -1.0,
            clear_since_s: -1.0,
        }
    }
}

impl BlockageGate {
    pub fn reset(&mut self) {
        self.align_flip_dir = 0;
        self.blocked_since_s = -1.0;
        self.clear_since_s = -1.0;
    }

    pub fn clear_blocked_timer(&mut self) {
        self.blocked_since_s = -1.0;
        self.clear_since_s = -1.0;
    }

    pub fn step(
        &mut self,
        input: &LtNavBlockageGateInput,
        turn_grid: Option<&ScanGridView<'_>>,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, turn_grid, plan_grid, route_xyz, false)
    }

    /// Escalate an already-confirmed blocked turn directly without synthesizing yaw velocity.
    pub fn step_turn_blocked(
        &mut self,
        input: &LtNavBlockageGateInput,
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, None, None, &[], true)
    }

    pub fn step_turn_blocked_with_grid(
        &mut self,
        input: &LtNavBlockageGateInput,
        pred_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, pred_grid, pred_grid, route_xyz, true)
    }

    fn step_inner(
        &mut self,
        input: &LtNavBlockageGateInput,
        turn_grid: Option<&ScanGridView<'_>>,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
        force_turn_blocked: bool,
    ) -> LtNavBlockageGateOutput {
        let mut cmd_wz = if force_turn_blocked || input.cmd_wz.abs() <= 1e-6 {
            0.0
        } else {
            input.cmd_wz
        };
        let pure_yaw_align = !force_turn_blocked
            && input.plan_ready != 0
            && input.has_stair_override == 0
            && input.stair_ordinary != 0
            && input.execution_frozen != 0
            && input.awaiting_trajectory == 0
            && input.cmd_vx.hypot(input.cmd_vy) <= 1e-6
            && cmd_wz.abs() > 1e-6;

        let mut align_turn_blocked = force_turn_blocked;
        if pure_yaw_align {
            let err = input
                .direction_error
                .abs()
                .max(input.heading_error_rad.abs());
            let heading_thr = input.heading_error_threshold.max(0.0);
            let required_turn = if err > heading_thr {
                err - heading_thr + input.recovery_check_step
            } else {
                input.recovery_check_step
            };
            let target_span = if err > 0.05 {
                err.min(required_turn)
            } else {
                input.recovery_check_step
            };
            let align_step = target_span.min(1.58);
            if self.align_flip_dir != 0 {
                if cmd_wz * (self.align_flip_dir as f64) > 0.0 {
                    self.align_flip_dir = 0;
                } else {
                    cmd_wz = cmd_wz.abs().copysign(self.align_flip_dir as f64);
                }
            }
            let check_span = if self.align_flip_dir != 0 {
                1.58
            } else {
                align_step
            };
            align_turn_blocked = !turn_grid.is_some_and(|g| {
                g.turn_clear(
                    input.robot_pos,
                    input.robot_yaw,
                    input.robot_yaw + check_span.copysign(cmd_wz),
                )
            });
            if align_turn_blocked && self.align_flip_dir == 0 && err > 1.5 {
                let alt_dir = if cmd_wz > 0.0 { -1 } else { 1 };
                if turn_grid.is_some_and(|g| {
                    g.turn_clear(
                        input.robot_pos,
                        input.robot_yaw,
                        input.robot_yaw + (alt_dir as f64) * 1.58,
                    )
                }) {
                    self.align_flip_dir = alt_dir;
                    cmd_wz = cmd_wz.abs().copysign(alt_dir as f64);
                    align_turn_blocked = false;
                }
            } else if align_turn_blocked {
                self.align_flip_dir = 0;
            }
        } else {
            self.align_flip_dir = 0;
        }
        if align_turn_blocked {
            cmd_wz = 0.0;
        }

        let effective_near_field_stop = input.near_field_stop != 0 || align_turn_blocked;
        let decelerating =
            input.body_velocity_valid != 0 && input.body_vx.hypot(input.body_vy) >= 0.1;

        let mut out = LtNavBlockageGateOutput {
            action: LT_BLOCKAGE_ACTION_CONTINUE,
            effective_near_field_stop: u8::from(effective_near_field_stop),
            align_turn_blocked: u8::from(align_turn_blocked),
            has_blocked_span: 0,
            _pad: 0,
            cmd_wz,
            blocked_center: [0.0; 3],
            blocked_radius_m: 0.0,
        };

        const CLEAR_HOLD_DURING_ALIGN_S: f64 = 0.60;
        let dynamic_blocking = input.prediction_count > 0
            && match plan_grid.or(turn_grid) {
                Some(g) => dynamic_blocks_corridor(g, input.robot_pos, input.robot_yaw, route_xyz),
                None => true,
            };
        if dynamic_blocking || (effective_near_field_stop && decelerating) {
            self.blocked_since_s = -1.0;
            self.clear_since_s = -1.0;
        } else if input.plan_ready != 0 && !align_turn_blocked {
            let stationary_align =
                input.execution_frozen != 0 && input.cmd_vx.hypot(input.cmd_vy) <= 1e-6;
            if self.blocked_since_s < 0.0 || !stationary_align {
                self.blocked_since_s = -1.0;
                self.clear_since_s = -1.0;
            } else {
                // Require sustained unblocked spin before clearing timer so wall flicker
                // in tight slots cannot stall RotateRecovery for tens of seconds.
                if self.clear_since_s < 0.0 || input.timestamp_s < self.clear_since_s {
                    self.clear_since_s = input.timestamp_s;
                } else if input.timestamp_s - self.clear_since_s >= CLEAR_HOLD_DURING_ALIGN_S {
                    self.blocked_since_s = -1.0;
                    self.clear_since_s = -1.0;
                }
            }
        } else if (input.local_plan_failed != 0 && input.plan_status != LT_LOCAL_PLAN_STATUS_NO_PATH)
            || align_turn_blocked
        {
            self.clear_since_s = -1.0;
            if self.blocked_since_s < 0.0 || input.timestamp_s < self.blocked_since_s {
                self.blocked_since_s = input.timestamp_s;
            }
            let timeout_s = if align_turn_blocked {
                input.local_block_replan_timeout_s.min(0.6)
            } else {
                input.local_block_replan_timeout_s
            };
            // `pure_yaw_align` above already suppresses in-place turn-block checks on stairs,
            // and `navd` forbids spin recovery on steep stairs; sustained local_plan_failed
            // on a blocked staircase must still escalate so the goal replans or fails closed.
            if timeout_s > 0.0 && input.timestamp_s - self.blocked_since_s >= timeout_s {
                if !align_turn_blocked {
                    if let Some(pg) = plan_grid {
                        if let Some((center, radius)) = pg.blocked_reference_span(
                            input.robot_pos,
                            route_xyz,
                            input.voxel_resolution,
                        ) {
                            self.blocked_since_s = -1.0;
                            out.action = LT_BLOCKAGE_ACTION_REPLAN_LOCATED;
                            out.has_blocked_span = 1;
                            out.blocked_center = center;
                            out.blocked_radius_m = radius;
                            return out;
                        }
                    } else if input.has_reference_route != 0 {
                        out.action = LT_BLOCKAGE_ACTION_NEED_SPAN;
                        return out;
                    }
                }
                if input.plan_status == LT_LOCAL_PLAN_STATUS_BLOCKED
                    || input.plan_status == LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
                    || align_turn_blocked
                {
                    self.blocked_since_s = -1.0;
                    out.action = LT_BLOCKAGE_ACTION_REPLAN_STUCK;
                    return out;
                }
            }
        }

        if align_turn_blocked {
            out.action = LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP;
        }
        let _ = normalize_angle(0.0);
        out
    }

    pub fn resolve_span(
        &mut self,
        input: &LtNavBlockageGateInput,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        let mut out = LtNavBlockageGateOutput {
            action: LT_BLOCKAGE_ACTION_CONTINUE,
            effective_near_field_stop: input.near_field_stop,
            align_turn_blocked: 0,
            has_blocked_span: 0,
            _pad: 0,
            cmd_wz: input.cmd_wz,
            blocked_center: [0.0; 3],
            blocked_radius_m: 0.0,
        };
        if let Some(pg) = plan_grid {
            if let Some((center, radius)) =
                pg.blocked_reference_span(input.robot_pos, route_xyz, input.voxel_resolution)
            {
                self.blocked_since_s = -1.0;
                out.action = LT_BLOCKAGE_ACTION_REPLAN_LOCATED;
                out.has_blocked_span = 1;
                out.blocked_center = center;
                out.blocked_radius_m = radius;
                return out;
            }
        }
        if input.plan_status == LT_LOCAL_PLAN_STATUS_BLOCKED
            || input.plan_status == LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
        {
            self.blocked_since_s = -1.0;
            out.action = LT_BLOCKAGE_ACTION_REPLAN_STUCK;
        }
        out
    }
}

// Only predictions overlapping the robot or the upcoming 1.8 m route corridor should
// pause static blockage escalation; unrelated bystanders off to the side must not.
fn dynamic_blocks_corridor(
    grid: &ScanGridView<'_>,
    robot_pos: [f64; 3],
    robot_yaw: f64,
    route_xyz: &[f64],
) -> bool {
    if grid.prediction_intersects(robot_pos, robot_yaw, robot_pos, robot_yaw) {
        return true;
    }
    let n_pts = route_xyz.len() / 3;
    if n_pts < 2 {
        let end = [
            robot_pos[0] + 1.2 * robot_yaw.cos(),
            robot_pos[1] + 1.2 * robot_yaw.sin(),
            robot_pos[2],
        ];
        return grid.prediction_intersects(robot_pos, robot_yaw, end, robot_yaw);
    }
    let pt = |i: usize| [route_xyz[i * 3], route_xyz[i * 3 + 1], route_xyz[i * 3 + 2]];
    let mut best_seg = 0usize;
    let mut best_proj = pt(0);
    let mut best_d2 = f64::INFINITY;
    for i in 0..(n_pts - 1) {
        let a = pt(i);
        let b = pt(i + 1);
        let abx = b[0] - a[0];
        let aby = b[1] - a[1];
        let l2 = abx * abx + aby * aby;
        let t = if l2 > 1e-12 {
            (((robot_pos[0] - a[0]) * abx + (robot_pos[1] - a[1]) * aby) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let proj = [
            a[0] + t * abx,
            a[1] + t * aby,
            a[2] + t * (b[2] - a[2]),
        ];
        let dx = proj[0] - robot_pos[0];
        let dy = proj[1] - robot_pos[1];
        let dz = 4.0 * (proj[2] - robot_pos[2]);
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best_seg = i;
            best_proj = proj;
        }
    }
    const LOOKAHEAD_M: f64 = 1.8;
    let mut prev = best_proj;
    let mut accum = 0.0;
    for i in (best_seg + 1)..n_pts {
        let cur = pt(i);
        let dx = cur[0] - prev[0];
        let dy = cur[1] - prev[1];
        let seg = dx.hypot(dy);
        if seg < 1e-4 {
            continue;
        }
        let seg_yaw = dy.atan2(dx);
        let remain = LOOKAHEAD_M - accum;
        if seg >= remain {
            let frac = (remain / seg).clamp(0.0, 1.0);
            let end = [
                prev[0] + frac * dx,
                prev[1] + frac * dy,
                prev[2] + frac * (cur[2] - prev[2]),
            ];
            return grid.prediction_intersects(prev, seg_yaw, end, seg_yaw);
        }
        if grid.prediction_intersects(prev, seg_yaw, cur, seg_yaw) {
            return true;
        }
        accum += seg;
        prev = cur;
    }
    false
}

#[cfg(test)]
mod tests;
