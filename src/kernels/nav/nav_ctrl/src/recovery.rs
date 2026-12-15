//! Deterministic two-phase 3D recovery executor (`RotateRecovery`) and
//! pure-yaw/static-blockage gate (`BlockageGate`) for LingTu navigation.
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only) operating directly on
//! [`ScanGridView`] without repeated FFI grid allocations.

use std::f64::consts::PI;

use crate::control::LtNavTwist;
use crate::nav_gates::ActuatorModel;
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
    drive: Option<(ActuatorModel, f64)>,
    escape_speed: f64,
    refine_hits: bool,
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
            drive: None,
            escape_speed: config.translation_speed,
            refine_hits: false,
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

    pub fn set_drive(&mut self, actuator: &ActuatorModel, max_lateral_mps: f64) {
        self.drive = Some((*actuator, max_lateral_mps.max(0.0)));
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

    pub fn needs_hit_bounds(&self) -> bool {
        self.refine_hits
    }

    pub fn reset(&mut self) {
        self.active = false;
        self.refine_hits = false;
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

    #[inline]
    fn effective_yaw_speed(&self, max_yaw_rate: f64) -> f64 {
        let cap = if max_yaw_rate.is_finite() && max_yaw_rate > 0.0 {
            self.config.rotate_speed.min(max_yaw_rate)
        } else {
            self.config.rotate_speed
        };
        cap.max(0.15)
    }

    #[inline]
    fn grid_turn_clear(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        target_yaw: f64,
        duration_s: f64,
    ) -> bool {
        grid.is_some_and(|g| g.turn_clear_horizon(pos, yaw, target_yaw, duration_s))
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
        support_height_m: f64,
    ) -> bool {
        grid.is_some_and(|g| g.escape_clear_supported(pos, yaw, target, support_height_m))
    }

    fn turn_direction_open(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        target_yaw: f64,
        yaw_speed: f64,
        support_height_m: f64,
    ) -> bool {
        let dur = (normalize_angle(target_yaw - yaw).abs() / yaw_speed).clamp(0.0, 2.0);
        if !Self::grid_turn_clear(grid, pos, yaw, target_yaw, dur) {
            return false;
        }
        let exit_probe = [
            pos[0] + 0.35 * target_yaw.cos(),
            pos[1] + 0.35 * target_yaw.sin(),
            pos[2],
        ];
        Self::grid_escape_clear(grid, pos, target_yaw, exit_probe, support_height_m)
    }

    fn any_turn_open(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        turn_probe: f64,
        yaw_speed: f64,
        support_height_m: f64,
    ) -> bool {
        Self::turn_direction_open(grid, pos, yaw, yaw + turn_probe, yaw_speed, support_height_m)
            || Self::turn_direction_open(
                grid,
                pos,
                yaw,
                yaw - turn_probe,
                yaw_speed,
                support_height_m,
            )
    }

    fn surrounded_only_by_predictions(
        &self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        base_step: f64,
        support_height_m: f64,
    ) -> bool {
        let Some(g) = grid else {
            return false;
        };
        if !g.grid.valid() || g.grid.predictions().is_empty() {
            return false;
        }
        if g.grid
            .measured_segment_occupancy(g.bits, pos, yaw, pos, yaw)
            != 0
        {
            return false;
        }
        if g.grid
            .measured_segment_occupancy(g.bits, pos, yaw, pos, yaw + base_step)
            == 0
            || g.grid
                .measured_segment_occupancy(g.bits, pos, yaw, pos, yaw - base_step)
                == 0
        {
            return true;
        }
        let probe_dist = self.config.escape_distance_m.min(0.25);
        let check_support = support_height_m.is_finite()
            && support_height_m > 0.05
            && g.has_ground_support(pos, support_height_m);
        for &deg in &ESCAPE_ANGLES_DEG {
            let ang = yaw + deg * DEG_TO_RAD;
            if self.escape_command(yaw, ang.cos(), ang.sin()).is_none() {
                continue;
            }
            let tx = pos[0] + probe_dist * ang.cos();
            let ty = pos[1] + probe_dist * ang.sin();
            let tz = if check_support {
                g.follow_surface_z(tx, ty, pos[2], support_height_m, 0.30)
            } else {
                pos[2]
            };
            let target = [tx, ty, tz];
            if g.grid
                .measured_segment_occupancy(g.bits, pos, yaw, target, yaw)
                == 0
                && (!check_support || g.escape_ground_supported(pos, target, support_height_m))
            {
                return true;
            }
        }
        false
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

    #[allow(clippy::too_many_arguments)]
    fn select_next_after_progress(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        turn_probe: f64,
        total_moved: f64,
        yaw_speed: f64,
        support_height_m: f64,
    ) -> Option<EscapeCandidate> {
        self.prior_escape_moved_m = total_moved;
        self.escape_leg_moved_m = 0.0;
        if let Some(cand) = self.select_escape_direction(
            grid,
            pos,
            yaw,
            false,
            turn_probe,
            yaw_speed,
            support_height_m,
        ) {
            return Some(cand);
        }
        if total_moved - self.last_dir_reset_moved_m >= 0.30 {
            self.tried_escape_dirs = [false; 8];
            if let Some(last) = self.last_escape_dir_idx {
                self.tried_escape_dirs[last] = true;
            }
            self.last_dir_reset_moved_m = total_moved;
            return self.select_escape_direction(
                grid,
                pos,
                yaw,
                false,
                turn_probe,
                yaw_speed,
                support_height_m,
            );
        }
        None
    }

    fn in_bilateral_slot(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        support_height_m: f64,
    ) -> bool {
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
        !Self::grid_escape_clear(grid, pos, yaw, left_probe, support_height_m)
            && !Self::grid_escape_clear(grid, pos, yaw, right_probe, support_height_m)
    }

    fn side_exit_score(
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        sign: i32,
        support_height_m: f64,
    ) -> i32 {
        let mut score = 0;
        for (angle_rad, dist_m) in [(0.785, 0.60), (0.5 * PI, 0.60), (0.5 * PI, 1.00)] {
            let target_yaw = yaw + (sign as f64) * angle_rad;
            let target = [
                pos[0] + dist_m * target_yaw.cos(),
                pos[1] + dist_m * target_yaw.sin(),
                pos[2],
            ];
            if Self::grid_escape_clear(grid, pos, target_yaw, target, support_height_m) {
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

    // The grid certifies a direction of travel. Compensate lateral gain before
    // limiting the command, then reject directions distorted by axis deadbands.
    fn escape_command(&self, yaw: f64, wx: f64, wy: f64) -> Option<LtNavTwist> {
        let (s, c) = yaw.sin_cos();
        let (x, y) = (c * wx + s * wy, c * wy - s * wx);
        let mut vx = self.escape_speed * x;
        let mut vy = self.escape_speed * y;
        if let Some((drive, max_vy)) = self.drive {
            if y.abs() < 1e-6 {
                vy = 0.0;
            } else {
                if max_vy <= 0.0 || drive.vy_gain <= 0.0 {
                    return None;
                }
                let input_y = y / drive.vy_gain;
                let speed = (self.escape_speed / x.hypot(input_y).max(1.0))
                    .min(max_vy / input_y.abs());
                vx = speed * x;
                vy = speed * input_y;
            }
            let [ex, ey, _] = drive.effective_twist([vx, vy, 0.0]);
            // A tiny nonzero response in the deadband ramp cannot complete
            // even the shortest escape probe within this attempt.
            let reach = (ex * x + ey * y) * self.config.escape_timeout_s;
            if reach < self.config.escape_distance_m.min(0.10) || (ex * y - ey * x).abs() > 1e-6 {
                return None;
            }
        }
        Some(LtNavTwist { vx, vy, wz: 0.0 })
    }

    fn escape_step_result(&mut self, yaw: f64) -> LtNavRecoveryStep {
        let Some(cmd) = self.escape_command(yaw, self.escape_world_dx, self.escape_world_dy) else {
            return self.finish_attempt(LT_RECOVERY_STATUS_BLOCKED, LT_RECOVERY_REASON_SURROUNDED_BLOCKED);
        };
        LtNavRecoveryStep {
            status: LT_RECOVERY_STATUS_RUNNING,
            phase: LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
            reason_code: LT_RECOVERY_REASON_ESCAPE_RUNNING,
            _pad: 0,
            cmd,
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

    #[allow(clippy::too_many_arguments)]
    fn select_escape_direction(
        &self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        turn_open: bool,
        turn_probe: f64,
        yaw_speed: f64,
        support_height_m: f64,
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
            self.escape_command(yaw, wx, wy)?;
            let target = [pos[0] + dist * wx, pos[1] + dist * wy, pos[2]];
            if !Self::grid_escape_clear(grid, pos, yaw, target, support_height_m) {
                return None;
            }
            if start_clear {
                let mid = [pos[0] + 0.5 * dist * wx, pos[1] + 0.5 * dist * wy, pos[2]];
                if !Self::grid_escape_clear(grid, pos, yaw, mid, support_height_m) {
                    return None;
                }
            }
            Some(target)
        };
        let goal_vec = self.goal_unit_xy(pos);
        let bilateral_slot = Self::in_bilateral_slot(grid, pos, yaw, support_height_m);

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
                    if !Self::any_turn_open(
                        grid,
                        target,
                        yaw,
                        turn_probe,
                        yaw_speed,
                        support_height_m,
                    ) {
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
                let turn_bonus = if Self::any_turn_open(
                    grid,
                    target,
                    yaw,
                    turn_probe,
                    yaw_speed,
                    support_height_m,
                ) {
                    1.0
                } else {
                    0.0
                };
                let ahead_target = [target[0] + 0.45 * wx, target[1] + 0.45 * wy, target[2]];
                let runway_bonus = if Self::grid_escape_clear(
                    grid,
                    target,
                    yaw,
                    ahead_target,
                    support_height_m,
                ) {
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
        support_height_m: f64,
    ) -> LtNavRecoveryStep {
        let escaped_m = self.prior_escape_moved_m + self.escape_leg_moved_m;
        self.prior_escape_moved_m = escaped_m;
        self.escape_leg_moved_m = 0.0;
        let yaw_speed = self.effective_yaw_speed(max_yaw_rate);

        let clear_score = |sign: i32| -> i32 {
            let base_dur = (base_step / yaw_speed).clamp(0.0, 2.0);
            if !Self::grid_turn_clear(grid, pos, yaw, yaw + (sign as f64) * base_step, base_dur) {
                return 0;
            }
            let mut score = 1;
            for probe in [0.25, 0.55, 0.90, 1.25, 0.5 * PI] {
                if probe <= base_step + 1e-6 {
                    continue;
                }
                let dur = (probe / yaw_speed).clamp(0.0, 2.0);
                if Self::grid_turn_clear(grid, pos, yaw, yaw + (sign as f64) * probe, dur) {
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
        if opp_score > pref_score {
            self.dir = -preferred;
            self.flipped = pref_score == 0;
        } else if opp_score == pref_score {
            let pref_exit = Self::side_exit_score(grid, pos, yaw, preferred, support_height_m);
            let opp_exit = Self::side_exit_score(grid, pos, yaw, -preferred, support_height_m);
            let take_opp = (straight_or_no_goal && opp_exit > pref_exit)
                || (pref_exit == 0 && opp_exit > 0);
            self.dir = if take_opp { -preferred } else { preferred };
            self.flipped = false;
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

    #[inline]
    fn total_timeout_s(&self) -> f64 {
        if self.bilateral_slot_escape && self.moved_or_rotated {
            2.0 * self.config.timeout_s
        } else {
            self.config.timeout_s
        }
    }

    #[inline]
    fn max_escape_m(&self) -> f64 {
        if self.bilateral_slot_escape {
            (4.0 * self.config.escape_distance_m).max(3.0)
        } else {
            (2.0 * self.config.escape_distance_m).min(0.70)
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn start_attempt(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        base_step: f64,
        turn_probe: f64,
        yaw_speed: f64,
        max_yaw_rate: f64,
        now_s: f64,
        linear_enabled: bool,
        support_height_m: f64,
    ) -> Option<LtNavRecoveryStep> {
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

        let turn_open = Self::any_turn_open(grid, pos, yaw, turn_probe, yaw_speed, support_height_m);
        let pose_clear = Self::grid_pose_clear(grid, pos, yaw);
        // Turn-first: rotate in place whenever pose and turn sweep are clear;
        // translate first only when grazing an obstacle, turn-locked, or retrying.
        if linear_enabled && (!turn_open || !pose_clear || self.attempt_count > 0) {
            self.bilateral_slot_escape |= Self::in_bilateral_slot(grid, pos, yaw, support_height_m);
            if let Some(cand) = self.select_escape_direction(
                grid, pos, yaw, turn_open, turn_probe, yaw_speed, support_height_m,
            ) {
                self.begin_escape_leg(cand, pos, turn_open);
                return None;
            }
            if !turn_open && grid.is_some() {
                // Recheck the next scan at hit precision only when no full-voxel
                // turn or translation worked. Keep that precision for this attempt.
                self.refine_hits = grid.is_some_and(|g| g.has_turn_box());
                self.active = true;
                self.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
                self.turn_open_at_escape_start = false;
                self.escape_start_pos = pos;
                self.escape_world_dx = 0.0;
                self.escape_world_dy = 0.0;
                self.escape_target_dist_m = 0.0;
                self.escape_leg_moved_m = 0.0;
                return None;
            }
        }
        Some(self.enter_rotate_phase(
            grid, pos, yaw, base_step, max_yaw_rate, now_s, false, support_height_m,
        ))
    }

    #[allow(clippy::too_many_arguments)]
    fn step_escape_phase(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        base_step: f64,
        turn_probe: f64,
        yaw_speed: f64,
        max_yaw_rate: f64,
        now_s: f64,
        support_height_m: f64,
    ) -> LtNavRecoveryStep {
        if self.escape_target_dist_m <= 0.0 {
            if let Some(cand) = self.select_escape_direction(
                grid, pos, yaw, false, turn_probe, yaw_speed, support_height_m,
            ) {
                self.phase_start_time_s = now_s;
                self.begin_escape_leg(cand, pos, false);
            } else if Self::any_turn_open(grid, pos, yaw, turn_probe, yaw_speed, support_height_m) {
                return self.enter_rotate_phase(
                    grid, pos, yaw, base_step, max_yaw_rate, now_s, false, support_height_m,
                );
            } else {
                let dynamic_only =
                    self.surrounded_only_by_predictions(grid, pos, yaw, base_step, support_height_m);
                let dwell = if dynamic_only {
                    self.config.timeout_s
                } else {
                    SURROUNDED_DWELL_S
                        .min(self.config.escape_timeout_s)
                        .min(self.config.timeout_s)
                };
                if now_s - self.start_time_s >= dwell {
                    return self.enter_rotate_phase(
                        grid, pos, yaw, base_step, max_yaw_rate, now_s, dynamic_only, support_height_m,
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

        // After yaw drift a small cross-axis correction may be impossible.
        // Recheck the original body-relative heading at the current pose.
        if self.escape_command(yaw, self.escape_world_dx, self.escape_world_dy).is_none() {
            if let Some(idx) = self.last_escape_dir_idx {
                let ang = yaw + ESCAPE_ANGLES_DEG[idx] * DEG_TO_RAD;
                self.escape_world_dx = ang.cos();
                self.escape_world_dy = ang.sin();
            }
        }
        let along_moved = (pos[0] - self.escape_start_pos[0]) * self.escape_world_dx
            + (pos[1] - self.escape_start_pos[1]) * self.escape_world_dy;
        // A sideways slip or a rollback cannot complete this leg. Once the
        // leg ends, its displacement is transferred to prior_escape_moved_m.
        self.escape_leg_moved_m = along_moved.max(0.0);
        let total_moved = self.prior_escape_moved_m + self.escape_leg_moved_m;
        if total_moved >= 0.08 {
            self.moved_or_rotated = true;
            if self.first_escape_dir.is_none() {
                self.first_escape_dir = Some([self.escape_world_dx, self.escape_world_dy]);
            }
        }

        let turn_now_open =
            Self::any_turn_open(grid, pos, yaw, turn_probe, yaw_speed, support_height_m);
        let min_straight_finish = self.config.escape_distance_m.min(0.15);

        if now_s - self.start_time_s >= self.total_timeout_s() {
            return if total_moved >= 0.10 {
                self.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE)
            } else {
                self.finish_attempt(LT_RECOVERY_STATUS_TIMEOUT, LT_RECOVERY_REASON_ESCAPE_TIMEOUT)
            };
        }
        if now_s - self.phase_start_time_s >= self.config.escape_timeout_s {
            if !turn_now_open && total_moved >= min_straight_finish {
                return self.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
            }
            return self.enter_rotate_phase(
                grid, pos, yaw, base_step, max_yaw_rate, now_s, true, support_height_m,
            );
        }

        if !self.turn_open_at_escape_start
            && along_moved >= self.config.escape_distance_m
            && turn_now_open
            && Self::grid_pose_clear(grid, pos, yaw)
        {
            return self.enter_rotate_phase(
                grid, pos, yaw, base_step, max_yaw_rate, now_s, false, support_height_m,
            );
        }

        if along_moved >= self.escape_target_dist_m {
            let bilateral_slot_now = Self::in_bilateral_slot(grid, pos, yaw, support_height_m);
            self.bilateral_slot_escape |= bilateral_slot_now;
            let max_escape_m = self.max_escape_m();
            // If an open side appeared while backing out near an obstacle corner,
            // prefer switching to a non-reverse step instead of extending reverse.
            let is_reversing =
                yaw.cos() * self.escape_world_dx + yaw.sin() * self.escape_world_dy < -0.5;
            if !turn_now_open && !bilateral_slot_now && is_reversing && total_moved + 0.10 < max_escape_m {
                if let Some(next) = self.select_escape_direction(
                    grid, pos, yaw, false, turn_probe, yaw_speed, support_height_m,
                ) {
                    let next_fwd_dot = yaw.cos() * next.world_dx + yaw.sin() * next.world_dy;
                    let next_target = [
                        pos[0] + next.distance_m * next.world_dx,
                        pos[1] + next.distance_m * next.world_dy,
                        pos[2],
                    ];
                    if next_fwd_dot > -0.5
                        && Self::any_turn_open(
                            grid, next_target, yaw, turn_probe, yaw_speed, support_height_m,
                        )
                    {
                        self.prior_escape_moved_m = total_moved;
                        self.escape_leg_moved_m = 0.0;
                        self.begin_escape_leg(next, pos, false);
                        return self.escape_step_result(yaw);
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
                    (g[0] - pos[0]) * self.escape_world_dx + (g[1] - pos[1]) * self.escape_world_dy
                })
            });
            let budget_rem = (max_escape_m - total_moved).max(0.0);
            let max_ext = match goal_rem_m {
                Some(rem) if rem <= 0.08 => 0.0,
                Some(rem) => rem.min(0.25).min(budget_rem),
                None => 0.25_f64.min(budget_rem),
            };
            if !turn_now_open && max_ext > 0.05 && total_moved + 0.05 < max_escape_m {
                let ext_target = [
                    pos[0] + max_ext * self.escape_world_dx,
                    pos[1] + max_ext * self.escape_world_dy,
                    pos[2],
                ];
                if Self::grid_escape_clear(grid, pos, yaw, ext_target, support_height_m) {
                    self.escape_target_dist_m = along_moved + max_ext;
                    if self.bilateral_slot_escape {
                        self.phase_start_time_s = now_s;
                    }
                } else if let Some(next) = self.select_next_after_progress(
                    grid, pos, yaw, turn_probe, total_moved, yaw_speed, support_height_m,
                ) {
                    self.begin_escape_leg(next, pos, false);
                    if self.bilateral_slot_escape {
                        self.phase_start_time_s = now_s;
                    }
                } else if total_moved >= min_straight_finish {
                    return self.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
                } else {
                    return self.enter_rotate_phase(
                        grid, pos, yaw, base_step, max_yaw_rate, now_s, false, support_height_m,
                    );
                }
            } else if !turn_now_open && total_moved >= min_straight_finish {
                return self.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
            } else {
                return self.enter_rotate_phase(
                    grid, pos, yaw, base_step, max_yaw_rate, now_s, false, support_height_m,
                );
            }
        }

        let lookahead = (self.escape_target_dist_m - along_moved.max(0.0)).clamp(0.0, 0.48);
        let check_pos = [
            pos[0] + lookahead * self.escape_world_dx,
            pos[1] + lookahead * self.escape_world_dy,
            pos[2],
        ];
        let blocked = lookahead > 1e-6
            && !Self::grid_escape_clear(grid, pos, yaw, check_pos, support_height_m);
        if blocked || self.escape_command(yaw, self.escape_world_dx, self.escape_world_dy).is_none() {
            if let Some(next) = self.select_next_after_progress(
                grid, pos, yaw, turn_probe, total_moved, yaw_speed, support_height_m,
            ) {
                self.begin_escape_leg(next, pos, false);
            } else if !turn_now_open && total_moved >= min_straight_finish {
                return self.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
            } else {
                return self.enter_rotate_phase(
                    grid, pos, yaw, base_step, max_yaw_rate, now_s, false, support_height_m,
                );
            }
        }
        self.escape_step_result(yaw)
    }

    #[allow(clippy::too_many_arguments)]
    fn step_rotate_phase(
        &mut self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
        turn_probe: f64,
        yaw_speed: f64,
        max_yaw_rate: f64,
        now_s: f64,
        linear_enabled: bool,
        support_height_m: f64,
    ) -> LtNavRecoveryStep {
        let delta = wrap_angle(yaw - self.last_yaw);
        self.last_yaw = yaw;
        // A counter-rotation undoes progress. Summing only positive deltas lets
        // oscillation or stationary odometry jitter complete an unexecuted turn.
        self.accumulated_angle += (self.dir as f64) * delta;
        if self.accumulated_angle >= 0.15 {
            self.moved_or_rotated = true;
        }

        let remaining = self.config.rotate_angle - self.accumulated_angle;
        let escaped_m = self.prior_escape_moved_m;
        let done_reason = if escaped_m >= 0.08 {
            LT_RECOVERY_REASON_ESCAPED_DONE
        } else {
            LT_RECOVERY_REASON_ROTATE_DONE
        };
        if remaining <= 0.02 {
            return self.finish_attempt(LT_RECOVERY_STATUS_DONE, done_reason);
        }

        let step_check = self.config.check_step.min(remaining).max(0.05);
        let turn_dur = (remaining / yaw_speed).clamp(0.0, 2.0);
        let next_step_clear =
            Self::grid_turn_clear(grid, pos, yaw, yaw + (self.dir as f64) * step_check, turn_dur);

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
            && Self::grid_escape_clear(grid, pos, yaw, ahead, support_height_m)
        {
            return self.finish_attempt(LT_RECOVERY_STATUS_DONE, done_reason);
        }

        let total_timeout = self.total_timeout_s();
        if now_s - self.phase_start_time_s >= self.config.timeout_s
            || now_s - self.start_time_s >= total_timeout
        {
            return self.finish_attempt(LT_RECOVERY_STATUS_TIMEOUT, LT_RECOVERY_REASON_ROTATE_TIMEOUT);
        }

        if !next_step_clear {
            // Only flip mid-turn if the opposite sweep genuinely clears past our starting
            // heading; checking just step_check would wag back into the angle we came from.
            let flip_probe = (self.accumulated_angle.max(0.0)
                + self.config.early_exit_angle_rad.max(step_check))
            .min(self.config.rotate_angle);
            let flip_dur = (flip_probe / yaw_speed).clamp(0.0, 2.0);
            if !self.flipped
                && Self::grid_turn_clear(
                    grid, pos, yaw, yaw - (self.dir as f64) * flip_probe, flip_dur,
                )
            {
                self.dir = -self.dir;
                self.flipped = true;
                self.accumulated_angle = 0.0;
            } else {
                // Resume linear escape if rotation stalled inside a slot before clearing an exit.
                self.bilateral_slot_escape |= Self::in_bilateral_slot(grid, pos, yaw, support_height_m);
                let max_escape_m = self.max_escape_m();
                if linear_enabled
                    && (!self.moved_or_rotated
                        || !Self::grid_escape_clear(grid, pos, yaw, ahead, support_height_m))
                    && escaped_m + 0.15 < max_escape_m
                    && now_s - self.start_time_s + 0.30 < total_timeout
                {
                    if self.bilateral_slot_escape {
                        self.tried_escape_dirs = [false; 8];
                    }
                    if let Some(cand) = self.select_escape_direction(
                        grid, pos, yaw, false, turn_probe, yaw_speed, support_height_m,
                    ) {
                        self.phase_start_time_s = now_s;
                        self.begin_escape_leg(cand, pos, false);
                        return self.escape_step_result(yaw);
                    }
                }
                if escaped_m >= 0.10 {
                    return self.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
                }
                let reason = if self.moved_or_rotated {
                    LT_RECOVERY_REASON_TURN_BLOCKED
                } else {
                    LT_RECOVERY_REASON_SURROUNDED_BLOCKED
                };
                return self.finish_attempt(LT_RECOVERY_STATUS_BLOCKED, reason);
            }
        }

        let wz = yaw_rate_command(&self.config, max_yaw_rate, remaining, self.dir);
        LtNavRecoveryStep {
            status: LT_RECOVERY_STATUS_RUNNING,
            phase: LT_RECOVERY_PHASE_ROTATE,
            reason_code: LT_RECOVERY_REASON_ROTATE_RUNNING,
            _pad: 0,
            cmd: LtNavTwist { vx: 0.0, vy: 0.0, wz },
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
            return LtNavRecoveryStep {
                status: LT_RECOVERY_STATUS_BLOCKED,
                phase: LT_RECOVERY_PHASE_IDLE,
                reason_code: LT_RECOVERY_REASON_INVALID_INPUT,
                _pad: 0,
                cmd: LtNavTwist::default(),
            };
        }
        if on_stair {
            return self.finish_attempt(
                LT_RECOVERY_STATUS_BLOCKED,
                LT_RECOVERY_REASON_SURROUNDED_BLOCKED,
            );
        }

        let yaw_speed = self.effective_yaw_speed(max_yaw_rate);
        let base_step = self.config.check_step.min(self.config.rotate_angle);
        let turn_probe = self
            .config
            .rotate_angle
            .min(base_step.max(self.config.early_exit_angle_rad.max(0.5 * PI)));
        self.escape_speed = if max_linear_speed.is_finite() && max_linear_speed > 0.0 {
            self.config.translation_speed.min(max_linear_speed)
        } else {
            self.config.translation_speed
        };
        let linear_enabled = self.escape_speed > 1e-6;

        if !self.active {
            if let Some(step) = self.start_attempt(
                grid, pos, yaw, base_step, turn_probe, yaw_speed, max_yaw_rate, now_s,
                linear_enabled, support_height_m,
            ) {
                return step;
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
            self.step_escape_phase(
                grid, pos, yaw, base_step, turn_probe, yaw_speed, max_yaw_rate, now_s,
                support_height_m,
            )
        } else {
            self.step_rotate_phase(
                grid, pos, yaw, turn_probe, yaw_speed, max_yaw_rate, now_s, linear_enabled,
                support_height_m,
            )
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
    blocked_accum_s: f64,
    last_tick_s: f64,
    was_blocked: bool,
    clear_since_s: f64,
    dynamic_pause_since_s: f64,
}

impl Default for BlockageGate {
    fn default() -> Self {
        Self {
            align_flip_dir: 0,
            blocked_accum_s: 0.0,
            last_tick_s: -1.0,
            was_blocked: false,
            clear_since_s: -1.0,
            dynamic_pause_since_s: -1.0,
        }
    }
}

impl BlockageGate {
    pub fn reset(&mut self) {
        self.align_flip_dir = 0;
        self.blocked_accum_s = 0.0;
        self.last_tick_s = -1.0;
        self.was_blocked = false;
        self.clear_since_s = -1.0;
        self.dynamic_pause_since_s = -1.0;
    }

    pub fn clear_blocked_timer(&mut self) {
        self.blocked_accum_s = 0.0;
        self.was_blocked = false;
        self.clear_since_s = -1.0;
        self.dynamic_pause_since_s = -1.0;
    }

    pub fn step(
        &mut self,
        input: &LtNavBlockageGateInput,
        turn_grid: Option<&ScanGridView<'_>>,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, turn_grid, plan_grid, route_xyz, false, None)
    }

    /// Run pure-yaw turn clearance and opposite-direction flip check without mutating timers.
    pub fn preview_align_turn(
        &mut self,
        input: &LtNavBlockageGateInput,
        turn_grid: Option<&ScanGridView<'_>>,
    ) -> (f64, bool) {
        self.eval_align_turn(input, turn_grid, false)
    }

    /// Step timer/escalation using a pre-safety `preview_align_turn` result so timers advance once.
    pub fn step_with_turn_preview(
        &mut self,
        input: &LtNavBlockageGateInput,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
        turn_preview: (f64, bool),
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, None, plan_grid, route_xyz, false, Some(turn_preview))
    }

    /// Escalate an already-confirmed blocked turn directly without synthesizing yaw velocity.
    pub fn step_turn_blocked(
        &mut self,
        input: &LtNavBlockageGateInput,
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, None, None, &[], true, None)
    }

    pub fn step_turn_blocked_with_grid(
        &mut self,
        input: &LtNavBlockageGateInput,
        pred_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        self.step_inner(input, pred_grid, pred_grid, route_xyz, true, None)
    }

    fn eval_align_turn(
        &mut self,
        input: &LtNavBlockageGateInput,
        turn_grid: Option<&ScanGridView<'_>>,
        force_turn_blocked: bool,
    ) -> (f64, bool) {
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
        (cmd_wz, align_turn_blocked)
    }

    fn step_inner(
        &mut self,
        input: &LtNavBlockageGateInput,
        turn_grid: Option<&ScanGridView<'_>>,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
        force_turn_blocked: bool,
        turn_preview: Option<(f64, bool)>,
    ) -> LtNavBlockageGateOutput {
        let (cmd_wz, align_turn_blocked) = match turn_preview {
            Some((wz, blocked)) if !force_turn_blocked => (if blocked { 0.0 } else { wz }, blocked),
            _ => self.eval_align_turn(input, turn_grid, force_turn_blocked),
        };

        let effective_near_field_stop = input.near_field_stop != 0 || align_turn_blocked;
        let body_speed = if input.body_velocity_valid != 0
            && input.body_vx.is_finite()
            && input.body_vy.is_finite()
        {
            input.body_vx.hypot(input.body_vy)
        } else {
            0.0
        };
        let decelerating = body_speed >= 0.20;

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

        const CLEAR_HOLD_DURING_ALIGN_S: f64 = 0.60;
        const CLEAR_HOLD_LINEAR_S: f64 = 0.25;
        const DYNAMIC_PAUSE_MAX_S: f64 = 4.0;
        let dynamic_blocking = input.prediction_count > 0
            && match plan_grid.or(turn_grid) {
                Some(g) => dynamic_blocks_corridor(g, input.robot_pos, input.robot_yaw, route_xyz),
                None => true,
            };
        let dynamic_pause_active = if dynamic_blocking {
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
            // Pause accumulated blockage while dynamic predictions are active up to DYNAMIC_PAUSE_MAX_S,
            // so passing actors yield smoothly while stalled dynamic actors cannot livelock replanning.
            self.was_blocked = false;
            self.clear_since_s = -1.0;
        } else if effective_near_field_stop && decelerating {
            self.clear_blocked_timer();
        } else if input.plan_ready != 0 && !align_turn_blocked {
            self.was_blocked = false;
            let stationary_align =
                input.execution_frozen != 0 && input.cmd_vx.hypot(input.cmd_vy) <= 1e-6;
            let moving_freely = !stationary_align && body_speed >= 0.20;
            if self.blocked_accum_s <= 0.0 || moving_freely {
                self.blocked_accum_s = 0.0;
                self.clear_since_s = -1.0;
            } else {
                let clear_hold_s = if stationary_align {
                    CLEAR_HOLD_DURING_ALIGN_S
                } else {
                    CLEAR_HOLD_LINEAR_S
                };
                // Require sustained unblocked motion (or real speed >= 0.20 m/s) before clearing
                // cumulative timer so brief LiDAR voxel flicker cannot wipe real blockage.
                if self.clear_since_s < 0.0 || ts < self.clear_since_s {
                    self.clear_since_s = ts;
                } else if ts.is_finite() && ts - self.clear_since_s >= clear_hold_s {
                    self.blocked_accum_s = 0.0;
                    self.clear_since_s = -1.0;
                }
            }
        } else if (input.local_plan_failed != 0 && input.plan_status != LT_LOCAL_PLAN_STATUS_NO_PATH)
            || align_turn_blocked
        {
            self.clear_since_s = -1.0;
            let dt = if self.was_blocked {
                raw_dt.clamp(0.0, 2.0)
            } else if self.last_tick_s >= 0.0 {
                raw_dt.clamp(0.0, 0.02)
            } else {
                0.0
            };
            self.blocked_accum_s += dt;
            self.was_blocked = true;
            let timeout_s = if align_turn_blocked {
                input.local_block_replan_timeout_s.min(0.6)
            } else {
                input.local_block_replan_timeout_s
            };
            if timeout_s > 0.0 && self.blocked_accum_s >= timeout_s {
                // Never stamp temporary blockage cylinders onto stairs; allow sustained
                // stair blockage to escape via unlocated replan/fail instead of deadlocking.
                if !align_turn_blocked && input.has_stair_override == 0 {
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
                    } else if input.has_reference_route != 0 {
                        if ts.is_finite() {
                            self.last_tick_s = ts;
                        }
                        out.action = LT_BLOCKAGE_ACTION_NEED_SPAN;
                        return out;
                    }
                }
                let stair_unstick = input.has_stair_override != 0
                    && self.blocked_accum_s >= (timeout_s * 2.5).max(3.5);
                if (input.has_stair_override == 0 || stair_unstick)
                    && (input.plan_status == LT_LOCAL_PLAN_STATUS_BLOCKED
                        || input.plan_status == LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
                        || align_turn_blocked)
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
        if align_turn_blocked {
            out.action = LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP;
        }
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
        if input.has_stair_override == 0 {
            if let Some(pg) = plan_grid {
                if let Some((center, radius)) =
                    pg.blocked_reference_span(input.robot_pos, route_xyz, input.voxel_resolution)
                {
                    self.clear_blocked_timer();
                    out.action = LT_BLOCKAGE_ACTION_REPLAN_LOCATED;
                    out.has_blocked_span = 1;
                    out.blocked_center = center;
                    out.blocked_radius_m = radius;
                    return out;
                }
            }
        }
        let stair_unstick = input.has_stair_override != 0
            && input.local_block_replan_timeout_s > 0.0
            && self.blocked_accum_s >= (input.local_block_replan_timeout_s * 2.5).max(3.5);
        if (input.has_stair_override == 0 || stair_unstick)
            && (input.plan_status == LT_LOCAL_PLAN_STATUS_BLOCKED
                || input.plan_status == LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP)
        {
            self.clear_blocked_timer();
            out.action = LT_BLOCKAGE_ACTION_REPLAN_STUCK;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};

    fn make_grid_with_predictions(
        inflated: &[u8],
        measured: &[u8],
        sx: i32,
        sy: i32,
        sz: i32,
        res: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        predictions: Vec<LtScanPrediction>,
    ) -> ScanGrid {
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: res,
            cylinder_offset: 0.23,
            cylinder_radius: 0.32,
            clearance_below: 0.25,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw,
            robot_pos,
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-(sx as f64) * res * 0.5, -(sy as f64) * res * 0.5, 0.0],
            aabb_max: [(sx as f64) * res * 0.5, (sy as f64) * res * 0.5, (sz as f64) * res],
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: inflated.as_ptr(),
            inflated_bytes: inflated.len(),
            measured_bits: measured.as_ptr(),
            measured_bytes: measured.len(),
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        ScanGrid::from_parts(&cfg, Vec::new(), predictions)
    }

    fn make_grid(
        inflated: &[u8],
        measured: &[u8],
        sx: i32,
        sy: i32,
        sz: i32,
        res: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
    ) -> ScanGrid {
        make_grid_with_predictions(inflated, measured, sx, sy, sz, res, robot_pos, robot_yaw, Vec::new())
    }

    fn paint_box(
        buf: &mut [u8],
        sx: i32,
        sy: i32,
        sz: i32,
        res: f64,
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
    ) {
        let ax = -(sx as f64) * res * 0.5;
        let ay = -(sy as f64) * res * 0.5;
        for z in 0..sz {
            let cz = (z as f64 + 0.5) * res;
            if cz < min_xyz[2] || cz > max_xyz[2] {
                continue;
            }
            for y in 0..sy {
                let cy = ay + (y as f64 + 0.5) * res;
                if cy < min_xyz[1] || cy > max_xyz[1] {
                    continue;
                }
                for x in 0..sx {
                    let cx = ax + (x as f64 + 0.5) * res;
                    if cx < min_xyz[0] || cx > max_xyz[0] {
                        continue;
                    }
                    let idx = ((z as usize) * (sy as usize) + (y as usize)) * (sx as usize)
                        + (x as usize);
                    buf[idx >> 3] |= 1u8 << (idx & 7);
                }
            }
        }
    }

    struct TestGrid {
        inf: Vec<u8>,
        meas: Vec<u8>,
        dims: (i32, i32, i32, f64),
    }

    impl TestGrid {
        fn new(sx: i32, sy: i32, sz: i32, res: f64) -> Self {
            let bytes = ((sx * sy * sz) as usize).div_ceil(8);
            Self {
                inf: vec![0u8; bytes],
                meas: vec![0u8; bytes],
                dims: (sx, sy, sz, res),
            }
        }

        fn wall(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> &mut Self {
            let (sx, sy, sz, res) = self.dims;
            paint_box(&mut self.inf, sx, sy, sz, res, min_xyz, max_xyz);
            self
        }

        fn meas_box(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> &mut Self {
            let (sx, sy, sz, res) = self.dims;
            paint_box(&mut self.meas, sx, sy, sz, res, min_xyz, max_xyz);
            self
        }

        fn bits(&self) -> ScanBitmaps<'_> {
            ScanBitmaps {
                inflated: &self.inf,
                measured: &self.meas,
            }
        }

        fn grid(&self, pos: [f64; 3], yaw: f64) -> ScanGrid {
            let (sx, sy, sz, res) = self.dims;
            make_grid(&self.inf, &self.meas, sx, sy, sz, res, pos, yaw)
        }

        fn grid_with(&self, pos: [f64; 3], yaw: f64, preds: Vec<LtScanPrediction>) -> ScanGrid {
            let (sx, sy, sz, res) = self.dims;
            make_grid_with_predictions(&self.inf, &self.meas, sx, sy, sz, res, pos, yaw, preds)
        }

        fn sim(
            &self,
            pos: [f64; 3],
            yaw: f64,
            goal: Option<[f64; 3]>,
            preds: &[LtScanPrediction],
            ticks: usize,
        ) -> SimStats {
            run_recovery_sim(&self.inf, &self.meas, self.dims, pos, yaw, goal, preds, ticks)
        }
    }

    // Verifies narrow U-pocket triggers Phase A backup (-X) above deadband then transitions to Rotate.
    // A tight pocket backs out first, then rotates toward the open side.
    #[test]
    fn pocket_escape() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        // Tight U-pocket facing +Y: walls at x=-0.45, x=+0.45, front y=+0.72 (inflated +0.10).
        tg.wall([-0.65, -0.55, 0.2], [-0.40, 0.85, 0.9])
            .wall([0.40, -0.55, 0.2], [0.65, 0.85, 0.9])
            .wall([-0.65, 0.62, 0.2], [0.65, 0.85, 0.9]);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let g0 = tg.grid([0.0, 0.0, 0.5], 0.5 * PI);
        let s0 = rec.step(Some(&g0.view(tg.bits())), [0.0, 0.0, 0.5], 0.5 * PI, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert_eq!(s0.reason_code, LT_RECOVERY_REASON_ESCAPE_RUNNING);
        assert!(s0.cmd.vx <= -0.18, "expected -X backup, got {}", s0.cmd.vx);

        // Once backed clear of the U-pocket walls (y = -1.2), turn opens and switches to Rotate.
        let g1 = tg.grid([0.0, -1.2, 0.5], 0.5 * PI);
        let s1 = rec.step(Some(&g1.view(tg.bits())), [0.0, -1.2, 0.5], 0.5 * PI, 0.8, 2.5, 0.5);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s1.phase, LT_RECOVERY_PHASE_ROTATE);
        assert!(s1.cmd.wz.abs() >= 0.35);
    }

    // Verifies static blockage timeout fires only when prediction_count == 0 and decelerated.
    // Holds while predictions exist; a static blockage escalates after the timeout.
    #[test]
    fn gate_escalation() {
        let mut gate = BlockageGate::default();
        let mut inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 1.0,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.5,
            plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
            local_plan_failed: 1,
            near_field_stop: 1,
            stair_ordinary: 1,
            prediction_count: 1,
            ..LtNavBlockageGateInput::default()
        };
        let o0 = gate.step(&inp, None, None, &[]);
        assert_eq!(o0.action, LT_BLOCKAGE_ACTION_CONTINUE);
        inp.timestamp_s = 3.0;
        let o1 = gate.step(&inp, None, None, &[]);
        assert_eq!(o1.action, LT_BLOCKAGE_ACTION_CONTINUE);

        // Clear prediction -> static timeout accumulates and triggers stuck escalation.
        inp.prediction_count = 0;
        inp.timestamp_s = 3.1;
        assert_eq!(gate.step(&inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        inp.timestamp_s = 4.2;
        assert_eq!(gate.step(&inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
    }

    // Transient narrow-corridor occlusion dwells briefly before failing and resumes escape once clear.
    #[test]
    fn surrounded_dwell_recovery() {
        let mut tg = TestGrid::new(80, 80, 20, 0.05);
        // Fully boxed in around origin (0, 0).
        tg.wall([-0.65, -0.65, 0.2], [0.65, 0.65, 0.9]);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let g_boxed = tg.grid([0.0, 0.0, 0.5], 0.0);
        let s0 = rec.step(Some(&g_boxed.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.cmd.vx, 0.0);
        assert_eq!(s0.cmd.wz, 0.0);

        // Persistently boxed past SURROUNDED_DWELL_S -> reports SURROUNDED_BLOCKED.
        let mut rec_blocked = RotateRecovery::new(LtNavRecoveryConfig::default());
        let _ = rec_blocked.step(Some(&g_boxed.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        let s_end = rec_blocked.step(Some(&g_boxed.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 2.0, 0.5);
        assert_eq!(s_end.status, LT_RECOVERY_STATUS_BLOCKED);
        assert_eq!(s_end.reason_code, LT_RECOVERY_REASON_SURROUNDED_BLOCKED);

        // Next scan clears -X exit within dwell window -> immediately resumes linear escape.
        tg.inf.fill(0);
        tg.wall([-0.65, -0.65, 0.2], [0.65, -0.40, 0.9])
            .wall([-0.65, 0.40, 0.2], [0.65, 0.65, 0.9])
            .wall([0.40, -0.65, 0.2], [0.65, 0.65, 0.9]);
        let g_open = tg.grid([0.0, 0.0, 0.5], 0.0);
        let s1 = rec.step(Some(&g_open.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.2, 0.5);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s1.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(s1.cmd.vx <= -0.18, "expected -X backup after clear, got {}", s1.cmd.vx);
    }

    // Blocked rotation inside a slot resumes backing out rather than quitting early at the mouth.
    #[test]
    fn blocked_rotate_resumes_escape() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        // Inflated tight slot (±0.58 m walls - 0.40 m inflation = ±0.18 m), open toward -X.
        tg.wall([-0.35, -0.50, 0.2], [0.85, -0.18, 0.9])
            .wall([-0.35, 0.18, 0.2], [0.85, 0.50, 0.9])
            .wall([0.35, -0.50, 0.2], [0.85, 0.50, 0.9]);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        // Simulate starting inside ROTATE at x = -0.15 after prior 0.40 m backup.
        rec.active = true;
        rec.phase = LT_RECOVERY_PHASE_ROTATE;
        rec.prior_escape_moved_m = 0.40;
        rec.start_time_s = 1.0;
        rec.phase_start_time_s = 2.0;
        rec.last_yaw = 0.0;
        rec.dir = 1;
        rec.flipped = true;

        // Step rotation until +dir hits right/left wall, flips, hits opposite wall, and resumes -X escape.
        let mut yaw = 0.0_f64;
        let mut t = 2.0_f64;
        let mut resumed_step = None;
        for _ in 0..20 {
            let g_mouth = tg.grid([-0.15, 0.0, 0.5], yaw);
            let step = rec.step(Some(&g_mouth.view(tg.bits())), [-0.15, 0.0, 0.5], yaw, 0.8, t, 0.5);
            assert_eq!(step.status, LT_RECOVERY_STATUS_RUNNING);
            if step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE {
                resumed_step = Some(step);
                break;
            }
            yaw += step.cmd.wz * 0.25;
            t += 0.25;
        }
        let step = resumed_step.expect("blocked ROTATE should resume ESCAPE_TRANSLATE");
        assert!(step.cmd.vx <= -0.18, "expected -X resume, got {}", step.cmd.vx);
    }

    // Robot parked close to one wall sidesteps away to open a safe in-place turn.
    #[test]
    fn wall_sidestep_opens_turn() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        // Inflated left wall at y >= +0.18 blocks 90 deg turn; right side (-Y) is open.
        tg.wall([-2.0, 0.18, 0.2], [2.0, 0.80, 0.9]);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([-0.8, 0.0, 0.5]));
        let g0 = tg.grid([0.0, 0.0, 0.5], 0.0);
        let s0 = rec.step(Some(&g0.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(
            s0.cmd.vy <= -0.10,
            "expected escape moving right (-Y) away from left wall, got {:?}",
            s0.cmd
        );

        // A platform without lateral drive must select a clear longitudinal leg
        // instead of repeatedly asking its command owner to execute a sidestep.
        let mut straight = RotateRecovery::new(LtNavRecoveryConfig::default());
        straight.set_drive(&crate::nav_gates::ActuatorModel::default(), 0.0);
        straight.set_goal_hint(Some([-0.8, 0.0, 0.5]));
        let back = straight.step(Some(&g0.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert!(back.cmd.vx < -0.1 && back.cmd.vy == 0.0, "{:?}", back.cmd);

        // After following the commanded escape for 0.30 m, turn opens and recovery rotates.
        let spd = s0.cmd.vx.hypot(s0.cmd.vy);
        let p1 = [0.30 * s0.cmd.vx / spd, 0.30 * s0.cmd.vy / spd, 0.5];
        let g1 = tg.grid(p1, 0.0);
        let s1 = rec.step(Some(&g1.view(tg.bits())), p1, 0.0, 0.8, 2.2, 0.5);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s1.phase, LT_RECOVERY_PHASE_ROTATE);
        assert!(s1.cmd.wz.abs() >= 0.35);
    }

    #[test]
    fn escape_follows_checked_path() {
        let (sx, sy, sz, res) = (100, 100, 20, 0.05);
        let mut inf = vec![0u8; 100 * 100 * 20 / 8];
        let meas = vec![0u8; inf.len()];
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [2.0, 0.8, 0.9]);
        // The front cylinder clears this corner at -45 degrees but hits at -24 degrees.
        paint_box(&mut inf, sx, sy, sz, res, [0.40, -0.12, 0.2], [0.55, 0.12, 0.9]);
        let p = [0.0, 0.0, 0.5];
        let grid = make_grid(&inf, &meas, sx, sy, sz, res, p, 0.0);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        let drive = crate::nav_gates::ActuatorModel::default();
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig {
            translation_speed: 0.42,
            ..Default::default()
        });
        rec.set_drive(&drive, 0.28);
        rec.set_goal_hint(Some([0.8, -0.8, 0.5]));
        let step = rec.step(Some(&view), p, 0.0, 0.8, 1.0, 0.42);
        assert_eq!(step.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        let [x, y, _] = drive.effective_twist([step.cmd.vx, step.cmd.vy, 0.0]);
        let d = x.hypot(y);
        assert!(x > 0.0 && y < 0.0, "{:?}", step.cmd);
        let target = [0.25 * x / d, 0.25 * y / d, p[2]];
        assert!(view.escape_clear_supported(p, 0.0, target, 0.38), "{target:?}");
        assert!((x + y).abs() < 1e-6, "executed velocity {x}, {y}");
        assert!(step.cmd.vy.abs() <= 0.28 && step.cmd.vx.hypot(step.cmd.vy) <= 0.42);
    }

    #[test]
    fn escape_rechecks_speed_limit() {
        let (sx, sy, sz, res) = (100, 100, 20, 0.05);
        let mut inf = vec![0u8; 100 * 100 * 20 / 8];
        let meas = vec![0u8; inf.len()];
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [2.0, 0.8, 0.9]);
        let p = [0.0, 0.0, 0.5];
        let grid = make_grid(&inf, &meas, sx, sy, sz, res, p, 0.0);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        let drive = ActuatorModel::default();
        for limit in [0.20, 0.43] {
            let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
            rec.set_goal_hint(Some([-0.8, 0.0, 0.5]));
            rec.set_drive(&drive, 0.35);
            let start = rec.step(Some(&view), p, 0.0, 0.8, 1.0, 0.5);
            assert!(start.cmd.vy < -0.1);
            // The reduced lateral cap is in or near the gait deadband. A straight
            // retreat is still available within the original escape timeout.
            rec.set_drive(&drive, (0.35_f64 * limit).max(0.12));
            let retry = rec.step(Some(&view), p, 0.0, 0.8, 1.1, limit);
            assert!(retry.cmd.vx < -0.1 && retry.cmd.vy == 0.0, "{limit} {retry:?}");
            assert!(retry.cmd.vx.abs() <= limit);
        }
    }

    #[test]
    fn rotation_needs_net_progress() {
        let empty = vec![0u8; 100 * 100 * 20 / 8];
        let pos = [0.0, 0.0, 0.5];
        let grid = make_grid(&empty, &empty, 100, 100, 20, 0.05, pos, 0.0);
        let view = grid.view(ScanBitmaps { inflated: &empty, measured: &empty });
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        // Small attitude oscillations with no net turn must not complete recovery.
        for k in 0..32 {
            let yaw = if k % 2 == 0 { 0.0 } else { 0.05 };
            let s = rec.step(Some(&view), pos, yaw, 0.8, 1.0 + 0.1 * k as f64, 0.5);
            assert_eq!(s.status, LT_RECOVERY_STATUS_RUNNING, "tick {k}");
        }
    }

    // Sustained narrow corridor with behind-robot close goal backs toward goal and caps extension.
    #[test]
    fn corridor_behind_goal_backs() {
        let (sx, sy, sz, res) = (100, 100, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        // Both walls at y = +/-0.18 across x in [-2.0, +2.0]; body fits along X, cannot spin.
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [2.0, 0.80, 0.9]);
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, -0.80, 0.2], [2.0, -0.18, 0.9]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([-0.65, 0.0, 0.5]));
        let g0 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
        let s0 = rec.step(Some(&g0.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(s0.cmd.vx <= -0.18, "expected -X toward behind goal, got {:?}", s0.cmd);

        // A slide in the opposite direction cannot count as an executed backup.
        let mut slipping = rec.clone();
        let wrong = [0.16, 0.0, 0.5];
        let drift = make_grid(&inf, &meas, sx, sy, sz, res, wrong, 0.0);
        let failed = slipping.step(Some(&drift.view(bits)), wrong, 0.0, 0.8, 22.0, 0.5);
        assert_eq!(failed.status, LT_RECOVERY_STATUS_TIMEOUT);

        // Once arrived at the behind goal (-0.65), recovery finishes instead of overshooting.
        let g1 = make_grid(&inf, &meas, sx, sy, sz, res, [-0.65, 0.0, 0.5], 0.0);
        let s1 = rec.step(Some(&g1.view(bits)), [-0.65, 0.0, 0.5], 0.0, 0.8, 3.0, 0.5);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_DONE);
        assert_eq!(s1.reason_code, LT_RECOVERY_REASON_ESCAPE_DONE);
    }

    // Narrow corridor that opens into a wide bay just ahead steps forward to open a 180 deg turn.
    #[test]
    fn corridor_front_bay_opens_turn() {
        let (sx, sy, sz, res) = (100, 100, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        // Narrow walls flank the robot up to x = +0.25; x >= +0.55 is a wide open bay.
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.18, 0.2], [0.25, 0.80, 0.9]);
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, -0.80, 0.2], [0.25, -0.18, 0.9]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([-1.8, 0.0, 0.5]));
        let g0 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
        let s0 = rec.step(Some(&g0.view(bits)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(
            s0.cmd.vx >= 0.18,
            "expected +X step into front turning bay, got {:?}",
            s0.cmd
        );

        // Once inside the wide front bay, turn opens and recovery rotates toward the goal.
        let g1 = make_grid(&inf, &meas, sx, sy, sz, res, [0.65, 0.0, 0.5], 0.0);
        let s1 = rec.step(Some(&g1.view(bits)), [0.65, 0.0, 0.5], 0.0, 0.8, 3.0, 0.5);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s1.phase, LT_RECOVERY_PHASE_ROTATE);
        assert!(s1.cmd.wz.abs() >= 0.35);
    }

    // Turn-blocked pure-yaw alignment escalates promptly (<= 0.6 s) without stalling 1.5 s.
    #[test]
    fn turn_block_fast_timeout() {
        let (sx, sy, sz, res) = (80, 80, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        paint_box(&mut inf, sx, sy, sz, res, [-1.5, 0.18, 0.2], [1.5, 0.80, 0.9]);
        paint_box(&mut inf, sx, sy, sz, res, [-1.5, -0.80, 0.2], [1.5, -0.18, 0.9]);
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let grid = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
        let view = grid.view(bits);

        let mut gate = BlockageGate::default();
        let mut inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 1.5,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.8,
            direction_error: PI,
            heading_error_rad: PI,
            robot_pos: [0.0, 0.0, 0.5],
            robot_yaw: 0.0,
            cmd_wz: 1.0,
            plan_status: LT_LOCAL_PLAN_STATUS_READY,
            plan_ready: 1,
            stair_ordinary: 1,
            execution_frozen: 1,
            ..LtNavBlockageGateInput::default()
        };
        let o0 = gate.step(&inp, Some(&view), Some(&view), &[]);
        assert_eq!(o0.action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);

        inp.timestamp_s = 1.65;
        let o1 = gate.step(&inp, Some(&view), Some(&view), &[]);
        assert_eq!(o1.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
    }

    // Confirmed turn-blocked stop never synthesizes yaw velocity and escalates within 0.6 s.
    #[test]
    fn turn_block_keeps_zero_wz() {
        let mut gate = BlockageGate::default();
        let mut inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 1.5,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.785,
            direction_error: 1.0,
            heading_error_rad: 1.0,
            cmd_wz: 0.0,
            plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
            plan_ready: 0,
            local_plan_failed: 1,
            near_field_stop: 1,
            stair_ordinary: 1,
            ..LtNavBlockageGateInput::default()
        };
        let o0 = gate.step_turn_blocked_with_grid(&inp, None, &[]);
        assert_eq!(o0.action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);
        assert_eq!(o0.align_turn_blocked, 1);
        assert_eq!(o0.cmd_wz, 0.0);

        inp.timestamp_s = 1.65;
        let o1 = gate.step_turn_blocked_with_grid(&inp, None, &[]);
        assert_eq!(o1.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
        assert_eq!(o1.cmd_wz, 0.0);
    }

    // Front wall with open left/right turn space rotates in place toward the clearer side first.
    #[test]
    fn front_wall_rotates_first() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        // Front wall at x in [0.42, 0.90]; closer left wall (+Y >= 0.65) leaves right (-Y) wider.
        tg.wall([0.42, -1.5, 0.2], [0.90, 1.5, 0.9])
            .wall([-1.5, 0.65, 0.2], [0.90, 1.5, 0.9]);
        let grid = tg.grid([0.0, 0.0, 0.5], 0.0);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([3.0, 0.0, 0.5]));
        let s0 = rec.step(Some(&grid.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ROTATE);
        assert_eq!(s0.cmd.vx, 0.0);
        assert_eq!(s0.cmd.vy, 0.0);
        assert!(s0.cmd.wz <= -0.35, "expected right turn into open -Y exit, got {}", s0.cmd.wz);
    }

    // Grazing a front-left obstacle margin sidesteps right instead of blindly reversing -X.
    #[test]
    fn margin_grazing_sidesteps() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        // Box overlaps front-left inflated boundary cell at (+0.23, 0.0), leaving -Y and -X departure clear.
        tg.wall([0.18, 0.01, 0.2], [0.85, 0.85, 0.9]);
        let grid = tg.grid([0.0, 0.0, 0.5], 0.0);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([3.0, 0.0, 0.5]));
        let s0 = rec.step(Some(&grid.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(s0.cmd.vy <= -0.12, "expected right sidestep (-Y), got {:?}", s0.cmd);
        assert!(s0.cmd.vx > -0.10, "expected no blind -X reverse, got {:?}", s0.cmd);
    }

    // One-sided narrow blockage caps linear backup at <= 0.70 m rather than reversing 3.0 m.
    #[test]
    fn open_side_caps_reverse() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        // Left wall only (y >= 0.18), right side (-Y) is open so robot is NOT in a bilateral slot.
        tg.wall([-2.0, 0.18, 0.2], [2.0, 0.90, 0.9]);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.active = true;
        rec.phase = LT_RECOVERY_PHASE_ESCAPE_TRANSLATE;
        rec.start_time_s = 1.0;
        rec.phase_start_time_s = 1.0;
        rec.escape_start_pos = [0.0, 0.0, 0.5];
        rec.escape_world_dx = -1.0;
        rec.escape_world_dy = 0.0;
        rec.escape_target_dist_m = 0.35;
        rec.tried_escape_dirs[7] = true;

        // After 0.70 m of reverse, non-bilateral cap ends extension (transitions rather than extending to 3.0 m).
        let pos = [-0.72, 0.0, 0.5];
        let g = tg.grid(pos, 0.0);
        let s = rec.step(Some(&g.view(tg.bits())), pos, 0.0, 0.8, 3.0, 0.5);
        assert_ne!(s.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE, "expected cap <= 0.70 m to stop linear reverse");
    }

    // Completing a full escape leg advances escape_shift rather than resetting retry rotation to index 0.
    #[test]
    fn retry_rotates_escape_dir() {
        let tg = TestGrid::new(100, 100, 20, 0.05);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let g = tg.grid([0.0, 0.0, 0.5], 0.0);

        rec.prior_escape_moved_m = 0.35;
        let done = rec.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
        assert_eq!(done.status, LT_RECOVERY_STATUS_DONE);
        assert_eq!(rec.escape_shift, 1);

        // Second attempt at the same pose picks a lateral/oblique direction rather than repeating 180-deg.
        let s1 = rec.step(Some(&g.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 2.0, 0.5);
        assert_eq!(s1.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        let first_dir = rec.last_escape_dir_idx;
        rec.prior_escape_moved_m = 0.35;
        let _ = rec.finish_attempt(LT_RECOVERY_STATUS_DONE, LT_RECOVERY_REASON_ESCAPE_DONE);
        assert_eq!(rec.escape_shift, 2);
        let s2 = rec.step(Some(&g.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 4.0, 0.5);
        assert_eq!(s2.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert_ne!(rec.last_escape_dir_idx, first_dir);
    }

    struct SimStats {
        status: i32,
        reason_code: i32,
        saw_escape: bool,
        saw_rotate: bool,
        min_x: f64,
        max_x: f64,
        min_y: f64,
        max_y: f64,
        final_pos: [f64; 3],
        final_yaw: f64,
        ticks: usize,
    }

    // Closed-loop kinematic simulator integrating Twist output tick-by-tick.
    fn run_recovery_sim(
        inf: &[u8],
        meas: &[u8],
        dims: (i32, i32, i32, f64),
        start_pos: [f64; 3],
        start_yaw: f64,
        goal_hint: Option<[f64; 3]>,
        predictions: &[LtScanPrediction],
        max_ticks: usize,
    ) -> SimStats {
        let (sx, sy, sz, res) = dims;
        let bits = ScanBitmaps {
            inflated: inf,
            measured: meas,
        };
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(goal_hint);
        let mut pos = start_pos;
        let mut yaw = start_yaw;
        let dt = 0.10_f64;
        let mut t = 1.0_f64;
        let mut stats = SimStats {
            status: LT_RECOVERY_STATUS_IDLE,
            reason_code: LT_RECOVERY_REASON_IDLE,
            saw_escape: false,
            saw_rotate: false,
            min_x: pos[0],
            max_x: pos[0],
            min_y: pos[1],
            max_y: pos[1],
            final_pos: pos,
            final_yaw: yaw,
            ticks: 0,
        };

        for tick in 0..max_ticks {
            let g = make_grid_with_predictions(
                inf,
                meas,
                sx,
                sy,
                sz,
                res,
                pos,
                yaw,
                predictions.to_vec(),
            );
            let step = rec.step(Some(&g.view(bits)), pos, yaw, 0.8, t, 0.5);
            stats.ticks = tick + 1;
            stats.status = step.status;
            stats.reason_code = step.reason_code;
            if step.phase == LT_RECOVERY_PHASE_ESCAPE_TRANSLATE {
                stats.saw_escape = true;
            }
            if step.phase == LT_RECOVERY_PHASE_ROTATE {
                stats.saw_rotate = true;
            }
            if step.status != LT_RECOVERY_STATUS_RUNNING {
                break;
            }
            let c = yaw.cos();
            let s = yaw.sin();
            pos[0] += (c * step.cmd.vx - s * step.cmd.vy) * dt;
            pos[1] += (s * step.cmd.vx + c * step.cmd.vy) * dt;
            yaw = wrap_angle(yaw + step.cmd.wz * dt);
            stats.min_x = stats.min_x.min(pos[0]);
            stats.max_x = stats.max_x.max(pos[0]);
            stats.min_y = stats.min_y.min(pos[1]);
            stats.max_y = stats.max_y.max(pos[1]);
            t += dt;
        }
        stats.final_pos = pos;
        stats.final_yaw = yaw;
        stats
    }

    // Closed-loop front wall + tighter left side rotates right via pure yaw without reversing.
    #[test]
    fn closed_loop_front_wall_turn() {
        let mut tg = TestGrid::new(120, 120, 20, 0.05);
        tg.wall([0.42, -1.5, 0.2], [0.90, 1.5, 0.9])
            .wall([-1.5, 0.65, 0.2], [0.90, 1.5, 0.9]);
        let st = tg.sim([0.0, 0.0, 0.5], 0.0, Some([3.0, 0.0, 0.5]), &[], 80);
        assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
        assert_eq!(st.reason_code, LT_RECOVERY_REASON_ROTATE_DONE);
        assert!(st.saw_rotate && !st.saw_escape);
        assert!(st.min_x >= -0.01, "expected zero backup, min_x={}", st.min_x);
        assert!(st.final_yaw <= -0.55, "expected right turn into open -Y, yaw={}", st.final_yaw);
    }

    // Closed-loop wall graze sidesteps right (-Y), clears obstacle margin, rotates, and finishes.
    #[test]
    fn closed_loop_wall_graze_escape() {
        let mut tg = TestGrid::new(120, 120, 20, 0.05);
        tg.wall([0.18, 0.01, 0.2], [0.85, 0.85, 0.9]);
        let st = tg.sim([0.0, 0.0, 0.5], 0.0, Some([3.0, 0.0, 0.5]), &[], 120);
        assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
        assert!(st.saw_escape && st.saw_rotate);
        assert!(st.min_y <= -0.15, "expected -Y or -45 deg sidestep, min_y={}", st.min_y);
        assert!(st.min_x >= -0.15, "expected minimal reverse, min_x={}", st.min_x);
    }

    // Closed-loop deep tight U-pocket backs straight out, then rotates cleanly once past the mouth.
    #[test]
    fn closed_loop_u_pocket_escape() {
        let mut tg = TestGrid::new(120, 120, 20, 0.05);
        tg.wall([-1.10, 0.18, 0.2], [0.85, 0.80, 0.9])
            .wall([-1.10, -0.80, 0.2], [0.85, -0.18, 0.9])
            .wall([0.35, -0.80, 0.2], [0.85, 0.80, 0.9])
            .meas_box([-1.10, 0.50, 0.2], [0.85, 0.80, 0.9])
            .meas_box([-1.10, -0.80, 0.2], [0.85, -0.50, 0.9])
            .meas_box([0.67, -0.80, 0.2], [0.85, 0.80, 0.9]);
        let st = tg.sim([0.0, 0.0, 0.5], 0.0, Some([2.0, 1.5, 0.5]), &[], 200);
        assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
        assert_eq!(st.reason_code, LT_RECOVERY_REASON_ESCAPED_DONE);
        assert!(st.saw_escape && st.saw_rotate);
        assert!(st.min_x <= -1.00, "expected full pocket backup, min_x={}", st.min_x);
        assert!(st.max_y.abs() <= 0.22 && st.min_y.abs() <= 0.22, "expected centered backup, y=[{}, {}]", st.min_y, st.max_y);
    }

    // Closed-loop narrow corridor with open front bay steps forward (+X) to turn instead of backing out.
    #[test]
    fn closed_loop_front_bay_turn() {
        let mut tg = TestGrid::new(120, 120, 20, 0.05);
        tg.wall([-2.0, 0.18, 0.2], [0.25, 0.80, 0.9])
            .wall([-2.0, -0.80, 0.2], [0.25, -0.18, 0.9]);
        let st = tg.sim([0.0, 0.0, 0.5], 0.0, Some([-1.8, 0.0, 0.5]), &[], 140);
        assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
        assert!(st.saw_escape && st.saw_rotate);
        assert!(st.max_x >= 0.35, "expected +X step into front bay, max_x={}", st.max_x);
        assert!(st.min_x >= -0.05, "expected no reverse down corridor, min_x={}", st.min_x);
    }

    // Dynamic predicted obstacle in right (-Y) aisle vetoes -Y sidestep away from a left wall.
    #[test]
    fn closed_loop_dynamic_veto() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        tg.wall([-2.0, 0.18, 0.2], [2.0, 0.80, 0.9]);
        let preds = vec![LtScanPrediction {
            start_x: 0.0,
            start_y: -0.35,
            end_x: 0.35,
            end_y: -0.35,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.2,
        }];
        let g = tg.grid_with([0.0, 0.0, 0.5], 0.0, preds);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([2.0, 0.0, 0.5]));
        let s0 = rec.step(Some(&g.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(s0.cmd.vy >= -0.05, "expected dynamic prediction to veto -Y sidestep, got {:?}", s0.cmd);
    }

    // Closed-loop front wall + left wall + rear drop-off hazard escapes right without backing off cliff.
    #[test]
    fn closed_loop_rear_cliff_veto() {
        let mut tg = TestGrid::new(120, 120, 20, 0.05);
        // Front wall, left wall, and inflated rear hazard/cliff band behind robot (x in [-1.20, -0.38]).
        tg.wall([0.42, -1.5, 0.2], [0.90, 1.5, 0.9])
            .wall([-2.0, 0.18, 0.2], [0.90, 1.5, 0.9])
            .wall([-1.20, -1.5, 0.2], [-0.38, 1.5, 0.9]);
        let st = tg.sim([0.0, 0.0, 0.5], 0.0, Some([3.0, 0.0, 0.5]), &[], 120);
        assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
        assert!(st.min_x >= -0.05, "must never back toward rear hazard, min_x={}", st.min_x);
        assert!(st.min_y <= -0.18, "expected safe -Y sidestep, min_y={}", st.min_y);
    }

    // Off-center front-left goal hint with blocked left aisle still turns right into the open aisle.
    #[test]
    fn closed_loop_offcenter_wall_turn() {
        let mut tg = TestGrid::new(120, 120, 20, 0.05);
        tg.wall([0.42, -1.5, 0.2], [0.90, 1.5, 0.9])
            .wall([-1.5, 0.65, 0.2], [0.90, 1.5, 0.9]);
        let st = tg.sim([0.0, 0.0, 0.5], 0.0, Some([2.5, 0.95, 0.5]), &[], 80);
        assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
        assert_eq!(st.reason_code, LT_RECOVERY_REASON_ROTATE_DONE);
        assert!(st.final_yaw <= -0.55, "expected right turn into only open exit (-Y), yaw={}", st.final_yaw);
    }

    // Hitting a side wall mid-rotation inside a tight slot transitions straight to
    // linear escape instead of flipping dir=-dir and wagging into the opposite wall.
    #[test]
    fn mid_turn_blocked_skips_wag() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        tg.wall([-0.50, -0.50, 0.2], [0.85, -0.16, 0.9])
            .wall([-0.50, 0.16, 0.2], [0.85, 0.50, 0.9])
            .wall([0.35, -0.50, 0.2], [0.85, 0.50, 0.9]);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.active = true;
        rec.phase = LT_RECOVERY_PHASE_ROTATE;
        rec.start_time_s = 1.0;
        rec.phase_start_time_s = 1.0;
        rec.last_yaw = 0.50;
        rec.accumulated_angle = 0.75;
        rec.dir = 1;
        rec.flipped = false;

        // At yaw=0.55: +0.25 (0.80) hits +0.16 wall, -0.25 (0.30) is clear (old code wagged back),
        // while -flip_probe (-0.85) hits -0.16 wall -> skips wag and backs out directly.
        let g = tg.grid([0.0, 0.0, 0.5], 0.55);
        let step = rec.step(Some(&g.view(tg.bits())), [0.0, 0.0, 0.5], 0.55, 0.8, 1.8, 0.5);
        assert_eq!(step.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(
            step.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE,
            "should skip pointless reverse wag and escape-translate directly, got {:?}",
            step
        );
        assert!(step.cmd.vx <= -0.18, "expected -X backup, got {:?}", step.cmd);
    }

    // Brief clear ticks during stationary alignment must not reset cumulative blockage indefinitely.
    #[test]
    fn turn_block_flicker_escalates() {
        let mut gate = BlockageGate::default();
        let mut inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 0.4,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.8,
            plan_status: LT_LOCAL_PLAN_STATUS_READY,
            plan_ready: 1,
            stair_ordinary: 1,
            execution_frozen: 1,
            cmd_wz: 0.8,
            ..LtNavBlockageGateInput::default()
        };
        assert_eq!(gate.step_turn_blocked_with_grid(&inp, None, &[]).action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);
        inp.timestamp_s = 1.25;
        assert_eq!(gate.step_turn_blocked_with_grid(&inp, None, &[]).action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);
        let dims = (60, 60, 20, 0.05);
        let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let open_grid = make_grid(&inf, &meas, dims.0, dims.1, dims.2, dims.3, [0.0, 0.0, 0.5], 0.0);
        inp.robot_pos = [0.0, 0.0, 0.5];
        inp.timestamp_s = 1.27;
        assert_eq!(gate.step(&inp, Some(&open_grid.view(bits)), None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        inp.timestamp_s = 1.29;
        assert_eq!(gate.step_turn_blocked_with_grid(&inp, None, &[]).action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);
        inp.timestamp_s = 1.49;
        assert_eq!(gate.step_turn_blocked_with_grid(&inp, None, &[]).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
    }

    // Angled inside a U-pocket with forward goal must snake out (-X) instead of yo-yoing back +X.
    #[test]
    fn angled_pocket_no_yoyo() {
        let mut tg = TestGrid::new(120, 120, 20, 0.05);
        tg.wall([-1.10, 0.25, 0.2], [0.85, 0.80, 0.9])
            .wall([-1.10, -0.80, 0.2], [0.85, -0.25, 0.9])
            .wall([0.35, -0.80, 0.2], [0.85, 0.80, 0.9])
            .meas_box([-1.10, 0.57, 0.2], [0.85, 0.80, 0.9])
            .meas_box([-1.10, -0.80, 0.2], [0.85, -0.57, 0.9])
            .meas_box([0.67, -0.80, 0.2], [0.85, 0.80, 0.9]);
        let st = tg.sim([0.0, 0.0, 0.5], 0.45, Some([2.0, -1.8, 0.5]), &[], 220);
        assert_eq!(st.status, LT_RECOVERY_STATUS_DONE);
        assert!(st.min_x <= -1.00, "expected full angled pocket exit, min_x={}", st.min_x);
        assert!(st.max_x <= 0.10, "must not reverse +X back into dead-end, max_x={}", st.max_x);
    }

    // 1-2 ticks of 20 ms linear flicker must preserve blocked_since_s, while sustained clear
    // motion (>= 0.25 s) or real speed (>= 0.20 m/s) clears the timer cleanly.
    #[test]
    fn linear_flicker_preserves_blockage_timer() {
        let mut gate = BlockageGate::default();
        let blocked_inp = |t: f64| LtNavBlockageGateInput {
            timestamp_s: t,
            local_block_replan_timeout_s: 1.0,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.8,
            plan_status: LT_LOCAL_PLAN_STATUS_BLOCKED,
            plan_ready: 0,
            local_plan_failed: 1,
            stair_ordinary: 1,
            body_velocity_valid: 1,
            body_vx: 0.02,
            ..LtNavBlockageGateInput::default()
        };
        let clear_inp = |t: f64, body_vx: f64| LtNavBlockageGateInput {
            timestamp_s: t,
            local_block_replan_timeout_s: 1.0,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.8,
            plan_status: LT_LOCAL_PLAN_STATUS_READY,
            plan_ready: 1,
            local_plan_failed: 0,
            stair_ordinary: 1,
            cmd_vx: 0.15,
            body_velocity_valid: 1,
            body_vx,
            ..LtNavBlockageGateInput::default()
        };

        // Accumulate static blockage from t = 1.0, then inject 2 x 20 ms clear flicker ticks.
        assert_eq!(gate.step(&blocked_inp(1.00), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&blocked_inp(1.50), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&clear_inp(1.52, 0.04), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&clear_inp(1.54, 0.04), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&blocked_inp(1.56), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        // Must escalate once cumulative blocked time reaches 1.0 s (0.50 + 0.02 + 0.50 = 1.02 s).
        assert_eq!(gate.step(&blocked_inp(2.06), None, None, &[]).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);

        // Sustained clear motion >= 0.25 s resets accumulated blockage timer.
        assert_eq!(gate.step(&blocked_inp(3.00), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&clear_inp(3.40, 0.05), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&clear_inp(3.66, 0.05), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&blocked_inp(4.05), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);

        // Real physical speed >= 0.20 m/s clears blockage timer immediately.
        assert_eq!(gate.step(&blocked_inp(5.00), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&clear_inp(5.50, 0.24), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&blocked_inp(6.05), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
    }

    // Stair context vetoes lateral escape / broadside rotation immediately with zero velocity.
    #[test]
    fn stair_context_blocks_rotate_recovery() {
        let tg = TestGrid::new(80, 80, 20, 0.05);
        let g = tg.grid([0.0, 0.0, 0.5], 0.0);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let st = rec.step_with_context(Some(&g.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5, 0.38, true);
        assert_eq!(st.status, LT_RECOVERY_STATUS_BLOCKED);
        assert_eq!(st.cmd, LtNavTwist::default());
        assert!(!rec.active());
    }

    // Observed floor cliff vetoes backing off ledge, and dynamic-only surround dwells past 0.80 s.
    #[test]
    fn cliff_ledge_vetoed_and_dynamic_dwell() {
        let mut tg = TestGrid::new(100, 100, 20, 0.05);
        // Floor observed for x >= 0.0 only; x < 0.0 is an unobserved cliff drop.
        // Left wall + front wall leave right (-Y) and rear (-X cliff) statically open.
        tg.meas_box([0.0, -2.0, 0.05], [2.0, 2.0, 0.18])
            .wall([-2.0, 0.18, 0.2], [2.0, 0.80, 0.9])
            .wall([0.35, -2.0, 0.2], [0.90, 2.0, 0.9]);
        let g = tg.grid([0.0, 0.0, 0.5], 0.0);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        rec.set_goal_hint(Some([-1.5, 0.0, 0.5]));
        let s0 = rec.step_with_context(Some(&g.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5, 0.38, false);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(
            s0.cmd.vx >= -0.05 && s0.cmd.vy <= -0.12,
            "must sidestep onto supported floor (-Y) instead of backing over cliff: {:?}",
            s0.cmd
        );

        // Dynamic-only surround on open static floor dwells safely past SURROUNDED_DWELL_S (0.80 s).
        tg.inf.fill(0);
        let surround_pred = vec![LtScanPrediction {
            start_x: 0.0,
            start_y: 0.0,
            end_x: 0.0,
            end_y: 0.0,
            radius: 0.90,
            min_z: 0.0,
            max_z: 1.2,
        }];
        let g_dyn = tg.grid_with([0.0, 0.0, 0.5], 0.0, surround_pred);
        let mut rec_dyn = RotateRecovery::new(LtNavRecoveryConfig::default());
        let d0 = rec_dyn.step_with_context(Some(&g_dyn.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5, 0.38, false);
        assert_eq!(d0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(d0.cmd, LtNavTwist::default());
        // At t = 3.0 (2.0 s elapsed > 0.80 s SURROUNDED_DWELL_S, < 10.0 s timeout_s) still dwelling!
        let d1 = rec_dyn.step_with_context(Some(&g_dyn.view(tg.bits())), [0.0, 0.0, 0.5], 0.0, 0.8, 3.0, 0.5, 0.38, false);
        assert_eq!(d1.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(d1.cmd, LtNavTwist::default());
    }

    // Closing pedestrian during Phase B rotation is caught via turn_clear_horizon.
    #[test]
    fn turn_horizon_detects_closing_actor() {
        let tg = TestGrid::new(80, 80, 20, 0.05);
        // Pedestrian starts clear at y = +1.15 and closes directly onto robot by t = 1.2 s.
        let closing = vec![LtScanPrediction {
            start_x: 0.0,
            start_y: 1.15,
            end_x: 0.0,
            end_y: 0.0,
            radius: 0.32,
            min_z: 0.0,
            max_z: 1.2,
        }];
        let g = tg.grid_with([0.0, 0.0, 0.5], 0.0, closing);
        let view = g.view(tg.bits());
        assert!(view.turn_clear([0.0, 0.0, 0.5], 0.0, 0.25));
        let mut cfg = LtNavRecoveryConfig::default();
        cfg.translation_speed = 0.0;
        let mut rec = RotateRecovery::new(cfg);
        rec.active = true;
        rec.phase = LT_RECOVERY_PHASE_ROTATE;
        rec.start_time_s = 1.0;
        rec.phase_start_time_s = 1.0;
        rec.last_yaw = 0.0;
        rec.dir = 1;
        rec.flipped = true;

        let step = rec.step_with_context(Some(&view), [0.0, 0.0, 0.5], 0.0, 0.8, 1.1, 0.0, 0.38, false);
        assert_eq!(step.status, LT_RECOVERY_STATUS_BLOCKED);
        assert_eq!(step.cmd, LtNavTwist::default());
    }

    // Cumulative blocked timer rejects isolated flickers, pauses on predictions,
    // ignores < 0.20 m/s gait sway, and allows REPLAN_LOCATED (not STUCK) on stairs.
    #[test]
    fn gate_cumulative_pause_sway_and_stair_located() {
        let mut gate = BlockageGate::default();
        let make_inp = |t: f64, blocked: bool| LtNavBlockageGateInput {
            timestamp_s: t,
            local_block_replan_timeout_s: 0.60,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.8,
            plan_status: if blocked {
                LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP
            } else {
                LT_LOCAL_PLAN_STATUS_READY
            },
            plan_ready: u8::from(!blocked),
            local_plan_failed: u8::from(blocked),
            near_field_stop: u8::from(blocked),
            stair_ordinary: 1,
            execution_frozen: 1,
            body_velocity_valid: 1,
            body_vx: 0.15, // quadruped gait sway < 0.20 m/s
            ..LtNavBlockageGateInput::default()
        };

        // 1. Isolated 20 ms flickers spaced < 0.25 s apart across > 0.60 s wall time must NEVER
        // trigger REPLAN_STUCK because cumulative blocked time stays far below 0.60 s.
        assert_eq!(gate.step(&make_inp(1.00, true), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&make_inp(1.02, true), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        for &flicker_t in &[1.20_f64, 1.38, 1.56, 1.74] {
            let mut t = flicker_t - 0.16;
            while t < flicker_t - 1e-6 {
                if t > 1.02 + 1e-6 {
                    assert_eq!(gate.step(&make_inp(t, false), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
                }
                t += 0.02;
            }
            assert_eq!(gate.step(&make_inp(flicker_t, true), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        }

        // 2. Prediction active pauses accumulated blockage (does not wipe to 0), and 0.15 m/s sway stays blocked.
        gate.reset();
        assert_eq!(gate.step(&make_inp(2.00, true), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&make_inp(2.40, true), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        let mut pred_inp = make_inp(2.45, true);
        pred_inp.prediction_count = 1;
        assert_eq!(gate.step(&pred_inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        pred_inp.timestamp_s = 4.00;
        assert_eq!(gate.step(&pred_inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        // Predictions clear -> resumes from 0.40 s and escalates in just 0.25 s!
        assert_eq!(gate.step(&make_inp(4.02, true), None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(gate.step(&make_inp(4.25, true), None, None, &[]).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);

        // 3. Stair override suppresses REPLAN_LOCATED (never stamps blockage cylinders onto stairs)
        //    and escalates to REPLAN_STUCK only after sustained blockage (>= 3.5 s).
        let (sx, sy, sz, res) = (80, 40, 20, 0.1);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        paint_box(&mut inf, sx, sy, sz, res, [1.2, -0.3, 0.2], [1.6, 0.3, 0.9]);
        let g = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = g.view(bits);
        let route = [0.0, 0.0, 0.5, 2.5, 0.0, 0.5];

        gate.reset();
        let mut stair_inp = make_inp(10.0, true);
        stair_inp.has_stair_override = 1;
        stair_inp.robot_pos = [0.0, 0.0, 0.5];
        stair_inp.voxel_resolution = 0.1;
        assert_eq!(gate.step(&stair_inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        stair_inp.timestamp_s = 10.7;
        assert_eq!(gate.step(&stair_inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        // Even with a blocked span on stairs, REPLAN_LOCATED must not stamp cylinders onto stairs.
        stair_inp.timestamp_s = 10.75;
        let no_span = gate.step(&stair_inp, None, Some(&view), &route);
        assert_eq!(no_span.action, LT_BLOCKAGE_ACTION_CONTINUE);
        assert_eq!(no_span.has_blocked_span, 0);
        // Sustained blockage (>= 3.5 s) escalates to REPLAN_STUCK so stairs never deadlock forever.
        stair_inp.timestamp_s = 12.6;
        assert_eq!(gate.step(&stair_inp, None, Some(&view), &route).action, LT_BLOCKAGE_ACTION_CONTINUE);
        stair_inp.timestamp_s = 13.7;
        let unstuck = gate.step(&stair_inp, None, Some(&view), &route);
        assert_eq!(unstuck.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
        assert_eq!(unstuck.has_blocked_span, 0);
    }

    // A bystander pedestrian 3 m off to the side must not pause static blockage escalation,
    // while a pedestrian intersecting the upcoming corridor still pauses escalation.
    #[test]
    fn bystander_pred_keeps_static_timer() {
        let (sx, sy, sz, res) = (80, 80, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let route = [0.0, 0.0, 0.5, 3.0, 0.0, 0.5];

        let g_side = make_grid_with_predictions(
            &inf,
            &meas,
            sx,
            sy,
            sz,
            res,
            [0.0, 0.0, 0.5],
            0.0,
            vec![LtScanPrediction {
                start_x: 1.0,
                start_y: 3.0,
                end_x: 2.0,
                end_y: 3.0,
                radius: 0.40,
                min_z: 0.0,
                max_z: 1.8,
            }],
        );
        let view_side = g_side.view(bits);
        let mut gate = BlockageGate::default();
        let mut inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 1.0,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.5,
            robot_pos: [0.0, 0.0, 0.5],
            plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
            local_plan_failed: 1,
            near_field_stop: 1,
            stair_ordinary: 1,
            prediction_count: 1,
            ..LtNavBlockageGateInput::default()
        };
        assert_eq!(
            gate.step(&inp, Some(&view_side), Some(&view_side), &route).action,
            LT_BLOCKAGE_ACTION_CONTINUE
        );
        inp.timestamp_s = 2.2;
        assert_eq!(
            gate.step(&inp, Some(&view_side), Some(&view_side), &route).action,
            LT_BLOCKAGE_ACTION_REPLAN_STUCK
        );

        // Pedestrian directly in the doorway corridor must pause escalation.
        let g_block = make_grid_with_predictions(
            &inf,
            &meas,
            sx,
            sy,
            sz,
            res,
            [0.0, 0.0, 0.5],
            0.0,
            vec![LtScanPrediction {
                start_x: 1.0,
                start_y: 0.0,
                end_x: 1.0,
                end_y: 0.4,
                radius: 0.45,
                min_z: 0.0,
                max_z: 1.8,
            }],
        );
        let view_block = g_block.view(bits);
        inp.timestamp_s = 3.0;
        assert_eq!(
            gate.step(&inp, Some(&view_block), Some(&view_block), &route).action,
            LT_BLOCKAGE_ACTION_CONTINUE
        );
        inp.timestamp_s = 5.0;
        assert_eq!(
            gate.step(&inp, Some(&view_block), Some(&view_block), &route).action,
            LT_BLOCKAGE_ACTION_CONTINUE
        );
    }

    // Distant bystanders must not pause blockage timers; segment projection must catch mid-segment pedestrians.
    #[test]
    fn corridor_dynamic_vs_bystander() {
        let dims = (120, 120, 20, 0.05);
        let bytes = ((dims.0 * dims.1 * dims.2) as usize + 7) / 8;
        let inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };

        // (a) Bystander 2.0 m off to the side must not pause static escalation or turn-blocked timer.
        let bystander = [LtScanPrediction {
            start_x: 1.0,
            start_y: 2.0,
            end_x: 1.5,
            end_y: 2.0,
            radius: 0.30,
            min_z: 0.0,
            max_z: 1.2,
        }];
        let g_side = make_grid_with_predictions(
            &inf, &meas, dims.0, dims.1, dims.2, dims.3, [0.0, 0.0, 0.5], 0.0, bystander.to_vec(),
        );
        let route_short = [0.0, 0.0, 0.5, 3.0, 0.0, 0.5];
        let mut gate = BlockageGate::default();
        let mut inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 0.4,
            plan_status: LT_LOCAL_PLAN_STATUS_BLOCKED,
            plan_ready: 0,
            local_plan_failed: 1,
            stair_ordinary: 1,
            prediction_count: 1,
            robot_pos: [0.0, 0.0, 0.5],
            ..LtNavBlockageGateInput::default()
        };
        assert_eq!(gate.step(&inp, None, Some(&g_side.view(bits)), &route_short).action, LT_BLOCKAGE_ACTION_CONTINUE);
        inp.timestamp_s = 1.5;
        assert_eq!(gate.step(&inp, None, Some(&g_side.view(bits)), &route_short).action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);

        let mut turn_gate = BlockageGate::default();
        let mut turn_inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 0.4,
            plan_status: LT_LOCAL_PLAN_STATUS_READY,
            plan_ready: 1,
            stair_ordinary: 1,
            execution_frozen: 1,
            cmd_wz: 0.8,
            prediction_count: 1,
            robot_pos: [0.0, 0.0, 0.5],
            ..LtNavBlockageGateInput::default()
        };
        assert_eq!(
            turn_gate.step_turn_blocked_with_grid(&turn_inp, Some(&g_side.view(bits)), &route_short).action,
            LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP
        );
        turn_inp.timestamp_s = 1.5;
        assert_eq!(
            turn_gate.step_turn_blocked_with_grid(&turn_inp, Some(&g_side.view(bits)), &route_short).action,
            LT_BLOCKAGE_ACTION_REPLAN_STUCK
        );

        // (b) 2-point route [-2..4] with robot at x = 2.0 (closer to end vertex) and pedestrian ahead
        // at x = 2.8 must pause escalation via segment projection instead of skipping the final leg.
        let ahead_ped = [LtScanPrediction {
            start_x: 2.8,
            start_y: 0.0,
            end_x: 2.5,
            end_y: 0.0,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.2,
        }];
        let g_ahead = make_grid_with_predictions(
            &inf, &meas, dims.0, dims.1, dims.2, dims.3, [2.0, 0.0, 0.5], 0.0, ahead_ped.to_vec(),
        );
        let route_two_pt = [-2.0, 0.0, 0.5, 4.0, 0.0, 0.5];
        let mut gate2 = BlockageGate::default();
        let mut inp2 = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 0.4,
            plan_status: LT_LOCAL_PLAN_STATUS_BLOCKED,
            plan_ready: 0,
            local_plan_failed: 1,
            stair_ordinary: 1,
            prediction_count: 1,
            robot_pos: [2.0, 0.0, 0.5],
            ..LtNavBlockageGateInput::default()
        };
        assert_eq!(gate2.step(&inp2, None, Some(&g_ahead.view(bits)), &route_two_pt).action, LT_BLOCKAGE_ACTION_CONTINUE);
        inp2.timestamp_s = 2.0;
        assert_eq!(
            gate2.step(&inp2, None, Some(&g_ahead.view(bits)), &route_two_pt).action,
            LT_BLOCKAGE_ACTION_CONTINUE,
            "pedestrian on remaining 2 m of 2-point route must pause static escalation"
        );
        // After exceeding the 4.0 s dynamic wait cap, blockage must accumulate and escalate instead of livelocking.
        inp2.timestamp_s = 5.1;
        assert_eq!(
            gate2.step(&inp2, None, Some(&g_ahead.view(bits)), &route_two_pt).action,
            LT_BLOCKAGE_ACTION_CONTINUE
        );
        inp2.timestamp_s = 5.6;
        assert_eq!(
            gate2.step(&inp2, None, Some(&g_ahead.view(bits)), &route_two_pt).action,
            LT_BLOCKAGE_ACTION_REPLAN_STUCK,
            "stalled dynamic actor past wait cap must escalate to replan"
        );
    }

    // RotateRecovery follows sloped floor on a 12 deg ramp while still vetoing an open cliff.
    #[test]
    fn recovery_ramp_escape_and_cliff() {
        let (sx, sy, sz, res) = (100, 100, 40, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        // 12 deg upward ramp (tan ~ 0.212) along +X for x in [-0.6, 1.5], y in [-1.0, 1.0].
        for ix in 0..sx {
            let x = (ix as f64 + 0.5) * res - 2.5;
            if (-0.6..=1.5).contains(&x) {
                let floor_z = (0.35 + 0.212 * x).max(0.05);
                paint_box(
                    &mut meas,
                    sx,
                    sy,
                    sz,
                    res,
                    [x - 0.02, -1.0, floor_z - 0.03],
                    [x + 0.02, 1.0, floor_z + 0.03],
                );
            }
        }
        // Side walls at y = +-0.22 and front wall at x = 0.35 block turns & forward; back ramp open.
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, 0.22, 0.55], [2.0, 0.80, 1.25]);
        paint_box(&mut inf, sx, sy, sz, res, [-2.0, -0.80, 0.55], [2.0, -0.22, 1.25]);
        paint_box(&mut inf, sx, sy, sz, res, [0.35, -0.80, 0.55], [0.80, 0.80, 1.25]);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let pos = [0.0, 0.0, 0.70];
        let g = make_grid(&inf, &meas, sx, sy, sz, res, pos, 0.0);
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let st = rec.step_with_context(Some(&g.view(bits)), pos, 0.0, 0.8, 1.0, 0.35, 0.35, false);
        assert_eq!(st.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(st.cmd.vx < -0.10, "expected ramp retreat along sloped floor, got {:?}", st.cmd);
    }

    // preview_align_turn leaves timers untouched, step_with_turn_preview accumulates real dt,
    // and resolve_span suppresses REPLAN_LOCATED on stairs while unsticking after >= 3.5 s.
    #[test]
    fn blockage_preview_and_stair_unstick() {
        let (sx, sy, sz, res) = (80, 40, 20, 0.1);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        paint_box(&mut inf, sx, sy, sz, res, [1.2, -0.3, 0.2], [1.6, 0.3, 0.9]);
        let g = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
        let bits = ScanBitmaps { inflated: &inf, measured: &meas };
        let view = g.view(bits);
        let route = [0.0, 0.0, 0.5, 2.5, 0.0, 0.5];

        let mut gate = BlockageGate::default();
        let mut inp = LtNavBlockageGateInput {
            timestamp_s: 1.0,
            local_block_replan_timeout_s: 0.6,
            recovery_check_step: 0.25,
            heading_error_threshold: 0.5,
            direction_error: 0.8,
            heading_error_rad: 0.8,
            robot_pos: [0.0, 0.0, 0.5],
            cmd_wz: 0.5,
            plan_status: LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP,
            plan_ready: 0,
            local_plan_failed: 1,
            near_field_stop: 1,
            stair_ordinary: 1,
            execution_frozen: 1,
            ..LtNavBlockageGateInput::default()
        };
        let (_, blocked) = gate.preview_align_turn(&inp, Some(&view));
        assert!(!blocked);
        // Simulate post-safety pure-yaw stop fed once per tick via step_with_turn_preview.
        let o0 = gate.step_with_turn_preview(&inp, Some(&view), &route, (0.0, true));
        assert_eq!(o0.action, LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP);
        inp.timestamp_s = 1.65;
        let o1 = gate.step_with_turn_preview(&inp, Some(&view), &route, (0.0, true));
        assert_eq!(o1.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);

        // resolve_span must never emit REPLAN_LOCATED when has_stair_override == 1.
        gate.reset();
        let mut stair_inp = LtNavBlockageGateInput {
            timestamp_s: 10.0,
            local_block_replan_timeout_s: 0.6,
            robot_pos: [0.0, 0.0, 0.5],
            voxel_resolution: 0.1,
            plan_status: LT_LOCAL_PLAN_STATUS_BLOCKED,
            plan_ready: 0,
            local_plan_failed: 1,
            has_stair_override: 1,
            stair_ordinary: 0,
            ..LtNavBlockageGateInput::default()
        };
        assert_eq!(
            gate.resolve_span(&stair_inp, Some(&view), &route).action,
            LT_BLOCKAGE_ACTION_CONTINUE
        );
        // After accumulating >= 3.5 s on stairs, step() escalates to REPLAN_STUCK without span.
        assert_eq!(gate.step(&stair_inp, None, None, &[]).action, LT_BLOCKAGE_ACTION_CONTINUE);
        stair_inp.timestamp_s = 12.0;
        assert_eq!(gate.step(&stair_inp, None, Some(&view), &route).action, LT_BLOCKAGE_ACTION_CONTINUE);
        stair_inp.timestamp_s = 13.6;
        let res_stair = gate.step(&stair_inp, None, Some(&view), &route);
        assert_eq!(res_stair.action, LT_BLOCKAGE_ACTION_REPLAN_STUCK);
        assert_eq!(res_stair.has_blocked_span, 0);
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
