//! Deterministic two-phase 3D recovery executor (`RotateRecovery`) and
//! pure-yaw/static-blockage gate (`BlockageGate`) for LingTu navigation.
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only) operating directly on
//! [`ScanGridView`] without repeated FFI grid allocations.

use std::f64::consts::PI;

use crate::control::LtNavTwist;
use crate::scan_grid::{normalize_angle, ScanGridView};

// First 5 are non-forward (backup, diagonal-back, lateral); last 3 are forward fallbacks.
const ESCAPE_ANGLES_DEG: [f64; 8] = [180.0, 150.0, -150.0, 90.0, -90.0, 45.0, -45.0, 0.0];
const NON_FORWARD_ESCAPE_COUNT: usize = 5;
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
    tried_escape_dirs: [bool; 8],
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
            tried_escape_dirs: [false; 8],
        }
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
        self.tried_escape_dirs = [false; 8];
    }

    pub fn reset_history(&mut self) {
        self.reset();
        self.next_dir = 1;
        self.attempt_count = 0;
        self.escape_shift = 0;
        self.last_attempt_pos = None;
    }

    fn finish_attempt(&mut self, status: i32, reason_code: i32) -> LtNavRecoveryStep {
        let escaped_m = self.prior_escape_moved_m + self.escape_leg_moved_m;
        let good_escape_m = (self.config.escape_distance_m - 0.05).min(0.25).max(0.10);
        self.attempt_count += 1;
        if escaped_m >= good_escape_m {
            self.escape_shift = 0;
        } else {
            self.escape_shift += 1;
        }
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

    fn select_escape_direction(
        &self,
        grid: Option<&ScanGridView<'_>>,
        pos: [f64; 3],
        yaw: f64,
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
        let shift = if self.escape_shift > 0 {
            (self.escape_shift as usize) % NON_FORWARD_ESCAPE_COUNT
        } else {
            0
        };

        let probe_group = |group_begin: usize, group_count: usize, group_shift: usize| {
            let mut prev_dist = -1.0_f64;
            for dist in probe_distances {
                if dist <= 0.05 || (prev_dist > 0.0 && (dist - prev_dist).abs() < 1e-3) {
                    continue;
                }
                prev_dist = dist;
                for offset in 0..group_count {
                    let idx = group_begin + ((offset + group_shift) % group_count);
                    if self.tried_escape_dirs[idx] {
                        continue;
                    }
                    let world_angle = yaw + ESCAPE_ANGLES_DEG[idx] * DEG_TO_RAD;
                    let wx = world_angle.cos();
                    let wy = world_angle.sin();
                    let target = [pos[0] + dist * wx, pos[1] + dist * wy, pos[2]];
                    if !Self::grid_escape_clear(grid, pos, yaw, target) {
                        continue;
                    }
                    if start_clear {
                        let mid = [pos[0] + 0.5 * dist * wx, pos[1] + 0.5 * dist * wy, pos[2]];
                        if !Self::grid_escape_clear(grid, pos, yaw, mid) {
                            continue;
                        }
                    }
                    return Some(EscapeCandidate {
                        dir_index: idx,
                        world_dx: wx,
                        world_dy: wy,
                        distance_m: dist.min(self.config.escape_distance_m),
                    });
                }
            }
            None
        };

        if let Some(non_forward) = probe_group(0, NON_FORWARD_ESCAPE_COUNT, shift) {
            return Some(non_forward);
        }
        probe_group(
            NON_FORWARD_ESCAPE_COUNT,
            ESCAPE_ANGLES_DEG.len() - NON_FORWARD_ESCAPE_COUNT,
            0,
        )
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

        let preferred = self.next_dir;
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

        if opp_score > pref_score {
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
            let front_probe = [pos[0] + 0.48 * yaw.cos(), pos[1] + 0.48 * yaw.sin(), pos[2]];
            let forward_blocked = !Self::grid_escape_clear(grid, pos, yaw, front_probe);
            let need_escape =
                linear_enabled && (!turn_open || !pose_clear || forward_blocked || self.attempt_count > 0);

            if need_escape {
                if let Some(cand) = self.select_escape_direction(grid, pos, yaw) {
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
                if let Some(cand) = self.select_escape_direction(grid, pos, yaw) {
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
            }

            let turn_now_open = Self::any_turn_open(grid, pos, yaw, turn_probe);
            let min_straight_finish = self.config.escape_distance_m.min(0.15);

            if now_s - self.start_time_s >= self.config.timeout_s {
                if total_moved >= 0.10 {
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
                let max_slot_escape_m = (4.0 * self.config.escape_distance_m).max(3.0);
                if !turn_now_open && along_moved + 0.05 < max_slot_escape_m {
                    let step_ext = 0.25_f64.min(max_slot_escape_m - along_moved);
                    let ext_target = [
                        pos[0] + step_ext * self.escape_world_dx,
                        pos[1] + step_ext * self.escape_world_dy,
                        pos[2],
                    ];
                    if Self::grid_escape_clear(grid, pos, yaw, ext_target) {
                        self.escape_target_dist_m = along_moved + step_ext;
                        self.phase_start_time_s = now_s;
                    } else {
                        self.prior_escape_moved_m = total_moved;
                        self.escape_leg_moved_m = 0.0;
                        if let Some(next) = self.select_escape_direction(grid, pos, yaw) {
                            self.begin_escape_leg(next, pos, false);
                            self.phase_start_time_s = now_s;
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
                self.prior_escape_moved_m = total_moved;
                self.escape_leg_moved_m = 0.0;
                if let Some(next) = self.select_escape_direction(grid, pos, yaw) {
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

        let min_early = if escaped_m >= 0.20 {
            self.config.early_exit_angle_rad.min(0.45)
        } else {
            self.config.early_exit_angle_rad
        };
        let ahead = [pos[0] + 0.60 * yaw.cos(), pos[1] + 0.60 * yaw.sin(), pos[2]];
        if self.accumulated_angle >= min_early && Self::grid_escape_clear(grid, pos, yaw, ahead) {
            return self.finish_attempt(
                LT_RECOVERY_STATUS_DONE,
                if escaped_m >= 0.08 {
                    LT_RECOVERY_REASON_ESCAPED_DONE
                } else {
                    LT_RECOVERY_REASON_ROTATE_DONE
                },
            );
        }

        if now_s - self.start_time_s >= self.config.timeout_s {
            return self.finish_attempt(
                LT_RECOVERY_STATUS_TIMEOUT,
                LT_RECOVERY_REASON_ROTATE_TIMEOUT,
            );
        }

        let step_check = self.config.check_step.min(remaining).max(0.05);
        if !Self::grid_turn_clear(grid, pos, yaw, yaw + (self.dir as f64) * step_check) {
            if !self.flipped
                && Self::grid_turn_clear(grid, pos, yaw, yaw - (self.dir as f64) * step_check)
            {
                self.dir = -self.dir;
                self.flipped = true;
                self.accumulated_angle = 0.0;
            } else {
                // Resume linear escape if rotation stalled inside a slot before clearing an exit.
                let max_slot_escape_m = (4.0 * self.config.escape_distance_m).max(3.0);
                if linear_enabled
                    && (!self.moved_or_rotated || !Self::grid_escape_clear(grid, pos, yaw, ahead))
                    && escaped_m + 0.15 < max_slot_escape_m
                    && now_s - self.start_time_s + 0.30 < self.config.timeout_s
                {
                    self.tried_escape_dirs = [false; 8];
                    if let Some(cand) = self.select_escape_direction(grid, pos, yaw) {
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
}

impl Default for BlockageGate {
    fn default() -> Self {
        Self {
            align_flip_dir: 0,
            blocked_since_s: -1.0,
        }
    }
}

impl BlockageGate {
    pub fn reset(&mut self) {
        self.align_flip_dir = 0;
        self.blocked_since_s = -1.0;
    }

    pub fn clear_blocked_timer(&mut self) {
        self.blocked_since_s = -1.0;
    }

    pub fn step(
        &mut self,
        input: &LtNavBlockageGateInput,
        turn_grid: Option<&ScanGridView<'_>>,
        plan_grid: Option<&ScanGridView<'_>>,
        route_xyz: &[f64],
    ) -> LtNavBlockageGateOutput {
        let mut cmd_wz = input.cmd_wz;
        let pure_yaw_align = input.plan_ready != 0
            && input.has_stair_override == 0
            && input.stair_ordinary != 0
            && input.execution_frozen != 0
            && input.awaiting_trajectory == 0
            && input.cmd_vx.hypot(input.cmd_vy) <= 1e-6
            && cmd_wz.abs() > 1e-6;

        let mut align_turn_blocked = false;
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

        if (input.plan_ready != 0 && !align_turn_blocked)
            || input.prediction_count > 0
            || (effective_near_field_stop && decelerating)
        {
            self.blocked_since_s = -1.0;
        } else if (input.local_plan_failed != 0 && input.plan_status != LT_LOCAL_PLAN_STATUS_NO_PATH)
            || align_turn_blocked
        {
            if self.blocked_since_s < 0.0 || input.timestamp_s < self.blocked_since_s {
                self.blocked_since_s = input.timestamp_s;
            }
            if input.local_block_replan_timeout_s > 0.0
                && input.has_stair_override == 0
                && input.timestamp_s - self.blocked_since_s >= input.local_block_replan_timeout_s
            {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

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
        ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None)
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

    // Verifies narrow U-pocket triggers Phase A backup (-X) above deadband then transitions to Rotate.
    // A tight pocket backs out first, then rotates toward the open side.
    #[test]
    fn pocket_escape() {
        let (sx, sy, sz, res) = (100, 100, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        // Tight U-pocket facing +Y: walls at x=-0.45, x=+0.45, front y=+0.72 (inflated +0.10).
        paint_box(&mut inf, sx, sy, sz, res, [-0.65, -0.55, 0.2], [-0.40, 0.85, 0.9]);
        paint_box(&mut inf, sx, sy, sz, res, [0.40, -0.55, 0.2], [0.65, 0.85, 0.9]);
        paint_box(&mut inf, sx, sy, sz, res, [-0.65, 0.62, 0.2], [0.65, 0.85, 0.9]);

        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let g0 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.5 * PI);
        let s0 = rec.step(Some(&g0.view(bits)), [0.0, 0.0, 0.5], 0.5 * PI, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert_eq!(s0.reason_code, LT_RECOVERY_REASON_ESCAPE_RUNNING);
        assert!(s0.cmd.vx <= -0.18, "expected -X backup, got {}", s0.cmd.vx);

        // Once backed clear of the U-pocket walls (y = -1.2), turn opens and switches to Rotate.
        let g1 = make_grid(&inf, &meas, sx, sy, sz, res, [0.0, -1.2, 0.5], 0.5 * PI);
        let s1 = rec.step(Some(&g1.view(bits)), [0.0, -1.2, 0.5], 0.5 * PI, 0.8, 2.5, 0.5);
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
        let (sx, sy, sz, res) = (80, 80, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut boxed = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        // Fully boxed in around origin (0, 0).
        paint_box(&mut boxed, sx, sy, sz, res, [-0.65, -0.65, 0.2], [0.65, 0.65, 0.9]);

        let bits_boxed = ScanBitmaps {
            inflated: &boxed,
            measured: &meas,
        };
        let mut rec = RotateRecovery::new(LtNavRecoveryConfig::default());
        let g_boxed = make_grid(&boxed, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
        let s0 = rec.step(Some(&g_boxed.view(bits_boxed)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        assert_eq!(s0.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s0.cmd.vx, 0.0);
        assert_eq!(s0.cmd.wz, 0.0);

        // Next scan clears -X exit within dwell window -> immediately resumes linear escape.
        let mut cleared = boxed.clone();
        // Paint walls only in +X, +Y, -Y, leaving -X corridor open.
        cleared.fill(0);
        paint_box(&mut cleared, sx, sy, sz, res, [-0.65, -0.65, 0.2], [0.65, -0.40, 0.9]);
        paint_box(&mut cleared, sx, sy, sz, res, [-0.65, 0.40, 0.2], [0.65, 0.65, 0.9]);
        paint_box(&mut cleared, sx, sy, sz, res, [0.40, -0.65, 0.2], [0.65, 0.65, 0.9]);
        let bits_open = ScanBitmaps {
            inflated: &cleared,
            measured: &meas,
        };
        let g_open = make_grid(&cleared, &meas, sx, sy, sz, res, [0.0, 0.0, 0.5], 0.0);
        let s1 = rec.step(Some(&g_open.view(bits_open)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.2, 0.5);
        assert_eq!(s1.status, LT_RECOVERY_STATUS_RUNNING);
        assert_eq!(s1.phase, LT_RECOVERY_PHASE_ESCAPE_TRANSLATE);
        assert!(s1.cmd.vx <= -0.18, "expected -X backup after clear, got {}", s1.cmd.vx);

        // Persistently boxed past SURROUNDED_DWELL_S -> reports SURROUNDED_BLOCKED.
        let mut rec_blocked = RotateRecovery::new(LtNavRecoveryConfig::default());
        let _ = rec_blocked.step(Some(&g_boxed.view(bits_boxed)), [0.0, 0.0, 0.5], 0.0, 0.8, 1.0, 0.5);
        let s_end = rec_blocked.step(Some(&g_boxed.view(bits_boxed)), [0.0, 0.0, 0.5], 0.0, 0.8, 2.0, 0.5);
        assert_eq!(s_end.status, LT_RECOVERY_STATUS_BLOCKED);
        assert_eq!(s_end.reason_code, LT_RECOVERY_REASON_SURROUNDED_BLOCKED);
    }

    // Blocked rotation inside a slot resumes backing out rather than quitting early at the mouth.
    #[test]
    fn blocked_rotate_resumes_escape() {
        let (sx, sy, sz, res) = (100, 100, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let mut inf = vec![0u8; bytes];
        let meas = vec![0u8; bytes];
        // Inflated tight slot (±0.58 m walls - 0.40 m inflation = ±0.18 m), open toward -X.
        paint_box(&mut inf, sx, sy, sz, res, [-0.35, -0.50, 0.2], [0.85, -0.18, 0.9]);
        paint_box(&mut inf, sx, sy, sz, res, [-0.35, 0.18, 0.2], [0.85, 0.50, 0.9]);
        paint_box(&mut inf, sx, sy, sz, res, [0.35, -0.50, 0.2], [0.85, 0.50, 0.9]);

        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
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
            let g_mouth = make_grid(&inf, &meas, sx, sy, sz, res, [-0.15, 0.0, 0.5], yaw);
            let step = rec.step(Some(&g_mouth.view(bits)), [-0.15, 0.0, 0.5], yaw, 0.8, t, 0.5);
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
}
