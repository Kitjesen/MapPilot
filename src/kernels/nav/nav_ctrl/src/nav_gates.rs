//! Shared single-source-of-truth navigation gate primitives for `lingtu_nav_core`
//! and `lingtu_nav_rt`:
//! - [`ActuatorModel`]: quadruped RL gait deadband, lateral gain, and lag parameters.
//! - [`GoalChecker`]: unified terminal goal arrival, hysteresis, and 3D yaw alignment.
//! - [`ProgressChecker`]: physical displacement/heading stall watchdog with debounce.
//! - [`CorridorDynamicFilter`]: zero-allocation forward-corridor dynamic actor filter.

use std::f64::consts::PI;

use lingtu_nav_geom::scan_grid::{normalize_angle, LtScanPrediction, ScanGridView};

pub const DEFAULT_YAW_TOL_RAD: f64 = 0.15;
pub const TERMINAL_XY_HYSTERESIS_M: f64 = 0.18;
pub const TERMINAL_Z_HYSTERESIS_M: f64 = 0.10;
pub const DEFAULT_CORRIDOR_AHEAD_M: f64 = 3.0;
pub const DEFAULT_HALF_WIDTH_M: f64 = 0.85;
pub const FORWARD_PROX_M: f64 = 1.2;
pub const Z_BAND_HALF_M: f64 = 1.2;

// ============================================================================
// ActuatorModel
// ============================================================================

/// Explicit quadruped RL locomotion deadband, lateral gain, and first-order lag model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ActuatorModel {
    pub vx_deadband: f64,
    pub vy_deadband: f64,
    pub vy_gain: f64,
    pub wz_deadband: f64,
    pub tau_s: f64,
}

impl Default for ActuatorModel {
    fn default() -> Self {
        Self::quadruped_default()
    }
}

#[inline(always)]
fn finite3(p: [f64; 3]) -> bool {
    p[0].is_finite() && p[1].is_finite() && p[2].is_finite()
}

#[inline(always)]
fn finite_nonneg(v: f64) -> f64 {
    if v.is_finite() { v.max(0.0) } else { 0.0 }
}

#[inline(always)]
fn finite_zero(v: f64) -> f64 {
    if v.is_finite() { v } else { 0.0 }
}

#[inline(always)]
fn positive_or(v: f64, fallback: f64) -> f64 {
    if v.is_finite() && v > 0.0 { v } else { fallback }
}

#[inline(always)]
fn nonneg_or(v: f64, fallback: f64) -> f64 {
    if v.is_finite() && v >= 0.0 { v } else { fallback }
}

#[inline]
fn smooth_deadband_gate(mag: f64, deadband: f64) -> f64 {
    if !deadband.is_finite() || deadband <= 1e-9 {
        return 1.0;
    }
    // Narrow C1 cubic ramp spanning [0.92, 1.16] * deadband: zero below 0.92 * db,
    // heavily attenuated under db, and full gain by db + 0.10 (min_turn_rate).
    let lo = 0.92 * deadband;
    let hi = 1.16 * deadband;
    if mag <= lo {
        0.0
    } else if mag >= hi {
        1.0
    } else {
        let u = (mag - lo) / (hi - lo);
        u * u * (3.0 - 2.0 * u)
    }
}

impl ActuatorModel {
    pub const fn quadruped_default() -> Self {
        Self {
            vx_deadband: 0.08,
            vy_deadband: 0.16,
            vy_gain: 0.45,
            wz_deadband: 0.35,
            tau_s: 0.12,
        }
    }

    /// Minimum pure-yaw command magnitude that reliably clears the in-place yaw deadband.
    #[inline]
    pub fn min_turn_rate(&self, w_max: f64) -> f64 {
        let w_cap = finite_nonneg(w_max);
        if w_cap == 0.0 {
            return 0.0;
        }
        (finite_nonneg(self.wz_deadband) + 0.10).min(w_cap)
    }

    /// Discrete first-order lag blend factor `dt / (tau + dt)` for rollout step `dt_s`.
    #[inline]
    pub fn lag_alpha(&self, dt_s: f64) -> f64 {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return 0.0;
        }
        if !self.tau_s.is_finite() || self.tau_s <= 1e-6 {
            return 1.0;
        }
        (dt_s / (self.tau_s + dt_s)).clamp(0.0, 1.0)
    }

    /// Map commanded body twist `[vx, vy, wz]` to smooth effective physical motion.
    ///
    /// While walking (`|vx| >= vx_deadband` or `|vy| >= vy_deadband`), legs are already
    /// stepping so small steering `wz` executes normally; the yaw deadband applies
    /// primarily to pure/near-stationary turning.
    #[inline]
    pub fn effective_twist(&self, cmd: [f64; 3]) -> [f64; 3] {
        let (vx, vy, wz) = (finite_zero(cmd[0]), finite_zero(cmd[1]), finite_zero(cmd[2]));
        let vx_gate = smooth_deadband_gate(vx.abs(), self.vx_deadband);
        let vy_gate = smooth_deadband_gate(vy.abs(), self.vy_deadband);
        let wz_gate = smooth_deadband_gate(wz.abs(), self.wz_deadband);
        let eff_wz_gate = wz_gate + vx_gate.max(vy_gate) * (1.0 - wz_gate);
        [vx * vx_gate, vy * vy_gate * finite_nonneg(self.vy_gain), wz * eff_wz_gate]
    }
}

// ============================================================================
// GoalChecker
// ============================================================================

/// Result of a single terminal goal arrival and yaw-alignment check.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GoalCheckOutcome {
    NotReached,
    Reached,
    AlignYaw {
        raw_wz: f64,
        yaw_err: f64,
        blocked_reason: Option<&'static str>,
    },
}

/// Unified terminal arrival and yaw-alignment gate shared by MPPI and SCAN.
#[derive(Clone, Copy, Debug)]
pub struct GoalChecker {
    yaw_tol_rad: f64,
    terminal_aligning: bool,
    terminal_turn_dir: i8,
}

impl Default for GoalChecker {
    fn default() -> Self {
        Self::new(DEFAULT_YAW_TOL_RAD)
    }
}

impl GoalChecker {
    pub fn new(yaw_tol_rad: f64) -> Self {
        Self {
            yaw_tol_rad: positive_or(yaw_tol_rad, DEFAULT_YAW_TOL_RAD),
            terminal_aligning: false,
            terminal_turn_dir: 0,
        }
    }

    pub fn reset(&mut self) {
        self.terminal_aligning = false;
        self.terminal_turn_dir = 0;
    }

    pub fn on_new_path(&mut self) {
        self.reset();
    }

    #[inline]
    pub fn is_aligning(&self) -> bool {
        self.terminal_aligning
    }

    #[inline]
    pub fn turn_dir(&self) -> i8 {
        self.terminal_turn_dir
    }

    /// Evaluate terminal arrival, spin-drift hysteresis, optional 3D turn clearance
    /// (with two-half opposite-direction sweep for asymmetric side-wall clearance),
    /// and deadband-aware raw yaw velocity.
    #[allow(clippy::too_many_arguments)]
    pub fn check(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acc_rad: f64,
        h_tol: f64,
        w_max: f64,
        actuator: ActuatorModel,
        grid: Option<&ScanGridView<'_>>,
    ) -> GoalCheckOutcome {
        if !finite3(pos) || !yaw.is_finite() || !finite3(goal_xyz) {
            self.reset();
            return GoalCheckOutcome::NotReached;
        }

        let acc_rad = finite_nonneg(acc_rad);
        let h_tol = finite_nonneg(h_tol);
        let target_yaw_opt = goal_yaw.filter(|y| y.is_finite());

        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();

        let in_goal_zone = d_goal_xy <= acc_rad && d_goal_z <= h_tol;
        let stay_terminal = self.terminal_aligning
            && align_terminal_yaw
            && target_yaw_opt.is_some()
            && d_goal_xy <= acc_rad + TERMINAL_XY_HYSTERESIS_M
            && d_goal_z <= h_tol + TERMINAL_Z_HYSTERESIS_M;

        if !(in_goal_zone || stay_terminal) {
            self.reset();
            return GoalCheckOutcome::NotReached;
        }

        if !align_terminal_yaw || target_yaw_opt.is_none() {
            self.reset();
            return GoalCheckOutcome::Reached;
        }

        self.terminal_aligning = true;
        let target_yaw = target_yaw_opt.unwrap();
        let yaw_err = normalize_angle(target_yaw - yaw);
        if yaw_err.abs() <= self.yaw_tol_rad {
            self.reset();
            return GoalCheckOutcome::Reached;
        }

        if self.terminal_turn_dir != 0
            && (yaw_err.abs() <= 0.60 || yaw_err * (self.terminal_turn_dir as f64) > 0.0)
        {
            self.terminal_turn_dir = 0;
        }

        let mut turn_dir = if self.terminal_turn_dir != 0 {
            self.terminal_turn_dir as f64
        } else {
            yaw_err.signum()
        };

        if let Some(g) = grid {
            let step_span = yaw_err.abs().min(0.25);
            let step_yaw = yaw + step_span * turn_dir;
            let short_clear = g.turn_clear(pos, yaw, step_yaw);
            // Match BlockageGate's pure-yaw sweep horizon so an asymmetric side wall further
            // along the shortest turn selects the open opposite sweep inside GoalChecker
            // instead of tripping TURN_BLOCKED_STOP and recovery chatter outside acc_rad.
            let full_clear = short_clear
                && (self.terminal_turn_dir != 0
                    || yaw_err.abs() <= 1.2
                    || g.turn_clear(pos, yaw, yaw + yaw_err.abs().min(1.58) * turn_dir));
            if !full_clear {
                let mut flipped = false;
                if self.terminal_turn_dir == 0 && yaw_err.abs() > 1.2 {
                    let alt_dir = -turn_dir;
                    // Verify the full opposite-way sweep in two halves (< PI each) so asymmetric
                    // bodies flip cleanly around side walls while bilateral slots fail fast.
                    let total_alt = (2.0 * PI - yaw_err.abs() - self.yaw_tol_rad).max(0.0);
                    let mid = yaw + (0.5 * total_alt) * alt_dir;
                    let end = yaw + total_alt * alt_dir;
                    if g.turn_clear(pos, yaw, mid) && g.turn_clear(pos, mid, end) {
                        self.terminal_turn_dir = alt_dir as i8;
                        turn_dir = alt_dir;
                        flipped = true;
                    }
                }
                if !flipped && !short_clear {
                    self.terminal_turn_dir = 0;
                    return GoalCheckOutcome::AlignYaw {
                        raw_wz: 0.0,
                        yaw_err,
                        blocked_reason: Some("terminal_yaw_blocked"),
                    };
                }
            }
        }

        let w_cap = finite_nonneg(w_max);
        let min_align_wz = actuator.min_turn_rate(w_cap);
        let eff_err = if self.terminal_turn_dir != 0 {
            (2.0 * PI - yaw_err.abs()).max(yaw_err.abs())
        } else {
            yaw_err.abs()
        };
        let raw_wz = if w_cap > 0.0 {
            (2.4 * eff_err).clamp(min_align_wz, w_cap) * turn_dir
        } else {
            0.0
        };

        GoalCheckOutcome::AlignYaw {
            raw_wz,
            yaw_err,
            blocked_reason: None,
        }
    }
}

// ============================================================================
// ProgressChecker
// ============================================================================

/// Configuration for [`ProgressChecker`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProgressCheckerConfig {
    pub progress_dist_m: f64,
    pub progress_yaw_rad: f64,
    pub yaw_progress_min_err_rad: f64,
    pub stall_timeout_s: f64,
    pub dead_end_timeout_s: f64,
    pub dead_end_speed_mps: f64,
    pub clear_hold_s: f64,
    pub max_dynamic_pause_s: f64,
}

impl Default for ProgressCheckerConfig {
    fn default() -> Self {
        Self {
            progress_dist_m: 0.16,
            progress_yaw_rad: 0.25,
            yaw_progress_min_err_rad: 0.55,
            stall_timeout_s: 4.0,
            dead_end_timeout_s: 1.50,
            dead_end_speed_mps: 0.15,
            clear_hold_s: 0.30,
            max_dynamic_pause_s: 4.0,
        }
    }
}

/// Output state of [`ProgressChecker::update`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProgressStatus {
    Progressing,
    PausedDynamic,
    Stalled,
}

impl ProgressStatus {
    #[inline]
    pub fn is_stalled(self) -> bool {
        matches!(self, Self::Stalled)
    }
}

/// Physical displacement & heading progress watchdog with dynamic-pause and clear-hold debounce.
#[derive(Clone, Copy, Debug)]
pub struct ProgressChecker {
    cfg: ProgressCheckerConfig,
    anchor_pos: Option<[f64; 3]>,
    anchor_yaw: f64,
    anchor_yaw_err: f64,
    anchor_t: f64,
    last_t: Option<f64>,
    stalled_since_s: Option<f64>,
    clear_since_s: Option<f64>,
    resume_since_s: Option<f64>,
    dynamic_pause_since_s: Option<f64>,
}

impl Default for ProgressChecker {
    fn default() -> Self {
        Self::new(ProgressCheckerConfig::default())
    }
}

impl ProgressChecker {
    pub fn new(mut cfg: ProgressCheckerConfig) -> Self {
        let d = ProgressCheckerConfig::default();
        cfg.progress_dist_m = positive_or(cfg.progress_dist_m, d.progress_dist_m);
        cfg.progress_yaw_rad = positive_or(cfg.progress_yaw_rad, d.progress_yaw_rad);
        cfg.yaw_progress_min_err_rad =
            nonneg_or(cfg.yaw_progress_min_err_rad, d.yaw_progress_min_err_rad);
        cfg.stall_timeout_s = positive_or(cfg.stall_timeout_s, d.stall_timeout_s);
        cfg.dead_end_timeout_s = positive_or(cfg.dead_end_timeout_s, d.dead_end_timeout_s);
        cfg.dead_end_speed_mps = nonneg_or(cfg.dead_end_speed_mps, d.dead_end_speed_mps);
        cfg.clear_hold_s = nonneg_or(cfg.clear_hold_s, d.clear_hold_s);
        cfg.max_dynamic_pause_s = nonneg_or(cfg.max_dynamic_pause_s, d.max_dynamic_pause_s);
        Self {
            cfg,
            anchor_pos: None,
            anchor_yaw: 0.0,
            anchor_yaw_err: 0.0,
            anchor_t: 0.0,
            last_t: None,
            stalled_since_s: None,
            clear_since_s: None,
            resume_since_s: None,
            dynamic_pause_since_s: None,
        }
    }

    #[inline]
    fn reanchor(&mut self, pos: Option<[f64; 3]>, yaw: f64, yaw_err: f64, t: f64) {
        self.anchor_pos = pos;
        self.anchor_yaw = yaw;
        self.anchor_yaw_err = yaw_err;
        self.anchor_t = t;
        self.stalled_since_s = None;
        self.clear_since_s = None;
        self.resume_since_s = None;
        self.dynamic_pause_since_s = None;
    }

    pub fn reset(&mut self) {
        self.reanchor(None, 0.0, 0.0, 0.0);
        self.last_t = None;
    }

    pub fn on_new_path(&mut self) {
        self.reset();
    }

    #[inline]
    pub fn is_stalled(&self) -> bool {
        self.stalled_since_s.is_some()
    }

    /// Debounced recovery from an active stall once a genuine clear opening holds continuously
    /// for at least `clear_hold_s`. Resets the anchor and releases the stall latch so transient
    /// obstacles or stair detours cannot permanently deadlock while 1-tick flicker stays stalled.
    pub fn try_resume(&mut self, clear_opening: bool, now_s: f64) -> bool {
        if self.stalled_since_s.is_none() || !clear_opening || !now_s.is_finite() {
            self.resume_since_s = None;
            return false;
        }
        let since = match self.resume_since_s {
            Some(prev) if now_s >= prev => prev,
            _ => {
                self.resume_since_s = Some(now_s);
                now_s
            }
        };
        if now_s - since >= self.cfg.clear_hold_s {
            self.reanchor(None, 0.0, 0.0, now_s);
            return true;
        }
        false
    }

    pub(crate) fn moved_from(&self, from: [f64; 3], pos: [f64; 3]) -> bool {
        (pos[0] - from[0]).hypot(pos[1] - from[1]).hypot(pos[2] - from[2])
            >= self.cfg.progress_dist_m
    }

    /// Advance the physical progress watchdog for one control tick.
    #[allow(clippy::too_many_arguments)]
    pub fn update(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        yaw_err: f64,
        physical_speed_mps: f64,
        now_s: f64,
        corridor_dynamic_blocking: bool,
        wall_to_wall_blocked: bool,
    ) -> ProgressStatus {
        self.update_scaled(
            pos,
            yaw,
            yaw_err,
            physical_speed_mps,
            now_s,
            corridor_dynamic_blocking,
            wall_to_wall_blocked,
            1.0,
        )
    }

    /// Advance the physical progress watchdog using 3D displacement and an optional
    /// stall-timeout scale (`[1.0, 4.0]`) for slow speed caps and stair climbing.
    #[allow(clippy::too_many_arguments)]
    pub fn update_scaled(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        yaw_err: f64,
        physical_speed_mps: f64,
        now_s: f64,
        corridor_dynamic_blocking: bool,
        wall_to_wall_blocked: bool,
        timeout_scale: f64,
    ) -> ProgressStatus {
        if !finite3(pos) || !yaw.is_finite() || !now_s.is_finite() {
            return if self.stalled_since_s.is_some() {
                ProgressStatus::Stalled
            } else {
                ProgressStatus::Progressing
            };
        }

        let abs_yaw_err = finite_zero(yaw_err).abs();
        let speed = finite_zero(physical_speed_mps).abs();
        let active_status = if corridor_dynamic_blocking {
            ProgressStatus::PausedDynamic
        } else {
            ProgressStatus::Progressing
        };

        let clock_regressed = self.last_t.is_some_and(|prev| now_s < prev);
        if self.anchor_pos.is_none() || clock_regressed {
            self.reanchor(Some(pos), yaw, abs_yaw_err, now_s);
            if corridor_dynamic_blocking {
                self.dynamic_pause_since_s = Some(now_s);
            }
            self.last_t = Some(now_s);
            return active_status;
        }

        let dt = self.last_t.map_or(0.0, |prev| (now_s - prev).max(0.0));
        self.last_t = Some(now_s);

        let anchor = self.anchor_pos.unwrap();
        let moved_physically = self.moved_from(anchor, pos);
        let yaw_improved = (self.anchor_yaw_err > self.cfg.yaw_progress_min_err_rad
            && (self.anchor_yaw_err - abs_yaw_err) >= self.cfg.progress_yaw_rad)
            || (abs_yaw_err > 1.8
                && normalize_angle(yaw - self.anchor_yaw).abs() >= self.cfg.progress_yaw_rad);

        if moved_physically || yaw_improved {
            self.reanchor(Some(pos), yaw, abs_yaw_err, now_s);
            if corridor_dynamic_blocking {
                self.dynamic_pause_since_s = Some(now_s);
            }
            return active_status;
        }

        if corridor_dynamic_blocking {
            let since = match self.dynamic_pause_since_s {
                Some(prev) if now_s >= prev => prev,
                _ => {
                    self.dynamic_pause_since_s = Some(now_s);
                    now_s
                }
            };
            // Cap dynamic pause at max_dynamic_pause_s so stalled pedestrians cannot livelock.
            if now_s - since < self.cfg.max_dynamic_pause_s {
                self.anchor_t += dt;
                self.clear_since_s = None;
                self.stalled_since_s = None;
                self.resume_since_s = None;
                return ProgressStatus::PausedDynamic;
            }
        } else {
            self.dynamic_pause_since_s = None;
        }

        let elapsed_s = (now_s - self.anchor_t).max(0.0);
        let scale = if timeout_scale.is_finite() {
            timeout_scale.clamp(1.0, 4.0)
        } else {
            1.0
        };
        let timeout_s = if wall_to_wall_blocked && speed < self.cfg.dead_end_speed_mps {
            self.cfg.dead_end_timeout_s * scale.min(2.0)
        } else {
            self.cfg.stall_timeout_s * scale
        };

        if elapsed_s >= timeout_s {
            self.clear_since_s = None;
            if self.stalled_since_s.is_none() {
                self.stalled_since_s = Some(now_s);
            }
            return ProgressStatus::Stalled;
        }

        if self.stalled_since_s.is_some() {
            let clear_since = *self.clear_since_s.get_or_insert(now_s);
            if now_s - clear_since >= self.cfg.clear_hold_s {
                self.stalled_since_s = None;
                self.clear_since_s = None;
                self.resume_since_s = None;
                return ProgressStatus::Progressing;
            }
            return ProgressStatus::Stalled;
        }

        self.clear_since_s = None;
        self.resume_since_s = None;
        ProgressStatus::Progressing
    }
}

// ============================================================================
// CorridorDynamicFilter
// ============================================================================

/// Zero-allocation forward-corridor filter for predicted dynamic obstacles.
pub struct CorridorDynamicFilter;

#[derive(Clone, Copy)]
enum RouteRef<'a> {
    Points(&'a [[f64; 3]]),
    Flat(&'a [f64]),
}

impl<'a> RouteRef<'a> {
    #[inline]
    fn len(&self) -> usize {
        match self {
            Self::Points(pts) => pts.len(),
            Self::Flat(flat) => flat.len() / 3,
        }
    }

    #[inline]
    fn get(&self, idx: usize) -> [f64; 3] {
        match self {
            Self::Points(pts) => pts[idx],
            Self::Flat(flat) => [flat[3 * idx], flat[3 * idx + 1], flat[3 * idx + 2]],
        }
    }
}

#[inline]
fn point_to_seg_dist_sq(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    let t = if len_sq > 1e-18 {
        (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let dx = p[0] - (a[0] + t * abx);
    let dy = p[1] - (a[1] + t * aby);
    dx * dx + dy * dy
}

#[inline]
fn cross_2d(o: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

#[inline]
fn seg_to_seg_dist_sq(p0: [f64; 2], p1: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let c1 = cross_2d(p0, p1, a);
    let c2 = cross_2d(p0, p1, b);
    let c3 = cross_2d(a, b, p0);
    let c4 = cross_2d(a, b, p1);
    if ((c1 > 0.0 && c2 < 0.0) || (c1 < 0.0 && c2 > 0.0))
        && ((c3 > 0.0 && c4 < 0.0) || (c3 < 0.0 && c4 > 0.0))
    {
        return 0.0;
    }
    point_to_seg_dist_sq(p0, a, b)
        .min(point_to_seg_dist_sq(p1, a, b))
        .min(point_to_seg_dist_sq(a, p0, p1))
        .min(point_to_seg_dist_sq(b, p0, p1))
}

/// Return true if any point on segment `p0 -> p1` lies within `radius_m` of `pos`
/// in the robot's forward hemisphere `(q - pos) . (cy, sy) >= 0`.
#[inline]
fn in_forward_hemisphere(
    pos: [f64; 2],
    cy: f64,
    sy: f64,
    p0: [f64; 2],
    p1: [f64; 2],
    radius_sq: f64,
) -> bool {
    let f0 = (p0[0] - pos[0]) * cy + (p0[1] - pos[1]) * sy;
    let f1 = (p1[0] - pos[0]) * cy + (p1[1] - pos[1]) * sy;
    if f0 < 0.0 && f1 < 0.0 {
        return false;
    }
    let (q0, q1) = if f0 >= 0.0 && f1 >= 0.0 {
        (p0, p1)
    } else if f0 < 0.0 {
        let t = (-f0 / (f1 - f0)).clamp(0.0, 1.0);
        ([p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])], p1)
    } else {
        let t = (f0 / (f0 - f1)).clamp(0.0, 1.0);
        (p0, [p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])])
    };
    point_to_seg_dist_sq(pos, q0, q1) <= radius_sq
}

/// Locate the closest 3D point on `route` to `pos`, returning `(seg_idx, seg_t)`.
fn closest_route_proj(pos: [f64; 3], route: RouteRef<'_>) -> Option<(usize, f64)> {
    let n = route.len();
    if n < 2 {
        return None;
    }
    let mut best: Option<(usize, f64, f64)> = None;
    for i in 0..(n - 1) {
        let a = route.get(i);
        let b = route.get(i + 1);
        if !finite3(a) || !finite3(b) {
            continue;
        }
        let abx = b[0] - a[0];
        let aby = b[1] - a[1];
        let abz = b[2] - a[2];
        let len_sq = abx * abx + aby * aby + abz * abz;
        let t = if len_sq > 1e-18 {
            (((pos[0] - a[0]) * abx + (pos[1] - a[1]) * aby + (pos[2] - a[2]) * abz) / len_sq)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dx = pos[0] - (a[0] + t * abx);
        let dy = pos[1] - (a[1] + t * aby);
        let dz = pos[2] - (a[2] + t * abz);
        let d2 = dx * dx + dy * dy + dz * dz;
        if best.is_none_or(|(_, _, bd2)| d2 < bd2) {
            best = Some((i, t, d2));
        }
    }
    best.map(|(i, t, _)| (i, t))
}

fn hits_forward_corridor(
    p0: [f64; 2],
    p1: [f64; 2],
    pos: [f64; 3],
    route: RouteRef<'_>,
    proj: Option<(usize, f64)>,
    corridor_ahead_m: f64,
    half_width_sq: f64,
) -> bool {
    if corridor_ahead_m <= 0.0 {
        return false;
    }
    let n = route.len();
    if n == 1 {
        let g = route.get(0);
        if !finite3(g) {
            return false;
        }
        let dx = g[0] - pos[0];
        let dy = g[1] - pos[1];
        let dist = dx.hypot(dy);
        let end = if dist > corridor_ahead_m && dist > 1e-9 {
            let s = corridor_ahead_m / dist;
            [pos[0] + dx * s, pos[1] + dy * s]
        } else {
            [g[0], g[1]]
        };
        return seg_to_seg_dist_sq(p0, p1, [pos[0], pos[1]], end) <= half_width_sq;
    }

    let Some((start_seg, start_t)) = proj else {
        return false;
    };
    let a0 = route.get(start_seg);
    let b0 = route.get(start_seg + 1);
    let mut cur = [
        a0[0] + start_t * (b0[0] - a0[0]),
        a0[1] + start_t * (b0[1] - a0[1]),
    ];
    let mut remaining = corridor_ahead_m;

    for i in start_seg..(n - 1) {
        let next_pt = route.get(i + 1);
        if !finite3(next_pt) {
            break;
        }
        let next = [next_pt[0], next_pt[1]];
        let dx = next[0] - cur[0];
        let dy = next[1] - cur[1];
        let seg_len = dx.hypot(dy);
        if seg_len > 1e-9 {
            let seg_end = if seg_len >= remaining {
                let frac = remaining / seg_len;
                [cur[0] + frac * dx, cur[1] + frac * dy]
            } else {
                next
            };
            if seg_to_seg_dist_sq(p0, p1, cur, seg_end) <= half_width_sq {
                return true;
            }
            if seg_len >= remaining {
                break;
            }
            remaining -= seg_len;
        }
        cur = next;
    }
    false
}

impl CorridorDynamicFilter {
    fn count_inner(
        pos: [f64; 3],
        yaw: f64,
        route: RouteRef<'_>,
        preds: &[LtScanPrediction],
        corridor_ahead_m: f64,
        half_width_m: f64,
    ) -> usize {
        if preds.is_empty() || !finite3(pos) || !yaw.is_finite() {
            return 0;
        }
        let ahead = finite_nonneg(corridor_ahead_m);
        let half_w = finite_nonneg(half_width_m);
        let half_w_sq = half_w * half_w;
        let prox_sq = FORWARD_PROX_M * FORWARD_PROX_M;
        let (sy, cy) = yaw.sin_cos();
        let pos_xy = [pos[0], pos[1]];
        let z_lo = pos[2] - Z_BAND_HALF_M;
        let z_hi = pos[2] + Z_BAND_HALF_M;
        let proj = closest_route_proj(pos, route);

        let mut count = 0usize;
        for pred in preds {
            if !pred.start_x.is_finite()
                || !pred.start_y.is_finite()
                || !pred.end_x.is_finite()
                || !pred.end_y.is_finite()
                || !pred.min_z.is_finite()
                || !pred.max_z.is_finite()
            {
                continue;
            }
            let p_z_lo = pred.min_z.min(pred.max_z);
            let p_z_hi = pred.min_z.max(pred.max_z);
            if p_z_hi < z_lo || p_z_lo > z_hi {
                continue;
            }
            let p0 = [pred.start_x, pred.start_y];
            let p1 = [pred.end_x, pred.end_y];
            if in_forward_hemisphere(pos_xy, cy, sy, p0, p1, prox_sq)
                || hits_forward_corridor(p0, p1, pos, route, proj, ahead, half_w_sq)
            {
                count += 1;
            }
        }
        count
    }

    /// Count dynamic predictions blocking the next `corridor_ahead_m` of `ref_path`
    /// (within `half_width_m`) or within `1.2 m` in the robot's forward hemisphere,
    /// filtered to the robot's Z-band (`|dz| <= 1.2 m`).
    pub fn count_blocking_predictions(
        pos: [f64; 3], yaw: f64, ref_path: &[[f64; 3]], preds: &[LtScanPrediction],
        corridor_ahead_m: f64, half_width_m: f64,
    ) -> usize {
        Self::count_inner(pos, yaw, RouteRef::Points(ref_path), preds, corridor_ahead_m, half_width_m)
    }

    /// Zero-allocation variant reading predictions from a [`ScanGridView`] over a flat route slice.
    pub fn count_blocking_view_flat(
        pos: [f64; 3], yaw: f64, ref_flat: &[f64], view: &ScanGridView<'_>,
        corridor_ahead_m: f64, half_width_m: f64,
    ) -> usize {
        Self::count_inner(pos, yaw, RouteRef::Flat(ref_flat), view.grid.predictions(), corridor_ahead_m, half_width_m)
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_nav_geom::body::ObbBox;
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

    fn make_test_grid(
        sx: i32,
        sy: i32,
        sz: i32,
        res: f64,
        robot_pos: [f64; 3],
        robot_yaw: f64,
        preds: Vec<LtScanPrediction>,
        obb: Option<ObbBox>,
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
            aabb_max: [
                (sx as f64) * res * 0.5,
                (sy as f64) * res * 0.5,
                (sz as f64) * res,
            ],
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        ScanGrid::from_parts(&cfg, Vec::new(), preds).with_obb_box(obb)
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

    // ActuatorModel zeroes sub-deadband creep, passes steering while walking, and derives min_turn_rate.
    #[test]
    fn actuator_deadband_and_steering() {
        let act = ActuatorModel::quadruped_default();
        assert!((act.min_turn_rate(1.2) - 0.45).abs() < 1e-12);
        assert!((act.min_turn_rate(0.30) - 0.30).abs() < 1e-12);

        // Pure sub-deadband commands produce zero/near-zero motion.
        let creep = act.effective_twist([0.05, 0.12, 0.30]);
        assert_eq!(creep, [0.0, 0.0, 0.0]);

        // Pure yaw above deadband (min_turn_rate = 0.45) turns decisively.
        let spin = act.effective_twist([0.0, 0.0, 0.45]);
        assert!(spin[2] > 0.43, "expected clear pure turn, got {spin:?}");

        // While walking forward above vx_deadband, gentle steering wz executes normally.
        let steer = act.effective_twist([0.45, 0.0, 0.12]);
        assert!((steer[0] - 0.45).abs() < 1e-9);
        assert!((steer[2] - 0.12).abs() < 1e-9);

        // Strong lateral strafe scales by vy_gain (0.45).
        let strafe = act.effective_twist([0.0, -0.24, 0.0]);
        assert!((strafe[1] - (-0.24 * 0.45)).abs() < 1e-9);

        // Continuity check across deadband transition.
        let prev = act.effective_twist([0.0, 0.0, 0.33])[2];
        let mid = act.effective_twist([0.0, 0.0, 0.36])[2];
        let hi = act.effective_twist([0.0, 0.0, 0.41])[2];
        assert!(prev < mid && mid < hi, "expected monotonic ramp: {prev} < {mid} < {hi}");
    }

    // GoalChecker latches across 5 cm spin drift, clears RL yaw deadband, and reaches inside yaw_tol.
    #[test]
    fn goal_checker_hysteresis_and_floor() {
        let act = ActuatorModel::quadruped_default();
        let mut checker = GoalChecker::default();
        let goal = [2.0, 0.0, 0.44];

        // Outside acceptance radius -> NotReached.
        let o0 = checker.check([1.50, 0.0, 0.44], 0.0, goal, Some(0.5 * PI), true, 0.28, 0.75, 1.0, act, None);
        assert_eq!(o0, GoalCheckOutcome::NotReached);

        // Inside acc_rad (0.24 <= 0.28) with small err=0.17 -> clamps to 0.45 rad/s floor; err=0.25 -> 2.4*0.25=0.60.
        let o1 = checker.check([1.76, 0.0, 0.44], 0.5 * PI - 0.17, goal, Some(0.5 * PI), true, 0.28, 0.75, 1.0, act, None);
        match o1 {
            GoalCheckOutcome::AlignYaw { raw_wz, yaw_err, blocked_reason } => {
                assert!(blocked_reason.is_none());
                assert!((yaw_err - 0.17).abs() < 1e-9);
                assert!((raw_wz - 0.45).abs() < 1e-9);
            }
            other => panic!("expected AlignYaw, got {other:?}"),
        }
        assert!(checker.is_aligning());

        // Drift 5 cm outside acc_rad (d = 0.33 <= 0.28 + 0.18) with err=0.25 -> stays latched at 2.4*0.25=0.60.
        let o2 = checker.check([1.67, 0.0, 0.44], 0.5 * PI - 0.25, goal, Some(0.5 * PI), true, 0.28, 0.75, 1.0, act, None);
        match o2 {
            GoalCheckOutcome::AlignYaw { raw_wz, blocked_reason: None, .. } => {
                assert!((raw_wz - 0.60).abs() < 1e-9);
            }
            other => panic!("expected proportional AlignYaw, got {other:?}"),
        }

        // Within yaw_tol (0.10 <= 0.15) -> Reached and unlatched.
        let o3 = checker.check([1.67, 0.0, 0.44], 0.5 * PI - 0.10, goal, Some(0.5 * PI), true, 0.28, 0.75, 1.0, act, None);
        assert_eq!(o3, GoalCheckOutcome::Reached);
        assert!(!checker.is_aligning());
    }

    // GoalChecker flips around a one-sided obstacle for an asymmetric 3D body when |err| > 1.2,
    // and fails fast in a bilateral tight slot.
    #[test]
    fn goal_checker_3d_turn_flip_and_slot() {
        let act = ActuatorModel::quadruped_default();
        let (sx, sy, sz, res) = (80, 80, 20, 0.05);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let inf = vec![0u8; bytes];
        let obb = ObbBox {
            center: [0.18, 0.0, 0.0],
            half_size: [0.36, 0.10, 0.10],
        };

        // Front-left pillar blocks CCW (+0.25) boom sweep while CW opposite sweep to +2.2 is clear.
        let mut wall_meas = vec![0u8; bytes];
        paint_box(&mut wall_meas, sx, sy, sz, res, [0.34, 0.20, 0.2], [0.46, 0.28, 0.9]);
        let g_wall = make_test_grid(
            sx,
            sy,
            sz,
            res,
            [0.0, 0.0, 0.44],
            0.0,
            Vec::new(),
            Some(obb),
        );
        let v_wall = g_wall.view(ScanBitmaps {
            inflated: &inf,
            measured: &wall_meas,
        });
        assert!(v_wall.turn_clear([0.0, 0.0, 0.44], 0.0, 0.0));
        assert!(!v_wall.turn_clear([0.0, 0.0, 0.44], 0.0, 0.25));
        let mut flip_checker = GoalChecker::default();
        let out_flip = flip_checker.check(
            [0.0, 0.0, 0.44],
            0.0,
            [0.0, 0.0, 0.44],
            Some(2.2),
            true,
            0.25,
            0.75,
            1.0,
            act,
            Some(&v_wall),
        );
        match out_flip {
            GoalCheckOutcome::AlignYaw { raw_wz, blocked_reason: None, .. } => {
                assert!(raw_wz < -0.40, "expected opposite CW flip, got {raw_wz}");
                assert_eq!(flip_checker.turn_dir(), -1);
            }
            other => panic!("expected opposite-direction AlignYaw flip, got {other:?}"),
        }

        // Bilateral pillars on both front-left and front-right block CCW and CW -> fail fast.
        paint_box(&mut wall_meas, sx, sy, sz, res, [0.34, -0.28, 0.2], [0.46, -0.20, 0.9]);
        let v_slot = g_wall.view(ScanBitmaps {
            inflated: &inf,
            measured: &wall_meas,
        });
        let mut slot_checker = GoalChecker::default();
        let out_slot = slot_checker.check(
            [0.0, 0.0, 0.44],
            0.0,
            [0.0, 0.0, 0.44],
            Some(2.2),
            true,
            0.25,
            0.75,
            1.0,
            act,
            Some(&v_slot),
        );
        assert!(matches!(
            out_slot,
            GoalCheckOutcome::AlignYaw {
                raw_wz,
                blocked_reason: Some("terminal_yaw_blocked"),
                ..
            } if raw_wz == 0.0
        ));
    }

    // ProgressChecker tracks real displacement/heading, pauses only on corridor dynamic blocks,
    // accelerates dead-end walls, and debounces 20 ms flicker.
    #[test]
    fn progress_checker_watchdog_and_debounce() {
        let mut pc = ProgressChecker::default();

        // Physical displacement >= 0.16 m resets anchor continuously.
        assert_eq!(pc.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.5, 0.0, false, false), ProgressStatus::Progressing);
        assert_eq!(pc.update([0.17, 0.0, 0.4], 0.0, 0.0, 0.5, 1.5, false, false), ProgressStatus::Progressing);
        assert_eq!(pc.update([0.18, 0.0, 0.4], 0.0, 0.0, 0.05, 3.0, false, false), ProgressStatus::Progressing);

        // Genuine heading improvement (>= 0.25 rad when anchor |yaw_err| > 0.55) resets anchor.
        let mut pc_yaw = ProgressChecker::default();
        assert_eq!(pc_yaw.update([0.0, 0.0, 0.4], 0.0, 2.0, 0.0, 0.0, false, false), ProgressStatus::Progressing);
        assert_eq!(pc_yaw.update([0.0, 0.0, 0.4], 0.30, 1.70, 0.0, 1.8, false, false), ProgressStatus::Progressing);
        assert_eq!(pc_yaw.update([0.0, 0.0, 0.4], 0.30, 1.70, 0.0, 5.5, false, false), ProgressStatus::Progressing);
        assert_eq!(pc_yaw.update([0.0, 0.0, 0.4], 0.30, 1.70, 0.0, 5.9, false, false), ProgressStatus::Stalled);

        // Corridor dynamic block pauses timer without resetting prior static elapsed time.
        let mut pc_dyn = ProgressChecker::default();
        assert_eq!(pc_dyn.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 1.0, false, false), ProgressStatus::Progressing);
        assert_eq!(pc_dyn.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 3.5, false, false), ProgressStatus::Progressing);
        assert_eq!(pc_dyn.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 6.0, true, false), ProgressStatus::PausedDynamic);
        // 2.5 s was accumulated before pause -> needs 1.5 s more once clear!
        assert_eq!(pc_dyn.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 7.0, false, false), ProgressStatus::Progressing);
        assert_eq!(pc_dyn.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 7.6, false, false), ProgressStatus::Stalled);

        // Stalled corridor pedestrian past max_dynamic_pause_s (4.0 s) resumes stall timer instead of livelocking.
        let mut pc_cap = ProgressChecker::default();
        assert_eq!(pc_cap.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 0.0, true, false), ProgressStatus::PausedDynamic);
        assert_eq!(pc_cap.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 3.5, true, false), ProgressStatus::PausedDynamic);
        assert_eq!(pc_cap.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 4.1, true, false), ProgressStatus::Progressing);
        assert_eq!(pc_cap.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 7.6, true, false), ProgressStatus::Stalled);

        // Wall-to-wall dead-end accelerates stall to 1.50 s and debounces 20 ms flicker for 0.30 s.
        let mut pc_dead = ProgressChecker::default();
        assert_eq!(pc_dead.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.05, 1.00, false, true), ProgressStatus::Progressing);
        assert_eq!(pc_dead.update([0.02, 0.0, 0.4], 0.0, 0.0, 0.05, 2.40, false, true), ProgressStatus::Progressing);
        assert_eq!(pc_dead.update([0.02, 0.0, 0.4], 0.0, 0.0, 0.05, 2.52, false, true), ProgressStatus::Stalled);
        // 20 ms flicker where wall_to_wall_blocked momentarily drops false: MUST stay Stalled!
        assert_eq!(pc_dead.update([0.02, 0.0, 0.4], 0.0, 0.0, 0.05, 2.54, false, false), ProgressStatus::Stalled);
        assert_eq!(pc_dead.update([0.02, 0.0, 0.4], 0.0, 0.0, 0.05, 2.60, false, false), ProgressStatus::Stalled);
        // Sustained clear condition >= 0.30 s (while elapsed < 4.0 s) releases stall latch.
        assert_eq!(pc_dead.update([0.02, 0.0, 0.4], 0.0, 0.0, 0.05, 2.85, false, false), ProgressStatus::Progressing);
    }

    // Active stall past full stall_timeout_s ignores 1-2 tick clear flicker, yet resumes and
    // re-anchors cleanly once a genuine clear opening holds >= clear_hold_s.
    #[test]
    fn progress_checker_debounced_resume() {
        let mut pc = ProgressChecker::default();
        assert_eq!(pc.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 1.00, false, false), ProgressStatus::Progressing);
        assert_eq!(pc.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 5.10, false, false), ProgressStatus::Stalled);
        assert!(pc.is_stalled());

        // 2x 20 ms clear_opening flicker while still stationary must NOT release the stall latch.
        let first = 5.12;
        let second = first + 0.02;
        assert!(!pc.try_resume(true, first));
        assert_eq!(pc.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, second, false, false), ProgressStatus::Stalled);
        assert!(!pc.try_resume(true, second));
        assert!(!pc.try_resume(false, second + 0.02));
        assert!(pc.is_stalled());

        // Sustained clear_opening across 50 Hz update ticks releases stall after >= 0.30 s and
        // re-anchors cleanly so the next update returns Progressing (no permanent stair deadlock).
        let mut resumed_at = None;
        for step in 0..25 {
            let t = 5.20 + (step as f64) * 0.02;
            let st = pc.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, t, false, false);
            assert_eq!(st, ProgressStatus::Stalled);
            if pc.try_resume(true, t) {
                resumed_at = Some(t);
                break;
            }
        }
        let t_res = resumed_at.expect("sustained clear opening must release stall");
        assert!(t_res >= 5.50 - 1e-9 && t_res <= 5.54, "expected ~0.30 s hold, got {t_res:.2}");
        assert!(!pc.is_stalled());
        assert_eq!(pc.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, t_res + 0.02, false, false), ProgressStatus::Progressing);
    }

    // Long-way ~180 deg turn rotating smoothly across +/-PI does not falsely stall while turning,
    // yet stalling stationary at high yaw error still escalates Stalled after stall_timeout_s.
    #[test]
    fn progress_checker_long_way_turn() {
        let mut pc = ProgressChecker::default();
        let target_yaw = 2.2_f64;
        let mut yaw = 0.0_f64;
        // Rotate CW (long way around, through +/-PI) for 3.6 s without translating.
        for step in 0..=180 {
            let t = step as f64 * 0.02;
            let err = normalize_angle(target_yaw - yaw);
            let st = pc.update([0.0, 0.0, 0.4], yaw, err, 0.0, t, false, false);
            assert_eq!(
                st,
                ProgressStatus::Progressing,
                "smooth long-way turn must not falsely stall at t={t:.2} yaw={yaw:.2} err={err:.2}"
            );
            yaw = normalize_angle(yaw - 0.90 * 0.02);
        }

        // Stationary robot at |yaw_err| = 2.5 must still escalate Stalled after stall_timeout_s.
        let mut pc_stuck = ProgressChecker::default();
        assert_eq!(pc_stuck.update([0.0, 0.0, 0.4], 0.0, 2.5, 0.0, 0.0, false, false), ProgressStatus::Progressing);
        assert_eq!(pc_stuck.update([0.0, 0.0, 0.4], 0.05, 2.5, 0.0, 4.1, false, false), ProgressStatus::Stalled);
    }

    // CorridorDynamicFilter ignores rear/parallel/other-floor actors and counts forward-corridor actors.
    #[test]
    fn corridor_filter_ignores_rear_and_counts_ahead() {
        let pos = [5.0, 0.0, 0.44];
        let yaw = 0.0;
        let ref_path = [[0.0, 0.0, 0.44], [5.0, 0.0, 0.44], [10.0, 0.0, 0.44]];
        let ref_flat = [0.0, 0.0, 0.44, 5.0, 0.0, 0.44, 10.0, 0.0, 0.44];

        // 1. Worker pacing 4-5 m behind robot -> MUST return 0!
        let rear_worker = [LtScanPrediction {
            start_x: 0.2,
            start_y: 0.0,
            end_x: 1.0,
            end_y: 0.0,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.7,
        }];
        assert_eq!(
            CorridorDynamicFilter::count_blocking_predictions(pos, yaw, &ref_path, &rear_worker, 3.0, 0.85),
            0
        );

        // 2. Worker in parallel aisle (y = 2.0 m) & worker on upper floor (z = 3.0..4.5 m) -> 0!
        let off_corridor = [
            LtScanPrediction {
                start_x: 6.2,
                start_y: 2.0,
                end_x: 7.0,
                end_y: 2.0,
                radius: 0.35,
                min_z: 0.0,
                max_z: 1.7,
            },
            LtScanPrediction {
                start_x: 6.2,
                start_y: 0.0,
                end_x: 6.5,
                end_y: 0.0,
                radius: 0.35,
                min_z: 3.0,
                max_z: 4.5,
            },
        ];
        assert_eq!(
            CorridorDynamicFilter::count_blocking_predictions(pos, yaw, &ref_path, &off_corridor, 3.0, 0.85),
            0
        );

        // 3. Pedestrian crossing the corridor 1.8 m ahead (endpoints outside half_width, segment crosses!).
        let crossing = [LtScanPrediction {
            start_x: 6.8,
            start_y: -1.6,
            end_x: 6.8,
            end_y: 1.6,
            radius: 0.35,
            min_z: 0.0,
            max_z: 1.7,
        }];
        assert_eq!(
            CorridorDynamicFilter::count_blocking_predictions(pos, yaw, &ref_path, &crossing, 3.0, 0.85),
            1
        );

        // 4. Empty route: forward hemisphere <= 1.2 m counts, rear hemisphere <= 1.2 m does not.
        let near_front_and_rear = [
            LtScanPrediction {
                start_x: 5.9,
                start_y: 0.2,
                end_x: 5.9,
                end_y: 0.2,
                radius: 0.35,
                min_z: 0.0,
                max_z: 1.6,
            },
            LtScanPrediction {
                start_x: 4.1,
                start_y: 0.0,
                end_x: 4.1,
                end_y: 0.0,
                radius: 0.35,
                min_z: 0.0,
                max_z: 1.6,
            },
        ];
        assert_eq!(
            CorridorDynamicFilter::count_blocking_predictions(pos, yaw, &[], &near_front_and_rear, 3.0, 0.85),
            1
        );

        // 5. ScanGridView helper matches direct slice call cleanly.
        let (sx, sy, sz, res) = (40, 40, 10, 0.1);
        let bytes = ((sx * sy * sz) as usize + 7) / 8;
        let zeros = vec![0u8; bytes];
        let grid = make_test_grid(sx, sy, sz, res, pos, yaw, crossing.to_vec(), None);
        let bits = ScanBitmaps { inflated: &zeros, measured: &zeros };
        let view = grid.view(bits);
        assert_eq!(
            CorridorDynamicFilter::count_blocking_view_flat(pos, yaw, &ref_flat, &view, 3.0, 0.85),
            1
        );
    }

    // 3D stair Z displacement counts as progress and timeout_scale extends slow/stair patience.
    #[test]
    fn progress_checker_3d_and_scaled() {
        let mut pc = ProgressChecker::default();
        assert_eq!(pc.update([0.0, 0.0, 0.0], 0.0, 0.0, 0.2, 0.0, false, false), ProgressStatus::Progressing);
        // Pure vertical climb >= progress_dist_m (0.16 m) re-anchors and prevents stalling past 2.0 s.
        assert_eq!(pc.update([0.0, 0.0, 0.20], 0.0, 0.0, 0.2, 1.5, false, false), ProgressStatus::Progressing);
        assert_eq!(pc.update([0.0, 0.0, 0.20], 0.0, 0.0, 0.2, 3.0, false, false), ProgressStatus::Progressing);

        let mut pc_slow = ProgressChecker::default();
        assert_eq!(
            pc_slow.update_scaled([0.0, 0.0, 0.0], 0.0, 0.0, 0.1, 0.0, false, false, 2.0),
            ProgressStatus::Progressing
        );
        // Default stall_timeout_s is 4.0 s; 2x scale holds until 8.0 s.
        assert_eq!(
            pc_slow.update_scaled([0.0, 0.0, 0.0], 0.0, 0.0, 0.1, 7.0, false, false, 2.0),
            ProgressStatus::Progressing
        );
        assert_eq!(
            pc_slow.update_scaled([0.0, 0.0, 0.0], 0.0, 0.0, 0.1, 8.2, false, false, 2.0),
            ProgressStatus::Stalled
        );

        // Dead-end timeout scales by scale.min(2.0) on slopes (3.0 s at 2.5x vs 1.50 s on flat).
        let mut pc_stair_dead = ProgressChecker::default();
        assert_eq!(
            pc_stair_dead.update_scaled([0.0, 0.0, 0.0], 0.0, 0.0, 0.05, 0.0, false, true, 2.5),
            ProgressStatus::Progressing
        );
        assert_eq!(
            pc_stair_dead.update_scaled([0.0, 0.0, 0.0], 0.0, 0.0, 0.05, 2.5, false, true, 2.5),
            ProgressStatus::Progressing
        );
        assert_eq!(
            pc_stair_dead.update_scaled([0.0, 0.0, 0.0], 0.0, 0.0, 0.05, 3.05, false, true, 2.5),
            ProgressStatus::Stalled
        );
    }
}
