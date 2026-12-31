//! Shared single-source-of-truth navigation gate primitives for `lingtu_nav_core`
//! and `lingtu_nav_rt`:
//! - [`ActuatorModel`]: quadruped locomotion lateral gain, lag, and turn-rate parameters.
//! - [`GoalChecker`]: Nav2 `SimpleGoalChecker`-aligned terminal arrival & immediate-step yaw alignment.
//! - [`ProgressChecker`]: Nav2 `SimpleProgressChecker`-aligned displacement & yaw-progress watchdog.
//! - [`CorridorDynamicFilter`]: zero-allocation forward-corridor dynamic actor filter.

use lingtu_nav_geom::scan_grid::{normalize_angle, LtScanPrediction, ScanGridView};

pub const DEFAULT_YAW_TOL_RAD: f64 = 0.15;
pub const TERMINAL_XY_HYSTERESIS_M: f64 = 0.18;
pub const TERMINAL_Z_HYSTERESIS_M: f64 = 0.10;
pub const DEFAULT_CORRIDOR_AHEAD_M: f64 = 3.0;
pub const DEFAULT_HALF_WIDTH_M: f64 = 0.85;
pub const FORWARD_PROX_M: f64 = 1.2;
pub const Z_BAND_HALF_M: f64 = 1.2;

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

// ============================================================================
// ActuatorModel
// ============================================================================

/// Quadruped locomotion deadband, lateral gain, and first-order lag parameters.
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

    /// Minimum pure-yaw command magnitude that reliably clears in-place yaw stiction.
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

    /// Smooth C1 quadruped deadband + lateral gain response for command safety gating.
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

#[inline]
fn smooth_deadband_gate(mag: f64, deadband: f64) -> f64 {
    if !deadband.is_finite() || deadband <= 1e-9 {
        return 1.0;
    }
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

// ============================================================================
// GoalChecker (Nav2 SimpleGoalChecker style)
// ============================================================================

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

#[derive(Clone, Copy, Debug)]
pub struct GoalChecker {
    yaw_tol_rad: f64,
    terminal_aligning: bool,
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
        }
    }

    pub fn reset(&mut self) {
        self.terminal_aligning = false;
    }

    pub fn on_new_path(&mut self) {
        self.reset();
    }

    #[inline]
    pub fn is_aligning(&self) -> bool {
        self.terminal_aligning
    }

    /// Stateful XY/Z arrival check + immediate-step 3D turn clearance (no 90 deg sweep veto).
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
        let yaw_err = normalize_angle(target_yaw_opt.unwrap() - yaw);
        if yaw_err.abs() <= self.yaw_tol_rad {
            self.reset();
            return GoalCheckOutcome::Reached;
        }

        let mut turn_dir = yaw_err.signum();
        if let Some(g) = grid {
            let target_yaw = target_yaw_opt.unwrap();
            let step_span = yaw_err.abs().min(0.25);
            let full_fwd = g.turn_clear(pos, yaw, target_yaw);
            if !full_fwd && g.turn_clear(pos, yaw, yaw - step_span * turn_dir) {
                // Prefer open opposite sweep around a nearby wall when direct sweep clips it.
                turn_dir = -turn_dir;
            } else if !g.turn_clear(pos, yaw, yaw + step_span * turn_dir) {
                if g.turn_clear(pos, yaw, yaw - step_span * turn_dir) {
                    turn_dir = -turn_dir;
                } else {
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
        let raw_wz = if w_cap > 0.0 {
            (2.4 * yaw_err.abs()).clamp(min_align_wz, w_cap) * turn_dir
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
// ProgressChecker (Nav2 SimpleProgressChecker style)
// ============================================================================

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
            progress_dist_m: 0.15,
            progress_yaw_rad: 0.20,
            yaw_progress_min_err_rad: 0.35,
            stall_timeout_s: 4.0,
            dead_end_timeout_s: 1.50,
            dead_end_speed_mps: 0.15,
            clear_hold_s: 0.30,
            max_dynamic_pause_s: 4.0,
        }
    }
}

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

/// Nav2 SimpleProgressChecker-aligned 3D physical displacement + yaw-alignment watchdog.
#[derive(Clone, Copy, Debug)]
pub struct ProgressChecker {
    cfg: ProgressCheckerConfig,
    anchor_pos: Option<[f64; 3]>,
    anchor_yaw: f64,
    anchor_yaw_err: f64,
    anchor_t: f64,
    last_t: Option<f64>,
    stalled: bool,
    dynamic_pause_since_s: Option<f64>,
    clear_since_s: Option<f64>,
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
        cfg.dead_end_timeout_s = positive_or(cfg.dead_end_timeout_s, d.dead_end_timeout_s)
            .min(cfg.stall_timeout_s);
        cfg.dead_end_speed_mps = positive_or(cfg.dead_end_speed_mps, d.dead_end_speed_mps);
        cfg.clear_hold_s = nonneg_or(cfg.clear_hold_s, d.clear_hold_s);
        cfg.max_dynamic_pause_s = nonneg_or(cfg.max_dynamic_pause_s, d.max_dynamic_pause_s);
        Self {
            cfg,
            anchor_pos: None,
            anchor_yaw: 0.0,
            anchor_yaw_err: 0.0,
            anchor_t: 0.0,
            last_t: None,
            stalled: false,
            dynamic_pause_since_s: None,
            clear_since_s: None,
        }
    }

    #[inline]
    fn reanchor(&mut self, pos: Option<[f64; 3]>, yaw: f64, yaw_err: f64, t: f64) {
        self.anchor_pos = pos;
        self.anchor_yaw = yaw;
        self.anchor_yaw_err = yaw_err;
        self.anchor_t = t;
        self.stalled = false;
        self.dynamic_pause_since_s = None;
        self.clear_since_s = None;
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
        self.stalled
    }

    pub(crate) fn moved_from(&self, from: [f64; 3], pos: [f64; 3]) -> bool {
        (pos[0] - from[0]).hypot(pos[1] - from[1]).hypot(pos[2] - from[2])
            >= self.cfg.progress_dist_m
    }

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
            pos, yaw, yaw_err, physical_speed_mps, now_s,
            corridor_dynamic_blocking, wall_to_wall_blocked, 1.0,
        )
    }

    /// Advance the physical progress watchdog. Any real 3D displacement >= `progress_dist_m`
    /// OR active yaw alignment >= `progress_yaw_rad` while misaligned re-anchors cleanly
    /// (never hair-triggers mid-turn stalls on 1-tick wall flicker).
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
            return if self.stalled { ProgressStatus::Stalled } else { ProgressStatus::Progressing };
        }
        let abs_yaw_err = finite_zero(yaw_err).abs();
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

        let moved_physically = self.moved_from(self.anchor_pos.unwrap(), pos);
        let turned_toward_path = self.anchor_yaw_err > self.cfg.yaw_progress_min_err_rad
            && (self.anchor_yaw_err - abs_yaw_err) >= self.cfg.progress_yaw_rad;
        if moved_physically || turned_toward_path {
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
            if now_s - since < self.cfg.max_dynamic_pause_s {
                self.anchor_t += dt;
                self.stalled = false;
                return ProgressStatus::PausedDynamic;
            }
        } else {
            self.dynamic_pause_since_s = None;
        }

        let elapsed_s = (now_s - self.anchor_t).max(0.0);
        let scale = if timeout_scale.is_finite() { timeout_scale.clamp(1.0, 4.0) } else { 1.0 };
        let dead_end_active = wall_to_wall_blocked
            && finite_zero(physical_speed_mps).abs() < self.cfg.dead_end_speed_mps;
        let timeout_s = if dead_end_active {
            self.cfg.dead_end_timeout_s * scale.min(2.0)
        } else {
            self.cfg.stall_timeout_s * scale
        };
        if elapsed_s >= timeout_s {
            self.stalled = true;
            self.clear_since_s = None;
            return ProgressStatus::Stalled;
        }
        // Keep a latched dead-end stall active across brief (< clear_hold_s) 1-tick LiDAR
        // flicker so BlockageGate is not reset into paralysis; only release after sustained open.
        if self.stalled {
            if dead_end_active {
                self.clear_since_s = None;
                return ProgressStatus::Stalled;
            }
            let since = match self.clear_since_s {
                Some(prev) if now_s >= prev => prev,
                _ => {
                    self.clear_since_s = Some(now_s);
                    now_s
                }
            };
            if now_s - since < self.cfg.clear_hold_s {
                return ProgressStatus::Stalled;
            }
        }
        self.clear_since_s = None;
        self.stalled = false;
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

impl CorridorDynamicFilter {
    pub fn count_blocking_predictions(
        pos: [f64; 3],
        yaw: f64,
        route: &[[f64; 3]],
        predictions: &[LtScanPrediction],
        corridor_ahead_m: f64,
        corridor_half_width_m: f64,
    ) -> usize {
        Self::count_impl(
            pos, yaw, RouteRef::Points(route), predictions, corridor_ahead_m, corridor_half_width_m,
        )
    }

    pub fn count_blocking_predictions_flat(
        pos: [f64; 3],
        yaw: f64,
        route_xyz: &[f64],
        predictions: &[LtScanPrediction],
        corridor_ahead_m: f64,
        corridor_half_width_m: f64,
    ) -> usize {
        Self::count_impl(
            pos, yaw, RouteRef::Flat(route_xyz), predictions, corridor_ahead_m, corridor_half_width_m,
        )
    }

    pub fn count_blocking_view_flat(
        pos: [f64; 3],
        yaw: f64,
        route_xyz: &[f64],
        grid: &ScanGridView<'_>,
        corridor_ahead_m: f64,
        corridor_half_width_m: f64,
    ) -> usize {
        if !grid.grid.valid() {
            return 0;
        }
        Self::count_impl(
            pos, yaw, RouteRef::Flat(route_xyz), grid.grid.predictions(),
            corridor_ahead_m, corridor_half_width_m,
        )
    }

    fn count_impl(
        pos: [f64; 3],
        yaw: f64,
        route: RouteRef<'_>,
        predictions: &[LtScanPrediction],
        corridor_ahead_m: f64,
        corridor_half_width_m: f64,
    ) -> usize {
        if !finite3(pos) || !yaw.is_finite() || predictions.is_empty() {
            return 0;
        }
        let ahead_m = positive_or(corridor_ahead_m, DEFAULT_CORRIDOR_AHEAD_M);
        let half_w = positive_or(corridor_half_width_m, DEFAULT_HALF_WIDTH_M);
        let (sy, cy) = yaw.sin_cos();

        let n = route.len();
        let (best_seg, best_t) = if n >= 2 {
            let mut b_seg = 0usize;
            let mut b_t = 0.0_f64;
            let mut b_d2 = f64::INFINITY;
            for i in 0..(n - 1) {
                let a = route.get(i);
                let b = route.get(i + 1);
                if !finite3(a) || !finite3(b) {
                    continue;
                }
                let vx = b[0] - a[0];
                let vy = b[1] - a[1];
                let vz = b[2] - a[2];
                let l2 = vx * vx + vy * vy + vz * vz;
                let t = if l2 > 1e-12 {
                    (((pos[0] - a[0]) * vx + (pos[1] - a[1]) * vy + (pos[2] - a[2]) * vz) / l2)
                        .clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let dx = pos[0] - (a[0] + t * vx);
                let dy = pos[1] - (a[1] + t * vy);
                let dz = pos[2] - (a[2] + t * vz);
                let d2 = dx * dx + dy * dy + dz * dz;
                if d2 < b_d2 {
                    b_d2 = d2;
                    b_seg = i;
                    b_t = t;
                }
            }
            (b_seg, b_t)
        } else {
            (0, 0.0)
        };

        let mut count = 0usize;
        for pred in predictions {
            if !(pred.start_x.is_finite()
                && pred.start_y.is_finite()
                && pred.end_x.is_finite()
                && pred.end_y.is_finite()
                && pred.radius.is_finite()
                && pred.min_z.is_finite()
                && pred.max_z.is_finite())
            {
                continue;
            }
            if pred.max_z < pos[2] - Z_BAND_HALF_M || pred.min_z > pos[2] + Z_BAND_HALF_M {
                continue;
            }
            let p0 = [pred.start_x, pred.start_y];
            let p1 = [pred.end_x, pred.end_y];
            let rad = pred.radius.max(0.0);
            let fwd_reach = FORWARD_PROX_M + rad;
            let dx0 = p0[0] - pos[0];
            let dy0 = p0[1] - pos[1];
            let dx1 = p1[0] - pos[0];
            let dy1 = p1[1] - pos[1];
            let in_fwd_hemi = (dx0 * cy + dy0 * sy) >= -0.15 || (dx1 * cy + dy1 * sy) >= -0.15;
            if in_fwd_hemi && point_to_seg_dist_sq([pos[0], pos[1]], p0, p1) <= fwd_reach * fwd_reach {
                count += 1;
                continue;
            }
            if n < 2 {
                continue;
            }
            let corridor_thr_sq = (half_w + rad) * (half_w + rad);
            let mut rem = ahead_m;
            let mut seg_i = best_seg;
            let mut seg_t = best_t;
            let mut hits_corridor = false;
            while seg_i + 1 < n && rem > 1e-6 {
                let a = route.get(seg_i);
                let b = route.get(seg_i + 1);
                if !finite3(a) || !finite3(b) {
                    seg_i += 1;
                    seg_t = 0.0;
                    continue;
                }
                let s0 = [a[0] + seg_t * (b[0] - a[0]), a[1] + seg_t * (b[1] - a[1])];
                let full_len = (b[0] - a[0]).hypot(b[1] - a[1]);
                let avail = (1.0 - seg_t) * full_len;
                let (s1, used) = if avail <= rem || full_len <= 1e-9 {
                    ([b[0], b[1]], avail)
                } else {
                    let t_end = seg_t + rem / full_len;
                    ([a[0] + t_end * (b[0] - a[0]), a[1] + t_end * (b[1] - a[1])], rem)
                };
                if seg_to_seg_dist_sq(p0, p1, s0, s1) <= corridor_thr_sq {
                    hits_corridor = true;
                    break;
                }
                rem -= used;
                seg_i += 1;
                seg_t = 0.0;
            }
            if hits_corridor {
                count += 1;
            }
        }
        count
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, ScanBitmaps, ScanGrid};

    #[test]
    fn goal_checker_hysteresis_and_floor() {
        let act = ActuatorModel::quadruped_default();
        let mut gc = GoalChecker::default();
        assert_eq!(
            gc.check([0.40, 0.0, 0.4], 0.0, [0.0, 0.0, 0.4], Some(1.0), true, 0.25, 0.75, 1.0, act, None),
            GoalCheckOutcome::NotReached
        );
        assert_eq!(
            gc.check([0.10, 0.0, 1.5], 0.0, [0.0, 0.0, 0.4], None, false, 0.25, 0.75, 1.0, act, None),
            GoalCheckOutcome::NotReached
        );
        assert_eq!(
            gc.check([0.15, 0.0, 0.4], 0.0, [0.0, 0.0, 0.4], None, false, 0.25, 0.75, 1.0, act, None),
            GoalCheckOutcome::Reached
        );
        match gc.check([0.10, 0.0, 0.4], 0.0, [0.0, 0.0, 0.4], Some(0.30), true, 0.25, 0.75, 1.0, act, None) {
            GoalCheckOutcome::AlignYaw { raw_wz, blocked_reason: None, .. } => {
                assert!(raw_wz >= act.min_turn_rate(1.0) - 1e-9);
            }
            other => panic!("expected AlignYaw, got {other:?}"),
        }
        assert!(matches!(
            gc.check([0.36, 0.0, 0.4], 0.10, [0.0, 0.0, 0.4], Some(0.30), true, 0.25, 0.75, 1.0, act, None),
            GoalCheckOutcome::AlignYaw { .. }
        ));
        assert_eq!(
            gc.check([0.36, 0.0, 0.4], 0.25, [0.0, 0.0, 0.4], Some(0.30), true, 0.25, 0.75, 1.0, act, None),
            GoalCheckOutcome::Reached
        );
    }

    #[test]
    fn progress_checker_yaw_and_dynamic_pause() {
        let mut pc = ProgressChecker::default();
        // Smooth 180 deg in-place turn toward path never falsely stalls.
        let target_yaw = 2.5_f64;
        let mut yaw = 0.0_f64;
        for step in 0..=250 {
            let t = step as f64 * 0.02;
            let err = normalize_angle(target_yaw - yaw);
            assert_eq!(
                pc.update([0.0, 0.0, 0.4], yaw, err, 0.0, t, false, true),
                ProgressStatus::Progressing
            );
            if err.abs() > 0.1 {
                yaw = normalize_angle(yaw + 0.60 * 0.02);
            }
        }
        // Stationary robot with no displacement and no yaw progress stalls after 4.0 s.
        let mut pc2 = ProgressChecker::default();
        assert_eq!(pc2.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 0.0, false, false), ProgressStatus::Progressing);
        assert_eq!(pc2.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 3.8, false, false), ProgressStatus::Progressing);
        assert_eq!(pc2.update([0.0, 0.0, 0.4], 0.0, 0.0, 0.0, 4.1, false, false), ProgressStatus::Stalled);
    }

    #[test]
    fn corridor_filter_ignores_rear_and_counts_ahead() {
        let pos = [5.0, 0.0, 0.44];
        let yaw = 0.0;
        let ref_path = [[0.0, 0.0, 0.44], [5.0, 0.0, 0.44], [10.0, 0.0, 0.44]];
        let rear_worker = [LtScanPrediction {
            start_x: 0.2, start_y: 0.0, end_x: 1.0, end_y: 0.0,
            radius: 0.35, min_z: 0.0, max_z: 1.7,
        }];
        assert_eq!(CorridorDynamicFilter::count_blocking_predictions(pos, yaw, &ref_path, &rear_worker, 3.0, 0.85), 0);
        let crossing = [LtScanPrediction {
            start_x: 6.8, start_y: -1.6, end_x: 6.8, end_y: 1.6,
            radius: 0.35, min_z: 0.0, max_z: 1.7,
        }];
        assert_eq!(CorridorDynamicFilter::count_blocking_predictions(pos, yaw, &ref_path, &crossing, 3.0, 0.85), 1);

        let gcfg = LtScanGridConfig {
            valid: 1, check_obstacle: 1, collision_valid: 1, allow_boundary_departure: 1,
            configured_resolution: 0.1, cylinder_offset: 0.17, cylinder_radius: 0.31,
            clearance_below: 0.05, clearance_above: 0.35, heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.0, heading_sweep_padding: 0.0,
            robot_yaw: 0.0, robot_pos: pos, prediction_age_s: 0.0, prediction_horizon_s: 2.0,
            size_x: 40, size_y: 40, size_z: 10, resolution: 0.1,
            aabb_min: [3.0, -2.0, 0.0], aabb_max: [7.0, 2.0, 1.0],
            grid_from_planning_translation: [0.0; 3], grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0, grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(), inflated_bytes: 0,
            measured_bits: std::ptr::null(), measured_bytes: 0,
            body_headings: std::ptr::null(), body_headings_count: 0,
            no_go_boxes: std::ptr::null(), no_go_count: 0,
            predictions: std::ptr::null(), prediction_count: 0,
        };
        let zeros = vec![0u8; (40usize * 40 * 10).div_ceil(8)];
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), crossing.to_vec());
        let view = grid.view(ScanBitmaps { inflated: &zeros, measured: &zeros });
        let ref_flat = [0.0, 0.0, 0.44, 5.0, 0.0, 0.44, 10.0, 0.0, 0.44];
        assert_eq!(CorridorDynamicFilter::count_blocking_view_flat(pos, yaw, &ref_flat, &view, 3.0, 0.85), 1);
    }
}
