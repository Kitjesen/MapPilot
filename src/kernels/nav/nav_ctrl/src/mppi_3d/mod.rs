//! 3D Full-Body / Twin-Cylinder MPPI Local Controller (`Mppi3dController`).
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only), zero heap allocations inside rollouts.
//! Combines Nav2-style MPPI sampling with 3D multi-level surface safety:
//! - Warm-start + uniform motion primitives + AR(1) Gaussian sampling.
//! - Unified exact 3D collision & support evaluation across search and verification.
//! - Fixed-temperature softmax + 5-pt Savitzky-Golay filter + clean rate-limited command shaper.
//! - Single Nav2-style physical progress watchdog (no embedded 2D A*, no binary heading freeze,
//!   no static backout FSM, no tick-1 deadband self-abort).

#[cfg(test)]
use std::f64::consts::PI;

use crate::control::{
    finite3, finite_clamp, finite_or, finite_twist, linear_speed, slew_asym,
    slew_twist_with_launch, LtNavTwist,
};
use crate::nav_gates::{
    ActuatorModel, CorridorDynamicFilter, GoalCheckOutcome, GoalChecker, ProgressChecker,
    ProgressCheckerConfig, DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
};
use lingtu_nav_geom::scan_grid::{
    closest_polyline_segment, normalize_angle, ScanGridView, SupportPose3d, SupportQueryFast,
};
use lingtu_nav_local::esdf_3d::{EsdfFlatPlane, EsdfZSlice, LocalEsdf3d};

const HORIZON_STEPS: usize = 18;
mod rollout;
mod seeds;
#[cfg(test)]
mod tests;

use rollout::{savitzky_golay_smooth, EvalBest};
use seeds::bounded_reverse_limit;

const HORIZON_DT_S: f64 = 0.10;
const K_FINE_NOISE: usize = 144;
const K_BROAD_NOISE: usize = 64;
const K_NOISE_TOTAL: usize = K_FINE_NOISE + K_BROAD_NOISE;
const K_MAX_SEEDS: usize = 64;
const K_MAX_TOTAL: usize = K_NOISE_TOTAL + K_MAX_SEEDS;
const RNG_INIT_SEED: u64 = 0x9E37_79B9_7F4A_7C15;
const MAX_FAST_PREDS: usize = 32;
const INFEASIBLE_COST: f64 = 1.0e18;
const REF_WINDOW_M: f64 = 3.6;
const REF_SAMPLE_STEP_M: f64 = 0.15;
const MAX_REF_SAMPLES: usize = 32;
// cos(1.02 rad) threshold for misaligned forward-motion soft penalty.
const COS_MISALIGN_THR: f64 = 0.52336595125165;

#[derive(Clone, Copy, Debug)]
pub struct Mppi3dConfig {
    pub max_speed_mps: f64,
    pub min_speed_mps: f64,
    pub max_lateral_mps: f64,
    pub max_accel_mps2: f64,
    pub max_yaw_rate_rad_s: f64,
    pub max_yaw_accel_rad_s2: f64,
    pub heading_align_enter_rad: f64,
    pub heading_align_exit_rad: f64,
    pub acceptance_radius_m: f64,
    pub height_tolerance_m: f64,
    /// Soft 3D ESDF repulsion margin outside the physical cylinder radius.
    pub esdf_margin_m: f64,
    /// Softmax inverse-temperature parameter.
    pub temperature: f64,
    /// Localization pose uncertainty standard deviation (m).
    pub loc_uncertainty_m: f64,
    /// Optional exact oriented-rectangle chassis half-extents `[half_length_m, half_width_m]`.
    pub rect_half_extents: Option<[f64; 2]>,
    /// Nominal base height above observed ground for supported terminal translation.
    pub support_height_m: f64,
    /// Hold heading and yield to orthogonal cross-traffic instead of bow-cutting off-route.
    pub cross_traffic_yield: bool,
    /// Quadruped locomotion lateral gain and first-order lag parameters.
    pub actuator: ActuatorModel,
}

impl Default for Mppi3dConfig {
    fn default() -> Self {
        Self {
            max_speed_mps: 0.8,
            min_speed_mps: 0.05,
            max_lateral_mps: 0.28,
            max_accel_mps2: 1.2,
            max_yaw_rate_rad_s: 1.2,
            max_yaw_accel_rad_s2: 2.0,
            heading_align_enter_rad: 0.90,
            heading_align_exit_rad: 0.35,
            acceptance_radius_m: 0.25,
            height_tolerance_m: 0.75,
            esdf_margin_m: 0.24,
            temperature: 0.45,
            loc_uncertainty_m: 0.0,
            rect_half_extents: None,
            support_height_m: 0.0,
            cross_traffic_yield: true,
            actuator: ActuatorModel::quadruped_default(),
        }
    }
}

#[derive(Clone, Debug)]
pub enum Mppi3dStepOutcome {
    Command {
        twist: LtNavTwist,
        progress: f64,
        execution_frozen: bool,
        yaw_error_rad: f64,
        min_clearance_m: f64,
        local_path: Vec<[f64; 3]>,
        margin_escaping: bool,
    },
    Reached,
    Blocked(&'static str),
}

#[derive(Clone, Copy, Debug, Default)]
struct RefSample {
    pos: [f64; 3],
    s: f64,
    tan_cos: f64,
    tan_sin: f64,
    slope_sin: f64,
    seg_vx: f64,
    seg_vy: f64,
    seg_inv_l2: f64,
    seg_inv_len: f64,
    seg_ds: f64,
    seg_inv_ds: f64,
    seg_dz: f64,
    seg_dslope: f64,
    seg_dtan_cos: f64,
    seg_dtan_sin: f64,
    stair_ahead: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct PrecompPred {
    min_z: f64,
    max_z: f64,
    hard_r: f64,
    hard_r_sq: f64,
    dyn_buf: f64,
    dyn_buf_sq: f64,
    dyn_soft_scale: f64,
    near_r: f64,
    inv_near_span: f64,
    near_weight: f64,
    stop_r: f64,
    stop_r_sq: f64,
    start_xy: [f64; 2],
    curr_xy: [f64; 2],
    vel_xy: [f64; 2],
    tube_r: f64,
    tube_r_sq: f64,
    tube_cull_r_sq: f64,
    inv_tube_r: f64,
    broad_cull_sq: f64,
    rdx: f64,
    rdy: f64,
    inv_rlen: f64,
    inv_rlen_sq: f64,
    has_tube: bool,
    mid_xy: [[f64; 2]; HORIZON_STEPS],
    end_xy: [[f64; 2]; HORIZON_STEPS],
}

#[derive(Clone, Copy)]
struct RolloutEval {
    feasible: bool,
    cost: f64,
    end_s: f64,
    end_cross: f64,
    min_clearance_m: f64,
    lateral_bias: f64,
    escaped_margin: bool,
}

/// Tick-invariant rollout context passed by single reference.
struct RolloutCtx<'a> {
    start_pos: [f64; 3],
    start_yaw: f64,
    start_cy: f64,
    start_sy: f64,
    init_exec_u: [f64; 3],
    inflight_u: [f64; 3],
    delay_frac: f64,
    start_s: f64,
    start_pitch_sin: f64,
    start_roll_abs: f64,
    start_supported: bool,
    enforce_unobs_cliff: bool,
    z_ref_offset: f64,
    step_z_bias: f64,
    target_s: f64,
    target_pt: [f64; 3],
    goal_xyz: [f64; 3],
    goal_yaw_sc: Option<(f64, f64)>,
    align_terminal_yaw: bool,
    acc_rad: f64,
    cyl_rad: f64,
    cyl_off: f64,
    rect_corner_guard: Option<(f64, f64, f64, f64)>,
    in_start_margin: bool,
    on_slope: bool,
    turn_blocked: bool,
    reverse_yield: bool,
    soft_dyn: bool,
    departure_floor: f64,
    esdf_valid: bool,
    eff_esdf_margin: f64,
    temp: f64,
    inv_margin: f64,
    crit_margin: f64,
    inv_crit: f64,
    cross_w: f64,
    bypass_active: bool,
    detour_side: i8,
    end_goal_s_thr: f64,
    flat_plane: Option<EsdfFlatPlane<'a>>,
    flat_z_slice: Option<EsdfZSlice>,
    flat_occ_z: Option<usize>,
    has_full_body: bool,
    lat_slip_vy: f64,
    vy_gain: f64,
    lag_alpha: f64,
    grid: &'a ScanGridView<'a>,
    esdf: &'a LocalEsdf3d,
}

/// Deterministic 3D MPPI local controller with pre-allocated scratch buffers.
pub struct Mppi3dController {
    u_seq: [[f64; 3]; HORIZON_STEPS],
    rng_state: u64,
    last_ess: f64,
    candidates: Vec<[[f64; 3]; HORIZON_STEPS]>,
    eval_scratch: Vec<RolloutEval>,
    costs: [f64; K_MAX_TOTAL],
    feasible: [bool; K_MAX_TOTAL],
    lateral_bias: [f64; K_MAX_TOTAL],
    pred_cache: [PrecompPred; MAX_FAST_PREDS],
    pred_cache_len: usize,
    ref_local: [RefSample; MAX_REF_SAMPLES],
    ref_len: usize,
    ref_total_s: f64,
    ref_back_z: Option<(f64, f64)>,
    ref_is_flat: bool,
    ref_is_straight: bool,
    ref_cum_s: Vec<f64>,
    ref_cum_key: (usize, usize, [u64; 9]),
    path_cursor: usize,
    last_cmd: LtNavTwist,
    cmd_hist: [(f64, f64); 8],
    cmd_hist_len: u8,
    lat_slip_vy: f64,
    exp_vy: f64,
    last_step_s: Option<f64>,
    last_pos: Option<[f64; 3]>,
    last_yaw_error_rad: f64,
    detour_side: i8,
    detour_hold_until_s: f64,
    reverse_yield_until_s: f64,
    prev_preds: [(f64, f64, f64, f64); MAX_FAST_PREDS],
    prev_pred_len: usize,
    prev_pred_stamp_s: f64,
    dyn_cp_pad_m: f64,
    goal_checker: GoalChecker,
    progress_checker: ProgressChecker,
    consecutive_blocked: u32,
}

impl Default for Mppi3dController {
    fn default() -> Self {
        Self::new()
    }
}

impl Mppi3dController {
    pub fn new() -> Self {
        Self {
            u_seq: [[0.0; 3]; HORIZON_STEPS], rng_state: RNG_INIT_SEED, last_ess: 1.0,
            candidates: vec![[[0.0; 3]; HORIZON_STEPS]; K_MAX_TOTAL],
            eval_scratch: vec![RolloutEval::infeasible(); K_MAX_TOTAL],
            costs: [INFEASIBLE_COST; K_MAX_TOTAL], feasible: [false; K_MAX_TOTAL],
            lateral_bias: [0.0; K_MAX_TOTAL], pred_cache: [PrecompPred::default(); MAX_FAST_PREDS],
            pred_cache_len: 0, ref_local: [RefSample::default(); MAX_REF_SAMPLES],
            ref_len: 0, ref_total_s: 0.0, ref_back_z: None, ref_is_flat: true, ref_is_straight: false,
            ref_cum_s: Vec::new(), ref_cum_key: (0, 0, [0; 9]), path_cursor: 0,
            last_cmd: LtNavTwist::default(), cmd_hist: [(0.0, 0.0); 8], cmd_hist_len: 0,
            lat_slip_vy: 0.0, exp_vy: 0.0, last_step_s: None, last_pos: None,
            last_yaw_error_rad: 0.0, detour_side: 0, detour_hold_until_s: -1.0,
            reverse_yield_until_s: -1.0, prev_preds: [(0.0, 0.0, 0.0, 0.0); MAX_FAST_PREDS],
            prev_pred_len: 0, prev_pred_stamp_s: f64::NEG_INFINITY, dyn_cp_pad_m: 0.0,
            goal_checker: GoalChecker::default(),
            progress_checker: ProgressChecker::new(ProgressCheckerConfig::default()),
            consecutive_blocked: 0,
        }
    }

    pub fn reset(&mut self) {
        self.u_seq = [[0.0; 3]; HORIZON_STEPS];
        (self.rng_state, self.last_ess, self.pred_cache_len) = (RNG_INIT_SEED, 1.0, 0);
        (self.ref_len, self.ref_total_s, self.ref_back_z, self.ref_is_flat, self.ref_is_straight) = (0, 0.0, None, true, false);
        self.on_new_path();
        self.reset_shaper();
        (self.lat_slip_vy, self.exp_vy, self.last_step_s, self.last_pos, self.last_yaw_error_rad) = (0.0, 0.0, None, None, 0.0);
        (self.reverse_yield_until_s, self.prev_pred_len, self.prev_pred_stamp_s, self.dyn_cp_pad_m) = (-1.0, 0, f64::NEG_INFINITY, 0.0);
    }

    fn advance_warm_start(&mut self, dt_s: f64) {
        if !(dt_s > 0.0) || !dt_s.is_finite() {
            return;
        }
        let steps_f = (dt_s / HORIZON_DT_S).min((HORIZON_STEPS - 1) as f64);
        let whole = steps_f.floor() as usize;
        let frac = (steps_f - whole as f64).clamp(0.0, 1.0);
        if whole > 0 {
            self.u_seq.copy_within(whole..HORIZON_STEPS, 0);
            let tail = self.u_seq[HORIZON_STEPS - 1];
            for u in &mut self.u_seq[(HORIZON_STEPS - whole)..] {
                *u = tail;
            }
        }
        if frac > 1e-9 {
            let keep = 1.0 - frac;
            for t in 0..(HORIZON_STEPS - 1) {
                let (a, b) = (self.u_seq[t], self.u_seq[t + 1]);
                self.u_seq[t] = [
                    keep * a[0] + frac * b[0],
                    keep * a[1] + frac * b[1],
                    keep * a[2] + frac * b[2],
                ];
            }
        }
    }

    pub fn reset_shaper(&mut self) {
        self.last_cmd = LtNavTwist::default();
        self.cmd_hist_len = 0;
    }

    /// Online conformal prediction nonconformity tracker + rate-invariant kinematic velocity
    /// low-pass (`tau = 60 ms`) for noisy/juking dynamic actors.
    /// Constant-velocity actors yield 0 residual and 0 lag; high-frequency tracker jitter is
    /// attenuated without slowing brand-new pop-ups or hiding residuals from `dyn_cp_pad_m`.
    fn update_conformal_dyn_pad(&mut self, grid: &ScanGridView<'_>, now_s: f64) {
        let preds = grid.grid.predictions();
        let (pred_age, pred_h) = grid.grid.prediction_timing();
        if preds.is_empty() || pred_h <= 0.0 || !now_s.is_finite() {
            if preds.is_empty() {
                self.prev_pred_len = 0;
                self.dyn_cp_pad_m *= 0.90;
                if self.dyn_cp_pad_m < 0.01 {
                    self.dyn_cp_pad_m = 0.0;
                }
            }
            return;
        }
        let scan_stamp = now_s - pred_age.max(0.0);
        let dt = scan_stamp - self.prev_pred_stamp_s;
        let n = preds.len().min(MAX_FAST_PREDS);
        if self.prev_pred_len == n && dt <= 1e-4 {
            return;
        }
        let inv_h = 1.0 / pred_h;
        // Attenuate high-rate (>12.5 Hz) differentiation jitter without double-filtering
        // lower-rate (5-10 Hz) upstream trackers that already smooth velocity over multiple scans.
        let vel_alpha = if dt > 0.0 && dt < 0.08 {
            1.0 - (-dt / 0.06).exp()
        } else {
            1.0
        };
        let mut max_res = 0.0_f64;
        let mut next_preds = [(0.0, 0.0, 0.0, 0.0); MAX_FAST_PREDS];
        for (dst, p) in next_preds[..n].iter_mut().zip(preds.iter()) {
            let vx = (p.end_x - p.start_x) * inv_h;
            let vy = (p.end_y - p.start_y) * inv_h;
            let mut best_d = 0.85_f64;
            let mut best_prev: Option<(f64, f64, f64, f64)> = None;
            if self.prev_pred_len > 0 && dt > 0.0 && dt <= 0.60 {
                for &(psx, psy, pvx, pvy) in &self.prev_preds[..self.prev_pred_len] {
                    let ex = psx + pvx * dt;
                    let ey = psy + pvy * dt;
                    let d = (p.start_x - ex).hypot(p.start_y - ey);
                    if d < best_d {
                        best_d = d;
                        best_prev = Some((ex, ey, pvx, pvy));
                    }
                }
            }
            if let Some((ex, ey, pvx, pvy)) = best_prev {
                let pos_err_rate = (p.start_x - ex).hypot(p.start_y - ey) / dt.max(0.08);
                let dv_mag = (vx - pvx).hypot(vy - pvy);
                let score = (0.35 * pos_err_rate + 0.45 * dv_mag - 0.14).clamp(0.0, 0.42);
                if score > max_res {
                    max_res = score;
                }
                *dst = (
                    p.start_x,
                    p.start_y,
                    pvx + vel_alpha * (vx - pvx),
                    pvy + vel_alpha * (vy - pvy),
                );
            } else {
                *dst = (p.start_x, p.start_y, vx, vy);
            }
        }
        if max_res > self.dyn_cp_pad_m {
            let rise = if dt > 0.0 && dt < 0.08 { 1.0 - (-dt / 0.125).exp() } else { 0.55 };
            self.dyn_cp_pad_m += rise * (max_res - self.dyn_cp_pad_m);
        } else {
            let decay = if dt > 0.0 && dt < 0.08 { (-dt / 6.6).exp() } else { 0.985 };
            self.dyn_cp_pad_m = (self.dyn_cp_pad_m * decay).max(max_res);
            if self.dyn_cp_pad_m < 0.01 {
                self.dyn_cp_pad_m = 0.0;
            }
        }
        self.prev_preds[..n].copy_from_slice(&next_preds[..n]);
        self.prev_pred_len = n;
        self.prev_pred_stamp_s = scan_stamp;
    }

    fn record_cmd_vx(&mut self, vx: f64, dt: f64) {
        if !(dt > 0.0) || !dt.is_finite() { return; }
        let len = self.cmd_hist_len as usize;
        if len < self.cmd_hist.len() {
            self.cmd_hist[len] = (vx, dt);
            self.cmd_hist_len += 1;
        } else {
            self.cmd_hist.copy_within(1.., 0);
            self.cmd_hist[self.cmd_hist.len() - 1] = (vx, dt);
        }
    }

    fn inflight_vx(&self, fallback: f64) -> (f64, f64) {
        let (mut elapsed, mut sum) = (0.0_f64, 0.0_f64);
        for &(vx, c_dt) in self.cmd_hist[..self.cmd_hist_len as usize].iter().rev() {
            let w = c_dt.min(0.06 - elapsed);
            if w <= 0.0 { break; }
            sum += vx * w;
            elapsed += w;
            if elapsed >= 0.06 - 1e-9 { break; }
        }
        if elapsed <= 1e-6 { (fallback, 0.0) } else { (sum / elapsed, (elapsed / HORIZON_DT_S).min(0.60)) }
    }

    pub fn sync_last_cmd(&mut self, cmd: LtNavTwist) {
        self.last_cmd = LtNavTwist { vx: finite_or(cmd.vx, 0.0), vy: finite_or(cmd.vy, 0.0), wz: finite_or(cmd.wz, 0.0) };
    }

    pub fn record_applied(&mut self, applied: LtNavTwist) { self.sync_last_cmd(applied); }

    pub fn on_new_path(&mut self) {
        self.path_cursor = 0;
        self.ref_cum_s.clear();
        self.ref_cum_key = (0, 0, [0; 9]);
        (self.detour_side, self.detour_hold_until_s, self.consecutive_blocked) = (0, -1.0, 0);
        self.goal_checker.reset();
        self.progress_checker.reset();
    }

    #[inline] pub fn last_yaw_error_rad(&self) -> f64 { self.last_yaw_error_rad }
    #[inline] pub fn aligning_heading(&self) -> bool { false }
    #[inline] pub fn consecutive_blocked(&self) -> u32 { self.consecutive_blocked }
    #[inline] pub fn detour_side(&self) -> i8 { self.detour_side }
    #[inline] pub fn last_ess(&self) -> f64 { self.last_ess }
    #[inline] pub fn escape_searches(&self) -> u64 { 0 }

    fn fail_blocked(&mut self, reason: &'static str) -> Mppi3dStepOutcome {
        self.consecutive_blocked = self.consecutive_blocked.saturating_add(1);
        if self.consecutive_blocked >= 3 || reason == "start_in_collision" {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
        }
        Mppi3dStepOutcome::Blocked(reason)
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_command(
        &mut self, cmd: LtNavTwist, dt_ctrl: f64, progress: f64, yaw_err: f64,
        min_clr: f64, local_path: Vec<[f64; 3]>, margin_escaping: bool,
    ) -> Mppi3dStepOutcome {
        self.record_cmd_vx(cmd.vx, dt_ctrl);
        self.last_yaw_error_rad = yaw_err;
        self.consecutive_blocked = 0;
        Mppi3dStepOutcome::Command {
            twist: cmd, progress, execution_frozen: false, yaw_error_rad: yaw_err,
            min_clearance_m: min_clr, local_path, margin_escaping,
        }
    }

    /// Compute active local Z elevation bounds `[z_min, z_max]` for lazy Z-band ESDF updates.
    pub fn local_z_bounds(pos: [f64; 3], reference_path: &[[f64; 3]], cylinder_offset_m: f64) -> (f64, f64) {
        if !finite3(pos) { return (f64::NEG_INFINITY, f64::INFINITY); }
        let (px, py, pz) = (pos[0], pos[1], pos[2]);
        let (mut z_lo, mut z_hi) = (pz, pz);
        for p in reference_path {
            let (dx, dy) = (p[0] - px, p[1] - py);
            if dx.abs() <= 4.5 && dy.abs() <= 4.5 && dx * dx + dy * dy <= 4.5 * 4.5 && (p[2] - pz).abs() <= 1.55 {
                (z_lo, z_hi) = (z_lo.min(p[2]), z_hi.max(p[2]));
            }
        }
        if z_hi - z_lo > 0.02 {
            let pad = (cylinder_offset_m.max(0.0) * 0.78 + 0.05).max(0.45);
            (z_lo - pad, z_hi + pad)
        } else {
            (z_lo, z_hi)
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn check_terminal_goal(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        dt_ctrl: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        v_min: f64,
        acc_max: f64,
        w_acc_max: f64,
        acc_rad: f64,
        h_tol: f64,
        cfg: &Mppi3dConfig,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) -> Option<Mppi3dStepOutcome> {
        match self.goal_checker.check(
            pos, yaw, goal_xyz, goal_yaw, align_terminal_yaw, acc_rad, h_tol, w_max, cfg.actuator, Some(grid),
        ) {
            GoalCheckOutcome::NotReached => None,
            GoalCheckOutcome::Reached => {
                self.reset();
                Some(Mppi3dStepOutcome::Reached)
            }
            GoalCheckOutcome::AlignYaw { raw_wz, yaw_err, blocked_reason } => {
                self.last_yaw_error_rad = yaw_err;
                if let Some(reason) = blocked_reason {
                    self.reset_shaper();
                    self.consecutive_blocked += 1;
                    return Some(Mppi3dStepOutcome::Blocked(reason));
                }
                let raw = LtNavTwist { vx: 0.0, vy: 0.0, wz: raw_wz };
                let cmd = self.shape_command(
                    raw, dt_ctrl, -v_max, v_max, vy_max, w_max, v_min, acc_max, w_acc_max, false,
                );
                self.consecutive_blocked = 0;
                Some(Mppi3dStepOutcome::Command {
                    twist: cmd,
                    progress: 0.99,
                    execution_frozen: true,
                    yaw_error_rad: yaw_err,
                    min_clearance_m: (esdf.twin_cylinder_distance_m(pos, yaw, grid.grid.cylinder_offset()) as f64
                        - grid.grid.cylinder_radius())
                    .max(0.0),
                    local_path: vec![pos, goal_xyz],
                    margin_escaping: false,
                })
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn build_rect_corner_guard(
        cfg: &Mppi3dConfig,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        esdf: &LocalEsdf3d,
        esdf_res_m: f64,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        start_pitch_sin: f64,
        start_esdf: f64,
    ) -> (Option<(f64, f64, f64, f64)>, bool) {
        let Some([hl, hw]) = cfg.rect_half_extents else {
            return (None, false);
        };
        if !hl.is_finite() || !hw.is_finite() || hl <= 0.06 || hw <= 0.06 {
            return (None, false);
        }
        let base_min_d = 0.004_f64;
        let (min_d, start_blocked) = if esdf.valid() {
            let pitch_sin = start_pitch_sin.clamp(-0.72, 0.72);
            let start_d = rollout::rect_corners_min_dist(
                flat_plane, esdf, pos, start_cy, start_sy, pitch_sin, hl, hw,
            ) as f64;
            let eff_start_d = start_d.min((start_esdf - hw).max(0.0));
            let md = if eff_start_d < base_min_d { eff_start_d.max(1.0e-4) } else { base_min_d };
            (md, start_d < md)
        } else {
            (base_min_d, false)
        };
        let corner_shell = min_d + hl.hypot(hw) + esdf_res_m + 0.02;
        (Some((hl, hw, min_d, corner_shell)), start_blocked)
    }

    /// Standard Nav2 MPPI fixed-temperature softmax + 5-pt Savitzky-Golay + exact verification.
    #[allow(clippy::too_many_arguments)]
    fn fuse_and_verify_control(
        &mut self,
        ctx: &RolloutCtx<'_>,
        best: &EvalBest,
        best_idx: usize,
        total_k: usize,
        temp: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        has_preds: bool,
    ) -> ([[f64; 3]; HORIZON_STEPS], [[f64; 3]; HORIZON_STEPS], RolloutEval, Vec<[f64; 3]>) {
        let best_vx0 = self.candidates[best_idx][0][0];
        let best_wz0 = self.candidates[best_idx][0][2];
        let best_rev = best_vx0 < -0.02;
        let best_side = self.lateral_bias[best_idx];
        let wz_guard = has_preds && best_wz0.abs() > 0.25;
        let inv_t = 1.0 / temp.max(0.05);
        let mut sum = [[0.0; 3]; HORIZON_STEPS];
        let (mut w_sum, mut w2_sum) = (0.0_f64, 0.0_f64);
        for k in 0..total_k {
            if !self.feasible[k] { continue; }
            if k != best_idx {
                let vx0 = self.candidates[k][0][0];
                let vx_early = vx0.min(self.candidates[k][1][0]).min(self.candidates[k][2][0]);
                if (!best_rev && vx_early < -0.02) || (best_rev && vx0 > -0.02) { continue; }
                if has_preds {
                    if best_side.abs() > 0.04 && self.lateral_bias[k] * best_side <= 0.0 { continue; }
                    if wz_guard && self.candidates[k][0][2] * best_wz0 < -0.05 { continue; }
                } else if best_side.abs() > 0.20 && self.lateral_bias[k] * best_side < -0.04 {
                    continue;
                }
            }
            let scaled = (self.costs[k] - best.min_cost).max(0.0) * inv_t;
            // exp(-13.815510557964274) == 1e-6; skip libm exp() for negligible tails.
            if scaled >= 13.815_510_557_964_274 {
                continue;
            }
            let w = (-scaled).exp();
            if w > 1e-6 {
                w_sum += w;
                w2_sum += w * w;
                let cand = &self.candidates[k];
                for t in 0..HORIZON_STEPS {
                    sum[t][0] += w * cand[t][0];
                    sum[t][1] += w * cand[t][1];
                    sum[t][2] += w * cand[t][2];
                }
            }
        }
        self.last_ess = if w2_sum > 1e-12 { (w_sum * w_sum) / w2_sum } else { 1.0 };
        let u_blend = if w_sum > 1e-9 && best.feasible_count > 1 {
            let inv_w = 1.0 / w_sum;
            for u in &mut sum { *u = [u[0] * inv_w, u[1] * inv_w, u[2] * inv_w]; }
            sum
        } else {
            self.candidates[best_idx]
        };

        let sg_v_lo = if best_rev { v_lo } else { 0.0 };
        let anchor = LtNavTwist { vx: u_blend[0][0], vy: u_blend[0][1], wz: u_blend[0][2] };
        let u_star = savitzky_golay_smooth(&u_blend, anchor, sg_v_lo, v_max, vy_max, w_max);
        let (star_eval, star_path) = self.eval_with_path::<true>(&u_star, ctx, has_preds);
        let cost_tol = if has_preds { 0.25 } else { 1.5 };
        let clr_drop = has_preds
            && best.best_eval.min_clearance_m >= 0.04
            && star_eval.min_clearance_m < best.best_eval.min_clearance_m - 0.03;
        if star_eval.feasible && star_eval.cost <= best.best_eval.cost + cost_tol && !clr_drop {
            (u_star, u_star, star_eval, star_path)
        } else {
            // Replay best_idx under the exact search predicate (STRICT_MID = false) so
            // fallback local_path always completes the full horizon without mid-step truncation.
            let (_, fb_path) = self.eval_with_path::<false>(&self.candidates[best_idx], ctx, has_preds);
            (self.candidates[best_idx], self.candidates[best_idx], best.best_eval, fb_path)
        }
    }

    /// Execute one 25-50 Hz local control tick using exact 3D `ScanGridView` + `LocalEsdf3d`.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        measured_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        now_s: f64,
        cfg: &Mppi3dConfig,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) -> Mppi3dStepOutcome {
        if !finite3(pos) || !yaw.is_finite() || !finite3(goal_xyz) {
            self.reset_shaper();
            return Mppi3dStepOutcome::Blocked("non_finite_state");
        }

        let warm_dt = match self.last_step_s {
            Some(prev) if now_s.is_finite() && now_s > prev => now_s - prev,
            _ => 0.0,
        };
        let dt_ctrl = match self.last_step_s {
            Some(prev) if now_s.is_finite() && now_s > prev => (now_s - prev).clamp(0.005, 0.10),
            Some(prev) if now_s.is_finite() && now_s <= prev => 0.0,
            _ => 0.02,
        };
        let first_step = self.last_step_s.is_none();
        if now_s.is_finite() {
            self.last_step_s = Some(now_s);
        }

        // Clear stale warm-start on large relocalization jumps.
        if let Some(prev_p) = self.last_pos {
            let (jx, jy, jz) = (pos[0] - prev_p[0], pos[1] - prev_p[1], (pos[2] - prev_p[2]).abs());
            if jx * jx + jy * jy > 0.50 * 0.50 || jz > 0.35 {
                self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                self.detour_side = 0;
                self.detour_hold_until_s = -1.0;
                self.reverse_yield_until_s = -1.0;
            }
        }
        self.last_pos = Some(pos);
        self.advance_warm_start(warm_dt);

        let loc_u = finite_clamp(cfg.loc_uncertainty_m, 0.0, 0.25, 0.0);
        let cfg_v_max = finite_clamp(cfg.max_speed_mps, 0.10, 2.5, 0.8);
        let v_max = if loc_u > 1e-4 {
            (cfg_v_max / (1.0 + 2.0 * loc_u)).max(0.25_f64.min(cfg_v_max))
        } else {
            cfg_v_max
        };
        let vy_max = finite_clamp(cfg.max_lateral_mps, 0.0, 0.50, 0.28).min(v_max);
        let w_max = finite_clamp(cfg.max_yaw_rate_rad_s, 0.20, 2.5, 1.2);
        let v_min = finite_clamp(cfg.min_speed_mps, 0.02, v_max, 0.05);
        let acc_max = finite_clamp(cfg.max_accel_mps2, 0.25, 4.0, 1.2);
        let w_acc_max = finite_clamp(cfg.max_yaw_accel_rad_s2, 0.5, 6.0, 2.0);
        let acc_rad = finite_clamp(cfg.acceptance_radius_m, 0.05, 5.0, 0.25);
        let h_tol = finite_clamp(cfg.height_tolerance_m, 0.10, 5.0, 0.75);
        let esdf_margin = finite_clamp(cfg.esdf_margin_m, 0.10, 0.45, 0.24).min(0.24);
        let temp = finite_clamp(cfg.temperature, 0.05, 5.0, 0.45);
        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();
        let d_goal_3d = (d_goal_xy * d_goal_xy + d_goal_z * d_goal_z).sqrt();

        // 1. Local 3D reference polyline & slope detection.
        let (start_s, progress) = self.extract_local_reference(pos, reference_path, goal_xyz);
        let (start_sy, start_cy) = yaw.sin_cos();
        // Use chassis-scale chord slope (~0.80 m) so isolated 1-waypoint TopoNav3D Z quantization
        // bumps on flat roads never falsely trigger `on_slope` (physical 4-wheel pitch still
        // triggers independently below).
        let macro_slope_sin = if !self.ref_is_flat && self.ref_len > 0 {
            self.wheelbase_slope_sin(start_s, 0.45).clamp(-0.78, 0.78)
        } else {
            0.0
        };
        let vert_other_floor_goal = d_goal_xy <= acc_rad && d_goal_z > h_tol;
        let has_full_body = grid.has_full_body();
        let on_slope = (!vert_other_floor_goal
            && !self.ref_is_flat
            && self.ref_len > 0
            && macro_slope_sin.abs() >= 0.20
            && macro_slope_sin.abs() <= 0.85)
            || (has_full_body
                && matches!(
                    grid.query_4wheel_support_fast([pos[0], pos[1]], start_cy, start_sy, pos[2], macro_slope_sin),
                    SupportQueryFast::Supported(sf) if sf.pose.pitch.abs() > 0.20
                ));
        let (term_acc_rad, term_h_tol) = if on_slope { (acc_rad.min(0.18), h_tol.min(0.25)) } else { (acc_rad, h_tol) };

        // 2. Terminal goal arrival & yaw alignment.
        if let Some(outcome) = self.check_terminal_goal(
            pos, yaw, goal_xyz, goal_yaw, align_terminal_yaw, dt_ctrl,
            v_max, vy_max, w_max, v_min, acc_max, w_acc_max, term_acc_rad, term_h_tol,
            cfg, grid, esdf,
        ) {
            return outcome;
        }

        let cyl_rad = grid.grid.cylinder_radius().max(0.10);
        let cyl_off = grid.grid.cylinder_offset().max(0.0);
        let (v_max, vy_max, w_max) = if on_slope { (v_max.min(0.50), vy_max.min(0.22), w_max.min(0.85)) } else { (v_max, vy_max, w_max) };
        let has_corridor_preds = if !grid.grid.predictions().is_empty() {
            let mut ref_pts = [[0.0; 3]; MAX_REF_SAMPLES];
            for (dst, src) in ref_pts[..self.ref_len].iter_mut().zip(&self.ref_local[..self.ref_len]) {
                *dst = src.pos;
            }
            CorridorDynamicFilter::count_blocking_predictions(
                pos, yaw, &ref_pts[..self.ref_len], grid.grid.predictions(),
                DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
            ) > 0
        } else {
            false
        };

        // 3. Starting 3D clearance & support state.
        let (_, _, start_cross, start_tan_cos, start_tan_sin, start_z_ref, start_slope_sin, _, _) =
            self.project_local(pos[0], pos[1], 0);
        let eff_start_slope = if !self.ref_is_flat && cyl_off > 0.05 {
            let wb_s = self.wheelbase_slope_sin(start_s, cyl_off);
            if wb_s.abs() > start_slope_sin.abs() { wb_s } else { start_slope_sin }
        } else {
            start_slope_sin
        };
        let start_pitch_sin = if eff_start_slope.abs() > 0.02 {
            (eff_start_slope * (start_cy * start_tan_cos + start_sy * start_tan_sin)).clamp(-0.78, 0.78)
        } else {
            0.0
        };
        let start_z_half = cyl_off * start_pitch_sin;
        let (mut step_z_bias, mut start_support_pitch_sin, mut start_support_roll_abs, mut start_supported) =
            (0.0_f64, start_pitch_sin, 0.0_f64, false);
        let (start_occ, start_z_eval) = if has_full_body {
            let (occ, sq) = grid.grounded_pose_occupancy_sc(pos, start_cy, start_sy, start_pitch_sin, true, false);
            let z_eval = if let SupportQueryFast::Supported(sf) = sq {
                step_z_bias = (sf.pose.base_z - pos[2]).clamp(-0.20, 0.20);
                start_support_pitch_sin = sf.pitch_sin.clamp(-0.78, 0.78);
                start_support_roll_abs = sf.pose.roll.abs();
                start_supported = true;
                sf.pose.base_z
            } else {
                pos[2]
            };
            (occ, z_eval)
        } else {
            (grid.cylinder_occupancy_pitched(pos, yaw, start_cy, start_sy, start_z_half), pos[2])
        };
        // Anchor unobserved reference-Z continuation to the grounded body elevation `start_z_eval`
        // so Supported -> Unobserved transitions do not inject an odometry-vs-map Z jump.
        let z_ref_offset = if start_z_ref.is_finite() { (start_z_eval - start_z_ref).clamp(-0.30, 0.30) } else { 0.0 };
        let start_esdf = esdf.twin_cylinder_distance_pitched(pos, start_cy, start_sy, cyl_off, start_z_half) as f64;

        // 4. Prediction cache & flat-floor ESDF slices.
        let measured_finite = finite_twist(measured_vel);
        let init_exec_u = if measured_finite {
            [measured_vel.vx, measured_vel.vy, measured_vel.wz]
        } else {
            [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz]
        };
        let measured_speed = if measured_vel.vx.is_finite() && measured_vel.vy.is_finite() {
            linear_speed(measured_vel)
        } else {
            0.0
        };
        let max_step_disp = (v_max.max(init_exec_u[0].abs()) + vy_max) * HORIZON_DT_S + 0.05;
        self.update_conformal_dyn_pad(grid, now_s);
        let ref_here_pt = if self.ref_len > 0 { self.sample_ref_at_s(start_s) } else { pos };
        let ref_here_esdf = if !grid.grid.predictions().is_empty() && self.ref_len > 0 {
            esdf.distance_m(ref_here_pt) as f64
        } else {
            start_esdf
        };
        let cp_room = (ref_here_esdf - cyl_rad - 0.68).clamp(0.0, 0.35);
        let eff_cp_pad = self.dyn_cp_pad_m.min(cp_room);
        self.prepare_pred_cache(grid, cyl_off, max_step_disp, loc_u, eff_cp_pad);
        let has_preds = self.pred_cache_len > 0;
        let flat_plane = if self.ref_is_flat && !on_slope { esdf.flat_plane(pos) } else { None };
        let flat_z_slice = if self.ref_is_flat && !on_slope && flat_plane.is_none() && esdf.valid() {
            Some(esdf.z_slice(pos[2]))
        } else {
            None
        };
        let flat_occ_z = if self.ref_is_flat && !grid.has_surface_layers() {
            grid.flat_occ_z_plane(pos[2])
        } else {
            None
        };

        let esdf_res_m = esdf.resolution_m() as f64;
        let (rect_corner_guard, rect_start_blocked) = if has_full_body {
            (None, false)
        } else {
            Self::build_rect_corner_guard(
                cfg, flat_plane, esdf, esdf_res_m, pos, start_cy, start_sy,
                start_support_pitch_sin, start_esdf,
            )
        };
        let in_start_margin = start_occ != 0 || rect_start_blocked;
        let departure_floor = if in_start_margin {
            let hard_floor = if has_full_body { 0.06 } else { cyl_rad * 0.50 };
            let deep_pen = if has_full_body {
                start_occ > 0 && (esdf.distance_m([pos[0], pos[1], start_z_eval]) as f64) < hard_floor
            } else {
                start_esdf < hard_floor
            };
            if grid.grid.no_go_pose(pos, yaw, 0.0) || deep_pen {
                return self.fail_blocked("start_in_collision");
            }
            (start_esdf - 0.05).max(hard_floor)
        } else {
            0.0
        };

        let horizon_reach = (v_max * (HORIZON_STEPS as f64) * HORIZON_DT_S).clamp(1.2, REF_WINDOW_M);
        let target_s = (start_s + horizon_reach).min(self.ref_total_s);
        let target_pt = self.sample_ref_at_s(target_s);
        let lookahead_pt = self.sample_ref_at_s(start_s + 0.65_f64.min(d_goal_3d.max(0.15)));
        let start_yaw_err =
            normalize_angle((lookahead_pt[1] - pos[1]).atan2(lookahead_pt[0] - pos[0]) - yaw);
        self.last_yaw_error_rad = start_yaw_err;

        // Online lateral-slip disturbance observer: activates ONLY on genuine external sideways drift
        // during steady static traversal (zero on dry floors & dynamic evasive maneuvers).
        if !has_preds && measured_finite && measured_vel.vx.abs() > 0.15 && measured_vel.wz.abs() < 0.30 {
            let res = measured_vel.vy - self.exp_vy;
            let genuine_slip = res.abs() > 0.03
                && (measured_vel.vy.abs() > self.exp_vy.abs() + 0.02 || measured_vel.vy * self.exp_vy < -1e-4);
            let target_slip = if genuine_slip { res.clamp(-0.25, 0.25) } else { 0.0 };
            self.lat_slip_vy += 0.35 * (target_slip - self.lat_slip_vy);
        } else {
            self.lat_slip_vy *= 0.85;
            if self.lat_slip_vy.abs() < 0.005 { self.lat_slip_vy = 0.0; }
        }
        let rect_turn_blocked = rect_corner_guard
            .is_some_and(|(rcx, rcy, rmin, _)| start_esdf < rcx.hypot(rcy) + rmin + 0.05);
        let steep_stair_pose = on_slope && (!start_supported || start_support_pitch_sin.abs() > 0.18);
        // Only unlock stationary in-place turn-blocked reverse when not already cruising forward
        // around an open obstacle corner (on-demand micro-backout still rescues hard deadlocks).
        let turn_blocked = !steep_stair_pose
            && !has_preds
            && init_exec_u[0] < 0.18
            && start_yaw_err.abs() > 0.85
            && ((!grid.turn_clear(pos, yaw, yaw + 1.55) && !grid.turn_clear(pos, yaw, yaw - 1.55)) || rect_turn_blocked);
        let (inflight_vx, delay_frac) = if has_preds { self.inflight_vx(init_exec_u[0]) } else { (init_exec_u[0], 0.0) };
        self.update_detour_side_hold(pos, ref_here_pt, start_tan_cos, start_tan_sin, start_cross, now_s, has_preds);
        let eff_esdf_margin = (esdf_margin + loc_u + 2.0 * self.lat_slip_vy.abs()).min(0.55);
        let crit_margin = (if has_preds { 0.05 } else { 0.07 } + 0.5 * loc_u + 1.5 * self.lat_slip_vy.abs()).min(eff_esdf_margin);
        let enforce_unobs_cliff = has_full_body
            && grid.grid.body_profile().is_some_and(|bp| grid.has_ground_or_void(pos[2], bp.support_height_m));
        let mut ctx = RolloutCtx {
            start_pos: pos, start_yaw: yaw, start_cy, start_sy, init_exec_u,
            inflight_u: [inflight_vx, 0.0, 0.0], delay_frac, start_s,
            start_pitch_sin: start_support_pitch_sin, start_roll_abs: start_support_roll_abs,
            start_supported, enforce_unobs_cliff, z_ref_offset, step_z_bias, target_s, target_pt,
            goal_xyz, goal_yaw_sc: goal_yaw.filter(|g| g.is_finite()).map(|g| g.sin_cos()),
            align_terminal_yaw: align_terminal_yaw && d_goal_3d <= 2.0 * acc_rad,
            acc_rad, cyl_rad, cyl_off, rect_corner_guard, in_start_margin, on_slope, turn_blocked,
            reverse_yield: false, soft_dyn: false, departure_floor, esdf_valid: esdf.valid(),
            eff_esdf_margin, temp, inv_margin: 1.0 / eff_esdf_margin.max(0.08),
            crit_margin, inv_crit: 1.0 / crit_margin.max(0.04),
            cross_w: if on_slope { 4.5 } else if has_preds { (1.4 - 1.3 * eff_cp_pad).max(0.85) } else { 2.2 },
            bypass_active: false, detour_side: self.detour_side, end_goal_s_thr: self.ref_total_s - 0.35,
            flat_plane, flat_z_slice, flat_occ_z, has_full_body, lat_slip_vy: self.lat_slip_vy,
            vy_gain: finite_clamp(cfg.actuator.vy_gain, 0.1, 1.5, 0.45),
            lag_alpha: cfg.actuator.lag_alpha(HORIZON_DT_S), grid, esdf,
        };

        // 5. Uniform motion-primitive seeds + AR(1) Gaussian MPPI sampling.
        let w_max = if (on_slope || (!self.ref_is_flat && ref_here_esdf < cyl_rad + 0.65)) && has_preds {
            w_max.min(0.32)
        } else {
            w_max
        };
        let v_rev_max = if on_slope {
            v_max.clamp(0.45_f64.min(v_max), 0.56_f64.min(v_max))
        } else {
            (0.85 * cfg_v_max).clamp(0.35_f64.min(cfg_v_max), 0.72_f64.min(cfg_v_max))
        };
        let mut v_lo = if in_start_margin || turn_blocked {
            -bounded_reverse_limit(v_max)
        } else {
            0.0
        };
        let shoulder_lat = ((ref_here_esdf - cyl_rad) - 0.08).clamp(0.48, 1.15);
        let mut core_k = self.build_core_seeds(
            pos, start_cy, start_sy, v_lo, v_max, vy_max, w_max, on_slope, shoulder_lat,
        );
        let mut best = EvalBest::new();
        self.eval_range(0..core_k, &ctx, has_preds, &mut best);
        // When pure pursuit collides with a 3D obstacle ahead, probe exact 3D open bypass lanes
        // laterally and shift `ctx.target_pt` onto the verified-clear shoulder gate so MPPI steers
        // smoothly around overhangs/curbs/doorway jambs without a 2D A* grid.
        if !has_preds && core_k > 1 && !self.feasible[1] && self.lat_slip_vy.abs() <= 0.02 {
            if let Some(lat_lane) = self.probe_open_bypass_lane(
                start_s, start_cross, z_ref_offset, has_full_body, on_slope, grid,
            ) {
                let is_rejoin = lat_lane == 0.0;
                let s_gate = (start_s + if is_rejoin { 0.25 } else { 0.85 }).min(self.ref_total_s);
                let gate_p = self.sample_ref_at_s(s_gate);
                let (_, _, _, ttc, tts, _, _, _, _) = self.project_local(gate_p[0], gate_p[1], 0);
                ctx.target_pt = [
                    gate_p[0] - tts * lat_lane,
                    gate_p[1] + ttc * lat_lane,
                    gate_p[2],
                ];
                if !is_rejoin {
                    ctx.cross_w = 0.25;
                }
                ctx.bypass_active = true;
                if !is_rejoin && self.detour_side == 0 {
                    ctx.detour_side = if lat_lane > 0.0 { 1 } else { -1 };
                }
                let prev_core_k = core_k;
                if core_k < K_MAX_SEEDS {
                    self.candidates[core_k] = if steep_stair_pose && vy_max > 0.02 {
                        let lat_dir = (lat_lane - start_cross).signum();
                        [[if is_rejoin { 0.35 } else { 0.55 } * v_max, lat_dir * vy_max, 0.0]; HORIZON_STEPS]
                    } else {
                        self.build_shoulder_seed(
                            pos, start_cy, start_sy, lat_lane, 0.08, v_max * 0.75, vy_max, w_max, HORIZON_STEPS, true, false,
                        )
                    };
                    core_k += 1;
                }
                if !steep_stair_pose && !is_rejoin && core_k < K_MAX_SEEDS {
                    self.candidates[core_k] = self.build_shoulder_seed(
                        pos, start_cy, start_sy, lat_lane, 0.05, (v_max * 0.35).min(0.24), vy_max, w_max, HORIZON_STEPS, true, false,
                    );
                    core_k += 1;
                }
                // Re-score only previously-feasible core seeds (collision geometry is unchanged)
                // plus the newly added bypass seeds instead of re-running all colliding seeds.
                best = EvalBest::new();
                self.eval_feasible_then_range(prev_core_k, core_k, &ctx, false, &mut best);
            }
        }

        let noise_center = match best.best_k {
            Some(bk) if bk != 0 && (!self.feasible[0] || self.costs[0] > best.min_cost + 0.5) => {
                self.candidates[bk]
            }
            _ => self.u_seq,
        };
        let noise_n = if has_preds || in_start_margin || best.best_k.is_none() || best.best_eval.min_clearance_m < eff_esdf_margin {
            K_NOISE_TOTAL
        } else {
            K_FINE_NOISE
        };
        let mut total_k = self.append_noise_candidates(core_k, noise_n, &noise_center, v_lo, v_max, vy_max, w_max);
        self.eval_range(core_k..total_k, &ctx, has_preds, &mut best);

        // On-demand bounded static reverse micro-backout: activates only when non-reverse MPPI
        // has zero feasible rollout (`mppi_no_feasible_rollout` deadlock), leaving open landings,
        // barricades, and front dead-end stall escalation untouched.
        if !has_preds && !steep_stair_pose && v_lo >= -1e-4 && best.best_k.is_none() {
            let v_rev_micro = bounded_reverse_limit(v_max).min(0.24);
            if v_rev_micro > 0.02 {
                let rev_start = total_k.min(K_MAX_TOTAL.saturating_sub(10));
                let rev_end = self.append_static_backout_seeds(
                    rev_start,
                    K_MAX_TOTAL,
                    -v_rev_micro,
                    v_max,
                    vy_max,
                    w_max,
                );
                let mut rev_best = EvalBest::new();
                ctx.turn_blocked = true;
                self.eval_range(rev_start..rev_end, &ctx, false, &mut rev_best);
                if rev_best.best_k.is_some() {
                    self.feasible[..rev_start].fill(false);
                    v_lo = -v_rev_micro;
                    best = rev_best;
                    total_k = rev_end;
                } else {
                    ctx.turn_blocked = false;
                    self.feasible[rev_start..rev_end].fill(false);
                }
            }
        }

        // Clean reverse-retreat / minimax soft-dynamic fallback when an oncoming actor seals all
        // strict rollouts or intersects the robot's current pose within 1.2 s while MPPI stalls.
        let threat_hits_pos = has_preds && {
            let (ox0, oy0) = (cyl_off * start_cy, cyl_off * start_sy);
            let (fx0, fy0, rx0, ry0) = (pos[0] + ox0, pos[1] + oy0, pos[0] - ox0, pos[1] - oy0);
            self.pred_cache[..self.pred_cache_len].iter().any(|p| {
                pos[2] >= p.min_z
                    && pos[2] <= p.max_z
                    && p.end_xy[..12.min(HORIZON_STEPS)]
                        .iter()
                        .any(|&[px, py]| rollout::cyl_min_sq(fx0, fy0, rx0, ry0, px, py, true, true) <= p.hard_r_sq)
            })
        };
        // Orthogonal cross-traffic yield: hold heading and brake cleanly instead of bow-cutting
        // across the actor's path (which rotates a nose-mounted LiDAR away into its blind spot).
        let ortho_cross_yield = cfg.cross_traffic_yield
            && has_preds
            && !threat_hits_pos
            && !in_start_margin
            && !on_slope
            && self.pred_cache[..self.pred_cache_len].iter().any(|p| {
                if pos[2] < p.min_z || pos[2] > p.max_z { return false; }
                let (dx, dy) = (p.curr_xy[0] - pos[0], p.curr_xy[1] - pos[1]);
                if dx.hypot(dy) > 2.45 { return false; }
                let [vx_p, vy_p] = p.vel_xy;
                let (v_fwd, v_lat) = (vx_p * start_tan_cos + vy_p * start_tan_sin, -vx_p * start_tan_sin + vy_p * start_tan_cos);
                if v_lat.abs() < 0.45 || v_lat.abs() <= 1.8 * v_fwd.abs() { return false; }
                let fwd = dx * start_tan_cos + dy * start_tan_sin;
                let lat_ref = -(p.curr_xy[0] - ref_here_pt[0]) * start_tan_sin + (p.curr_xy[1] - ref_here_pt[1]) * start_tan_cos;
                let t_cross = -lat_ref / v_lat;
                let active_cross = (t_cross > 0.0 && t_cross <= 2.2) || (t_cross >= -0.35 && lat_ref.abs() <= p.hard_r + 0.15);
                let fwd_cross = fwd + v_fwd * t_cross.max(0.0);
                active_cross && fwd_cross >= p.hard_r + cyl_off - 0.02 && fwd_cross <= 1.80
            });
        if ortho_cross_yield {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            (self.detour_side, self.detour_hold_until_s, self.reverse_yield_until_s) = (0, -1.0, -1.0);
            let _ = self.progress_checker.update_scaled(pos, yaw, start_yaw_err, measured_speed, now_s, true, false, 1.0);
            let cmd = self.shape_command(
                LtNavTwist::default(), dt_ctrl, 0.0, v_max, vy_max, w_max, v_min,
                (1.45 * acc_max).max(2.2), (1.8 * w_acc_max).max(3.6), true,
            );
            return self.emit_command(cmd, dt_ctrl, progress, 0.0, (start_esdf - cyl_rad).max(0.0), vec![pos, lookahead_pt], false);
        }
        let (relaxed_dyn, reverse_yielding) = if has_preds {
            self.resolve_dynamic_yield(
                &mut ctx, pos, start_cy, start_sy, start_s, start_cross,
                start_tan_cos, start_tan_sin, ref_here_pt, ref_here_esdf,
                cyl_rad, v_rev_max, vy_max, w_max, now_s, on_slope, threat_hits_pos,
                grid, esdf, &mut best, &mut total_k,
            )
        } else {
            self.reverse_yield_until_s = -1.0;
            (false, false)
        };
        if reverse_yielding {
            v_lo = -v_rev_max;
        }
        if relaxed_dyn
            && !reverse_yielding
            && start_esdf < cyl_rad + 0.35
            && start_cross.abs() < 0.15
            && best.best_eval.lateral_bias.abs() < 0.22
        {
            return self.fail_blocked("mppi_no_feasible_rollout");
        }

        let Some(best_idx) = best.best_k else {
            return self.fail_blocked("mppi_no_feasible_rollout");
        };

        // 6. Standard Nav2 softmax + 5-pt Savitzky-Golay + exact 3D verification.
        let eff_temp = if has_preds { (temp * 0.55).max(0.12) } else { temp };
        let (u_star, u_warm, star_eval, local_path) = self.fuse_and_verify_control(
            &ctx, &best, best_idx, total_k, eff_temp, v_lo, v_max, vy_max, w_max, has_preds,
        );
        // Reject truly boxed-in poses where optimal 1.8 s trajectory stays within 7.5 cm and 7 deg.
        let star_lin = u_star[0][0].hypot(u_star[0][1]);
        if in_start_margin && !star_eval.escaped_margin && star_lin < 0.02 && u_star[0][2].abs() < 0.05 {
            return self.fail_blocked("mppi_no_feasible_rollout");
        }
        if !has_corridor_preds && d_goal_3d > acc_rad && star_lin < 0.035 && u_star[0][2].abs() < 0.06 {
            let (mut hx, mut hy, mut hrot) = (0.0_f64, 0.0_f64, 0.0_f64);
            for u in &u_star {
                hx += u[0] * HORIZON_DT_S;
                hy += u[1] * ctx.vy_gain * HORIZON_DT_S;
                hrot += u[2].abs() * HORIZON_DT_S;
            }
            if hx.hypot(hy) < 0.075 && hrot < 0.12 {
                return self.fail_blocked("mppi_no_feasible_rollout");
            }
        }

        // 7. Single Nav2-style physical progress watchdog (counts translation OR active yaw alignment;
        //    never fires on deadband ticks or mid-turn wall flicker).
        let timeout_scale = (0.50 / v_max.clamp(0.15, 0.50)).min(2.5) * if on_slope { 1.5 } else { 1.0 };
        let dynamic_yielding = has_corridor_preds || threat_hits_pos || reverse_yielding;
        if !dynamic_yielding
            && vert_other_floor_goal
            && (star_eval.end_s - start_s) < 0.10
        {
            return self.fail_blocked("mppi_unreachable_other_floor");
        }
        let wall_to_wall_blocked = core_k > 1
            && !self.feasible[1]
            && !ctx.bypass_active
            && (star_eval.end_s - start_s) < 0.45
            && star_lin < 0.22
            && u_star[0][2].abs() < 0.25
            && star_eval.lateral_bias.abs() < 0.25
            && !dynamic_yielding;
        let progress_status = self.progress_checker.update_scaled(
            pos, yaw, start_yaw_err, measured_speed, now_s, dynamic_yielding, wall_to_wall_blocked, timeout_scale,
        );
        if progress_status.is_stalled() {
            return self.fail_blocked("mppi_local_minima_stall");
        }
        if reverse_yielding && u_star[0][0] < -0.10 && now_s.is_finite() {
            self.reverse_yield_until_s = self.reverse_yield_until_s.max(now_s + 0.35);
        }

        // Commit bypass side briefly for static obstacles or a single oncoming actor so passes
        // stay consistent without locking one corridor side across multi-actor crowds.
        let (lat_sig, lock_thr) = if has_preds {
            (star_eval.end_cross, 0.14)
        } else {
            (star_eval.lateral_bias, 0.35)
        };
        if !reverse_yielding
            && (!has_preds || self.pred_cache_len == 1)
            && lat_sig.abs() > lock_thr
        {
            let cand_side = if lat_sig > 0.0 { 1 } else { -1 };
            let reversing_hold = has_preds
                && self.detour_side != 0
                && now_s.is_finite()
                && now_s < self.detour_hold_until_s
                && cand_side != self.detour_side;
            let held_viable = reversing_hold && {
                let hf = self.detour_side as f64;
                (0..total_k).any(|k| self.feasible[k] && self.lateral_bias[k] * hf > 0.05)
            };
            if !reversing_hold || !held_viable || threat_hits_pos {
                self.detour_side = cand_side;
                if now_s.is_finite() {
                    self.detour_hold_until_s = now_s + if has_preds { 0.90 } else { 0.60 };
                }
            }
        }

        // 8. Save warm-start & apply clean asymmetric acceleration/braking slew clamp.
        self.u_seq = u_warm;
        let mut raw_cmd = LtNavTwist { vx: u_star[0][0], vy: u_star[0][1], wz: u_star[0][2] };
        if d_goal_3d < 0.55 {
            let cap = (0.35 + (d_goal_3d / 0.55) * (v_max - 0.35)).min(v_max);
            let lin = raw_cmd.vx.hypot(raw_cmd.vy);
            if lin > cap && lin > 1e-6 {
                let sc = cap / lin;
                raw_cmd.vx *= sc;
                raw_cmd.vy *= sc;
            }
        }
        if first_step
            && self.last_cmd.vx == 0.0
            && self.last_cmd.vy == 0.0
            && self.last_cmd.wz == 0.0
            && measured_vel.vx.is_finite()
            && measured_vel.vx * raw_cmd.vx > 0.0
        {
            self.last_cmd.vx = measured_vel.vx.clamp(v_lo, v_max);
        }
        let eff_w_acc = if has_preds {
            (1.8 * w_acc_max).clamp(3.6, w_acc_max.max(4.5))
        } else {
            w_acc_max
        };
        let eff_acc = if has_preds {
            (1.45 * acc_max).clamp(acc_max, acc_max.max(2.2))
        } else {
            acc_max
        };
        let urgent_brake = raw_cmd.vx < self.last_cmd.vx - 0.15
            && (has_preds || star_eval.min_clearance_m < eff_esdf_margin);
        let mut cmd = self.shape_command(
            raw_cmd, dt_ctrl, v_lo, v_max, vy_max, w_max, v_min, eff_acc, eff_w_acc, urgent_brake,
        );
        // Never allow slew-rate shaping to turn a verified collision-free brake/evasion command
        // into an unsafe trajectory under actuator lag; simulate the shaped slew ramp through
        // `eval_exact` whenever shaping materially overrides `raw_cmd` during braking or evasion.
        let allow_slew_override = urgent_brake
            || has_preds
            || raw_cmd.vx.hypot(raw_cmd.vy) <= cmd.vx.hypot(cmd.vy);
        if allow_slew_override
            && ((cmd.vx - raw_cmd.vx).abs() > 0.04
                || (cmd.vy - raw_cmd.vy).abs() > 0.04
                || (cmd.wz - raw_cmd.wz).abs() > 0.15)
        {
            let brake_max = if urgent_brake {
                (3.5 * eff_acc).max(4.0)
            } else {
                (2.2 * eff_acc).max(2.0)
            };
            let w_brake_max = (2.0 * eff_w_acc).max(3.5);
            let mut u_chk = u_star;
            let mut s_u = [cmd.vx, cmd.vy, cmd.wz];
            u_chk[0] = s_u;
            for t in 1..HORIZON_STEPS {
                s_u[0] = slew_asym(s_u[0], u_star[t][0], eff_acc * HORIZON_DT_S, brake_max * HORIZON_DT_S);
                s_u[1] = slew_asym(s_u[1], u_star[t][1], eff_acc * HORIZON_DT_S, brake_max * HORIZON_DT_S);
                s_u[2] = slew_asym(s_u[2], u_star[t][2], eff_w_acc * HORIZON_DT_S, w_brake_max * HORIZON_DT_S);
                u_chk[t] = s_u;
            }
            if !self.eval_exact(&u_chk, &ctx, has_preds).feasible {
                cmd = LtNavTwist {
                    vx: raw_cmd.vx.clamp(v_lo, v_max),
                    vy: raw_cmd.vy.clamp(-vy_max, vy_max),
                    wz: raw_cmd.wz.clamp(-w_max, w_max),
                };
                self.last_cmd = cmd;
            }
        }
        let alpha_vy = cfg.actuator.lag_alpha(dt_ctrl);
        let target_vy = cfg.actuator.effective_twist([cmd.vx, cmd.vy, cmd.wz])[1];
        self.exp_vy += alpha_vy * (target_vy - self.exp_vy);
        let active_dyn_evade = has_preds && (linear_speed(raw_cmd) >= 0.08 || raw_cmd.wz.abs() >= 0.15);
        let exec_yaw_err = if reverse_yielding || active_dyn_evade {
            0.0
        } else if raw_cmd.vx < 0.08 {
            start_yaw_err
        } else if local_path.len() >= 3 {
            let (dx, dy) = (local_path[2][0] - pos[0], local_path[2][1] - pos[1]);
            if dx.hypot(dy) > 0.08 { normalize_angle(dy.atan2(dx) - yaw) } else { 0.0 }
        } else {
            0.0
        };
        self.emit_command(cmd, dt_ctrl, progress, exec_yaw_err, star_eval.min_clearance_m, local_path, star_eval.escaped_margin)
    }

    /// Release committed detour side once expired near centerline, in multi-actor crowds, or
    /// when a single approaching actor cuts directly into the committed side.
    #[allow(clippy::too_many_arguments)]
    fn update_detour_side_hold(
        &mut self, pos: [f64; 3], ref_here_pt: [f64; 3], start_tan_cos: f64,
        start_tan_sin: f64, start_cross: f64, now_s: f64, has_preds: bool,
    ) {
        if self.detour_side != 0 && now_s >= self.detour_hold_until_s && start_cross.abs() < 0.10 {
            self.detour_side = 0;
        }
        if self.detour_side == 0 || !has_preds { return; }
        if self.pred_cache_len > 1 {
            (self.detour_side, self.detour_hold_until_s) = (0, 0.0);
            return;
        }
        let side_f = self.detour_side as f64;
        let p = &self.pred_cache[0];
        if pos[2] < p.min_z || pos[2] > p.max_z { return; }
        let (dx, dy) = (p.end_xy[0][0] - pos[0], p.end_xy[0][1] - pos[1]);
        let fwd = dx * start_tan_cos + dy * start_tan_sin;
        let [vx_p, vy_p] = p.vel_xy;
        if !(0.25..=3.2).contains(&fwd) || dx * vx_p + dy * vy_p >= -0.10 { return; }
        let lat_now = -(p.end_xy[0][0] - ref_here_pt[0]) * start_tan_sin + (p.end_xy[0][1] - ref_here_pt[1]) * start_tan_cos;
        let lat_fut = -(p.end_xy[6][0] - ref_here_pt[0]) * start_tan_sin + (p.end_xy[6][1] - ref_here_pt[1]) * start_tan_cos;
        if lat_fut.abs() <= 1.35 && lat_fut * side_f > 0.06 && (lat_fut - lat_now) * side_f > 0.18 {
            (self.detour_side, self.detour_hold_until_s) = (0, 0.0);
        }
    }

    /// Geometry-driven dynamic reverse-yield and minimax soft-dyn fallback.
    /// Uses one physical corridor-passability check (`pass_room + |lat_ref| < hard_r + 0.02`)
    /// across all widths instead of tiered width heuristics.
    #[allow(clippy::too_many_arguments)]
    fn resolve_dynamic_yield(
        &mut self, ctx: &mut RolloutCtx<'_>, pos: [f64; 3], start_cy: f64, start_sy: f64,
        start_s: f64, start_cross: f64, start_tan_cos: f64, start_tan_sin: f64,
        ref_here_pt: [f64; 3], ref_here_esdf: f64, cyl_rad: f64, v_rev_max: f64,
        vy_max: f64, w_max: f64, now_s: f64, on_slope: bool, threat_hits_pos: bool,
        grid: &ScanGridView<'_>, esdf: &LocalEsdf3d, best: &mut EvalBest, total_k: &mut usize,
    ) -> (bool, bool) {
        let ref_ahead_esdf = if self.ref_total_s > start_s + 0.25 {
            let d1 = esdf.distance_m(self.sample_ref_at_s((start_s + 0.65).min(self.ref_total_s))) as f64;
            let d2 = esdf.distance_m(self.sample_ref_at_s((start_s + 1.15).min(self.ref_total_s))) as f64;
            d1.min(d2)
        } else { ref_here_esdf };
        let pass_room = (ref_here_esdf.min(ref_ahead_esdf) - cyl_rad).max(0.0);
        let rear_ref_pt = [ref_here_pt[0] - 0.90 * start_tan_cos, ref_here_pt[1] - 0.90 * start_tan_sin, ref_here_pt[2]];
        let rear_room = (ref_here_esdf.max(esdf.distance_m(rear_ref_pt) as f64) - cyl_rad).max(0.0);
        let wall_pad = (0.5 * grid.grid.resolution() + 0.04).max(0.07);
        let axial_stair = on_slope && (ref_here_esdf - cyl_rad) < 0.65;

        // Scan approaching actors for closing presence and physical lane-sealing head-ons.
        let (mut closing_ahead, mut lane_sealed) = (false, false);
        let (max_fwd, force_fwd) = if axial_stair { (3.6, 3.6) } else { (2.8, 1.85) };
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z { continue; }
            let (dx, dy) = (p.end_xy[0][0] - pos[0], p.end_xy[0][1] - pos[1]);
            let (fwd, lat) = (dx * start_tan_cos + dy * start_tan_sin, -dx * start_tan_sin + dy * start_tan_cos);
            let [vx_p, vy_p] = p.vel_xy;
            if fwd <= -0.15 || fwd >= max_fwd || lat.abs() >= 0.65 || dx * vx_p + dy * vy_p >= -0.10 { continue; }
            closing_ahead = true;
            if fwd > 0.05 && fwd < force_fwd && (vx_p * start_tan_cos + vy_p * start_tan_sin) < -0.15 {
                let lat_ref = -(p.end_xy[0][0] - ref_here_pt[0]) * start_tan_sin + (p.end_xy[0][1] - ref_here_pt[1]) * start_tan_cos;
                let robot_in_actor_lane = (start_cross - lat_ref).abs() < p.hard_r - 0.05;
                if axial_stair || (pass_room + lat_ref.abs() < p.hard_r + 0.02 && (robot_in_actor_lane || pass_room < 0.35)) {
                    lane_sealed = true;
                }
            }
        }

        let best_prog = if best.best_k.is_some() { best.best_eval.end_s - start_s } else { -1.0 };
        let fwd_stalled = best.best_k.is_none_or(|bk| {
            let c = &self.candidates[bk];
            let early_v = 0.25 * (c[0][0].hypot(c[0][1]) + c[1][0].hypot(c[1][1]) + c[2][0].hypot(c[2][1]) + c[3][0].hypot(c[3][1]));
            let early_w = 0.25 * (c[0][2].abs() + c[1][2].abs() + c[2][2].abs() + c[3][2].abs());
            let stationary = early_v < 0.05 && early_w < 0.10 && best.best_eval.lateral_bias.abs() < 0.20;
            stationary || (lane_sealed && best_prog < 0.55 && best.best_eval.lateral_bias.abs() < 0.45)
        });
        // In tight corridors (`pass_room < 0.75 m`), keep an active reverse-yield engaged while
        // the robot is still reversing and the oncoming actor's near-term trajectory still hits
        // the robot's pose so actuator-lagged backward coasting does not drop yield mid-pass.
        let hold_rev = !on_slope && now_s.is_finite() && now_s < self.reverse_yield_until_s
            && (closing_ahead || threat_hits_pos)
            && (best.best_k.is_none()
                || lane_sealed
                || (threat_hits_pos
                    && (fwd_stalled || (pass_room < 0.75 && ctx.init_exec_u[0] < -0.15))));
        let need_rev = best.best_k.is_none()
            || (threat_hits_pos && !on_slope && fwd_stalled)
            || (lane_sealed && (axial_stair || fwd_stalled));
        if !(need_rev || hold_rev) { return (false, false); }

        let rev_start = (*total_k).min(K_MAX_TOTAL.saturating_sub(20));
        let rev_end = self.build_reverse_yield_seeds(
            rev_start, pos, start_cy, start_sy, v_rev_max, vy_max, w_max, rear_room, wall_pad, axial_stair,
        );
        let commit_rev = |feasible: &mut [bool], best: &mut EvalBest, total_k: &mut usize, rb: EvalBest| {
            feasible[..rev_start].fill(false);
            *best = rb;
            *total_k = rev_end;
        };

        // Pass 1: strict collision-free reverse-yield (preferred over relaxing hard_r).
        let mut rev_best = EvalBest::new();
        ctx.reverse_yield = true;
        self.eval_range(rev_start..rev_end, ctx, true, &mut rev_best);
        if rev_best.best_k.is_some() {
            commit_rev(&mut self.feasible, best, total_k, rev_best);
            return (false, true);
        }
        ctx.reverse_yield = false;

        // Pass 2: minimax soft-dyn fallback (still hard-enforces t<2 braking core guard).
        if best.best_k.is_some() && !lane_sealed { return (false, false); }
        ctx.soft_dyn = true;
        if lane_sealed {
            let mut rel_rev = EvalBest::new();
            ctx.reverse_yield = true;
            self.eval_range(rev_start..rev_end, ctx, true, &mut rel_rev);
            if rel_rev.best_k.is_some() {
                commit_rev(&mut self.feasible, best, total_k, rel_rev);
                return (true, true);
            }
            ctx.reverse_yield = false;
            if best.best_k.is_some() { return (false, false); }
        }

        // Passable lane with no strict rollout: compare soft-dyn forward vs soft-dyn reverse.
        self.eval_range(0..rev_start, ctx, true, best);
        let fwd_frozen = threat_hits_pos
            && best.best_k.is_some_and(|fk| self.candidates[fk][0][0].hypot(self.candidates[fk][0][1]) < 0.12);
        let mut rel_rev = EvalBest::new();
        ctx.reverse_yield = true;
        self.eval_range(rev_start..rev_end, ctx, true, &mut rel_rev);
        let take_rev = match (best.best_k, rel_rev.best_k) {
            (None, Some(_)) => true,
            (Some(_), Some(_)) if fwd_frozen => rel_rev.min_cost < best.min_cost + 50.0,
            (Some(_), Some(_)) if threat_hits_pos || closing_ahead => rel_rev.min_cost + 35.0 < best.min_cost,
            _ => false,
        };
        if take_rev {
            commit_rev(&mut self.feasible, best, total_k, rel_rev);
            (true, true)
        } else {
            ctx.reverse_yield = false;
            (true, false)
        }
    }

    /// Probe exact 3D occupancy at lateral offsets ahead of a centerline blocked by a real 3D
    /// obstacle to find an open bypass shoulder (returns `None` on barricades, U-traps, or cliffs).
    fn probe_open_bypass_lane(
        &self, start_s: f64, start_cross: f64, z_ref_offset: f64,
        has_full_body: bool, on_slope: bool, grid: &ScanGridView<'_>,
    ) -> Option<f64> {
        let s_a = (start_s + 0.85).min(self.ref_total_s);
        if s_a <= start_s + 0.25 { return None; }
        let s_pts = [
            start_s, (start_s + 0.45).min(self.ref_total_s), s_a,
            (start_s + 1.15).min(self.ref_total_s), (start_s + 1.45).min(self.ref_total_s),
        ];
        // Returns `(ok_for_allow_unobs, supported_and_clear, hit_obstacle, next_z)` in one grid query.
        let occ_at = |s_q: f64, lat: f64, z_hint: Option<f64>, allow_unobs: bool| -> (bool, bool, bool, f64) {
            let p = self.sample_ref_at_s(s_q);
            let (_, _, _, tc, ts, _, slope_sin, _, _) = self.project_local(p[0], p[1], 0);
            let (x, y) = (p[0] - ts * lat, p[1] + tc * lat);
            let z_ref = p[2] + z_ref_offset * (1.0 - (s_q - start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
            let z = z_hint.unwrap_or(z_ref);
            let sp = slope_sin.clamp(-0.72, 0.72);
            if has_full_body {
                let (o, sq) = grid.grounded_pose_occupancy_sc([x, y, z], tc, ts, sp, true, false);
                match sq {
                    SupportQueryFast::Supported(sf) => (o == 0, o == 0, o > 0, sf.pose.base_z),
                    SupportQueryFast::Unobserved => (allow_unobs && o == 0, false, o > 0, z_ref),
                    SupportQueryFast::Blocked => (false, false, o > 0, z_ref),
                }
            } else {
                let o = grid.cylinder_occupancy_pitched([x, y, z], ts.atan2(tc), tc, ts, grid.grid.cylinder_offset().max(0.0) * sp);
                (o == 0, o == 0, o > 0, z)
            }
        };
        let (mut z_cur, mut center_hit, mut center_ok4, mut sup_mid) = (None, false, true, false);
        for (i, &sq) in s_pts.iter().enumerate() {
            let (ok, sup_ok, hit, z_next) = occ_at(sq, 0.0, z_cur, true);
            center_hit |= hit;
            if i < 4 { center_ok4 &= ok; }
            if (i == 1 || i == 2) && sup_ok { sup_mid = true; }
            if has_full_body { z_cur = Some(z_next); }
        }
        if !center_hit {
            let rejoin_ok = start_cross.abs() >= 0.22 && center_ok4
                && occ_at(start_s, 0.5 * start_cross, None, true).0
                && (!has_full_body || sup_mid);
            return rejoin_ok.then_some(0.0);
        }
        let first_sign = if self.detour_side < 0 { -1.0 } else { 1.0 };
        let passes: &[bool] = if on_slope || has_full_body { &[false, true] } else { &[true] };
        for &allow_unobs in passes {
            for &mag in &[0.22_f64, 0.34, 0.50, 0.72, 1.00, 1.35] {
                for &sgn in &[first_sign, -first_sign] {
                    let lat = sgn * mag;
                    if !occ_at(start_s, 0.5 * lat, None, allow_unobs).0 { continue; }
                    let (mut zc, mut lane_ok) = (None, true);
                    for &sq in &s_pts[..4] {
                        let (ok, _, _, zn) = occ_at(sq, lat, zc, allow_unobs);
                        if !ok { lane_ok = false; break; }
                        if has_full_body { zc = Some(zn); }
                    }
                    if lane_ok { return Some(lat); }
                }
            }
        }
        None
    }

    fn extract_local_reference(
        &mut self,
        pos: [f64; 3],
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
    ) -> (f64, f64) {
        let fallback_pts = [pos, goal_xyz];
        let pts: &[[f64; 3]] = if reference_path.len() >= 2 { reference_path } else { &fallback_pts };
        let n = pts.len();

        let (first, mid, last) = (pts[0], pts[n / 2], pts[n - 1]);
        let key = (
            pts.as_ptr() as usize,
            n,
            [
                first[0].to_bits(), first[1].to_bits(), first[2].to_bits(),
                mid[0].to_bits(), mid[1].to_bits(), mid[2].to_bits(),
                last[0].to_bits(), last[1].to_bits(), last[2].to_bits(),
            ],
        );
        if self.ref_cum_key != key || self.ref_cum_s.len() != n {
            self.ref_cum_s.clear();
            self.ref_cum_s.reserve(n);
            let mut acc = 0.0;
            self.ref_cum_s.push(0.0);
            for i in 0..(n - 1) {
                acc += (pts[i + 1][0] - pts[i][0]).hypot(pts[i + 1][1] - pts[i][1]);
                self.ref_cum_s.push(acc);
            }
            self.ref_cum_key = key;
        }
        let seg_xy = |i: usize| self.ref_cum_s[i + 1] - self.ref_cum_s[i];

        let cursor = self.path_cursor.min(n - 2);
        let mut search_lo = cursor.saturating_sub(1);
        let mut back_s = if search_lo < cursor { seg_xy(search_lo) } else { 0.0 };
        while search_lo > cursor.saturating_sub(4) {
            back_s += seg_xy(search_lo - 1);
            if back_s > 1.5 { break; }
            search_lo -= 1;
        }
        let mut search_hi = (cursor + 1).min(n - 2);
        let mut fwd_s = seg_xy(cursor);
        while search_hi < n - 2 {
            fwd_s += seg_xy(search_hi);
            if fwd_s > 3.5 { break; }
            search_hi += 1;
        }

        let project_range = |lo: usize, hi: usize| -> (usize, f64, f64) {
            let (mut z_ok, mut any) = ((lo, 0.0, f64::INFINITY), (lo, 0.0, f64::INFINITY));
            if let Some((rel, t, proj)) = closest_polyline_segment(pos, &pts[lo..=hi + 1]) {
                let dz = (proj[2] - pos[2]).abs();
                let d2 = (proj[0] - pos[0]).powi(2) + (proj[1] - pos[1]).powi(2) + dz * dz;
                if dz <= 0.30 { return (lo + rel, t, d2); }
                let zp = (dz - 0.30).max(0.0);
                any = (lo + rel, t, d2 + 4.0 * zp * zp);
            }
            for i in lo..=hi {
                let Some((_, t, proj)) = closest_polyline_segment(pos, &pts[i..=i + 1]) else { continue };
                let dz = (proj[2] - pos[2]).abs();
                let zp = (dz - 0.30).max(0.0);
                let d2 = (proj[0] - pos[0]).powi(2) + (proj[1] - pos[1]).powi(2) + dz * dz + 4.0 * zp * zp;
                if dz <= 1.2 && d2 < z_ok.2 { z_ok = (i, t, d2); }
                if d2 < any.2 { any = (i, t, d2); }
            }
            if z_ok.2.is_finite() { z_ok } else { any }
        };
        let (mut best_seg, mut best_t, best_d2) = project_range(search_lo, search_hi);
        if best_d2 > 9.0 {
            let (g_seg, g_t, g_d2) = project_range(0, n - 2);
            if g_d2 < best_d2 { (best_seg, best_t) = (g_seg, g_t); }
        }
        self.path_cursor = best_seg;

        let (cum_s, seg_len, total_len) = (self.ref_cum_s[best_seg], seg_xy(best_seg), self.ref_cum_s[n - 1]);
        let start_s = cum_s + best_t * seg_len;
        let progress = if total_len > 1e-4 { (start_s / total_len).clamp(0.0, 1.0) } else { 0.0 };
        self.ref_back_z = (start_s > 0.05).then(|| {
            let mut rem = start_s.min(0.35);
            let actual_d = rem;
            let (mut b_seg, mut b_t) = (best_seg, best_t);
            while rem > 1e-6 {
                let sl = seg_xy(b_seg);
                let avail = b_t * sl;
                if rem <= avail || b_seg == 0 {
                    b_t = if sl > 1e-9 { (b_t - rem / sl).clamp(0.0, 1.0) } else { 0.0 };
                    break;
                }
                rem -= avail;
                b_seg -= 1;
                b_t = 1.0;
            }
            (actual_d, pts[b_seg][2] + b_t * (pts[b_seg + 1][2] - pts[b_seg][2]))
        });

        let (mut count, mut cur_seg, mut cur_t, mut cur_s) = (0usize, best_seg, best_t, start_s);
        let max_s = (start_s + REF_WINDOW_M).min(total_len);
        while count < MAX_REF_SAMPLES {
            let (a, b) = (pts[cur_seg], pts[cur_seg + 1]);
            let p = [a[0] + cur_t * (b[0] - a[0]), a[1] + cur_t * (b[1] - a[1]), a[2] + cur_t * (b[2] - a[2])];
            let sl = seg_xy(cur_seg);
            let (tc, ts) = if sl > 1e-5 { ((b[0] - a[0]) / sl, (b[1] - a[1]) / sl) } else { (1.0, 0.0) };
            self.ref_local[count] = RefSample { pos: p, s: cur_s, tan_cos: tc, tan_sin: ts, ..RefSample::default() };
            count += 1;
            if cur_s >= max_s - 1e-4 || count >= MAX_REF_SAMPLES { break; }
            let target_next = (cur_s + REF_SAMPLE_STEP_M).min(max_s);
            let mut remain = target_next - cur_s;
            while remain > 1e-6 {
                let s_len = seg_xy(cur_seg);
                let left = (1.0 - cur_t) * s_len;
                if remain <= left || cur_seg + 2 >= n {
                    cur_t = if s_len > 1e-9 { (cur_t + remain / s_len).clamp(0.0, 1.0) } else { 1.0 };
                    cur_s = target_next;
                    break;
                }
                remain -= left;
                cur_s += left;
                cur_seg += 1;
                cur_t = 0.0;
            }
        }

        let mut is_flat = true;
        if count >= 2 {
            for i in 0..count {
                let p0 = self.ref_local[i.saturating_sub(1)].pos;
                let p1 = self.ref_local[(i + 1).min(count - 1)].pos;
                let (dx, dy, dz) = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]);
                let dxy_sq = dx * dx + dy * dy;
                let dxy = dxy_sq.sqrt();
                if dxy > 1e-4 {
                    let inv_dxy = 1.0 / dxy;
                    self.ref_local[i].tan_cos = dx * inv_dxy;
                    self.ref_local[i].tan_sin = dy * inv_dxy;
                    self.ref_local[i].slope_sin = if dz.abs() > 1e-4 {
                        (dz / (dxy_sq + dz * dz).sqrt()).clamp(-0.72, 0.72)
                    } else {
                        0.0
                    };
                }
                if (self.ref_local[i].pos[2] - pos[2]).abs() > 0.05 {
                    is_flat = false;
                }
            }
            for i in 0..(count - 1) {
                let (a, b) = (self.ref_local[i], self.ref_local[i + 1]);
                let (vx, vy) = (b.pos[0] - a.pos[0], b.pos[1] - a.pos[1]);
                let l2 = vx * vx + vy * vy;
                let ds = b.s - a.s;
                let r = &mut self.ref_local[i];
                r.seg_vx = vx;
                r.seg_vy = vy;
                r.seg_inv_l2 = if l2 > 1e-10 { 1.0 / l2 } else { 0.0 };
                r.seg_inv_len = if l2 > 1e-12 { 1.0 / l2.sqrt() } else { 0.0 };
                r.seg_ds = ds;
                r.seg_inv_ds = 1.0 / ds.max(1e-6);
                r.seg_dz = b.pos[2] - a.pos[2];
                r.seg_dslope = b.slope_sin - a.slope_sin;
                r.seg_dtan_cos = b.tan_cos - a.tan_cos;
                r.seg_dtan_sin = b.tan_sin - a.tan_sin;
            }
        } else if count == 1 && (self.ref_local[0].pos[2] - pos[2]).abs() > 0.05 {
            is_flat = false;
        }

        self.ref_len = count;
        self.ref_is_flat = is_flat;
        self.ref_is_straight = count >= 2 && {
            let (p0, pe) = (self.ref_local[0], self.ref_local[count - 1]);
            let ds_tot = pe.s - p0.s;
            let chord = (pe.pos[0] - p0.pos[0]).hypot(pe.pos[1] - p0.pos[1]);
            ds_tot > 1e-6
                && (chord - ds_tot).abs() <= 1e-4
                && self.ref_local[1..count]
                    .iter()
                    .all(|s| (s.tan_cos - p0.tan_cos).abs() <= 1e-6 && (s.tan_sin - p0.tan_sin).abs() <= 1e-6)
        };
        self.ref_total_s = if count > 0 { self.ref_local[count - 1].s } else { start_s };

        if !is_flat && count > 0 {
            for i in 0..count {
                let r = self.ref_local[i];
                let z_ahead = self.sample_ref_at_s((r.s + 0.55).min(self.ref_total_s))[2];
                self.ref_local[i].stair_ahead =
                    r.slope_sin.abs() >= 0.14 || (z_ahead - r.pos[2]).abs() >= 0.06;
            }
        }
        (start_s, progress)
    }

    #[inline(always)]
    fn wheelbase_slope_sin(&self, s_cur: f64, half_wb: f64) -> f64 {
        if self.ref_len < 2 || !(half_wb > 0.05) {
            return 0.0;
        }
        let s_lo = self.ref_local[0].s;
        let s_hi = self.ref_total_s;
        let sb = (s_cur + half_wb).clamp(s_lo, s_hi);
        let zb = self.sample_ref_z_at_s(sb);
        let (sa, za) = if s_cur - half_wb < s_lo {
            if let Some((bd, z_back)) = self.ref_back_z {
                let d_back = (s_lo - (s_cur - half_wb)).min(bd);
                let frac = (d_back / bd.max(1e-6)).clamp(0.0, 1.0);
                let z0 = self.ref_local[0].pos[2];
                (s_lo - d_back, z0 + frac * (z_back - z0))
            } else {
                (s_lo, self.ref_local[0].pos[2])
            }
        } else {
            let sa = (s_cur - half_wb).clamp(s_lo, s_hi);
            (sa, self.sample_ref_z_at_s(sa))
        };
        let ds = sb - sa;
        if ds < 0.08 {
            return 0.0;
        }
        let dz = zb - za;
        (dz / (ds * ds + dz * dz).sqrt()).clamp(-0.72, 0.72)
    }

    #[inline(always)]
    fn ref_segment_at_s(&self, s_query: f64) -> (usize, f64) {
        let last = self.ref_len - 1;
        let mut idx = (((s_query - self.ref_local[0].s) * (1.0 / REF_SAMPLE_STEP_M)) as usize)
            .min(last - 1);
        while idx + 1 < last && s_query > self.ref_local[idx + 1].s {
            idx += 1;
        }
        while idx > 0 && s_query < self.ref_local[idx].s {
            idx -= 1;
        }
        let a = &self.ref_local[idx];
        (idx, ((s_query - a.s) * a.seg_inv_ds).clamp(0.0, 1.0))
    }

    #[inline(always)]
    fn sample_ref_z_at_s(&self, s_query: f64) -> f64 {
        if self.ref_len == 0 {
            return 0.0;
        }
        if self.ref_len == 1 || !(s_query > self.ref_local[0].s) {
            return self.ref_local[0].pos[2];
        }
        let last = self.ref_len - 1;
        if s_query >= self.ref_local[last].s {
            return self.ref_local[last].pos[2];
        }
        let (idx, frac) = self.ref_segment_at_s(s_query);
        self.ref_local[idx].pos[2] + frac * self.ref_local[idx].seg_dz
    }

    #[inline(always)]
    fn sample_ref_at_s(&self, s_query: f64) -> [f64; 3] {
        if self.ref_len == 0 {
            return [0.0; 3];
        }
        if self.ref_len == 1 || !(s_query > self.ref_local[0].s) {
            return self.ref_local[0].pos;
        }
        let last = self.ref_len - 1;
        if s_query >= self.ref_local[last].s {
            return self.ref_local[last].pos;
        }
        let (idx, frac) = self.ref_segment_at_s(s_query);
        let (a, b) = (self.ref_local[idx], self.ref_local[idx + 1]);
        [
            a.pos[0] + frac * (b.pos[0] - a.pos[0]),
            a.pos[1] + frac * (b.pos[1] - a.pos[1]),
            a.pos[2] + frac * (b.pos[2] - a.pos[2]),
        ]
    }

    #[inline(always)]
    fn project_local(
        &self,
        x: f64,
        y: f64,
        hint_idx: usize,
    ) -> (f64, f64, f64, f64, f64, f64, f64, bool, usize) {
        if self.ref_len == 0 {
            return (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, false, 0);
        }
        if self.ref_len == 1 {
            let p = self.ref_local[0];
            let (dx, dy) = (x - p.pos[0], y - p.pos[1]);
            return (p.s, dx * dx + dy * dy, 0.0, p.tan_cos, p.tan_sin, p.pos[2], p.slope_sin, p.stair_ahead, 0);
        }
        if self.ref_is_straight && self.ref_is_flat {
            let p0 = self.ref_local[0];
            let len = self.ref_local[self.ref_len - 1].s - p0.s;
            let (rx, ry) = (x - p0.pos[0], y - p0.pos[1]);
            let proj = (rx * p0.tan_cos + ry * p0.tan_sin).clamp(0.0, len);
            let (ex, ey) = (rx - proj * p0.tan_cos, ry - proj * p0.tan_sin);
            let signed_cross = p0.tan_cos * ey - p0.tan_sin * ex;
            return (p0.s + proj, ex * ex + ey * ey, signed_cross, p0.tan_cos, p0.tan_sin, p0.pos[2], 0.0, false, 0);
        }
        let last = self.ref_len - 1;
        let lo = hint_idx.saturating_sub(1).min(last - 1);
        let hi_fast = (hint_idx + 2).min(last - 1);
        let scan = |range: std::ops::RangeInclusive<usize>, best: &mut (f64, usize, f64)| {
            for i in range {
                let a = &self.ref_local[i];
                let (rx, ry) = (x - a.pos[0], y - a.pos[1]);
                let t = ((rx * a.seg_vx + ry * a.seg_vy) * a.seg_inv_l2).clamp(0.0, 1.0);
                let (ex, ey) = (rx - t * a.seg_vx, ry - t * a.seg_vy);
                let d2 = ex * ex + ey * ey;
                if d2 < best.0 {
                    *best = (d2, i, t);
                }
            }
        };
        let mut best = (f64::INFINITY, lo, 0.0);
        scan(lo..=hi_fast, &mut best);
        if ((best.1 == hi_fast && best.2 > 0.99) || best.0 > 0.16) && hi_fast + 1 < last {
            scan((hi_fast + 1)..=(hint_idx + 6).min(last - 1), &mut best);
        }
        let (best_d2, best_i, best_t) = best;
        let a = &self.ref_local[best_i];
        let s = a.s + best_t * a.seg_ds;
        let z = a.pos[2] + best_t * a.seg_dz;
        let slope_sin = a.slope_sin + best_t * a.seg_dslope;
        let stair_ahead = a.stair_ahead || self.ref_local[(best_i + 1).min(last)].stair_ahead;
        let signed_cross = (a.seg_vx * (y - (a.pos[1] + best_t * a.seg_vy))
            - a.seg_vy * (x - (a.pos[0] + best_t * a.seg_vx)))
            * a.seg_inv_len;
        let (tan_cos, tan_sin) = if a.seg_dtan_cos == 0.0 && a.seg_dtan_sin == 0.0 {
            (a.tan_cos, a.tan_sin)
        } else {
            let (tc, ts) = (a.tan_cos + best_t * a.seg_dtan_cos, a.tan_sin + best_t * a.seg_dtan_sin);
            let t_l2 = tc * tc + ts * ts;
            if t_l2 > 0.999 {
                (tc, ts)
            } else if t_l2 > 1e-12 {
                let inv = 1.0 / t_l2.sqrt();
                (tc * inv, ts * inv)
            } else {
                (a.tan_cos, a.tan_sin)
            }
        };
        (s, best_d2, signed_cross, tan_cos, tan_sin, z, slope_sin, stair_ahead, best_i)
    }

    #[allow(clippy::too_many_arguments)]
    fn shape_command(
        &mut self, raw: LtNavTwist, dt: f64, v_lo: f64, v_max: f64, vy_max: f64,
        w_max: f64, v_min: f64, acc_max: f64, w_acc_max: f64, urgent_brake: bool,
    ) -> LtNavTwist {
        let clamped = LtNavTwist {
            vx: raw.vx.clamp(v_lo, v_max),
            vy: raw.vy.clamp(-vy_max, vy_max),
            wz: raw.wz.clamp(-w_max, w_max),
        };
        let raw_lin = linear_speed(clamped);
        let mut target = clamped;
        if target.vy.abs() < 0.012 { target.vy = 0.0; }
        if target.wz.abs() < 0.015 && self.last_yaw_error_rad.abs() < 0.08 { target.wz = 0.0; }
        let brake_max = if urgent_brake { (3.5 * acc_max).max(4.0) } else { (2.2 * acc_max).max(2.0) };
        let prev = self.last_cmd;
        let launch_v = v_min.max(0.08).min(v_max);
        let allow_launch = linear_speed(prev) < 1e-4 && (raw_lin >= 0.12 || raw.wz.abs() <= 0.30);
        let mut cmd = slew_twist_with_launch(
            prev, target, acc_max * dt, brake_max * dt,
            w_acc_max * dt, (2.0 * w_acc_max).max(3.5) * dt,
            v_min, launch_v, allow_launch, raw_lin, Some(((v_lo, v_max), vy_max)),
        );
        if prev.wz.abs() < 1e-4 && raw.vx.abs() < 0.15 && raw.wz.abs() >= 0.25 && cmd.wz.abs() < 0.22 {
            cmd.wz = raw.wz.signum() * raw.wz.abs().min(0.24).min(w_max);
        }
        self.last_cmd = cmd;
        cmd
    }
}

#[cfg(test)]
mod scale_tests {
    use super::*;

    // Multi-floor switchback stairwell must not leap cursor to the opposite flight on a 2 m detour.
    #[test]
    fn switchback_cursor_stays_on_flight() {
        let mut pts = Vec::new();
        for k in 0..=10 {
            pts.push([k as f64 * 0.4, 0.0, 0.4 + k as f64 * 0.16]);
        }
        pts.push([4.0, 0.4, 2.0]);
        pts.push([4.0, 0.8, 2.0]);
        for k in 1..=10 {
            pts.push([4.0 - k as f64 * 0.4, 0.8, 2.0 + k as f64 * 0.16]);
        }
        let mut ctrl = Mppi3dController::new();
        ctrl.path_cursor = 2;
        let pos = [1.2, 1.6, 0.88];
        ctrl.extract_local_reference(pos, &pts, *pts.last().unwrap());
        assert!(ctrl.path_cursor <= 10, "cursor jumped onto upper flight: {}", ctrl.path_cursor);
        assert!((ctrl.ref_local[0].pos[2] - 0.88).abs() < 0.35);
    }

    // Long 200 m route still extracts exact local Z bounds around the robot.
    #[test]
    fn local_z_bounds_long_route() {
        let mut pts = Vec::with_capacity(2000);
        for i in 0..2000 {
            let x = i as f64 * 0.10;
            let z = if (100.0..104.0).contains(&x) {
                0.4 + (x - 100.0) * 0.25
            } else if x >= 104.0 {
                1.4
            } else {
                0.4
            };
            pts.push([x, 0.0, z]);
        }
        let (zlo, zhi) = Mppi3dController::local_z_bounds([20.0, 0.0, 0.4], &pts, 0.17);
        assert!((zlo - 0.4).abs() < 1e-6 && (zhi - 0.4).abs() < 1e-6);
        let (zlo2, zhi2) = Mppi3dController::local_z_bounds([101.0, 0.0, 0.65], &pts, 0.17);
        assert!(zlo2 < 0.0 && zhi2 > 1.8);
    }
}
