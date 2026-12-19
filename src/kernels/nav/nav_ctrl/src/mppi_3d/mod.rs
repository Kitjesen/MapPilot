//! 3D Twin-Cylinder MPPI Local Controller (`Mppi3dController`).
//!
//! Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only), zero heap allocations inside rollouts.
//! Every rollout checks exact 3D twin-cylinder occupancy (`ScanGridView`), timed 3D dynamic
//! predictions, and continuous 3D `LocalEsdf3d` clearance; the fused command sequence is
//! re-verified in exact 3D before emission.

use std::f64::consts::PI;

use crate::control::LtNavTwist;
use crate::nav_gates::{
    ActuatorModel, CorridorDynamicFilter, GoalCheckOutcome, GoalChecker, ProgressChecker,
    DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
};
use lingtu_nav_geom::scan_grid::{FlatOccPlane, ScanGridView, SupportQuery};
use lingtu_nav_local::esdf_3d::{EsdfFlatPlane, EsdfZSlice, LocalEsdf3d};

const HORIZON_STEPS: usize = 18;
mod escape_grid;
mod rollout;
mod seeds;
#[cfg(test)]
mod tests;

use escape_grid::EscapeGridScratch;
use rollout::{savitzky_golay_smooth, EvalBest};
use seeds::build_noise_bank;

const HORIZON_DT_S: f64 = 0.10; // 18 * 0.10 = 1.80 s lookahead (calibrated for 100 Hz 3D quadruped control)
const K_FINE_NOISE: usize = 32;
const K_BROAD_NOISE: usize = 12;
const K_NOISE_TOTAL: usize = K_FINE_NOISE + K_BROAD_NOISE;
const K_ANNEAL_NOISE: usize = 12;
const K_CFREE_SEEDS: usize = 4;
const K_ESCAPE_SEEDS: usize = 8;
const K_MAX_SEEDS: usize = 72;
const K_MAX_REV_SEEDS: usize = 36;
const K_MAX_TOTAL: usize =
    K_NOISE_TOTAL + K_MAX_SEEDS + K_MAX_REV_SEEDS + K_ANNEAL_NOISE + K_CFREE_SEEDS + K_ESCAPE_SEEDS;
const MAX_FAST_PREDS: usize = 16;
const INFEASIBLE_COST: f64 = 1.0e18;
const REF_WINDOW_M: f64 = 3.6;
const REF_SAMPLE_STEP_M: f64 = 0.15;
const MAX_REF_SAMPLES: usize = 32;
const MAX_BACK_SAMPLES: usize = 11;
// cos(1.02 rad) threshold for misaligned forward-motion penalty without acos.
const COS_MISALIGN_THR: f64 = 0.52336595125165;
// Cross-slope camber threshold (8.5 deg): strictly above stair sway (<= 3.4 deg)
// and well below 18-20 deg cambered slopes (ATEC T6/T6c).
const CAMBER_ROLL_RAD: f64 = 0.148_352_986_419_518;
// Steep uphill pitch threshold (15 deg) for longitudinal traction-stall detection.
const STEEP_CLIMB_PITCH_RAD: f64 = 0.261_799_387_799_149;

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
    /// Enable DIAL-MPC 2-stage coarse-to-fine annealed sampling in tight/cluttered scenes.
    pub dial_anneal_enabled: bool,
    /// Enable ESDF-guided C-Free medial-axis sampling (CFU-MPPI).
    pub cfree_sampling_enabled: bool,
    /// Enable ITAC ESS-adaptive final softmax temperature.
    pub adaptive_ess_temp_enabled: bool,
    /// Tight-proximity CVaR tail-risk weight (`0.0` disables tail-risk term).
    pub cvar_risk_weight: f64,
    /// Enable FDC-MPPI online odometry disturbance-gain compensation in rollouts.
    pub disturbance_comp_enabled: bool,
    /// DUCCT-MPPI localization pose uncertainty standard deviation (m).
    pub loc_uncertainty_m: f64,
    /// Optional exact oriented-rectangle chassis half-extents `[half_length_m, half_width_m]`.
    pub rect_half_extents: Option<[f64; 2]>,
    /// Nominal base height above observed ground for supported terminal translation.
    pub support_height_m: f64,
    /// Quadruped RL locomotion deadband, lateral gain, and first-order lag model.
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
            esdf_margin_m: 0.36,
            temperature: 0.45,
            dial_anneal_enabled: true,
            cfree_sampling_enabled: true,
            adaptive_ess_temp_enabled: false,
            cvar_risk_weight: 0.0,
            disturbance_comp_enabled: true,
            loc_uncertainty_m: 0.0,
            rect_half_extents: None,
            support_height_m: 0.0,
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
    seg_dz: f64,
    seg_dslope: f64,
    seg_dtan_cos: f64,
    seg_dtan_sin: f64,
}

#[derive(Clone, Copy, Debug)]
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
    tube_r: f64,
    tube_r_sq: f64,
    tube_cull_r_sq: f64,
    inv_tube_r: f64,
    inv_rlen: f64,
    broad_cull_sq: f64,
    broad_cull_early_sq: f64,
    rdx: f64,
    rdy: f64,
    inv_rlen_sq: f64,
    has_tube: bool,
    init_sep_sq: f64,
    curr_xy: [f64; 2],
    start_xy: [f64; 2],
    mid_xy: [[f64; 2]; HORIZON_STEPS],
    end_xy: [[f64; 2]; HORIZON_STEPS],
}

impl Default for PrecompPred {
    fn default() -> Self {
        Self {
            min_z: 0.0, max_z: 0.0, hard_r: 0.0, hard_r_sq: 0.0,
            dyn_buf: 0.0, dyn_buf_sq: 0.0, dyn_soft_scale: 22.0 / (0.42 * 0.42), near_r: 0.0, inv_near_span: 1.0 / 0.08, near_weight: 60.0, stop_r: 0.0, stop_r_sq: 0.0,
            tube_r: 0.0, tube_r_sq: 0.0, tube_cull_r_sq: 0.0, inv_tube_r: 0.0, inv_rlen: 0.0,
            broad_cull_sq: 0.0, broad_cull_early_sq: 0.0, rdx: 0.0, rdy: 0.0, inv_rlen_sq: 0.0,
            has_tube: false, init_sep_sq: f64::INFINITY,
            curr_xy: [0.0; 2], start_xy: [0.0; 2],
            mid_xy: [[0.0; 2]; HORIZON_STEPS], end_xy: [[0.0; 2]; HORIZON_STEPS],
        }
    }
}

#[derive(Clone, Copy)]
struct RolloutEval {
    feasible: bool,
    cost: f64,
    esdf_soft_cost: f64,
    cvar_cost: f64,
    unobs_cost: f64,
    pruned_by_cost: bool,
    end_s: f64,
    end_goal_dist: f64,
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
    z_ref_offset: f64,
    target_s: f64,
    target_pt: [f64; 3],
    goal_xyz: [f64; 3],
    goal_yaw_sc: Option<(f64, f64)>,
    align_terminal_yaw: bool,
    v_max: f64,
    vy_max: f64,
    acc_rad: f64,
    cyl_rad: f64,
    cyl_off: f64,
    rect_corner_guard: Option<(f64, f64, f64, f64)>,
    esdf_exact_rect: bool,
    in_start_margin: bool,
    on_stair_now: bool,
    in_stair_regime: bool,
    ref_blocked_ahead: bool,
    bypass_lat: f64,
    reverse_yield: bool,
    threat_hits_pos: bool,
    start_esdf: f64,
    departure_floor: f64,
    esdf_valid: bool,
    esdf_safe_shell: f64,
    esdf_hard_reject: f64,
    eff_esdf_margin: f64,
    inv_margin: f64,
    crit_margin: f64,
    inv_crit: f64,
    esdf_soft_scale: f64,
    cvar_w: f64,
    wasserstein_eps: f64,
    cross_w: f64,
    inv_two_acc: f64,
    end_goal_s_thr: f64,
    v_bound_dt: f64,
    flat_plane: Option<EsdfFlatPlane<'a>>,
    flat_z_slice: Option<EsdfZSlice>,
    flat_occ_plane: Option<FlatOccPlane<'a>>,
    flat_occ_z: Option<usize>,
    actuator: ActuatorModel,
    disturb_gain: [f64; 3],
    disturb_bias_y: f64,
    camber_vy_ff: f64,
    camber_crab_cos: f64,
    camber_crab_sin: f64,
    traction_stall: f64,
    grid: &'a ScanGridView<'a>,
    esdf: &'a LocalEsdf3d,
}

#[derive(Clone, Copy, Debug)]
struct DynamicThreatSummary {
    actor_closing_ahead: bool,
    closing_ahead_count: usize,
    actor_in_front_lane: bool,
    actor_in_shoulder_lane: bool,
    actor_close_sealed: bool,
    max_closing_hard_r: f64,
    closing_actor_lat_ref: f64,
}

#[inline(always)]
fn pred_vel_xy(p: &PrecompPred) -> (f64, f64) {
    (
        (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S),
        (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S),
    )
}

#[inline(always)]
fn finite_clamp(v: f64, lo: f64, hi: f64, fallback: f64) -> f64 {
    if v.is_finite() { v.clamp(lo, hi) } else { fallback.clamp(lo, hi) }
}

/// Deterministic 3D twin-cylinder MPPI local controller with pre-allocated scratch.
pub struct Mppi3dController {
    u_seq: [[f64; 3]; HORIZON_STEPS],
    noise_bank: Vec<[[f64; 3]; HORIZON_STEPS]>,
    candidates: Vec<[[f64; 3]; HORIZON_STEPS]>,
    costs: [f64; K_MAX_TOTAL],
    feasible: [bool; K_MAX_TOTAL],
    lateral_bias: [f64; K_MAX_TOTAL],
    seed_evals: [RolloutEval; K_MAX_SEEDS],
    pred_cache: [PrecompPred; MAX_FAST_PREDS],
    pred_cache_len: usize,
    ref_local: [RefSample; MAX_REF_SAMPLES],
    ref_len: usize,
    ref_total_s: f64,
    ref_is_flat: bool,
    ref_is_straight: bool,
    ref_back_z: [f64; MAX_BACK_SAMPLES],
    ref_back_len: usize,
    ref_back_max_d: f64,
    ref_cum_s: Vec<f64>,
    ref_cum_key: (usize, usize, [u64; 9]),
    path_cursor: usize,
    last_cmd: LtNavTwist,
    cmd_hist: [(LtNavTwist, f64); 6],
    cmd_hist_len: u8,
    last_step_s: Option<f64>,
    last_pos: Option<[f64; 3]>,
    last_yaw_error_rad: f64,
    aligning_heading: bool,
    align_turn_dir: i8,
    last_static_backing_out: bool,
    goal_checker: GoalChecker,
    progress_checker: ProgressChecker,
    detour_restart: Option<[f64; 3]>,
    detour_side: i8,
    detour_hold_until_s: f64,
    reverse_yield_until_s: f64,
    rev_exit_clear_ticks: u8,
    last_bypass_lat: f64,
    dyn_turn_dir: i8,
    dyn_turn_hold_until_s: f64,
    consecutive_blocked: u32,
    disturb_gain: [f64; 3],
    disturb_steady_s: [f64; 3],
    disturb_rms: [f64; 3],
    disturb_bias_y: f64,
    disturb_bias_steady_s: f64,
    disturb_bias_sign: i8,
    traction_stall_s: f64,
    traction_backoff: f64,
    nom_vel: [f64; 3],
    escape_scratch: EscapeGridScratch,
}

impl Default for Mppi3dController {
    fn default() -> Self {
        Self::new()
    }
}

impl Mppi3dController {
    pub fn new() -> Self {
        Self {
            u_seq: [[0.0; 3]; HORIZON_STEPS],
            noise_bank: build_noise_bank(),
            candidates: vec![[[0.0; 3]; HORIZON_STEPS]; K_MAX_TOTAL],
            costs: [INFEASIBLE_COST; K_MAX_TOTAL],
            feasible: [false; K_MAX_TOTAL],
            lateral_bias: [0.0; K_MAX_TOTAL],
            seed_evals: [RolloutEval::infeasible(0.0); K_MAX_SEEDS],
            pred_cache: [PrecompPred::default(); MAX_FAST_PREDS],
            pred_cache_len: 0,
            ref_local: [RefSample::default(); MAX_REF_SAMPLES],
            ref_len: 0,
            ref_total_s: 0.0,
            ref_is_flat: true,
            ref_is_straight: false,
            ref_back_z: [0.0; MAX_BACK_SAMPLES],
            ref_back_len: 0,
            ref_back_max_d: 0.0,
            ref_cum_s: Vec::new(),
            ref_cum_key: (0, 0, [0; 9]),
            path_cursor: 0,
            last_cmd: LtNavTwist::default(),
            cmd_hist: [(LtNavTwist::default(), 0.0); 6],
            cmd_hist_len: 0,
            last_step_s: None,
            last_pos: None,
            last_yaw_error_rad: 0.0,
            aligning_heading: false,
            align_turn_dir: 0,
            last_static_backing_out: false,
            goal_checker: GoalChecker::default(),
            progress_checker: ProgressChecker::default(),
            detour_restart: None,
            detour_side: 0,
            detour_hold_until_s: -1.0,
            reverse_yield_until_s: -1.0,
            rev_exit_clear_ticks: 0,
            last_bypass_lat: 0.0,
            dyn_turn_dir: 0,
            dyn_turn_hold_until_s: -1.0,
            consecutive_blocked: 0,
            disturb_gain: [1.0; 3],
            disturb_steady_s: [0.0; 3],
            disturb_rms: [0.0; 3],
            disturb_bias_y: 0.0,
            disturb_bias_steady_s: 0.0,
            disturb_bias_sign: 0,
            traction_stall_s: 0.0,
            traction_backoff: 0.0,
            nom_vel: [0.0; 3],
            escape_scratch: EscapeGridScratch::new(),
        }
    }

    fn reset_disturbance(&mut self) {
        self.disturb_gain = [1.0; 3];
        self.disturb_steady_s = [0.0; 3];
        self.disturb_rms = [0.0; 3];
        self.disturb_bias_y = 0.0;
        self.disturb_bias_steady_s = 0.0;
        self.disturb_bias_sign = 0;
        self.traction_stall_s = 0.0;
        self.traction_backoff = 0.0;
        self.nom_vel = [0.0; 3];
    }

    pub fn reset(&mut self) {
        self.u_seq = [[0.0; 3]; HORIZON_STEPS];
        self.pred_cache_len = 0;
        self.ref_len = 0;
        self.ref_total_s = 0.0;
        self.ref_is_flat = true;
        self.ref_is_straight = false;
        self.ref_back_len = 0;
        self.ref_back_max_d = 0.0;
        self.ref_cum_s.clear();
        self.ref_cum_key = (0, 0, [0; 9]);
        self.path_cursor = 0;
        self.reset_shaper();
        self.last_step_s = None;
        self.last_pos = None;
        self.last_yaw_error_rad = 0.0;
        self.aligning_heading = false;
        self.align_turn_dir = 0;
        self.last_static_backing_out = false;
        self.goal_checker.reset();
        self.progress_checker.reset();
        self.detour_restart = None;
        self.detour_side = 0;
        self.detour_hold_until_s = -1.0;
        self.reverse_yield_until_s = -1.0;
        self.rev_exit_clear_ticks = 0;
        self.last_bypass_lat = 0.0;
        self.dyn_turn_dir = 0;
        self.dyn_turn_hold_until_s = -1.0;
        self.consecutive_blocked = 0;
        self.reset_disturbance();
        self.escape_scratch.clear();
    }

    pub fn reset_shaper(&mut self) {
        self.last_cmd = LtNavTwist::default();
        self.cmd_hist = [(LtNavTwist::default(), 0.0); 6];
        self.cmd_hist_len = 0;
    }

    /// Hand off an applied twist from another mode or smoother without zero-snapping slew state.
    pub fn sync_last_cmd(&mut self, cmd: LtNavTwist) {
        let clean = LtNavTwist {
            vx: if cmd.vx.is_finite() { cmd.vx } else { 0.0 },
            vy: if cmd.vy.is_finite() { cmd.vy } else { 0.0 },
            wz: if cmd.wz.is_finite() { cmd.wz } else { 0.0 },
        };
        self.last_cmd = clean;
        if self.cmd_hist_len == 0 {
            self.cmd_hist[0] = (clean, 0.02);
            self.cmd_hist_len = 1;
        } else {
            let last = (self.cmd_hist_len as usize) - 1;
            self.cmd_hist[last].0 = clean;
        }
    }

    /// Match the next acceleration step to the command actually sent after arbitration.
    pub fn record_applied(&mut self, applied: LtNavTwist) {
        self.last_cmd = applied;
        if let Some((cmd, _)) = self.cmd_hist[..self.cmd_hist_len as usize].last_mut() {
            *cmd = applied;
        }
    }

    /// Clear path-indexed state on replan while keeping actuator continuity.
    pub fn on_new_path(&mut self) {
        self.path_cursor = 0;
        self.ref_cum_s.clear();
        self.ref_cum_key = (0, 0, [0; 9]);
        self.aligning_heading = false;
        self.align_turn_dir = 0;
        self.last_static_backing_out = false;
        self.goal_checker.on_new_path();
        self.progress_checker.on_new_path();
        self.detour_restart = None;
        self.detour_side = 0;
        self.detour_hold_until_s = -1.0;
        self.reverse_yield_until_s = -1.0;
        self.rev_exit_clear_ticks = 0;
        self.last_bypass_lat = 0.0;
        self.dyn_turn_dir = 0;
        self.dyn_turn_hold_until_s = -1.0;
        self.consecutive_blocked = 0;
        self.escape_scratch.clear();
    }

    #[inline] pub fn last_yaw_error_rad(&self) -> f64 { self.last_yaw_error_rad }
    #[inline] pub fn aligning_heading(&self) -> bool { self.aligning_heading }
    #[inline] pub fn is_static_backing_out(&self) -> bool { self.last_static_backing_out }
    #[inline] pub fn consecutive_blocked(&self) -> u32 { self.consecutive_blocked }
    #[inline] pub fn detour_side(&self) -> i8 { self.detour_side }
    /// Lifetime solves, including failed targets. Cached guidance is not a solve.
    #[inline] pub fn escape_searches(&self) -> u64 { self.escape_scratch.searches }
    #[inline] pub fn disturbance_gain(&self) -> [f64; 3] { self.disturb_gain }
    #[inline] pub fn disturbance_rms(&self) -> [f64; 3] { self.disturb_rms }
    #[inline] pub fn disturbance_bias_y(&self) -> f64 { self.disturb_bias_y }
    #[inline] pub fn traction_backoff(&self) -> f64 { self.traction_backoff }

    fn fail_blocked(&mut self, reason: &'static str) -> Mppi3dStepOutcome {
        self.u_seq = [[0.0; 3]; HORIZON_STEPS];
        self.reset_shaper();
        self.consecutive_blocked += 1;
        Mppi3dStepOutcome::Blocked(reason)
    }

    fn restore_saved_best(
        &mut self,
        seq: [[f64; 3]; HORIZON_STEPS],
        saved: EvalBest,
    ) -> (EvalBest, usize) {
        self.candidates[0] = seq;
        self.costs[0] = saved.min_cost;
        self.feasible[0] = true;
        self.lateral_bias[0] = saved.best_eval.lateral_bias;
        (EvalBest { best_k: Some(0), feasible_count: saved.feasible_count.min(1), ..saved }, 1)
    }

    #[allow(clippy::too_many_arguments)]
    fn append_retreat_seeds(
        &mut self,
        start_idx: usize,
        axial_stair: bool,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_rev_max: f64,
        eff_v_rev_max: f64,
        vy_max: f64,
        w_max: f64,
        narrow_bottleneck: bool,
        tucked_on_shoulder: bool,
        rev_shoulder_room_m: f64,
        wall_pad: f64,
    ) -> usize {
        if axial_stair {
            self.build_stair_retreat_seeds(
                start_idx, pos, start_cy, start_sy, v_rev_max, vy_max.min(0.05), w_max.min(0.45),
            )
        } else {
            self.build_reverse_yield_seeds(
                start_idx, pos, start_cy, start_sy, eff_v_rev_max, vy_max, w_max,
                narrow_bottleneck, tucked_on_shoulder, rev_shoulder_room_m, wall_pad,
            )
        }
    }

    /// Compute active local Z elevation bounds `[z_min, z_max]` for lazy Z-band ESDF updates.
    pub fn local_z_bounds(
        pos: [f64; 3],
        reference_path: &[[f64; 3]],
        cylinder_offset_m: f64,
    ) -> (f64, f64) {
        if !pos[2].is_finite() {
            return (f64::NEG_INFINITY, f64::INFINITY);
        }
        let (mut z_lo, mut z_hi) = (pos[2], pos[2]);
        for p in reference_path {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                continue;
            }
            let (dx, dy) = (p[0] - pos[0], p[1] - pos[1]);
            if dx * dx + dy * dy <= 4.5 * 4.5 && (p[2] - pos[2]).abs() <= 1.55 {
                z_lo = z_lo.min(p[2]);
                z_hi = z_hi.max(p[2]);
            }
        }
        if z_hi - z_lo > 0.02 {
            let pad = cylinder_offset_m.max(0.0) * 0.78 + 0.05;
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
        measured_vel: LtNavTwist,
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        now_s: f64,
        dt_ctrl: f64,
        d_goal_xy: f64,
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
        let was_aligning = self.goal_checker.is_aligning();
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
                let shift = if grid.has_turn_box()
                    && grid.grid.check_obstacle()
                    && grid.grid.predictions().is_empty()
                    && vy_max >= cfg.actuator.vy_deadband.max(v_min)
                    && cfg.actuator.vy_gain > 0.0
                    && d_goal_xy <= acc_rad.min(grid.grid.cylinder_radius())
                    && self.last_cmd.wz.abs() < 1e-6
                    && measured_vel.wz.abs() < 0.03
                    && (was_aligning || measured_vel.vx.hypot(measured_vel.vy) < 0.03)
                {
                    let previous = if was_aligning { self.last_cmd } else { LtNavTwist::default() };
                    Self::turn_shift(
                        grid, pos, yaw, yaw_err, goal_xyz, acc_rad, cfg.support_height_m, vy_max, previous,
                    )
                } else {
                    None
                };
                let frozen = shift.is_none();
                let (raw, next) = if let Some(step) = shift {
                    if !was_aligning {
                        self.progress_checker.reset();
                        self.detour_restart = None;
                    }
                    let speed = measured_vel.vx.hypot(measured_vel.vy);
                    if self.progress_checker.update(pos, yaw, yaw_err, speed, now_s, false, false).is_stalled() {
                        self.reset_shaper();
                        self.consecutive_blocked += 1;
                        return Some(Mppi3dStepOutcome::Blocked("terminal_yaw_blocked"));
                    }
                    step
                } else {
                    if let Some(reason) = blocked_reason {
                        self.reset_shaper();
                        self.consecutive_blocked += 1;
                        return Some(Mppi3dStepOutcome::Blocked(reason));
                    }
                    (LtNavTwist { vx: 0.0, vy: 0.0, wz: raw_wz }, goal_xyz)
                };
                let cmd = self.shape_command(
                    raw, dt_ctrl, -v_max, v_max, vy_max, w_max, v_min, acc_max, w_acc_max, frozen,
                );
                self.consecutive_blocked = 0;
                Some(Mppi3dStepOutcome::Command {
                    twist: cmd,
                    progress: 0.99,
                    execution_frozen: frozen,
                    yaw_error_rad: yaw_err,
                    min_clearance_m: (esdf.twin_cylinder_distance_m(pos, yaw, grid.grid.cylinder_offset()) as f64
                        - grid.grid.cylinder_radius())
                    .max(0.0),
                    local_path: vec![pos, next],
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
        start_tan_cos: f64,
        start_tan_sin: f64,
        start_slope_sin: f64,
        start_esdf: f64,
    ) -> Option<(f64, f64, f64, f64)> {
        let [hl, hw] = cfg.rect_half_extents?;
        if !hl.is_finite() || !hw.is_finite() || hl <= 0.06 || hw <= 0.06 {
            return None;
        }
        let base_min_d = 0.004_f64;
        // Positive floor (`1e-4 m`) prevents `d < 0.0` from becoming vacuously false inside obstacles.
        let min_d = if esdf.valid() {
            let pitch_sin = if start_slope_sin.abs() > 0.02 {
                (start_slope_sin * (start_cy * start_tan_cos + start_sy * start_tan_sin)).clamp(-0.65, 0.65)
            } else {
                0.0
            };
            let start_d = rollout::rect_corners_min_dist(
                flat_plane, esdf, pos, start_cy, start_sy, pitch_sin, hl, hw,
            ) as f64;
            let eff_start_d = start_d.min((start_esdf - hw).max(0.0));
            if eff_start_d < base_min_d { eff_start_d.max(1.0e-4) } else { base_min_d }
        } else {
            base_min_d
        };
        let corner_shell = min_d + 0.025 + hl.hypot(hw) + esdf_res_m + 0.02;
        Some((hl, hw, min_d, corner_shell))
    }

    #[allow(clippy::too_many_arguments)]
    fn update_detour_side_hold(
        &mut self,
        pos: [f64; 3],
        ref_here_pt: [f64; 3],
        start_tan_cos: f64,
        start_tan_sin: f64,
        start_cross: f64,
        now_s: f64,
        has_preds: bool,
    ) {
        if self.detour_side != 0 && now_s >= self.detour_hold_until_s && start_cross.abs() < 0.10 {
            self.detour_side = 0;
        }
        if self.detour_side == 0 || !has_preds {
            return;
        }
        let side_f = self.detour_side as f64;
        let (mut nearest_same, mut nearest_opp) = (f64::INFINITY, f64::INFINITY);
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let (dx, dy) = (p.end_xy[0][0] - pos[0], p.end_xy[0][1] - pos[1]);
            let fwd = dx * start_tan_cos + dy * start_tan_sin;
            if !(-0.10..=3.40).contains(&fwd) {
                continue;
            }
            let (vx_p, vy_p) = pred_vel_xy(p);
            if dx * vx_p + dy * vy_p >= -0.10 {
                continue;
            }
            let lat_ref = -(p.end_xy[0][0] - ref_here_pt[0]) * start_tan_sin
                + (p.end_xy[0][1] - ref_here_pt[1]) * start_tan_cos;
            if lat_ref.abs() <= 1.35 {
                if lat_ref * side_f > 0.16 {
                    nearest_same = nearest_same.min(fwd);
                } else if lat_ref * side_f < -0.16 {
                    nearest_opp = nearest_opp.min(fwd);
                }
            }
        }
        if nearest_same.is_finite() && nearest_opp > nearest_same + 0.60 {
            self.detour_side = 0;
            self.detour_hold_until_s = 0.0;
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn collect_unimodal(
        &self,
        total_k: usize,
        best_idx: usize,
        min_cost: f64,
        side_guard_thr: f64,
        has_preds: bool,
        filter_align_wz: bool,
        mode_idx: &mut [usize; K_MAX_TOTAL],
        mode_delta: &mut [f64; K_MAX_TOTAL],
    ) -> usize {
        let best_side = self.lateral_bias[best_idx];
        let best_wz0 = self.candidates[best_idx][0][2];
        let wz_guard = (has_preds
            || (filter_align_wz && self.aligning_heading)
            || self.traction_backoff > 0.20)
            && best_wz0.abs() > 0.25;
        let mut n = 0usize;
        for k in 0..total_k {
            if !self.feasible[k] {
                continue;
            }
            if best_side.abs() > side_guard_thr {
                let side_k = self.lateral_bias[k];
                if (side_k.abs() > side_guard_thr && best_side.signum() != side_k.signum())
                    || (has_preds && side_k * best_side <= 0.0)
                {
                    continue;
                }
            }
            if wz_guard && self.candidates[k][0][2] * best_wz0 < -0.05 {
                continue;
            }
            mode_idx[n] = k;
            mode_delta[n] = (self.costs[k] - min_cost).max(0.0);
            n += 1;
        }
        n
    }

    fn softmax_mean(
        &self,
        indices: &[usize],
        deltas: &[f64],
        temp: f64,
        feasible_count: usize,
    ) -> (Option<[[f64; 3]; HORIZON_STEPS]>, f64) {
        let mut sum = [[0.0; 3]; HORIZON_STEPS];
        let (mut w_sum, mut w2_sum) = (0.0, 0.0);
        let inv_t = 1.0 / temp;
        for (&idx, &delta) in indices.iter().zip(deltas.iter()) {
            let w = (-(delta * inv_t).min(40.0)).exp();
            if w > 1e-6 {
                w_sum += w;
                w2_sum += w * w;
                let cand = &self.candidates[idx];
                for t in 0..HORIZON_STEPS {
                    sum[t][0] += w * cand[t][0];
                    sum[t][1] += w * cand[t][1];
                    sum[t][2] += w * cand[t][2];
                }
            }
        }
        let ess = if w2_sum > 1e-12 { (w_sum * w_sum) / w2_sum } else { 1.0 };
        if w_sum > 1e-9 && feasible_count > 1 {
            let inv_w = 1.0 / w_sum;
            for u in &mut sum {
                *u = [u[0] * inv_w, u[1] * inv_w, u[2] * inv_w];
            }
            (Some(sum), ess)
        } else {
            (None, ess)
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn update_heading_align(
        &mut self,
        start_yaw_err: f64,
        d_goal_xy: f64,
        acc_rad: f64,
        on_stair_now: bool,
        has_corridor_preds: bool,
        now_s: f64,
        cfg: &Mppi3dConfig,
    ) {
        let enter_rad = finite_clamp(cfg.heading_align_enter_rad, 0.45, 1.45, 0.90);
        let exit_rad = finite_clamp(cfg.heading_align_exit_rad, 0.15, enter_rad * 0.85, 0.35);
        let align_enter_thr = if on_stair_now { 1.35 } else { (enter_rad + 0.15).min(1.25) };
        if self.aligning_heading {
            if start_yaw_err.abs() <= exit_rad || (has_corridor_preds && start_yaw_err.abs() < 1.75) {
                self.aligning_heading = false;
                self.align_turn_dir = 0;
            } else if self.align_turn_dir == 0
                || (start_yaw_err.abs() < PI - 0.25
                    && start_yaw_err * (self.align_turn_dir as f64) < 0.0)
            {
                self.align_turn_dir = if start_yaw_err >= 0.0 { 1 } else { -1 };
            }
        } else if !has_corridor_preds
            && !self.escape_scratch.is_recently_active(now_s)
            && start_yaw_err.abs() > align_enter_thr
            && d_goal_xy > acc_rad * 1.4
        {
            self.aligning_heading = true;
            // Never inherit a reverse-arc yaw rate when entering forward heading alignment.
            self.align_turn_dir = if start_yaw_err.abs() > PI - 0.35
                && self.last_cmd.vx >= -0.05
                && self.last_cmd.wz.abs() > 0.08
            {
                if self.last_cmd.wz > 0.0 { 1 } else { -1 }
            } else if start_yaw_err >= 0.0 {
                1
            } else {
                -1
            };
        }
        if !self.aligning_heading {
            self.align_turn_dir = 0;
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn scan_dynamic_threats(
        &self,
        pos: [f64; 3],
        ref_here_pt: [f64; 3],
        start_tan_cos: f64,
        start_tan_sin: f64,
        cyl_rad: f64,
        corridor_half_w: f64,
        corridor_seals: bool,
        rev_shoulder_max: f64,
        on_stair_tight: bool,
    ) -> DynamicThreatSummary {
        let mut s = DynamicThreatSummary {
            actor_closing_ahead: false,
            closing_ahead_count: 0,
            actor_in_front_lane: false,
            actor_in_shoulder_lane: false,
            actor_close_sealed: false,
            max_closing_hard_r: 0.0,
            closing_actor_lat_ref: 0.0,
        };
        let mut closing_actor_min_fwd = f64::INFINITY;
        let max_yield_fwd = if on_stair_tight { 3.6 } else { 2.8 };
        let force_rev_fwd = if on_stair_tight { max_yield_fwd } else { 1.85 };
        for p in &self.pred_cache[..self.pred_cache_len] {
            if pos[2] < p.min_z || pos[2] > p.max_z {
                continue;
            }
            let (dx, dy) = (p.end_xy[0][0] - pos[0], p.end_xy[0][1] - pos[1]);
            let fwd = dx * start_tan_cos + dy * start_tan_sin;
            let lat = -dx * start_tan_sin + dy * start_tan_cos;
            let (vx_p, vy_p) = pred_vel_xy(p);
            if fwd > -0.15 && fwd < max_yield_fwd && lat.abs() < 0.65 && dx * vx_p + dy * vy_p < -0.10 {
                s.actor_closing_ahead = true;
                s.closing_ahead_count += 1;
                if corridor_seals {
                    let lat_ref = -(p.end_xy[0][0] - ref_here_pt[0]) * start_tan_sin
                        + (p.end_xy[0][1] - ref_here_pt[1]) * start_tan_cos;
                    if (corridor_half_w - cyl_rad) + lat_ref.abs() < p.hard_r + 0.12 {
                        let headon_closing = (vx_p * start_tan_cos + vy_p * start_tan_sin) < -0.15;
                        if fwd > 0.05 && fwd < force_rev_fwd && headon_closing {
                            s.actor_close_sealed = true;
                            s.max_closing_hard_r = s.max_closing_hard_r.max(p.hard_r);
                            if fwd < closing_actor_min_fwd {
                                closing_actor_min_fwd = fwd;
                                s.closing_actor_lat_ref = lat_ref;
                            }
                            let clear_lat = (p.hard_r - 0.12)
                                .min((rev_shoulder_max - 0.06).max(0.45));
                            if lat.abs() < clear_lat {
                                s.actor_in_front_lane = true;
                            }
                            let shoulder_lane_lat = (cyl_rad + 0.10).max(0.38);
                            if lat.abs() < shoulder_lane_lat {
                                s.actor_in_shoulder_lane = true;
                            }
                        }
                    }
                }
            }
        }
        s
    }

    /// Phase 5a: dynamic choke reverse-yield, open-hall threat escape, and blocked-stair retreat.
    /// Returns `Ok((relaxed_dyn, reverse_yielding, tucked_on_shoulder, closing_ahead_count))` or `Err(reason)`.
    #[allow(clippy::too_many_arguments)]
    fn run_dynamic_yield(
        &mut self,
        ctx: &mut RolloutCtx<'_>,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        start_s: f64,
        d_goal_xy: f64,
        start_cross: f64,
        start_tan_cos: f64,
        start_tan_sin: f64,
        ref_here_pt: [f64; 3],
        ref_here_esdf: f64,
        start_esdf: f64,
        cyl_rad: f64,
        v_rev_max: f64,
        vy_max: f64,
        w_max: f64,
        now_s: f64,
        on_stair_now: bool,
        on_stair_footing: bool,
        has_preds: bool,
        has_corridor_preds: bool,
        threat_hits_pos: bool,
        flat_fast: bool,
        prune_margin: f64,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
        best: &mut EvalBest,
        total_k: &mut usize,
    ) -> Result<(bool, bool, bool, usize), &'static str> {
        let mut relaxed_dyn = false;
        let mut reverse_yielding = false;
        let ref_ahead_esdf = if has_preds && self.ref_total_s > start_s + 0.25 {
            let d1 = esdf.distance_m(self.sample_ref_at_s((start_s + 0.65).min(self.ref_total_s))) as f64;
            let d2 = esdf.distance_m(self.sample_ref_at_s((start_s + 1.15).min(self.ref_total_s))) as f64;
            d1.min(d2)
        } else {
            ref_here_esdf
        };
        let narrow_bottleneck = start_esdf < cyl_rad + 0.38 && start_cross.abs() < 0.18;
        let aligned_with_choke = (start_cy * start_tan_cos + start_sy * start_tan_sin) > 0.65;
        let tight_lane_here = ref_here_esdf < cyl_rad + 0.65;
        let corridor_seals_here = ref_here_esdf < cyl_rad + 0.85;
        let corridor_seals_ahead =
            aligned_with_choke && start_cross.abs() < 0.55 && ref_ahead_esdf < cyl_rad + 0.85;
        let corridor_half_w = ref_here_esdf.min(ref_ahead_esdf);
        let fwd_shoulder_room_m = (corridor_half_w - cyl_rad).max(0.0);
        let rear_ref_pt = [
            ref_here_pt[0] - 0.90 * start_tan_cos,
            ref_here_pt[1] - 0.90 * start_tan_sin,
            ref_here_pt[2],
        ];
        let rev_shoulder_room_m = if has_preds {
            (ref_here_esdf.max(esdf.distance_m(rear_ref_pt) as f64) - cyl_rad).max(0.0)
        } else {
            fwd_shoulder_room_m
        };
        let wall_pad = (0.5 * grid.grid.resolution() + 0.04).max(0.07);
        let rev_shoulder_max = (rev_shoulder_room_m - wall_pad).clamp(0.18, 0.90);
        let DynamicThreatSummary {
            actor_closing_ahead,
            closing_ahead_count,
            actor_in_front_lane,
            actor_in_shoulder_lane,
            actor_close_sealed,
            max_closing_hard_r,
            closing_actor_lat_ref,
        } = if has_preds {
            self.scan_dynamic_threats(
                pos,
                ref_here_pt,
                start_tan_cos,
                start_tan_sin,
                cyl_rad,
                corridor_half_w,
                corridor_seals_here || corridor_seals_ahead,
                rev_shoulder_max,
                on_stair_footing || (on_stair_now && tight_lane_here),
            )
        } else {
            DynamicThreatSummary {
                actor_closing_ahead: false,
                closing_ahead_count: 0,
                actor_in_front_lane: false,
                actor_in_shoulder_lane: false,
                actor_close_sealed: false,
                max_closing_hard_r: 0.0,
                closing_actor_lat_ref: 0.0,
            }
        };
        let min_tuck_room_m = (cyl_rad + 0.25).max(0.55);
        let tucked_on_shoulder = has_preds
            && !on_stair_footing
            && !narrow_bottleneck
            && !actor_in_shoulder_lane
            && rev_shoulder_room_m >= min_tuck_room_m
            && start_cross.abs() >= (rev_shoulder_max - 0.05).max(0.42)
            && (start_cy * start_tan_cos + start_sy * start_tan_sin) > 0.94;
        let eff_v_rev_max = if tucked_on_shoulder {
            v_rev_max.min(0.22)
        } else {
            v_rev_max
        };
        let in_choke = narrow_bottleneck
            || (aligned_with_choke && start_cross.abs() < 0.55 && ref_ahead_esdf < cyl_rad + 0.38)
            || actor_close_sealed;
        let sealed_here = narrow_bottleneck || (actor_close_sealed && corridor_seals_here);
        let forward_stalled_in_choke = match best.best_k {
            None => true,
            Some(_) => {
                // Forward shoulder pass must use conservative forward corridor room, move away
                // from the closing actor's side, and make genuine forward progress.
                let side_clears_actor = closing_actor_lat_ref.abs() < 0.08
                    || best.best_eval.lateral_bias * closing_actor_lat_ref <= 0.0;
                let fwd_room_ok =
                    fwd_shoulder_room_m + closing_actor_lat_ref.abs() >= max_closing_hard_r + 0.12
                        || fwd_shoulder_room_m >= max_closing_hard_r + 0.10;
                let can_shoulder_pass = !on_stair_footing
                    && !narrow_bottleneck
                    && max_closing_hard_r > 0.0
                    && fwd_room_ok
                    && side_clears_actor
                    && best.best_eval.lateral_bias.abs() >= 0.35
                    && (best.best_eval.end_s - start_s) >= 0.55;
                if on_stair_footing && sealed_here && actor_close_sealed {
                    true
                } else if tucked_on_shoulder || can_shoulder_pass {
                    false
                } else if sealed_here && actor_in_front_lane {
                    true
                } else {
                    let stall_s = if sealed_here && actor_close_sealed { 0.85 } else { 0.45 };
                    (best.best_eval.end_s - start_s) < stall_s
                        && (sealed_here || best.best_eval.lateral_bias.abs() < 0.50)
                }
            }
        };

        let rev_dwell_hold = has_preds
            && closing_ahead_count <= 1
            && !tucked_on_shoulder
            && !on_stair_now
            && now_s.is_finite()
            && now_s < self.reverse_yield_until_s
            && (best.best_k.is_none() || actor_closing_ahead || threat_hits_pos);

        if has_preds
            && in_choke
            && (best.best_k.is_none()
                || (forward_stalled_in_choke && actor_closing_ahead)
                || rev_dwell_hold)
        {
            let saved_seq = best.best_k.map(|k| self.candidates[k]);
            let saved_best = *best;
            let axial_stair = on_stair_footing && tight_lane_here;
            let rear_pt = [pos[0] - 0.55 * start_tan_cos, pos[1] - 0.55 * start_tan_sin, pos[2]];
            let rear_confined = (esdf.distance_m(rear_pt) as f64) < cyl_rad + 0.58;
            let rev_k = self.append_retreat_seeds(
                0, axial_stair, pos, start_cy, start_sy, v_rev_max, eff_v_rev_max,
                vy_max, w_max, sealed_here && rear_confined, tucked_on_shoulder,
                rev_shoulder_room_m, wall_pad,
            );
            ctx.on_stair_now = axial_stair;
            ctx.reverse_yield = true;
            best.reset();
            self.eval_range(0..rev_k, ctx, flat_fast, true, false, prune_margin, best);
            if best.best_k.is_none() && saved_seq.is_none() {
                relaxed_dyn = true;
                self.eval_range(0..rev_k, ctx, flat_fast, true, true, prune_margin, best);
            }
            // During active reverse dwell in a choke, switch back to forward once clear
            // forward progress sustains for 3 consecutive ticks (avoiding 1-tick lunge chatter
            // without comparing apples-to-oranges forward vs reverse_yield cost scales).
            let allow_choke_fwd_exit = saved_seq.is_some()
                && !forward_stalled_in_choke
                && !threat_hits_pos
                && best.best_k.is_some()
                && (saved_best.best_eval.end_s - start_s) >= 0.60;
            let take_rev = if best.best_k.is_some() {
                if allow_choke_fwd_exit {
                    self.rev_exit_clear_ticks = self.rev_exit_clear_ticks.saturating_add(1);
                    if self.rev_exit_clear_ticks >= 3 {
                        self.reverse_yield_until_s = -1.0;
                        self.rev_exit_clear_ticks = 0;
                        false
                    } else {
                        true
                    }
                } else {
                    self.rev_exit_clear_ticks = 0;
                    true
                }
            } else {
                false
            };
            if take_rev {
                self.prefer_committed_side(
                    0..rev_k, ctx, now_s, true, relaxed_dyn, threat_hits_pos,
                    closing_ahead_count, closing_actor_lat_ref, best,
                );
                reverse_yielding = true;
                *total_k = rev_k;
            } else {
                ctx.on_stair_now = on_stair_now;
                ctx.reverse_yield = false;
                relaxed_dyn = false;
                if let Some(seq) = saved_seq {
                    (*best, *total_k) = self.restore_saved_best(seq, saved_best);
                } else {
                    best.best_k = None;
                }
            }
        }

        let wide_open_dyn = (start_esdf >= cyl_rad + 1.05 && ref_here_esdf >= cyl_rad + 1.05)
            || (self.pred_cache_len >= 4 && !tight_lane_here && !narrow_bottleneck);
        let frozen_under_threat = threat_hits_pos
            && wide_open_dyn
            && !in_choke
            && !on_stair_now
            && best.best_k.is_some_and(|bk| {
                let c = &self.candidates[bk];
                0.25 * (c[0][0].hypot(c[0][1]) + c[1][0].hypot(c[1][1]) + c[2][0].hypot(c[2][1]) + c[3][0].hypot(c[3][1]))
                    < 0.15
            });
        let rev_dwell_active = rev_dwell_hold
            && !in_choke
            && (best.best_k.is_none() || best.best_eval.lateral_bias.abs() < 0.50);

        if (best.best_k.is_none() || frozen_under_threat || rev_dwell_active) && has_preds && !in_choke {
            let tight_corridor = on_stair_now || tight_lane_here || ref_ahead_esdf < cyl_rad + 0.65;
            let rev_start = *total_k;
            let rev_end = self.append_retreat_seeds(
                rev_start, on_stair_footing && tight_lane_here,
                pos, start_cy, start_sy, v_rev_max, eff_v_rev_max,
                vy_max, w_max, narrow_bottleneck, tucked_on_shoulder, rev_shoulder_room_m, wall_pad,
            );
            let try_strict_rev_first = tight_corridor
                || (wide_open_dyn && (frozen_under_threat || self.pred_cache_len >= 2))
                || rev_dwell_active;
            let saved_best = (frozen_under_threat || rev_dwell_active).then_some(*best);
            if try_strict_rev_first {
                let mut rev_best = EvalBest { best_eval: best.best_eval, ..EvalBest::new(start_s, d_goal_xy) };
                ctx.reverse_yield = true;
                self.eval_range(rev_start..rev_end, ctx, flat_fast, true, false, prune_margin, &mut rev_best);
                let prefer_rev = if rev_best.best_k.is_some() {
                    if let Some(sb) = saved_best.filter(|_| rev_dwell_active && !frozen_under_threat && !threat_hits_pos) {
                        let fwd_clear_prog = (sb.best_eval.end_s - start_s) >= 0.60;
                        if fwd_clear_prog {
                            self.rev_exit_clear_ticks = self.rev_exit_clear_ticks.saturating_add(1);
                            self.rev_exit_clear_ticks < 3
                        } else {
                            self.rev_exit_clear_ticks = 0;
                            true
                        }
                    } else {
                        self.rev_exit_clear_ticks = 0;
                        true
                    }
                } else {
                    false
                };
                if prefer_rev {
                    self.prefer_committed_side(
                        rev_start..rev_end, ctx, now_s, true, false, threat_hits_pos,
                        closing_ahead_count, closing_actor_lat_ref, &mut rev_best,
                    );
                    self.feasible[..rev_start].fill(false);
                    *best = rev_best;
                    reverse_yielding = true;
                    *total_k = rev_end;
                } else {
                    ctx.reverse_yield = false;
                    if let Some(sb) = saved_best {
                        *best = sb;
                        if rev_dwell_active && !frozen_under_threat && !threat_hits_pos {
                            self.reverse_yield_until_s = -1.0;
                            self.rev_exit_clear_ticks = 0;
                        }
                    }
                }
            }
            if best.best_k.is_none() {
                relaxed_dyn = true;
                self.eval_range(0..rev_start, ctx, flat_fast, true, true, prune_margin, best);
                let fwd_frozen = wide_open_dyn
                    && best.best_k.is_some_and(|fk| self.candidates[fk][0][0].hypot(self.candidates[fk][0][1]) < 0.12);
                let compare_relaxed_rev =
                    best.best_k.is_none() || fwd_frozen || (try_strict_rev_first && threat_hits_pos);
                if compare_relaxed_rev {
                    let mut rel_rev = EvalBest { best_eval: best.best_eval, ..EvalBest::new(start_s, d_goal_xy) };
                    ctx.reverse_yield = true;
                    let mut rev_relaxed = try_strict_rev_first;
                    self.eval_range(rev_start..rev_end, ctx, flat_fast, true, rev_relaxed, prune_margin, &mut rel_rev);
                    if rel_rev.best_k.is_none() && !rev_relaxed {
                        rev_relaxed = true;
                        self.eval_range(rev_start..rev_end, ctx, flat_fast, true, true, prune_margin, &mut rel_rev);
                    }
                    let use_rev = match (best.best_k, rel_rev.best_k) {
                        (None, Some(_)) => true,
                        (Some(_), Some(_)) if fwd_frozen => rel_rev.min_cost < best.min_cost + 50.0,
                        (Some(_), Some(_)) if threat_hits_pos || actor_closing_ahead => {
                            if !rev_relaxed {
                                rel_rev.min_cost < best.min_cost
                            } else {
                                rel_rev.min_cost + 35.0 < best.min_cost
                            }
                        }
                        _ => false,
                    };
                    if use_rev {
                        self.feasible[..rev_start].fill(false);
                        *best = rel_rev;
                        reverse_yielding = true;
                        relaxed_dyn = rev_relaxed;
                        *total_k = rev_end;
                    } else {
                        relaxed_dyn = true;
                        ctx.reverse_yield = false;
                    }
                }
            }
        }

        let actively_turning = self.aligning_heading
            || best.best_k.is_some_and(|bk| self.candidates[bk][0][2].abs() >= 0.20);
        let stair_forward_blocked = !actively_turning
            && (best.best_k.is_none()
                || ((best.best_eval.end_s - start_s) < 0.14
                    && (d_goal_xy - best.best_eval.end_goal_dist) < 0.10
                    && !best.best_eval.escaped_margin));
        if on_stair_footing && !has_corridor_preds && !reverse_yielding && stair_forward_blocked {
            let rev_k = self.build_stair_retreat_seeds(
                0, pos, start_cy, start_sy, v_rev_max.min(0.30), vy_max.min(0.05), w_max.min(0.45),
            );
            ctx.reverse_yield = true;
            best.reset();
            self.eval_range(0..rev_k, ctx, flat_fast, false, false, prune_margin, best);
            if best.best_k.is_some() {
                reverse_yielding = true;
                *total_k = rev_k;
            } else {
                return Err("mppi_no_progress");
            }
        }
        Ok((relaxed_dyn, reverse_yielding, tucked_on_shoulder, closing_ahead_count))
    }

    /// Phase 5b: deterministic local A* escape guide + static tight-bay back-out.
    /// Returns `(escape_path_found, escape_active, best_esc_prog, static_backing_out)`.
    #[allow(clippy::too_many_arguments)]
    fn run_static_escape(
        &mut self,
        ctx: &mut RolloutCtx<'_>,
        pos: [f64; 3],
        yaw: f64,
        start_s: f64,
        d_goal_xy: f64,
        acc_rad: f64,
        start_yaw_err: f64,
        start_cross: f64,
        start_tan_cos: f64,
        start_tan_sin: f64,
        start_esdf: f64,
        cyl_rad: f64,
        cyl_off: f64,
        v_max: f64,
        v_back_max: f64,
        vy_max: f64,
        w_max: f64,
        now_s: f64,
        has_preds: bool,
        in_stair_regime: bool,
        on_stair_now: bool,
        in_start_margin: bool,
        nearly_still: bool,
        was_static_backing_out: bool,
        flat_fast: bool,
        prune_margin: f64,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        flat_occ_plane: Option<FlatOccPlane<'_>>,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
        best: &mut EvalBest,
        total_k: &mut usize,
    ) -> (bool, bool, f64, bool) {
        let (mut escape_path_found, mut escape_active, mut best_esc_prog) = (false, false, 0.0_f64);
        let best_stalled_spin = best.best_k.is_some_and(|bk| {
            let (u0, u1) = (self.candidates[bk][0], self.candidates[bk][1]);
            u0[0].hypot(u0[1]).max(u1[0].hypot(u1[1])) < 0.08 && u0[2].abs().max(u1[2].abs()) < 0.16
        });
        let target_yaw = yaw + start_yaw_err;
        let opp_mid = yaw - start_yaw_err.signum() * 0.5 * PI;
        let turn_min_esdf = if was_static_backing_out {
            cyl_rad + 0.10
        } else {
            cyl_rad + 0.06
        };
        let can_turn_to_path = || -> bool {
            turn_clear_esdf(grid, esdf, pos, yaw, target_yaw, cyl_off, turn_min_esdf)
                || (turn_clear_esdf(grid, esdf, pos, yaw, opp_mid, cyl_off, turn_min_esdf)
                    && turn_clear_esdf(grid, esdf, pos, opp_mid, target_yaw, cyl_off, turn_min_esdf))
        };
        let spin_stalled = best.best_k.is_some_and(|bk| {
            let u0 = self.candidates[bk][0];
            u0[0].hypot(u0[1]) < 0.04 && u0[2].abs() < 0.10
        });
        let tight_bay_turn_blocked = self.aligning_heading
            && if was_static_backing_out {
                (start_yaw_err.abs() > 1.5 || (spin_stalled && start_yaw_err.abs() > 0.75))
                    && !can_turn_to_path()
            } else {
                (spin_stalled && start_yaw_err.abs() > 0.75 && !can_turn_to_path())
                    || (start_yaw_err.abs() > 1.5
                        && !grid.turn_clear(pos, yaw, yaw + 0.5 * PI)
                        && !grid.turn_clear(pos, yaw, yaw - 0.5 * PI))
            };
        let non_align_backout_hold = was_static_backing_out
            && !self.aligning_heading
            && !in_start_margin
            && !best.best_eval.escaped_margin
            && (best.best_eval.end_s - start_s) < 0.20
            && start_esdf < cyl_rad + 0.14;
        // Keep the selected exit through actuator startup after leaving a stall.
        let starting_escape = nearly_still && self.escape_scratch.resuming
            && self.escape_scratch.is_recently_active(now_s);
        let low_static_progress = starting_escape || best.best_k.is_none()
            || best_stalled_spin
            || (d_goal_xy > acc_rad * 1.4
                && (best.best_eval.end_s - start_s) < 0.24
                && (d_goal_xy - best.best_eval.end_goal_dist) < 0.18)
            || self.progress_checker.is_stalled();
        if !has_preds
            && !in_stair_regime
            && !in_start_margin
            && !tight_bay_turn_blocked
            && !non_align_backout_hold
            && (!self.aligning_heading || best_stalled_spin || self.progress_checker.is_stalled())
            && low_static_progress
        {
            let esc_start = *total_k;
            // The multi-heading lattice does not depend on body yaw. Rotating
            // in place changes rollout tracking, but not the static search.
            let stationary = nearly_still || ((cyl_off > 0.06 || ctx.rect_corner_guard.is_some())
                && ctx.init_exec_u[0].hypot(ctx.init_exec_u[1]) < 0.06);
            let (esc_end, found, esc_prog) = self.append_local_escape_seeds(
                esc_start, pos, yaw, start_s, start_tan_cos, start_tan_sin, cyl_rad, cyl_off,
                ctx.rect_corner_guard, ctx.esdf_exact_rect, v_max, vy_max, w_max, now_s, stationary,
                flat_plane, flat_occ_plane, grid, esdf,
            );
            escape_path_found = found;
            if esc_end > esc_start {
                let target_soft = if found { 0.14 } else { 0.45 };
                let target_cross = if found { ctx.cross_w.min(0.6) } else { ctx.cross_w };
                if ctx.esdf_soft_scale > target_soft || ctx.cross_w > target_cross {
                    ctx.esdf_soft_scale = ctx.esdf_soft_scale.min(target_soft);
                    ctx.cross_w = target_cross;
                    ctx.cvar_w = 0.0;
                    best.reset();
                    self.eval_range(0..esc_start, ctx, flat_fast, false, false, prune_margin, best);
                }
                let mut esc = EvalBest { best_eval: best.best_eval, ..EvalBest::new(start_s, d_goal_xy) };
                self.eval_range(esc_start..esc_end, ctx, flat_fast, false, false, prune_margin, &mut esc);
                if found && esc.feasible_count > 0 {
                    esc.min_cost = INFEASIBLE_COST;
                    esc.best_k = None;
                    for k in esc_start..esc_end {
                        if !self.feasible[k] {
                            continue;
                        }
                        let adj = self.costs[k] - 22.0 * esc_prog[k - esc_start];
                        self.costs[k] = adj;
                        if adj < esc.min_cost {
                            esc.min_cost = adj;
                            esc.best_k = Some(k);
                        }
                    }
                    if let Some(ek) = esc.best_k {
                        best_esc_prog = esc_prog[ek - esc_start];
                        let exact_e = self.eval_exact(&self.candidates[ek], ctx, false, false);
                        if exact_e.feasible {
                            esc.best_eval = exact_e;
                        } else {
                            self.feasible[ek] = false;
                            esc.best_k = None;
                            best_esc_prog = 0.0;
                        }
                    }
                }
                if let Some(ek) = esc.best_k {
                    let prev_stalled = starting_escape || best.best_k.is_none()
                        || self.progress_checker.is_stalled()
                        || ((best.best_eval.end_s - start_s) < 0.16 && (d_goal_xy - best.best_eval.end_goal_dist) < 0.14)
                        || (found && best_esc_prog >= 0.22 && (best.best_eval.end_s - start_s) < 0.24);
                    let esc_moves = self.candidates[ek][0][0].hypot(self.candidates[ek][0][1]) > 0.06
                        || self.candidates[ek][0][2].abs() > 0.12;
                    let esc_meaningful = found || (esc.best_eval.end_s - start_s) >= 0.20;
                    if prev_stalled && esc_moves && esc_meaningful {
                        self.feasible[..esc_start].fill(false);
                        if found && best_esc_prog >= 0.14 {
                            let mut kept = 0usize;
                            for k in esc_start..esc_end {
                                if self.feasible[k] {
                                    if k != ek && esc_prog[k - esc_start] < 0.05 {
                                        self.feasible[k] = false;
                                    } else {
                                        kept += 1;
                                    }
                                }
                            }
                            esc.feasible_count = kept.max(1);
                        }
                        *best = esc;
                        escape_active = found;
                    } else if esc.min_cost < best.min_cost {
                        *best = EvalBest { feasible_count: best.feasible_count + esc.feasible_count, ..esc };
                        escape_active = found && esc_moves;
                    } else {
                        best.feasible_count += esc.feasible_count;
                    }
                    if escape_active && self.aligning_heading {
                        self.aligning_heading = false;
                        self.align_turn_dir = 0;
                    }
                }
                *total_k = esc_end;
            }
        } else if has_preds || in_stair_regime || (best.best_eval.end_s - start_s) >= 0.45 {
            self.escape_scratch.clear();
        }

        let mut static_backing_out = false;
        let best_frozen_static = best.best_k.is_some_and(|bk| {
            let (u0, u1) = (self.candidates[bk][0], self.candidates[bk][1]);
            u0[0].hypot(u0[1]).max(u1[0].hypot(u1[1])) < 0.04 && u0[2].abs().max(u1[2].abs()) < 0.12
        });
        // Re-evaluate reverse arcs while a new forward launch is still inside actuator deadband.
        let starting_backout = self.last_cmd.vx < 0.0 && nearly_still && escape_path_found && low_static_progress;
        // A side approach to an opening can make progress across the reference
        // while its projection along the blocked centerline barely changes.
        let closing_on_lane = tight_bay_turn_blocked && ctx.bypass_lat != 0.0
            && (ctx.bypass_lat - start_cross).abs() - (ctx.bypass_lat - best.best_eval.lateral_bias).abs() >= 0.15;
        let in_place_turn_blocked = !has_preds
            && !on_stair_now
            && !in_start_margin
            && !best.best_eval.escaped_margin
            && (starting_backout
                || non_align_backout_hold
                || ((best.best_eval.end_s - start_s) < 0.15
                    && !closing_on_lane
                    && (tight_bay_turn_blocked || (escape_path_found && best_frozen_static))));
        if !has_preds && !on_stair_now && (best.best_k.is_none() || in_place_turn_blocked) {
            let saved_seq = best.best_k.map(|k| self.candidates[k]);
            let saved_best = *best;
            let back_start = *total_k;
            let back_end = self.build_static_backout_seeds(back_start, v_back_max, vy_max, w_max);
            best.reset();
            self.eval_range(back_start..back_end, ctx, flat_fast, false, false, prune_margin, best);
            if best.best_k.is_some() {
                static_backing_out = true;
                self.align_turn_dir = 0;
                self.feasible[..back_start].fill(false);
                *total_k = back_end;
            } else if let Some(seq) = saved_seq {
                (*best, *total_k) = self.restore_saved_best(seq, saved_best);
            }
        }
        (escape_path_found, escape_active, best_esc_prog, static_backing_out)
    }

    /// Phase 5c: DIAL-MPC Stage-2 coarse-to-fine annealed refinement.
    #[allow(clippy::too_many_arguments)]
    fn run_dial_anneal(
        &mut self,
        ctx: &RolloutCtx<'_>,
        best: &mut EvalBest,
        best_idx: &mut usize,
        total_k: &mut usize,
        eff_temp: &mut f64,
        side_guard_thr: f64,
        prune_margin: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        flat_fast: bool,
        has_preds: bool,
        relaxed_dyn: bool,
        ref_blocked_ahead: bool,
        in_start_margin: bool,
        mode_idx: &mut [usize; K_MAX_TOTAL],
        mode_delta: &mut [f64; K_MAX_TOTAL],
    ) {
        let n1 = self.collect_unimodal(
            *total_k, *best_idx, best.min_cost, side_guard_thr, has_preds, false, mode_idx, mode_delta,
        );
        let (mean_opt, ess) =
            self.softmax_mean(&mode_idx[..n1], &mode_delta[..n1], *eff_temp, best.feasible_count);
        let anneal_beta = if ref_blocked_ahead {
            0.45
        } else if ess <= 2.5 {
            0.54
        } else if ess >= 6.5 {
            0.34
        } else {
            0.54 - (ess - 2.5) * (0.20 / 4.0)
        };
        let anneal_k = if !ref_blocked_ahead && ess >= 6.0 && best.feasible_count >= 18 {
            K_ANNEAL_NOISE / 2
        } else {
            K_ANNEAL_NOISE
        };
        let anneal_center = match mean_opt {
            Some(s1_mean) => {
                let m_eval = self.eval_exact(&s1_mean, ctx, has_preds, relaxed_dyn);
                if m_eval.feasible && m_eval.cost <= best.best_eval.cost + 1.5 {
                    s1_mean
                } else {
                    self.candidates[*best_idx]
                }
            }
            None => self.candidates[*best_idx],
        };
        let anneal_start = *total_k;
        let anneal_end = self.append_annealed_candidates(
            anneal_start, anneal_k, &anneal_center, anneal_beta, v_lo, v_max, vy_max, w_max,
        );
        let anneal_temp = (*eff_temp * 0.65).max(0.10);
        let anneal_prune = (10.0 * anneal_temp + 1.0).min(prune_margin);
        if flat_fast && !has_preds && !ctx.reverse_yield && !in_start_margin && !ref_blocked_ahead {
            self.eval_range_cbf(anneal_start..anneal_end, anneal_k / 2, ctx, anneal_prune, best);
        } else {
            self.eval_range(
                anneal_start..anneal_end, ctx, flat_fast, has_preds, relaxed_dyn, anneal_prune, best,
            );
        }
        if let Some(new_bk) = best.best_k {
            *best_idx = new_bk;
        }
        *total_k = anneal_end;
        *eff_temp = anneal_temp;
    }

    /// Phase 6: unimodal softmax fusion, Savitzky-Golay filter, exact 3D re-verification, and detour lock.
    #[allow(clippy::too_many_arguments)]
    fn fuse_and_verify_control(
        &mut self,
        ctx: &RolloutCtx<'_>,
        cfg: &Mppi3dConfig,
        best: &EvalBest,
        best_idx: usize,
        total_k: usize,
        eff_temp: f64,
        side_guard_thr: f64,
        eff_esdf_margin: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        now_s: f64,
        has_preds: bool,
        relaxed_dyn: bool,
        reverse_yielding: bool,
        closing_ahead_count: usize,
        threat_hits_pos: bool,
        ref_blocked_ahead: bool,
        need_dial_anneal: bool,
        mode_idx: &mut [usize; K_MAX_TOTAL],
        mode_delta: &mut [f64; K_MAX_TOTAL],
    ) -> Option<([[f64; 3]; HORIZON_STEPS], RolloutEval)> {
        let mode_n = self.collect_unimodal(
            total_k, best_idx, best.min_cost, side_guard_thr, has_preds, true, mode_idx, mode_delta,
        );
        let blend_temp = if cfg.adaptive_ess_temp_enabled
            && !has_preds
            && !ref_blocked_ahead
            && !need_dial_anneal
            && best.best_eval.min_clearance_m >= eff_esdf_margin * 0.65
            && mode_n >= 4
        {
            let target_ess = (0.18 * (mode_n as f64)).clamp(2.2, 4.5).min(mode_n as f64);
            solve_ess_temp(&mode_delta[..mode_n], eff_temp, target_ess)
                .clamp(0.70 * eff_temp, 1.35 * eff_temp)
        } else {
            eff_temp
        };
        let (mean_opt, _) =
            self.softmax_mean(&mode_idx[..mode_n], &mode_delta[..mode_n], blend_temp, best.feasible_count);
        let u_blend = mean_opt.unwrap_or(self.candidates[best_idx]);

        let sg_anchor = if has_preds
            && (threat_hits_pos
                || u_blend[0][0] * self.last_cmd.vx < -0.02
                || (u_blend[0][2] - self.last_cmd.wz).abs() > 0.35)
        {
            LtNavTwist { vx: u_blend[0][0], vy: u_blend[0][1], wz: u_blend[0][2] }
        } else {
            self.last_cmd
        };
        let mut u_star = savitzky_golay_smooth(&u_blend, sg_anchor, v_lo, v_max, vy_max, w_max);
        let mut star_eval = self.eval_exact(&u_star, ctx, has_preds, relaxed_dyn);
        if !star_eval.feasible || star_eval.cost > best.best_eval.cost + 2.5 {
            let u_best_sg = savitzky_golay_smooth(&self.candidates[best_idx], self.last_cmd, v_lo, v_max, vy_max, w_max);
            let best_sg_eval = self.eval_exact(&u_best_sg, ctx, has_preds, relaxed_dyn);
            if best_sg_eval.feasible && best_sg_eval.cost <= best.best_eval.cost + 1.5 {
                u_star = u_best_sg;
                star_eval = best_sg_eval;
            } else {
                let mut verified = false;
                let mut tried = [usize::MAX; 5];
                tried[0] = best_idx;
                let mut n_tried = 1usize;
                for attempt in 0..5 {
                    let cand_idx = if attempt == 0 {
                        best_idx
                    } else {
                        let mut next_best = None;
                        let mut next_cost = INFEASIBLE_COST;
                        for k in 0..total_k {
                            if self.feasible[k] && self.costs[k] < next_cost && !tried[..n_tried].contains(&k) {
                                next_cost = self.costs[k];
                                next_best = Some(k);
                            }
                        }
                        let Some(idx) = next_best else { break; };
                        tried[n_tried] = idx;
                        n_tried += 1;
                        idx
                    };
                    let exact = self.eval_exact(&self.candidates[cand_idx], ctx, has_preds, relaxed_dyn);
                    if exact.feasible {
                        u_star = self.candidates[cand_idx];
                        star_eval = exact;
                        verified = true;
                        break;
                    }
                }
                if !verified {
                    return None;
                }
            }
        }

        if reverse_yielding && now_s.is_finite() && now_s >= self.reverse_yield_until_s {
            self.reverse_yield_until_s = now_s + 0.45;
        }

        let lock_thr = if has_preds { 0.08 } else { 0.18 };
        if (!reverse_yielding || closing_ahead_count <= 1) && star_eval.lateral_bias.abs() > lock_thr {
            let cand_side = if star_eval.lateral_bias > 0.0 { 1 } else { -1 };
            let reversing_hold = self.detour_side != 0
                && now_s.is_finite()
                && now_s < self.detour_hold_until_s
                && cand_side != self.detour_side;
            let committed_side_viable = reversing_hold && {
                let held_f = self.detour_side as f64;
                (0..total_k).any(|k| self.feasible[k] && self.lateral_bias[k] * held_f > 0.05)
            };
            if !reversing_hold
                || !committed_side_viable
                || threat_hits_pos
                || (has_preds && self.pred_cache_len >= 2 && star_eval.lateral_bias.abs() > 0.30)
                || (!has_preds && star_eval.lateral_bias.abs() > 0.48)
            {
                self.detour_side = cand_side;
                if now_s.is_finite() {
                    self.detour_hold_until_s = now_s + if has_preds { 1.00 } else { 0.60 };
                }
            }
        }
        if has_preds
            && !threat_hits_pos
            && !reverse_yielding
            && !self.aligning_heading
            && u_star[0][0].abs() < 0.12
            && u_star[0][2].abs() > 0.25
        {
            let cand_turn: i8 = if u_star[0][2] > 0.0 { 1 } else { -1 };
            let flipping = self.dyn_turn_dir != 0
                && now_s.is_finite()
                && now_s < self.dyn_turn_hold_until_s
                && cand_turn != self.dyn_turn_dir;
            let held_viable = flipping && {
                let dir_f = self.dyn_turn_dir as f64;
                (0..total_k).any(|k| {
                    self.feasible[k]
                        && self.candidates[k][0][0].abs() < 0.12
                        && self.candidates[k][0][2] * dir_f >= -0.05
                })
            };
            if !flipping || !held_viable || threat_hits_pos {
                self.dyn_turn_dir = cand_turn;
                if now_s.is_finite() {
                    self.dyn_turn_hold_until_s = now_s + 0.65;
                }
            }
        } else if !has_preds || reverse_yielding || u_star[0][0] >= 0.12 {
            self.dyn_turn_dir = 0;
            self.dyn_turn_hold_until_s = -1.0;
        }
        Some((u_star, star_eval))
    }

    /// Execute one 50 Hz local control tick using exact 3D `ScanGridView` + `LocalEsdf3d`.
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
        let was_static_backing_out = self.last_static_backing_out;
        self.last_static_backing_out = false;
        if !pos[0].is_finite()
            || !pos[1].is_finite()
            || !pos[2].is_finite()
            || !yaw.is_finite()
            || !goal_xyz[0].is_finite()
            || !goal_xyz[1].is_finite()
            || !goal_xyz[2].is_finite()
        {
            self.reset_shaper();
            return Mppi3dStepOutcome::Blocked("non_finite_state");
        }

        let dt_ctrl = match self.last_step_s {
            Some(prev) if now_s.is_finite() && now_s > prev => (now_s - prev).clamp(0.005, 0.10),
            Some(prev) if now_s.is_finite() && now_s <= prev => {
                if now_s < prev {
                    self.detour_hold_until_s = -1.0;
                }
                0.0
            }
            _ => 0.02,
        };
        if now_s.is_finite() {
            self.last_step_s = Some(now_s);
        }

        // Clear stale warm-start/detour bias on large relocalization jumps while keeping `last_cmd` smooth.
        if let Some(prev_p) = self.last_pos {
            let (jx, jy, jz) = (pos[0] - prev_p[0], pos[1] - prev_p[1], (pos[2] - prev_p[2]).abs());
            if jx * jx + jy * jy > 0.50 * 0.50 || jz > 0.35 {
                self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                self.detour_side = 0;
                self.detour_hold_until_s = -1.0;
                self.reverse_yield_until_s = -1.0;
                self.rev_exit_clear_ticks = 0;
                self.last_bypass_lat = 0.0;
                self.dyn_turn_dir = 0;
                self.dyn_turn_hold_until_s = -1.0;
                self.align_turn_dir = 0;
                self.cmd_hist_len = 0;
                self.detour_restart = None;
                self.reset_disturbance();
                self.escape_scratch.clear();
            }
        }
        self.last_pos = Some(pos);

        let loc_u = finite_clamp(cfg.loc_uncertainty_m, 0.0, 0.25, 0.0);
        let cfg_v_max = finite_clamp(cfg.max_speed_mps, 0.10, 2.5, 0.8);
        let v_max = if loc_u > 1e-4 {
            (cfg_v_max / (1.0 + 2.8 * loc_u)).max(0.25_f64.min(cfg_v_max))
        } else {
            cfg_v_max
        };
        let raw_vy_max = finite_clamp(cfg.max_lateral_mps, 0.0, 0.50, 0.28);
        // Disable lateral velocity below the quadruped deadband clear threshold (1.16 * 0.16).
        let vy_max = if raw_vy_max >= 0.19 && v_max >= 0.19 {
            raw_vy_max.min(v_max)
        } else {
            0.0
        };
        let w_max = finite_clamp(cfg.max_yaw_rate_rad_s, 0.20, 2.5, 1.2);
        let v_min = finite_clamp(cfg.min_speed_mps, 0.02, v_max, 0.05);
        let acc_max = finite_clamp(cfg.max_accel_mps2, 0.25, 4.0, 1.2);
        let w_acc_max = finite_clamp(cfg.max_yaw_accel_rad_s2, 0.5, 6.0, 2.0);
        let acc_rad = finite_clamp(cfg.acceptance_radius_m, 0.05, 5.0, 0.25);
        let h_tol = finite_clamp(cfg.height_tolerance_m, 0.10, 5.0, 0.75);
        let esdf_margin = finite_clamp(cfg.esdf_margin_m, 0.10, 1.5, 0.36);
        let temp = finite_clamp(cfg.temperature, 0.05, 5.0, 0.45);
        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();
        let d_goal_3d = (d_goal_xy * d_goal_xy + d_goal_z * d_goal_z).sqrt();

        // 1. Local 3D reference polyline first so terminal arrival matches Recovery on stairs.
        let (start_s, progress) = self.extract_local_reference(pos, reference_path, goal_xyz);
        let still_on_stair = (!self.ref_is_flat
            && self.ref_len > 0
            && self.ref_local[0].slope_sin.abs() >= 0.14)
            || (grid.has_surface_layers()
                && grid.grid.body_profile().is_some()
                && matches!(
                    grid.query_4wheel_support_pitched(
                        [pos[0], pos[1]],
                        yaw,
                        pos[2],
                        0.0,
                    ),
                    SupportQuery::Supported(sp) if sp.pitch.abs() > 0.10
                ));
        let (term_acc_rad, term_h_tol) = if still_on_stair {
            (acc_rad.min(0.18), h_tol.min(0.10))
        } else {
            (acc_rad, h_tol)
        };

        // 2. Terminal goal arrival & yaw alignment.
        if let Some(outcome) = self.check_terminal_goal(
            pos, yaw, measured_vel, goal_xyz, goal_yaw, align_terminal_yaw, now_s, dt_ctrl,
            d_goal_xy, v_max, vy_max, w_max, v_min, acc_max, w_acc_max, term_acc_rad, term_h_tol,
            cfg, grid, esdf,
        ) {
            return outcome;
        }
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
        let (mut near_stair_slope, mut approach_stair_slope) = (0.0_f64, 0.0_f64);
        if !self.ref_is_flat {
            for s in &self.ref_local[..self.ref_len] {
                let ds = s.s - start_s;
                if ds > 1.5 {
                    break;
                }
                let mag = s.slope_sin.abs();
                approach_stair_slope = approach_stair_slope.max(mag);
                if (-0.35..=0.55).contains(&ds) {
                    near_stair_slope = near_stair_slope.max(mag);
                }
            }
        }
        let cyl_rad = grid.grid.cylinder_radius().max(0.10);
        let cyl_off = grid.grid.cylinder_offset().max(0.0);
        let ramp_width_probe = if !self.ref_is_flat && esdf.valid() {
            let d0 = esdf.distance_m(pos) as f64;
            let d1 = esdf.distance_m(self.sample_ref_at_s((start_s + 1.10).min(self.ref_total_s))) as f64;
            d0.max(d1)
        } else {
            0.0
        };
        let wide_ramp = !self.ref_is_flat
            && near_stair_slope < 0.42
            && approach_stair_slope < 0.42
            && ramp_width_probe >= cyl_rad + 0.72;
        let wide_stair = grid.has_surface_layers() && ramp_width_probe >= cyl_rad + 0.55;
        let on_stair_now = !self.ref_is_flat && near_stair_slope >= 0.14 && !wide_ramp;
        let on_stair_footing = !self.ref_is_flat
            && !wide_ramp
            && self.ref_len > 0
            && self.ref_local[0].slope_sin.abs() >= 0.14;
        let in_stair_regime =
            on_stair_now || (!self.ref_is_flat && !wide_ramp && approach_stair_slope >= 0.22);
        let v_max = if in_stair_regime { v_max.min(0.50) } else { v_max };
        let vy_max = if in_stair_regime && !wide_stair {
            vy_max.min(0.22)
        } else if wide_stair {
            vy_max.min(0.35)
        } else {
            vy_max
        };
        let w_max = if in_stair_regime { w_max.min(0.85) } else { w_max };
        let has_live_preds = !grid.grid.predictions().is_empty();

        // 3. Starting 3D clearance & monotonic-ESDF margin departure check.
        let (start_sy, start_cy) = yaw.sin_cos();
        let (_, _, start_cross, start_tan_cos, start_tan_sin, start_z_ref, start_slope_sin, _) =
            self.project_local(pos[0], pos[1], 0);
        let z_ref_offset = if start_z_ref.is_finite() { (pos[2] - start_z_ref).clamp(-0.30, 0.30) } else { 0.0 };
        let eff_start_slope =
            self.wheelbase_slope_sin(start_s, start_s, start_slope_sin, cyl_off);
        let start_pitch_sin = if eff_start_slope.abs() > 0.02 {
            (eff_start_slope * (start_cy * start_tan_cos + start_sy * start_tan_sin)).clamp(-0.78, 0.78)
        } else {
            0.0
        };
        let start_z_half = cyl_off * start_pitch_sin;
        let (start_pitch_rad, start_roll_rad, start_occ) =
            if grid.has_surface_layers() && grid.grid.body_profile().is_some() {
                let (p, r) = match grid.query_4wheel_support_pitched(
                    [pos[0], pos[1]],
                    yaw,
                    pos[2],
                    start_pitch_sin.asin(),
                ) {
                    SupportQuery::Supported(sp) => (sp.pitch, sp.roll),
                    _ => (start_pitch_sin.asin(), 0.0),
                };
                (p, r, grid.full_body_occupancy_3d(pos, yaw, p, r))
            } else {
                (
                    start_pitch_sin.asin(),
                    0.0,
                    grid.cylinder_occupancy_pitched(pos, yaw, start_cy, start_sy, start_z_half),
                )
            };
        let start_esdf = esdf.twin_cylinder_distance_pitched(pos, start_cy, start_sy, cyl_off, start_z_half) as f64;
        let base_in_start_margin = start_occ != 0;

        // 4. Command-delay feedforward, disturbance gain, prediction cache, and flat-floor slices.
        let init_exec_u = if measured_vel.vx.is_finite() && measured_vel.vy.is_finite() && measured_vel.wz.is_finite() {
            [measured_vel.vx, measured_vel.vy, measured_vel.wz]
        } else {
            [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz]
        };
        let (inflight_u, delay_frac) = if has_live_preds {
            self.inflight_feedforward(init_exec_u)
        } else {
            (init_exec_u, 0.0)
        };
        let camber_roll = start_roll_rad.is_finite() && start_roll_rad.abs() >= CAMBER_ROLL_RAD;
        let suppress_bias_y = in_stair_regime && !camber_roll;
        let (disturb_gain, disturb_bias_y, traction_backoff) = if cfg.disturbance_comp_enabled {
            let g = self.update_disturbance_with_attitude(
                measured_vel,
                dt_ctrl,
                cfg.actuator,
                in_stair_regime,
                start_pitch_rad,
                start_roll_rad,
            );
            (
                g,
                if suppress_bias_y { 0.0 } else { self.disturb_bias_y },
                self.traction_backoff,
            )
        } else {
            ([1.0; 3], 0.0, 0.0)
        };
        // Keep full configured lateral authority on steep cross-slope camber to arrest downhill slip.
        let vy_max = if camber_roll && raw_vy_max >= 0.19 && v_max >= 0.19 {
            raw_vy_max.min(v_max)
        } else {
            vy_max
        };
        // Steep-incline slip-ratio backoff softens speed & accel caps without crushing lateral authority.
        let v_max = if traction_backoff > 1e-3 {
            (v_max * (1.0 - 0.55 * traction_backoff)).max(0.20_f64.min(v_max))
        } else {
            v_max
        };
        let acc_max = if traction_backoff > 1e-3 {
            (acc_max * (1.0 - 0.55 * traction_backoff)).max(0.30_f64.min(acc_max))
        } else {
            acc_max
        };
        let camber_active = cfg.disturbance_comp_enabled
            && camber_roll
            && disturb_bias_y.abs() >= 0.035
            && disturb_bias_y * start_roll_rad < 0.0;
        let (camber_vy_ff, camber_crab_rad) = if cfg.disturbance_comp_enabled
            && disturb_bias_y.abs() >= 0.035
            && !suppress_bias_y
            && (!camber_roll || camber_active)
        {
            let gy = (cfg.actuator.vy_gain * disturb_gain[1]).max(0.15);
            let want_vy = if vy_max >= 0.19 {
                let raw = (-disturb_bias_y / gy).clamp(-vy_max, vy_max);
                let min_clear = (1.16 * cfg.actuator.vy_deadband).min(vy_max);
                if camber_active && raw.abs() < min_clear {
                    min_clear.copysign(raw)
                } else {
                    raw
                }
            } else {
                0.0
            };
            let eff_vy = cfg.actuator.effective_twist([0.0, want_vy, 0.0])[1] * disturb_gain[1];
            let v_rem = -disturb_bias_y - eff_vy;
            let crab = if camber_active && v_rem.abs() > 0.015 && v_rem * (-disturb_bias_y) > 0.0 {
                let v_ref = (v_max * disturb_gain[0].clamp(0.35, 1.0)).max(0.25);
                (v_rem / v_ref).clamp(-0.42, 0.42).asin()
            } else {
                0.0
            };
            (want_vy, crab)
        } else {
            (0.0, 0.0)
        };
        let (camber_crab_sin, camber_crab_cos) = if camber_crab_rad != 0.0 {
            camber_crab_rad.sin_cos()
        } else {
            (0.0, 1.0)
        };

        let max_step_disp = (v_max.max(init_exec_u[0].abs()).max(inflight_u[0].abs())
            + v_max.max(init_exec_u[1].abs()))
            * HORIZON_DT_S
            + 0.05;
        self.prepare_pred_cache(grid, pos, start_cy, start_sy, cyl_off, max_step_disp, loc_u);
        let flat_plane = if self.ref_is_flat { esdf.flat_plane(pos) } else { None };
        let flat_z_slice = if self.ref_is_flat && flat_plane.is_none() && esdf.valid() {
            Some(esdf.z_slice(pos[2]))
        } else {
            None
        };
        let flat_occ_plane = if self.ref_is_flat && !grid.has_surface_layers() {
            grid.flat_occ_plane(pos)
        } else {
            None
        };
        let flat_occ_z = if self.ref_is_flat && !grid.has_surface_layers() {
            grid.flat_occ_z_plane(pos[2])
        } else {
            None
        };

        let v_max = if cfg.dial_anneal_enabled && !in_stair_regime && self.pred_cache_len == 0 && esdf.valid() {
            v_max.min(self.blind_corner_vis_speed(
                pos, start_s, cyl_rad, cyl_off, acc_max, v_max, flat_plane, esdf,
            ))
        } else {
            v_max
        };
        let goal_yaw_sc = goal_yaw.filter(|g| g.is_finite()).map(|g| g.sin_cos());
        // Keep target_s at least 1.2 m ahead even at 0.50 m/s so target_pt lies past a
        // near-field box/pillar and pulls MPPI cleanly around it instead of parking in front.
        let horizon_reach = (v_max * (HORIZON_STEPS as f64) * HORIZON_DT_S).clamp(1.2, REF_WINDOW_M);
        let target_s = (start_s + horizon_reach).min(self.ref_total_s);
        let has_preds = self.pred_cache_len > 0;
        let ref_here_pt = if self.ref_len > 0 { self.sample_ref_at_s(start_s) } else { pos };
        let ref_here_esdf = if has_preds && self.ref_len > 0 { esdf.distance_m(ref_here_pt) as f64 } else { start_esdf };
        if !has_live_preds {
            self.reverse_yield_until_s = -1.0;
            self.rev_exit_clear_ticks = 0;
            self.dyn_turn_dir = 0;
            self.dyn_turn_hold_until_s = -1.0;
        } else if self.dyn_turn_dir != 0 && now_s.is_finite() && now_s >= self.dyn_turn_hold_until_s {
            self.dyn_turn_dir = 0;
        }
        self.update_detour_side_hold(pos, ref_here_pt, start_tan_cos, start_tan_sin, start_cross, now_s, has_preds);

        // 5. Build rollout context & run two-phase sampling with lossless branch-and-bound.
        let threat_hits_pos = has_preds && self.threat_hits_stationary(pos, start_cy, start_sy, cyl_off);
        if threat_hits_pos {
            self.dyn_turn_dir = 0;
            self.dyn_turn_hold_until_s = -1.0;
        }
        let fwd_wall_pad = (grid.grid.resolution() + 0.05).max(0.09);
        let fwd_shoulder_lat = ((ref_here_esdf - cyl_rad) - fwd_wall_pad).clamp(0.42, 0.72);
        let esdf_res_m = esdf.resolution_m() as f64;
        // Exact-rect ESDF shortcut must never shrink the configured twin-cylinder envelope.
        let esdf_exact_rect = cfg.rect_half_extents.is_some_and(|[hl, hw]| {
            hw >= cyl_rad && hl.hypot(hw) >= cyl_off + cyl_rad
        }) && esdf.valid()
            && esdf_res_m <= grid.grid.resolution() + 1e-4
            && !grid.grid.has_offset_obb()
            && !grid.has_surface_layers()
            && grid.grid.no_go_boxes().is_empty();
        let base_esdf_margin = if has_preds { esdf_margin.min(0.20) } else { esdf_margin };
        let eff_esdf_margin = (base_esdf_margin + 1.2 * loc_u).min(1.5);
        let crit_margin = (if has_preds { 0.05 } else { 0.10 } + 0.75 * loc_u).min(eff_esdf_margin);
        let rect_corner_guard = Self::build_rect_corner_guard(
            cfg, flat_plane, esdf, esdf_res_m, pos, start_cy, start_sy,
            start_tan_cos, start_tan_sin, start_slope_sin, start_esdf,
        );
        let (ref_blocked_ahead, bypass_lat) = if !in_stair_regime || wide_stair {
            self.find_bypass_lane(
                pos, start_s, z_ref_offset, start_cross, cyl_off,
                rect_corner_guard, esdf_exact_rect, flat_plane, flat_occ_plane, grid, esdf,
            )
        } else {
            self.last_bypass_lat = 0.0;
            (false, 0.0)
        };
        let lookahead_pt = self.sample_ref_at_s(start_s + 0.45_f64.min(d_goal_3d.max(0.15)));
        // When a static obstacle blocks the reference centerline and the robot still faces
        // forward along the corridor, measure alignment against the corridor tangent
        // instead of pulling the nose back into the blocked centerline point. Dynamic
        // scenes keep the lookahead error so yield/dodge timing is unchanged.
        let facing_ref_fwd = (start_cy * start_tan_cos + start_sy * start_tan_sin) > 0.25;
        let start_yaw_err = if ref_blocked_ahead && facing_ref_fwd && !has_live_preds {
            normalize_angle(start_tan_sin.atan2(start_tan_cos) - yaw)
        } else {
            normalize_angle((lookahead_pt[1] - pos[1]).atan2(lookahead_pt[0] - pos[0]) - yaw)
        };
        self.last_yaw_error_rad = start_yaw_err;
        self.update_heading_align(
            start_yaw_err, d_goal_3d, acc_rad, on_stair_now, has_corridor_preds, now_s, cfg,
        );
        let target_pt = {
            let base = self.sample_ref_at_s(target_s);
            if bypass_lat.abs() > 1e-3 {
                let (_, _, _, tc, ts, _, _, _) = self.project_local(base[0], base[1], 0);
                [base[0] - bypass_lat * ts, base[1] + bypass_lat * tc, base[2]]
            } else {
                base
            }
        };
        let in_start_margin = if esdf_exact_rect {
            if let Some((hl, hw, _, _)) = rect_corner_guard {
                if esdf.inside_safe_xy(pos, hl.hypot(hw) + 0.06) { start_esdf < hw + 0.001 } else { base_in_start_margin }
            } else {
                base_in_start_margin
            }
        } else {
            base_in_start_margin
        };
        let departure_floor = if in_start_margin {
            if grid.grid.no_go_pose(pos, yaw, 0.0) || start_esdf < cyl_rad * 0.50 {
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("start_in_collision");
            }
            let slack = if cfg.rect_half_extents.is_some() { 0.015 } else { 0.04 };
            (start_esdf - slack).max(cyl_rad * 0.50)
        } else {
            0.0
        };

        let mut ctx = RolloutCtx {
            start_pos: pos, start_yaw: yaw, start_cy, start_sy,
            init_exec_u, inflight_u, delay_frac, start_s, z_ref_offset, target_s, target_pt,
            goal_xyz, goal_yaw_sc,
            // Gate goal-yaw cost on 3D goal distance (Nav2 MPPI GoalAngleCritic) so walking
            // beneath an upper-floor goal never activates terminal yaw cost early.
            align_terminal_yaw: align_terminal_yaw && d_goal_3d <= 2.0 * acc_rad,
            v_max, vy_max, acc_rad, cyl_rad, cyl_off, rect_corner_guard, esdf_exact_rect,
            in_start_margin, on_stair_now, in_stair_regime, ref_blocked_ahead, bypass_lat,
            reverse_yield: false, threat_hits_pos, start_esdf, departure_floor,
            esdf_valid: esdf.valid(),
            esdf_safe_shell: cyl_rad + 0.75 * esdf_res_m + grid.grid.resolution() + 0.02,
            esdf_hard_reject: (cyl_rad - esdf_res_m - 0.02).max(0.05),
            eff_esdf_margin, inv_margin: 1.0 / eff_esdf_margin.max(0.10),
            crit_margin, inv_crit: 1.0 / crit_margin, esdf_soft_scale: 1.0,
            cvar_w: if in_start_margin || ref_blocked_ahead || has_preds {
                0.0
            } else {
                finite_clamp(cfg.cvar_risk_weight, 0.0, 2.0, 0.0)
            },
            wasserstein_eps: 0.15 + if in_stair_regime { 0.25 } else { 0.0 },
            cross_w: if camber_active {
                6.5
            } else if traction_backoff > 0.20 && !has_preds && !ref_blocked_ahead {
                1.2
            } else if in_stair_regime {
                5.0
            } else if has_preds {
                1.4
            } else if ref_blocked_ahead && bypass_lat.abs() > 1e-3 {
                2.6
            } else if ref_blocked_ahead {
                1.2
            } else {
                4.2
            },
            inv_two_acc: 1.0 / (2.0 * acc_max.max(0.40)),
            end_goal_s_thr: self.ref_total_s - 0.35,
            v_bound_dt: (v_max.max(init_exec_u[0].abs() + init_exec_u[1].abs())
                + vy_max * cfg.actuator.vy_gain.clamp(0.0, 2.0).max(1.0)
                + disturb_bias_y.abs())
                * HORIZON_DT_S,
            flat_plane, flat_z_slice, flat_occ_plane, flat_occ_z,
            actuator: cfg.actuator, disturb_gain, disturb_bias_y,
            camber_vy_ff, camber_crab_cos, camber_crab_sin,
            traction_stall: traction_backoff,
            grid, esdf,
        };
        let flat_fast = flat_plane.is_some() && flat_occ_plane.is_some();

        let core_k = self.build_core_seeds(pos, start_cy, start_sy, start_s, d_goal_xy, v_max, vy_max, w_max);
        let mut best = EvalBest::new(start_s, d_goal_xy);
        let init_eff_temp = if has_preds { (temp * 0.55).max(0.12) } else { temp };
        let prune_margin = 14.0 * init_eff_temp + 0.5;
        self.eval_range(0..core_k, &ctx, flat_fast, has_preds, false, prune_margin, &mut best);

        let cp_pad = finite_clamp(grid.conformal_pad_m, 0.0, 0.30, 0.0);
        let need_phase2 = has_preds
            || ref_blocked_ahead
            || in_start_margin
            || self.aligning_heading
            || camber_vy_ff.abs() > 1e-3
            || camber_crab_rad.abs() > 1e-3
            || traction_backoff > 0.20
            || best.best_k.is_none()
            || best.best_eval.unobs_cost > 0.0
            || best.best_eval.min_clearance_m < eff_esdf_margin * 0.75
            || (best.best_eval.end_s - start_s) < 0.65 * horizon_reach.min(self.ref_total_s - start_s);
        let mut total_k = core_k;
        if need_phase2 {
            let after_extra = self.append_extra_seeds(
                total_k, pos, start_cy, start_sy, init_exec_u, start_cross, start_tan_cos, start_tan_sin,
                v_max, vy_max, w_max, on_stair_footing, bypass_lat, start_esdf, ref_here_esdf,
                cyl_rad, cp_pad, loc_u, threat_hits_pos, fwd_shoulder_lat,
            );
            let after_slip = self.append_terrain_slip_seeds(
                after_extra, pos, start_cy, start_sy, v_max, vy_max, w_max,
                camber_vy_ff, camber_crab_rad, disturb_bias_y, traction_backoff,
                start_roll_rad, camber_active,
            );
            self.eval_range(total_k..after_slip, &ctx, flat_fast, has_preds, false, prune_margin, &mut best);
            let mut seed_end = after_slip;
            let need_cfree = cfg.cfree_sampling_enabled
                && !has_preds
                && !in_stair_regime
                && !self.aligning_heading
                && esdf.valid()
                && (ref_blocked_ahead
                    || best.best_k.is_none()
                    || best.best_eval.min_clearance_m < eff_esdf_margin * 0.75
                    || (best.best_eval.end_s - start_s)
                        < 0.72 * horizon_reach.min(self.ref_total_s - start_s));
            if need_cfree {
                let (after_cfree, max_ridge_clr) = self.append_cfree_ridge_seeds(
                    seed_end, pos, start_cy, start_sy, start_s, z_ref_offset, cyl_rad, cyl_off,
                    v_max, vy_max, w_max, flat_plane, flat_occ_plane, grid, esdf,
                );
                if let Some(ridge_clr) = max_ridge_clr {
                    if ridge_clr < 0.085 {
                        let old_scale = ctx.esdf_soft_scale;
                        let old_cvar_w = ctx.cvar_w;
                        ctx.esdf_soft_scale = (ridge_clr / 0.085).clamp(0.18, 1.0);
                        if ctx.esdf_soft_scale < 0.70 {
                            ctx.cvar_w = 0.0;
                        }
                        let new_scale = ctx.esdf_soft_scale;
                        let new_cvar_w = ctx.cvar_w;
                        // O(K) exact cost rescaling for already-evaluated feasible seeds;
                        // re-rollout only cost-pruned seeds or seeds past K_MAX_SEEDS.
                        best = EvalBest::new(start_s, d_goal_xy);
                        let mut pruned_indices = [0usize; K_MAX_TOTAL];
                        let mut pruned_len = 0usize;
                        for k in 0..seed_end {
                            if k >= K_MAX_SEEDS {
                                pruned_indices[pruned_len] = k;
                                pruned_len += 1;
                            } else if self.feasible[k] {
                                let mut ev = self.seed_evals[k];
                                let base = ev.cost
                                    - old_scale * ev.esdf_soft_cost
                                    - (old_cvar_w * old_scale) * ev.cvar_cost;
                                let new_c = base
                                    + new_scale * ev.esdf_soft_cost
                                    + (new_cvar_w * new_scale) * ev.cvar_cost;
                                ev.cost = new_c;
                                self.seed_evals[k] = ev;
                                self.costs[k] = new_c;
                                best.record(k, ev);
                            } else if self.seed_evals[k].pruned_by_cost {
                                pruned_indices[pruned_len] = k;
                                pruned_len += 1;
                            }
                        }
                        for &k in &pruned_indices[..pruned_len] {
                            self.eval_range(k..(k + 1), &ctx, flat_fast, false, false, prune_margin, &mut best);
                        }
                    }
                }
                if after_cfree > seed_end {
                    self.eval_range(seed_end..after_cfree, &ctx, flat_fast, false, false, prune_margin, &mut best);
                    seed_end = after_cfree;
                }
            }
            let noise_center = match best.best_k {
                Some(bk) if !has_preds && bk != 0 && (!self.feasible[0] || self.costs[0] > best.min_cost + 3.0) => {
                    self.candidates[bk]
                }
                _ => self.u_seq,
            };
            let after_noise = if cfg.dial_anneal_enabled && !has_preds && !in_stair_regime {
                self.append_dial_stage1_noise(seed_end, &noise_center, v_max, vy_max, w_max)
            } else {
                self.append_noise_candidates(seed_end, K_NOISE_TOTAL, &noise_center, v_max, vy_max, w_max)
            };
            if cfg.dial_anneal_enabled
                && flat_fast
                && !has_preds
                && !in_start_margin
                && !ref_blocked_ahead
                && best.best_eval.min_clearance_m < eff_esdf_margin
            {
                self.eval_range_cbf(seed_end..after_noise, 8, &ctx, prune_margin, &mut best);
            } else {
                self.eval_range(seed_end..after_noise, &ctx, flat_fast, has_preds, false, prune_margin, &mut best);
            }
            total_k = after_noise;
        } else {
            let noise_center = self.u_seq;
            let after_noise = self.append_noise_candidates(total_k, K_FINE_NOISE, &noise_center, v_max, vy_max, w_max);
            self.eval_range(total_k..after_noise, &ctx, flat_fast, has_preds, false, prune_margin, &mut best);
            total_k = after_noise;
        }

        // 5a. Dynamic choke reverse-yield, open-hall threat escape, and blocked-stair axial retreat.
        let v_rev_max = if on_stair_footing {
            v_max.clamp(0.45_f64.min(v_max), 0.56_f64.min(v_max))
        } else {
            (0.85 * cfg_v_max).clamp(0.35_f64.min(cfg_v_max), 0.72_f64.min(cfg_v_max))
        };
        let (relaxed_dyn, reverse_yielding, tucked_on_shoulder, closing_ahead_count) = match self.run_dynamic_yield(
            &mut ctx, pos, start_cy, start_sy, start_s, d_goal_xy, start_cross,
            start_tan_cos, start_tan_sin, ref_here_pt, ref_here_esdf, start_esdf,
            cyl_rad, v_rev_max, vy_max, w_max, now_s, on_stair_now, on_stair_footing,
            has_preds, has_corridor_preds, threat_hits_pos, flat_fast, prune_margin,
            grid, esdf, &mut best, &mut total_k,
        ) {
            Ok(state) => state,
            Err(reason) => return self.fail_blocked(reason),
        };

        // 5b. Cold-path deterministic local A* escape guide + static tight-bay back-out.
        let v_back_max = v_max.min(0.68);
        let measured_speed = if measured_vel.vx.is_finite() && measured_vel.vy.is_finite() {
            measured_vel.vx.hypot(measured_vel.vy)
        } else {
            0.0
        };
        let measured_w = if measured_vel.wz.is_finite() { measured_vel.wz.abs() } else { 0.0 };
        let nearly_still = measured_speed < 0.06 && measured_w < 0.12;
        let (escape_path_found, escape_active, best_esc_prog, static_backing_out) =
            self.run_static_escape(
                &mut ctx, pos, yaw, start_s, d_goal_xy, acc_rad, start_yaw_err, start_cross,
                start_tan_cos, start_tan_sin, start_esdf, cyl_rad, cyl_off, v_max, v_back_max,
                vy_max, w_max, now_s, has_preds, in_stair_regime, on_stair_now, in_start_margin,
                nearly_still, was_static_backing_out, flat_fast, prune_margin, flat_plane,
                flat_occ_plane, grid, esdf, &mut best, &mut total_k,
            );

        let Some(mut best_idx) = best.best_k else {
            return self.fail_blocked("mppi_no_feasible_rollout");
        };
        if relaxed_dyn
            && !reverse_yielding
            && start_esdf < cyl_rad + 0.35
            && start_cross.abs() < 0.15
            && best.best_eval.lateral_bias.abs() < 0.22
        {
            return self.fail_blocked("mppi_no_feasible_rollout");
        }
        let v_lo = if reverse_yielding { -v_rev_max } else if static_backing_out { -v_back_max } else { 0.0 };

        // 5c. DIAL-MPC Stage-2 coarse-to-fine annealed refinement.
        let mut eff_temp = if has_preds { (temp * 0.55).max(0.12) } else { temp };
        let side_guard_thr = if has_preds { 0.04 } else { 0.14 };
        let stage1_moving = (best.best_eval.end_s - start_s) > 0.06
            || (d_goal_xy - best.best_eval.end_goal_dist) > 0.06
            || best.best_eval.escaped_margin;
        let need_dial_anneal = cfg.dial_anneal_enabled
            && !has_preds
            && need_phase2
            && stage1_moving
            && !in_stair_regime
            && !reverse_yielding
            && !static_backing_out
            && !self.aligning_heading
            && total_k + K_ANNEAL_NOISE <= K_MAX_TOTAL
            && (ref_blocked_ahead
                || best.feasible_count <= 14
                || best.best_eval.unobs_cost > 0.0
                || best.best_eval.min_clearance_m < eff_esdf_margin * 0.70
                || (best.best_eval.end_s - start_s) < 0.78 * horizon_reach.min(self.ref_total_s - start_s));
        let mut mode_idx = [0usize; K_MAX_TOTAL];
        let mut mode_delta = [0.0_f64; K_MAX_TOTAL];
        if need_dial_anneal {
            self.run_dial_anneal(
                &ctx, &mut best, &mut best_idx, &mut total_k, &mut eff_temp,
                side_guard_thr, prune_margin, v_lo, v_max, vy_max, w_max,
                flat_fast, has_preds, relaxed_dyn, ref_blocked_ahead, in_start_margin,
                &mut mode_idx, &mut mode_delta,
            );
        }

        // 6. Softmax control fusion + Savitzky-Golay filter + exact 3D collision re-verification.
        let Some((mut u_star, mut star_eval)) = self.fuse_and_verify_control(
            &ctx, cfg, &best, best_idx, total_k, eff_temp, side_guard_thr, eff_esdf_margin,
            v_lo, v_max, vy_max, w_max, now_s, has_preds, relaxed_dyn, reverse_yielding,
            closing_ahead_count, threat_hits_pos, ref_blocked_ahead, need_dial_anneal,
            &mut mode_idx, &mut mode_delta,
        ) else {
            return self.fail_blocked("mppi_no_feasible_rollout");
        };

        // 7. Physical progress & dead-end stall watchdog.
        let (max_cmd_v, max_cmd_w, max_eff_v, max_eff_w) = u_star.iter().take(4).fold(
            (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64),
            |(cv, cw, ev, ew), &u| {
                let eff = cfg.actuator.effective_twist(u);
                (cv.max(u[0].hypot(u[1])), cw.max(u[2].abs()), ev.max(eff[0].hypot(eff[1])), ew.max(eff[2].abs()))
            },
        );
        let raw_still = max_cmd_v < 0.03 && max_cmd_w < 0.08;
        let deadband_still = !in_stair_regime && nearly_still && max_eff_v < 0.03 && max_eff_w < 0.08;
        let has_active_threat = has_corridor_preds || threat_hits_pos;
        let dynamic_yielding = has_active_threat || reverse_yielding || tucked_on_shoulder;
        let mut no_motion = !dynamic_yielding
            && !star_eval.escaped_margin
            && (raw_still || deadband_still);
        let wall_to_wall_blocked =
            ref_blocked_ahead && bypass_lat == 0.0 && !escape_path_found && !dynamic_yielding;
        let timeout_scale = (0.50 / v_max.clamp(0.15, 0.50)).min(2.5)
            * if on_stair_now { 1.5 } else { 1.0 };
        let progress_status = self.progress_checker.update_scaled(
            pos, yaw, start_yaw_err, measured_speed, now_s, dynamic_yielding, wall_to_wall_blocked, timeout_scale,
        );
        let s_gain = star_eval.end_s - start_s;
        let goal_gain = d_goal_xy - star_eval.end_goal_dist;
        // Only the first command executes; later motion cannot clear a stall inside deadband.
        let first_eff = cfg.actuator.effective_twist(u_star[0]);
        let forward_gain = s_gain >= 0.30
            || (!static_backing_out && (goal_gain >= 0.25 || star_eval.end_goal_dist <= acc_rad + 0.02));
        if self.detour_restart.is_some_and(|at| self.progress_checker.moved_from(at, pos)) {
            self.detour_restart = None;
        }
        // A speculative detour can restart the same blocked approach once.
        // A second stall here needs the original route to actually open.
        let clear_opening = (!ref_blocked_ahead || self.detour_restart.is_none())
            && !wall_to_wall_blocked
            && !no_motion
            && (first_eff[0].hypot(first_eff[1]) >= 0.03 || first_eff[2].abs() >= 0.08)
            && ((!ref_blocked_ahead && forward_gain)
                || s_gain >= 0.50
                || (escape_path_found
                    && escape_active
                    && (s_gain >= 0.14 || goal_gain >= 0.14 || best_esc_prog >= 0.14 || u_star[0][2].abs() >= 0.25)));
        let stalled = progress_status.is_stalled() && !self.progress_checker.try_resume(clear_opening, now_s);
        if progress_status.is_stalled() && !stalled && ref_blocked_ahead {
            self.detour_restart = Some(pos);
        }
        self.escape_scratch.resuming = !stalled && escape_active
            && (progress_status.is_stalled() || (self.escape_scratch.resuming && nearly_still));
        if no_motion && !stalled && !has_preds && !on_stair_now && !wall_to_wall_blocked {
            let look_pt = self.sample_ref_at_s((start_s + 0.85).min(self.ref_total_s));
            let (ldx, ldy) = (look_pt[0] - pos[0], look_pt[1] - pos[1]);
            let align_err = if ldx.hypot(ldy) > 0.12 { normalize_angle(ldy.atan2(ldx) - yaw) } else { start_yaw_err };
            if align_err.abs() > 0.14 {
                let mut align_seq = [[0.0; 3]; HORIZON_STEPS];
                let wz_turn = (1.6 * align_err).clamp(-w_max, w_max);
                let turn_steps = ((align_err.abs() / wz_turn.abs().max(0.25)) / HORIZON_DT_S).ceil().clamp(2.0, 8.0) as usize;
                for u in align_seq.iter_mut().take(turn_steps) {
                    u[2] = wz_turn;
                }
                let align_eval = self.eval_exact(&align_seq, &ctx, false, false);
                if align_eval.feasible {
                    u_star = align_seq;
                    star_eval = align_eval;
                    no_motion = false;
                }
            }
        }
        if no_motion || stalled {
            return self.fail_blocked(if stalled { "mppi_local_minima_stall" } else { "mppi_no_progress" });
        }

        // 8. Shift warm-start horizon & shape final command.
        self.u_seq[..(HORIZON_STEPS - 1)].copy_from_slice(&u_star[1..HORIZON_STEPS]);
        self.u_seq[HORIZON_STEPS - 1] = u_star[HORIZON_STEPS - 1];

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
        // High-speed narrow-gap governor: scale `wz` identically so verified arc curvature stays unchanged.
        if !has_preds && !in_start_margin && v_max > 0.85 && star_eval.min_clearance_m < 0.10 {
            let clr_cap = (0.45 + (star_eval.min_clearance_m.max(0.0) / 0.10) * (v_max - 0.45)).min(v_max);
            let lin = raw_cmd.vx.hypot(raw_cmd.vy);
            if lin > clr_cap && lin > 1e-6 {
                let sc = clr_cap / lin;
                raw_cmd.vx *= sc;
                raw_cmd.vy *= sc;
                raw_cmd.wz *= sc;
            }
        }
        let execution_frozen = self.aligning_heading && raw_cmd.vx.hypot(raw_cmd.vy) < 0.05 && raw_cmd.wz.abs() >= 0.08;
        if execution_frozen {
            let min_align_wz = cfg.actuator.min_turn_rate(w_max);
            if raw_cmd.wz.abs() < min_align_wz && grid.turn_clear(pos, yaw, yaw + 0.25_f64.copysign(raw_cmd.wz)) {
                raw_cmd.wz = min_align_wz.copysign(raw_cmd.wz);
            }
        }
        // Keep full dynamic evasion authority while dodging, but cap strong forward
        // re-acceleration out of deep reverse yield at nominal acc_max to stop slingshots.
        let exiting_reverse = has_preds && self.last_cmd.vx < -0.15 && raw_cmd.vx > 0.15;
        let eff_w_acc = if has_preds {
            (1.8 * w_acc_max).clamp(3.6, w_acc_max.max(4.5))
        } else {
            w_acc_max
        };
        let eff_acc = if has_preds && !exiting_reverse {
            (1.45 * acc_max).clamp(acc_max, acc_max.max(2.2))
        } else {
            acc_max
        };
        let urgent_dyn_brake = has_preds && raw_cmd.vx < self.last_cmd.vx - 0.15;
        let cmd = self.shape_command_impl(
            raw_cmd, dt_ctrl, v_lo, v_max, vy_max, w_max, v_min, eff_acc, eff_w_acc,
            execution_frozen, urgent_dyn_brake,
        );
        if !has_active_threat
            && !reverse_yielding
            && !static_backing_out
            && cmd.vx.hypot(cmd.vy) < 1e-3
            && cmd.wz.abs() < 0.03
            && raw_cmd.vx.hypot(raw_cmd.vy) < v_min
            && raw_cmd.wz.abs() < 0.06
        {
            return self.fail_blocked("mppi_no_progress");
        }

        let local_path = self.trace_local_path(&u_star, &ctx);
        let active_dyn_evade = has_preds
            && !execution_frozen
            && (raw_cmd.vx.hypot(raw_cmd.vy) >= 0.05
                || raw_cmd.wz.abs() >= 0.12
                || cmd.vx.hypot(cmd.vy) >= 0.05
                || cmd.wz.abs() >= 0.12);
        let exec_yaw_err = if reverse_yielding || static_backing_out || active_dyn_evade {
            0.0
        } else if execution_frozen || raw_cmd.vx < 0.08 {
            start_yaw_err
        } else if local_path.len() >= 3 {
            let (dx, dy) = (local_path[2][0] - pos[0], local_path[2][1] - pos[1]);
            if dx.hypot(dy) > 0.08 { normalize_angle(dy.atan2(dx) - yaw) } else { 0.0 }
        } else {
            0.0
        };
        self.last_yaw_error_rad = exec_yaw_err;
        self.last_static_backing_out = static_backing_out;
        self.consecutive_blocked = 0;

        Mppi3dStepOutcome::Command {
            twist: cmd,
            progress,
            execution_frozen,
            yaw_error_rad: exec_yaw_err,
            min_clearance_m: star_eval.min_clearance_m,
            local_path,
            margin_escaping: star_eval.escaped_margin,
        }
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

        let search_lo = self.path_cursor.saturating_sub(4).min(n - 2);
        let search_hi = (self.path_cursor + 24).min(n - 2);
        let (mut best_seg, mut best_t, best_d2) = closest_segment(pos, pts, search_lo, search_hi);
        if best_d2 > 1.5 * 1.5 {
            let (g_seg, g_t, g_d2) = closest_segment(pos, pts, 0, n - 2);
            if g_d2 < best_d2 {
                (best_seg, best_t) = (g_seg, g_t);
            }
        }
        self.path_cursor = best_seg;

        let (cum_s, seg_len, total_len) = if reference_path.len() >= 8 {
            let first = pts[0];
            let mid = pts[n / 2];
            let last = pts[n - 1];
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
            let c_s = self.ref_cum_s[best_seg];
            (c_s, self.ref_cum_s[best_seg + 1] - c_s, self.ref_cum_s[n - 1])
        } else {
            let (mut c_s, mut t_len, mut s_len) = (0.0, 0.0, 0.0);
            for i in 0..(n - 1) {
                let len = (pts[i + 1][0] - pts[i][0]).hypot(pts[i + 1][1] - pts[i][1]);
                if i == best_seg {
                    c_s = t_len;
                    s_len = len;
                }
                t_len += len;
            }
            (c_s, s_len, t_len)
        };
        let start_s = cum_s + best_t * seg_len;
        let progress = if total_len > 1e-4 { (start_s / total_len).clamp(0.0, 1.0) } else { 0.0 };

        let (mut count, mut cur_seg, mut cur_t, mut cur_s) = (0usize, best_seg, best_t, start_s);
        let max_s = (start_s + REF_WINDOW_M).min(total_len);
        while count < MAX_REF_SAMPLES {
            let (a, b) = (pts[cur_seg], pts[cur_seg + 1]);
            let p = [a[0] + cur_t * (b[0] - a[0]), a[1] + cur_t * (b[1] - a[1]), a[2] + cur_t * (b[2] - a[2])];
            let (sdx, sdy) = (b[0] - a[0], b[1] - a[1]);
            let slen2 = sdx * sdx + sdy * sdy;
            let (tc, ts) = if slen2 > 1e-10 {
                let inv = 1.0 / slen2.sqrt();
                (sdx * inv, sdy * inv)
            } else {
                (1.0, 0.0)
            };
            self.ref_local[count] = RefSample { pos: p, s: cur_s, tan_cos: tc, tan_sin: ts, ..RefSample::default() };
            count += 1;
            if cur_s >= max_s - 1e-4 || count >= MAX_REF_SAMPLES {
                break;
            }
            let target_next = (cur_s + REF_SAMPLE_STEP_M).min(max_s);
            let mut remain = target_next - cur_s;
            while remain > 1e-6 {
                let s_len = (pts[cur_seg + 1][0] - pts[cur_seg][0]).hypot(pts[cur_seg + 1][1] - pts[cur_seg][1]);
                let left_in_seg = (1.0 - cur_t) * s_len;
                if remain <= left_in_seg || cur_seg + 2 >= n {
                    cur_t = if s_len > 1e-9 { (cur_t + remain / s_len).clamp(0.0, 1.0) } else { 1.0 };
                    cur_s = target_next;
                    break;
                }
                remain -= left_in_seg;
                cur_s += left_in_seg;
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
                let dxy = dx.hypot(dy);
                if dxy > 1e-4 {
                    self.ref_local[i].tan_cos = dx / dxy;
                    self.ref_local[i].tan_sin = dy / dxy;
                    self.ref_local[i].slope_sin = if dz.abs() > 1e-4 {
                        (dz / dxy.hypot(dz)).clamp(-0.65, 0.65)
                    } else {
                        0.0
                    };
                }
                if (self.ref_local[i].pos[2] - pos[2]).abs() > 1e-3 {
                    is_flat = false;
                }
            }
            for i in 0..(count - 1) {
                let (a, b) = (self.ref_local[i], self.ref_local[i + 1]);
                let (vx, vy) = (b.pos[0] - a.pos[0], b.pos[1] - a.pos[1]);
                let l2 = vx * vx + vy * vy;
                let r = &mut self.ref_local[i];
                r.seg_vx = vx;
                r.seg_vy = vy;
                r.seg_inv_l2 = if l2 > 1e-10 { 1.0 / l2 } else { 0.0 };
                r.seg_inv_len = if l2 > 1e-12 { 1.0 / l2.sqrt() } else { 0.0 };
                r.seg_ds = b.s - a.s;
                r.seg_dz = b.pos[2] - a.pos[2];
                r.seg_dslope = b.slope_sin - a.slope_sin;
                r.seg_dtan_cos = b.tan_cos - a.tan_cos;
                r.seg_dtan_sin = b.tan_sin - a.tan_sin;
            }
        } else if count == 1 && (self.ref_local[0].pos[2] - pos[2]).abs() > 1e-3 {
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

        self.ref_back_len = 0;
        self.ref_back_max_d = 0.0;
        if !is_flat && count > 0 && start_s > 1e-4 {
            self.ref_back_z[0] = self.ref_local[0].pos[2];
            let (mut bcount, mut bseg, mut bt, mut bd) = (1usize, best_seg, best_t, 0.0_f64);
            let max_back = start_s.min(1.50);
            while bcount < MAX_BACK_SAMPLES && bd < max_back - 1e-4 {
                let target_d = (bd + REF_SAMPLE_STEP_M).min(max_back);
                let mut remain = target_d - bd;
                while remain > 1e-6 {
                    let s_len = (pts[bseg + 1][0] - pts[bseg][0]).hypot(pts[bseg + 1][1] - pts[bseg][1]);
                    let avail = bt * s_len;
                    if remain <= avail || bseg == 0 {
                        bt = if s_len > 1e-9 { (bt - remain / s_len).clamp(0.0, 1.0) } else { 0.0 };
                        bd = target_d;
                        break;
                    }
                    remain -= avail;
                    bd += avail;
                    bseg -= 1;
                    bt = 1.0;
                }
                self.ref_back_z[bcount] = pts[bseg][2] + bt * (pts[bseg + 1][2] - pts[bseg][2]);
                bcount += 1;
            }
            self.ref_back_len = bcount;
            self.ref_back_max_d = bd;
        }
        // Symmetric central difference at i=0 once trailing history exists.
        if !is_flat && count >= 2 && self.ref_back_len >= 2 {
            let d_back = REF_SAMPLE_STEP_M.min(self.ref_back_max_d);
            let z_back = self.ref_back_z[1];
            let d_fwd = self.ref_local[0].seg_ds;
            let z_fwd = self.ref_local[1].pos[2];
            let span = d_back + d_fwd;
            if span > 1e-4 && z_back.is_finite() && z_fwd.is_finite() {
                let dz = z_fwd - z_back;
                self.ref_local[0].slope_sin = if dz.abs() > 1e-4 {
                    (dz / span.hypot(dz)).clamp(-0.65, 0.65)
                } else {
                    0.0
                };
                self.ref_local[0].seg_dslope =
                    self.ref_local[1].slope_sin - self.ref_local[0].slope_sin;
            }
        }
        (start_s, progress)
    }

    #[inline]
    fn sample_ref_back_z(&self, d_back: f64) -> Option<f64> {
        if self.ref_back_len < 2 {
            return None;
        }
        let max_idx = self.ref_back_len - 1;
        if d_back >= self.ref_back_max_d {
            return Some(self.ref_back_z[max_idx]);
        }
        if d_back <= 0.0 {
            return Some(self.ref_back_z[0]);
        }
        let idx = ((d_back * (1.0 / REF_SAMPLE_STEP_M)).floor() as usize).min(max_idx - 1);
        let seg_start = (idx as f64) * REF_SAMPLE_STEP_M;
        let seg_ds = if idx + 1 == max_idx { (self.ref_back_max_d - seg_start).max(1e-6) } else { REF_SAMPLE_STEP_M };
        let frac = ((d_back - seg_start) / seg_ds).clamp(0.0, 1.0);
        Some(self.ref_back_z[idx] + frac * (self.ref_back_z[idx + 1] - self.ref_back_z[idx]))
    }

    /// OA-MPPI pure-LiDAR 3D line-of-sight blind-corner visibility speed cap.
    #[allow(clippy::too_many_arguments)]
    fn blind_corner_vis_speed(
        &self,
        pos: [f64; 3],
        start_s: f64,
        cyl_rad: f64,
        cyl_off: f64,
        acc_max: f64,
        v_max: f64,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        esdf: &LocalEsdf3d,
    ) -> f64 {
        if self.ref_len < 3 || self.ref_total_s <= start_s + 0.90 {
            return v_max;
        }
        let s0 = self.ref_local[0].s;
        let idx_at = |s: f64| -> usize {
            (((s - s0) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize).clamp(0, (self.ref_len - 1) as isize) as usize
        };
        let r0 = self.ref_local[idx_at(start_s)];
        let rf = self.ref_local[idx_at((start_s + 2.40).min(self.ref_total_s))];
        if r0.tan_cos * rf.tan_cos + r0.tan_sin * rf.tan_sin >= 0.45 {
            return v_max;
        }
        let (cdx, cdy) = (rf.pos[0] - r0.pos[0], rf.pos[1] - r0.pos[1]);
        let clen = cdx.hypot(cdy);
        if clen < 0.35 {
            return v_max;
        }
        let turn_sign = if (cdy * r0.tan_cos - cdx * r0.tan_sin) >= 0.0 { 1.0 } else { -1.0 };
        let query_esdf = |px: f64, py: f64, pz: f64| -> f64 {
            if let Some(fp) = flat_plane {
                fp.distance_local((px - pos[0]) as f32, (py - pos[1]) as f32) as f64
            } else {
                esdf.distance_m([px, py, pz]) as f64
            }
        };

        let mut min_corner_d = f64::INFINITY;
        for &d_s in &[1.05_f64, 1.45, 1.85, 2.25, 2.65] {
            if start_s + d_s > self.ref_total_s {
                break;
            }
            let rq = self.ref_local[idx_at(start_s + d_s)];
            let p_ref = rq.pos;
            let p_in = [p_ref[0] - 0.38 * turn_sign * rq.tan_sin, p_ref[1] + 0.38 * turn_sign * rq.tan_cos, p_ref[2]];
            for q in [p_ref, p_in] {
                if query_esdf(q[0], q[1], q[2]) < cyl_rad * 0.65 {
                    continue;
                }
                let (rdx, rdy, rdz) = (q[0] - pos[0], q[1] - pos[1], q[2] - pos[2]);
                let rlen = rdx.hypot(rdy);
                if rlen < 0.65 {
                    continue;
                }
                for &u in &[0.22_f64, 0.36, 0.50, 0.64, 0.78, 0.88] {
                    if query_esdf(pos[0] + u * rdx, pos[1] + u * rdy, pos[2] + u * rdz) < 0.14 {
                        min_corner_d = min_corner_d.min(u * rlen);
                        break;
                    }
                }
            }
        }
        if !min_corner_d.is_finite() {
            return v_max;
        }
        let d_brake = (min_corner_d - cyl_off - cyl_rad - 0.25).max(0.06);
        let a = acc_max.max(0.50);
        let lag = 0.26 * a;
        ((lag * lag + 2.0 * a * d_brake).sqrt() - lag).max(0.42).min(v_max)
    }

    #[inline]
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
        let mut idx = (((s_query - self.ref_local[0].s) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
            .clamp(0, (last - 1) as isize) as usize;
        while idx + 1 < last && s_query > self.ref_local[idx + 1].s {
            idx += 1;
        }
        while idx > 0 && s_query < self.ref_local[idx].s {
            idx -= 1;
        }
        let (a, b) = (self.ref_local[idx], self.ref_local[idx + 1]);
        let frac = ((s_query - a.s) / (b.s - a.s).max(1e-6)).clamp(0.0, 1.0);
        [
            a.pos[0] + frac * (b.pos[0] - a.pos[0]),
            a.pos[1] + frac * (b.pos[1] - a.pos[1]),
            a.pos[2] + frac * (b.pos[2] - a.pos[2]),
        ]
    }

    /// Unified local-polyline projection (monomorphized for flat vs 3D; zero trig/hypot).
    #[inline(always)]
    fn project_local_impl<const FLAT: bool>(
        &self,
        x: f64,
        y: f64,
        hint_idx: usize,
    ) -> (f64, f64, f64, f64, f64, f64, f64, usize) {
        if self.ref_len == 0 {
            return (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0);
        }
        if self.ref_len == 1 {
            let p = self.ref_local[0];
            let (dx, dy) = (x - p.pos[0], y - p.pos[1]);
            return (p.s, dx * dx + dy * dy, 0.0, p.tan_cos, p.tan_sin, p.pos[2], p.slope_sin, 0);
        }
        if self.ref_is_straight && (FLAT || self.ref_is_flat) {
            let p0 = self.ref_local[0];
            let len = self.ref_local[self.ref_len - 1].s - p0.s;
            let (rx, ry) = (x - p0.pos[0], y - p0.pos[1]);
            let proj = (rx * p0.tan_cos + ry * p0.tan_sin).clamp(0.0, len);
            let (ex, ey) = (rx - proj * p0.tan_cos, ry - proj * p0.tan_sin);
            let signed_cross = p0.tan_cos * ey - p0.tan_sin * ex;
            return (p0.s + proj, ex * ex + ey * ey, signed_cross, p0.tan_cos, p0.tan_sin, p0.pos[2], 0.0, 0);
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
        if best.1 == hi_fast && best.2 > 0.99 && hi_fast + 1 < last {
            scan((hi_fast + 1)..=(hint_idx + 5).min(last - 1), &mut best);
        }
        let (best_d2, best_i, best_t) = best;
        let a = &self.ref_local[best_i];
        let s = a.s + best_t * a.seg_ds;
        let z = if FLAT { 0.0 } else { a.pos[2] + best_t * a.seg_dz };
        let slope_sin = if FLAT { 0.0 } else { a.slope_sin + best_t * a.seg_dslope };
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
        (s, best_d2, signed_cross, tan_cos, tan_sin, z, slope_sin, best_i)
    }

    #[inline(always)]
    fn project_local(&self, x: f64, y: f64, hint_idx: usize) -> (f64, f64, f64, f64, f64, f64, f64, usize) {
        self.project_local_impl::<false>(x, y, hint_idx)
    }

    #[inline(always)]
    fn project_local_flat(&self, x: f64, y: f64, hint_idx: usize) -> (f64, f64, f64, f64, f64, usize) {
        let (s, d2, sc, tc, ts, _, _, idx) = self.project_local_impl::<true>(x, y, hint_idx);
        (s, d2, sc, tc, ts, idx)
    }

    fn inflight_feedforward(&self, fallback_u: [f64; 3]) -> ([f64; 3], f64) {
        if self.cmd_hist_len == 0 {
            return (fallback_u, 0.0);
        }
        const CMD_HIST_WINDOW_S: f64 = 0.06;
        let (mut elapsed, mut sum) = (0.0, [0.0; 3]);
        for &(c, c_dt) in self.cmd_hist[..self.cmd_hist_len as usize].iter().rev() {
            let w = c_dt.min(CMD_HIST_WINDOW_S - elapsed);
            if w <= 0.0 {
                break;
            }
            sum[0] += c.vx * w;
            sum[1] += c.vy * w;
            sum[2] += c.wz * w;
            elapsed += w;
            if elapsed >= CMD_HIST_WINDOW_S - 1e-9 {
                break;
            }
        }
        if elapsed > 1e-6 {
            ([sum[0] / elapsed, sum[1] / elapsed, sum[2] / elapsed], (elapsed / HORIZON_DT_S).min(0.50))
        } else {
            (fallback_u, 0.0)
        }
    }

    /// FDC-MPPI moving-horizon disturbance-gain & cross-slope slip-bias estimator (flat-attitude wrapper).
    #[cfg(test)]
    fn update_disturbance_gain(
        &mut self,
        measured_vel: LtNavTwist,
        dt_ctrl: f64,
        actuator: ActuatorModel,
        in_stair_regime: bool,
    ) -> [f64; 3] {
        self.update_disturbance_with_attitude(
            measured_vel, dt_ctrl, actuator, in_stair_regime, 0.0, 0.0,
        )
    }

    /// FDC-MPPI moving-horizon disturbance-gain, cross-slope camber slip-bias, and
    /// steep-incline longitudinal traction-stall estimator.
    fn update_disturbance_with_attitude(
        &mut self,
        measured_vel: LtNavTwist,
        dt_ctrl: f64,
        actuator: ActuatorModel,
        in_stair_regime: bool,
        pitch_rad: f64,
        roll_rad: f64,
    ) -> [f64; 3] {
        let camber_roll = roll_rad.is_finite() && roll_rad.abs() >= CAMBER_ROLL_RAD;
        // Clear stale lateral bias immediately when camber roll flips sign so residual
        // compensation never pushes downhill into the new cross-slope.
        if camber_roll && self.disturb_bias_y * roll_rad > 0.0 {
            self.disturb_bias_y = 0.0;
            self.disturb_rms[1] = 0.0;
            if (self.disturb_bias_sign as f64) * roll_rad > 0.0 {
                self.disturb_bias_steady_s = 0.0;
                self.disturb_bias_sign = 0;
            }
        }
        if dt_ctrl <= 0.0
            || !measured_vel.vx.is_finite()
            || !measured_vel.vy.is_finite()
            || !measured_vel.wz.is_finite()
        {
            return self.disturb_gain;
        }
        let target = actuator.effective_twist([self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz]);
        let lag = actuator.lag_alpha(dt_ctrl);
        for ax in 0..3 {
            self.nom_vel[ax] += lag * (target[ax] - self.nom_vel[ax]);
        }
        if self.cmd_hist_len < 3 {
            return self.disturb_gain;
        }
        let meas = [measured_vel.vx, measured_vel.vy, measured_vel.wz];
        const MIN_EXP: [f64; 3] = [0.22, 0.08, 0.25];
        const MIN_MEAS: [f64; 3] = [0.08, 0.04, 0.08];
        const LO: [f64; 3] = [0.72, 0.65, 0.75];
        const HI: [f64; 3] = [1.20, 1.35, 1.20];

        let vx_quasi = (target[0] - self.nom_vel[0]).abs() <= 0.18 * self.nom_vel[0].abs().max(0.25);
        let vy_quasi = (target[1] - self.nom_vel[1]).abs() <= 0.06;
        let straight_walk = target[2].abs() <= 0.18 && meas[2].abs() <= 0.22;
        let drift_y = meas[1] - self.nom_vel[1];
        let res_y = drift_y.abs();
        // Positive roll = left (+y) higher -> downhill slip is -y, so downhill satisfies drift_y * roll < 0.
        let downhill_camber = camber_roll && drift_y * roll_rad < 0.0;

        if in_stair_regime && !camber_roll {
            self.disturb_rms[1] *= 0.94;
            self.disturb_bias_steady_s = 0.0;
            self.disturb_bias_sign = 0;
            self.disturb_bias_y *= 0.90;
        } else if downhill_camber
            && vy_quasi
            && target[2].abs() <= 0.50
            && meas[2].abs() <= 0.50
            && (meas[0].abs() >= 0.15 || self.nom_vel[0].abs() >= 0.15 || res_y >= 0.08)
        {
            self.disturb_rms[1] =
                (self.disturb_rms[1] + 0.18 * (res_y - self.disturb_rms[1])).clamp(0.0, 0.55);
            if res_y >= 0.035 {
                let sgn = if drift_y > 0.0 { 1 } else { -1 };
                if sgn == self.disturb_bias_sign {
                    self.disturb_bias_steady_s = (self.disturb_bias_steady_s + dt_ctrl).min(1.0);
                } else {
                    self.disturb_bias_sign = sgn;
                    self.disturb_bias_steady_s = dt_ctrl;
                }
                if self.disturb_bias_steady_s >= 0.12 {
                    self.disturb_bias_y = (self.disturb_bias_y
                        + 0.20 * (drift_y.clamp(-0.35, 0.35) - self.disturb_bias_y))
                        .clamp(-0.35, 0.35);
                }
            } else {
                self.disturb_bias_steady_s = 0.0;
                self.disturb_bias_sign = 0;
                self.disturb_bias_y *= 0.90;
            }
        } else if !camber_roll && vx_quasi && vy_quasi && straight_walk && meas[0].abs() >= 0.20 {
            self.disturb_rms[1] =
                (self.disturb_rms[1] + 0.12 * (res_y - self.disturb_rms[1])).clamp(0.0, 0.45);
            if res_y >= 0.045 {
                let sgn = if drift_y > 0.0 { 1 } else { -1 };
                if sgn == self.disturb_bias_sign {
                    self.disturb_bias_steady_s = (self.disturb_bias_steady_s + dt_ctrl).min(1.0);
                } else {
                    self.disturb_bias_sign = sgn;
                    self.disturb_bias_steady_s = dt_ctrl;
                }
                if self.disturb_bias_steady_s >= 0.24 {
                    self.disturb_bias_y = (self.disturb_bias_y
                        + 0.12 * (drift_y.clamp(-0.18, 0.18) - self.disturb_bias_y))
                        .clamp(-0.18, 0.18);
                }
            } else {
                self.disturb_bias_steady_s = 0.0;
                self.disturb_bias_sign = 0;
                self.disturb_bias_y *= 0.90;
            }
        } else {
            let (rms_decay, bias_decay) = if camber_roll && res_y < 0.035 {
                (0.92, 0.90)
            } else if meas[0].abs() >= 0.15 || downhill_camber {
                (0.97, 0.995)
            } else {
                (0.94, 0.94)
            };
            self.disturb_rms[1] *= rms_decay;
            self.disturb_bias_steady_s = 0.0;
            self.disturb_bias_sign = 0;
            self.disturb_bias_y *= bias_decay;
        }

        // Steep-incline longitudinal traction-stall detection (ATEC T3_wet30 / T6c_cam_wet):
        // climbing > 15 deg with sustained forward drive yet severely degraded v_meas / v_cmd.
        let steep_uphill = pitch_rad.is_finite() && pitch_rad > STEEP_CLIMB_PITCH_RAD;
        let cmd_ref_x = self.nom_vel[0].max(self.last_cmd.vx);
        let stall_enter = steep_uphill
            && self.last_cmd.vx > 0.25
            && self.nom_vel[0] > 0.25
            && meas[0] < 0.25 * cmd_ref_x;
        let stall_hold = steep_uphill
            && self.traction_backoff > 0.0
            && self.last_cmd.vx > 0.12
            && self.nom_vel[0] > 0.12
            && meas[0] < 0.45 * cmd_ref_x;
        let traction_recovered = !steep_uphill
            || (self.nom_vel[0] > 0.12 && meas[0] >= 0.65 * self.nom_vel[0] && meas[0] >= 0.12);

        let mut steep_stall_ax0 = false;
        if stall_enter || stall_hold {
            self.traction_stall_s = (self.traction_stall_s + dt_ctrl).min(1.5);
            if self.traction_stall_s >= 0.30 || self.traction_backoff > 0.0 {
                steep_stall_ax0 = true;
                self.traction_backoff = (self.traction_backoff + dt_ctrl * 4.0).min(1.0);
                let ratio = (meas[0] / self.nom_vel[0].max(0.20)).clamp(0.30, 1.0);
                self.disturb_gain[0] = (self.disturb_gain[0]
                    + 0.15 * (ratio - self.disturb_gain[0]))
                    .clamp(0.30, HI[0]);
                let res0 = (meas[0] - self.nom_vel[0] * self.disturb_gain[0]).abs();
                self.disturb_rms[0] =
                    (self.disturb_rms[0] + 0.15 * (res0 - self.disturb_rms[0])).clamp(0.0, 0.60);
            }
        } else if traction_recovered {
            self.traction_stall_s = 0.0;
            let decay = if steep_uphill { dt_ctrl / 0.80 } else { dt_ctrl / 0.35 };
            self.traction_backoff = (self.traction_backoff - decay).max(0.0);
        } else {
            self.traction_stall_s = (self.traction_stall_s - dt_ctrl).max(0.0);
            self.traction_backoff = (self.traction_backoff - dt_ctrl / 2.5).max(0.0);
        }

        for ax in 0..3 {
            if ax == 0 && steep_stall_ax0 {
                self.disturb_steady_s[0] = 0.0;
                continue;
            }
            let (e, m) = (self.nom_vel[ax], meas[ax]);
            let quasi_steady = (target[ax] - e).abs() <= 0.18 * e.abs().max(0.25);
            if quasi_steady && e.abs() >= MIN_EXP[ax] && m.abs() >= MIN_MEAS[ax] && e * m > 0.0 {
                if ax != 1 {
                    let res = (m - e * self.disturb_gain[ax]).abs();
                    self.disturb_rms[ax] = (self.disturb_rms[ax] + 0.15 * (res - self.disturb_rms[ax])).clamp(0.0, 0.45);
                }
                self.disturb_steady_s[ax] = (self.disturb_steady_s[ax] + dt_ctrl).min(1.0);
                if self.disturb_steady_s[ax] >= 0.14 {
                    let ratio = (m / e).clamp(LO[ax], HI[ax]);
                    if (ratio - 1.0).abs() >= 0.08 {
                        self.disturb_gain[ax] =
                            (self.disturb_gain[ax] + 0.08 * (ratio - self.disturb_gain[ax])).clamp(LO[ax], HI[ax]);
                    } else {
                        self.disturb_gain[ax] += 0.04 * (1.0 - self.disturb_gain[ax]);
                    }
                }
            } else {
                self.disturb_steady_s[ax] = 0.0;
                self.disturb_gain[ax] += 0.01 * (1.0 - self.disturb_gain[ax]);
                if ax != 1 {
                    self.disturb_rms[ax] *= 0.94;
                }
            }
        }
        self.disturb_gain
    }

    #[allow(clippy::too_many_arguments)]
    fn turn_shift(
        grid: &ScanGridView<'_>,
        pos: [f64; 3],
        yaw: f64,
        err: f64,
        goal: [f64; 3],
        acc_rad: f64,
        support_height_m: f64,
        speed: f64,
        previous: LtNavTwist,
    ) -> Option<(LtNavTwist, [f64; 3])> {
        let res = grid.grid.resolution();
        let room = (acc_rad - res).min(grid.grid.cylinder_radius());
        if room <= 0.0 || !grid.has_ground_support(pos, support_height_m) {
            return None;
        }
        let (s, c) = yaw.sin_cos();
        let clear_here = grid.turn_clear(pos, yaw, yaw + err);
        if clear_here && previous.vx.hypot(previous.vy) < 1e-6 {
            return None;
        }
        let (dx, dy) = (goal[0] - pos[0], goal[1] - pos[1]);
        let (gx, gy) = (c * dx + s * dy, c * dy - s * dx);
        for side in [-room, room] {
            let forward = if gx.hypot(side) > acc_rad { gx } else { 0.0 };
            let lateral = gy + side;
            if lateral.abs() < res || previous.vy * lateral < 0.0 {
                continue;
            }
            let mid = [pos[0] + c * forward, pos[1] + s * forward, pos[2]];
            let pivot = [mid[0] - s * lateral, mid[1] + c * lateral, pos[2]];
            if (forward != 0.0 && !grid.escape_clear_supported(pos, yaw, mid, support_height_m))
                || !grid.escape_clear_supported(mid, yaw, pivot, support_height_m)
                || !grid.turn_clear(pivot, yaw, yaw + err)
            {
                continue;
            }
            let back = res.copysign(lateral);
            let edge = [pos[0] + s * back, pos[1] - c * back, pos[2]];
            if clear_here && grid.turn_clear(edge, yaw, yaw + err) {
                return None;
            }
            let mut raw = LtNavTwist::default();
            if forward != 0.0 {
                raw.vx = speed.copysign(forward);
                return Some((raw, mid));
            }
            raw.vy = speed.copysign(lateral);
            return Some((raw, pivot));
        }
        None
    }

    #[allow(clippy::too_many_arguments)]
    fn shape_command(
        &mut self,
        raw: LtNavTwist,
        dt: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        v_min: f64,
        acc_max: f64,
        w_acc_max: f64,
        execution_frozen: bool,
    ) -> LtNavTwist {
        self.shape_command_impl(
            raw, dt, v_lo, v_max, vy_max, w_max, v_min, acc_max, w_acc_max, execution_frozen, false,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn shape_command_impl(
        &mut self,
        raw: LtNavTwist,
        dt: f64,
        v_lo: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
        v_min: f64,
        acc_max: f64,
        w_acc_max: f64,
        execution_frozen: bool,
        urgent_dyn_brake: bool,
    ) -> LtNavTwist {
        let mut vx = if execution_frozen { 0.0 } else { raw.vx.clamp(v_lo, v_max) };
        let mut vy = if execution_frozen { 0.0 } else { raw.vy.clamp(-vy_max, vy_max) };
        let mut wz = raw.wz.clamp(-w_max, w_max);

        if vy.abs() < 0.012 {
            vy = 0.0;
        }
        if wz.abs() < 0.015 && self.last_yaw_error_rad.abs() < 0.08 {
            wz = 0.0;
        }

        let requested = [vx, vy];
        let brake_max = if urgent_dyn_brake {
            (3.2 * acc_max).max(3.5)
        } else {
            (2.2 * acc_max).max(2.0)
        };
        let prev = self.last_cmd;
        vx = if execution_frozen { 0.0 } else { slew_asym(prev.vx, vx, acc_max * dt, brake_max * dt) };
        vy = if execution_frozen { 0.0 } else { slew_asym(prev.vy, vy, acc_max * dt, brake_max * dt) };
        wz = slew_asym(prev.wz, wz, w_acc_max * dt, (2.0 * w_acc_max).max(3.5) * dt);

        let lin = vx.hypot(vy);
        if lin > 1e-6 && lin < v_min {
            if execution_frozen || raw.vx.hypot(raw.vy) < v_min {
                (vx, vy) = (0.0, 0.0);
            } else {
                let mut scale = v_min / lin;
                if vy.abs() * scale > vy_max {
                    [vx, vy] = requested;
                    let speed = vx.hypot(vy);
                    scale = if speed >= v_min { v_min / speed } else { 0.0 };
                }
                vx *= scale;
                vy *= scale;
                // At a short control period the launch floor can undo the
                // entire braking step. Release it for a stationary reversal.
                if vx * requested[0] + vy * requested[1] < 0.0
                    && (vx - prev.vx).hypot(vy - prev.vy) < 1e-6
                {
                    (vx, vy) = (0.0, 0.0);
                }
            }
        }

        let cmd = LtNavTwist { vx, vy, wz };
        self.last_cmd = cmd;
        let entry = (cmd, dt);
        if (self.cmd_hist_len as usize) < self.cmd_hist.len() {
            self.cmd_hist[self.cmd_hist_len as usize] = entry;
            self.cmd_hist_len += 1;
        } else {
            self.cmd_hist.copy_within(1.., 0);
            self.cmd_hist[self.cmd_hist.len() - 1] = entry;
        }
        cmd
    }

    /// Reference pitch sine across the wheelbase `[s_center - cyl_off, s_center + cyl_off]`.
    fn wheelbase_slope_sin(
        &self,
        s_center: f64,
        start_s: f64,
        fallback_slope: f64,
        cyl_off: f64,
    ) -> f64 {
        if self.ref_is_flat || cyl_off <= 1e-4 {
            return fallback_slope;
        }
        let s_fwd = (s_center + cyl_off).min(self.ref_total_s);
        let d_fwd = (s_fwd - s_center).max(0.0);
        let z_fwd = self.sample_ref_at_s(s_fwd)[2];
        let s_back = s_center - cyl_off;
        let (d_back, z_back) = if s_back >= start_s {
            (cyl_off, self.sample_ref_at_s(s_back)[2])
        } else {
            let fwd_from_start = (s_center - start_s).max(0.0);
            let want_back = (start_s - s_back).min(self.ref_back_max_d);
            if want_back > 1e-4 {
                match self.sample_ref_back_z(want_back) {
                    Some(zb) => (fwd_from_start + want_back, zb),
                    None => (fwd_from_start, self.sample_ref_at_s(start_s)[2]),
                }
            } else {
                (fwd_from_start, self.sample_ref_at_s(start_s)[2])
            }
        };
        let span = d_fwd + d_back;
        if span > 1e-4 && z_fwd.is_finite() && z_back.is_finite() {
            let dz = z_fwd - z_back;
            if dz.abs() > 1e-4 {
                (dz / span.hypot(dz)).clamp(-0.65, 0.65)
            } else {
                0.0
            }
        } else {
            fallback_slope
        }
    }

    /// Probe `ref_local` ahead in exact 3D occupancy; if blocked, scan outward for a passable lane.
    #[allow(clippy::too_many_arguments)]
    fn find_bypass_lane(
        &mut self,
        pos: [f64; 3],
        start_s: f64,
        z_ref_offset: f64,
        start_cross: f64,
        cyl_off: f64,
        rect_corner_guard: Option<(f64, f64, f64, f64)>,
        esdf_exact_rect: bool,
        flat_plane: Option<EsdfFlatPlane<'_>>,
        flat_occ_plane: Option<FlatOccPlane<'_>>,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) -> (bool, f64) {
        if self.ref_total_s <= start_s + 0.35 {
            self.last_bypass_lat = 0.0;
            return (false, 0.0);
        }
        let occ_at = |s_val: f64, lat: f64, hint: &mut usize| -> i32 {
            let base = self.sample_ref_at_s(s_val);
            let (_, _, _, tc, ts, _, slope_sin, next_h) = self.project_local(base[0], base[1], *hint);
            *hint = next_h;
            let (px, py) = (base[0] - lat * ts, base[1] + lat * tc);
            if grid.has_surface_layers() && grid.grid.body_profile().is_some() {
                let decay = (1.0 - (s_val - start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                let z_probe = base[2] + z_ref_offset * decay;
                let yaw_probe = ts.atan2(tc);
                let ref_pitch = slope_sin.clamp(-0.78, 0.78).asin();
                return match grid.query_4wheel_support_pitched([px, py], yaw_probe, z_probe, ref_pitch) {
                    SupportQuery::Supported(sp) => grid.full_body_occupancy_3d(
                        [px, py, sp.base_z],
                        yaw_probe,
                        sp.pitch,
                        sp.roll,
                    ),
                    // Only tolerate unobserved far centerline probes; off-centerline bypass lanes
                    // must have observed ground support so detours never steer over a cliff.
                    SupportQuery::Unobserved if s_val > start_s + 0.65 && lat.abs() <= 0.10 => {
                        grid.full_body_occupancy_3d([px, py, z_probe], yaw_probe, ref_pitch, 0.0)
                    }
                    _ => 1,
                };
            }
            if esdf_exact_rect {
                if let Some((hl, hw, rmin, rshell)) = rect_corner_guard {
                    let xy_pad = (hl.hypot(hw) + rmin + 0.06) as f32;
                    if let Some(fp) = flat_plane {
                        let (rx, ry) = ((px - pos[0]) as f32, (py - pos[1]) as f32);
                        if fp.inside_safe_xy(rx, ry, xy_pad) {
                            let d = fp.twin_cylinder_local(rx, ry, (cyl_off * tc) as f32, (cyl_off * ts) as f32);
                            let hit = d < (hw + rmin) as f32
                                || (d <= rshell as f32
                                    && rollout::rect_corners_blocked_flat(fp, rx, ry, tc, ts, hl, hw, rmin as f32, d));
                            return i32::from(hit);
                        }
                    } else if esdf.inside_safe_xy([px, py, pos[2]], xy_pad as f64) {
                        let decay = (1.0 - (s_val - start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                        let p3 = [px, py, base[2] + z_ref_offset * decay];
                        let d = esdf.twin_cylinder_distance_pitched(p3, tc, ts, cyl_off, 0.0);
                        let hit = d < (hw + rmin) as f32
                            || (d <= rshell as f32
                                && rollout::rect_corners_blocked_3d(esdf, p3, tc, ts, 0.0, hl, hw, rmin as f32));
                        return i32::from(hit);
                    }
                }
            }
            if let Some(fp) = flat_occ_plane {
                fp.twin_cylinder_local((px - pos[0]) as f32, (py - pos[1]) as f32, (cyl_off * tc) as f32, (cyl_off * ts) as f32)
            } else {
                let decay = (1.0 - (s_val - start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                let eff_slope = self.wheelbase_slope_sin(s_val, start_s, slope_sin, cyl_off);
                let z_half = if eff_slope.abs() > 0.02 {
                    cyl_off * eff_slope.clamp(-0.65, 0.65)
                } else {
                    0.0
                };
                grid.cylinder_occupancy_pitched(
                    [px, py, base[2] + z_ref_offset * decay], ts.atan2(tc), tc, ts, z_half,
                )
            }
        };

        let mut hint = 0usize;
        let mut s_block = None;
        for &ds in &[0.45_f64, 0.85, 1.25, 1.65, 2.05] {
            let s_probe = start_s + ds;
            if s_probe > self.ref_total_s {
                break;
            }
            if occ_at(s_probe, 0.0, &mut hint) != 0 {
                s_block = Some(s_probe);
                break;
            }
        }
        let Some(sb) = s_block else {
            self.last_bypass_lat = 0.0;
            return (false, 0.0);
        };

        let s_back = (sb + 0.45).min(self.ref_total_s);
        let s_approach = (sb - 0.55).max(start_s);
        let step = if esdf_exact_rect || grid.has_surface_layers() {
            0.06_f64
        } else {
            0.12_f64
        };
        let scan_side = |sign: f64| -> Option<f64> {
            let (mut h_app, mut h_blk, mut h_bck) = (0usize, 0usize, 0usize);
            let (mut gap_lo, mut gap_hi, mut d) = (None, 0.0_f64, 0.0_f64);
            while d <= 2.60 + 1e-6 {
                let lat = start_cross + sign * d;
                if lat.abs() > 2.65 || (d > 0.05 && occ_at(s_approach, lat, &mut h_app) != 0) {
                    break;
                }
                if occ_at(sb, lat, &mut h_blk) == 0 && occ_at(s_back, lat, &mut h_bck) == 0 {
                    if gap_lo.is_none() {
                        gap_lo = Some(lat);
                    }
                    gap_hi = lat;
                } else if gap_lo.is_some() {
                    break;
                }
                d += step;
            }
            let lo = gap_lo?;
            Some(lo + sign * (0.5 * (gap_hi - lo).abs()).min(0.22))
        };

        let keep_prev = || -> Option<f64> {
            if self.last_bypass_lat.abs() <= 0.15 {
                return None;
            }
            let (mut hb, mut hbk) = (0usize, 0usize);
            if occ_at(sb, self.last_bypass_lat, &mut hb) == 0
                && occ_at(s_back, self.last_bypass_lat, &mut hbk) == 0
            {
                Some(self.last_bypass_lat)
            } else {
                None
            }
        };
        let chosen = match (scan_side(1.0), scan_side(-1.0)) {
            (Some(p), Some(n)) => {
                let dp = (p - start_cross).abs() - if self.detour_side > 0 { 0.45 } else { 0.0 };
                let dn = (n - start_cross).abs() - if self.detour_side < 0 { 0.45 } else { 0.0 };
                if dp <= dn { p } else { n }
            }
            (Some(p), None) => {
                if self.detour_side < 0 {
                    keep_prev().filter(|&prev| prev < 0.0).unwrap_or(p)
                } else {
                    p
                }
            }
            (None, Some(n)) => {
                if self.detour_side > 0 {
                    keep_prev().filter(|&prev| prev > 0.0).unwrap_or(n)
                } else {
                    n
                }
            }
            (None, None) => keep_prev().unwrap_or(0.0),
        };
        if chosen.abs() > 0.15 {
            self.last_bypass_lat = chosen;
        } else {
            self.last_bypass_lat = 0.0;
        }
        (true, chosen)
    }

    /// Keep cross-frame side commitment during reverse yield when a feasible same-side
    /// candidate remains within a small cost margin, preventing symmetric left/right flipping.
    #[allow(clippy::too_many_arguments)]
    fn prefer_committed_side(
        &self,
        range: std::ops::Range<usize>,
        ctx: &RolloutCtx<'_>,
        now_s: f64,
        has_preds: bool,
        relaxed_dyn: bool,
        threat_hits_pos: bool,
        closing_ahead_count: usize,
        closing_actor_lat_ref: f64,
        best: &mut EvalBest,
    ) {
        if threat_hits_pos
            || relaxed_dyn
            || closing_ahead_count > 1
            || self.detour_side == 0
            || !now_s.is_finite()
            || now_s >= self.detour_hold_until_s
        {
            return;
        }
        let Some(bk) = best.best_k else {
            return;
        };
        let held_f = self.detour_side as f64;
        // Never force the robot onto the same side an offset oncoming actor occupies.
        if closing_actor_lat_ref * held_f > 0.12 {
            return;
        }
        if self.lateral_bias[bk] * held_f > 0.05 {
            return;
        }
        let mut best_same: Option<(usize, f64)> = None;
        for k in range {
            if self.feasible[k] && self.lateral_bias[k] * held_f > 0.05 {
                let c = self.costs[k];
                if c <= best.min_cost + 5.0 && best_same.is_none_or(|(_, bc)| c < bc) {
                    best_same = Some((k, c));
                }
            }
        }
        if let Some((sk, _)) = best_same {
            // Always re-evaluate reverse candidates directly (seed_evals holds forward-pass cache).
            let ev = self.eval_exact(&self.candidates[sk], ctx, has_preds, relaxed_dyn);
            if ev.feasible {
                best.best_k = Some(sk);
                best.min_cost = ev.cost;
                best.best_eval = ev;
            }
        }
    }
}

#[inline]
fn slew_asym(prev: f64, target: f64, accel_step: f64, brake_step: f64) -> f64 {
    let braking = target.abs() < prev.abs() || (prev.abs() > 1e-6 && target * prev < 0.0);
    let max_step = if braking { brake_step } else { accel_step };
    prev + (target - prev).clamp(-max_step, max_step)
}

fn turn_clear_esdf(
    grid: &ScanGridView<'_>,
    esdf: &LocalEsdf3d,
    pos: [f64; 3],
    yaw: f64,
    target_yaw: f64,
    cyl_off: f64,
    min_esdf: f64,
) -> bool {
    if !grid.turn_clear(pos, yaw, target_yaw) {
        return false;
    }
    if !esdf.valid() || min_esdf <= 0.0 {
        return true;
    }
    let delta = normalize_angle(target_yaw - yaw);
    let steps = ((delta.abs() / 0.30).ceil() as i32).max(1);
    for i in 1..=steps {
        let a = if i == steps {
            target_yaw
        } else {
            yaw + delta * (i as f64) / (steps as f64)
        };
        let (sy, cy) = a.sin_cos();
        if (esdf.twin_cylinder_distance_pitched(pos, cy, sy, cyl_off, 0.0) as f64) < min_esdf {
            return false;
        }
    }
    true
}

#[inline]
fn normalize_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

fn closest_segment(pos: [f64; 3], pts: &[[f64; 3]], lo: usize, hi: usize) -> (usize, f64, f64) {
    let (mut best_seg, mut best_t, mut best_d2) = (lo, 0.0, f64::INFINITY);
    for i in lo..=hi {
        let (a, b) = (pts[i], pts[i + 1]);
        let (vx, vy, vz) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        let l2 = vx * vx + vy * vy + vz * vz;
        let t = if l2 > 1e-10 {
            (((pos[0] - a[0]) * vx + (pos[1] - a[1]) * vy + (pos[2] - a[2]) * vz) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (dx, dy, dz) = (pos[0] - (a[0] + t * vx), pos[1] - (a[1] + t * vy), pos[2] - (a[2] + t * vz));
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            (best_d2, best_seg, best_t) = (d2, i, t);
        }
    }
    (best_seg, best_t, best_d2)
}

/// ITAC ESS-adaptive temperature bisection within `[base_temp, max(1.80, base_temp)]`.
pub(super) fn solve_ess_temp(deltas: &[f64], base_temp: f64, target_ess: f64) -> f64 {
    if deltas.len() < 3 || !base_temp.is_finite() || base_temp <= 0.0 {
        return base_temp;
    }
    let ess_at = |temp: f64| -> f64 {
        let inv = 1.0 / temp;
        let (mut s1, mut s2) = (0.0_f64, 0.0_f64);
        for &d in deltas {
            let w = (-(d * inv).min(40.0)).exp();
            s1 += w;
            s2 += w * w;
        }
        if s2 > 1e-18 { (s1 * s1) / s2 } else { 1.0 }
    };
    if ess_at(base_temp) >= 0.80 * target_ess {
        return base_temp;
    }
    let (mut lo, mut hi) = (base_temp, 1.80_f64.max(base_temp));
    if hi - lo < 1e-4 {
        return base_temp;
    }
    for _ in 0..5 {
        let mid = (lo * hi).sqrt();
        if ess_at(mid) < target_ess { lo = mid; } else { hi = mid; }
    }
    (lo * hi).sqrt()
}
