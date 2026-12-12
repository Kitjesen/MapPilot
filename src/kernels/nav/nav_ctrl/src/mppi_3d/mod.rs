//! 3D Twin-Cylinder MPPI Local Controller (`Mppi3dController`).
//!
//! Architectural synthesis grounded in:
//! - Nav2 MPPI (`ros-navigation/navigation2`): warm-started shifted horizon,
//!   fixed pre-generated noise bank (`regenerate_noises = false`), exponential
//!   softmax weighting, 5-point Savitzky-Golay control filtering, `PreferForward`
//!   + `PathFollow` + `PathAlign` + `Twirling` + control-rate critics.
//! - Nav2 Regulated Pure Pursuit: continuous 3D ESDF proximity speed regulation.
//! - CMU `local_planner` / SE-MPPI: structured multi-modal deterministic seed
//!   rollouts (pure-pursuit, left/right arcs, S-dodges, strafe-centering,
//!   in-place turns) mixed with warm-start perturbations, plus detour-side
//!   commitment to prevent bi-modal oscillation around centered obstacles.
//!
//! Safety invariants:
//! - Every rollout step checks exact 3D twin-cylinder occupancy (`ScanGridView`)
//!   and 3D timed dynamic predictions (`LtScanPrediction`), plus continuous 3D
//!   `LocalEsdf3d` clearance at both front and rear cylinder centers.
//! - The final blended control sequence is re-verified in 3D before emission;
//!   if bi-modal averaging collides, the best collision-free rollout wins.
//! - Pure safe Rust (`#[forbid(unsafe_code)]`, `std`-only), zero heap
//!   allocations inside the rollout loop.

use std::f64::consts::PI;

use crate::control::LtNavTwist;
use lingtu_nav_local::esdf_3d::{EsdfFlatPlane, EsdfZSlice, LocalEsdf3d};
use crate::nav_gates::{
    ActuatorModel, CorridorDynamicFilter, GoalCheckOutcome, GoalChecker, ProgressChecker,
    DEFAULT_CORRIDOR_AHEAD_M, DEFAULT_HALF_WIDTH_M,
};
use lingtu_nav_geom::scan_grid::{FlatOccPlane, ScanGridView};

const HORIZON_STEPS: usize = 18;
mod rollout;
mod seeds;
#[cfg(test)]
mod tests;

use rollout::savitzky_golay_smooth;
use seeds::build_noise_bank;

const HORIZON_DT_S: f64 = 0.10; // 18 * 0.10 = 1.80 s lookahead
const K_FINE_NOISE: usize = 32;
const K_BROAD_NOISE: usize = 12;
const K_NOISE_TOTAL: usize = K_FINE_NOISE + K_BROAD_NOISE;
const K_ANNEAL_NOISE: usize = 12;
const K_CFREE_SEEDS: usize = 4;
const K_MAX_SEEDS: usize = 64;
const K_MAX_REV_SEEDS: usize = 26;
const K_MAX_TOTAL: usize =
    K_NOISE_TOTAL + K_MAX_SEEDS + K_MAX_REV_SEEDS + K_ANNEAL_NOISE + K_CFREE_SEEDS;
const MAX_FAST_PREDS: usize = 16;
const INFEASIBLE_COST: f64 = 1.0e18;
const REF_WINDOW_M: f64 = 3.6;
const REF_SAMPLE_STEP_M: f64 = 0.15;
const MAX_REF_SAMPLES: usize = 32;
const MAX_BACK_SAMPLES: usize = 11;
// cos(1.02 rad) threshold for misaligned forward-motion penalty without calling acos/normalize.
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
    /// Softmax inverse-temperature parameter (Nav2 MPPI temperature).
    pub temperature: f64,
    /// Enable DIAL-MPC / APC 2-stage coarse-to-fine annealed sampling in tight/cluttered scenes.
    pub dial_anneal_enabled: bool,
    /// Enable ESDF-guided C-Free medial-axis sampling (CFU-MPPI, ICRA 2026 arXiv:2510.16905).
    pub cfree_sampling_enabled: bool,
    /// Enable ITAC information-theoretic ESS-adaptive final softmax temperature (2025-2026).
    pub adaptive_ess_temp_enabled: bool,
    /// DR2-MPPI / DRA-MPPI tight-proximity tail-risk weight (`0.0` disables tail-risk term).
    pub cvar_risk_weight: f64,
    /// Enable FDC-MPPI (IROS 2026) online odometry disturbance-gain compensation in rollouts.
    pub disturbance_comp_enabled: bool,
    /// DUCCT-MPPI (arXiv:2605.28330) localization pose uncertainty standard deviation (m).
    /// `0.0` under healthy SLAM tracking; >0 during DEGRADED drift or low quality expands
    /// soft static/dynamic clearance tubes and scales speed conservatively.
    pub loc_uncertainty_m: f64,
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
    near_r: f64,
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
            min_z: 0.0,
            max_z: 0.0,
            hard_r: 0.0,
            hard_r_sq: 0.0,
            dyn_buf: 0.0,
            dyn_buf_sq: 0.0,
            near_r: 0.0,
            stop_r: 0.0,
            stop_r_sq: 0.0,
            tube_r: 0.0,
            tube_r_sq: 0.0,
            tube_cull_r_sq: 0.0,
            inv_tube_r: 0.0,
            inv_rlen: 0.0,
            broad_cull_sq: 0.0,
            broad_cull_early_sq: 0.0,
            rdx: 0.0,
            rdy: 0.0,
            inv_rlen_sq: 0.0,
            has_tube: false,
            init_sep_sq: f64::INFINITY,
            curr_xy: [0.0; 2],
            start_xy: [0.0; 2],
            mid_xy: [[0.0; 2]; HORIZON_STEPS],
            end_xy: [[0.0; 2]; HORIZON_STEPS],
        }
    }
}

#[derive(Clone, Copy)]
struct RolloutEval {
    feasible: bool,
    cost: f64,
    end_s: f64,
    end_goal_dist: f64,
    min_clearance_m: f64,
    lateral_bias: f64,
    escaped_margin: bool,
}

/// Tick-invariant rollout context passed by single reference (replaces 29 stack parameters).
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
    in_start_margin: bool,
    on_stair_now: bool,
    in_stair_regime: bool,
    ref_blocked_ahead: bool,
    bypass_lat: f64,
    reverse_yield: bool,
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
    grid: &'a ScanGridView<'a>,
    esdf: &'a LocalEsdf3d,
}

#[inline(always)]
fn finite_clamp(v: f64, lo: f64, hi: f64, fallback: f64) -> f64 {
    if v.is_finite() {
        v.clamp(lo, hi)
    } else {
        fallback.clamp(lo, hi)
    }
}

/// Deterministic 3D twin-cylinder MPPI local controller with pre-allocated scratch.
pub struct Mppi3dController {
    /// Warm-start control sequence `[vx, vy, wz]` over `HORIZON_STEPS`.
    u_seq: [[f64; 3]; HORIZON_STEPS],
    /// Pre-generated temporally-correlated Gaussian noise bank `[k][t][axis]`.
    noise_bank: Vec<[[f64; 3]; HORIZON_STEPS]>,
    /// Reusable candidate control buffer for all `K <= K_MAX_TOTAL` rollouts.
    candidates: Vec<[[f64; 3]; HORIZON_STEPS]>,
    costs: [f64; K_MAX_TOTAL],
    feasible: [bool; K_MAX_TOTAL],
    lateral_bias: [f64; K_MAX_TOTAL],
    /// Precomputed dynamic-obstacle positions over `HORIZON_STEPS` (filled once per tick).
    pred_cache: [PrecompPred; MAX_FAST_PREDS],
    pred_cache_len: usize,
    /// Extracted local 3D reference polyline around the robot.
    ref_local: [RefSample; MAX_REF_SAMPLES],
    ref_len: usize,
    ref_total_s: f64,
    ref_is_flat: bool,
    ref_is_straight: bool,
    /// Trailing 3D reference Z elevations up to 1.5 m behind `start_s` for stair retreat clamping.
    ref_back_z: [f64; MAX_BACK_SAMPLES],
    ref_back_len: usize,
    ref_back_max_d: f64,
    path_cursor: usize,
    /// Smoothed command from previous control tick (anchors step-0 rate penalty).
    last_cmd: LtNavTwist,
    /// Short 60 ms history of `(cmd, dt_s)` for tick-rate-independent delay feedforward.
    cmd_hist: [(LtNavTwist, f64); 6],
    cmd_hist_len: u8,
    last_step_s: Option<f64>,
    last_pos: Option<[f64; 3]>,
    last_yaw_error_rad: f64,
    aligning_heading: bool,
    align_turn_dir: i8,
    goal_checker: GoalChecker,
    progress_checker: ProgressChecker,
    /// Committed obstacle bypass side (`+1` left, `-1` right, `0` neutral).
    detour_side: i8,
    detour_hold_until_s: f64,
    consecutive_blocked: u32,
    /// FDC-MPPI (IROS 2026) online body-frame tracking gain `[gx, gy, gwz]` adapting rollouts
    /// to RL locomotion policy response, stair drag, payload, or floor slip.
    disturb_gain: [f64; 3],
    disturb_steady_s: [f64; 3],
    /// Lag-compensated disturbance residual RMS (`arXiv:2607.08942`) & additive lateral slip
    /// bias (`FDC-MPPI`, IROS 2026) folded directly into 3D rollout dynamics.
    disturb_rms: [f64; 3],
    disturb_bias_y: f64,
    disturb_bias_steady_s: f64,
    disturb_bias_sign: i8,
    /// Nominal lag-filtered velocity prediction for slip-vs-acceleration separation.
    nom_vel: [f64; 3],
}

impl Default for Mppi3dController {
    fn default() -> Self {
        Self::new()
    }
}

impl Mppi3dController {
    pub fn new() -> Self {
        let noise_bank = build_noise_bank();
        Self {
            u_seq: [[0.0; 3]; HORIZON_STEPS],
            noise_bank,
            candidates: vec![[[0.0; 3]; HORIZON_STEPS]; K_MAX_TOTAL],
            costs: [INFEASIBLE_COST; K_MAX_TOTAL],
            feasible: [false; K_MAX_TOTAL],
            lateral_bias: [0.0; K_MAX_TOTAL],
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
            path_cursor: 0,
            last_cmd: LtNavTwist::default(),
            cmd_hist: [(LtNavTwist::default(), 0.0); 6],
            cmd_hist_len: 0,
            last_step_s: None,
            last_pos: None,
            last_yaw_error_rad: 0.0,
            aligning_heading: false,
            align_turn_dir: 0,
            goal_checker: GoalChecker::default(),
            progress_checker: ProgressChecker::default(),
            detour_side: 0,
            detour_hold_until_s: -1.0,
            consecutive_blocked: 0,
            disturb_gain: [1.0, 1.0, 1.0],
            disturb_steady_s: [0.0; 3],
            disturb_rms: [0.0; 3],
            disturb_bias_y: 0.0,
            disturb_bias_steady_s: 0.0,
            disturb_bias_sign: 0,
            nom_vel: [0.0; 3],
        }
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
        self.path_cursor = 0;
        self.last_cmd = LtNavTwist::default();
        self.cmd_hist = [(LtNavTwist::default(), 0.0); 6];
        self.cmd_hist_len = 0;
        self.last_step_s = None;
        self.last_pos = None;
        self.last_yaw_error_rad = 0.0;
        self.aligning_heading = false;
        self.align_turn_dir = 0;
        self.goal_checker.reset();
        self.progress_checker.reset();
        self.detour_side = 0;
        self.detour_hold_until_s = -1.0;
        self.consecutive_blocked = 0;
        self.disturb_gain = [1.0, 1.0, 1.0];
        self.disturb_steady_s = [0.0; 3];
        self.disturb_rms = [0.0; 3];
        self.disturb_bias_y = 0.0;
        self.disturb_bias_steady_s = 0.0;
        self.disturb_bias_sign = 0;
        self.nom_vel = [0.0; 3];
    }

    pub fn reset_shaper(&mut self) {
        self.last_cmd = LtNavTwist::default();
        self.cmd_hist = [(LtNavTwist::default(), 0.0); 6];
        self.cmd_hist_len = 0;
    }

    /// Clear path-indexed state when a replanned global route arrives while keeping actuator continuity.
    pub fn on_new_path(&mut self) {
        self.path_cursor = 0;
        self.align_turn_dir = 0;
        self.goal_checker.on_new_path();
        self.progress_checker.on_new_path();
        self.detour_side = 0;
        self.detour_hold_until_s = -1.0;
        self.consecutive_blocked = 0;
    }

    #[inline]
    pub fn last_yaw_error_rad(&self) -> f64 {
        self.last_yaw_error_rad
    }

    #[inline]
    pub fn consecutive_blocked(&self) -> u32 {
        self.consecutive_blocked
    }

    #[inline]
    pub fn detour_side(&self) -> i8 {
        self.detour_side
    }

    #[inline]
    pub fn disturbance_gain(&self) -> [f64; 3] {
        self.disturb_gain
    }

    #[inline]
    pub fn disturbance_rms(&self) -> [f64; 3] {
        self.disturb_rms
    }

    #[inline]
    pub fn disturbance_bias_y(&self) -> f64 {
        self.disturb_bias_y
    }

    /// Compute the active local Z elevation bounds `[z_min, z_max]` for lazy Z-band ESDF updates.
    /// On flat floors this returns `(pos[2], pos[2])` (only 2 ESDF layers solved); on stairs/ramps
    /// it spans the reachable local path elevation plus twin-cylinder pitch padding.
    pub fn local_z_bounds(
        pos: [f64; 3],
        reference_path: &[[f64; 3]],
        cylinder_offset_m: f64,
    ) -> (f64, f64) {
        if !pos[2].is_finite() {
            return (f64::NEG_INFINITY, f64::INFINITY);
        }
        let mut z_lo = pos[2];
        let mut z_hi = pos[2];
        for p in reference_path {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                continue;
            }
            let dx = p[0] - pos[0];
            let dy = p[1] - pos[1];
            if dx * dx + dy * dy <= 4.5 * 4.5 && (p[2] - pos[2]).abs() <= 1.55 {
                z_lo = z_lo.min(p[2]);
                z_hi = z_hi.max(p[2]);
            }
        }
        if z_hi - z_lo > 0.02 {
            let pitch_pad = cylinder_offset_m.max(0.0) * 0.65 + 0.05;
            (z_lo - pitch_pad, z_hi + pitch_pad)
        } else {
            (z_lo, z_hi)
        }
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

        // Detect large localization relocalization jumps and clear stale warm-start/detour bias
        // while keeping actuator `last_cmd` smooth.
        if let Some(prev_p) = self.last_pos {
            let jx = pos[0] - prev_p[0];
            let jy = pos[1] - prev_p[1];
            let jz = (pos[2] - prev_p[2]).abs();
            if jx * jx + jy * jy > 0.50 * 0.50 || jz > 0.35 {
                self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                self.detour_side = 0;
                self.detour_hold_until_s = -1.0;
                self.align_turn_dir = 0;
                self.cmd_hist_len = 0;
                self.disturb_gain = [1.0, 1.0, 1.0];
                self.disturb_steady_s = [0.0; 3];
                self.disturb_rms = [0.0; 3];
                self.disturb_bias_y = 0.0;
                self.disturb_bias_steady_s = 0.0;
                self.disturb_bias_sign = 0;
                self.nom_vel = [0.0; 3];
            }
        }
        self.last_pos = Some(pos);

        let loc_u = finite_clamp(cfg.loc_uncertainty_m, 0.0, 0.25, 0.0);
        let cfg_v_max = finite_clamp(cfg.max_speed_mps, 0.10, 2.5, 0.8);
        // DUCCT-MPPI (arXiv:2605.28330): preserve braking safety margin under degraded SLAM pose
        // uncertainty without changing speed when `loc_u == 0.0`.
        let v_max = if loc_u > 1e-4 {
            (cfg_v_max / (1.0 + 2.8 * loc_u)).max(0.25_f64.min(cfg_v_max))
        } else {
            cfg_v_max
        };
        let vy_max = finite_clamp(cfg.max_lateral_mps, 0.0, 0.50, 0.28).min(0.45 * v_max);
        let w_max = finite_clamp(cfg.max_yaw_rate_rad_s, 0.20, 2.5, 1.2);
        let v_min = finite_clamp(cfg.min_speed_mps, 0.02, v_max, 0.05);
        let acc_max = finite_clamp(cfg.max_accel_mps2, 0.25, 4.0, 1.2);
        let w_acc_max = finite_clamp(cfg.max_yaw_accel_rad_s2, 0.5, 6.0, 2.0);
        let acc_rad = finite_clamp(cfg.acceptance_radius_m, 0.05, 5.0, 0.25);
        let h_tol = finite_clamp(cfg.height_tolerance_m, 0.10, 5.0, 0.75);
        let esdf_margin = finite_clamp(cfg.esdf_margin_m, 0.10, 1.5, 0.36);
        let temp = finite_clamp(cfg.temperature, 0.05, 5.0, 0.45);

        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);

        // 1. Terminal goal arrival and optional terminal yaw alignment via shared GoalChecker.
        match self.goal_checker.check(
            pos,
            yaw,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acc_rad,
            h_tol,
            w_max,
            cfg.actuator,
            Some(grid),
        ) {
            GoalCheckOutcome::NotReached => {}
            GoalCheckOutcome::Reached => {
                self.reset();
                return Mppi3dStepOutcome::Reached;
            }
            GoalCheckOutcome::AlignYaw {
                raw_wz,
                yaw_err,
                blocked_reason,
            } => {
                self.last_yaw_error_rad = yaw_err;
                if let Some(reason) = blocked_reason {
                    self.reset_shaper();
                    self.consecutive_blocked += 1;
                    return Mppi3dStepOutcome::Blocked(reason);
                }
                let cmd = self.shape_command(
                    LtNavTwist {
                        vx: 0.0,
                        vy: 0.0,
                        wz: raw_wz,
                    },
                    dt_ctrl,
                    0.0,
                    v_max,
                    vy_max,
                    w_max,
                    v_min,
                    acc_max,
                    w_acc_max,
                    true,
                );
                self.consecutive_blocked = 0;
                return Mppi3dStepOutcome::Command {
                    twist: cmd,
                    progress: 0.99,
                    execution_frozen: true,
                    yaw_error_rad: yaw_err,
                    min_clearance_m: (esdf.twin_cylinder_distance_m(
                        pos,
                        yaw,
                        grid.grid.cylinder_offset(),
                    ) as f64
                        - grid.grid.cylinder_radius())
                    .max(0.0),
                    local_path: vec![pos, goal_xyz],
                    margin_escaping: false,
                };
            }
        }

        // 2. Build local 3D reference sub-polyline from global path (or direct goal segment).
        let (start_s, progress) = self.extract_local_reference(pos, reference_path, goal_xyz);
        let has_corridor_preds = if !grid.grid.predictions().is_empty() {
            let mut ref_pts = [[0.0; 3]; MAX_REF_SAMPLES];
            for (dst, src) in ref_pts[..self.ref_len]
                .iter_mut()
                .zip(&self.ref_local[..self.ref_len])
            {
                *dst = src.pos;
            }
            CorridorDynamicFilter::count_blocking_predictions(
                pos,
                yaw,
                &ref_pts[..self.ref_len],
                grid.grid.predictions(),
                DEFAULT_CORRIDOR_AHEAD_M,
                DEFAULT_HALF_WIDTH_M,
            ) > 0
        } else {
            false
        };
        let mut near_stair_slope = 0.0_f64;
        let mut approach_stair_slope = 0.0_f64;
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
        // Only suppress heading turnaround / allow stair-retreat when actually on a sloped
        // segment or within 0.55 m of entry; keep 1.5 m lookahead for approach speed cap.
        // Track exact current footing slope separately so backing off the bottom step onto a
        // wide flat landing immediately unlocks lateral bay pullout.
        let on_stair_now = !self.ref_is_flat && near_stair_slope >= 0.14;
        let on_stair_footing = !self.ref_is_flat
            && self.ref_len > 0
            && self.ref_local[0].slope_sin.abs() >= 0.14;
        let in_stair_regime = on_stair_now || (!self.ref_is_flat && approach_stair_slope >= 0.22);
        let v_max = if in_stair_regime { v_max.min(0.50) } else { v_max };
        let vy_max = if in_stair_regime { vy_max.min(0.22) } else { vy_max };
        let w_max = if in_stair_regime { w_max.min(0.85) } else { w_max };
        let lookahead_pt = self.sample_ref_at_s(start_s + 0.45_f64.min(d_goal_xy.max(0.15)));
        let heading_to_ref = (lookahead_pt[1] - pos[1]).atan2(lookahead_pt[0] - pos[0]);
        let start_yaw_err = normalize_angle(heading_to_ref - yaw);
        self.last_yaw_error_rad = start_yaw_err;

        // Hysteresis for large initial heading alignment (prevents wide corner swing).
        // Do not latch in-place alignment while actively dodging corridor dynamic obstacles.
        let enter_rad = finite_clamp(cfg.heading_align_enter_rad, 0.45, 1.45, 0.90);
        let exit_rad = finite_clamp(cfg.heading_align_exit_rad, 0.15, enter_rad * 0.85, 0.35);
        let has_live_preds = !grid.grid.predictions().is_empty();
        let align_enter_thr = if on_stair_now {
            1.35
        } else {
            (enter_rad + 0.15).min(1.25)
        };
        if self.aligning_heading {
            if start_yaw_err.abs() <= exit_rad || (has_corridor_preds && start_yaw_err.abs() < 1.75) {
                self.aligning_heading = false;
                self.align_turn_dir = 0;
            } else if self.align_turn_dir != 0
                && start_yaw_err.abs() < 1.4
                && start_yaw_err * (self.align_turn_dir as f64) < 0.0
            {
                self.align_turn_dir = if start_yaw_err >= 0.0 { 1 } else { -1 };
            }
        } else if !has_corridor_preds
            && start_yaw_err.abs() > align_enter_thr
            && d_goal_xy > acc_rad * 1.4
        {
            self.aligning_heading = true;
            // Latch turn direction on entry (preferring active spin near +/-PI) to prevent +/-PI flip-flop.
            self.align_turn_dir = if start_yaw_err.abs() > PI - 0.35 && self.last_cmd.wz.abs() > 0.08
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
        // 3. Check starting 3D clearance & whether monotonic-ESDF margin departure is active.
        let cyl_rad = grid.grid.cylinder_radius().max(0.10);
        let cyl_off = grid.grid.cylinder_offset().max(0.0);
        let (start_sy, start_cy) = yaw.sin_cos();
        let (_, _, start_cross, start_tan_cos, start_tan_sin, start_z_ref, start_slope_sin, _) =
            self.project_local(pos[0], pos[1], 0);
        // Anchor near-field 3D rollout Z to actual pose elevation so static MLS-vs-odom Z
        // quantization offsets cannot levitate rollouts over low rock ledges at t=0.
        let z_ref_offset = if start_z_ref.is_finite() {
            (pos[2] - start_z_ref).clamp(-0.30, 0.30)
        } else {
            0.0
        };
        let start_z_half = if start_slope_sin.abs() > 0.02 {
            let cos_align = start_cy * start_tan_cos + start_sy * start_tan_sin;
            cyl_off * (start_slope_sin * cos_align).clamp(-0.65, 0.65)
        } else {
            0.0
        };
        let start_occ = grid.cylinder_occupancy_pitched(pos, yaw, start_cy, start_sy, start_z_half);
        let start_esdf =
            esdf.twin_cylinder_distance_pitched(pos, start_cy, start_sy, cyl_off, start_z_half)
                as f64;
        let in_start_margin = start_occ != 0;
        let departure_floor = if in_start_margin {
            // Never permit motion deeper into a real physical obstacle; 0.04 m slack absorbs
            // 0.10 m ESDF trilinear quantization on grazing wall margins.
            if grid.grid.no_go_pose(pos, yaw, 0.0) || start_esdf < cyl_rad * 0.50 {
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("start_in_collision");
            }
            (start_esdf - 0.04).max(cyl_rad * 0.50)
        } else {
            0.0
        };

        // Hysteresis for large initial heading alignment (prevents wide corner swing).
        // Do not latch in-place alignment while actively dodging dynamic obstacles, where
        // 4. Compute in-flight command-delay feedforward (exact 60 ms ZOH over `cmd_hist`) +
        //    precompute dynamic-obstacle trajectory positions and flat-floor slices once per tick.
        let init_exec_u = if measured_vel.vx.is_finite()
            && measured_vel.vy.is_finite()
            && measured_vel.wz.is_finite()
        {
            [measured_vel.vx, measured_vel.vy, measured_vel.wz]
        } else {
            [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz]
        };
        let (inflight_u, delay_frac) = if has_live_preds {
            self.inflight_feedforward(init_exec_u)
        } else {
            (init_exec_u, 0.0)
        };
        let (disturb_gain, disturb_bias_y) = if cfg.disturbance_comp_enabled {
            let g = self.update_disturbance_gain(
                measured_vel,
                dt_ctrl,
                cfg.actuator,
                in_stair_regime,
            );
            let by = if in_stair_regime { 0.0 } else { self.disturb_bias_y };
            (g, by)
        } else {
            ([1.0, 1.0, 1.0], 0.0)
        };

        let max_step_disp = (v_max.max(init_exec_u[0].abs()).max(inflight_u[0].abs())
            + v_max.max(init_exec_u[1].abs()))
            * HORIZON_DT_S
            + 0.05;
        self.prepare_pred_cache(
            grid,
            pos,
            start_cy,
            start_sy,
            cyl_off,
            max_step_disp,
            loc_u,
        );
        let flat_plane = if self.ref_is_flat {
            esdf.flat_plane(pos)
        } else {
            None
        };
        let flat_z_slice = if self.ref_is_flat && flat_plane.is_none() && esdf.valid() {
            Some(esdf.z_slice(pos[2]))
        } else {
            None
        };
        let flat_occ_plane = if self.ref_is_flat {
            grid.flat_occ_plane(pos)
        } else {
            None
        };
        let flat_occ_z = if self.ref_is_flat {
            grid.flat_occ_z_plane(pos[2])
        } else {
            None
        };
        // OA-MPPI (arXiv:2609.28709) pure-LiDAR 3D line-of-sight blind-corner visibility cap:
        // when the reference path bends sharply (> 63 deg) behind an occluding solid wall so
        // upcoming path points lie inside the LiDAR shadow cone, cap forward speed to the
        // physical stopping envelope of the occlusion boundary. Open corridors pay zero slowdown.
        let v_max = if cfg.dial_anneal_enabled
            && !in_stair_regime
            && self.pred_cache_len == 0
            && esdf.valid()
        {
            v_max.min(self.blind_corner_vis_speed(
                pos,
                start_s,
                cyl_rad,
                cyl_off,
                acc_max,
                v_max,
                flat_plane,
                esdf,
            ))
        } else {
            v_max
        };

        let goal_yaw_sc = goal_yaw.filter(|g| g.is_finite()).map(|g| g.sin_cos());

        // Target point along reference path at horizon reach.
        let horizon_reach = (v_max * (HORIZON_STEPS as f64) * HORIZON_DT_S).clamp(1.2, REF_WINDOW_M);
        let target_s = (start_s + horizon_reach).min(self.ref_total_s);
        let target_pt = self.sample_ref_at_s(target_s);

        let has_preds = self.pred_cache_len > 0;
        // Measure centerline ESDF once here so both dynamic homotopy switching, tight-corridor
        // shoulder seeds, and reverse-yield choke checks share the same 3D wall distance.
        let ref_here_pt = if self.ref_len > 0 {
            self.sample_ref_at_s(start_s)
        } else {
            pos
        };
        let ref_here_esdf = if has_preds && self.ref_len > 0 {
            esdf.distance_m(ref_here_pt) as f64
        } else {
            start_esdf
        };

        // Clear detour-side commitment once hold expires and robot returns to centerline, OR
        // immediately when the nearest closing oncoming actor now occupies the previously latched
        // passing side (consecutive opposing pedestrians in a narrow corridor).
        if self.detour_side != 0 && now_s >= self.detour_hold_until_s && start_cross.abs() < 0.10 {
            self.detour_side = 0;
        }
        if self.detour_side != 0 && has_preds {
            let side_f = self.detour_side as f64;
            let mut nearest_same = f64::INFINITY;
            let mut nearest_opp = f64::INFINITY;
            for p in &self.pred_cache[..self.pred_cache_len] {
                let dx = p.end_xy[0][0] - pos[0];
                let dy = p.end_xy[0][1] - pos[1];
                let fwd = dx * start_tan_cos + dy * start_tan_sin;
                if !(-0.10..=3.40).contains(&fwd) {
                    continue;
                }
                let vx_p = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
                let vy_p = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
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

        // 5. Two-phase candidate generation & specialized 3D evaluation with lossless branch-and-bound:
        //    - Evaluate 12 core cruise seeds first to establish a tight `min_cost` and detect clutter.
        //    - In tight/cluttered/dynamic scenes, evaluate the remaining 24 emergency/yield seeds
        //      BEFORE noise so all 44 noise rollouts prune immediately against the tightest `min_cost`.
        //    - In open cruise, skip emergency seeds + broad noise and evaluate only 32 fine perturbations.
        // Exact 3D probe along `ref_local` ahead: when a static obstacle obstructs the centerline
        // itself (e.g. wide asymmetric overhang or blind pillar), scan outward inside the corridor
        // walls to locate the nearest 3D-passable lateral opening (`bypass_lat`).
        let (ref_blocked_ahead, bypass_lat) = if !in_stair_regime {
            self.find_bypass_lane(
                pos,
                start_s,
                z_ref_offset,
                start_cross,
                cyl_off,
                flat_occ_plane,
                grid,
            )
        } else {
            (false, 0.0)
        };
        let target_pt = if bypass_lat.abs() > 1e-3 {
            let base = self.sample_ref_at_s(target_s);
            let (_, _, _, tc, ts, _, _, _) = self.project_local(base[0], base[1], 0);
            [base[0] - bypass_lat * ts, base[1] + bypass_lat * tc, base[2]]
        } else {
            target_pt
        };
        let esdf_res_m = esdf.resolution_m() as f64;
        // DUCCT-MPPI (arXiv:2605.28330): expand soft static ESDF margins by localization pose
        // uncertainty (zero change when `loc_u == 0.0`).
        let base_esdf_margin = if has_preds {
            esdf_margin.min(0.20)
        } else {
            esdf_margin
        };
        let eff_esdf_margin = (base_esdf_margin + 1.2 * loc_u).min(1.5);
        let crit_margin = (if has_preds { 0.05 } else { 0.10 } + 0.75 * loc_u).min(eff_esdf_margin);
        let mut ctx = RolloutCtx {
            start_pos: pos,
            start_yaw: yaw,
            start_cy,
            start_sy,
            init_exec_u,
            inflight_u,
            delay_frac,
            start_s,
            z_ref_offset,
            target_s,
            target_pt,
            goal_xyz,
            goal_yaw_sc,
            align_terminal_yaw,
            v_max,
            vy_max,
            acc_rad,
            cyl_rad,
            cyl_off,
            in_start_margin,
            on_stair_now,
            in_stair_regime,
            ref_blocked_ahead,
            bypass_lat,
            reverse_yield: false,
            start_esdf,
            departure_floor,
            esdf_valid: esdf.valid(),
            esdf_safe_shell: cyl_rad + 0.75 * esdf_res_m + grid.grid.resolution() + 0.02,
            esdf_hard_reject: (cyl_rad - esdf_res_m - 0.02).max(0.05),
            eff_esdf_margin,
            inv_margin: 1.0 / eff_esdf_margin.max(0.10),
            crit_margin,
            inv_crit: 1.0 / crit_margin,
            esdf_soft_scale: 1.0,
            cvar_w: if in_start_margin || ref_blocked_ahead || has_preds {
                0.0
            } else {
                finite_clamp(cfg.cvar_risk_weight, 0.0, 2.0, 0.0)
            },
            wasserstein_eps: 0.15 + if in_stair_regime { 0.25 } else { 0.0 },
            cross_w: if in_stair_regime {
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
                + vy_max * cfg.actuator.vy_gain.clamp(0.0, 2.0).max(1.0))
                * HORIZON_DT_S,
            flat_plane,
            flat_z_slice,
            flat_occ_plane,
            flat_occ_z,
            actuator: cfg.actuator,
            disturb_gain,
            disturb_bias_y,
            grid,
            esdf,
        };
        let flat_fast = flat_plane.is_some() && flat_occ_plane.is_some();

        let core_k = self.build_core_seeds(
            pos, start_cy, start_sy, start_s, d_goal_xy, v_max, vy_max, w_max,
        );
        let mut min_cost = INFEASIBLE_COST;
        let mut best_k: Option<usize> = None;
        let mut feasible_count = 0usize;
        let mut best_eval = RolloutEval {
            feasible: false,
            cost: INFEASIBLE_COST,
            end_s: start_s,
            end_goal_dist: d_goal_xy,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        };
        let init_eff_temp = if has_preds { (temp * 0.55).max(0.12) } else { temp };
        let prune_margin = 14.0 * init_eff_temp + 0.5;

        self.eval_range(
            0..core_k,
            &ctx,
            flat_fast,
            has_preds,
            false,
            prune_margin,
            &mut min_cost,
            &mut best_k,
            &mut feasible_count,
            &mut best_eval,
        );

        let cp_pad = if grid.conformal_pad_m.is_finite() {
            grid.conformal_pad_m.clamp(0.0, 0.30)
        } else {
            0.0
        };

        let need_phase2 = has_preds
            || ref_blocked_ahead
            || in_start_margin
            || self.aligning_heading
            || best_k.is_none()
            || best_eval.min_clearance_m < eff_esdf_margin * 0.75
            || (best_eval.end_s - start_s) < 0.65 * horizon_reach.min(self.ref_total_s - start_s);
        let mut total_k = core_k;
        if need_phase2 {
            let after_extra = self.append_extra_seeds(
                total_k,
                pos,
                start_cy,
                start_sy,
                init_exec_u,
                start_cross,
                start_tan_cos,
                start_tan_sin,
                v_max,
                vy_max,
                w_max,
                on_stair_now,
                bypass_lat,
                start_esdf,
                ref_here_esdf,
                cyl_rad,
                cp_pad,
                loc_u,
            );
            self.eval_range(
                total_k..after_extra,
                &ctx,
                flat_fast,
                has_preds,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            // ESDF-guided C-Free medial-axis seeds (CFU-MPPI, ICRA 2026 arXiv:2510.16905):
            // in tight/obstructed static passages, project trajectory guides onto the local 3D
            // ESDF clearance ridge so Stage-1/Stage-2 sampling concentrates inside narrow C-free
            // gaps rather than wasting perturbations against walls.
            let mut seed_end = after_extra;
            let need_cfree = cfg.cfree_sampling_enabled
                && !has_preds
                && !in_stair_regime
                && !self.aligning_heading
                && esdf.valid()
                && (ref_blocked_ahead
                    || best_k.is_none()
                    || best_eval.min_clearance_m < eff_esdf_margin * 0.75
                    || (best_eval.end_s - start_s)
                        < 0.72 * horizon_reach.min(self.ref_total_s - start_s));
            if need_cfree {
                let (after_cfree, max_ridge_clr) = self.append_cfree_ridge_seeds(
                    seed_end,
                    pos,
                    start_cy,
                    start_sy,
                    start_s,
                    z_ref_offset,
                    cyl_rad,
                    cyl_off,
                    v_max,
                    vy_max,
                    w_max,
                    flat_plane,
                    flat_occ_plane,
                    grid,
                    esdf,
                );
                if let Some(ridge_clr) = max_ridge_clr {
                    if ridge_clr < 0.085 {
                        ctx.esdf_soft_scale = (ridge_clr / 0.085).clamp(0.18, 1.0);
                        if ctx.esdf_soft_scale < 0.70 {
                            ctx.cvar_w = 0.0;
                        }
                        min_cost = INFEASIBLE_COST;
                        best_k = None;
                        feasible_count = 0;
                        self.eval_range(
                            0..seed_end,
                            &ctx,
                            flat_fast,
                            false,
                            false,
                            prune_margin,
                            &mut min_cost,
                            &mut best_k,
                            &mut feasible_count,
                            &mut best_eval,
                        );
                    }
                }
                if after_cfree > seed_end {
                    self.eval_range(
                        seed_end..after_cfree,
                        &ctx,
                        flat_fast,
                        false,
                        false,
                        prune_margin,
                        &mut min_cost,
                        &mut best_k,
                        &mut feasible_count,
                        &mut best_eval,
                    );
                    seed_end = after_cfree;
                }
            }
            // Center noise on the winning static homotopy when warm-start Seed 0 is
            // infeasible or clearly outperformed; keep dynamic tracking centered on `u_seq`
            // so single-frame tracker jitter never collapses dodge continuity onto a stop seed.
            let noise_center = match best_k {
                Some(bk)
                    if !has_preds
                        && bk != 0
                        && (!self.feasible[0] || self.costs[0] > min_cost + 3.0) =>
                {
                    self.candidates[bk]
                }
                _ => self.u_seq,
            };
            let after_noise = if cfg.dial_anneal_enabled && !has_preds && !in_stair_regime {
                self.append_dial_stage1_noise(seed_end, &noise_center, v_max, vy_max, w_max)
            } else {
                self.append_noise_candidates(
                    seed_end,
                    K_NOISE_TOTAL,
                    &noise_center,
                    v_max,
                    vy_max,
                    w_max,
                )
            };
            // BR-MPPI barrier-rate projection runs only on a bounded fine subset during lateral
            // corridor/clutter traversal (`!ref_blocked_ahead`); frontal dead-end blockades stay
            // unprojected so A* detour replanning triggers cleanly without wall-skimming stalls.
            if cfg.dial_anneal_enabled
                && flat_fast
                && !has_preds
                && !in_start_margin
                && !ref_blocked_ahead
                && best_eval.min_clearance_m < eff_esdf_margin
            {
                self.eval_range_cbf(
                    seed_end..after_noise,
                    8,
                    &ctx,
                    prune_margin,
                    &mut min_cost,
                    &mut best_k,
                    &mut feasible_count,
                    &mut best_eval,
                );
            } else {
                self.eval_range(
                    seed_end..after_noise,
                    &ctx,
                    flat_fast,
                    has_preds,
                    false,
                    prune_margin,
                    &mut min_cost,
                    &mut best_k,
                    &mut feasible_count,
                    &mut best_eval,
                );
            }
            total_k = after_noise;
        } else {
            let noise_center = self.u_seq;
            let after_noise = self.append_noise_candidates(
                total_k,
                K_FINE_NOISE,
                &noise_center,
                v_max,
                vy_max,
                w_max,
            );
            self.eval_range(
                total_k..after_noise,
                &ctx,
                flat_fast,
                has_preds,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            total_k = after_noise;
        }

        // Backing away from stairs onto a flat landing uses normal `cfg_v_max` (not the forward
        // stair-approach speed cap) so bay-pullout arcs can clear oncoming actors cleanly,
        // while still respecting low task speed caps (< 0.35 m/s).
        let v_rev_max = if on_stair_footing {
            v_max.clamp(0.45_f64.min(v_max), 0.56_f64.min(v_max))
        } else {
            (0.85 * cfg_v_max).clamp(0.35_f64.min(cfg_v_max), 0.72_f64.min(cfg_v_max))
        };
        let mut relaxed_dyn = false;
        let mut reverse_yielding = false;
        // Measure bottleneck width along the reference centerline ahead of `start_s`
        // (never along robot body yaw, which points at side walls during lateral dodges).
        let ref_ahead_esdf = if has_preds && self.ref_total_s > start_s + 0.25 {
            let d1 = esdf.distance_m(self.sample_ref_at_s((start_s + 0.65).min(self.ref_total_s)))
                as f64;
            let d2 = esdf.distance_m(self.sample_ref_at_s((start_s + 1.15).min(self.ref_total_s)))
                as f64;
            d1.min(d2)
        } else {
            ref_here_esdf
        };
        let narrow_bottleneck = start_esdf < cyl_rad + 0.38 && start_cross.abs() < 0.18;
        let aligned_with_choke = (start_cy * start_tan_cos + start_sy * start_tan_sin) > 0.65;
        let tight_lane_here = ref_here_esdf < cyl_rad + 0.65;
        let tight_lane_ahead =
            aligned_with_choke && start_cross.abs() < 0.55 && ref_ahead_esdf < cyl_rad + 0.65;
        let corridor_half_w = ref_here_esdf.min(ref_ahead_esdf);
        // Check if any tracked dynamic actor is closing in ahead inside a choke or geometrically
        // sealing a tight 1.4-1.9 m lane (wider side clearance `< hard_r + 0.12`).
        let mut actor_closing_ahead = false;
        let mut actor_seals_tight_lane = false;
        let max_yield_fwd = if on_stair_footing || (on_stair_now && tight_lane_here) {
            3.6
        } else {
            2.8
        };
        if has_preds {
            for p in &self.pred_cache[..self.pred_cache_len] {
                let dx = p.end_xy[0][0] - pos[0];
                let dy = p.end_xy[0][1] - pos[1];
                let fwd = dx * start_tan_cos + dy * start_tan_sin;
                let lat = -dx * start_tan_sin + dy * start_tan_cos;
                let vx_p = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
                let vy_p = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
                let closing = dx * vx_p + dy * vy_p < -0.10;
                if fwd > -0.15 && fwd < max_yield_fwd && lat.abs() < 0.65 && closing {
                    actor_closing_ahead = true;
                    if tight_lane_here || tight_lane_ahead {
                        let lat_ref = -(p.end_xy[0][0] - ref_here_pt[0]) * start_tan_sin
                            + (p.end_xy[0][1] - ref_here_pt[1]) * start_tan_cos;
                        let max_pass_sep = (corridor_half_w - cyl_rad) + lat_ref.abs();
                        if max_pass_sep < p.hard_r + 0.12 {
                            actor_seals_tight_lane = true;
                        }
                    }
                }
            }
        }
        let in_choke = narrow_bottleneck
            || (aligned_with_choke
                && start_cross.abs() < 0.55
                && ref_ahead_esdf < cyl_rad + 0.38)
            || actor_seals_tight_lane;
        let sealed_here = narrow_bottleneck || (actor_seals_tight_lane && tight_lane_here);
        let forward_stalled_in_choke = match best_k {
            None => true,
            Some(_) => {
                // On a sealed narrow staircase against a closing descending actor, never climb
                // deeper into the trap (quadruped stair backup is slower than walking descent).
                if on_stair_footing && sealed_here && actor_seals_tight_lane {
                    true
                } else {
                    // Keep reverse-yield active until clear of the oncoming centerline (`>= 0.50 m`)
                    // or forward progress resumes once the actor has passed.
                    let stall_s = if sealed_here && actor_seals_tight_lane {
                        0.85
                    } else {
                        0.45
                    };
                    (best_eval.end_s - start_s) < stall_s
                        && (sealed_here || best_eval.lateral_bias.abs() < 0.50)
                }
            }
        };

        // Narrow-bottleneck controlled reverse-yield: ONLY when inside or blocking the mouth of
        // an impassable choke against a closing dynamic actor. Every reverse candidate is still
        // strictly checked against 3D static voxels behind the robot.
        if has_preds
            && in_choke
            && (best_k.is_none() || (forward_stalled_in_choke && actor_closing_ahead))
        {
            let saved_best_seq = best_k.map(|k| self.candidates[k]);
            let saved_best_eval = best_eval;
            let saved_min_cost = min_cost;
            let saved_feasible_count = feasible_count;
            let axial_stair_retreat = on_stair_footing && tight_lane_here;
            let rear_pt = [
                pos[0] - 0.55 * start_tan_cos,
                pos[1] - 0.55 * start_tan_sin,
                pos[2],
            ];
            let rear_confined = (esdf.distance_m(rear_pt) as f64) < cyl_rad + 0.58;
            let rev_k = if axial_stair_retreat {
                self.build_stair_retreat_seeds(
                    0,
                    pos,
                    start_cy,
                    start_sy,
                    v_rev_max,
                    vy_max.min(0.05),
                    w_max.min(0.45),
                )
            } else {
                self.build_reverse_yield_seeds(
                    0,
                    pos,
                    start_cy,
                    start_sy,
                    v_rev_max,
                    vy_max,
                    w_max,
                    sealed_here && rear_confined,
                )
            };
            ctx.on_stair_now = axial_stair_retreat;
            ctx.reverse_yield = true;
            min_cost = INFEASIBLE_COST;
            best_k = None;
            feasible_count = 0;
            self.eval_range(
                0..rev_k,
                &ctx,
                flat_fast,
                true,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            if best_k.is_none() && saved_best_seq.is_none() {
                relaxed_dyn = true;
                self.eval_range(
                    0..rev_k,
                    &ctx,
                    flat_fast,
                    true,
                    true,
                    prune_margin,
                    &mut min_cost,
                    &mut best_k,
                    &mut feasible_count,
                    &mut best_eval,
                );
            }
            if best_k.is_some() {
                reverse_yielding = true;
                total_k = rev_k;
            } else {
                ctx.on_stair_now = on_stair_now;
                ctx.reverse_yield = false;
                relaxed_dyn = false;
                if let Some(seq) = saved_best_seq {
                    self.candidates[0] = seq;
                    self.costs[0] = saved_min_cost;
                    self.feasible[0] = true;
                    self.lateral_bias[0] = saved_best_eval.lateral_bias;
                    best_k = Some(0);
                    total_k = 1;
                    best_eval = saved_best_eval;
                    min_cost = saved_min_cost;
                    feasible_count = saved_feasible_count.min(1);
                } else {
                    best_k = None;
                }
            }
        }

        let threat_hits_pos = has_preds && self.threat_hits_stationary(pos, start_cy, start_sy, cyl_off);
        let wide_open_dyn = (start_esdf >= cyl_rad + 1.05 && ref_here_esdf >= cyl_rad + 1.05)
            || (self.pred_cache_len >= 4 && !tight_lane_here && !narrow_bottleneck);
        let frozen_under_threat = threat_hits_pos
            && wide_open_dyn
            && !in_choke
            && !on_stair_now
            && best_k.is_some_and(|bk| {
                let c = &self.candidates[bk];
                let avg_spd = 0.25
                    * (c[0][0].hypot(c[0][1])
                        + c[1][0].hypot(c[1][1])
                        + c[2][0].hypot(c[2][1])
                        + c[3][0].hypot(c[3][1]));
                avg_spd < 0.15
            });

        if (best_k.is_none() || frozen_under_threat) && has_preds && !in_choke {
            // Distinguish tight corridors (<= ~1.92 m, where a centered actor leaves no passable
            // shoulder) from wide halls (>= 2.0 m) using centerline ESDF at/ahead of `start_s`.
            let tight_corridor = on_stair_now || tight_lane_here || ref_ahead_esdf < cyl_rad + 0.65;
            let rev_start = total_k;
            let rev_end = if on_stair_footing && tight_lane_here {
                self.build_stair_retreat_seeds(
                    rev_start,
                    pos,
                    start_cy,
                    start_sy,
                    v_rev_max,
                    vy_max.min(0.05),
                    w_max.min(0.45),
                )
            } else {
                self.build_reverse_yield_seeds(
                    rev_start,
                    pos,
                    start_cy,
                    start_sy,
                    v_rev_max,
                    vy_max,
                    w_max,
                    narrow_bottleneck,
                )
            };
            // Try strict collision-free reverse / threat-escape FIRST in tight corridors and in
            // wide-open multi-obstacle scenes (preventing zero-speed freezing); in medium
            // single-corridor halls (2.0-2.6 m), keep relaxed shoulder-dodge first so noisy
            // single-actor tracking stays smoothly committed on the shoulder.
            let try_strict_rev_first = tight_corridor || wide_open_dyn;
            let saved_best = if frozen_under_threat {
                Some((best_k, min_cost, feasible_count, best_eval))
            } else {
                None
            };
            if try_strict_rev_first {
                let mut rev_min = INFEASIBLE_COST;
                let mut rev_best: Option<usize> = None;
                let mut rev_feas = 0usize;
                let mut rev_eval = best_eval;
                ctx.reverse_yield = true;
                self.eval_range(
                    rev_start..rev_end,
                    &ctx,
                    flat_fast,
                    true,
                    false,
                    prune_margin,
                    &mut rev_min,
                    &mut rev_best,
                    &mut rev_feas,
                    &mut rev_eval,
                );
                if let Some(rk) = rev_best {
                    for f in &mut self.feasible[..rev_start] {
                        *f = false;
                    }
                    best_k = Some(rk);
                    min_cost = rev_min;
                    feasible_count = rev_feas;
                    best_eval = rev_eval;
                    reverse_yielding = true;
                    total_k = rev_end;
                } else {
                    ctx.reverse_yield = false;
                    if let Some((sb, sm, sf, se)) = saved_best {
                        best_k = sb;
                        min_cost = sm;
                        feasible_count = sf;
                        best_eval = se;
                    }
                }
            }
            if best_k.is_none() {
                // Emergency relaxed evasive escape: keep static 3D voxels and physical core
                // overlap strictly hard, and forbid head-on closing inside `hard_r`.
                relaxed_dyn = true;
                self.eval_range(
                    0..rev_start,
                    &ctx,
                    flat_fast,
                    true,
                    true,
                    prune_margin,
                    &mut min_cost,
                    &mut best_k,
                    &mut feasible_count,
                    &mut best_eval,
                );
                let fwd_frozen = wide_open_dyn
                    && best_k.is_some_and(|fk| {
                        self.candidates[fk][0][0].hypot(self.candidates[fk][0][1]) < 0.12
                    });
                if best_k.is_none() || fwd_frozen {
                    let mut rel_rev_min = INFEASIBLE_COST;
                    let mut rel_rev_best: Option<usize> = None;
                    let mut rel_rev_feas = 0usize;
                    let mut rel_rev_eval = best_eval;
                    ctx.reverse_yield = true;
                    // In tight corridors strict reverse already ran above, so escalate straight
                    // to relaxed reverse; in open corridors try strict reverse before relaxed.
                    relaxed_dyn = tight_corridor && !wide_open_dyn;
                    self.eval_range(
                        rev_start..rev_end,
                        &ctx,
                        flat_fast,
                        true,
                        tight_corridor && !wide_open_dyn,
                        prune_margin,
                        &mut rel_rev_min,
                        &mut rel_rev_best,
                        &mut rel_rev_feas,
                        &mut rel_rev_eval,
                    );
                    if rel_rev_best.is_none() && (!tight_corridor || wide_open_dyn) {
                        relaxed_dyn = true;
                        self.eval_range(
                            rev_start..rev_end,
                            &ctx,
                            flat_fast,
                            true,
                            true,
                            prune_margin,
                            &mut rel_rev_min,
                            &mut rel_rev_best,
                            &mut rel_rev_feas,
                            &mut rel_rev_eval,
                        );
                    }
                    let use_rev = match (best_k, rel_rev_best) {
                        (None, Some(_)) => true,
                        (Some(_), Some(_)) if fwd_frozen => rel_rev_min < min_cost + 50.0,
                        _ => false,
                    };
                    if use_rev {
                        for f in &mut self.feasible[..rev_start] {
                            *f = false;
                        }
                        best_k = rel_rev_best;
                        min_cost = rel_rev_min;
                        feasible_count = rel_rev_feas;
                        best_eval = rel_rev_eval;
                        reverse_yielding = true;
                        total_k = rev_end;
                    } else {
                        ctx.reverse_yield = false;
                    }
                }
            }
        }
        // Blocked steep narrow stairs without moving actors: retreat axially back toward landing
        // only when actually on the sloped steps (`on_stair_now`), never on a flat landing.
        let stair_forward_blocked = best_k.is_none()
            || ((best_eval.end_s - start_s) < 0.14
                && (d_goal_xy - best_eval.end_goal_dist) < 0.10
                && !best_eval.escaped_margin);
        if on_stair_now && !has_corridor_preds && !reverse_yielding && stair_forward_blocked {
            let rev_k = self.build_stair_retreat_seeds(
                0,
                pos,
                start_cy,
                start_sy,
                v_rev_max.min(0.30),
                vy_max.min(0.05),
                w_max.min(0.45),
            );
            ctx.reverse_yield = true;
            min_cost = INFEASIBLE_COST;
            best_k = None;
            feasible_count = 0;
            self.eval_range(
                0..rev_k,
                &ctx,
                flat_fast,
                false,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            if best_k.is_some() {
                reverse_yielding = true;
                total_k = rev_k;
            } else {
                // No axial retreat room behind (e.g. rear wall) -> stay fail-closed.
                self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("mppi_no_progress");
            }
        }

        // Static tight-bay 3-point back-out fallback (cold path only): when facing a dead-end bay
        // wall where forward/spin rollouts fail or a 180-deg in-place turnaround is geometrically
        // blocked by side walls, try 6 strict reverse-arc seeds.
        let mut static_backing_out = false;
        let v_back_max = v_max.min(0.30);
        let in_place_turn_blocked = !has_preds
            && !on_stair_now
            && !in_start_margin
            && self.aligning_heading
            && !best_eval.escaped_margin
            && (best_eval.end_s - start_s) < 0.15
            && start_yaw_err.abs() > 1.5
            && !grid.turn_clear(pos, yaw, yaw + 0.5 * PI)
            && !grid.turn_clear(pos, yaw, yaw - 0.5 * PI);
        let static_bay_stuck = best_k.is_none() || in_place_turn_blocked;
        if !has_preds && !on_stair_now && static_bay_stuck {
            let saved_best_seq = best_k.map(|k| self.candidates[k]);
            let saved_best_eval = best_eval;
            let saved_min_cost = min_cost;
            let saved_feasible_count = feasible_count;
            let back_start = total_k;
            let back_end = self.build_static_backout_seeds(back_start, v_back_max, w_max);
            min_cost = INFEASIBLE_COST;
            best_k = None;
            feasible_count = 0;
            self.eval_range(
                back_start..back_end,
                &ctx,
                flat_fast,
                false,
                false,
                prune_margin,
                &mut min_cost,
                &mut best_k,
                &mut feasible_count,
                &mut best_eval,
            );
            if best_k.is_some() {
                static_backing_out = true;
                for f in &mut self.feasible[..back_start] {
                    *f = false;
                }
                total_k = back_end;
            } else if let Some(seq) = saved_best_seq {
                self.candidates[0] = seq;
                self.costs[0] = saved_min_cost;
                self.feasible[0] = true;
                self.lateral_bias[0] = saved_best_eval.lateral_bias;
                best_k = Some(0);
                total_k = 1;
                best_eval = saved_best_eval;
                min_cost = saved_min_cost;
                feasible_count = saved_feasible_count.min(1);
            }
        }

        let mut best_idx = match best_k {
            Some(idx) => idx,
            None => {
                self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
            }
        };
        // Safety guard: never let a relaxed forward escape charge into a narrow bottleneck.
        if relaxed_dyn
            && !reverse_yielding
            && start_esdf < cyl_rad + 0.35
            && start_cross.abs() < 0.15
            && best_eval.lateral_bias.abs() < 0.22
        {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
        }
        let v_lo = if reverse_yielding {
            -v_rev_max
        } else if static_backing_out {
            -v_back_max
        } else {
            0.0
        };

        // 5b. DIAL-MPC / APC Stage-2 coarse-to-fine annealed refinement (arXiv:2409.15610):
        //     In tight static clutter or obstructed passages with real forward motion, compute
        //     the Stage-1 unimodal elite mean and run 16 horizon-annealed perturbations
        //     (beta = 0.45) at tighter temperature around it. Skip when Stage-1 is stationary
        //     (e.g. enclosed box) so annealing never invents micro-wiggles instead of reporting Blocked.
        let mut eff_temp = if has_preds { (temp * 0.55).max(0.12) } else { temp };
        let side_guard_thr = if has_preds { 0.04 } else { 0.14 };
        let stage1_moving = (best_eval.end_s - start_s) > 0.06
            || (d_goal_xy - best_eval.end_goal_dist) > 0.06
            || best_eval.escaped_margin;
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
                || feasible_count <= 14
                || best_eval.min_clearance_m < eff_esdf_margin * 0.70
                || (best_eval.end_s - start_s)
                    < 0.78 * horizon_reach.min(self.ref_total_s - start_s));
        if need_dial_anneal {
            let mut s1_mean = [[0.0; 3]; HORIZON_STEPS];
            let mut s1_wsum = 0.0;
            let mut s1_w2_sum = 0.0;
            let s1_side = self.lateral_bias[best_idx];
            let s1_wz0 = self.candidates[best_idx][0][2];
            let s1_inv_t = 1.0 / eff_temp;
            for k in 0..total_k {
                if !self.feasible[k] {
                    continue;
                }
                if s1_side.abs() > side_guard_thr {
                    let side_k = self.lateral_bias[k];
                    if (side_k.abs() > side_guard_thr && s1_side.signum() != side_k.signum())
                        || (has_preds && side_k * s1_side <= 0.0)
                    {
                        continue;
                    }
                }
                if has_preds && s1_wz0.abs() > 0.25 && self.candidates[k][0][2] * s1_wz0 < -0.05 {
                    continue;
                }
                let diff = ((self.costs[k] - min_cost) * s1_inv_t).min(40.0);
                let w = (-diff).exp();
                if w > 1e-6 {
                    s1_wsum += w;
                    s1_w2_sum += w * w;
                    let cand = &self.candidates[k];
                    for t in 0..HORIZON_STEPS {
                        s1_mean[t][0] += w * cand[t][0];
                        s1_mean[t][1] += w * cand[t][1];
                        s1_mean[t][2] += w * cand[t][2];
                    }
                }
            }
            // ESS-adaptive Stage-2 covariance & sample budget (Exploration-as-Feedback
            // arXiv:2611.19252 / SOPPI arXiv:2511.02015): when Stage-1 effective sample size is
            // already healthy (high confidence), tighten covariance and halve Stage-2 rollouts;
            // when ESS collapses in tight pinches, keep full annealed exploration.
            let ess = if s1_w2_sum > 1e-12 {
                (s1_wsum * s1_wsum) / s1_w2_sum
            } else {
                1.0
            };
            let anneal_beta = if ref_blocked_ahead {
                0.45
            } else if ess <= 2.5 {
                0.54
            } else if ess >= 6.5 {
                0.34
            } else {
                0.54 - (ess - 2.5) * (0.20 / 4.0)
            };
            let anneal_k = if !ref_blocked_ahead && ess >= 6.0 && feasible_count >= 18 {
                K_ANNEAL_NOISE / 2
            } else {
                K_ANNEAL_NOISE
            };
            let anneal_center = if s1_wsum > 1e-9 && feasible_count > 1 {
                let inv_w = 1.0 / s1_wsum;
                for u in &mut s1_mean {
                    u[0] *= inv_w;
                    u[1] *= inv_w;
                    u[2] *= inv_w;
                }
                let m_eval = self.eval_exact(&s1_mean, &ctx, has_preds, relaxed_dyn);
                if m_eval.feasible && m_eval.cost <= best_eval.cost + 1.5 {
                    s1_mean
                } else {
                    self.candidates[best_idx]
                }
            } else {
                self.candidates[best_idx]
            };

            let anneal_start = total_k;
            let anneal_end = self.append_annealed_candidates(
                anneal_start,
                anneal_k,
                &anneal_center,
                anneal_beta,
                v_lo,
                v_max,
                vy_max,
                w_max,
            );
            let anneal_temp = (eff_temp * 0.65).max(0.10);
            let anneal_prune = (10.0 * anneal_temp + 1.0).min(prune_margin);
            if flat_fast
                && !has_preds
                && !ctx.reverse_yield
                && !in_start_margin
                && !ref_blocked_ahead
            {
                self.eval_range_cbf(
                    anneal_start..anneal_end,
                    anneal_k / 2,
                    &ctx,
                    anneal_prune,
                    &mut min_cost,
                    &mut best_k,
                    &mut feasible_count,
                    &mut best_eval,
                );
            } else {
                self.eval_range(
                    anneal_start..anneal_end,
                    &ctx,
                    flat_fast,
                    has_preds,
                    relaxed_dyn,
                    anneal_prune,
                    &mut min_cost,
                    &mut best_k,
                    &mut feasible_count,
                    &mut best_eval,
                );
            }
            if let Some(new_bk) = best_k {
                best_idx = new_bk;
            }
            total_k = anneal_end;
            eff_temp = anneal_temp;
        }

        // 6. ITAC ESS-adaptive softmax control fusion + Savitzky-Golay filter with 3D collision re-check.
        let mut u_blend = [[0.0; 3]; HORIZON_STEPS];
        let mut w_sum = 0.0;
        let best_side = self.lateral_bias[best_idx];
        let best_wz0 = self.candidates[best_idx][0][2];
        let mut mode_idx = [0usize; K_MAX_TOTAL];
        let mut mode_delta = [0.0_f64; K_MAX_TOTAL];
        let mut mode_n = 0usize;
        for k in 0..total_k {
            if !self.feasible[k] {
                continue;
            }
            // Prevent bi-modal averaging of opposite detour branches (and under active dynamic
            // obstacles, prevent opposite-turn or straight/timid rollouts from diluting a dodge).
            if best_side.abs() > side_guard_thr {
                let side_k = self.lateral_bias[k];
                if (side_k.abs() > side_guard_thr && best_side.signum() != side_k.signum())
                    || (has_preds && side_k * best_side <= 0.0)
                {
                    continue;
                }
            }
            if (has_preds || self.aligning_heading)
                && best_wz0.abs() > 0.25
                && self.candidates[k][0][2] * best_wz0 < -0.05
            {
                continue;
            }
            mode_idx[mode_n] = k;
            mode_delta[mode_n] = (self.costs[k] - min_cost).max(0.0);
            mode_n += 1;
        }
        // ITAC ESS-adaptive final temperature runs in moderate/open static motion; preserve sharp
        // commitment under dynamic threats, blocked paths, tight pinches, and Stage-2 DIAL-MPC.
        let blend_temp = if cfg.adaptive_ess_temp_enabled
            && !has_preds
            && !ref_blocked_ahead
            && !need_dial_anneal
            && best_eval.min_clearance_m >= eff_esdf_margin * 0.65
            && mode_n >= 4
        {
            let target_ess = (0.18 * (mode_n as f64)).clamp(2.2, 4.5).min(mode_n as f64);
            solve_ess_temp(&mode_delta[..mode_n], eff_temp, target_ess)
                .clamp(0.70 * eff_temp, 1.35 * eff_temp)
        } else {
            eff_temp
        };
        let inv_temp = 1.0 / blend_temp;
        for i in 0..mode_n {
            let diff = (mode_delta[i] * inv_temp).min(40.0);
            let w = (-diff).exp();
            if w > 1e-6 {
                w_sum += w;
                let cand = &self.candidates[mode_idx[i]];
                for t in 0..HORIZON_STEPS {
                    u_blend[t][0] += w * cand[t][0];
                    u_blend[t][1] += w * cand[t][1];
                    u_blend[t][2] += w * cand[t][2];
                }
            }
        }
        if w_sum > 1e-9 && feasible_count > 1 {
            let inv_w = 1.0 / w_sum;
            for step_u in &mut u_blend {
                step_u[0] *= inv_w;
                step_u[1] *= inv_w;
                step_u[2] *= inv_w;
            }
        } else {
            u_blend = self.candidates[best_idx];
        }

        let sg_anchor = if has_preds
            && ((u_blend[0][2] - self.last_cmd.wz).abs() > 0.35 || reverse_yielding)
        {
            LtNavTwist {
                vx: u_blend[0][0],
                vy: u_blend[0][1],
                wz: u_blend[0][2],
            }
        } else {
            self.last_cmd
        };
        let u_sg = savitzky_golay_smooth(&u_blend, sg_anchor, v_lo, v_max, vy_max, w_max);
        let mut u_star = u_sg;
        let mut star_eval = self.eval_exact(&u_star, &ctx, has_preds, relaxed_dyn);

        // If blended/smoothed sequence collides or degrades substantially, verify best rollout
        // and (if ESDF quantization grazed a voxel) up to 4 next-best feasible fallbacks.
        if !star_eval.feasible || star_eval.cost > best_eval.cost + 2.5 {
            let u_best_sg = savitzky_golay_smooth(
                &self.candidates[best_idx],
                self.last_cmd,
                v_lo,
                v_max,
                vy_max,
                w_max,
            );
            let best_sg_eval = self.eval_exact(&u_best_sg, &ctx, has_preds, relaxed_dyn);
            if best_sg_eval.feasible && best_sg_eval.cost <= best_eval.cost + 1.5 {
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
                            if !self.feasible[k] || self.costs[k] >= next_cost {
                                continue;
                            }
                            if tried[..n_tried].contains(&k) {
                                continue;
                            }
                            next_cost = self.costs[k];
                            next_best = Some(k);
                        }
                        let Some(idx) = next_best else {
                            break;
                        };
                        tried[n_tried] = idx;
                        n_tried += 1;
                        idx
                    };
                    let exact = self.eval_exact(&self.candidates[cand_idx], &ctx, has_preds, relaxed_dyn);
                    if exact.feasible {
                        u_star = self.candidates[cand_idx];
                        star_eval = exact;
                        verified = true;
                        break;
                    }
                }
                if !verified {
                    self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                    self.reset_shaper();
                    self.consecutive_blocked += 1;
                    return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
                }
            }
        }

        // Lock detour side whenever winning rollout bends meaningfully around an obstacle.
        // Require a strong opposite bias before reversing an active hold so noisy tracker
        // predictions never flip-flop a committed shoulder dodge.
        let lock_thr = if self.pred_cache_len > 0 { 0.08 } else { 0.18 };
        if !reverse_yielding && star_eval.lateral_bias.abs() > lock_thr {
            let cand_side = if star_eval.lateral_bias > 0.0 { 1 } else { -1 };
            let reversing_hold = self.detour_side != 0
                && now_s.is_finite()
                && now_s < self.detour_hold_until_s
                && cand_side != self.detour_side;
            if !reversing_hold || star_eval.lateral_bias.abs() > 0.28 {
                self.detour_side = cand_side;
                if now_s.is_finite() {
                    let hold_s = if self.pred_cache_len > 0 { 1.00 } else { 0.60 };
                    self.detour_hold_until_s = now_s + hold_s;
                }
            }
        }

        // 7. Physical progress & dead-end stall watchdog (CorridorDynamicFilter + ProgressChecker).
        let (max_cmd_v, max_cmd_w, max_eff_v, max_eff_w) = u_star.iter().take(4).fold(
            (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64),
            |(cv, cw, ev, ew), &u| {
                let eff = cfg.actuator.effective_twist(u);
                (
                    cv.max(u[0].hypot(u[1])),
                    cw.max(u[2].abs()),
                    ev.max(eff[0].hypot(eff[1])),
                    ew.max(eff[2].abs()),
                )
            },
        );
        let measured_speed = if measured_vel.vx.is_finite() && measured_vel.vy.is_finite() {
            measured_vel.vx.hypot(measured_vel.vy)
        } else {
            0.0
        };
        let measured_w = if measured_vel.wz.is_finite() {
            measured_vel.wz.abs()
        } else {
            0.0
        };
        let raw_still = max_cmd_v < 0.03 && max_cmd_w < 0.08;
        let deadband_still = !in_stair_regime
            && measured_speed < 0.06
            && measured_w < 0.12
            && max_eff_v < 0.03
            && max_eff_w < 0.08;
        let has_active_threat = has_corridor_preds || threat_hits_pos;
        let no_motion = !has_active_threat
            && !reverse_yielding
            && !star_eval.escaped_margin
            && (raw_still || deadband_still);
        let wall_to_wall_blocked =
            ref_blocked_ahead && bypass_lat == 0.0 && !has_active_threat && !reverse_yielding;
        let progress_status = self.progress_checker.update(
            pos,
            yaw,
            start_yaw_err,
            measured_speed,
            now_s,
            has_active_threat,
            wall_to_wall_blocked,
        );
        let s_gain = star_eval.end_s - start_s;
        let goal_gain = d_goal_xy - star_eval.end_goal_dist;
        let clear_opening = !wall_to_wall_blocked
            && !no_motion
            && ((!ref_blocked_ahead && (s_gain >= 0.30 || goal_gain >= 0.25)) || s_gain >= 0.50);
        let stalled = progress_status.is_stalled()
            && !self.progress_checker.try_resume(clear_opening, now_s);
        if no_motion || stalled {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            let reason = if stalled {
                "mppi_local_minima_stall"
            } else {
                "mppi_no_progress"
            };
            return Mppi3dStepOutcome::Blocked(reason);
        }

        // 8. Shift warm-start horizon forward for next tick.
        self.u_seq[..(HORIZON_STEPS - 1)].copy_from_slice(&u_star[1..HORIZON_STEPS]);
        self.u_seq[HORIZON_STEPS - 1] = u_star[HORIZON_STEPS - 1];

        // 9. Shape immediate control command cleanly for physical actuator limits & min_speed_mps.
        let mut raw_cmd = LtNavTwist {
            vx: u_star[0][0],
            vy: u_star[0][1],
            wz: u_star[0][2],
        };
        // Smooth terminal slowdown inside final 0.55 m so robot never overshoots the goal.
        if d_goal_xy < 0.55 {
            let cap = (0.35 + (d_goal_xy / 0.55) * (v_max - 0.35)).min(v_max);
            let lin = raw_cmd.vx.hypot(raw_cmd.vy);
            if lin > cap && lin > 1e-6 {
                let sc = cap / lin;
                raw_cmd.vx *= sc;
                raw_cmd.vy *= sc;
            }
        }
        let execution_frozen = self.aligning_heading
            && raw_cmd.vx.hypot(raw_cmd.vy) < 0.05
            && raw_cmd.wz.abs() >= 0.08;
        if execution_frozen {
            let min_align_wz = cfg.actuator.min_turn_rate(w_max);
            if raw_cmd.wz.abs() < min_align_wz
                && grid.turn_clear(pos, yaw, yaw + 0.25_f64.copysign(raw_cmd.wz))
            {
                raw_cmd.wz = min_align_wz.copysign(raw_cmd.wz);
            }
        }
        let eff_w_acc = if has_preds {
            (2.2 * w_acc_max).max(4.5)
        } else {
            w_acc_max
        };
        let eff_acc = if has_preds {
            (1.6 * acc_max).max(2.0)
        } else {
            acc_max
        };
        let cmd = self.shape_command(
            raw_cmd,
            dt_ctrl,
            v_lo,
            v_max,
            vy_max,
            w_max,
            v_min,
            eff_acc,
            eff_w_acc,
            execution_frozen,
        );
        if !has_active_threat
            && !reverse_yielding
            && !static_backing_out
            && cmd.vx.hypot(cmd.vy) < 1e-3
            && cmd.wz.abs() < 0.03
            && raw_cmd.vx.hypot(raw_cmd.vy) < v_min
            && raw_cmd.wz.abs() < 0.06
        {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_progress");
        }

        let local_path = self.trace_local_path(&u_star, pos, yaw, start_s);
        // Report effective execution heading error against the verified local rollout direction
        // (when arcing cleanly, local heading matches body yaw; when turning in place, preserve
        // start_yaw_err so BlockageGate and safety checks see real alignment intent).
        // Check pre-shaper `raw_cmd.vx` so post-stop shaper ramp-up does not falsely latch `start_yaw_err`.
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
        } else {
            
            if local_path.len() >= 3 {
                let lp = local_path[2];
                let dx = lp[0] - pos[0];
                let dy = lp[1] - pos[1];
                if dx.hypot(dy) > 0.08 {
                    normalize_angle(dy.atan2(dx) - yaw)
                } else {
                    0.0
                }
            } else {
                0.0
            }
        };
        self.last_yaw_error_rad = exec_yaw_err;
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
        let pts: &[[f64; 3]] = if reference_path.len() >= 2 {
            reference_path
        } else {
            &fallback_pts
        };
        let n = pts.len();

        // Find closest segment with forward cursor bias, then compute total_len, cum_s, and
        // seg_len in a single pass.
        let search_lo = self.path_cursor.saturating_sub(4).min(n - 2);
        let search_hi = (self.path_cursor + 24).min(n - 2);
        let (mut best_seg, mut best_t, mut best_d2) =
            closest_segment(pos, pts, search_lo, search_hi);
        if best_d2 > 1.5 * 1.5 {
            let (g_seg, g_t, g_d2) = closest_segment(pos, pts, 0, n - 2);
            if g_d2 < best_d2 {
                best_seg = g_seg;
                best_t = g_t;
                best_d2 = g_d2;
            }
        }
        let _ = best_d2;
        self.path_cursor = best_seg;

        let mut cum_s = 0.0;
        let mut total_len = 0.0;
        let mut seg_len = 0.0;
        for i in 0..(n - 1) {
            let dx = pts[i + 1][0] - pts[i][0];
            let dy = pts[i + 1][1] - pts[i][1];
            let len = (dx * dx + dy * dy).sqrt();
            if i == best_seg {
                cum_s = total_len;
                seg_len = len;
            }
            total_len += len;
        }
        let start_s = cum_s + best_t * seg_len;
        let progress = if total_len > 1e-4 {
            (start_s / total_len).clamp(0.0, 1.0)
        } else {
            0.0
        };

        // Resample local 3D window [start_s, min(total_len, start_s + REF_WINDOW_M)].
        let mut count = 0usize;
        let mut cur_seg = best_seg;
        let mut cur_t = best_t;
        let mut cur_s = start_s;
        let max_s = (start_s + REF_WINDOW_M).min(total_len);

        while count < MAX_REF_SAMPLES {
            let a = pts[cur_seg];
            let b = pts[cur_seg + 1];
            let p = [
                a[0] + cur_t * (b[0] - a[0]),
                a[1] + cur_t * (b[1] - a[1]),
                a[2] + cur_t * (b[2] - a[2]),
            ];
            let sdx = b[0] - a[0];
            let sdy = b[1] - a[1];
            let slen2 = sdx * sdx + sdy * sdy;
            let (tc, ts) = if slen2 > 1e-10 {
                let inv = 1.0 / slen2.sqrt();
                (sdx * inv, sdy * inv)
            } else {
                (1.0, 0.0)
            };
            self.ref_local[count] = RefSample {
                pos: p,
                s: cur_s,
                tan_cos: tc,
                tan_sin: ts,
                slope_sin: 0.0,
                seg_vx: 0.0,
                seg_vy: 0.0,
                seg_inv_l2: 0.0,
                seg_inv_len: 0.0,
                seg_ds: 0.0,
                seg_dz: 0.0,
                seg_dslope: 0.0,
                seg_dtan_cos: 0.0,
                seg_dtan_sin: 0.0,
            };
            count += 1;

            if cur_s >= max_s - 1e-4 || count >= MAX_REF_SAMPLES {
                break;
            }
            let target_next = (cur_s + REF_SAMPLE_STEP_M).min(max_s);
            let mut remain = target_next - cur_s;
            while remain > 1e-6 {
                let s_len = (pts[cur_seg + 1][0] - pts[cur_seg][0])
                    .hypot(pts[cur_seg + 1][1] - pts[cur_seg][1]);
                let left_in_seg = (1.0 - cur_t) * s_len;
                if remain <= left_in_seg || cur_seg + 2 >= n {
                    if s_len > 1e-9 {
                        cur_t = (cur_t + remain / s_len).clamp(0.0, 1.0);
                    } else {
                        cur_t = 1.0;
                    }
                    cur_s = target_next;
                    break;
                }
                remain -= left_in_seg;
                cur_s += left_in_seg;
                cur_seg += 1;
                cur_t = 0.0;
            }
        }

        // Smooth tangents, 3D pitch slopes, and precomputed segment projection terms once per tick.
        let mut is_flat = true;
        if count >= 2 {
            for i in 0..count {
                let p0 = self.ref_local[i.saturating_sub(1)].pos;
                let p1 = self.ref_local[(i + 1).min(count - 1)].pos;
                let dx = p1[0] - p0[0];
                let dy = p1[1] - p0[1];
                let dz = p1[2] - p0[2];
                let dxy = (dx * dx + dy * dy).sqrt();
                if dxy > 1e-4 {
                    let inv_xy = 1.0 / dxy;
                    self.ref_local[i].tan_cos = dx * inv_xy;
                    self.ref_local[i].tan_sin = dy * inv_xy;
                    let ds3 = (dxy * dxy + dz * dz).sqrt();
                    self.ref_local[i].slope_sin = if dz.abs() > 1e-4 {
                        (dz / ds3).clamp(-0.65, 0.65)
                    } else {
                        0.0
                    };
                }
                if (self.ref_local[i].pos[2] - pos[2]).abs() > 1e-3 {
                    is_flat = false;
                }
            }
            for i in 0..(count - 1) {
                let a = self.ref_local[i];
                let b = self.ref_local[i + 1];
                let vx = b.pos[0] - a.pos[0];
                let vy = b.pos[1] - a.pos[1];
                let l2 = vx * vx + vy * vy;
                self.ref_local[i].seg_vx = vx;
                self.ref_local[i].seg_vy = vy;
                self.ref_local[i].seg_inv_l2 = if l2 > 1e-10 { 1.0 / l2 } else { 0.0 };
                self.ref_local[i].seg_inv_len = if l2 > 1e-12 { 1.0 / l2.sqrt() } else { 0.0 };
                self.ref_local[i].seg_ds = b.s - a.s;
                self.ref_local[i].seg_dz = b.pos[2] - a.pos[2];
                self.ref_local[i].seg_dslope = b.slope_sin - a.slope_sin;
                self.ref_local[i].seg_dtan_cos = b.tan_cos - a.tan_cos;
                self.ref_local[i].seg_dtan_sin = b.tan_sin - a.tan_sin;
            }
        } else if count == 1 && (self.ref_local[0].pos[2] - pos[2]).abs() > 1e-3 {
            is_flat = false;
        }

        self.ref_len = count;
        self.ref_is_flat = is_flat;
        let mut is_straight = count >= 2;
        if is_straight {
            let p0 = self.ref_local[0].pos;
            let pe = self.ref_local[count - 1].pos;
            let base_tc = self.ref_local[0].tan_cos;
            let base_ts = self.ref_local[0].tan_sin;
            let chord = (pe[0] - p0[0]).hypot(pe[1] - p0[1]);
            let ds_tot = self.ref_local[count - 1].s - self.ref_local[0].s;
            if ds_tot <= 1e-6 || (chord - ds_tot).abs() > 1e-4 {
                is_straight = false;
            } else {
                for s in &self.ref_local[1..count] {
                    if (s.tan_cos - base_tc).abs() > 1e-6 || (s.tan_sin - base_ts).abs() > 1e-6 {
                        is_straight = false;
                        break;
                    }
                }
            }
        }
        self.ref_is_straight = is_straight;
        self.ref_total_s = if count > 0 {
            self.ref_local[count - 1].s
        } else {
            start_s
        };

        // Record up to 1.5 m of trailing elevation behind `start_s` so stair retreats near a
        // landing clamp smoothly to landing Z instead of extrapolating linearly underground.
        self.ref_back_len = 0;
        self.ref_back_max_d = 0.0;
        if !is_flat && count > 0 && start_s > 1e-4 {
            self.ref_back_z[0] = self.ref_local[0].pos[2];
            let mut bcount = 1usize;
            let mut bseg = best_seg;
            let mut bt = best_t;
            let mut bd = 0.0_f64;
            let max_back = start_s.min(1.50);
            while bcount < MAX_BACK_SAMPLES && bd < max_back - 1e-4 {
                let target_d = (bd + REF_SAMPLE_STEP_M).min(max_back);
                let mut remain = target_d - bd;
                while remain > 1e-6 {
                    let s_len = (pts[bseg + 1][0] - pts[bseg][0])
                        .hypot(pts[bseg + 1][1] - pts[bseg][1]);
                    let avail = bt * s_len;
                    if remain <= avail || bseg == 0 {
                        if s_len > 1e-9 {
                            bt = (bt - remain / s_len).clamp(0.0, 1.0);
                        } else {
                            bt = 0.0;
                        }
                        bd = target_d;
                        break;
                    }
                    remain -= avail;
                    bd += avail;
                    bseg -= 1;
                    bt = 1.0;
                }
                let a = pts[bseg];
                let b = pts[bseg + 1];
                self.ref_back_z[bcount] = a[2] + bt * (b[2] - a[2]);
                bcount += 1;
            }
            self.ref_back_len = bcount;
            self.ref_back_max_d = bd;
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
        let pos_f = d_back * (1.0 / REF_SAMPLE_STEP_M);
        let idx = (pos_f.floor() as usize).min(max_idx - 1);
        let seg_start = (idx as f64) * REF_SAMPLE_STEP_M;
        let seg_ds = if idx + 1 == max_idx {
            (self.ref_back_max_d - seg_start).max(1e-6)
        } else {
            REF_SAMPLE_STEP_M
        };
        let frac = ((d_back - seg_start) / seg_ds).clamp(0.0, 1.0);
        Some(self.ref_back_z[idx] + frac * (self.ref_back_z[idx + 1] - self.ref_back_z[idx]))
    }

    /// OA-MPPI (arXiv:2609.28709) pure-LiDAR 3D line-of-sight blind-corner visibility speed cap.
    /// Casts rays from the robot to upcoming reference & inner-turn shoulder points; if a solid
    /// corner wall occludes LiDAR line-of-sight into a sharp turn (> 63 deg), caps forward speed
    /// to the physical stopping envelope of the occluding corner distance.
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
        let idx0 = (((start_s - s0) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
            .clamp(0, (self.ref_len - 1) as isize) as usize;
        let s_far = (start_s + 2.40).min(self.ref_total_s);
        let idxf = (((s_far - s0) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
            .clamp(idx0 as isize, (self.ref_len - 1) as isize) as usize;
        let r0 = self.ref_local[idx0];
        let rf = self.ref_local[idxf];
        // Require a genuine monotonic L-corner turn (> 63 deg net heading change over 2.4 m)
        // so staggered corridor slaloms (left-then-right S-weaves) are never falsely slowed.
        if r0.tan_cos * rf.tan_cos + r0.tan_sin * rf.tan_sin >= 0.45 {
            return v_max;
        }
        let cdx = rf.pos[0] - r0.pos[0];
        let cdy = rf.pos[1] - r0.pos[1];
        let clen = cdx.hypot(cdy);
        if clen < 0.35 {
            return v_max;
        }
        let sin_turn = (cdy * r0.tan_cos - cdx * r0.tan_sin) / clen;
        let turn_sign = if sin_turn >= 0.0 { 1.0 } else { -1.0 };
        let query_esdf = |px: f64, py: f64, pz: f64| -> f64 {
            if let Some(fp) = flat_plane {
                fp.distance_local((px - pos[0]) as f32, (py - pos[1]) as f32) as f64
            } else {
                esdf.distance_m([px, py, pz]) as f64
            }
        };

        let mut min_corner_d = f64::INFINITY;
        for &d_s in &[1.05_f64, 1.45, 1.85, 2.25, 2.65] {
            let s_q = start_s + d_s;
            if s_q > self.ref_total_s {
                break;
            }
            let iq = (((s_q - s0) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
                .clamp(0, (self.ref_len - 1) as isize) as usize;
            let rq = self.ref_local[iq];
            let p_ref = rq.pos;
            let p_in = [
                p_ref[0] - 0.38 * turn_sign * rq.tan_sin,
                p_ref[1] + 0.38 * turn_sign * rq.tan_cos,
                p_ref[2],
            ];
            for q in [p_ref, p_in] {
                if query_esdf(q[0], q[1], q[2]) < cyl_rad * 0.65 {
                    continue;
                }
                let rdx = q[0] - pos[0];
                let rdy = q[1] - pos[1];
                let rdz = q[2] - pos[2];
                let rlen = rdx.hypot(rdy);
                if rlen < 0.65 {
                    continue;
                }
                for &u in &[0.22_f64, 0.36, 0.50, 0.64, 0.78, 0.88] {
                    let rx = pos[0] + u * rdx;
                    let ry = pos[1] + u * rdy;
                    let rz = pos[2] + u * rdz;
                    if query_esdf(rx, ry, rz) < 0.14 {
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
        let v_vis = (lag * lag + 2.0 * a * d_brake).sqrt() - lag;
        v_vis.clamp(0.42, v_max)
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
        let s0 = self.ref_local[0].s;
        let mut idx = (((s_query - s0) * (1.0 / REF_SAMPLE_STEP_M)).floor() as isize)
            .clamp(0, (last - 1) as isize) as usize;
        while idx + 1 < last && s_query > self.ref_local[idx + 1].s {
            idx += 1;
        }
        while idx > 0 && s_query < self.ref_local[idx].s {
            idx -= 1;
        }
        let a = self.ref_local[idx];
        let b = self.ref_local[idx + 1];
        let ds = (b.s - a.s).max(1e-6);
        let frac = ((s_query - a.s) / ds).clamp(0.0, 1.0);
        [
            a.pos[0] + frac * (b.pos[0] - a.pos[0]),
            a.pos[1] + frac * (b.pos[1] - a.pos[1]),
            a.pos[2] + frac * (b.pos[2] - a.pos[2]),
        ]
    }

    /// Project `(x, y)` onto `ref_local` starting near `hint_idx` using precomputed segment terms
    /// (zero `hypot`, zero division, zero trig), returning
    /// `(arc_s, cross_sq, signed_cross, tan_cos, tan_sin, z_ref, slope_sin, new_hint_idx)`.
    #[inline(always)]
    fn project_local(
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
            let dx = x - p.pos[0];
            let dy = y - p.pos[1];
            return (p.s, dx * dx + dy * dy, 0.0, p.tan_cos, p.tan_sin, p.pos[2], p.slope_sin, 0);
        }
        if self.ref_is_straight && self.ref_is_flat {
            let p0 = self.ref_local[0];
            let len = self.ref_local[self.ref_len - 1].s - p0.s;
            let rx = x - p0.pos[0];
            let ry = y - p0.pos[1];
            let proj = (rx * p0.tan_cos + ry * p0.tan_sin).clamp(0.0, len);
            let ex = rx - proj * p0.tan_cos;
            let ey = ry - proj * p0.tan_sin;
            let signed_cross = p0.tan_cos * ey - p0.tan_sin * ex;
            return (
                p0.s + proj,
                ex * ex + ey * ey,
                signed_cross,
                p0.tan_cos,
                p0.tan_sin,
                p0.pos[2],
                0.0,
                0,
            );
        }
        let last = self.ref_len - 1;
        let lo = hint_idx.saturating_sub(1).min(last - 1);
        let hi_fast = (hint_idx + 2).min(last - 1);
        let mut best_i = lo;
        let mut best_t = 0.0;
        let mut best_d2 = f64::INFINITY;
        for i in lo..=hi_fast {
            let a = &self.ref_local[i];
            let rx = x - a.pos[0];
            let ry = y - a.pos[1];
            let t = ((rx * a.seg_vx + ry * a.seg_vy) * a.seg_inv_l2).clamp(0.0, 1.0);
            let ex = rx - t * a.seg_vx;
            let ey = ry - t * a.seg_vy;
            let d2 = ex * ex + ey * ey;
            if d2 < best_d2 {
                best_d2 = d2;
                best_i = i;
                best_t = t;
            }
        }
        // Expand search window only when reaching the edge of the narrow 3-segment bracket.
        if best_i == hi_fast && best_t > 0.99 && hi_fast + 1 < last {
            let hi_ext = (hint_idx + 5).min(last - 1);
            for i in (hi_fast + 1)..=hi_ext {
                let a = &self.ref_local[i];
                let rx = x - a.pos[0];
                let ry = y - a.pos[1];
                let t = ((rx * a.seg_vx + ry * a.seg_vy) * a.seg_inv_l2).clamp(0.0, 1.0);
                let ex = rx - t * a.seg_vx;
                let ey = ry - t * a.seg_vy;
                let d2 = ex * ex + ey * ey;
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_i = i;
                    best_t = t;
                }
            }
        }
        let a = &self.ref_local[best_i];
        let s = a.s + best_t * a.seg_ds;
        let z = a.pos[2] + best_t * a.seg_dz;
        let slope_sin = a.slope_sin + best_t * a.seg_dslope;
        let px = a.pos[0] + best_t * a.seg_vx;
        let py = a.pos[1] + best_t * a.seg_vy;
        // Positive signed cross = robot lies to the left of path direction.
        let signed_cross = (a.seg_vx * (y - py) - a.seg_vy * (x - px)) * a.seg_inv_len;
        let (tan_cos, tan_sin) = if a.seg_dtan_cos == 0.0 && a.seg_dtan_sin == 0.0 {
            (a.tan_cos, a.tan_sin)
        } else {
            let tc = a.tan_cos + best_t * a.seg_dtan_cos;
            let ts = a.tan_sin + best_t * a.seg_dtan_sin;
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

    /// Flat-floor specialization of `project_local` omitting unused `z` / `slope_sin` terms.
    #[inline(always)]
    fn project_local_flat(
        &self,
        x: f64,
        y: f64,
        hint_idx: usize,
    ) -> (f64, f64, f64, f64, f64, usize) {
        if self.ref_len == 0 {
            return (0.0, 0.0, 0.0, 1.0, 0.0, 0);
        }
        if self.ref_len == 1 {
            let p = self.ref_local[0];
            let dx = x - p.pos[0];
            let dy = y - p.pos[1];
            return (p.s, dx * dx + dy * dy, 0.0, p.tan_cos, p.tan_sin, 0);
        }
        if self.ref_is_straight {
            let p0 = self.ref_local[0];
            let len = self.ref_local[self.ref_len - 1].s - p0.s;
            let rx = x - p0.pos[0];
            let ry = y - p0.pos[1];
            let proj = (rx * p0.tan_cos + ry * p0.tan_sin).clamp(0.0, len);
            let ex = rx - proj * p0.tan_cos;
            let ey = ry - proj * p0.tan_sin;
            let signed_cross = p0.tan_cos * ey - p0.tan_sin * ex;
            return (p0.s + proj, ex * ex + ey * ey, signed_cross, p0.tan_cos, p0.tan_sin, 0);
        }
        let last = self.ref_len - 1;
        let lo = hint_idx.saturating_sub(1).min(last - 1);
        let hi_fast = (hint_idx + 2).min(last - 1);
        let mut best_i = lo;
        let mut best_t = 0.0;
        let mut best_d2 = f64::INFINITY;
        for i in lo..=hi_fast {
            let a = &self.ref_local[i];
            let rx = x - a.pos[0];
            let ry = y - a.pos[1];
            let t = ((rx * a.seg_vx + ry * a.seg_vy) * a.seg_inv_l2).clamp(0.0, 1.0);
            let ex = rx - t * a.seg_vx;
            let ey = ry - t * a.seg_vy;
            let d2 = ex * ex + ey * ey;
            if d2 < best_d2 {
                best_d2 = d2;
                best_i = i;
                best_t = t;
            }
        }
        if best_i == hi_fast && best_t > 0.99 && hi_fast + 1 < last {
            let hi_ext = (hint_idx + 5).min(last - 1);
            for i in (hi_fast + 1)..=hi_ext {
                let a = &self.ref_local[i];
                let rx = x - a.pos[0];
                let ry = y - a.pos[1];
                let t = ((rx * a.seg_vx + ry * a.seg_vy) * a.seg_inv_l2).clamp(0.0, 1.0);
                let ex = rx - t * a.seg_vx;
                let ey = ry - t * a.seg_vy;
                let d2 = ex * ex + ey * ey;
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_i = i;
                    best_t = t;
                }
            }
        }
        let a = &self.ref_local[best_i];
        let s = a.s + best_t * a.seg_ds;
        let px = a.pos[0] + best_t * a.seg_vx;
        let py = a.pos[1] + best_t * a.seg_vy;
        let signed_cross = (a.seg_vx * (y - py) - a.seg_vy * (x - px)) * a.seg_inv_len;
        let (tan_cos, tan_sin) = if a.seg_dtan_cos == 0.0 && a.seg_dtan_sin == 0.0 {
            (a.tan_cos, a.tan_sin)
        } else {
            let tc = a.tan_cos + best_t * a.seg_dtan_cos;
            let ts = a.tan_sin + best_t * a.seg_dtan_sin;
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
        (s, best_d2, signed_cross, tan_cos, tan_sin, best_i)
    }

    // Time-weighted 60 ms ZOH command-delay feedforward over `cmd_hist`.
    fn inflight_feedforward(&self, fallback_u: [f64; 3]) -> ([f64; 3], f64) {
        if self.cmd_hist_len == 0 {
            return (fallback_u, 0.0);
        }
        const CMD_HIST_WINDOW_S: f64 = 0.06;
        let mut elapsed = 0.0;
        let mut sum = [0.0; 3];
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
            (
                [sum[0] / elapsed, sum[1] / elapsed, sum[2] / elapsed],
                (elapsed / HORIZON_DT_S).min(0.50),
            )
        } else {
            (fallback_u, 0.0)
        }
    }

    /// FDC-MPPI (IROS 2026) lightweight moving-horizon disturbance-gain estimator:
    /// propagates nominal first-order lag velocity `nom_vel` from `last_cmd` and compares it
    /// against measured odometry velocity under steady same-sign motion, separating true slip /
    /// policy-gain mismatch from normal acceleration lag.
    fn update_disturbance_gain(
        &mut self,
        measured_vel: LtNavTwist,
        dt_ctrl: f64,
        actuator: ActuatorModel,
        in_stair_regime: bool,
    ) -> [f64; 3] {
        if dt_ctrl <= 0.0
            || !measured_vel.vx.is_finite()
            || !measured_vel.vy.is_finite()
            || !measured_vel.wz.is_finite()
        {
            return self.disturb_gain;
        }
        let target = actuator.effective_twist([
            self.last_cmd.vx,
            self.last_cmd.vy,
            self.last_cmd.wz,
        ]);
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
        const STEADY_REQ_S: f64 = 0.14;
        const EMA_ALPHA: f64 = 0.08;

        // Track additive lateral cross-slope slip bias directly inside MPPI rollout dynamics
        // whenever actively walking STRAIGHT (`|vx| >= 0.20`, `|wz| <= 0.20`) with quasi-steady
        // command AND persistent same-sign lateral drift (`>= 0.24 s`, `>= 0.045 m/s`). Requiring
        // straight-line motion and persistence > 1 trot half-stride separates genuine cross-slope
        // slip from curved-turn centripetal body slip and 2-3 Hz trotting gait sway.
        let vx_quasi =
            (target[0] - self.nom_vel[0]).abs() <= 0.18 * self.nom_vel[0].abs().max(0.25);
        let vy_quasi = (target[1] - self.nom_vel[1]).abs() <= 0.06;
        let straight_walk = target[2].abs() <= 0.18 && meas[2].abs() <= 0.22;
        if in_stair_regime {
            // Never accumulate stair riser impacts into lateral bias so stair exit stays neutral.
            self.disturb_rms[1] *= 0.94;
            self.disturb_bias_steady_s = 0.0;
            self.disturb_bias_sign = 0;
            self.disturb_bias_y *= 0.90;
        } else if vx_quasi && vy_quasi && straight_walk && meas[0].abs() >= 0.20 {
            let drift_y = meas[1] - self.nom_vel[1];
            let res_y = drift_y.abs();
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
        } else if meas[0].abs() >= 0.15 {
            // Turning or accelerating while moving: freeze estimator so curved-turn centripetal
            // body slip cannot hallucinate a cross-slope on dry ground, while preserving an
            // already-observed wet cross-slope bias through the turn.
            self.disturb_rms[1] *= 0.97;
            self.disturb_bias_steady_s = 0.0;
            self.disturb_bias_sign = 0;
            self.disturb_bias_y *= 0.995;
        } else {
            self.disturb_rms[1] *= 0.94;
            self.disturb_bias_steady_s = 0.0;
            self.disturb_bias_sign = 0;
            self.disturb_bias_y *= 0.94;
        }

        for ax in 0..3 {
            let e = self.nom_vel[ax];
            let m = meas[ax];
            // Only adapt when nominal model itself is near steady-state (`|target - nom_vel|` small).
            let quasi_steady = (target[ax] - e).abs() <= 0.18 * e.abs().max(0.25);
            if quasi_steady && e.abs() >= MIN_EXP[ax] && m.abs() >= MIN_MEAS[ax] && e * m > 0.0 {
                let res = (m - e * self.disturb_gain[ax]).abs();
                if ax != 1 {
                    self.disturb_rms[ax] =
                        (self.disturb_rms[ax] + 0.15 * (res - self.disturb_rms[ax])).clamp(0.0, 0.45);
                }
                self.disturb_steady_s[ax] = (self.disturb_steady_s[ax] + dt_ctrl).min(1.0);
                if self.disturb_steady_s[ax] >= STEADY_REQ_S {
                    let ratio = (m / e).clamp(LO[ax], HI[ax]);
                    // Ignore minor (< 8%) nominal lag/gait tracking jitter on dry ground so
                    // steady dry-floor cruising never chases tiny actuator-tau differences.
                    if (ratio - 1.0).abs() >= 0.08 {
                        self.disturb_gain[ax] =
                            (self.disturb_gain[ax] + EMA_ALPHA * (ratio - self.disturb_gain[ax]))
                                .clamp(LO[ax], HI[ax]);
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
        let mut vx = if execution_frozen {
            0.0
        } else {
            raw.vx.clamp(v_lo, v_max)
        };
        let mut vy = if execution_frozen {
            0.0
        } else {
            raw.vy.clamp(-vy_max, vy_max)
        };
        let mut wz = raw.wz.clamp(-w_max, w_max);

        // Suppress tiny lateral/yaw micro-jitter below physical actuation deadband.
        if vy.abs() < 0.012 {
            vy = 0.0;
        }
        if wz.abs() < 0.015 && self.last_yaw_error_rad.abs() < 0.08 {
            wz = 0.0;
        }

        let brake_max = (2.2 * acc_max).max(2.0);
        let prev = self.last_cmd;
        vx = if execution_frozen {
            0.0
        } else {
            slew_asym(prev.vx, vx, acc_max * dt, brake_max * dt)
        };
        vy = if execution_frozen {
            0.0
        } else {
            slew_asym(prev.vy, vy, acc_max * dt, brake_max * dt)
        };
        wz = slew_asym(prev.wz, wz, w_acc_max * dt, (2.0 * w_acc_max).max(3.5) * dt);

        // Enforce min_speed_mps cleanly so startup acceleration never emits sub-threshold
        // creep that triggers BELOW_MIN_MOTION in evaluate_final_safety.
        // Only suppress translation when explicitly frozen or when the planner itself asked
        // for sub-threshold creep; never block a deliberate turning-launch (`raw_lin >= v_min`).
        let lin = vx.hypot(vy);
        let raw_lin = raw.vx.hypot(raw.vy);
        if lin > 1e-6 && lin < v_min {
            if execution_frozen || raw_lin < v_min {
                vx = 0.0;
                vy = 0.0;
            } else {
                let sc = v_min / lin;
                vx *= sc;
                vy *= sc;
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

    /// Probe `ref_local` ahead in exact 3D twin-cylinder occupancy; when a static obstacle blocks
    /// the centerline, scan outward inside corridor walls to locate the nearest 3D-passable lane.
    #[allow(clippy::too_many_arguments)]
    fn find_bypass_lane(
        &self,
        pos: [f64; 3],
        start_s: f64,
        z_ref_offset: f64,
        start_cross: f64,
        cyl_off: f64,
        flat_occ_plane: Option<FlatOccPlane<'_>>,
        grid: &ScanGridView<'_>,
    ) -> (bool, f64) {
        if self.ref_total_s <= start_s + 0.35 {
            return (false, 0.0);
        }
        let occ_at = |s_val: f64, lat: f64, hint: &mut usize| -> i32 {
            let base = self.sample_ref_at_s(s_val);
            let (_, _, _, tc, ts, _, _, next_h) = self.project_local(base[0], base[1], *hint);
            *hint = next_h;
            let px = base[0] - lat * ts;
            let py = base[1] + lat * tc;
            if let Some(fp) = flat_occ_plane {
                fp.twin_cylinder_local(
                    (px - pos[0]) as f32,
                    (py - pos[1]) as f32,
                    (cyl_off * tc) as f32,
                    (cyl_off * ts) as f32,
                )
            } else {
                let decay = (1.0 - (s_val - start_s).abs() * (1.0 / 1.2)).clamp(0.0, 1.0);
                grid.cylinder_occupancy_pitched(
                    [px, py, base[2] + z_ref_offset * decay],
                    ts.atan2(tc),
                    tc,
                    ts,
                    0.0,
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
            return (false, 0.0);
        };

        let s_back = (sb + 0.45).min(self.ref_total_s);
        let s_approach = (sb - 0.55).max(start_s);
        let max_scan = 1.80_f64;
        let step = 0.12_f64;

        let scan_side = |sign: f64| -> Option<f64> {
            let mut h_app = 0usize;
            let mut h_blk = 0usize;
            let mut h_bck = 0usize;
            let mut gap_lo: Option<f64> = None;
            let mut gap_hi = 0.0_f64;
            let mut d = 0.0_f64;
            while d <= max_scan + 1e-6 {
                let lat = start_cross + sign * d;
                if lat.abs() > 1.85 {
                    break;
                }
                // Stop scanning outward once we hit a corridor wall at the approach section.
                if d > 0.05 && occ_at(s_approach, lat, &mut h_app) != 0 {
                    break;
                }
                let free_blk = occ_at(sb, lat, &mut h_blk) == 0
                    && occ_at(s_back, lat, &mut h_bck) == 0;
                if free_blk {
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
            let width = (gap_hi - lo).abs();
            // Center inside narrow gaps; keep tight 0.22 m obstacle clearance in wide open rooms.
            Some(lo + sign * (0.5 * width).min(0.22))
        };

        let pos_opt = scan_side(1.0);
        let neg_opt = scan_side(-1.0);
        let chosen = match (pos_opt, neg_opt) {
            (Some(p), Some(n)) => {
                let dp = (p - start_cross).abs()
                    - if self.detour_side > 0 { 0.25 } else { 0.0 };
                let dn = (n - start_cross).abs()
                    - if self.detour_side < 0 { 0.25 } else { 0.0 };
                if dp <= dn { p } else { n }
            }
            (Some(p), None) => p,
            (None, Some(n)) => n,
            (None, None) => 0.0,
        };
        (true, chosen)
    }

}

#[inline]
fn slew_asym(prev: f64, target: f64, accel_step: f64, brake_step: f64) -> f64 {
    let braking = target.abs() < prev.abs() || (prev.abs() > 1e-6 && target * prev < 0.0);
    let max_step = if braking { brake_step } else { accel_step };
    prev + (target - prev).clamp(-max_step, max_step)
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
    let mut best_seg = lo;
    let mut best_t = 0.0;
    let mut best_d2 = f64::INFINITY;
    for i in lo..=hi {
        let a = pts[i];
        let b = pts[i + 1];
        let vx = b[0] - a[0];
        let vy = b[1] - a[1];
        let vz = b[2] - a[2];
        let l2 = vx * vx + vy * vy + vz * vz;
        let t = if l2 > 1e-10 {
            (((pos[0] - a[0]) * vx + (pos[1] - a[1]) * vy + (pos[2] - a[2]) * vz) / l2)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dx = pos[0] - (a[0] + t * vx);
        let dy = pos[1] - (a[1] + t * vy);
        let dz = pos[2] - (a[2] + t * vz);
        let d2 = dx * dx + dy * dy + dz * dz;
        if d2 < best_d2 {
            best_d2 = d2;
            best_seg = i;
            best_t = t;
        }
    }
    (best_seg, best_t, best_d2)
}

/// ITAC (2025-2026) ESS-adaptive temperature bisection: regulates the effective sample size
/// `ESS(lambda) = (sum w)^2 / sum(w^2)` toward `target_ess` within `[0.10, 1.80]`, preventing
/// weight collapse in tight clutter and over-averaging in open corridors (`O(5 * n)` scalar ops).
pub(super) fn solve_ess_temp(deltas: &[f64], base_temp: f64, target_ess: f64) -> f64 {
    let n = deltas.len();
    if n < 3 || !base_temp.is_finite() || base_temp <= 0.0 {
        return base_temp;
    }
    let ess_at = |temp: f64| -> f64 {
        let inv = 1.0 / temp;
        let mut s1 = 0.0_f64;
        let mut s2 = 0.0_f64;
        for &d in deltas {
            let w = (-(d * inv).min(40.0)).exp();
            s1 += w;
            s2 += w * w;
        }
        if s2 > 1e-18 { (s1 * s1) / s2 } else { 1.0 }
    };
    let e0 = ess_at(base_temp);
    if e0 >= 0.80 * target_ess {
        return base_temp;
    }
    let mut lo = base_temp;
    let mut hi = 1.80_f64.max(base_temp);
    if (hi - lo) < 1e-4 {
        return base_temp;
    }
    for _ in 0..5 {
        let mid = (lo * hi).sqrt();
        if ess_at(mid) < target_ess {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    (lo * hi).sqrt()
}


