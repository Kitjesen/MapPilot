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
use lingtu_nav_geom::esdf_3d::{EsdfFlatPlane, EsdfZSlice, LocalEsdf3d};
use lingtu_nav_geom::scan_grid::{FlatOccPlane, ScanGridView};

const HORIZON_STEPS: usize = 18;
mod reference;
mod rollout;
mod seeds;
mod step;
#[cfg(test)]
mod tests;

#[cfg(test)]
use reference::normalize_angle;
use seeds::build_noise_bank;

const HORIZON_DT_S: f64 = 0.10; // 18 * 0.10 = 1.80 s lookahead
const K_FINE_NOISE: usize = 32;
const K_BROAD_NOISE: usize = 12;
const K_NOISE_TOTAL: usize = K_FINE_NOISE + K_BROAD_NOISE;
const K_MAX_SEEDS: usize = 48;
const K_MAX_TOTAL: usize = K_NOISE_TOTAL + K_MAX_SEEDS;
const MAX_FAST_PREDS: usize = 16;
const STALL_TIMEOUT_STATIC_S: f64 = 2.0;
const STALL_TIMEOUT_DYNAMIC_S: f64 = 3.5;
const INFEASIBLE_COST: f64 = 1.0e18;
const REF_WINDOW_M: f64 = 3.6;
const REF_SAMPLE_STEP_M: f64 = 0.15;
const MAX_REF_SAMPLES: usize = 32;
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
    inv_tube_r: f64,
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
            inv_tube_r: 0.0,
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
    end_yaw_err: f64,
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
    acc_rad: f64,
    cyl_rad: f64,
    cyl_off: f64,
    in_start_margin: bool,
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
    cross_w: f64,
    inv_two_acc: f64,
    end_goal_s_thr: f64,
    v_bound_dt: f64,
    flat_plane: Option<EsdfFlatPlane<'a>>,
    flat_z_slice: Option<EsdfZSlice>,
    flat_occ_plane: Option<FlatOccPlane<'a>>,
    flat_occ_z: Option<usize>,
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
    /// Latched once inside `acc_rad` during `align_terminal_yaw` so minor quadruped spin drift
    /// (2–4 cm) does not chatter across the acceptance boundary.
    terminal_aligning: bool,
    /// Latched opposite-way terminal spin direction (`+1` CCW, `-1` CW, `0` shortest path)
    /// when a side obstacle blocks shortest-path terminal heading alignment.
    terminal_turn_dir: i8,
    /// Committed obstacle bypass side (`+1` left, `-1` right, `0` neutral).
    detour_side: i8,
    detour_hold_ticks: u32,
    consecutive_blocked: u32,
    /// Rolling physical-progress anchor for deterministic local-minima / U-trap escalation.
    progress_anchor_yaw_err: f64,
    best_progress_s: f64,
    best_goal_dist: f64,
    progress_anchor_t: Option<f64>,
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
            path_cursor: 0,
            last_cmd: LtNavTwist::default(),
            cmd_hist: [(LtNavTwist::default(), 0.0); 6],
            cmd_hist_len: 0,
            last_step_s: None,
            last_pos: None,
            last_yaw_error_rad: 0.0,
            aligning_heading: false,
            terminal_aligning: false,
            terminal_turn_dir: 0,
            detour_side: 0,
            detour_hold_ticks: 0,
            consecutive_blocked: 0,
            progress_anchor_yaw_err: PI,
            best_progress_s: f64::NEG_INFINITY,
            best_goal_dist: f64::INFINITY,
            progress_anchor_t: None,
        }
    }

    pub fn reset(&mut self) {
        self.u_seq = [[0.0; 3]; HORIZON_STEPS];
        self.pred_cache_len = 0;
        self.ref_len = 0;
        self.ref_total_s = 0.0;
        self.ref_is_flat = true;
        self.path_cursor = 0;
        self.last_cmd = LtNavTwist::default();
        self.cmd_hist = [(LtNavTwist::default(), 0.0); 6];
        self.cmd_hist_len = 0;
        self.last_step_s = None;
        self.last_pos = None;
        self.last_yaw_error_rad = 0.0;
        self.aligning_heading = false;
        self.terminal_aligning = false;
        self.terminal_turn_dir = 0;
        self.detour_side = 0;
        self.detour_hold_ticks = 0;
        self.consecutive_blocked = 0;
        self.progress_anchor_yaw_err = PI;
        self.best_progress_s = f64::NEG_INFINITY;
        self.best_goal_dist = f64::INFINITY;
        self.progress_anchor_t = None;
    }

    pub fn reset_shaper(&mut self) {
        self.last_cmd = LtNavTwist::default();
        self.cmd_hist = [(LtNavTwist::default(), 0.0); 6];
        self.cmd_hist_len = 0;
    }

    /// Clear path-indexed state when a replanned global route arrives while keeping actuator continuity.
    pub fn on_new_path(&mut self) {
        self.path_cursor = 0;
        self.terminal_aligning = false;
        self.terminal_turn_dir = 0;
        self.detour_side = 0;
        self.detour_hold_ticks = 0;
        self.consecutive_blocked = 0;
        self.best_progress_s = f64::NEG_INFINITY;
        self.best_goal_dist = f64::INFINITY;
        self.progress_anchor_t = None;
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
}
