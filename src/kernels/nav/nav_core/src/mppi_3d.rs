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
use crate::esdf_3d::{EsdfFlatPlane, EsdfZSlice, LocalEsdf3d};
use crate::scan_grid::{FlatOccPlane, ScanGridView};

const HORIZON_STEPS: usize = 18;
const HORIZON_DT_S: f64 = 0.10; // 18 * 0.10 = 1.80 s lookahead
const K_FINE_NOISE: usize = 32;
const K_BROAD_NOISE: usize = 12;
const K_NOISE_TOTAL: usize = K_FINE_NOISE + K_BROAD_NOISE;
const K_MAX_SEEDS: usize = 40;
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
    target_s: f64,
    target_pt: [f64; 3],
    goal_xyz: [f64; 3],
    goal_yaw_sc: Option<(f64, f64)>,
    align_terminal_yaw: bool,
    v_max: f64,
    cyl_rad: f64,
    cyl_off: f64,
    in_start_margin: bool,
    reverse_yield: bool,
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
    /// Short 60 ms ring buffer of recently emitted commands for Smith-Predictor delay feedforward.
    cmd_hist: [LtNavTwist; 3],
    cmd_hist_len: u8,
    last_step_s: Option<f64>,
    last_pos: Option<[f64; 3]>,
    last_yaw_error_rad: f64,
    aligning_heading: bool,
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
            cmd_hist: [LtNavTwist::default(); 3],
            cmd_hist_len: 0,
            last_step_s: None,
            last_pos: None,
            last_yaw_error_rad: 0.0,
            aligning_heading: false,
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
        self.cmd_hist = [LtNavTwist::default(); 3];
        self.cmd_hist_len = 0;
        self.last_step_s = None;
        self.last_pos = None;
        self.last_yaw_error_rad = 0.0;
        self.aligning_heading = false;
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
        self.cmd_hist = [LtNavTwist::default(); 3];
        self.cmd_hist_len = 0;
    }

    /// Clear path-indexed state when a replanned global route arrives while keeping actuator continuity.
    pub fn on_new_path(&mut self) {
        self.path_cursor = 0;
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
            if dx * dx + dy * dy <= 4.5 * 4.5 && (p[2] - pos[2]).abs() <= 1.25 {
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
            Some(prev) if now_s.is_finite() && now_s > prev => (now_s - prev).clamp(0.005, 0.15),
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
                self.detour_hold_ticks = 0;
                self.cmd_hist_len = 0;
            }
        }
        self.last_pos = Some(pos);

        let v_max = finite_clamp(cfg.max_speed_mps, 0.10, 2.5, 0.8);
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
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();

        // 1. Terminal goal arrival and optional terminal yaw alignment.
        if d_goal_xy <= acc_rad && d_goal_z <= h_tol {
            if !align_terminal_yaw || goal_yaw.is_none() {
                self.reset();
                return Mppi3dStepOutcome::Reached;
            }
            let target_yaw = goal_yaw.unwrap();
            let yaw_err = normalize_angle(target_yaw - yaw);
            self.last_yaw_error_rad = yaw_err;
            if yaw_err.abs() <= 0.15 {
                self.reset();
                return Mppi3dStepOutcome::Reached;
            }
            let step_yaw = yaw + yaw_err.clamp(-0.25, 0.25);
            if !grid.turn_clear(pos, yaw, step_yaw) {
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("terminal_yaw_blocked");
            }
            let raw_wz = (1.6 * yaw_err).clamp(-w_max, w_max);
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

        // 2. Build local 3D reference sub-polyline from global path (or direct goal segment).
        let (start_s, progress) = self.extract_local_reference(pos, reference_path, goal_xyz);
        let lookahead_pt = self.sample_ref_at_s(start_s + 0.45_f64.min(d_goal_xy.max(0.15)));
        let heading_to_ref = (lookahead_pt[1] - pos[1]).atan2(lookahead_pt[0] - pos[0]);
        let start_yaw_err = normalize_angle(heading_to_ref - yaw);
        self.last_yaw_error_rad = start_yaw_err;

        // Hysteresis for large initial heading alignment (prevents wide corner swing).
        // Do not latch in-place alignment while actively dodging dynamic obstacles, where
        // turning off the centerline temporarily increases heading error to `ref_local`.
        let enter_rad = finite_clamp(cfg.heading_align_enter_rad, 0.45, 1.45, 0.90);
        let exit_rad = finite_clamp(cfg.heading_align_exit_rad, 0.15, enter_rad * 0.85, 0.35);
        let has_live_preds = !grid.grid.predictions().is_empty();
        if self.aligning_heading {
            if start_yaw_err.abs() <= exit_rad || (has_live_preds && start_yaw_err.abs() < 1.75) {
                self.aligning_heading = false;
            }
        } else if !has_live_preds
            && start_yaw_err.abs() > (enter_rad + 0.15).min(1.25)
            && d_goal_xy > acc_rad * 1.4
        {
            self.aligning_heading = true;
        }

        // 3. Check starting 3D clearance & whether monotonic-ESDF margin departure is active.
        let cyl_rad = grid.grid.cylinder_radius().max(0.10);
        let cyl_off = grid.grid.cylinder_offset().max(0.0);
        let (start_sy, start_cy) = yaw.sin_cos();
        let (_, _, start_cross, start_tan_cos, start_tan_sin, _, start_slope_sin, _) =
            self.project_local(pos[0], pos[1], 0);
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
        let (inflight_u, delay_frac) = if has_live_preds && self.cmd_hist_len > 0 {
            let n_hist = self.cmd_hist_len as usize;
            let inv_n = 1.0 / (n_hist as f64);
            let mut sum = [0.0; 3];
            for c in &self.cmd_hist[..n_hist] {
                sum[0] += c.vx;
                sum[1] += c.vy;
                sum[2] += c.wz;
            }
            (
                [sum[0] * inv_n, sum[1] * inv_n, sum[2] * inv_n],
                ((n_hist as f64) * 0.02 / HORIZON_DT_S).min(0.50),
            )
        } else {
            (init_exec_u, 0.0)
        };

        self.prepare_pred_cache(grid, pos, start_cy, start_sy, cyl_off);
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
        let goal_yaw_sc = goal_yaw.filter(|g| g.is_finite()).map(|g| g.sin_cos());

        // Target point along reference path at horizon reach.
        let horizon_reach = (v_max * (HORIZON_STEPS as f64) * HORIZON_DT_S).clamp(1.2, REF_WINDOW_M);
        let target_s = (start_s + horizon_reach).min(self.ref_total_s);
        let target_pt = self.sample_ref_at_s(target_s);

        // Update detour-side hold decay when robot returns to centerline with clear sightline.
        if self.detour_hold_ticks > 0 {
            self.detour_hold_ticks -= 1;
            if self.detour_hold_ticks == 0 && start_cross.abs() < 0.10 {
                self.detour_side = 0;
            }
        }

        // 5. Two-phase candidate generation & specialized 3D evaluation with lossless branch-and-bound:
        //    - Evaluate 12 core cruise seeds first to establish a tight `min_cost` and detect clutter.
        //    - In tight/cluttered/dynamic scenes, evaluate the remaining 24 emergency/yield seeds
        //      BEFORE noise so all 44 noise rollouts prune immediately against the tightest `min_cost`.
        //    - In open cruise, skip emergency seeds + broad noise and evaluate only 32 fine perturbations.
        let has_preds = self.pred_cache_len > 0;
        let esdf_res_m = esdf.resolution_m() as f64;
        let eff_esdf_margin = if has_preds {
            esdf_margin.min(0.20)
        } else {
            esdf_margin
        };
        let crit_margin = if has_preds { 0.05 } else { 0.10 };
        let mut ctx = RolloutCtx {
            start_pos: pos,
            start_yaw: yaw,
            start_cy,
            start_sy,
            init_exec_u,
            inflight_u,
            delay_frac,
            start_s,
            target_s,
            target_pt,
            goal_xyz,
            goal_yaw_sc,
            align_terminal_yaw,
            v_max,
            cyl_rad,
            cyl_off,
            in_start_margin,
            reverse_yield: false,
            departure_floor,
            esdf_valid: esdf.valid(),
            esdf_safe_shell: cyl_rad + 0.75 * esdf_res_m + grid.grid.resolution() + 0.02,
            esdf_hard_reject: (cyl_rad - esdf_res_m - 0.02).max(0.05),
            eff_esdf_margin,
            inv_margin: 1.0 / eff_esdf_margin.max(0.10),
            crit_margin,
            inv_crit: 1.0 / crit_margin,
            cross_w: if has_preds { 1.4 } else { 4.2 },
            inv_two_acc: 1.0 / (2.0 * acc_max.max(0.40)),
            end_goal_s_thr: self.ref_total_s - 0.35,
            v_bound_dt: (v_max.max(init_exec_u[0].abs() + init_exec_u[1].abs()) + vy_max)
                * HORIZON_DT_S,
            flat_plane,
            flat_z_slice,
            flat_occ_plane,
            flat_occ_z,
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
            end_yaw_err: start_yaw_err,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        };
        let prune_margin = 14.0 * temp + 1.5;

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

        let need_phase2 = has_preds
            || in_start_margin
            || self.aligning_heading
            || best_k.is_none()
            || best_eval.min_clearance_m < esdf_margin * 0.75
            || (best_eval.end_s - start_s) < 0.65 * horizon_reach.min(self.ref_total_s - start_s);
        let mut total_k = core_k;
        if need_phase2 {
            let after_extra = self.append_extra_seeds(
                total_k, pos, start_cy, start_sy, v_max, vy_max, w_max,
            );
            let after_noise = self.append_noise_candidates(
                after_extra,
                K_NOISE_TOTAL,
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
        } else {
            let after_noise = self.append_noise_candidates(
                total_k,
                K_FINE_NOISE,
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

        let v_rev_max = (0.85 * v_max).clamp(0.30, 0.72);
        let mut relaxed_dyn = false;
        let mut reverse_yielding = false;
        // Measure bottleneck width along the reference centerline (never along robot body yaw,
        // which points at side walls during normal lateral dodges in wide corridors).
        let ref_ahead_esdf = if has_preds && self.ref_total_s > start_s + 0.25 {
            let p_ref = self.sample_ref_at_s((start_s + 0.65).min(self.ref_total_s));
            esdf.distance_m(p_ref) as f64
        } else {
            start_esdf
        };
        let narrow_bottleneck = start_esdf < cyl_rad + 0.38 && start_cross.abs() < 0.18;
        let aligned_with_choke = (start_cy * start_tan_cos + start_sy * start_tan_sin) > 0.90;
        let in_choke = narrow_bottleneck
            || (aligned_with_choke
                && start_cross.abs() < 0.20
                && ref_ahead_esdf < cyl_rad + 0.38);
        let forward_stalled_in_choke = match best_k {
            None => true,
            Some(_) => (best_eval.end_s - start_s) < 0.45,
        };
        // Check if any tracked dynamic actor is closing in ahead inside the narrow bottleneck.
        let actor_closing_ahead = in_choke
            && self.pred_cache[..self.pred_cache_len].iter().any(|p| {
                let dx = p.end_xy[0][0] - pos[0];
                let dy = p.end_xy[0][1] - pos[1];
                let fwd = dx * start_tan_cos + dy * start_tan_sin;
                let lat = -dx * start_tan_sin + dy * start_tan_cos;
                let vx_p = (p.end_xy[3][0] - p.end_xy[0][0]) / (3.0 * HORIZON_DT_S);
                let vy_p = (p.end_xy[3][1] - p.end_xy[0][1]) / (3.0 * HORIZON_DT_S);
                let closing = dx * vx_p + dy * vy_p < -0.10;
                fwd > -0.15 && fwd < 2.6 && lat.abs() < 0.65 && closing
            });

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
            let rev_k = self.build_reverse_yield_seeds(
                pos,
                start_cy,
                start_sy,
                v_rev_max,
                vy_max,
                w_max,
            );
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
            if best_k.is_none() {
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

        if best_k.is_none() && has_preds && !narrow_bottleneck {
            // Emergency 2nd-chance evasive escape in passable corridors: never freeze dead on
            // the centerline when stale/noisy 1.0 s predictions reject all candidates — keep
            // static 3D collision strictly hard, forbid advancing closer into point-blank actors
            // at t=0, and use a front-loaded dynamic barrier to pull into an open shoulder.
            relaxed_dyn = true;
            self.eval_range(
                0..total_k,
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

        let Some(best_idx) = best_k else {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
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
        let v_lo = if reverse_yielding { -v_rev_max } else { 0.0 };

        // 6. Softmax-weighted control fusion + Savitzky-Golay filter with 3D collision re-check.
        let mut u_blend = [[0.0; 3]; HORIZON_STEPS];
        let mut w_sum = 0.0;
        let best_side = self.lateral_bias[best_idx];
        let best_wz0 = self.candidates[best_idx][0][2];
        // Sharpen softmax temperature under active dynamic obstacles so evasive turns stay decisive.
        let eff_temp = if has_preds { (temp * 0.55).max(0.12) } else { temp };
        let inv_temp = 1.0 / eff_temp;
        let side_guard_thr = if has_preds { 0.04 } else { 0.14 };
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
            if has_preds && best_wz0.abs() > 0.25 && self.candidates[k][0][2] * best_wz0 < -0.05 {
                continue;
            }
            let diff = ((self.costs[k] - min_cost) * inv_temp).min(40.0);
            let w = (-diff).exp();
            if w > 1e-6 {
                w_sum += w;
                let cand = &self.candidates[k];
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

        let u_sg = if has_preds
            && ((u_blend[0][2] - self.last_cmd.wz).abs() > 0.35 || reverse_yielding)
        {
            // Skip t=0 lag toward stale `last_cmd` when initiating a decisive dynamic evasion.
            savitzky_golay_smooth(
                &u_blend,
                LtNavTwist {
                    vx: u_blend[0][0],
                    vy: u_blend[0][1],
                    wz: u_blend[0][2],
                },
                v_lo,
                v_max,
                vy_max,
                w_max,
            )
        } else {
            savitzky_golay_smooth(&u_blend, self.last_cmd, v_lo, v_max, vy_max, w_max)
        };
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
        if star_eval.lateral_bias.abs() > lock_thr {
            let cand_side = if star_eval.lateral_bias > 0.0 { 1 } else { -1 };
            let reversing_hold = self.detour_side != 0
                && self.detour_hold_ticks > 0
                && cand_side != self.detour_side;
            if !reversing_hold || star_eval.lateral_bias.abs() > 0.28 {
                self.detour_side = cand_side;
                self.detour_hold_ticks = if self.pred_cache_len > 0 { 50 } else { 30 };
            }
        }

        // 7. Dead-end / no-progress check so BlockageGate + RotateRecovery escalate cleanly.
        let has_active_preds = !grid.grid.predictions().is_empty();
        let s_gain = star_eval.end_s - start_s;
        let goal_gain = d_goal_xy - star_eval.end_goal_dist;
        let yaw_gain = start_yaw_err.abs() - star_eval.end_yaw_err.abs();
        let max_cmd_v = u_star
            .iter()
            .take(4)
            .map(|u| u[0].hypot(u[1]))
            .fold(0.0_f64, f64::max);
        let max_cmd_w = u_star
            .iter()
            .take(4)
            .map(|u| u[2].abs())
            .fold(0.0_f64, f64::max);

        let no_motion = max_cmd_v < 0.03 && max_cmd_w < 0.08;
        // Allow active lateral pull-over / turn-off / evasive maneuvers around moving obstacles.
        let evasive_yield = has_active_preds
            && (star_eval.lateral_bias.abs() > 0.10 || max_cmd_v >= 0.08 || max_cmd_w >= 0.35);
        let no_progress = s_gain < 0.06
            && goal_gain < 0.04
            && yaw_gain < 0.10
            && !star_eval.escaped_margin
            && !evasive_yield;
        if d_goal_xy > acc_rad * 1.1 && (no_motion || no_progress) {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_progress");
        }

        // 7b. High-water-mark progress watchdog: detects static concave U-traps / local minima
        // where the robot stops, rocks, or paces sideways along a dead-end wall without advancing
        // path arc-length or reducing goal distance for >= 2.0 s.
        let stall_timeout = if reverse_yielding {
            STALL_TIMEOUT_DYNAMIC_S + 2.5
        } else if has_active_preds {
            STALL_TIMEOUT_DYNAMIC_S
        } else {
            STALL_TIMEOUT_STATIC_S
        };
        let mut stalled = false;
        match self.progress_anchor_t {
            None => {
                self.progress_anchor_yaw_err = start_yaw_err.abs();
                self.best_progress_s = start_s;
                self.best_goal_dist = d_goal_xy;
                self.progress_anchor_t = Some(now_s);
            }
            Some(anchor_t) => {
                let aligned_gain = self.progress_anchor_yaw_err - start_yaw_err.abs();
                let clear_resumption = self.consecutive_blocked > 0
                    && !has_active_preds
                    && (s_gain >= 0.25 || (s_gain >= 0.15 && yaw_gain >= 0.20));
                let advanced_s = (start_s - self.best_progress_s) >= 0.12;
                let closer_goal = (self.best_goal_dist - d_goal_xy) >= 0.12;
                let made_progress = advanced_s
                    || closer_goal
                    || (aligned_gain >= 0.25 && self.progress_anchor_yaw_err > 0.55)
                    || clear_resumption;
                if made_progress {
                    self.best_progress_s = self.best_progress_s.max(start_s);
                    self.best_goal_dist = self.best_goal_dist.min(d_goal_xy);
                    self.progress_anchor_yaw_err = start_yaw_err.abs();
                    self.progress_anchor_t = Some(now_s);
                } else if now_s - anchor_t >= stall_timeout && s_gain < 0.25 && yaw_gain < 0.25 {
                    stalled = true;
                }
            }
        }
        if stalled && d_goal_xy > acc_rad * 1.1 {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_local_minima_stall");
        }

        // 8. Shift warm-start horizon forward for next tick.
        for t in 0..(HORIZON_STEPS - 1) {
            self.u_seq[t] = u_star[t + 1];
        }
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
        let eff_w_acc = if has_active_preds {
            (2.2 * w_acc_max).max(4.5)
        } else {
            w_acc_max
        };
        let eff_acc = if has_active_preds {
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
        if d_goal_xy > acc_rad * 1.1
            && !has_active_preds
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
        let exec_yaw_err = if reverse_yielding {
            0.0
        } else if execution_frozen || raw_cmd.vx < 0.08 {
            start_yaw_err
        } else {
            let step_dir = if local_path.len() >= 3 {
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
            };
            step_dir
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
            margin_escaping: in_start_margin,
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

        // Compute total path length and find closest segment with forward cursor bias.
        let mut cum_s = 0.0;
        let mut total_len = 0.0;
        for i in 0..(n - 1) {
            total_len += (pts[i + 1][0] - pts[i][0]).hypot(pts[i + 1][1] - pts[i][1]);
        }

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

        for i in 0..best_seg {
            cum_s += (pts[i + 1][0] - pts[i][0]).hypot(pts[i + 1][1] - pts[i][1]);
        }
        let seg_len = (pts[best_seg + 1][0] - pts[best_seg][0])
            .hypot(pts[best_seg + 1][1] - pts[best_seg][1]);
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
        self.ref_total_s = if count > 0 {
            self.ref_local[count - 1].s
        } else {
            start_s
        };
        (start_s, progress)
    }

    #[inline]
    fn sample_ref_at_s(&self, s_query: f64) -> [f64; 3] {
        if self.ref_len == 0 {
            return [0.0; 3];
        }
        if self.ref_len == 1 || s_query <= self.ref_local[0].s {
            return self.ref_local[0].pos;
        }
        let last = self.ref_len - 1;
        if s_query >= self.ref_local[last].s {
            return self.ref_local[last].pos;
        }
        for i in 0..last {
            let a = self.ref_local[i];
            let b = self.ref_local[i + 1];
            if s_query <= b.s {
                let ds = (b.s - a.s).max(1e-6);
                let frac = ((s_query - a.s) / ds).clamp(0.0, 1.0);
                return [
                    a.pos[0] + frac * (b.pos[0] - a.pos[0]),
                    a.pos[1] + frac * (b.pos[1] - a.pos[1]),
                    a.pos[2] + frac * (b.pos[2] - a.pos[2]),
                ];
            }
        }
        self.ref_local[last].pos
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
        let tc = a.tan_cos + best_t * a.seg_dtan_cos;
        let ts = a.tan_sin + best_t * a.seg_dtan_sin;
        let t_l2 = tc * tc + ts * ts;
        let (tan_cos, tan_sin) = if t_l2 > 0.999 {
            (tc, ts)
        } else if t_l2 > 1e-12 {
            let inv = 1.0 / t_l2.sqrt();
            (tc * inv, ts * inv)
        } else {
            (a.tan_cos, a.tan_sin)
        };
        (s, best_d2, signed_cross, tan_cos, tan_sin, z, slope_sin, best_i)
    }

    #[allow(clippy::too_many_arguments)]
    fn prepare_pred_cache(
        &mut self,
        grid: &ScanGridView<'_>,
        start_pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        cyl_off: f64,
    ) {
        let preds = grid.grid.predictions();
        let (pred_age, pred_horizon) = grid.grid.prediction_timing();
        if preds.is_empty() || pred_horizon <= 0.0 {
            self.pred_cache_len = 0;
            return;
        }
        let inv_h = 1.0 / pred_horizon;
        let ray_scale = (0.75 * inv_h).clamp(0.4, 1.0);
        // Grow dynamic collision & repulsion margins modestly with tracker latency (`pred_age`)
        // to absorb stale velocity-estimation drift (0 cm at fresh scan, up to 6 cm at >250 ms lag).
        let age_hard_pad = (pred_age.max(0.0) * 0.22).min(0.06);
        let age_pad = (pred_age.max(0.0) * 0.20).min(0.10);
        let fx0 = start_pos[0] + cyl_off * start_cy;
        let fy0 = start_pos[1] + cyl_off * start_sy;
        let rx0 = start_pos[0] - cyl_off * start_cy;
        let ry0 = start_pos[1] - cyl_off * start_sy;
        let n = preds.len().min(MAX_FAST_PREDS);
        self.pred_cache_len = n;
        for (slot, pred) in self.pred_cache[..n].iter_mut().zip(preds.iter()) {
            let pdx = pred.end_x - pred.start_x;
            let pdy = pred.end_y - pred.start_y;
            let plen_sq = pdx * pdx + pdy * pdy;
            let base_t = pred_age;
            let hard_r = pred.radius + age_hard_pad;
            let dyn_buf = hard_r + 0.42 + age_pad;
            let stop_r = hard_r + 0.10;
            let tube_r = hard_r + 0.10 + 0.5 * age_pad;
            let (has_tube, rdx, rdy, inv_rlen_sq) = if plen_sq > 0.04 {
                let rdx = pdx * ray_scale;
                let rdy = pdy * ray_scale;
                (true, rdx, rdy, 1.0 / (rdx * rdx + rdy * rdy))
            } else {
                (false, 0.0, 0.0, 0.0)
            };
            let f0 = (base_t * inv_h).clamp(0.0, 1.35);
            let px0 = pred.start_x + f0 * pdx;
            let py0 = pred.start_y + f0 * pdy;
            let init_sep_sq = ((fx0 - px0) * (fx0 - px0) + (fy0 - py0) * (fy0 - py0))
                .min((rx0 - px0) * (rx0 - px0) + (ry0 - py0) * (ry0 - py0));
            slot.min_z = pred.min_z;
            slot.max_z = pred.max_z;
            slot.hard_r = hard_r;
            slot.hard_r_sq = hard_r * hard_r;
            slot.dyn_buf = dyn_buf;
            slot.dyn_buf_sq = dyn_buf * dyn_buf;
            slot.near_r = hard_r + 0.08 + 0.5 * age_pad;
            slot.stop_r = stop_r;
            slot.stop_r_sq = stop_r * stop_r;
            slot.tube_r = tube_r;
            slot.tube_r_sq = tube_r * tube_r;
            slot.inv_tube_r = 1.0 / tube_r.max(0.20);
            slot.rdx = rdx;
            slot.rdy = rdy;
            slot.inv_rlen_sq = inv_rlen_sq;
            slot.has_tube = has_tube;
            slot.init_sep_sq = init_sep_sq;
            slot.curr_xy = [px0, py0];
            slot.start_xy = [pred.start_x, pred.start_y];
            for t in 0..HORIZON_STEPS {
                let f_mid = ((base_t + (t as f64 + 0.5) * HORIZON_DT_S) * inv_h).clamp(0.0, 1.35);
                let f_end = ((base_t + (t as f64 + 1.0) * HORIZON_DT_S) * inv_h).clamp(0.0, 1.35);
                slot.mid_xy[t] = [pred.start_x + f_mid * pdx, pred.start_y + f_mid * pdy];
                slot.end_xy[t] = [pred.start_x + f_end * pdx, pred.start_y + f_end * pdy];
            }
        }
    }

    /// Build the 12 core cruise seeds (warm-start, pure pursuit, forward arc fan, S-dodge).
    #[allow(clippy::too_many_arguments)]
    fn build_core_seeds(
        &mut self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        start_s: f64,
        d_goal_xy: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let mut idx = 0usize;

        // Seed 0: pure warm-start elitism anchor.
        self.candidates[idx] = self.u_seq;
        for step_u in &mut self.candidates[idx] {
            step_u[0] = step_u[0].clamp(0.0, v_max);
            step_u[1] = step_u[1].clamp(-vy_max, vy_max);
            step_u[2] = step_u[2].clamp(-w_max, w_max);
        }
        idx += 1;

        // Seeds 1..=2: spatial pure-pursuit seeds at 2 speed scales (fast cold-start convergence).
        for &v_scale in &[1.0_f64, 0.55] {
            self.candidates[idx] = self.build_pursuit_seed(
                pos,
                start_cy,
                start_sy,
                start_s,
                d_goal_xy,
                v_max * v_scale,
                vy_max,
                w_max,
            );
            idx += 1;
        }

        // Fast forward arc fan spanning full left/right turn envelope.
        let wz_fracs = [0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72];
        let vx_fast = (0.95 * v_max).clamp(0.0, v_max);
        for &wf in &wz_fracs {
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[vx_fast, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
        }

        // Fast S-curve dodge-and-rejoin arcs (left/right).
        for &w1 in &[0.70_f64, -0.70] {
            let w2 = -0.45 * w1.signum();
            let vx = (0.60 * v_max).clamp(0.0, v_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            for (t, u) in seq.iter_mut().enumerate() {
                let wf = if t < 4 {
                    w1
                } else if t < 9 {
                    w2
                } else {
                    0.0
                };
                *u = [vx, 0.0, (wf * w_max).clamp(-w_max, w_max)];
            }
            self.candidates[idx] = seq;
            idx += 1;
        }
        idx
    }

    /// Append tight-space, dynamic-yield, strafe, and in-place turn seeds (runs BEFORE noise in
    /// cluttered/dynamic scenes so branch-and-bound prunes noise rollouts aggressively).
    #[allow(clippy::too_many_arguments)]
    fn append_extra_seeds(
        &mut self,
        start_idx: usize,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let mut idx = start_idx;
        let max_seeds = K_MAX_SEEDS;

        // Slow forward arc fan.
        let wz_fracs = [0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72];
        let vx_slow = (0.48 * v_max).clamp(0.0, v_max);
        for &wf in &wz_fracs {
            if idx >= max_seeds {
                break;
            }
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[vx_slow, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
        }

        // Sharp S-curve dodge-and-rejoin arcs.
        for &(w1, w2) in &[(0.95_f64, -0.65_f64), (-0.95, 0.65)] {
            if idx >= max_seeds {
                break;
            }
            let vx = (0.45 * v_max).clamp(0.0, v_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            for (t, u) in seq.iter_mut().enumerate() {
                let wf = if t < 4 {
                    w1
                } else if t < 9 {
                    w2
                } else {
                    0.0
                };
                *u = [vx, 0.0, (wf * w_max).clamp(-w_max, w_max)];
            }
            self.candidates[idx] = seq;
            idx += 1;
        }

        // Parallel-lane tangent alignment seeds.
        for &(vf, vy_sign) in &[(0.65_f64, 1.0_f64), (0.65_f64, -1.0_f64)] {
            if idx >= max_seeds {
                break;
            }
            self.candidates[idx] = self.build_parallel_lane_seed(
                pos,
                start_cy,
                start_sy,
                (vf * v_max).clamp(0.0, v_max),
                vy_sign * vy_max,
                w_max,
            );
            idx += 1;
        }

        // Strafe-assisted tight corridor centering & passing.
        let strafe_specs: [(f64, f64, f64); 4] = [
            (0.45, 0.85, 0.0),
            (0.45, -0.85, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, -1.0, 0.0),
        ];
        for &(vf, vyf, wf) in &strafe_specs {
            if idx >= max_seeds {
                break;
            }
            let u = [
                (vf * v_max).clamp(0.0, v_max),
                (vyf * vy_max).clamp(-vy_max, vy_max),
                (wf * w_max).clamp(-w_max, w_max),
            ];
            self.candidates[idx] = [u; HORIZON_STEPS];
            idx += 1;
        }

        // Pure in-place rotations above RL gait deadband + full brake.
        for &wf in &[1.0_f64, -1.0, 0.70, -0.70, 0.0] {
            if idx >= max_seeds {
                break;
            }
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[0.0, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
        }

        // Turn-first then walk forward (crucial for 90 deg+ turns from standstill).
        for &sign in &[1.0_f64, -1.0] {
            if idx >= max_seeds {
                break;
            }
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            for (t, u) in seq.iter_mut().enumerate() {
                if t < 5 {
                    *u = [0.0, 0.0, sign * 0.90 * w_max];
                } else {
                    *u = [0.55 * v_max, 0.0, sign * 0.25 * w_max];
                }
            }
            self.candidates[idx] = seq;
            idx += 1;
        }

        // Closed-loop laterally-shifted shoulder-tracking seeds along `ref_local` normals.
        // Adapts cleanly to any current `(y, yaw)` and curved/L-shaped corridors without
        // overshooting into side walls or under-clearing oncoming pedestrians.
        for &(lat_off, v_frac) in &[
            (0.64_f64, 0.90_f64),
            (-0.64, 0.90),
            (0.80, 0.85),
            (-0.80, 0.85),
            (0.62, 0.45),
            (-0.62, 0.45),
        ] {
            if idx >= max_seeds {
                break;
            }
            self.candidates[idx] = self.build_shoulder_seed(
                pos,
                start_cy,
                start_sy,
                lat_off,
                (v_frac * v_max).clamp(0.0, v_max),
                vy_max,
                w_max,
            );
            idx += 1;
        }
        idx
    }

    fn append_noise_candidates(
        &mut self,
        start_idx: usize,
        noise_count: usize,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let mut idx = start_idx;
        let limit = noise_count.min(K_NOISE_TOTAL);
        for k in 0..limit {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let noise = &self.noise_bank[k];
            let dst = &mut self.candidates[idx];
            for t in 0..HORIZON_STEPS {
                dst[t] = [
                    (self.u_seq[t][0] + noise[t][0] * v_max).clamp(0.0, v_max),
                    (self.u_seq[t][1] + noise[t][1] * vy_max).clamp(-vy_max, vy_max),
                    (self.u_seq[t][2] + noise[t][2] * w_max).clamp(-w_max, w_max),
                ];
            }
            idx += 1;
        }
        idx
    }

    #[allow(clippy::too_many_arguments)]
    fn eval_range(
        &mut self,
        range: std::ops::Range<usize>,
        ctx: &RolloutCtx<'_>,
        flat_fast: bool,
        has_preds: bool,
        relaxed_dyn: bool,
        prune_margin: f64,
        min_cost: &mut f64,
        best_k: &mut Option<usize>,
        feasible_count: &mut usize,
        best_eval: &mut RolloutEval,
    ) {
        match (flat_fast, has_preds, relaxed_dyn) {
            (true, false, _) => self.eval_range_spec::<true, false, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (true, true, false) => self.eval_range_spec::<true, true, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (true, true, true) => self.eval_range_spec::<true, true, true>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (false, false, _) => self.eval_range_spec::<false, false, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (false, true, false) => self.eval_range_spec::<false, true, false>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
            (false, true, true) => self.eval_range_spec::<false, true, true>(
                range, ctx, prune_margin, min_cost, best_k, feasible_count, best_eval,
            ),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn eval_range_spec<const FLAT_FAST: bool, const HAS_PREDS: bool, const RELAXED_DYN: bool>(
        &mut self,
        range: std::ops::Range<usize>,
        ctx: &RolloutCtx<'_>,
        prune_margin: f64,
        min_cost: &mut f64,
        best_k: &mut Option<usize>,
        feasible_count: &mut usize,
        best_eval: &mut RolloutEval,
    ) {
        for k in range {
            let cost_cutoff = if *min_cost < INFEASIBLE_COST * 0.5 {
                *min_cost + prune_margin
            } else {
                INFEASIBLE_COST
            };
            let eval = self.evaluate_rollout_impl::<FLAT_FAST, HAS_PREDS, false, RELAXED_DYN>(
                &self.candidates[k],
                ctx,
                cost_cutoff,
            );
            self.feasible[k] = eval.feasible;
            self.costs[k] = eval.cost;
            self.lateral_bias[k] = eval.lateral_bias;
            if eval.feasible {
                *feasible_count += 1;
                if eval.cost < *min_cost {
                    *min_cost = eval.cost;
                    *best_k = Some(k);
                    *best_eval = eval;
                }
            }
        }
    }

    #[inline]
    fn eval_exact(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
        has_preds: bool,
        relaxed_dyn: bool,
    ) -> RolloutEval {
        match (has_preds, relaxed_dyn) {
            (false, _) => {
                self.evaluate_rollout_impl::<false, false, true, false>(seq, ctx, INFEASIBLE_COST)
            }
            (true, false) => {
                self.evaluate_rollout_impl::<false, true, true, false>(seq, ctx, INFEASIBLE_COST)
            }
            (true, true) => {
                self.evaluate_rollout_impl::<false, true, true, true>(seq, ctx, INFEASIBLE_COST)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn build_pursuit_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        start_s: f64,
        _d_goal_xy: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;
        let _ = start_s;
        let la = (0.45 + 0.35 * v_cap).clamp(0.45, 0.90);

        for step_u in &mut seq {
            let (s_cur, _, _, _, _, _, _, next_hint) = self.project_local(sx, sy, hint);
            hint = next_hint;
            let target = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let dx = target[0] - sx;
            let dy = target[1] - sy;
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 0.0064 {
                *step_u = [0.0; 3];
                continue;
            }
            let dist = dist_sq.sqrt();
            let err_fwd = cy * dx + s_y * dy;
            let err_lat = -s_y * dx + cy * dy;
            let yaw_err = err_lat.atan2(err_fwd);
            let wz = (1.9 * yaw_err).clamp(-w_max, w_max);
            let ay = yaw_err.abs();
            let align_scale = if ay >= 1.10 {
                0.0
            } else if ay <= 0.30 {
                1.0
            } else {
                1.0 - (ay - 0.30) * (1.0 / 0.80)
            };
            let vx = (v_cap * align_scale * (dist * (1.0 / 0.45)).clamp(0.25, 1.0)).clamp(0.0, v_cap);
            let vy = if align_scale > 0.25 {
                (0.45 * err_lat).clamp(-vy_max * 0.5, vy_max * 0.5)
            } else {
                0.0
            };
            *step_u = [vx, vy, wz];
            let half_d = 0.5 * wz * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - s_y * sh;
            let ms = s_y * ch + cy * sh;
            sx += (vx * mc - vy * ms) * HORIZON_DT_S;
            sy += (vx * ms + vy * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            s_y = ms * ch + mc * sh;
        }
        seq
    }

    #[allow(clippy::too_many_arguments)]
    fn build_shoulder_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        lateral_offset_m: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;
        let la_cruise = (0.35 + 0.20 * v_cap).clamp(0.35, 0.55);

        for step_u in &mut seq {
            let (s_cur, _, signed_cross, tan_cos, tan_sin, _, _, next_hint) =
                self.project_local(sx, sy, hint);
            hint = next_hint;
            // Cut sharply off the centerline until near the target shoulder, then lengthen
            // lookahead so the chassis straightens cleanly parallel to the corridor wall.
            let lat_rem = (lateral_offset_m - signed_cross).abs();
            let la = if lat_rem > 0.22 { 0.30 } else { la_cruise };
            let base = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            // Offset target along left-hand path normal `(-tan_sin, tan_cos)`.
            let tx = base[0] - lateral_offset_m * tan_sin;
            let ty = base[1] + lateral_offset_m * tan_cos;
            let dx = tx - sx;
            let dy = ty - sy;
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 0.0064 {
                *step_u = [0.0; 3];
                continue;
            }
            let err_fwd = cy * dx + s_y * dy;
            let err_lat = -s_y * dx + cy * dy;
            let yaw_err = err_lat.atan2(err_fwd);
            let wz = (2.6 * yaw_err).clamp(-w_max, w_max);
            let ay = yaw_err.abs();
            let align_scale = if ay >= 1.25 {
                0.45
            } else if ay <= 0.45 {
                1.0
            } else {
                1.0 - 0.55 * (ay - 0.45) * (1.0 / 0.80)
            };
            let vx = (v_cap * align_scale).clamp(0.0, v_cap);
            let vy = (0.85 * err_lat).clamp(-vy_max, vy_max);
            *step_u = [vx, vy, wz];
            let half_d = 0.5 * wz * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - s_y * sh;
            let ms = s_y * ch + cy * sh;
            sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
            sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            s_y = ms * ch + mc * sh;
        }
        seq
    }

    /// Build controlled reverse-yield seeds for impassable narrow bottlenecks with oncoming
    /// dynamic actors (backs up centered along `ref_local` tangent; strictly checked against
    /// rear 3D static voxels in `evaluate_rollout_impl`).
    #[allow(clippy::too_many_arguments)]
    fn build_reverse_yield_seeds(
        &mut self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        v_rev_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        let specs: [(f64, f64, f64, bool); 7] = [
            (1.0, 0.0, 0.0, true),
            (0.75, 0.0, 0.0, true),
            (0.50, 0.0, 0.0, true),
            (0.95, 0.22, 0.0, true),
            (0.95, -0.22, 0.0, true),
            // Wide-bay pull-out reverse curves: rejected inside narrow choke walls, active once
            // rear clears into a wider passing bay so robot swings smoothly off the centerline.
            (1.0, 0.50, -1.0, false),
            (1.0, -0.50, 1.0, false),
        ];
        let mut idx = 0usize;
        for &(v_frac, wz_bias, vy_sign, center_on_ref) in &specs {
            let vx = -(v_frac * v_rev_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            let mut sx = pos[0];
            let mut sy = pos[1];
            let mut cy = start_cy;
            let mut s_y = start_sy;
            let mut hint = 0usize;
            for step_u in &mut seq {
                let (_, _, signed_cross, tan_cos, tan_sin, _, _, next_hint) =
                    self.project_local(sx, sy, hint);
                hint = next_hint;
                let (wz, vy) = if center_on_ref {
                    let cos_e = cy * tan_cos + s_y * tan_sin;
                    let sin_e = cy * tan_sin - s_y * tan_cos;
                    let yaw_err = sin_e.atan2(cos_e);
                    let wz = (2.0 * yaw_err + 0.8 * signed_cross + wz_bias)
                        .clamp(-0.65_f64.min(w_max), 0.65_f64.min(w_max));
                    let vy = (-0.75 * signed_cross).clamp(-vy_max, vy_max);
                    (wz, vy)
                } else {
                    (
                        wz_bias.clamp(-0.65_f64.min(w_max), 0.65_f64.min(w_max)),
                        (vy_sign * vy_max).clamp(-vy_max, vy_max),
                    )
                };
                *step_u = [vx, vy, wz];
                let half_d = 0.5 * wz * HORIZON_DT_S;
                let h2 = half_d * half_d;
                let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
                let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
                let mc = cy * ch - s_y * sh;
                let ms = s_y * ch + cy * sh;
                sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
                sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
                cy = mc * ch - ms * sh;
                s_y = ms * ch + mc * sh;
            }
            self.candidates[idx] = seq;
            idx += 1;
        }
        idx
    }

    fn build_parallel_lane_seed(
        &self,
        pos: [f64; 3],
        start_cy: f64,
        start_sy: f64,
        vx: f64,
        vy_bias: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut cy = start_cy;
        let mut s_y = start_sy;
        let mut hint = 0usize;

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (_, _, _, tan_cos, tan_sin, _, _, next_hint) = self.project_local(sx, sy, hint);
            hint = next_hint;
            let cos_e = cy * tan_cos + s_y * tan_sin;
            let sin_e = cy * tan_sin - s_y * tan_cos;
            let yaw_err = sin_e.atan2(cos_e);
            let wz = (2.2 * yaw_err).clamp(-w_max, w_max);
            let vy = if t < 6 { vy_bias } else { 0.0 };
            *step_u = [vx, vy, wz];
            let half_d = 0.5 * wz * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - s_y * sh;
            let ms = s_y * ch + cy * sh;
            sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
            sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            s_y = ms * ch + mc * sh;
        }
        seq
    }

    #[inline]
    fn evaluate_rollout_impl<
        const FLAT_FAST: bool,
        const HAS_PREDS: bool,
        const EXACT_OCC: bool,
        const RELAXED_DYN: bool,
    >(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        ctx: &RolloutCtx<'_>,
        cost_cutoff: f64,
    ) -> RolloutEval {
        let mut x = ctx.start_pos[0];
        let mut y = ctx.start_pos[1];
        let mut z = ctx.start_pos[2];
        let mut yaw = ctx.start_yaw;
        let mut cy = ctx.start_cy;
        let mut sy = ctx.start_sy;
        let mut hint = 0usize;

        let mut cost = 0.0;
        let mut min_clearance = f64::INFINITY;
        let mut lat_sum = 0.0;
        let mut departed_to_free = !ctx.in_start_margin;
        let mut prev_u = [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz];
        let mut exec_u = ctx.init_exec_u;

        const LAG_ALPHA: f64 = 0.45;
        const QUADRUPED_VY_EFF: f64 = 0.35;
        const PROX_DIST: f64 = 0.28;
        const INV_PROX: f64 = 1.0 / PROX_DIST;
        const DT: f64 = HORIZON_DT_S;

        let cyl_rad = ctx.cyl_rad;
        let cyl_off = ctx.cyl_off;
        let esdf_valid = ctx.esdf_valid;
        let esdf_safe_shell = ctx.esdf_safe_shell;
        let esdf_hard_reject = ctx.esdf_hard_reject;
        let eff_esdf_margin = ctx.eff_esdf_margin;
        let inv_margin = ctx.inv_margin;
        let crit_margin = ctx.crit_margin;
        let inv_crit = ctx.inv_crit;
        let cross_w = ctx.cross_w;
        let inv_two_acc = ctx.inv_two_acc;
        let end_goal_s_thr = ctx.end_goal_s_thr;
        let v_bound_dt = ctx.v_bound_dt;
        let v_max = ctx.v_max;
        let departure_floor = ctx.departure_floor;
        let target_pt = ctx.target_pt;
        let goal_xyz = ctx.goal_xyz;
        let grid = ctx.grid;
        let esdf = ctx.esdf;

        // Unwrap flat-floor plane handles ONCE outside the 18-step loop when FLAT_FAST is enabled.
        let fp_fast = if FLAT_FAST { ctx.flat_plane } else { None };
        let focc_fast = if FLAT_FAST { ctx.flat_occ_plane } else { None };

        let preds = grid.grid.predictions();
        let (pred_age, pred_horizon) = grid.grid.prediction_timing();
        let cached_preds = &self.pred_cache[..self.pred_cache_len];
        let extra_preds = if HAS_PREDS && preds.len() > MAX_FAST_PREDS {
            &preds[MAX_FAST_PREDS..]
        } else {
            &[]
        };

        let mut last_s = ctx.start_s;
        let mut last_tan_cos = ctx.start_cy;
        let mut last_tan_sin = ctx.start_sy;
        let mut last_clearance = 0.0;
        let inflight_u = ctx.inflight_u;
        let delay_frac = ctx.delay_frac;

        let infeasible = |end_s: f64| RolloutEval {
            feasible: false,
            cost: INFEASIBLE_COST,
            end_s,
            end_goal_dist: 0.0,
            end_yaw_err: PI,
            min_clearance_m: 0.0,
            lateral_bias: 0.0,
            escaped_margin: false,
        };

        for (t, &u) in seq.iter().enumerate() {
            let vx = u[0];
            let vy = u[1];
            let wz = u[2];
            // Conservative command-pipeline dead-time at t=0: accounts for in-flight forward
            // coasting before a braking command reaches the motors, without falsely crippling
            // yaw agility or granting optimistic early-release credit on turns.
            let act_vx = if HAS_PREDS && t == 0 && delay_frac > 0.0 && inflight_u[0] > vx + 0.10 {
                delay_frac * inflight_u[0] + (1.0 - delay_frac) * vx
            } else {
                vx
            };
            exec_u[0] += LAG_ALPHA * (act_vx - exec_u[0]);
            exec_u[1] += LAG_ALPHA * (QUADRUPED_VY_EFF * vy - exec_u[1]);
            exec_u[2] += LAG_ALPHA * (wz - exec_u[2]);

            let prev_x = x;
            let prev_y = y;
            let dtheta = exec_u[2] * DT;
            let half_d = 0.5 * dtheta;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - sy * sh;
            let ms = sy * ch + cy * sh;
            x += (exec_u[0] * mc - exec_u[1] * ms) * DT;
            y += (exec_u[0] * ms + exec_u[1] * mc) * DT;
            cy = mc * ch - ms * sh;
            sy = ms * ch + mc * sh;
            if !FLAT_FAST {
                yaw += dtheta;
            }

            let (s_cur, cross_sq, signed_cross, raw_tan_cos, raw_tan_sin, z_ref, slope_sin, next_hint) =
                self.project_local(x, y, hint);
            let body_pitch_sin = if FLAT_FAST || ctx.flat_plane.is_some() || ctx.flat_z_slice.is_some() {
                0.0
            } else {
                z += (z_ref - z).clamp(-0.10, 0.10);
                if slope_sin.abs() > 0.02 {
                    let cos_align = cy * raw_tan_cos + sy * raw_tan_sin;
                    (slope_sin * cos_align).clamp(-0.65, 0.65)
                } else {
                    0.0
                }
            };
            let ox = cyl_off * cy;
            let oy = cyl_off * sy;
            let rx_loc = (x - ctx.start_pos[0]) as f32;
            let ry_loc = (y - ctx.start_pos[1]) as f32;

            // 1. Fast ESDF-first 3D twin-cylinder screening; chosen sequence always checks exact voxels.
            let step_esdf = if FLAT_FAST {
                fp_fast
                    .unwrap()
                    .twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32) as f64
            } else if let Some(fp) = ctx.flat_plane {
                fp.twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32) as f64
            } else if let Some(zs) = ctx.flat_z_slice {
                esdf.twin_cylinder_distance_flat(x, y, ox, oy, zs) as f64
            } else if esdf_valid {
                esdf.twin_cylinder_distance_pitched([x, y, z], cy, sy, cyl_off, cyl_off * body_pitch_sin)
                    as f64
            } else {
                esdf.max_dist_m() as f64
            };
            if !EXACT_OCC && esdf_valid && departed_to_free && step_esdf < esdf_hard_reject {
                return infeasible(last_s);
            }
            let occ = if FLAT_FAST {
                if !departed_to_free || step_esdf <= esdf_safe_shell {
                    focc_fast
                        .unwrap()
                        .twin_cylinder_local(rx_loc, ry_loc, ox as f32, oy as f32)
                } else {
                    0
                }
            } else if EXACT_OCC || !esdf_valid || !departed_to_free || step_esdf <= esdf_safe_shell
            {
                if let Some(z_plane_off) = ctx.flat_occ_z {
                    grid.cylinder_occupancy_flat(x, y, ox, oy, z_plane_off)
                } else {
                    grid.cylinder_occupancy_pitched(
                        [x, y, z],
                        yaw,
                        cy,
                        sy,
                        cyl_off * body_pitch_sin,
                    )
                }
            } else {
                0
            };
            if occ != 0 && departed_to_free {
                return infeasible(last_s);
            }
            let clearance = (step_esdf - cyl_rad).max(0.0);
            last_clearance = clearance;
            if clearance < min_clearance {
                min_clearance = clearance;
            }
            if occ != 0 {
                if grid.grid.no_go_pose([x, y, z], yaw, 0.0) || step_esdf < departure_floor {
                    return infeasible(last_s);
                }
                cost += 12.0 * (cyl_rad + 0.06 - step_esdf).max(0.0);
            } else {
                departed_to_free = true;
            }

            hint = next_hint;
            last_s = s_cur;
            let (tan_cos, tan_sin) = if s_cur >= end_goal_s_thr {
                let gx = goal_xyz[0] - x;
                let gy = goal_xyz[1] - y;
                let g2 = gx * gx + gy * gy;
                if g2 > 0.0036 {
                    let inv_g = 1.0 / g2.sqrt();
                    (gx * inv_g, gy * inv_g)
                } else {
                    (raw_tan_cos, raw_tan_sin)
                }
            } else {
                (raw_tan_cos, raw_tan_sin)
            };
            last_tan_cos = tan_cos;
            last_tan_sin = tan_sin;
            lat_sum += signed_cross;

            // 2. 3D timed dynamic obstacle predictions (compiled out completely when HAS_PREDS = false).
            if HAS_PREDS {
                let mx = 0.5 * (prev_x + x);
                let my = 0.5 * (prev_y + y);
                let mfx = mx + cyl_off * mc;
                let mfy = my + cyl_off * ms;
                let mrx = mx - cyl_off * mc;
                let mry = my - cyl_off * ms;
                let fx = x + ox;
                let fy = y + oy;
                let rx = x - ox;
                let ry = y - oy;
                for pred in cached_preds {
                    if z < pred.min_z || z > pred.max_z {
                        continue;
                    }
                    let [px_m, py_m] = pred.mid_xy[t];
                    let [px, py] = pred.end_xy[t];
                    let d_mid_sq = ((mfx - px_m) * (mfx - px_m) + (mfy - py_m) * (mfy - py_m))
                        .min((mrx - px_m) * (mrx - px_m) + (mry - py_m) * (mry - py_m));
                    let d_end_sq = ((fx - px) * (fx - px) + (fy - py) * (fy - py))
                        .min((rx - px) * (rx - px) + (ry - py) * (ry - py));
                    let d_dyn_sq = d_mid_sq.min(d_end_sq);
                    if d_dyn_sq <= pred.hard_r_sq {
                        // Strict hard rejection over near-term [0.0, 1.0 s] in the normal pass.
                        // In the 2nd-chance emergency escape pass (only triggered when zero
                        // rollouts pass strict rejection), keep static 3D collision strictly hard,
                        // forbid driving forward closer into a point-blank actor at t=0, and use
                        // a front-loaded dynamic barrier to escape into an open shoulder.
                        if !RELAXED_DYN && t < 10 {
                            return infeasible(last_s);
                        }
                        if RELAXED_DYN
                            && t == 0
                            && vx > 0.05
                            && pred.init_sep_sq <= (pred.hard_r + 0.04) * (pred.hard_r + 0.04)
                        {
                            let [cx0, cy0] = pred.curr_xy;
                            let d_curr_sq = ((fx - cx0) * (fx - cx0) + (fy - cy0) * (fy - cy0))
                                .min((rx - cx0) * (rx - cx0) + (ry - cy0) * (ry - cy0));
                            if d_curr_sq < pred.init_sep_sq - 0.004 {
                                return infeasible(last_s);
                            }
                        }
                        let d_dyn = d_dyn_sq.sqrt();
                        let pen = (pred.hard_r - d_dyn) * (1.0 / 0.25);
                        if RELAXED_DYN {
                            let base_w = if t < 6 { 520.0 } else { 260.0 };
                            cost += (base_w + 900.0 * pen * pen) * DT;
                        } else {
                            cost += (140.0 + 360.0 * pen * pen) * DT;
                        }
                    } else if d_dyn_sq < pred.dyn_buf_sq {
                        let d_dyn = d_dyn_sq.sqrt();
                        let pen = (pred.dyn_buf - d_dyn) * (1.0 / 0.42);
                        cost += 22.0 * pen * pen * DT;
                        if d_dyn < pred.near_r {
                            let npen = (pred.near_r - d_dyn) * (1.0 / 0.08);
                            cost += 60.0 * npen * npen * DT;
                        }
                    }
                    // Short-term sudden-stop guard: discourage diving straight into where a moving
                    // pedestrian was just observed (protects against abrupt stops on centerline).
                    if t < 4 {
                        let [sx0, sy0] = pred.start_xy;
                        let d_stop0_sq = ((fx - sx0) * (fx - sx0) + (fy - sy0) * (fy - sy0))
                            .min((rx - sx0) * (rx - sx0) + (ry - sy0) * (ry - sy0));
                        if d_stop0_sq < pred.stop_r_sq {
                            let spen = (pred.stop_r - d_stop0_sq.sqrt()) * (1.0 / 0.16);
                            cost += 45.0 * spen * spen * DT;
                        }
                    }
                    if pred.has_tube {
                        let u_proj = (((x - px) * pred.rdx + (y - py) * pred.rdy)
                            * pred.inv_rlen_sq)
                            .clamp(0.0, 1.0);
                        let qx = px + u_proj * pred.rdx;
                        let qy = py + u_proj * pred.rdy;
                        let d_tube_sq = ((fx - qx) * (fx - qx) + (fy - qy) * (fy - qy))
                            .min((rx - qx) * (rx - qx) + (ry - qy) * (ry - qy));
                        if d_tube_sq < pred.tube_r_sq {
                            let tpen = (pred.tube_r - d_tube_sq.sqrt()) * pred.inv_tube_r;
                            cost += 28.0 * tpen * tpen * DT;
                        }
                    }
                }
                if !extra_preds.is_empty() {
                    let t_mid = (t as f64 + 0.5) * DT;
                    let t_end = (t as f64 + 1.0) * DT;
                    let inv_h = 1.0 / pred_horizon;
                    for pred in extra_preds {
                        if z < pred.min_z || z > pred.max_z {
                            continue;
                        }
                        let pdx = pred.end_x - pred.start_x;
                        let pdy = pred.end_y - pred.start_y;
                        let f_mid = ((pred_age + t_mid) * inv_h).clamp(0.0, 1.35);
                        let px_m = pred.start_x + f_mid * pdx;
                        let py_m = pred.start_y + f_mid * pdy;
                        let f_end = ((pred_age + t_end) * inv_h).clamp(0.0, 1.35);
                        let px = pred.start_x + f_end * pdx;
                        let py = pred.start_y + f_end * pdy;
                        let d_dyn_sq = ((mfx - px_m) * (mfx - px_m) + (mfy - py_m) * (mfy - py_m))
                            .min((mrx - px_m) * (mrx - px_m) + (mry - py_m) * (mry - py_m))
                            .min(
                                ((fx - px) * (fx - px) + (fy - py) * (fy - py))
                                    .min((rx - px) * (rx - px) + (ry - py) * (ry - py)),
                            );
                        let hard_r = pred.radius;
                        if d_dyn_sq <= hard_r * hard_r {
                            if !RELAXED_DYN && t < 10 {
                                return infeasible(last_s);
                            }
                            let d_dyn = d_dyn_sq.sqrt();
                            let pen = (hard_r - d_dyn) * (1.0 / 0.25);
                            if RELAXED_DYN {
                                let base_w = if t < 6 { 520.0 } else { 260.0 };
                                cost += (base_w + 900.0 * pen * pen) * DT;
                            } else {
                                cost += (140.0 + 360.0 * pen * pen) * DT;
                            }
                        } else {
                            let dyn_buf = hard_r + 0.42;
                            if d_dyn_sq < dyn_buf * dyn_buf {
                                let d_dyn = d_dyn_sq.sqrt();
                                let pen = (dyn_buf - d_dyn) * (1.0 / 0.42);
                                cost += 22.0 * pen * pen * DT;
                            }
                        }
                    }
                }
            }

            // 3. 3D ESDF clearance repulsion + physics-derived forward stopping-distance check.
            if clearance < eff_esdf_margin {
                let pen = (eff_esdf_margin - clearance) * inv_margin;
                cost += 6.5 * pen * pen * DT;
                if clearance < crit_margin {
                    let cpen = (crit_margin - clearance) * inv_crit;
                    cost += 22.0 * cpen * cpen * DT;
                }
            }
            let speed_sq = exec_u[0] * exec_u[0] + exec_u[1] * exec_u[1];
            // Exact 1-Lipschitz ESDF skip: if `clearance > d_stop + 0.08`, `d_stop_clear > 0.08` holds.
            if t < 5 && speed_sq > 0.0225 {
                let speed = speed_sq.sqrt();
                let d_stop = (speed * 0.22 + speed_sq * inv_two_acc).min(1.15);
                if clearance <= d_stop + 0.08 {
                    let ahead = cyl_off + d_stop;
                    let d_stop_esdf = if FLAT_FAST {
                        fp_fast.unwrap().distance_local(
                            rx_loc + (ahead * cy) as f32,
                            ry_loc + (ahead * sy) as f32,
                        ) as f64
                    } else if let Some(fp) = ctx.flat_plane {
                        fp.distance_local(
                            rx_loc + (ahead * cy) as f32,
                            ry_loc + (ahead * sy) as f32,
                        ) as f64
                    } else if let Some(zs) = ctx.flat_z_slice {
                        esdf.distance_flat(x + ahead * cy, y + ahead * sy, zs) as f64
                    } else {
                        esdf.distance_m([
                            x + ahead * cy,
                            y + ahead * sy,
                            z + ahead * body_pitch_sin,
                        ]) as f64
                    };
                    let d_stop_clear = d_stop_esdf - cyl_rad;
                    if d_stop_clear < 0.08 {
                        let bpen = (0.08 - d_stop_clear) * (1.0 / 0.16);
                        cost += 18.0 * bpen * bpen * DT;
                    }
                }
                if clearance < PROX_DIST {
                    let v_allow = v_max * (0.48 + 0.52 * (clearance * INV_PROX).clamp(0.0, 1.0));
                    if speed > v_allow {
                        let excess = speed - v_allow;
                        cost += 6.5 * excess * excess * DT;
                    }
                }
            } else if clearance < PROX_DIST && speed_sq > 0.0 {
                let v_allow = v_max * (0.48 + 0.52 * (clearance * INV_PROX).clamp(0.0, 1.0));
                if speed_sq > v_allow * v_allow {
                    let excess = speed_sq.sqrt() - v_allow;
                    cost += 6.5 * excess * excess * DT;
                }
            }

            // 4. Path following & heading alignment critics (trig-free dot product).
            cost += (if ctx.reverse_yield { 0.35 } else { cross_w }) * cross_sq * DT;

            let cos_yaw_diff = (cy * tan_cos + sy * tan_sin).clamp(-1.0, 1.0);
            cost += 2.2 * (1.0 - cos_yaw_diff) * DT;

            if !HAS_PREDS && cos_yaw_diff < COS_MISALIGN_THR && vx > 0.05 {
                let excess = cos_yaw_diff.acos() - 1.02;
                cost += 8.0 * excess * vx * DT;
            }

            // 5. Quadruped-native motion cleanliness (relax rate penalty under active dynamic
            //    predictions so evasive shoulder pull-overs initiate immediately without delay).
            cost += (3.5 * (vy * vy) + 0.45 * (wz * wz)) * DT;

            let dvx = vx - prev_u[0];
            let dvy = vy - prev_u[1];
            let dwz = wz - prev_u[2];
            let step_w = if HAS_PREDS {
                if t == 0 { 0.65 } else { 0.35 }
            } else if t == 0 {
                2.8
            } else {
                0.85
            };
            cost += step_w * (1.2 * (dvx * dvx + dvy * dvy) + 1.4 * (dwz * dwz));
            if prev_u[2].abs() > 0.10 && wz * prev_u[2] < -0.01 {
                cost += if HAS_PREDS {
                    0.20
                } else if t == 0 {
                    0.9
                } else {
                    0.25
                };
            }
            prev_u = u;

            // 6. Detour-side commitment tie-breaker around centered obstacles / oncoming traffic.
            if self.detour_side != 0 && signed_cross.abs() > 0.06 {
                let side_f = self.detour_side as f64;
                if signed_cross * side_f < 0.0 {
                    let side_w = if HAS_PREDS { 5.5 } else { 0.9 };
                    cost += side_w * signed_cross.abs() * DT;
                }
            }

            // Lossless softmax branch-and-bound pruning with admissible triangle-inequality bound.
            if !EXACT_OCC && !ctx.reverse_yield {
                let rem_dist = ((HORIZON_STEPS - 1 - t) as f64) * v_bound_dt;
                let lb_target = ((target_pt[0] - x)
                    .abs()
                    .max((target_pt[1] - y).abs())
                    - rem_dist)
                    .max(0.0);
                if cost + 6.5 * lb_target > cost_cutoff {
                    return infeasible(last_s);
                }
            }
        }

        // Terminal critics: arc progress along 3D path, distance to horizon target & goal, heading.
        let s_remaining = (ctx.target_s - last_s).max(0.0);
        let dtx = target_pt[0] - x;
        let dty = target_pt[1] - y;
        let d_target = (dtx * dtx + dty * dty).sqrt();
        let dgx = goal_xyz[0] - x;
        let dgy = goal_xyz[1] - y;
        let d_goal_end = (dgx * dgx + dgy * dgy).sqrt();

        if ctx.reverse_yield {
            // Reward brisk controlled retreat out of an impassable choke into open bay clearance.
            let retreat_m = (ctx.start_s - last_s).max(0.0);
            cost -= 6.0 * retreat_m + 5.0 * last_clearance.min(0.65);
        } else {
            cost += 9.5 * s_remaining + 6.5 * d_target;
            if d_goal_end < 1.2 {
                cost += 5.0 * d_goal_end;
            }
        }
        let (ty_sin, ty_cos) = if ctx.align_terminal_yaw && d_goal_end < 0.45 {
            ctx.goal_yaw_sc.unwrap_or((last_tan_sin, last_tan_cos))
        } else {
            (last_tan_sin, last_tan_cos)
        };
        let cos_end_err = (ty_cos * cy + ty_sin * sy).clamp(-1.0, 1.0);
        cost += 1.6 * (1.0 - cos_end_err);
        let end_yaw_err = if EXACT_OCC {
            let sin_end_err = ty_sin * cy - ty_cos * sy;
            sin_end_err.atan2(cos_end_err)
        } else {
            0.0
        };

        if !ctx.reverse_yield && last_s < ctx.start_s - 0.05 {
            cost += 15.0 * (ctx.start_s - last_s);
        }

        let escaped_margin = ctx.in_start_margin && departed_to_free;
        if escaped_margin {
            cost -= 1.2;
        }

        RolloutEval {
            feasible: true,
            cost,
            end_s: last_s,
            end_goal_dist: d_goal_end,
            end_yaw_err,
            min_clearance_m: if min_clearance.is_finite() {
                min_clearance
            } else {
                0.0
            },
            lateral_bias: lat_sum / (HORIZON_STEPS as f64),
            escaped_margin,
        }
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
        if self.cmd_hist_len < 3 {
            self.cmd_hist[self.cmd_hist_len as usize] = cmd;
            self.cmd_hist_len += 1;
        } else {
            self.cmd_hist[0] = self.cmd_hist[1];
            self.cmd_hist[1] = self.cmd_hist[2];
            self.cmd_hist[2] = cmd;
        }
        cmd
    }

    fn trace_local_path(
        &self,
        u_star: &[[f64; 3]; HORIZON_STEPS],
        start_pos: [f64; 3],
        start_yaw: f64,
        _start_s: f64,
    ) -> Vec<[f64; 3]> {
        let mut out = Vec::with_capacity(HORIZON_STEPS + 1);
        let mut x = start_pos[0];
        let mut y = start_pos[1];
        let mut z = start_pos[2];
        let (mut sy, mut cy) = start_yaw.sin_cos();
        let mut hint = 0usize;
        out.push(start_pos);
        for &u in u_star {
            let half_d = 0.5 * u[2] * HORIZON_DT_S;
            let h2 = half_d * half_d;
            let sh = half_d * (1.0 - h2 * (1.0 / 6.0 - h2 * (1.0 / 120.0)));
            let ch = 1.0 - h2 * (0.5 - h2 * (1.0 / 24.0));
            let mc = cy * ch - sy * sh;
            let ms = sy * ch + cy * sh;
            x += (u[0] * mc - u[1] * ms) * HORIZON_DT_S;
            y += (u[0] * ms + u[1] * mc) * HORIZON_DT_S;
            cy = mc * ch - ms * sh;
            sy = ms * ch + mc * sh;
            if !self.ref_is_flat {
                let (_, _, _, _, _, z_ref, _, next_hint) = self.project_local(x, y, hint);
                hint = next_hint;
                z += (z_ref - z).clamp(-0.10, 0.10);
            }
            out.push([x, y, z]);
        }
        out
    }
}

/// 5-point Savitzky-Golay cubic smoothing filter `[-3, 12, 17, 12, -3] / 35`
/// anchored to `last_cmd` for `t < 0` so consecutive 50 Hz ticks stay C1-smooth.
fn savitzky_golay_smooth(
    seq: &[[f64; 3]; HORIZON_STEPS],
    last_cmd: LtNavTwist,
    v_lo: f64,
    v_max: f64,
    vy_max: f64,
    w_max: f64,
) -> [[f64; 3]; HORIZON_STEPS] {
    let mut out = [[0.0; 3]; HORIZON_STEPS];
    let prev = [last_cmd.vx, last_cmd.vy, last_cmd.wz];
    let get = |idx: isize| -> [f64; 3] {
        if idx < 0 {
            prev
        } else if idx as usize >= HORIZON_STEPS {
            seq[HORIZON_STEPS - 1]
        } else {
            seq[idx as usize]
        }
    };
    const INV_35: f64 = 1.0 / 35.0;
    for t in 0..HORIZON_STEPS {
        let ti = t as isize;
        let p2 = get(ti - 2);
        let p1 = get(ti - 1);
        let p0 = get(ti);
        let n1 = get(ti + 1);
        let n2 = get(ti + 2);
        let mut v = [0.0; 3];
        for ax in 0..3 {
            v[ax] = (-3.0 * p2[ax] + 12.0 * p1[ax] + 17.0 * p0[ax] + 12.0 * n1[ax] - 3.0 * n2[ax])
                * INV_35;
        }
        out[t] = [
            v[0].clamp(v_lo, v_max),
            v[1].clamp(-vy_max, vy_max),
            v[2].clamp(-w_max, w_max),
        ];
    }
    out
}

/// Pre-compute fixed temporally-correlated Gaussian noise bank (Nav2 MPPI `regenerate_noises=false`).
fn build_noise_bank() -> Vec<[[f64; 3]; HORIZON_STEPS]> {
    let mut rng = Xorshift64(0x9E37_79B9_7F4A_7C15);
    let mut bank = vec![[[0.0; 3]; HORIZON_STEPS]; K_NOISE_TOTAL];
    // AR(1) temporal correlation produces smooth physical trajectories rather than jitter.
    const ALPHA: f64 = 0.78;
    const BETA: f64 = 0.6257795; // sqrt(1 - 0.78^2)

    for (k, traj) in bank.iter_mut().enumerate() {
        let (sx, sy, sw) = if k < K_FINE_NOISE {
            (0.24, 0.25, 0.30)
        } else {
            (0.45, 0.55, 0.65)
        };
        let mut state = [rng.normal(), rng.normal(), rng.normal()];
        for u in traj.iter_mut() {
            state[0] = ALPHA * state[0] + BETA * rng.normal();
            state[1] = ALPHA * state[1] + BETA * rng.normal();
            state[2] = ALPHA * state[2] + BETA * rng.normal();
            *u = [
                (state[0] * sx).clamp(-1.0, 1.0),
                (state[1] * sy).clamp(-1.0, 1.0),
                (state[2] * sw).clamp(-1.0, 1.0),
            ];
        }
    }
    bank
}

struct Xorshift64(u64);

impl Xorshift64 {
    #[inline]
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    #[inline]
    fn uniform_01(&mut self) -> f64 {
        // 53-bit IEEE uniform in (0, 1].
        let bits = (self.next_u64() >> 11).max(1);
        (bits as f64) * (1.0 / ((1u64 << 53) as f64))
    }

    #[inline]
    fn normal(&mut self) -> f64 {
        let u1 = self.uniform_01().max(1e-12);
        let u2 = self.uniform_01();
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::local_map::{LocalMapConfig, LocalObstacleMap};
    use crate::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};

    fn build_scene(
        obs_points: &[f32],
        robot_pos: [f64; 3],
        robot_yaw: f64,
        preds: Vec<LtScanPrediction>,
        pred_horizon: f64,
    ) -> (ScanGrid, Vec<u8>, Vec<u8>, LocalEsdf3d) {
        let lm_cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 160,
            size_y: 160,
            size_z: 40,
            max_ray_range_m: 5.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.31,
            inflate_z_min_m: -0.80,
            inflate_z_max_m: 0.20,
            roll_slide_m: 0.20,
        };
        let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
        lm.update(robot_pos, obs_points);
        let meta = lm.meta();
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        lm.pack_inflated(&mut inf);
        lm.pack_measured(&mut meas);

        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: meta.resolution_m,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.20,
            clearance_above: 0.80,
            heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.2,
            heading_sweep_padding: 0.0,
            robot_yaw,
            robot_pos,
            prediction_age_s: 0.0,
            prediction_horizon_s: pred_horizon,
            size_x: meta.size_x as i32,
            size_y: meta.size_y as i32,
            size_z: meta.size_z as i32,
            resolution: meta.resolution_m,
            aabb_min: meta.min_xyz,
            aabb_max: meta.max_xyz,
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
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), preds, None, None);
        let mut esdf = LocalEsdf3d::default();
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.rebuild(&view, robot_pos, meta.generation, 0);
        (grid, inf, meas, esdf)
    }

    fn push_wall(pts: &mut Vec<f32>, x0: f32, y0: f32, x1: f32, y1: f32) {
        let len = (x1 - x0).hypot(y1 - y0);
        let steps = (len / 0.04).ceil().max(1.0) as usize;
        for i in 0..=steps {
            let t = i as f32 / steps as f32;
            let x = x0 + t * (x1 - x0);
            let y = y0 + t * (y1 - y0);
            for iz in 0..10 {
                let z = 0.25 + iz as f32 * 0.08;
                pts.extend_from_slice(&[x, y, z, z]);
            }
        }
    }

    // Two fresh controllers produce identical commands on identical inputs (zero random drift).
    #[test]
    fn deterministic_open_corridor() {
        let mut pts = Vec::new();
        push_wall(&mut pts, -0.5, 0.55, 3.5, 0.55);
        push_wall(&mut pts, -0.5, -0.55, 3.5, -0.55);
        let (grid, inf, meas, esdf) = build_scene(&pts, [0.0, 0.0, 0.45], 0.0, Vec::new(), 0.0);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
        let cfg = Mppi3dConfig::default();

        let mut c1 = Mppi3dController::new();
        let mut c2 = Mppi3dController::new();
        let o1 = c1.step(
            [0.0, 0.0, 0.45],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [3.0, 0.0, 0.45],
            None,
            false,
            0.02,
            &cfg,
            &view,
            &esdf,
        );
        let o2 = c2.step(
            [0.0, 0.0, 0.45],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [3.0, 0.0, 0.45],
            None,
            false,
            0.02,
            &cfg,
            &view,
            &esdf,
        );
        match (o1, o2) {
            (
                Mppi3dStepOutcome::Command { twist: t1, .. },
                Mppi3dStepOutcome::Command { twist: t2, .. },
            ) => {
                assert_eq!(t1.vx, t2.vx);
                assert_eq!(t1.vy, t2.vy);
                assert_eq!(t1.wz, t2.wz);
                assert!(t1.vx > 0.04, "should accelerate forward: {t1:?}");
            }
            other => panic!("expected Command, got {other:?}"),
        }
    }

    // Smooth closed-loop traversal of a 0.90 m 90-degree L-corridor with Thunder V4 footprint.
    #[test]
    fn narrow_l_corridor_reaches_smoothly() {
        let mut pts = Vec::new();
        // Horizontal leg y in [-0.45, +0.45] for x in [-0.4, 2.05]; vertical leg x in [1.15, 2.05] for y in [-0.45, 2.5].
        push_wall(&mut pts, -0.4, -0.45, 2.05, -0.45);
        push_wall(&mut pts, -0.4, 0.45, 1.15, 0.45);
        push_wall(&mut pts, 1.15, 0.45, 1.15, 2.5);
        push_wall(&mut pts, 2.05, -0.45, 2.05, 2.5);

        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
        let ref_path = [
            [0.0, 0.0, 0.45],
            [1.60, 0.0, 0.45],
            [1.60, 2.10, 0.45],
        ];
        let goal = [1.60, 2.10, 0.45];
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut reached = false;
        let mut wz_flips = 0usize;
        let mut prev_sign = 0i8;
        let mut vel = LtNavTwist::default();
        let dt = 0.02;

        for tick in 1..=600 {
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(
                pos,
                yaw,
                vel,
                &ref_path,
                goal,
                None,
                false,
                tick as f64 * dt,
                &cfg,
                &view,
                &esdf,
            ) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    // First-order actuator lag + quadruped weak lateral tracking.
                    let alpha = dt / 0.10;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    assert_eq!(
                        view.cylinder_occupancy(pos, yaw),
                        0,
                        "collision at tick {tick} pos={pos:?} yaw={yaw:.2}"
                    );
                    if twist.wz.abs() > 0.12 {
                        let s = if twist.wz > 0.0 { 1 } else { -1 };
                        if prev_sign != 0 && s != prev_sign {
                            wz_flips += 1;
                        }
                        prev_sign = s;
                    }
                }
                Mppi3dStepOutcome::Blocked(reason) => {
                    panic!("unexpectedly blocked at tick {tick} pos={pos:?}: {reason}");
                }
            }
        }
        assert!(reached, "L-corridor should reach goal cleanly, ended at {pos:?}");
        assert!(wz_flips <= 2, "excessive yaw oscillation in L-corridor: {wz_flips}");
    }

    // Sudden unmapped pillar centered directly on the reference path -> continuous dodge & rejoin.
    #[test]
    fn sudden_centered_pillar_dodged_without_replan() {
        let mut pts = Vec::new();
        // Wide hallway y in [-1.4, +1.4], with a 0.30m pillar dead-center at (1.5, 0.0).
        push_wall(&mut pts, -0.5, 1.4, 3.6, 1.4);
        push_wall(&mut pts, -0.5, -1.4, 3.6, -1.4);
        push_wall(&mut pts, 1.38, -0.14, 1.62, -0.14);
        push_wall(&mut pts, 1.38, 0.14, 1.62, 0.14);
        push_wall(&mut pts, 1.38, -0.14, 1.38, 0.14);
        push_wall(&mut pts, 1.62, -0.14, 1.62, 0.14);

        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
        // Reference path goes straight through the unmapped pillar!
        let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
        let goal = [3.0, 0.0, 0.45];
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut reached = false;
        let mut max_abs_y = 0.0_f64;
        let mut vel = LtNavTwist::default();
        let dt = 0.02;

        for tick in 1..=500 {
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(
                pos,
                yaw,
                vel,
                &ref_path,
                goal,
                None,
                false,
                tick as f64 * dt,
                &cfg,
                &view,
                &esdf,
            ) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.10;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    max_abs_y = max_abs_y.max(pos[1].abs());
                    assert_eq!(
                        view.cylinder_occupancy(pos, yaw),
                        0,
                        "hit pillar at tick {tick} pos={pos:?}"
                    );
                }
                Mppi3dStepOutcome::Blocked(r) => {
                    panic!("stalled instead of dodging pillar at tick {tick} pos={pos:?}: {r}");
                }
            }
        }
        assert!(reached, "should dodge centered pillar and reach goal, ended at {pos:?}");
        assert!(max_abs_y > 0.45, "should clearly steer around pillar: max_y={max_abs_y:.2}");
    }

    // Dynamic pedestrian crossing the path triggers smooth collision-free yield/detour.
    #[test]
    fn dynamic_pedestrian_crossing_avoided() {
        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) = build_scene(&[], pos, yaw, Vec::new(), 1.5);
        let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
        let goal = [3.0, 0.0, 0.45];
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut reached = false;
        let mut vel = LtNavTwist::default();
        let dt = 0.02;

        for tick in 1..=500 {
            let t = tick as f64 * dt;
            // Pedestrian walks across x = 1.4 from y = -1.2 to y = +1.8 at 0.75 m/s.
            let ped_x = 1.4;
            let ped_y = -1.2 + 0.75 * t;
            let pred = LtScanPrediction {
                start_x: ped_x,
                start_y: ped_y,
                end_x: ped_x,
                end_y: ped_y + 0.75 * 1.5,
                radius: 0.25 + 0.31,
                min_z: -0.5,
                max_z: 1.8,
            };
            grid.update_dynamic_state(pos, yaw, true, 0.0, 1.5, &[pred]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(
                pos,
                yaw,
                vel,
                &ref_path,
                goal,
                None,
                false,
                t,
                &cfg,
                &view,
                &esdf,
            ) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.10;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    let sep = (pos[0] - ped_x).hypot(pos[1] - ped_y);
                    assert!(
                        sep > 0.50,
                        "violated pedestrian separation at t={t:.2}: sep={sep:.2} pos={pos:?} ped=({ped_x:.2},{ped_y:.2})"
                    );
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    // Brief yield while pedestrian crosses directly in front is safe.
                    vel = LtNavTwist::default();
                }
            }
        }
        assert!(reached, "should resume and reach goal after pedestrian crosses: {pos:?}");
    }

    // Enclosed box dead-end reports Blocked cleanly instead of oscillating.
    #[test]
    fn enclosed_box_reports_blocked() {
        let mut pts = Vec::new();
        push_wall(&mut pts, 0.55, -0.60, 0.55, 0.60);
        push_wall(&mut pts, -0.55, -0.60, -0.55, 0.60);
        push_wall(&mut pts, -0.60, 0.55, 0.60, 0.55);
        push_wall(&mut pts, -0.60, -0.55, 0.60, -0.55);
        let pos = [0.0, 0.0, 0.45];
        let (grid, inf, meas, esdf) = build_scene(&pts, pos, 0.0, Vec::new(), 0.0);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut ctrl = Mppi3dController::new();
        let out = ctrl.step(
            pos,
            0.0,
            LtNavTwist::default(),
            &[pos, [2.5, 0.0, 0.45]],
            [2.5, 0.0, 0.45],
            None,
            false,
            0.02,
            &Mppi3dConfig::default(),
            &view,
            &esdf,
        );
        assert!(
            matches!(out, Mppi3dStepOutcome::Blocked(_)),
            "enclosed box must report Blocked, got {out:?}"
        );
    }

    // 3D low overhang at z=0.85 blocks & steers around while high doorway lintel at z=1.60 passes straight under.
    #[test]
    fn overhang_avoided_and_high_lintel_passed() {
        let mut pts = Vec::new();
        // High doorway lintel across x = 1.0, y in [-0.6, 0.6], z in [1.55, 1.85] (above 0.45 + 0.80 = 1.25).
        let mut y = -0.60_f32;
        while y <= 0.61 {
            for iz in 0..4 {
                let z = 1.55 + iz as f32 * 0.08;
                pts.extend_from_slice(&[1.0_f32, y, z, z]);
            }
            y += 0.05;
        }
        // Low hanging beam at x = 2.0, y in [-0.15, 0.15], z in [0.85, 1.05] (inside [0.25, 1.25]).
        let mut y2 = -0.15_f32;
        while y2 <= 0.16 {
            for iz in 0..4 {
                let z = 0.85 + iz as f32 * 0.05;
                pts.extend_from_slice(&[2.0_f32, y2, z, z]);
            }
            y2 += 0.04;
        }

        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
        let ref_path = [[0.0, 0.0, 0.45], [3.2, 0.0, 0.45]];
        let goal = [3.2, 0.0, 0.45];
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut reached = false;
        let mut y_at_lintel = 0.0_f64;
        let mut y_at_overhang = 0.0_f64;
        let mut vel = LtNavTwist::default();
        let dt = 0.02;

        for tick in 1..=500 {
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(
                pos,
                yaw,
                vel,
                &ref_path,
                goal,
                None,
                false,
                tick as f64 * dt,
                &cfg,
                &view,
                &esdf,
            ) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.10;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    if (pos[0] - 1.0).abs() < 0.06 {
                        y_at_lintel = y_at_lintel.max(pos[1].abs());
                    }
                    if (pos[0] - 2.0).abs() < 0.06 {
                        y_at_overhang = y_at_overhang.max(pos[1].abs());
                    }
                    assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "hit overhang at {pos:?}");
                }
                Mppi3dStepOutcome::Blocked(r) => panic!("unexpectedly blocked at {pos:?}: {r}"),
            }
        }
        assert!(reached, "should pass lintel and dodge low overhang, ended at {pos:?}");
        assert!(y_at_lintel < 0.35, "high lintel should pass cleanly: y={y_at_lintel:.2}");
        assert!(y_at_overhang > 0.42, "low overhang should be dodged: y={y_at_overhang:.2}");
    }

    // Starting slightly inside a wall's static inflation margin glides smoothly away without trapping.
    #[test]
    fn margin_departure_glides_out() {
        let mut pts = Vec::new();
        // Wall at y = 0.30 m; robot starts at y = 0.03 m (0.27 m to wall < 0.31 m cylinder_radius -> inside halo!).
        push_wall(&mut pts, -0.5, 0.30, 3.0, 0.30);
        let mut pos = [0.0, 0.03, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
        let ref_path = [[0.0, -0.35, 0.45], [2.5, -0.35, 0.45]];
        let goal = [2.5, -0.35, 0.45];
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut escaped = false;
        let mut vel = LtNavTwist::default();
        let dt = 0.02;

        for tick in 1..=250 {
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            if tick == 1 {
                assert_ne!(view.cylinder_occupancy(pos, yaw), 0, "setup should start in margin");
            }
            match ctrl.step(
                pos,
                yaw,
                vel,
                &ref_path,
                goal,
                None,
                false,
                tick as f64 * dt,
                &cfg,
                &view,
                &esdf,
            ) {
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.10;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    if view.cylinder_occupancy(pos, yaw) == 0 {
                        escaped = true;
                        break;
                    }
                }
                Mppi3dStepOutcome::Reached => {
                    escaped = true;
                    break;
                }
                Mppi3dStepOutcome::Blocked(r) => panic!("trapped in start margin at {pos:?}: {r}"),
            }
        }
        assert!(escaped, "should glide cleanly out of start margin, ended at {pos:?}");
    }

    // Head-on oncoming pedestrian (0.85 m/s) in a 2.0 m hallway passes without collision or freeze.
    #[test]
    fn headon_pedestrian_passes() {
        let mut pts = Vec::new();
        push_wall(&mut pts, -0.5, 1.0, 4.5, 1.0);
        push_wall(&mut pts, -0.5, -1.0, 4.5, -1.0);
        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 1.5);
        let ref_path = [[0.0, 0.0, 0.45], [3.6, 0.0, 0.45]];
        let goal = [3.6, 0.0, 0.45];
        let mut cfg = Mppi3dConfig::default();
        cfg.max_speed_mps = 1.0;
        cfg.max_accel_mps2 = 0.75;
        cfg.max_yaw_rate_rad_s = 1.0;
        cfg.max_yaw_accel_rad_s2 = 4.0;
        cfg.max_lateral_mps = 0.35;
        let mut ctrl = Mppi3dController::new();
        let mut vel = LtNavTwist::default();
        let mut reached = false;
        let mut min_sep = f64::INFINITY;
        let dt = 0.02;

        for tick in 1..=600 {
            let t = tick as f64 * dt;
            let px = 3.2 - 0.85 * t;
            let py = 0.05;
            min_sep = min_sep.min((pos[0] - px).hypot(pos[1] - py));
            let pred = LtScanPrediction {
                start_x: px,
                start_y: py,
                end_x: px - 0.85 * 1.5,
                end_y: py,
                radius: 0.22 + 0.31,
                min_z: -0.5,
                max_z: 1.8,
            };
            grid.update_dynamic_state(pos, yaw, true, 0.0, 1.5, &[pred]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.12;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "wall hit at {pos:?}");
                }
                Mppi3dStepOutcome::Blocked(_) => {
                    vel = LtNavTwist::default();
                }
            }
        }
        assert!(reached, "should pass oncoming pedestrian and reach goal: {pos:?}");
        assert!(
            min_sep >= 0.53,
            "oncoming pedestrian separation below combined radius: {min_sep:.3} m"
        );
    }

    // Closed concave U-trap escalates Blocked via progress watchdog rather than pacing indefinitely.
    #[test]
    fn utrap_escalates_blocked() {
        let mut pts = Vec::new();
        push_wall(&mut pts, -0.5, 0.85, 1.75, 0.85);
        push_wall(&mut pts, -0.5, -0.85, 1.75, -0.85);
        push_wall(&mut pts, 1.70, -0.85, 1.70, 0.85);
        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) = build_scene(&pts, pos, yaw, Vec::new(), 0.0);
        let ref_path = [[0.0, 0.0, 0.45], [3.5, 0.0, 0.45]];
        let goal = [3.5, 0.0, 0.45];
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut vel = LtNavTwist::default();
        let mut first_blocked = None;
        let dt = 0.02;

        for tick in 1..=450 {
            let t = tick as f64 * dt;
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => panic!("cannot reach goal behind closed wall"),
                Mppi3dStepOutcome::Blocked(_) => {
                    if first_blocked.is_none() {
                        first_blocked = Some(t);
                    }
                    vel = LtNavTwist::default();
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.12;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    assert_eq!(view.cylinder_occupancy(pos, yaw), 0, "hit U-trap wall at {pos:?}");
                }
            }
        }
        assert!(
            first_blocked.is_some(),
            "concave U-trap must escalate Blocked within 9 s, ended at {pos:?}"
        );
    }

    fn stair_floor_z(x: f64) -> f64 {
        // 8-step 26.6 deg staircase: x in [0.60, 3.00] rises 0.00 -> 1.20 m (0.15 m rise / 0.30 m tread).
        if x <= 0.60 {
            0.0
        } else if x >= 3.00 {
            1.20
        } else {
            let step = ((x - 0.60) / 0.30).floor().clamp(0.0, 7.0);
            (step + 1.0) * 0.15
        }
    }

    fn build_stair_scene(
        obs_points: &[f32],
        center_pos: [f64; 3],
        robot_yaw: f64,
    ) -> (ScanGrid, Vec<u8>, Vec<u8>, LocalEsdf3d) {
        // Real Thunder V4 robot.yaml vertical band: support_height=0.39, clearance=[-0.05, +0.35].
        let lm_cfg = LocalMapConfig {
            resolution_m: 0.05,
            size_x: 160,
            size_y: 160,
            size_z: 80,
            max_ray_range_m: 5.0,
            min_range_m: 0.15,
            inflation_radius_m: 0.31,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.05,
            roll_slide_m: 0.20,
        };
        let mut lm = LocalObstacleMap::new(lm_cfg).unwrap();
        lm.update(center_pos, obs_points);
        let meta = lm.meta();
        let mut inf = vec![0u8; meta.bitmap_bytes];
        let mut meas = vec![0u8; meta.bitmap_bytes];
        lm.pack_inflated(&mut inf);
        lm.pack_measured(&mut meas);

        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: meta.resolution_m,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.05,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.2,
            heading_sweep_padding: 0.0,
            robot_yaw,
            robot_pos: center_pos,
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: meta.size_x as i32,
            size_y: meta.size_y as i32,
            size_z: meta.size_z as i32,
            resolution: meta.resolution_m,
            aabb_min: meta.min_xyz,
            aabb_max: meta.max_xyz,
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
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new(), Vec::new(), None, None);
        let mut esdf = LocalEsdf3d::default();
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        esdf.rebuild(&view, center_pos, meta.generation, 0);
        (grid, inf, meas, esdf)
    }

    fn populate_stair_geometry(pts: &mut Vec<f32>, box_y_lo: f64, box_y_hi: f64) {
        // Stair treads (0.0 -> 1.20 m) and solid side walls at y = +-1.05 m.
        let mut x = -0.40_f64;
        while x <= 3.80 {
            let fz = stair_floor_z(x);
            let mut y = -1.00_f64;
            while y <= 1.00 {
                pts.extend_from_slice(&[x as f32, y as f32, fz as f32, fz as f32]);
                y += 0.08;
            }
            for side_y in [-1.05_f32, 1.05_f32] {
                for iz in 0..14 {
                    let wz = fz as f32 + 0.15 + iz as f32 * 0.08;
                    pts.extend_from_slice(&[x as f32, side_y, wz, wz]);
                }
            }
            x += 0.06;
        }
        // Mid-stair obstacle box occupying one side of steps 4..5 (x in [1.60, 1.95]).
        let mut bx = 1.60_f64;
        while bx <= 1.95 {
            let fz = stair_floor_z(bx);
            let mut by = box_y_lo;
            while by <= box_y_hi {
                for iz in 0..8 {
                    let bz = (fz + 0.30 + iz as f64 * 0.07) as f32;
                    pts.extend_from_slice(&[bx as f32, by as f32, bz, bz]);
                }
                by += 0.05;
            }
            bx += 0.05;
        }
    }

    fn stair_body_z(x: f64) -> f64 {
        // Quadruped body center sits above the midpoint of its front/rear feet (~0.44 m wheelbase).
        0.5 * (stair_floor_z(x + 0.22) + stair_floor_z(x - 0.22)) + 0.39
    }

    // Robot climbs an 8-step 26.6 deg staircase and dodges a mid-stair obstacle box collision-free.
    #[test]
    fn upstairs_obstacle_avoidance() {
        let mut pts = Vec::new();
        populate_stair_geometry(&mut pts, -0.05, 0.90);
        let mut ref_path = Vec::new();
        for i in 0..=34 {
            let x = i as f64 * 0.10;
            let z = stair_body_z(x);
            ref_path.push([x, 0.0, z]);
        }
        let mut pos = [0.0, 0.0, stair_body_z(0.0)];
        let mut yaw = 0.0_f64;
        let goal = [3.4, 0.0, stair_body_z(3.4)];
        let (mut grid, inf, meas, mut esdf) = build_stair_scene(&pts, [1.7, 0.0, 0.99], yaw);
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut vel = LtNavTwist::default();
        let mut reached = false;
        let mut min_y = 0.0_f64;
        let dt = 0.02;

        for tick in 1..=500 {
            let t = tick as f64 * dt;
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.12;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    pos[2] = stair_body_z(pos[0]);
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    min_y = min_y.min(pos[1]);
                    let dz_half = 0.17 * ((stair_body_z(pos[0] + 0.15) - stair_body_z(pos[0] - 0.15)) / 0.30).clamp(-0.65, 0.65) * yaw.cos();
                    assert_eq!(
                        view.cylinder_occupancy_pitched(pos, yaw, yaw.cos(), yaw.sin(), dz_half),
                        0,
                        "upstairs collision at {pos:?} yaw={yaw:.2}"
                    );
                }
                Mppi3dStepOutcome::Blocked(r) => panic!("unexpected upstairs block ({r}) at {pos:?}"),
            }
        }
        assert!(reached, "should reach upper stair landing: ended at {pos:?}");
        assert!(
            min_y < -0.25,
            "should dodge mid-stair box toward -y: min_y={min_y:.3}"
        );
    }

    // Robot descends an 8-step 26.6 deg staircase (-1.20 m drop) and dodges a mid-stair box collision-free.
    #[test]
    fn downstairs_obstacle_avoidance() {
        let mut pts = Vec::new();
        populate_stair_geometry(&mut pts, -0.90, 0.05);
        let mut ref_path = Vec::new();
        for i in 0..=34 {
            let x = 3.4 - i as f64 * 0.10;
            let z = stair_body_z(x);
            ref_path.push([x, 0.0, z]);
        }
        let mut pos = [3.4, 0.0, stair_body_z(3.4)];
        let mut yaw = PI;
        let goal = [0.0, 0.0, stair_body_z(0.0)];
        let (mut grid, inf, meas, mut esdf) = build_stair_scene(&pts, [1.7, 0.0, 0.99], yaw);
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut vel = LtNavTwist::default();
        let mut reached = false;
        let mut max_y = 0.0_f64;
        let dt = 0.02;

        for tick in 1..=500 {
            let t = tick as f64 * dt;
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            esdf.update_if_needed(&view, pos, 1, 0);
            match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    let alpha = dt / 0.12;
                    vel.vx += alpha * (twist.vx - vel.vx);
                    vel.vy += alpha * (0.35 * twist.vy - vel.vy);
                    vel.wz += alpha * (twist.wz - vel.wz);
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    pos[2] = stair_body_z(pos[0]);
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    max_y = max_y.max(pos[1]);
                    let dz_half = 0.17 * ((stair_body_z(pos[0] + 0.15) - stair_body_z(pos[0] - 0.15)) / 0.30).clamp(-0.65, 0.65) * yaw.cos();
                    assert_eq!(
                        view.cylinder_occupancy_pitched(pos, yaw, yaw.cos(), yaw.sin(), dz_half),
                        0,
                        "downstairs collision at {pos:?} yaw={yaw:.2}"
                    );
                }
                Mppi3dStepOutcome::Blocked(r) => {
                    panic!("unexpected downstairs block ({r}) at {pos:?}")
                }
            }
        }
        assert!(reached, "should reach lower stair landing: ended at {pos:?}");
        assert!(
            max_y > 0.25,
            "should dodge mid-stair box toward +y: max_y={max_y:.3}"
        );
    }

    // Stacked multi-floor switchback path at identical XY stays locked to the robot's floor.
    #[test]
    fn multifloor_switchback_tracks_correct_floor() {
        let ref_path = [
            [0.0, 0.0, 0.45],
            [1.5, 0.0, 0.45],
            [3.0, 0.0, 0.45],
            [4.5, 0.0, 1.95],
            [3.0, 0.0, 3.45],
            [1.5, 0.0, 3.45],
            [0.0, 0.0, 3.45],
        ];
        let mut ctrl = Mppi3dController::new();
        // Force a global cursor search while on Floor 1 directly under Floor 2 (same XY = (1.5, 0.0)).
        ctrl.path_cursor = 5;
        let (start_s, _) = ctrl.extract_local_reference([1.5, 0.0, 0.45], &ref_path, [0.0, 0.0, 3.45]);
        assert!(
            (start_s - 1.5).abs() < 0.15,
            "should project onto Floor 1 (s~1.5), not overhead Floor 2: got s={start_s:.2}"
        );
        assert!(
            (ctrl.ref_local[0].pos[2] - 0.45).abs() < 0.05,
            "local reference must stay on Floor 1 z=0.45: got {:?}",
            ctrl.ref_local[0].pos
        );
    }

    // Non-finite or out-of-range Mppi3dConfig values are sanitized at entry into safe bounded commands.
    #[test]
    fn nan_config_sanitized() {
        let mut pts = Vec::new();
        push_wall(&mut pts, -1.0, -1.0, 4.0, -1.0);
        push_wall(&mut pts, -1.0, 1.0, 4.0, 1.0);
        let (grid, inf, meas, esdf) = build_scene(&pts, [0.0, 0.0, 0.45], 0.0, Vec::new(), 0.0);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let bad_cfg = Mppi3dConfig {
            max_speed_mps: f64::NAN,
            min_speed_mps: f64::NEG_INFINITY,
            max_lateral_mps: f64::INFINITY,
            max_accel_mps2: f64::NAN,
            max_yaw_rate_rad_s: -5.0,
            max_yaw_accel_rad_s2: f64::NAN,
            heading_align_enter_rad: f64::NAN,
            heading_align_exit_rad: f64::NAN,
            acceptance_radius_m: f64::NAN,
            height_tolerance_m: f64::NAN,
            esdf_margin_m: f64::NAN,
            temperature: f64::NAN,
        };
        let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
        let mut ctrl = Mppi3dController::new();
        match ctrl.step(
            [0.0, 0.0, 0.45],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [3.0, 0.0, 0.45],
            None,
            false,
            0.02,
            &bad_cfg,
            &view,
            &esdf,
        ) {
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.vx.is_finite() && twist.vx >= 0.0 && twist.vx <= 0.85);
                assert!(twist.vy.is_finite() && twist.vy.abs() <= 0.30);
                assert!(twist.wz.is_finite() && twist.wz.abs() <= 1.25);
            }
            other => panic!("sanitized NaN config should emit safe command, got {other:?}"),
        }
    }

    // Large mid-corridor SLAM relocalization jump clears stale warm-start/detour state without crashing.
    #[test]
    fn slam_jump_recovers_cleanly() {
        let mut pts = Vec::new();
        push_wall(&mut pts, -1.0, -0.80, 4.5, -0.80);
        push_wall(&mut pts, -1.0, 0.80, 4.5, 0.80);
        let (mut grid, inf, meas, mut esdf) =
            build_scene(&pts, [1.5, 0.0, 0.45], 0.0, Vec::new(), 0.0);
        let ref_path = [[0.0, 0.0, 0.45], [2.0, 0.0, 0.45], [3.6, 0.0, 0.45]];
        let goal = [3.6, 0.0, 0.45];
        let cfg = Mppi3dConfig::default();
        let mut ctrl = Mppi3dController::new();
        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let mut vel = LtNavTwist::default();
        let dt = 0.02;
        let mut reached = false;

        for tick in 1..=350 {
            let t = tick as f64 * dt;
            if tick == 40 {
                // Simulate a 0.9 m SLAM relocalization jump while keeping detour bias latched beforehand.
                ctrl.detour_side = 1;
                ctrl.detour_hold_ticks = 25;
                pos[0] += 0.90;
                pos[1] -= 0.15;
            }
            grid.update_dynamic_state(pos, yaw, true, 0.0, 0.0, &[]);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
            esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
            match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    if tick == 40 {
                        assert_eq!(ctrl.detour_side(), 0, "SLAM jump must clear stale detour bias");
                    }
                    vel = twist;
                    pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
                    pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
                    yaw = normalize_angle(yaw + vel.wz * dt);
                    assert_eq!(view.cylinder_occupancy(pos, yaw), 0);
                }
                Mppi3dStepOutcome::Blocked(r) => panic!("unexpected block after SLAM jump ({r}) at {pos:?}"),
            }
        }
        assert!(reached, "controller should recover from SLAM jump and reach goal: ended at {pos:?}");
    }

    #[derive(Clone, Copy)]
    struct TestPed {
        x: f64,
        y: f64,
        vx: f64,
        vy: f64,
        visible: bool,
    }

    // Closed-loop helper with 100 ms transport delay, 180 ms gait lag, and 0.35 lateral gain.
    fn run_dynamic_case(
        half_width: f64,
        goal_x: f64,
        pred_age_s: f64,
        vel_noise: f64,
        pos_jitter: f64,
        ped_fn: impl Fn(f64) -> Vec<TestPed>,
    ) -> (bool, f64, usize) {
        use std::collections::VecDeque;

        let mut pts = Vec::new();
        push_wall(&mut pts, -0.5, half_width as f32, (goal_x + 1.0) as f32, half_width as f32);
        push_wall(&mut pts, -0.5, -half_width as f32, (goal_x + 1.0) as f32, -half_width as f32);
        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let (mut grid, inf, meas, mut esdf) =
            build_scene(&pts, [goal_x * 0.5, 0.0, 0.45], 0.0, Vec::new(), 1.5);
        let ref_path = [[0.0, 0.0, 0.45], [goal_x * 0.5, 0.0, 0.45], [goal_x, 0.0, 0.45]];
        let goal = [goal_x, 0.0, 0.45];
        let mut cfg = Mppi3dConfig::default();
        cfg.max_speed_mps = 0.85;
        cfg.max_lateral_mps = 0.30;
        let mut ctrl = Mppi3dController::new();
        let mut delay_q: VecDeque<LtNavTwist> = VecDeque::from(vec![LtNavTwist::default(); 5]);
        let mut vel = LtNavTwist::default();
        let mut reached = false;
        let mut min_sep = f64::INFINITY;
        let mut wall_hits = 0usize;
        let mut rng = 0x9e37_79b9_7f4a_7c15_u64;
        let dt = 0.02;

        for tick in 1..=650 {
            let t = tick as f64 * dt;
            let true_peds = ped_fn(t);
            let obs_peds = ped_fn((t - pred_age_s).max(0.0));
            let mut preds = Vec::with_capacity(obs_peds.len());
            for p in &obs_peds {
                if !p.visible {
                    continue;
                }
                rng ^= rng << 13;
                rng ^= rng >> 7;
                rng ^= rng << 17;
                let u1 = ((rng & 0xffff) as f64 / 32768.0) - 1.0;
                let u2 = (((rng >> 16) & 0xffff) as f64 / 32768.0) - 1.0;
                let sx = p.x + u1 * pos_jitter;
                let sy = p.y + u2 * pos_jitter;
                let evx = p.vx + u2 * vel_noise;
                let evy = p.vy + u1 * vel_noise;
                preds.push(LtScanPrediction {
                    start_x: sx,
                    start_y: sy,
                    end_x: sx + evx * 1.5,
                    end_y: sy + evy * 1.5,
                    radius: 0.22 + 0.31,
                    min_z: -0.5,
                    max_z: 1.8,
                });
            }
            grid.update_dynamic_state(pos, yaw, true, pred_age_s, 1.5, &preds);
            let view = grid.view(ScanBitmaps {
                inflated: &inf,
                measured: &meas,
            });
            let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
            esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
            let raw = match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => twist,
                Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
            };
            delay_q.push_back(raw);
            let delayed = delay_q.pop_front().unwrap_or_default();
            let alpha = dt / 0.18;
            vel.vx += alpha * (delayed.vx - vel.vx);
            vel.vy += alpha * (0.35 * delayed.vy - vel.vy);
            vel.wz += alpha * (delayed.wz - vel.wz);
            pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
            pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
            yaw = normalize_angle(yaw + vel.wz * dt);

            let (s, c) = yaw.sin_cos();
            if (pos[1] + 0.17 * s).abs() + 0.31 > half_width + 0.01
                || (pos[1] - 0.17 * s).abs() + 0.31 > half_width + 0.01
            {
                wall_hits += 1;
            }
            for p in &true_peds {
                if !p.visible {
                    continue;
                }
                let fsep = (pos[0] + 0.17 * c - p.x).hypot(pos[1] + 0.17 * s - p.y);
                let rsep = (pos[0] - 0.17 * c - p.x).hypot(pos[1] - 0.17 * s - p.y);
                min_sep = min_sep.min(fsep.min(rsep));
            }
        }
        (reached, min_sep, wall_hits)
    }

    // Sudden 90 deg juke, abrupt centerline stop, and 1.1 m/s blind-corner pop-up all evade safely.
    #[test]
    fn juke_stop_and_popup_evaded() {
        let (r_juke, sep_juke, w_juke) = run_dynamic_case(1.20, 3.8, 0.06, 0.05, 0.02, |t| {
            if t < 1.6 {
                vec![TestPed { x: 3.2 - 0.70 * t, y: 0.05, vx: -0.70, vy: 0.0, visible: true }]
            } else {
                vec![TestPed {
                    x: 3.2 - 0.70 * 1.6,
                    y: 0.05 - 0.75 * (t - 1.6),
                    vx: 0.0,
                    vy: -0.75,
                    visible: true,
                }]
            }
        });
        assert!(r_juke && w_juke == 0 && sep_juke >= 0.53, "juke failed: r={r_juke} sep={sep_juke:.3} w={w_juke}");

        let (r_stop, sep_stop, w_stop) = run_dynamic_case(1.15, 3.6, 0.06, 0.05, 0.02, |t| {
            if t < 1.5 {
                vec![TestPed { x: 1.7, y: -1.1 + 0.75 * t, vx: 0.0, vy: 0.75, visible: true }]
            } else {
                vec![TestPed { x: 1.7, y: -1.1 + 0.75 * 1.5, vx: 0.0, vy: 0.0, visible: true }]
            }
        });
        assert!(r_stop && w_stop == 0 && sep_stop >= 0.53, "stop failed: r={r_stop} sep={sep_stop:.3} w={w_stop}");

        let (r_pop, sep_pop, w_pop) = run_dynamic_case(1.20, 3.6, 0.06, 0.05, 0.02, |t| {
            let dt2 = (t - 1.2).max(0.0);
            vec![TestPed { x: 1.9, y: -0.95 + 1.10 * dt2, vx: 0.0, vy: 1.10, visible: t >= 1.2 }]
        });
        assert!(r_pop && w_pop == 0 && sep_pop >= 0.53, "popup failed: r={r_pop} sep={sep_pop:.3} w={w_pop}");
    }

    // 220 ms stale +/-0.25 m/s noisy tracker and 3-person multi-actor crowd pass collision-free.
    #[test]
    fn noisy_tracker_and_crowd_evaded() {
        let (r_noisy, sep_noisy, w_noisy) = run_dynamic_case(1.15, 3.6, 0.22, 0.25, 0.06, |t| {
            vec![TestPed { x: 3.2 - 0.80 * t, y: 0.05, vx: -0.80, vy: 0.0, visible: true }]
        });
        assert!(
            r_noisy && w_noisy == 0 && sep_noisy >= 0.53,
            "noisy stale tracker failed: r={r_noisy} sep={sep_noisy:.3} w={w_noisy}"
        );

        let (r_crowd, sep_crowd, w_crowd) = run_dynamic_case(1.35, 4.0, 0.06, 0.05, 0.02, |t| {
            vec![
                TestPed { x: 3.6 - 0.80 * t, y: 0.15, vx: -0.80, vy: 0.0, visible: true },
                TestPed { x: 1.5, y: -1.2 + 0.75 * t, vx: 0.0, vy: 0.75, visible: true },
                TestPed { x: 2.7, y: 1.2 - 0.70 * t, vx: 0.0, vy: -0.70, visible: true },
            ]
        });
        assert!(
            r_crowd && w_crowd == 0 && sep_crowd >= 0.53,
            "3-person crowd failed: r={r_crowd} sep={sep_crowd:.3} w={w_crowd}"
        );
    }

    // Narrow 1.15 m bottleneck yields cleanly without wall collision and resumes once clear.
    #[test]
    fn narrow_bottleneck_yields_cleanly() {
        let (reached, min_sep, wall_hits) = run_dynamic_case(0.575, 3.2, 0.06, 0.05, 0.02, |t| {
            let x = (2.6 - 0.70 * t).max(1.65);
            let vx = if t < 1.35 { -0.70 } else { 0.0 };
            vec![TestPed { x, y: 0.0, vx, vy: 0.0, visible: t < 2.6 }]
        });
        assert!(
            reached && wall_hits == 0 && min_sep >= 0.53,
            "narrow bottleneck yield failed: r={reached} sep={min_sep:.3} w={wall_hits}"
        );
    }

    // Point-blank actor (< 0.53 m ahead) never causes RELAXED_DYN to advance closer.
    #[test]
    fn point_blank_popup_never_advances() {
        let mut pts = Vec::new();
        push_wall(&mut pts, -1.0, 1.2, 4.0, 1.2);
        push_wall(&mut pts, -1.0, -1.2, 4.0, -1.2);
        let pos = [0.0, 0.0, 0.45];
        let yaw = 0.0;
        let pred = LtScanPrediction {
            start_x: 0.52,
            start_y: 0.0,
            end_x: 0.52 - 0.90 * 1.5,
            end_y: 0.0,
            radius: 0.53,
            min_z: -0.5,
            max_z: 1.8,
        };
        let (grid, inf, meas, esdf) = build_scene(&pts, pos, yaw, vec![pred], 1.5);
        let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
        let ref_path = [[0.0, 0.0, 0.45], [3.0, 0.0, 0.45]];
        let mut ctrl = Mppi3dController::new();
        let cfg = Mppi3dConfig::default();
        let vel = LtNavTwist { vx: 0.45, vy: 0.0, wz: 0.0 };
        match ctrl.step(pos, yaw, vel, &ref_path, [3.0, 0.0, 0.45], None, false, 0.02, &cfg, &view, &esdf) {
            Mppi3dStepOutcome::Blocked(_) => {}
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(
                    twist.vx <= 0.12 || twist.wz.abs() > 0.35,
                    "point-blank actor must brake or pivot away, not charge forward: {twist:?}"
                );
            }
            Mppi3dStepOutcome::Reached => panic!("unexpected Reached"),
        }
    }

    // Impassable 1.15 m bottleneck with wide entrance bay: backs out to let non-yielding NPC pass,
    // then resumes to goal; with a rear wall blocking retreat, stops safely without wall collision.
    #[test]
    fn narrow_bottleneck_reverse_yield_and_rear_wall_stop() {
        use std::collections::VecDeque;

        // 1. Wide entrance bay [-1.8, 0.6] (2.4 m wide) feeding into 1.15 m narrow choke [0.6, 3.0].
        let mut pts = Vec::new();
        push_wall(&mut pts, -1.8, 1.20, 0.60, 1.20);
        push_wall(&mut pts, -1.8, -1.20, 0.60, -1.20);
        push_wall(&mut pts, 0.60, 0.575, 0.60, 1.20);
        push_wall(&mut pts, 0.60, -1.20, 0.60, -0.575);
        push_wall(&mut pts, 0.60, 0.575, 3.40, 0.575);
        push_wall(&mut pts, 0.60, -0.575, 3.40, -0.575);
        let (mut grid, inf, meas, mut esdf) =
            build_scene(&pts, [0.8, 0.0, 0.45], 0.0, Vec::new(), 1.5);
        let ref_path = [[-1.0, 0.0, 0.45], [0.6, 0.0, 0.45], [2.8, 0.0, 0.45]];
        let goal = [2.8, 0.0, 0.45];
        let mut cfg = Mppi3dConfig::default();
        cfg.max_speed_mps = 0.85;
        cfg.max_lateral_mps = 0.30;
        let mut ctrl = Mppi3dController::new();
        let mut pos = [0.95, 0.0, 0.45];
        let mut yaw = 0.0_f64;
        let mut delay_q: VecDeque<LtNavTwist> = VecDeque::from(vec![LtNavTwist::default(); 5]);
        let mut vel = LtNavTwist::default();
        let mut reached = false;
        let mut backed_up = false;
        let mut min_sep = f64::INFINITY;
        let mut wall_hits = 0usize;
        let dt = 0.02;

        for tick in 1..=750 {
            let t = tick as f64 * dt;
            let px = 2.95 - 0.65 * t;
            let py = 0.05;
            let vis = px > -1.5;
            let preds = if vis {
                vec![LtScanPrediction {
                    start_x: px,
                    start_y: py,
                    end_x: px - 0.65 * 1.5,
                    end_y: py,
                    radius: 0.53,
                    min_z: -0.5,
                    max_z: 1.8,
                }]
            } else {
                Vec::new()
            };
            grid.update_dynamic_state(pos, yaw, true, 0.06, 1.5, &preds);
            let view = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            let (z_lo, z_hi) = Mppi3dController::local_z_bounds(pos, &ref_path, 0.17);
            esdf.update_if_needed_for_z_range(&view, pos, z_lo, z_hi, 1, 0);
            let raw = match ctrl.step(pos, yaw, vel, &ref_path, goal, None, false, t, &cfg, &view, &esdf) {
                Mppi3dStepOutcome::Reached => {
                    reached = true;
                    break;
                }
                Mppi3dStepOutcome::Command { twist, .. } => {
                    if twist.vx < -0.10 {
                        backed_up = true;
                    }
                    twist
                }
                Mppi3dStepOutcome::Blocked(_) => LtNavTwist::default(),
            };
            delay_q.push_back(raw);
            let delayed = delay_q.pop_front().unwrap_or_default();
            let alpha = dt / 0.18;
            vel.vx += alpha * (delayed.vx - vel.vx);
            vel.vy += alpha * (0.35 * delayed.vy - vel.vy);
            vel.wz += alpha * (delayed.wz - vel.wz);
            pos[0] += (vel.vx * yaw.cos() - vel.vy * yaw.sin()) * dt;
            pos[1] += (vel.vx * yaw.sin() + vel.vy * yaw.cos()) * dt;
            yaw = normalize_angle(yaw + vel.wz * dt);
            if view.cylinder_occupancy(pos, yaw) != 0 {
                wall_hits += 1;
            }
            if vis {
                let (s, c) = yaw.sin_cos();
                let fsep = (pos[0] + 0.17 * c - px).hypot(pos[1] + 0.17 * s - py);
                let rsep = (pos[0] - 0.17 * c - px).hypot(pos[1] - 0.17 * s - py);
                min_sep = min_sep.min(fsep.min(rsep));
            }
        }
        assert!(backed_up, "should trigger controlled reverse-yield out of 1.15 m bottleneck");
        assert!(
            reached && wall_hits == 0 && min_sep >= 0.53,
            "bottleneck reverse-yield failed: reach={reached} wall={wall_hits} sep={min_sep:.3} pos={pos:?}"
        );

        // 2. Solid rear wall directly behind robot inside 1.15 m choke: must NEVER back into wall.
        let mut boxed = Vec::new();
        push_wall(&mut boxed, -0.55, 0.575, 3.0, 0.575);
        push_wall(&mut boxed, -0.55, -0.575, 3.0, -0.575);
        push_wall(&mut boxed, -0.55, -0.575, -0.55, 0.575);
        let p_close = LtScanPrediction {
            start_x: 1.05,
            start_y: 0.0,
            end_x: 1.05 - 0.75 * 1.5,
            end_y: 0.0,
            radius: 0.53,
            min_z: -0.5,
            max_z: 1.8,
        };
        let (bgrid, binf, bmeas, besdf) =
            build_scene(&boxed, [0.0, 0.0, 0.45], 0.0, vec![p_close], 1.5);
        let bview = bgrid.view(ScanBitmaps { inflated: &binf, measured: &bmeas });
        let mut bctrl = Mppi3dController::new();
        let bref = [[0.0, 0.0, 0.45], [2.5, 0.0, 0.45]];
        match bctrl.step([0.0, 0.0, 0.45], 0.0, LtNavTwist::default(), &bref, [2.5, 0.0, 0.45], None, false, 0.02, &cfg, &bview, &besdf) {
            Mppi3dStepOutcome::Blocked(_) => {}
            Mppi3dStepOutcome::Command { twist, .. } => {
                assert!(twist.vx >= -0.01, "must not reverse into rear wall: {twist:?}");
            }
            Mppi3dStepOutcome::Reached => panic!("unexpected Reached"),
        }
    }
}
