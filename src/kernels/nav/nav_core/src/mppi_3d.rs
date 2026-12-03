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
use crate::esdf_3d::LocalEsdf3d;
use crate::scan_grid::ScanGridView;

const HORIZON_STEPS: usize = 18;
const HORIZON_DT_S: f64 = 0.10; // 18 * 0.10 = 1.80 s lookahead
const K_FINE_NOISE: usize = 32;
const K_BROAD_NOISE: usize = 12;
const K_NOISE_TOTAL: usize = K_FINE_NOISE + K_BROAD_NOISE;
const K_MAX_SEEDS: usize = 40;
const K_MAX_TOTAL: usize = K_NOISE_TOTAL + K_MAX_SEEDS;
const STALL_TIMEOUT_STATIC_S: f64 = 2.0;
const STALL_TIMEOUT_DYNAMIC_S: f64 = 3.5;
const INFEASIBLE_COST: f64 = 1.0e18;
const REF_WINDOW_M: f64 = 3.6;
const REF_SAMPLE_STEP_M: f64 = 0.15;
const MAX_REF_SAMPLES: usize = 32;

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
    tan_yaw: f64,
    slope_sin: f64,
}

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
    /// Extracted local 3D reference polyline around the robot.
    ref_local: [RefSample; MAX_REF_SAMPLES],
    ref_len: usize,
    ref_total_s: f64,
    path_cursor: usize,
    /// Smoothed command from previous control tick (anchors step-0 rate penalty).
    last_cmd: LtNavTwist,
    last_step_s: Option<f64>,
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
            ref_local: [RefSample::default(); MAX_REF_SAMPLES],
            ref_len: 0,
            ref_total_s: 0.0,
            path_cursor: 0,
            last_cmd: LtNavTwist::default(),
            last_step_s: None,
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
        self.ref_len = 0;
        self.ref_total_s = 0.0;
        self.path_cursor = 0;
        self.last_cmd = LtNavTwist::default();
        self.last_step_s = None;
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
            Some(prev) if now_s > prev => (now_s - prev).clamp(0.005, 0.15),
            _ => 0.02,
        };
        self.last_step_s = Some(now_s);

        let v_max = cfg.max_speed_mps.clamp(0.10, 2.5);
        let vy_max = cfg.max_lateral_mps.min(0.45 * v_max).clamp(0.0, 0.50);
        let w_max = cfg.max_yaw_rate_rad_s.clamp(0.20, 2.5);
        let v_min = cfg.min_speed_mps.clamp(0.02, v_max);
        let acc_max = cfg.max_accel_mps2.clamp(0.25, 4.0);
        let w_acc_max = cfg.max_yaw_accel_rad_s2.clamp(0.5, 6.0);
        let acc_rad = cfg.acceptance_radius_m.max(0.05);
        let h_tol = cfg.height_tolerance_m.max(0.10);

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
        let enter_rad = cfg.heading_align_enter_rad.clamp(0.45, 1.45);
        let exit_rad = cfg.heading_align_exit_rad.clamp(0.15, enter_rad * 0.85);
        if self.aligning_heading {
            if start_yaw_err.abs() <= exit_rad {
                self.aligning_heading = false;
            }
        } else if start_yaw_err.abs() > (enter_rad + 0.15).min(1.25) && d_goal_xy > acc_rad * 1.4 {
            self.aligning_heading = true;
        }

        // 3. Check starting 3D clearance & whether monotonic-ESDF margin departure is active.
        let cyl_rad = grid.grid.cylinder_radius().max(0.10);
        let cyl_off = grid.grid.cylinder_offset().max(0.0);
        let (start_sy, start_cy) = yaw.sin_cos();
        let (_, _, _, start_ref_yaw, _, start_slope_sin, _) = self.project_local(pos[0], pos[1], 0);
        let start_z_half = if start_slope_sin.abs() > 0.02 {
            cyl_off * (start_slope_sin * (yaw - start_ref_yaw).cos()).clamp(-0.65, 0.65)
        } else {
            0.0
        };
        let start_occ = grid.cylinder_occupancy_pitched(pos, yaw, start_cy, start_sy, start_z_half);
        let start_esdf =
            esdf.twin_cylinder_distance_pitched(pos, start_cy, start_sy, cyl_off, start_z_half)
                as f64;
        let in_start_margin = start_occ != 0;
        let departure_floor = if in_start_margin {
            // Never permit motion deeper into a real physical obstacle.
            if grid.grid.no_go_pose(pos, yaw, 0.0) || start_esdf < cyl_rad * 0.50 {
                self.reset_shaper();
                self.consecutive_blocked += 1;
                return Mppi3dStepOutcome::Blocked("start_in_collision");
            }
            (start_esdf - 0.025).max(cyl_rad * 0.50)
        } else {
            0.0
        };

        // 4. Generate candidate control sequences: warm-start Gaussian perturbations + structured seeds.
        let total_k = self.build_candidates(
            pos,
            yaw,
            measured_vel,
            start_s,
            d_goal_xy,
            v_max,
            vy_max,
            w_max,
        );

        // Target point along reference path at horizon reach.
        let horizon_reach = (v_max * (HORIZON_STEPS as f64) * HORIZON_DT_S).clamp(1.2, REF_WINDOW_M);
        let target_s = (start_s + horizon_reach).min(self.ref_total_s);
        let target_pt = self.sample_ref_at_s(target_s);

        // Update detour-side hold decay when robot returns to centerline with clear sightline.
        let start_cross = self.cross_track_signed(pos);
        if self.detour_hold_ticks > 0 {
            self.detour_hold_ticks -= 1;
            if self.detour_hold_ticks == 0 && start_cross.abs() < 0.10 {
                self.detour_side = 0;
            }
        }

        // 5. Evaluate all K rollouts in exact 3D geometry (zero allocations).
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

        for k in 0..total_k {
            let eval = self.evaluate_rollout(
                &self.candidates[k],
                pos,
                yaw,
                measured_vel,
                start_s,
                target_s,
                target_pt,
                goal_xyz,
                goal_yaw,
                align_terminal_yaw,
                v_max,
                acc_max,
                w_max,
                cyl_rad,
                cyl_off,
                cfg.esdf_margin_m,
                in_start_margin,
                departure_floor,
                false,
                grid,
                esdf,
            );
            self.feasible[k] = eval.feasible;
            self.costs[k] = eval.cost;
            self.lateral_bias[k] = eval.lateral_bias;
            if eval.feasible {
                feasible_count += 1;
                if eval.cost < min_cost {
                    min_cost = eval.cost;
                    best_k = Some(k);
                    best_eval = eval;
                }
            }
        }

        let Some(best_idx) = best_k else {
            self.u_seq = [[0.0; 3]; HORIZON_STEPS];
            self.reset_shaper();
            self.consecutive_blocked += 1;
            return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
        };

        // 6. Softmax-weighted control fusion + Savitzky-Golay filter with 3D collision re-check.
        let temp = cfg.temperature.clamp(0.05, 5.0);
        let mut u_blend = [[0.0; 3]; HORIZON_STEPS];
        let mut w_sum = 0.0;
        let best_side = self.lateral_bias[best_idx];
        for k in 0..total_k {
            if !self.feasible[k] {
                continue;
            }
            // Prevent bi-modal averaging of opposite detour branches around centered obstacles.
            if best_side.abs() > 0.14
                && self.lateral_bias[k].abs() > 0.14
                && best_side.signum() != self.lateral_bias[k].signum()
            {
                continue;
            }
            let diff = ((self.costs[k] - min_cost) / temp).min(40.0);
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

        let u_sg = savitzky_golay_smooth(&u_blend, self.last_cmd, v_max, vy_max, w_max);
        let mut u_star = u_sg;
        let mut star_eval = self.evaluate_rollout(
            &u_star,
            pos,
            yaw,
            measured_vel,
            start_s,
            target_s,
            target_pt,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            v_max,
            acc_max,
            w_max,
            cyl_rad,
            cyl_off,
            cfg.esdf_margin_m,
            in_start_margin,
            departure_floor,
            true,
            grid,
            esdf,
        );

        // If blended/smoothed sequence collides or degrades substantially, fall back to best verified rollout.
        if !star_eval.feasible || star_eval.cost > best_eval.cost + 2.5 {
            let u_best_sg = savitzky_golay_smooth(
                &self.candidates[best_idx],
                self.last_cmd,
                v_max,
                vy_max,
                w_max,
            );
            let best_sg_eval = self.evaluate_rollout(
                &u_best_sg,
                pos,
                yaw,
                measured_vel,
                start_s,
                target_s,
                target_pt,
                goal_xyz,
                goal_yaw,
                align_terminal_yaw,
                v_max,
                acc_max,
                w_max,
                cyl_rad,
                cyl_off,
                cfg.esdf_margin_m,
                in_start_margin,
                departure_floor,
                true,
                grid,
                esdf,
            );
            if best_sg_eval.feasible && best_sg_eval.cost <= best_eval.cost + 1.5 {
                u_star = u_best_sg;
                star_eval = best_sg_eval;
            } else {
                let best_exact = self.evaluate_rollout(
                    &self.candidates[best_idx],
                    pos,
                    yaw,
                    measured_vel,
                    start_s,
                    target_s,
                    target_pt,
                    goal_xyz,
                    goal_yaw,
                    align_terminal_yaw,
                    v_max,
                    acc_max,
                    w_max,
                    cyl_rad,
                    cyl_off,
                    cfg.esdf_margin_m,
                    in_start_margin,
                    departure_floor,
                    true,
                    grid,
                    esdf,
                );
                if !best_exact.feasible {
                    self.u_seq = [[0.0; 3]; HORIZON_STEPS];
                    self.reset_shaper();
                    self.consecutive_blocked += 1;
                    return Mppi3dStepOutcome::Blocked("mppi_no_feasible_rollout");
                }
                u_star = self.candidates[best_idx];
                star_eval = best_exact;
            }
        }

        // Lock detour side whenever winning rollout bends meaningfully around an obstacle.
        if star_eval.lateral_bias.abs() > 0.18 {
            self.detour_side = if star_eval.lateral_bias > 0.0 { 1 } else { -1 };
            self.detour_hold_ticks = 30;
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
        // Allow active lateral pull-over / evasive maneuvers around moving obstacles.
        let evasive_yield = has_active_preds
            && (star_eval.lateral_bias.abs() > 0.12 || max_cmd_v >= 0.08);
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
        let stall_timeout = if has_active_preds {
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
                    && s_gain >= 0.45
                    && !has_active_preds;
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
                } else if now_s - anchor_t >= stall_timeout && s_gain < 0.45 {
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
        let execution_frozen = self.aligning_heading && raw_cmd.vx.hypot(raw_cmd.vy) < 0.05;
        let cmd = self.shape_command(
            raw_cmd,
            dt_ctrl,
            v_max,
            vy_max,
            w_max,
            v_min,
            acc_max,
            w_acc_max,
            execution_frozen,
        );

        let local_path = self.trace_local_path(&u_star, pos, yaw, start_s);
        // Report effective execution heading error against the verified local rollout direction
        // (when arcing cleanly, local heading matches body yaw; when turning in place, preserve
        // start_yaw_err so BlockageGate and safety checks see real alignment intent).
        // Check pre-shaper `raw_cmd.vx` so post-stop shaper ramp-up does not falsely latch `start_yaw_err`.
        let exec_yaw_err = if execution_frozen || raw_cmd.vx < 0.08 {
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
            let tan_yaw = (b[1] - a[1]).atan2(b[0] - a[0]);
            self.ref_local[count] = RefSample {
                pos: p,
                s: cur_s,
                tan_yaw,
                slope_sin: 0.0,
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

        // Smooth tangents and 3D pitch slopes across immediate neighbors so sharp 90 deg corners
        // stay centered and sloped stairs tilt twin-cylinder queries accurately.
        if count >= 2 {
            for i in 0..count {
                let p0 = self.ref_local[i.saturating_sub(1)].pos;
                let p1 = self.ref_local[(i + 1).min(count - 1)].pos;
                let dx = p1[0] - p0[0];
                let dy = p1[1] - p0[1];
                let dz = p1[2] - p0[2];
                let dxy = dx.hypot(dy);
                if dxy > 1e-4 {
                    self.ref_local[i].tan_yaw = dy.atan2(dx);
                    let ds3 = (dxy * dxy + dz * dz).sqrt();
                    self.ref_local[i].slope_sin = if dz.abs() > 1e-4 {
                        (dz / ds3).clamp(-0.65, 0.65)
                    } else {
                        0.0
                    };
                }
            }
        }

        self.ref_len = count;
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

    /// Project `(x, y)` onto `ref_local` starting near `hint_idx`, returning
    /// `(arc_s, cross_sq, signed_cross, tan_yaw, z_ref, slope_sin, new_hint_idx)`.
    #[inline]
    fn project_local(
        &self,
        x: f64,
        y: f64,
        hint_idx: usize,
    ) -> (f64, f64, f64, f64, f64, f64, usize) {
        if self.ref_len == 0 {
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0);
        }
        if self.ref_len == 1 {
            let p = self.ref_local[0];
            let dx = x - p.pos[0];
            let dy = y - p.pos[1];
            return (p.s, dx * dx + dy * dy, 0.0, p.tan_yaw, p.pos[2], p.slope_sin, 0);
        }
        let last = self.ref_len - 1;
        let lo = hint_idx.saturating_sub(1).min(last - 1);
        let hi = (hint_idx + 5).min(last - 1);
        let mut best_i = lo;
        let mut best_t = 0.0;
        let mut best_d2 = f64::INFINITY;
        for i in lo..=hi {
            let a = self.ref_local[i].pos;
            let b = self.ref_local[i + 1].pos;
            let vx = b[0] - a[0];
            let vy = b[1] - a[1];
            let l2 = vx * vx + vy * vy;
            let t = if l2 > 1e-10 {
                (((x - a[0]) * vx + (y - a[1]) * vy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let px = a[0] + t * vx;
            let py = a[1] + t * vy;
            let d2 = (x - px) * (x - px) + (y - py) * (y - py);
            if d2 < best_d2 {
                best_d2 = d2;
                best_i = i;
                best_t = t;
            }
        }
        let a = self.ref_local[best_i];
        let b = self.ref_local[best_i + 1];
        let s = a.s + best_t * (b.s - a.s);
        let z = a.pos[2] + best_t * (b.pos[2] - a.pos[2]);
        let slope_sin = a.slope_sin + best_t * (b.slope_sin - a.slope_sin);
        let vx = b.pos[0] - a.pos[0];
        let vy = b.pos[1] - a.pos[1];
        let seg_len = vx.hypot(vy).max(1e-6);
        let px = a.pos[0] + best_t * vx;
        let py = a.pos[1] + best_t * vy;
        // Positive signed cross = robot lies to the left of path direction.
        let signed_cross = (vx * (y - py) - vy * (x - px)) / seg_len;
        let tan_yaw = normalize_angle(a.tan_yaw + best_t * normalize_angle(b.tan_yaw - a.tan_yaw));
        (s, best_d2, signed_cross, tan_yaw, z, slope_sin, best_i)
    }

    #[inline]
    fn cross_track_signed(&self, pos: [f64; 3]) -> f64 {
        self.project_local(pos[0], pos[1], 0).2
    }

    #[allow(clippy::too_many_arguments)]
    fn build_candidates(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        _measured_vel: LtNavTwist,
        start_s: f64,
        d_goal_xy: f64,
        v_max: f64,
        vy_max: f64,
        w_max: f64,
    ) -> usize {
        // 1. Gaussian perturbations around warm-start sequence `u_seq`.
        for k in 0..K_NOISE_TOTAL {
            let noise = &self.noise_bank[k];
            let dst = &mut self.candidates[k];
            for t in 0..HORIZON_STEPS {
                dst[t] = [
                    (self.u_seq[t][0] + noise[t][0] * v_max).clamp(0.0, v_max),
                    (self.u_seq[t][1] + noise[t][1] * vy_max).clamp(-vy_max, vy_max),
                    (self.u_seq[t][2] + noise[t][2] * w_max).clamp(-w_max, w_max),
                ];
            }
        }

        // 2. Structured deterministic multi-modal seeds (CMU local_planner / SE-MPPI).
        let mut idx = K_NOISE_TOTAL;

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
            if idx < K_MAX_TOTAL {
                self.candidates[idx] = self.build_pursuit_seed(
                    pos,
                    yaw,
                    start_s,
                    d_goal_xy,
                    v_max * v_scale,
                    vy_max,
                    w_max,
                );
                idx += 1;
            }
        }

        // Seeds: constant-curvature forward arcs spanning full left/right turn fan.
        let wz_fracs = [0.0, 0.14, -0.14, 0.36, -0.36, 0.72, -0.72];
        let vx_fracs = [0.95_f64, 0.48];
        for &vf in &vx_fracs {
            for &wf in &wz_fracs {
                if idx >= K_MAX_TOTAL {
                    break;
                }
                let vx = (vf * v_max).clamp(0.0, v_max);
                let wz = (wf * w_max).clamp(-w_max, w_max);
                self.candidates[idx] = [[vx, 0.0, wz]; HORIZON_STEPS];
                idx += 1;
            }
        }

        // Seeds: S-curve dodge-and-rejoin arcs + parallel lane-change seeds (timed to HORIZON_DT_S = 0.10 s).
        let s_specs: [(f64, f64, f64); 4] = [
            (0.60, 0.70, -0.45),
            (0.60, -0.70, 0.45),
            (0.45, 0.95, -0.65),
            (0.45, -0.95, 0.65),
        ];
        for &(vf, w1, w2) in &s_specs {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let vx = (vf * v_max).clamp(0.0, v_max);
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

        // Seeds: parallel-lane tangent alignment (levels yaw onto corridor tangent without pulling
        // back to centerline — cleanly passes long obstacles or oncoming traffic along the wall).
        for &(vf, vy_sign) in &[(0.65_f64, 1.0_f64), (0.65_f64, -1.0_f64)] {
            if idx >= K_MAX_TOTAL {
                break;
            }
            self.candidates[idx] = self.build_parallel_lane_seed(
                pos,
                yaw,
                (vf * v_max).clamp(0.0, v_max),
                vy_sign * vy_max,
                w_max,
            );
            idx += 1;
        }

        let lane_specs: [(f64, f64); 2] = [(0.75, 0.90), (0.75, -0.90)];
        for &(vf, w_turn) in &lane_specs {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let vx = (vf * v_max).clamp(0.0, v_max);
            let mut seq = [[0.0; 3]; HORIZON_STEPS];
            for (t, u) in seq.iter_mut().enumerate() {
                let wf = if t < 4 {
                    w_turn
                } else if t < 8 {
                    -w_turn
                } else {
                    0.0
                };
                *u = [vx, 0.0, (wf * w_max).clamp(-w_max, w_max)];
            }
            self.candidates[idx] = seq;
            idx += 1;
        }

        // Seeds: strafe-assisted tight corridor centering & passing.
        let strafe_specs: [(f64, f64, f64); 4] = [
            (0.45, 0.85, 0.0),
            (0.45, -0.85, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, -1.0, 0.0),
        ];
        for &(vf, vyf, wf) in &strafe_specs {
            if idx >= K_MAX_TOTAL {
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

        // Seeds: pure in-place rotations above RL gait deadband + full brake.
        let turn_specs = [1.0_f64, -1.0, 0.70, -0.70, 0.0];
        for &wf in &turn_specs {
            if idx >= K_MAX_TOTAL {
                break;
            }
            let wz = (wf * w_max).clamp(-w_max, w_max);
            self.candidates[idx] = [[0.0, 0.0, wz]; HORIZON_STEPS];
            idx += 1;
        }

        // Seeds: turn-first then walk forward (crucial for 90 deg+ turns from standstill!).
        for &sign in &[1.0_f64, -1.0] {
            if idx >= K_MAX_TOTAL {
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

        // Seeds: diagonal pull-over & parallel pass / yield (steers ~0.58 m laterally via vx+wz
        // at ~41 deg then straightens parallel to wall; works even under low quadruped vy_gain).
        for &(mid_vx, end_vx) in &[(0.85_f64, 0.45_f64), (0.80_f64, 0.0_f64)] {
            for &sign in &[1.0_f64, -1.0] {
                if idx >= K_MAX_TOTAL {
                    break;
                }
                let mut seq = [[0.0; 3]; HORIZON_STEPS];
                for (t, u) in seq.iter_mut().enumerate() {
                    *u = if t < 6 {
                        [0.35 * v_max, sign * 0.6 * vy_max, sign * w_max]
                    } else if t < 11 {
                        [mid_vx * v_max, sign * 0.4 * vy_max, 0.0]
                    } else if t < 15 {
                        [0.35 * v_max, 0.0, -sign * w_max]
                    } else {
                        [end_vx * v_max, 0.0, -sign * 0.5 * w_max]
                    };
                }
                self.candidates[idx] = seq;
                idx += 1;
            }
        }

        idx
    }

    #[allow(clippy::too_many_arguments)]
    fn build_pursuit_seed(
        &self,
        pos: [f64; 3],
        yaw: f64,
        start_s: f64,
        _d_goal_xy: f64,
        v_cap: f64,
        vy_max: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut syaw = yaw;
        let mut hint = 0usize;
        let _ = start_s;

        for step_u in &mut seq {
            let (s_cur, _, _, _, _, _, next_hint) = self.project_local(sx, sy, hint);
            hint = next_hint;
            let la = (0.45 + 0.35 * v_cap).clamp(0.45, 0.90);
            let target = self.sample_ref_at_s((s_cur + la).min(self.ref_total_s));
            let dx = target[0] - sx;
            let dy = target[1] - sy;
            let dist = dx.hypot(dy);
            if dist <= 0.08 {
                *step_u = [0.0; 3];
                continue;
            }
            let desired_yaw = dy.atan2(dx);
            let yaw_err = normalize_angle(desired_yaw - syaw);
            let wz = (1.9 * yaw_err).clamp(-w_max, w_max);
            let align_scale = if yaw_err.abs() >= 1.10 {
                0.0
            } else if yaw_err.abs() <= 0.30 {
                1.0
            } else {
                1.0 - (yaw_err.abs() - 0.30) / 0.80
            };
            let vx = (v_cap * align_scale * (dist / 0.45).clamp(0.25, 1.0)).clamp(0.0, v_cap);
            let c = syaw.cos();
            let s = syaw.sin();
            let err_lat = -s * dx + c * dy;
            let vy = if align_scale > 0.25 {
                (0.45 * err_lat).clamp(-vy_max * 0.5, vy_max * 0.5)
            } else {
                0.0
            };
            *step_u = [vx, vy, wz];
            let mid_yaw = syaw + 0.5 * wz * HORIZON_DT_S;
            sx += (vx * mid_yaw.cos() - vy * mid_yaw.sin()) * HORIZON_DT_S;
            sy += (vx * mid_yaw.sin() + vy * mid_yaw.cos()) * HORIZON_DT_S;
            syaw = normalize_angle(syaw + wz * HORIZON_DT_S);
        }
        seq
    }

    fn build_parallel_lane_seed(
        &self,
        pos: [f64; 3],
        yaw: f64,
        vx: f64,
        vy_bias: f64,
        w_max: f64,
    ) -> [[f64; 3]; HORIZON_STEPS] {
        let mut seq = [[0.0; 3]; HORIZON_STEPS];
        let mut sx = pos[0];
        let mut sy = pos[1];
        let mut syaw = yaw;
        let mut hint = 0usize;

        for (t, step_u) in seq.iter_mut().enumerate() {
            let (_, _, _, tan_yaw, _, _, next_hint) = self.project_local(sx, sy, hint);
            hint = next_hint;
            let yaw_err = normalize_angle(tan_yaw - syaw);
            let wz = (2.2 * yaw_err).clamp(-w_max, w_max);
            let vy = if t < 6 { vy_bias } else { 0.0 };
            *step_u = [vx, vy, wz];
            let mid_yaw = syaw + 0.5 * wz * HORIZON_DT_S;
            let (ms, mc) = mid_yaw.sin_cos();
            sx += (vx * mc - 0.35 * vy * ms) * HORIZON_DT_S;
            sy += (vx * ms + 0.35 * vy * mc) * HORIZON_DT_S;
            syaw = normalize_angle(syaw + wz * HORIZON_DT_S);
        }
        seq
    }

    #[allow(clippy::too_many_arguments)]
    fn evaluate_rollout(
        &self,
        seq: &[[f64; 3]; HORIZON_STEPS],
        start_pos: [f64; 3],
        start_yaw: f64,
        measured_vel: LtNavTwist,
        start_s: f64,
        target_s: f64,
        target_pt: [f64; 3],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        v_max: f64,
        acc_max: f64,
        w_max: f64,
        cyl_rad: f64,
        cyl_off: f64,
        esdf_margin: f64,
        in_start_margin: bool,
        departure_floor: f64,
        exact_occ_always: bool,
        grid: &ScanGridView<'_>,
        esdf: &LocalEsdf3d,
    ) -> RolloutEval {
        let mut x = start_pos[0];
        let mut y = start_pos[1];
        let mut z = start_pos[2];
        let mut yaw = start_yaw;
        let mut hint = 0usize;

        let mut cost = 0.0;
        let mut min_clearance = f64::INFINITY;
        let mut lat_sum = 0.0;
        let mut departed_to_free = !in_start_margin;
        let mut prev_u = [self.last_cmd.vx, self.last_cmd.vy, self.last_cmd.wz];
        // Anchor rollout inertia to measured body velocity (when finite) with realistic ~130 ms
        // quadruped gait tracking lag so approaching tight corners decelerates before the safety gate.
        let mut exec_u = if measured_vel.vx.is_finite()
            && measured_vel.vy.is_finite()
            && measured_vel.wz.is_finite()
        {
            [measured_vel.vx, measured_vel.vy, measured_vel.wz]
        } else {
            prev_u
        };
        const LAG_ALPHA: f64 = 0.45;
        // Legged quadruped gaits achieve ~35% of commanded lateral velocity relative to
        // forward/yaw tracking; modeling this conservatively prevents under-turning around obstacles.
        const QUADRUPED_VY_EFF: f64 = 0.35;
        let esdf_valid = esdf.valid();
        let esdf_res_m = esdf.resolution_m() as f64;
        let esdf_safe_shell = cyl_rad + esdf_res_m + grid.grid.resolution() + 0.05;
        let esdf_hard_reject = (cyl_rad - esdf_res_m - 0.02).max(0.05);

        let preds = grid.grid.predictions();
        let (pred_age, pred_horizon) = grid.grid.prediction_timing();
        let has_preds = !preds.is_empty() && pred_horizon > 0.0;
        // When yielding to a moving pedestrian in a hallway, allow hugging static walls
        // closer than the normal cruise margin so passing lanes remain feasible.
        let eff_esdf_margin = if has_preds {
            esdf_margin.min(0.20)
        } else {
            esdf_margin
        };
        let inv_margin = 1.0 / eff_esdf_margin.max(0.10);
        let crit_margin = if has_preds { 0.05 } else { 0.10 };
        let inv_crit = 1.0 / crit_margin;
        let prox_dist = 0.28;
        let dt = HORIZON_DT_S;
        let inv_two_acc = 1.0 / (2.0 * acc_max.max(0.40));

        let mut last_s = start_s;
        let mut last_tan_yaw = yaw;

        for (t, &u) in seq.iter().enumerate() {
            let vx = u[0];
            let vy = u[1];
            let wz = u[2];
            exec_u[0] += LAG_ALPHA * (vx - exec_u[0]);
            exec_u[1] += LAG_ALPHA * (QUADRUPED_VY_EFF * vy - exec_u[1]);
            exec_u[2] += LAG_ALPHA * (wz - exec_u[2]);

            // Integrate SE(2) midpoint kinematics with gait-lagged velocity.
            let prev_x = x;
            let prev_y = y;
            let mid_yaw = yaw + 0.5 * exec_u[2] * dt;
            let (ms, mc) = mid_yaw.sin_cos();
            x += (exec_u[0] * mc - exec_u[1] * ms) * dt;
            y += (exec_u[0] * ms + exec_u[1] * mc) * dt;
            yaw = normalize_angle(yaw + exec_u[2] * dt);
            let (sy, cy) = yaw.sin_cos();

            // Project onto 3D reference polyline BEFORE 3D collision & ESDF checks so steep
            // stair ascents/descents evaluate occupancy at the step's actual 3D height & pitch.
            let (s_cur, cross_sq, signed_cross, raw_tan_yaw, z_ref, slope_sin, next_hint) =
                self.project_local(x, y, hint);
            z += (z_ref - z).clamp(-0.10, 0.10);
            let body_pitch_sin = if slope_sin.abs() > 0.02 {
                (slope_sin * (yaw - raw_tan_yaw).cos()).clamp(-0.65, 0.65)
            } else {
                0.0
            };
            let z_half_delta = cyl_off * body_pitch_sin;

            let p_check = [x, y, z];

            // 1. Fast ESDF-first 3D twin-cylinder screening; chosen sequence always checks exact voxels.
            let step_esdf = if esdf_valid {
                esdf.twin_cylinder_distance_pitched(p_check, cy, sy, cyl_off, z_half_delta) as f64
            } else {
                esdf.max_dist_m() as f64
            };
            if !exact_occ_always && esdf_valid && departed_to_free && step_esdf < esdf_hard_reject {
                return RolloutEval {
                    feasible: false,
                    cost: INFEASIBLE_COST,
                    end_s: last_s,
                    end_goal_dist: (goal_xyz[0] - x).hypot(goal_xyz[1] - y),
                    end_yaw_err: PI,
                    min_clearance_m: 0.0,
                    lateral_bias: 0.0,
                    escaped_margin: false,
                };
            }
            let occ = if exact_occ_always
                || !esdf_valid
                || !departed_to_free
                || step_esdf <= esdf_safe_shell
            {
                grid.cylinder_occupancy_pitched(p_check, yaw, cy, sy, z_half_delta)
            } else {
                0
            };
            if occ != 0 && departed_to_free {
                return RolloutEval {
                    feasible: false,
                    cost: INFEASIBLE_COST,
                    end_s: last_s,
                    end_goal_dist: (goal_xyz[0] - x).hypot(goal_xyz[1] - y),
                    end_yaw_err: PI,
                    min_clearance_m: 0.0,
                    lateral_bias: 0.0,
                    escaped_margin: false,
                };
            }
            let clearance = (step_esdf - cyl_rad).max(0.0);
            if clearance < min_clearance {
                min_clearance = clearance;
            }
            if occ != 0 {
                if grid.grid.no_go_pose(p_check, yaw, 0.0) || step_esdf < departure_floor {
                    return RolloutEval {
                        feasible: false,
                        cost: INFEASIBLE_COST,
                        end_s: last_s,
                        end_goal_dist: (goal_xyz[0] - x).hypot(goal_xyz[1] - y),
                        end_yaw_err: PI,
                        min_clearance_m: 0.0,
                        lateral_bias: 0.0,
                        escaped_margin: false,
                    };
                }
                // Reward increasing ESDF clearance while departing static inflation margin.
                cost += 12.0 * (cyl_rad + 0.06 - step_esdf).max(0.0);
            } else {
                departed_to_free = true;
            }

            hint = next_hint;
            last_s = s_cur;
            // Near the end of the path, aim directly at goal_xyz so minor terminal overshoots turn back in.
            let tan_yaw = if s_cur >= self.ref_total_s - 0.35
                && (goal_xyz[0] - x).hypot(goal_xyz[1] - y) > 0.06
            {
                (goal_xyz[1] - y).atan2(goal_xyz[0] - x)
            } else {
                raw_tan_yaw
            };
            last_tan_yaw = tan_yaw;
            lat_sum += signed_cross;

            // 2. 3D timed dynamic obstacle predictions (swept midpoint + endpoint checks prevent
            //    tunneling under high closing speeds such as head-on oncoming pedestrians).
            if has_preds {
                let t_end = (t as f64 + 1.0) * dt;
                let t_mid = (t as f64 + 0.5) * dt;
                let mx = 0.5 * (prev_x + x);
                let my = 0.5 * (prev_y + y);
                let fx = x + cyl_off * cy;
                let fy = y + cyl_off * sy;
                let rx = x - cyl_off * cy;
                let ry = y - cyl_off * sy;
                for pred in preds {
                    if z < pred.min_z || z > pred.max_z {
                        continue;
                    }
                    let f_mid = ((pred_age + t_mid) / pred_horizon).clamp(0.0, 1.35);
                    let px_m = pred.start_x + f_mid * (pred.end_x - pred.start_x);
                    let py_m = pred.start_y + f_mid * (pred.end_y - pred.start_y);
                    let d_mid = (mx + cyl_off * mc - px_m)
                        .hypot(my + cyl_off * ms - py_m)
                        .min((mx - cyl_off * mc - px_m).hypot(my - cyl_off * ms - py_m));

                    let f_end = ((pred_age + t_end) / pred_horizon).clamp(0.0, 1.35);
                    let px = pred.start_x + f_end * (pred.end_x - pred.start_x);
                    let py = pred.start_y + f_end * (pred.end_y - pred.start_y);
                    let d_end = (fx - px).hypot(fy - py).min((rx - px).hypot(ry - py));
                    let d_dyn = d_mid.min(d_end);
                    // Hard rejection stays at exact combined physical radius so narrow-hallway
                    // passing slots never collapse to infeasible; a steep soft near-contact
                    // barrier pushes rollouts well past the physical boundary whenever space allows.
                    let hard_r = pred.radius;
                    if d_dyn <= hard_r {
                        return RolloutEval {
                            feasible: false,
                            cost: INFEASIBLE_COST,
                            end_s: last_s,
                            end_goal_dist: (goal_xyz[0] - x).hypot(goal_xyz[1] - y),
                            end_yaw_err: PI,
                            min_clearance_m: 0.0,
                            lateral_bias: 0.0,
                            escaped_margin: false,
                        };
                    }
                    let dyn_buf = hard_r + 0.42;
                    if d_dyn < dyn_buf {
                        let pen = (dyn_buf - d_dyn) / 0.42;
                        cost += 22.0 * pen * pen * dt;
                        let near_r = hard_r + 0.08;
                        if d_dyn < near_r {
                            let npen = (near_r - d_dyn) / 0.08;
                            cost += 60.0 * npen * npen * dt;
                        }
                    }
                    // Soft oncoming-lane clearing tube: project moving obstacle 1.4 s ahead along its
                    // velocity vector so the robot clears an oncoming pedestrian's corridor early
                    // instead of waiting on the centerline until boxed in, and passes behind crossings.
                    let pdx = pred.end_x - pred.start_x;
                    let pdy = pred.end_y - pred.start_y;
                    let plen_sq = pdx * pdx + pdy * pdy;
                    if plen_sq > 0.04 {
                        let ray_scale = (1.4 / pred_horizon).clamp(0.5, 1.5);
                        let rdx = pdx * ray_scale;
                        let rdy = pdy * ray_scale;
                        let rlen_sq = rdx * rdx + rdy * rdy;
                        let u_proj = (((x - px) * rdx + (y - py) * rdy) / rlen_sq).clamp(0.0, 1.0);
                        let qx = px + u_proj * rdx;
                        let qy = py + u_proj * rdy;
                        let d_tube = (fx - qx).hypot(fy - qy).min((rx - qx).hypot(ry - qy));
                        let tube_r = hard_r + 0.14;
                        if d_tube < tube_r {
                            let tpen = (tube_r - d_tube) / tube_r.max(0.20);
                            cost += 28.0 * tpen * tpen * dt;
                        }
                    }
                }
            }

            // 3. 3D ESDF clearance repulsion + physics-derived forward stopping-distance check.
            if clearance < eff_esdf_margin {
                let pen = (eff_esdf_margin - clearance) * inv_margin;
                cost += 6.5 * pen * pen * dt;
                if clearance < crit_margin {
                    let cpen = (crit_margin - clearance) * inv_crit;
                    cost += 22.0 * cpen * cpen * dt;
                }
            }
            let speed = exec_u[0].hypot(exec_u[1]);
            // Early-horizon braking envelope check along heading: slows smoothly before approaching
            // walls/corners so the 50 Hz 3D braking safety gate does not need emergency stops.
            if t < 5 && speed > 0.15 {
                let d_stop = (speed * 0.22 + speed * speed * inv_two_acc).min(1.15);
                let stop_pt = [
                    x + (cyl_off + d_stop) * cy,
                    y + (cyl_off + d_stop) * sy,
                    z + (cyl_off + d_stop) * body_pitch_sin,
                ];
                let d_stop_clear = (esdf.distance_m(stop_pt) as f64) - cyl_rad;
                if d_stop_clear < 0.08 {
                    let bpen = (0.08 - d_stop_clear) / 0.16;
                    cost += 18.0 * bpen * bpen * dt;
                }
            }
            if clearance < prox_dist {
                let v_allow = v_max * (0.48 + 0.52 * (clearance / prox_dist).clamp(0.0, 1.0));
                if speed > v_allow {
                    let excess = speed - v_allow;
                    cost += 6.5 * excess * excess * dt;
                }
            }

            // 4. Path following & heading alignment critics (relax centerline pull while
            //    yielding around moving pedestrians so the robot cleanly gives lane).
            let cross_w = if has_preds { 1.4 } else { 4.2 };
            cost += cross_w * cross_sq * dt;

            let yaw_diff = normalize_angle(tan_yaw - yaw);
            let align_pen = 1.0 - yaw_diff.cos();
            cost += 2.2 * align_pen * dt;

            // Discourage moving forward while strongly misaligned (> ~58 deg).
            if yaw_diff.abs() > 1.02 && vx > 0.05 {
                let excess = yaw_diff.abs() - 1.02;
                cost += 8.0 * excess * vx * dt;
            }

            // 5. Quadruped-native motion cleanliness: penalize unneeded lateral strafe,
            //    twirling, and discrete control jumps (not scaled by dt so Δu^2 keeps proper scale).
            cost += 3.5 * (vy * vy) * dt;
            cost += 0.45 * (wz * wz) * dt;

            let dvx = vx - prev_u[0];
            let dvy = vy - prev_u[1];
            let dwz = wz - prev_u[2];
            let step_w = if t == 0 { 2.8 } else { 0.85 };
            cost += step_w * (1.2 * (dvx * dvx + dvy * dvy) + 1.4 * (dwz * dwz));
            // Penalize yaw sign reversals across steps to prevent wagging.
            if prev_u[2].abs() > 0.10 && wz * prev_u[2] < -0.01 {
                cost += if t == 0 { 0.9 } else { 0.25 };
            }
            prev_u = u;

            // 6. Gentle detour-side commitment tie-breaker around centered obstacles.
            if self.detour_side != 0 && signed_cross.abs() > 0.08 {
                let side_f = self.detour_side as f64;
                if signed_cross * side_f < 0.0 {
                    cost += 0.9 * signed_cross.abs() * dt;
                }
            }
        }

        // Terminal critics: arc progress along 3D path, distance to horizon target & goal, terminal heading.
        let s_remaining = (target_s - last_s).max(0.0);
        let d_target = (target_pt[0] - x).hypot(target_pt[1] - y);
        let d_goal_end = (goal_xyz[0] - x).hypot(goal_xyz[1] - y);

        cost += 9.5 * s_remaining + 6.5 * d_target;
        if d_goal_end < 1.2 {
            cost += 5.0 * d_goal_end;
        }
        // Terminal heading alignment (to path tangent, or goal_yaw when approaching final goal).
        let term_yaw_target = if align_terminal_yaw && d_goal_end < 0.45 {
            goal_yaw.unwrap_or(last_tan_yaw)
        } else {
            last_tan_yaw
        };
        let end_yaw_err = normalize_angle(term_yaw_target - yaw);
        cost += 1.6 * (1.0 - end_yaw_err.cos());

        // Penalize regressive rollouts that end farther back along the path than they started.
        if last_s < start_s - 0.05 {
            cost += 15.0 * (start_s - last_s);
        }

        // Slight reward for escaping initial static inflation halo cleanly.
        let escaped_margin = in_start_margin && departed_to_free;
        if escaped_margin {
            cost -= 1.2;
        }

        let _ = w_max;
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
            raw.vx.clamp(0.0, v_max)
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
        let mut yaw = start_yaw;
        let mut hint = 0usize;
        out.push(start_pos);
        for &u in u_star {
            let mid_yaw = yaw + 0.5 * u[2] * HORIZON_DT_S;
            let (ms, mc) = mid_yaw.sin_cos();
            x += (u[0] * mc - u[1] * ms) * HORIZON_DT_S;
            y += (u[0] * ms + u[1] * mc) * HORIZON_DT_S;
            yaw = normalize_angle(yaw + u[2] * HORIZON_DT_S);
            let (_, _, _, _, z_ref, _, next_hint) = self.project_local(x, y, hint);
            hint = next_hint;
            z += (z_ref - z).clamp(-0.10, 0.10);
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
            v[0].clamp(0.0, v_max),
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
}
