//! Pure-Rust SCAN local B-spline planner & closed-loop trajectory controller.
//!
//! Directly calls `lingtu_nav_core::{bspline, bspline_opt, plan_manage}` without
//! FFI or unsafe code. Preserves the documented SCAN contract:
//! - Planning & 20 Hz active-spline checks query static/measured 3D occupancy
//!   (never dynamic predictions, which belong to final safety/braking).
//! - Continuous replans hand off from the executing spline's forward state when
//!   tracking error stays within one control-point spacing.

use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Instant;

use lingtu_map_core_rs::terrain_semantics::{CombinedTerrainSemantics, TerrainCostParams};
use lingtu_nav_core::bspline::{
    derivative_control_points, evaluate_de_boor_3d, heading_direction_3d,
    parameterize_to_bspline_3d, set_spline_boundary_3d,
};
use lingtu_nav_core::bspline_opt::{
    init_control_points, opt_reason_cstr, solve_rebound_with_semantics, AStarBackend, OptWorkspace,
    LT_SCAN_OPT_REASON_ACCEPTED,
};
use lingtu_nav_core::control::LtNavTwist;
use lingtu_nav_core::dyn_astar::{DynAStar, LT_SCAN_ASTAR_SUCCESS};
use lingtu_nav_core::plan_manage::{
    apply_reference_seed, check_deadend_retreat, rebound_poly_seed, retime_trajectory,
    search_pool_size, ClosedLoopControllerCore, LtScanControllerParams, LtScanControllerState,
    LtScanReboundPolySeedInput, LtScanRetimeInput, LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY,
    LT_SCAN_RETIME_STAGE_RETIMED_COLLISION,
};
use lingtu_nav_core::scan_grid::{
    LtScanClearanceDeparture, ScanBspline3d, ScanGridView, LT_SCAN_TRAJ_HIT_CLEAR,
};

use crate::navd::{normalize_angle, NavdConfig, ScanGridSnapshot};

const DEGREE: usize = 3;
const COLLISION_CHECK_PERIOD_S: f64 = 0.05; // 20 Hz upstream SCAN schedule
const REPLAN_COOLDOWN_S: f64 = 0.25;
const PLANNING_HORIZON_M: f64 = 3.5;
const CTRL_PT_DIST_M: f64 = 0.20;
const REPLAN_DISTANCE_M: f64 = 1.0;
const CLEARANCE_M: f64 = 0.20;
const HEADING_PREVIEW_S: f64 = 0.80;
const MAX_JERK_MPS3: f64 = 4.0;
const SETTLE_SPEED_MPS: f64 = 0.10;
const RETRY_BUDGET_MS: u128 = 150;
pub const EMERGENCY_COLLISION_TIME_S: f64 = 1.0;

#[derive(Clone, Copy)]
pub struct ScanHandoffState {
    pub start_pt: [f64; 3],
    pub start_vel: [f64; 3],
    pub start_acc: [f64; 3],
    pub preserve: bool,
    pub from_spline: bool,
}

pub struct PlannedSpline {
    pub pos_controls: Vec<f64>,
    pub pos_cols: usize,
    pub pos_knots: Vec<f64>,
    pub vel_controls: Vec<f64>,
    pub vel_cols: usize,
    pub vel_knots: Vec<f64>,
    pub interval_s: f64,
    pub duration_s: f64,
    pub local_path: Vec<[f64; 3]>,
    pub local_target: [f64; 3],
    pub is_final_segment: bool,
    pub goal_yaw: Option<f64>,
    pub align_terminal_yaw: bool,
    pub acceptance_radius_m: f64,
    pub height_tolerance_m: f64,
    pub total_length_m: f64,
    pub from_spline: bool,
    pub submit_s: f64,
}

pub enum ScanWorkerOutcome {
    Ready(PlannedSpline),
    TooShort,
    Blocked(&'static str),
}

pub struct ScanPlanRequest {
    pub job_id: u64,
    pub goal_epoch: u64,
    pub collision_hit: Option<f64>,
    pub replan_failures: u64,
    pub handoff: ScanHandoffState,
    pub pos: [f64; 3],
    pub yaw: f64,
    pub measured_body_vel: LtNavTwist,
    pub reference_path: Vec<[f64; 3]>,
    pub goal_xyz: [f64; 3],
    pub goal_yaw: Option<f64>,
    pub align_terminal_yaw: bool,
    pub acceptance_radius_m: f64,
    pub height_tolerance_m: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub submit_s: f64,
    pub grid_snapshot: ScanGridSnapshot,
    pub terrain_semantics: Option<(Arc<CombinedTerrainSemantics>, TerrainCostParams, f64)>,
}

pub enum ScanPlanJob {
    Plan(Box<ScanPlanRequest>),
    Shutdown,
}

pub struct ScanPlanReply {
    pub job_id: u64,
    pub goal_epoch: u64,
    pub collision_hit: Option<f64>,
    pub outcome: ScanWorkerOutcome,
}

pub struct ScanPlanWorker {
    tx: Sender<ScanPlanJob>,
    rx: Receiver<ScanPlanReply>,
    join: Option<JoinHandle<()>>,
}

impl ScanPlanWorker {
    pub fn spawn(voxel_resolution_m: f64) -> Self {
        let (job_tx, job_rx) = mpsc::channel::<ScanPlanJob>();
        let (rep_tx, rep_rx) = mpsc::channel::<ScanPlanReply>();
        let pool_size = search_pool_size(voxel_resolution_m.clamp(0.04, 0.20));
        let join = thread::spawn(move || {
            let mut opt_ws = OptWorkspace::new();
            let mut dyn_astar = DynAStar::new();
            dyn_astar.init_pool(pool_size);
            while let Ok(job) = job_rx.recv() {
                match job {
                    ScanPlanJob::Plan(req) => {
                        let grid = req.grid_snapshot.build_grid();
                        let view = grid.view(req.grid_snapshot.bitmaps());
                        let sem_ref = req
                            .terrain_semantics
                            .as_ref()
                            .map(|(s, p, w)| (s.as_ref(), p, *w));
                        let outcome = match plan_scan_spline_core(
                            &mut opt_ws,
                            &mut dyn_astar,
                            req.replan_failures,
                            req.handoff,
                            req.pos,
                            req.yaw,
                            req.measured_body_vel,
                            &req.reference_path,
                            req.goal_xyz,
                            req.goal_yaw,
                            req.align_terminal_yaw,
                            req.acceptance_radius_m,
                            req.height_tolerance_m,
                            req.max_vel,
                            req.max_acc,
                            req.submit_s,
                            &view,
                            sem_ref,
                        ) {
                            Ok(Some(planned)) => ScanWorkerOutcome::Ready(planned),
                            Ok(None) => ScanWorkerOutcome::TooShort,
                            Err(reason) => ScanWorkerOutcome::Blocked(reason),
                        };
                        let _ = rep_tx.send(ScanPlanReply {
                            job_id: req.job_id,
                            goal_epoch: req.goal_epoch,
                            collision_hit: req.collision_hit,
                            outcome,
                        });
                    }
                    ScanPlanJob::Shutdown => break,
                }
            }
        });
        Self {
            tx: job_tx,
            rx: rep_rx,
            join: Some(join),
        }
    }

    pub fn submit(&self, req: ScanPlanRequest) -> bool {
        self.tx.send(ScanPlanJob::Plan(Box::new(req))).is_ok()
    }

    pub fn try_recv(&self) -> Option<ScanPlanReply> {
        self.rx.try_recv().ok()
    }
}

impl Drop for ScanPlanWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(ScanPlanJob::Shutdown);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

pub enum ScanPlanOutcome {
    Ready { local_path: Vec<[f64; 3]> },
    TooShort,
    Blocked(&'static str),
}

pub enum ScanStepOutcome {
    Command {
        twist: LtNavTwist,
        progress: f32,
        execution_frozen: bool,
        yaw_error_rad: f64,
        needs_replan: bool,
    },
    Reached,
    NoSpline,
}

pub struct ScanLocalPlanner {
    opt_ws: OptWorkspace,
    controller: ClosedLoopControllerCore,
    pos_controls: Vec<f64>,
    pos_cols: usize,
    pos_knots: Vec<f64>,
    vel_controls: Vec<f64>,
    vel_cols: usize,
    vel_knots: Vec<f64>,
    interval_s: f64,
    duration_s: f64,
    trajectory_id: i64,
    last_replan_s: f64,
    last_collision_check_s: f64,
    last_exec_time_s: f64,
    start_pos: [f64; 3],
    local_target: [f64; 3],
    is_final_segment: bool,
    goal_yaw: Option<f64>,
    align_terminal_yaw: bool,
    acceptance_radius_m: f64,
    height_tolerance_m: f64,
    yaw_tolerance_rad: f64,
    total_length_m: f64,
    last_yaw_error_rad: f64,
    execution_frozen: bool,
    last_finished: bool,
    splines_planned: u64,
    replan_failures: u64,
}

impl Default for ScanLocalPlanner {
    fn default() -> Self {
        Self::new()
    }
}

impl ScanLocalPlanner {
    pub fn new() -> Self {
        Self {
            opt_ws: OptWorkspace::new(),
            controller: ClosedLoopControllerCore::default(),
            pos_controls: Vec::new(),
            pos_cols: 0,
            pos_knots: Vec::new(),
            vel_controls: Vec::new(),
            vel_cols: 0,
            vel_knots: Vec::new(),
            interval_s: 0.0,
            duration_s: 0.0,
            trajectory_id: 0,
            last_replan_s: -10.0,
            last_collision_check_s: -10.0,
            last_exec_time_s: 0.0,
            start_pos: [0.0; 3],
            local_target: [0.0; 3],
            is_final_segment: false,
            goal_yaw: None,
            align_terminal_yaw: false,
            acceptance_radius_m: 0.25,
            height_tolerance_m: 0.75,
            yaw_tolerance_rad: 0.15,
            total_length_m: 0.0,
            last_yaw_error_rad: 0.0,
            execution_frozen: false,
            last_finished: false,
            splines_planned: 0,
            replan_failures: 0,
        }
    }

    pub fn reset(&mut self) {
        self.controller.reset();
        self.pos_controls.clear();
        self.pos_cols = 0;
        self.pos_knots.clear();
        self.vel_controls.clear();
        self.vel_cols = 0;
        self.vel_knots.clear();
        self.interval_s = 0.0;
        self.duration_s = 0.0;
        self.last_exec_time_s = 0.0;
        self.start_pos = [0.0; 3];
        self.is_final_segment = false;
        self.goal_yaw = None;
        self.align_terminal_yaw = false;
        self.last_yaw_error_rad = 0.0;
        self.execution_frozen = false;
        self.last_finished = false;
        self.replan_failures = 0;
    }

    #[inline]
    pub fn has_trajectory(&self) -> bool {
        self.controller.has_trajectory() && self.pos_cols > DEGREE && self.duration_s > 0.0
    }

    #[inline]
    pub fn splines_planned(&self) -> u64 {
        self.splines_planned
    }

    #[inline]
    pub fn replan_failures(&self) -> u64 {
        self.replan_failures
    }

    #[inline]
    pub fn last_yaw_error_rad(&self) -> f64 {
        self.last_yaw_error_rad
    }

    #[inline]
    pub fn execution_frozen(&self) -> bool {
        self.execution_frozen
    }

    #[inline]
    pub fn is_finished(&self) -> bool {
        self.last_finished
    }

    #[inline]
    pub fn can_replan(&self, now_s: f64) -> bool {
        now_s - self.last_replan_s >= REPLAN_COOLDOWN_S
    }

    #[inline]
    pub fn mark_replan_submitted(&mut self, now_s: f64) {
        self.last_replan_s = now_s;
    }

    #[inline]
    pub fn record_replan_failure(&mut self) {
        self.replan_failures += 1;
    }

    pub fn prepare_handoff_state(
        &self,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        max_vel: f64,
    ) -> ScanHandoffState {
        let (start_pt, start_vel, start_acc, preserve, from_spline) =
            self.compute_handoff_state(pos, yaw, measured_body_vel, max_vel);
        ScanHandoffState {
            start_pt,
            start_vel,
            start_acc,
            preserve,
            from_spline,
        }
    }

    pub fn install_spline(
        &mut self,
        planned: PlannedSpline,
        now_s: f64,
    ) -> Result<Vec<[f64; 3]>, &'static str> {
        let start_s = if planned.from_spline {
            planned.submit_s.max(now_s - 0.25)
        } else {
            now_s
        };
        self.trajectory_id += 1;
        if !self.controller.set_trajectory(
            &planned.pos_controls,
            planned.pos_cols,
            &planned.pos_knots,
            DEGREE as i32,
            self.trajectory_id,
            start_s,
            now_s,
        ) {
            return Err("controller_reject");
        }
        self.start_pos = planned.local_path.first().copied().unwrap_or([0.0; 3]);
        self.pos_controls = planned.pos_controls;
        self.pos_cols = planned.pos_cols;
        self.pos_knots = planned.pos_knots;
        self.vel_controls = planned.vel_controls;
        self.vel_cols = planned.vel_cols;
        self.vel_knots = planned.vel_knots;
        self.interval_s = planned.interval_s;
        self.duration_s = planned.duration_s;
        self.last_exec_time_s = (now_s - start_s).clamp(0.0, planned.duration_s);
        self.last_replan_s = now_s;
        self.last_collision_check_s = now_s;
        self.local_target = planned.local_target;
        self.is_final_segment = planned.is_final_segment;
        self.goal_yaw = planned.goal_yaw;
        self.align_terminal_yaw = planned.align_terminal_yaw;
        self.acceptance_radius_m = planned.acceptance_radius_m;
        self.height_tolerance_m = planned.height_tolerance_m;
        self.total_length_m = planned.total_length_m;
        self.last_finished = false;
        self.replan_failures = 0;
        self.splines_planned += 1;
        Ok(planned.local_path)
    }

    /// Optimize and install a dynamically feasible 3D cubic B-spline over the live
    /// static/measured `ScanGridView` (never dynamic predictions).
    #[allow(clippy::too_many_arguments)]
    pub fn plan_segment(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        max_vel: f64,
        max_acc: f64,
        now_s: f64,
        grid: &ScanGridView<'_>,
        astar: &mut DynAStar,
    ) -> ScanPlanOutcome {
        self.plan_segment_with_semantics(
            pos,
            yaw,
            measured_body_vel,
            reference_path,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acceptance_radius_m,
            height_tolerance_m,
            max_vel,
            max_acc,
            now_s,
            grid,
            astar,
            None,
        )
    }

    /// Optimize and install a 3D cubic B-spline with optional terrain semantics soft costs.
    #[allow(clippy::too_many_arguments)]
    pub fn plan_segment_with_semantics(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        reference_path: &[[f64; 3]],
        goal_xyz: [f64; 3],
        goal_yaw: Option<f64>,
        align_terminal_yaw: bool,
        acceptance_radius_m: f64,
        height_tolerance_m: f64,
        max_vel: f64,
        max_acc: f64,
        now_s: f64,
        grid: &ScanGridView<'_>,
        astar: &mut DynAStar,
        terrain_semantics: Option<(&CombinedTerrainSemantics, &TerrainCostParams, f64)>,
    ) -> ScanPlanOutcome {
        self.mark_replan_submitted(now_s);
        let max_vel_c = max_vel.clamp(0.15, 2.5);
        let handoff = self.prepare_handoff_state(pos, yaw, measured_body_vel, max_vel_c);
        match plan_scan_spline_core(
            &mut self.opt_ws,
            astar,
            self.replan_failures,
            handoff,
            pos,
            yaw,
            measured_body_vel,
            reference_path,
            goal_xyz,
            goal_yaw,
            align_terminal_yaw,
            acceptance_radius_m,
            height_tolerance_m,
            max_vel,
            max_acc,
            now_s,
            grid,
            terrain_semantics,
        ) {
            Ok(Some(planned)) => match self.install_spline(planned, now_s) {
                Ok(local_path) => ScanPlanOutcome::Ready { local_path },
                Err(reason) => {
                    self.record_replan_failure();
                    ScanPlanOutcome::Blocked(reason)
                }
            },
            Ok(None) => ScanPlanOutcome::TooShort,
            Err(reason) => {
                self.record_replan_failure();
                ScanPlanOutcome::Blocked(reason)
            }
        }
    }

    /// 20 Hz future-collision check along the executing spline (static/measured voxels only).
    pub fn check_active_collision(
        &mut self,
        grid: &ScanGridView<'_>,
        pos: [f64; 3],
        now_s: f64,
    ) -> Option<f64> {
        if !self.has_trajectory() {
            return None;
        }
        if now_s - self.last_collision_check_s < COLLISION_CHECK_PERIOD_S {
            return None;
        }
        self.last_collision_check_s = now_s;
        let pos_traj = ScanBspline3d {
            controls: &self.pos_controls,
            cols: self.pos_cols,
            degree: DEGREE,
            last_knot: self.pos_cols + DEGREE,
            knots: &self.pos_knots,
            uniform_knots: true,
            uniform_step: self.interval_s,
        };
        let vel_traj = ScanBspline3d {
            controls: &self.vel_controls,
            cols: self.vel_cols,
            degree: DEGREE - 1,
            last_knot: self.vel_cols + DEGREE - 1,
            knots: &self.vel_knots,
            uniform_knots: true,
            uniform_step: self.interval_s,
        };
        let start_t = self.last_exec_time_s.clamp(0.0, self.duration_s);
        let two_thirds = start_t + (self.duration_s - start_t) * (2.0 / 3.0);
        let start_pos = pos_traj.eval_t(start_t);
        let start_dist = ((start_pos[0] - pos[0]).powi(2)
            + (start_pos[1] - pos[1]).powi(2)
            + (start_pos[2] - pos[2]).powi(2))
        .sqrt();
        let mut departure = LtScanClearanceDeparture {
            can_start: u8::from(start_dist <= CTRL_PT_DIST_M),
            ..Default::default()
        };
        if departure.can_start != 0 {
            let dir = heading_direction_3d(
                &self.pos_controls,
                self.pos_cols,
                DEGREE,
                self.pos_cols + DEGREE,
                &self.pos_knots,
                true,
                self.interval_s,
                &self.vel_controls,
                self.vel_cols,
                DEGREE - 1,
                self.vel_cols + DEGREE - 1,
                &self.vel_knots,
                true,
                self.interval_s,
                start_t,
                HEADING_PREVIEW_S,
            );
            if dir[0] * dir[0] + dir[1] * dir[1] > 0.0 {
                departure.preview_yaw = dir[1].atan2(dir[0]);
                departure.has_preview_yaw = 1;
            }
        }
        let res = grid.check_bspline_trajectory(
            pos_traj,
            vel_traj,
            start_t,
            self.duration_s,
            0.02,
            two_thirds,
            true,
            false,
            0.0,
            Some(&mut departure),
        );
        (res.hit_kind != LT_SCAN_TRAJ_HIT_CLEAR).then(|| (res.hit_time_s - start_t).max(0.0))
    }

    /// Step the SCAN `ClosedLoopControllerCore` for one control tick.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        goal_xyz: [f64; 3],
        now_s: f64,
        cfg: &NavdConfig,
        speed_limit: Option<f64>,
    ) -> ScanStepOutcome {
        if !self.has_trajectory() {
            return ScanStepOutcome::NoSpline;
        }

        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();
        let wmax = cfg.max_yaw_rate_rad_s;

        // Point-goal arrival precedes spline clock (matches UPSTREAM.md 2026-11-09).
        if d_goal_xy <= self.acceptance_radius_m && d_goal_z <= self.height_tolerance_m {
            if self.align_terminal_yaw {
                if let Some(target_yaw) = self.goal_yaw {
                    let err = normalize_angle(target_yaw - yaw);
                    self.last_yaw_error_rad = err;
                    if err.abs() > self.yaw_tolerance_rad {
                        self.execution_frozen = true;
                        self.last_finished = false;
                        let floor = 0.25_f64.min(wmax);
                        let mag = (1.8 * err.abs()).clamp(floor, wmax);
                        return ScanStepOutcome::Command {
                            twist: LtNavTwist {
                                vx: 0.0,
                                vy: 0.0,
                                wz: mag.copysign(err),
                            },
                            progress: 0.99,
                            execution_frozen: true,
                            yaw_error_rad: err,
                            needs_replan: false,
                        };
                    }
                }
            }
            self.execution_frozen = false;
            self.last_finished = false;
            self.last_yaw_error_rad = 0.0;
            return ScanStepOutcome::Reached;
        }

        let vmax = speed_limit
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.min(cfg.max_speed_mps))
            .unwrap_or(cfg.max_speed_mps);

        let params = LtScanControllerParams {
            time_forward: HEADING_PREVIEW_S,
            heading_error_threshold: cfg.heading_align_enter_rad.min(0.80),
            position_gain: 0.8,
            yaw_gain: 1.5,
            max_linear_speed: vmax,
            max_vx: vmax,
            max_vy: vmax,
            max_yaw_rate: wmax,
            finish_distance: self.acceptance_radius_m.min(0.15),
        };
        let state = LtScanControllerState {
            position: pos,
            yaw,
            now_s,
            desired_heading: 0.0,
            desired_yaw_rate: 0.0,
            has_desired_heading: 0,
            has_desired_yaw_rate: 0,
        };
        let out = self.controller.step(&state, &params);
        self.last_exec_time_s = out.execution_time_s;
        self.last_yaw_error_rad = out.yaw_error;
        self.execution_frozen = out.execution_frozen != 0;
        self.last_finished = out.finished != 0;

        let remaining_s = (self.duration_s - out.execution_time_s).max(0.0);
        let traveled_xy = (pos[0] - self.start_pos[0]).hypot(pos[1] - self.start_pos[1]);
        let needs_replan = (!self.is_final_segment
            && (remaining_s < 1.0 || traveled_xy >= REPLAN_DISTANCE_M))
            || (out.finished != 0 && d_goal_xy > self.acceptance_radius_m)
            || (out.position_error_m > CTRL_PT_DIST_M);

        let progress = if self.total_length_m > 1e-3 {
            (1.0 - d_goal_xy / self.total_length_m).clamp(0.0, 0.99) as f32
        } else {
            0.0
        };

        ScanStepOutcome::Command {
            twist: LtNavTwist {
                vx: out.vx,
                vy: out.vy,
                wz: out.wz,
            },
            progress,
            execution_frozen: self.execution_frozen,
            yaw_error_rad: out.yaw_error,
            needs_replan,
        }
    }

    fn measured_handoff_state(
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        max_vel: f64,
    ) -> ([f64; 3], [f64; 3], [f64; 3], bool) {
        // Measured fallback: settle < 0.1 m/s sway to zero (matches UPSTREAM.md).
        let c = yaw.cos();
        let s = yaw.sin();
        let wx = c * measured_body_vel.vx - s * measured_body_vel.vy;
        let wy = s * measured_body_vel.vx + c * measured_body_vel.vy;
        let spd = wx.hypot(wy);
        if !spd.is_finite() || spd < SETTLE_SPEED_MPS {
            (pos, [0.0; 3], [0.0; 3], false)
        } else {
            let cap = max_vel * 0.98;
            let scale = (cap / spd).min(1.0);
            (pos, [wx * scale, wy * scale, 0.0], [0.0; 3], true)
        }
    }

    fn compute_handoff_state(
        &self,
        pos: [f64; 3],
        yaw: f64,
        measured_body_vel: LtNavTwist,
        max_vel: f64,
    ) -> ([f64; 3], [f64; 3], [f64; 3], bool, bool) {
        if self.has_trajectory() {
            let t = self.last_exec_time_s.clamp(0.0, self.duration_s);
            let u_pos = t + self.pos_knots[DEGREE];
            let sp_pos = evaluate_de_boor_3d(
                &self.pos_controls,
                self.pos_cols,
                DEGREE,
                self.pos_cols + DEGREE,
                &self.pos_knots,
                true,
                self.interval_s,
                u_pos,
            );
            let err_xy = (sp_pos[0] - pos[0]).hypot(sp_pos[1] - pos[1]);
            if err_xy <= CTRL_PT_DIST_M {
                let u_vel = t + self.vel_knots[DEGREE - 1];
                let mut sp_vel = evaluate_de_boor_3d(
                    &self.vel_controls,
                    self.vel_cols,
                    DEGREE - 1,
                    self.vel_cols + DEGREE - 1,
                    &self.vel_knots,
                    true,
                    self.interval_s,
                    u_vel,
                );
                let cap = max_vel * 0.98;
                let v_norm = (sp_vel[0] * sp_vel[0] + sp_vel[1] * sp_vel[1] + sp_vel[2] * sp_vel[2])
                    .sqrt();
                if v_norm > cap && v_norm > 1e-6 {
                    let s = cap / v_norm;
                    sp_vel = [sp_vel[0] * s, sp_vel[1] * s, sp_vel[2] * s];
                }
                return (sp_pos, sp_vel, [0.0; 3], true, true);
            }
        }
        let (mp, mv, ma, pres) = Self::measured_handoff_state(pos, yaw, measured_body_vel, max_vel);
        (mp, mv, ma, pres, false)
    }
}

const SEM_HAZARD_COST_THRESH: f64 = 6.5;
const SEM_FOOTPRINT_OFFSETS: [[f64; 2]; 5] =
    [[0.0, 0.0], [0.22, 0.0], [-0.22, 0.0], [0.0, 0.22], [0.0, -0.22]];
const SEM_FOOTPRINT_WEIGHTS: [f64; 5] = [0.40, 0.15, 0.15, 0.15, 0.15];

#[inline]
fn footprint_cost_multiplier(
    sem: &CombinedTerrainSemantics,
    params: &TerrainCostParams,
    p: [f64; 3],
) -> f64 {
    let mut worst = 1.0_f64;
    for &[ox, oy] in &SEM_FOOTPRINT_OFFSETS {
        let c = sem.cost_multiplier_at_body([p[0] + ox, p[1] + oy, p[2]], params);
        if c > worst {
            worst = c;
        }
    }
    worst
}

#[inline]
fn footprint_bspline_penalty_and_grad(
    sem: &CombinedTerrainSemantics,
    params: &TerrainCostParams,
    p: [f64; 3],
) -> (f64, [f64; 2]) {
    let mut total_pen = 0.0_f64;
    let mut total_gx = 0.0_f64;
    let mut total_gy = 0.0_f64;
    for (idx, &[ox, oy]) in SEM_FOOTPRINT_OFFSETS.iter().enumerate() {
        let w = SEM_FOOTPRINT_WEIGHTS[idx];
        let (pen, grad) = sem.bspline_penalty_and_grad([p[0] + ox, p[1] + oy, p[2]], params);
        total_pen += w * pen;
        total_gx += w * grad[0];
        total_gy += w * grad[1];
    }
    (total_pen, [total_gx, total_gy])
}

#[allow(clippy::too_many_arguments)]
fn adjust_target_for_semantics(
    pos: [f64; 3],
    reference_path: &[[f64; 3]],
    target: [f64; 3],
    target_dir: [f64; 2],
    is_final: bool,
    grid: &ScanGridView<'_>,
    sem: &CombinedTerrainSemantics,
    params: &TerrainCostParams,
) -> ([f64; 3], [f64; 2], bool) {
    if is_final
        || reference_path.len() < 2
        || footprint_cost_multiplier(sem, params, target) <= SEM_HAZARD_COST_THRESH
    {
        return (target, target_dir, is_final);
    }

    let mut best_seg = 0usize;
    let mut proj = reference_path[0];
    let mut best_d_sq = (proj[0] - pos[0]).powi(2) + (proj[1] - pos[1]).powi(2);
    for (i, w) in reference_path.windows(2).enumerate() {
        let abx = w[1][0] - w[0][0];
        let aby = w[1][1] - w[0][1];
        let len_sq = abx * abx + aby * aby;
        let t = if len_sq > 1e-12 {
            (((pos[0] - w[0][0]) * abx + (pos[1] - w[0][1]) * aby) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cand = [
            w[0][0] + t * abx,
            w[0][1] + t * aby,
            w[0][2] + t * (w[1][2] - w[0][2]),
        ];
        let d_sq = (cand[0] - pos[0]).powi(2) + (cand[1] - pos[1]).powi(2);
        if d_sq < best_d_sq {
            best_d_sq = d_sq;
            best_seg = i;
            proj = cand;
        }
    }

    let mut base_s = (target[0] - proj[0]).hypot(target[1] - proj[1]);
    let mut best_s = base_s;
    let mut best_match_d = f64::INFINITY;
    for step in 1..=28 {
        let s = (step as f64) * 0.25;
        let (pt, _, _) = sample_polyline_at(reference_path, best_seg, proj, s);
        let d = (pt[0] - target[0]).hypot(pt[1] - target[1]);
        if d < best_match_d {
            best_match_d = d;
            best_s = s;
        }
    }
    if best_match_d < 0.35 {
        base_s = best_s;
    }

    for step in 1..=12 {
        let s = base_s + (step as f64) * 0.25;
        let (cand, cand_dir, cand_final) = sample_polyline_at(reference_path, best_seg, proj, s);
        let d_pos = (cand[0] - pos[0]).hypot(cand[1] - pos[1]);
        if d_pos > 6.5 {
            break;
        }
        if grid.pose_clear(cand, cand_dir[1].atan2(cand_dir[0]))
            && footprint_cost_multiplier(sem, params, cand) <= SEM_HAZARD_COST_THRESH
        {
            return (cand, cand_dir, cand_final);
        }
    }
    let perp = [-target_dir[1], target_dir[0]];
    let tgt_yaw = target_dir[1].atan2(target_dir[0]);
    for off in [-0.8_f64, 0.8, -1.4, 1.4, -2.0, 2.0] {
        let cand = [target[0] + off * perp[0], target[1] + off * perp[1], target[2]];
        if (cand[0] - pos[0]).hypot(cand[1] - pos[1]) >= 0.45
            && grid.pose_clear(cand, tgt_yaw)
            && footprint_cost_multiplier(sem, params, cand) <= SEM_HAZARD_COST_THRESH
        {
            return (cand, target_dir, is_final);
        }
    }
    let mut cand_s = base_s - 0.25;
    while cand_s >= 0.45 {
        let (cand, cand_dir, _) = sample_polyline_at(reference_path, best_seg, proj, cand_s);
        let fwd = (cand[0] - pos[0]) * target_dir[0] + (cand[1] - pos[1]) * target_dir[1];
        if fwd >= 0.45
            && (cand[0] - pos[0]).hypot(cand[1] - pos[1]) >= 0.45
            && grid.pose_clear(cand, cand_dir[1].atan2(cand_dir[0]))
            && footprint_cost_multiplier(sem, params, cand) <= SEM_HAZARD_COST_THRESH
        {
            return (cand, cand_dir, false);
        }
        cand_s -= 0.25;
    }
    (target, target_dir, is_final)
}

#[allow(clippy::too_many_arguments)]
fn plan_scan_spline_core(
    opt_ws: &mut OptWorkspace,
    astar: &mut DynAStar,
    replan_failures: u64,
    handoff: ScanHandoffState,
    pos: [f64; 3],
    yaw: f64,
    measured_body_vel: LtNavTwist,
    reference_path: &[[f64; 3]],
    goal_xyz: [f64; 3],
    goal_yaw: Option<f64>,
    align_terminal_yaw: bool,
    acceptance_radius_m: f64,
    height_tolerance_m: f64,
    max_vel: f64,
    max_acc: f64,
    submit_s: f64,
    grid: &ScanGridView<'_>,
    terrain_semantics: Option<(&CombinedTerrainSemantics, &TerrainCostParams, f64)>,
) -> Result<Option<PlannedSpline>, &'static str> {
    let plan_started = Instant::now();
    let max_vel = max_vel.clamp(0.15, 2.5);
    let max_acc = max_acc.clamp(0.25, 4.0);

    let (mut target_pt, mut target_dir, mut is_final, truncated_at_obstacle, ref_total_len) =
        select_local_target(pos, reference_path, goal_xyz, grid);
    if !truncated_at_obstacle {
        if let Some((sem, params, _)) = terrain_semantics {
            if !sem.is_empty() {
                (target_pt, target_dir, is_final) = adjust_target_for_semantics(
                    pos,
                    reference_path,
                    target_pt,
                    target_dir,
                    is_final,
                    grid,
                    sem,
                    params,
                );
            }
        }
    }
    let dist_xy = (target_pt[0] - pos[0]).hypot(target_pt[1] - pos[1]);
    if !dist_xy.is_finite() || dist_xy < 0.30 {
        return Ok(None);
    }

    let dist_to_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
    let brake_dist = (max_vel * max_vel) / (2.0 * max_acc);
    let target_vel = if is_final || truncated_at_obstacle || dist_to_goal_xy < brake_dist {
        [0.0; 3]
    } else {
        let cruise = (0.5 * max_vel).min(0.6);
        [cruise * target_dir[0], cruise * target_dir[1], 0.0]
    };

    let sq3 = |v: [f64; 3]| v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    let calc_preserve = |hp: bool, sv: [f64; 3], sa: [f64; 3], tv: [f64; 3]| -> bool {
        hp || dist_xy <= CTRL_PT_DIST_M
            || sq3(sv).sqrt() > max_vel
            || (sq3(sv) == 0.0 && sq3(sa) == 0.0 && sq3(tv) == 0.0)
    };
    let preserve_boundary =
        calc_preserve(handoff.preserve, handoff.start_vel, handoff.start_acc, target_vel);

    let mut from_spline_used = handoff.from_spline;
    let mut solved = solve_and_retime(
        opt_ws,
        handoff.start_pt,
        handoff.start_vel,
        handoff.start_acc,
        target_pt,
        target_vel,
        preserve_boundary,
        false,
        0.5,
        0,
        max_vel,
        max_acc,
        yaw,
        reference_path,
        grid,
        astar,
        terrain_semantics,
    );

    if matches!(solved, Err("retime_dynamic"))
        && sq3(target_vel) > 0.0
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        let p_zero = calc_preserve(
            handoff.preserve,
            handoff.start_vel,
            handoff.start_acc,
            [0.0; 3],
        );
        solved = solve_and_retime(
            opt_ws,
            handoff.start_pt,
            handoff.start_vel,
            handoff.start_acc,
            target_pt,
            [0.0; 3],
            p_zero,
            false,
            0.5,
            0,
            max_vel,
            max_acc,
            yaw,
            reference_path,
            grid,
            astar,
            terrain_semantics,
        );
    }

    let meas = if solved.is_err() {
        Some(ScanLocalPlanner::measured_handoff_state(
            pos,
            yaw,
            measured_body_vel,
            max_vel,
        ))
    } else {
        None
    };

    if solved.is_err()
        && handoff.from_spline
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        if let Some((mp, mv, ma, mp_pres)) = meas {
            let p_meas = calc_preserve(mp_pres, mv, ma, [0.0; 3]);
            solved = solve_and_retime(
                opt_ws,
                mp,
                mv,
                ma,
                target_pt,
                [0.0; 3],
                p_meas,
                false,
                0.5,
                0,
                max_vel,
                max_acc,
                yaw,
                reference_path,
                grid,
                astar,
                terrain_semantics,
            );
            if solved.is_ok() {
                from_spline_used = false;
            }
        }
    }

    if matches!(solved, Err(r) if r != "reference_deadend_retreat")
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        if let Some((mp, mv, _, mp_pres)) = meas {
            let p_pert = calc_preserve(mp_pres, mv, [0.0; 3], [0.0; 3]);
            let rand_h = if replan_failures % 2 == 0 { 0.0 } else { 1.0 };
            solved = solve_and_retime(
                opt_ws,
                mp,
                mv,
                [0.0; 3],
                target_pt,
                [0.0; 3],
                p_pert,
                true,
                rand_h,
                1,
                max_vel,
                max_acc,
                yaw,
                reference_path,
                grid,
                astar,
                terrain_semantics,
            );
            if solved.is_ok() {
                from_spline_used = false;
            }
        }
    }

    let (pos_controls, pos_cols, interval_s, pos_knots) = solved?;
    let vel_cols = pos_cols - 1;
    let mut vel_controls = vec![0.0_f64; 3 * vel_cols];
    derivative_control_points(
        &pos_controls,
        3,
        pos_cols,
        DEGREE,
        &pos_knots,
        &mut vel_controls,
    );
    let vel_knots = pos_knots[1..(pos_knots.len() - 1)].to_vec();
    let duration_s = pos_knots[pos_cols] - pos_knots[DEGREE];
    if !duration_s.is_finite() || duration_s <= 1e-4 {
        return Err("degenerate_spline");
    }
    let local_path = sample_spline_path(&pos_controls, pos_cols, &pos_knots, interval_s);
    let goal_yaw_f = goal_yaw.filter(|y| y.is_finite());

    Ok(Some(PlannedSpline {
        pos_controls,
        pos_cols,
        pos_knots,
        vel_controls,
        vel_cols,
        vel_knots,
        interval_s,
        duration_s,
        local_path,
        local_target: target_pt,
        is_final_segment: is_final,
        goal_yaw: goal_yaw_f,
        align_terminal_yaw: align_terminal_yaw && goal_yaw_f.is_some(),
        acceptance_radius_m: acceptance_radius_m.max(0.05),
        height_tolerance_m: height_tolerance_m.max(0.2),
        total_length_m: ref_total_len.max(dist_xy),
        from_spline: from_spline_used,
        submit_s,
    }))
}

#[allow(clippy::too_many_arguments)]
fn solve_and_retime(
    opt_ws: &mut OptWorkspace,
    start_pt: [f64; 3],
    start_vel: [f64; 3],
    start_acc: [f64; 3],
    target_pt: [f64; 3],
    target_vel: [f64; 3],
    preserve_boundary: bool,
    random_poly: bool,
    rand_h: f64,
    continuous_failures: i32,
    max_vel: f64,
    max_acc: f64,
    yaw: f64,
    reference_path: &[[f64; 3]],
    grid: &ScanGridView<'_>,
    astar: &mut DynAStar,
    terrain_semantics: Option<(&CombinedTerrainSemantics, &TerrainCostParams, f64)>,
) -> Result<(Vec<f64>, usize, f64, Vec<f64>), &'static str> {
    let poly_in = LtScanReboundPolySeedInput {
        start_pt,
        start_vel,
        start_acc,
        target_pt,
        target_vel,
        max_vel,
        max_acc,
        max_jerk: MAX_JERK_MPS3,
        ctrl_pt_dist: CTRL_PT_DIST_M,
        initial_ts: (CTRL_PT_DIST_M / max_vel * 1.2).clamp(0.15, 1.0),
        rand_h,
        rand_v: 0.5,
        continuous_failures_count: continuous_failures,
        preserve_boundary: u8::from(preserve_boundary),
        random_poly_traj: u8::from(random_poly),
    };
    let (mut seed_pts, mut derivs, mut ts) = rebound_poly_seed(&poly_in);
    if preserve_boundary {
        derivs[0] = start_vel;
        derivs[1] = target_vel;
        derivs[2] = start_acc;
        derivs[3] = [0.0; 3];
    }

    // Preserve curved global routes via SCAN reference-bend seeding.
    if reference_path.len() >= 2 {
        let ref_out = apply_reference_seed(
            &seed_pts,
            ts,
            Some(reference_path),
            true,
            reference_path,
            start_pt,
            start_vel,
            target_pt,
            CTRL_PT_DIST_M,
            Some(grid),
            random_poly,
            0.0,
        );
        if ref_out.applied && ref_out.points.len() >= 4 {
            seed_pts = ref_out.points;
            ts = ref_out.interval;
        }
    }

    // Break straight-line L-BFGS symmetry over flat semantic hazards via cost-scaled DynAStar.
    if let Some((sem, params, _)) = terrain_semantics {
        if !sem.is_empty()
            && seed_pts
                .iter()
                .any(|&p| footprint_cost_multiplier(sem, params, p) > SEM_HAZARD_COST_THRESH)
        {
            let astar_step = 0.15_f64.max(grid.effective_resolution());
            let cost_scale = |p: [f64; 3]| footprint_cost_multiplier(sem, params, p);
            let rc = astar.search_with_grid_and_cost(
                astar_step,
                start_pt,
                target_pt,
                *grid,
                None,
                Some(&cost_scale),
            );
            if rc == LT_SCAN_ASTAR_SUCCESS && astar.path().len() >= 2 {
                let sem_path = astar.path().to_vec();
                let sem_out = apply_reference_seed(
                    &seed_pts,
                    ts,
                    Some(&sem_path),
                    true,
                    &sem_path,
                    start_pt,
                    start_vel,
                    target_pt,
                    CTRL_PT_DIST_M,
                    Some(grid),
                    false,
                    0.0,
                );
                if sem_out.applied && sem_out.points.len() >= 4 {
                    seed_pts = sem_out.points;
                    ts = sem_out.interval;
                }
            }
        }
    }

    if seed_pts.len() <= DEGREE {
        return Err("seed_too_short");
    }

    let cols = seed_pts.len() + 2;
    let mut controls = vec![0.0_f64; 3 * cols];
    if !parameterize_to_bspline_3d(ts, &seed_pts, &derivs, &mut controls) {
        return Err("parameterize_failed");
    }
    if preserve_boundary {
        set_spline_boundary_3d(&mut controls, cols, ts, start_pt, target_pt, &derivs);
    }

    init_control_points(
        &controls,
        &controls,
        cols,
        DEGREE,
        true,
        &[],
        &[],
        grid,
        AStarBackend::Direct(astar),
        opt_ws,
    );
    let pair_offsets = opt_ws.init_pair_offsets().to_vec();
    let base_dirs = opt_ws.init_base_dirs().to_vec();

    let sem_pen_fn = |p: [f64; 3]| -> (f64, [f64; 2]) {
        match terrain_semantics {
            Some((sem, params, _)) => footprint_bspline_penalty_and_grad(sem, params, p),
            None => (0.0, [0.0, 0.0]),
        }
    };
    let sem_arg: Option<(&dyn Fn([f64; 3]) -> (f64, [f64; 2]), f64)> =
        match terrain_semantics {
            Some((sem, _, w)) if !sem.is_empty() && w > 0.0 => Some((&sem_pen_fn, w)),
            _ => None,
        };
    let solve_out = solve_rebound_with_semantics(
        &mut controls,
        cols,
        DEGREE,
        ts,
        CLEARANCE_M,
        max_vel,
        max_acc,
        1.0,
        1.0,
        0.1,
        HEADING_PREVIEW_S,
        &pair_offsets,
        &base_dirs,
        grid,
        AStarBackend::Direct(astar),
        sem_arg,
        opt_ws,
    );
    if solve_out.reason_code != LT_SCAN_OPT_REASON_ACCEPTED {
        return Err(cstr_label(opt_reason_cstr(solve_out.reason_code)));
    }

    let knots_pre = build_uniform_cubic_knots(cols, ts);
    let retime_in = LtScanRetimeInput {
        start_pt,
        target_pt,
        start_end_derivs: [
            derivs[0][0],
            derivs[0][1],
            derivs[0][2],
            derivs[1][0],
            derivs[1][1],
            derivs[1][2],
            derivs[2][0],
            derivs[2][1],
            derivs[2][2],
            derivs[3][0],
            derivs[3][1],
            derivs[3][2],
        ],
        max_vel,
        max_acc,
        vel_tolerance: 1.0,
        acc_tolerance: 1.0,
        feasibility_tolerance: 0.5,
        max_body_vx: max_vel,
        max_body_vy: max_vel,
        body_yaw: yaw,
        has_body_yaw: 0,
        preserve_boundary: u8::from(preserve_boundary),
        opt_order: DEGREE as i32,
        opt_max_vel: max_vel,
        opt_max_acc: max_acc,
        opt_lambda1: 1.0,
        opt_lambda3: 0.1,
        opt_lambda4: 1.0,
        opt_heading_preview_time_s: HEADING_PREVIEW_S,
        grid_handle: std::ptr::null(),
    };
    let (final_controls, retime_out) = retime_trajectory(
        &retime_in,
        &controls,
        cols,
        &knots_pre,
        ts,
        Some(grid),
        opt_ws,
    );
    if retime_out.success == 0
        || retime_out.out_cols <= DEGREE
        || !retime_out.out_interval.is_finite()
        || retime_out.out_interval <= 0.0
    {
        let reason = match retime_out.stage_code {
            LT_SCAN_RETIME_STAGE_RETIMED_COLLISION => "retime_collision",
            LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY => "retime_dynamic",
            _ => "retime_failed",
        };
        return Err(reason);
    }

    let final_cols = retime_out.out_cols;
    let final_ts = retime_out.out_interval;
    let final_knots = build_uniform_cubic_knots(final_cols, final_ts);
    let last_knot = final_cols + DEGREE;

    if reference_path.len() >= 2
        && check_deadend_retreat(
            &final_controls,
            final_cols,
            DEGREE,
            last_knot,
            &final_knots,
            true,
            final_ts,
            start_pt,
            target_pt,
            reference_path,
        )
    {
        return Err("reference_deadend_retreat");
    }

    Ok((final_controls, final_cols, final_ts, final_knots))
}

fn build_uniform_cubic_knots(cols: usize, interval: f64) -> Vec<f64> {
    let n = cols + DEGREE + 1;
    let mut knots = Vec::with_capacity(n);
    for i in 0..n {
        knots.push(((i as isize) - (DEGREE as isize)) as f64 * interval);
    }
    knots
}

fn sample_spline_path(
    controls: &[f64],
    cols: usize,
    knots: &[f64],
    interval: f64,
) -> Vec<[f64; 3]> {
    let last_knot = cols + DEGREE;
    let t0 = knots[DEGREE];
    let t1 = knots[cols];
    let duration = (t1 - t0).max(0.0);
    let steps = ((duration / 0.12).ceil() as usize).clamp(4, 128);
    let mut pts = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let u = t0 + duration * (i as f64 / steps as f64);
        pts.push(evaluate_de_boor_3d(
            controls,
            cols,
            DEGREE,
            last_knot,
            knots,
            true,
            interval,
            u,
        ));
    }
    pts
}

fn unit_xy_dir(a: [f64; 3], b: [f64; 3]) -> [f64; 2] {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = dx.hypot(dy);
    if len > 1e-9 {
        [dx / len, dy / len]
    } else {
        [1.0, 0.0]
    }
}

fn sample_polyline_at(
    path: &[[f64; 3]],
    start_seg: usize,
    start_pt: [f64; 3],
    dist_m: f64,
) -> ([f64; 3], [f64; 2], bool) {
    let mut prev = start_pt;
    let mut rem = dist_m.max(0.0);
    let mut last_dir = if start_seg + 1 < path.len() {
        unit_xy_dir(path[start_seg], path[start_seg + 1])
    } else {
        [1.0, 0.0]
    };
    for idx in (start_seg + 1)..path.len() {
        let p = path[idx];
        let seg = (p[0] - prev[0]).hypot(p[1] - prev[1]);
        if seg > 1e-9 {
            last_dir = [(p[0] - prev[0]) / seg, (p[1] - prev[1]) / seg];
        }
        if seg > 1e-9 && rem <= seg + 1e-9 {
            if idx + 1 >= path.len() && rem >= seg - 1e-6 {
                return (p, last_dir, true);
            }
            let frac = (rem / seg).clamp(0.0, 1.0);
            return (
                [
                    prev[0] + frac * (p[0] - prev[0]),
                    prev[1] + frac * (p[1] - prev[1]),
                    prev[2] + frac * (p[2] - prev[2]),
                ],
                last_dir,
                false,
            );
        }
        rem -= seg;
        prev = p;
    }
    (*path.last().unwrap_or(&start_pt), last_dir, true)
}

fn select_local_target(
    pos: [f64; 3],
    reference_path: &[[f64; 3]],
    goal_xyz: [f64; 3],
    grid: &ScanGridView<'_>,
) -> ([f64; 3], [f64; 2], bool, bool, f64) {
    if reference_path.len() < 2 {
        let d = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let dir = unit_xy_dir(pos, goal_xyz);
        if d <= PLANNING_HORIZON_M {
            return (goal_xyz, dir, true, false, d);
        }
        let frac = PLANNING_HORIZON_M / d;
        return (
            [
                pos[0] + frac * (goal_xyz[0] - pos[0]),
                pos[1] + frac * (goal_xyz[1] - pos[1]),
                pos[2] + frac * (goal_xyz[2] - pos[2]),
            ],
            dir,
            false,
            false,
            d,
        );
    }

    let mut total_len = 0.0;
    for w in reference_path.windows(2) {
        total_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
    }

    // Project pos in XY onto the closest segment so sparse polylines interpolate smoothly.
    let mut best_seg = 0usize;
    let mut proj = reference_path[0];
    let mut best_d_sq = (proj[0] - pos[0]).powi(2) + (proj[1] - pos[1]).powi(2);
    for (i, w) in reference_path.windows(2).enumerate() {
        let abx = w[1][0] - w[0][0];
        let aby = w[1][1] - w[0][1];
        let len_sq = abx * abx + aby * aby;
        let t = if len_sq > 1e-12 {
            (((pos[0] - w[0][0]) * abx + (pos[1] - w[0][1]) * aby) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let cand = [
            w[0][0] + t * abx,
            w[0][1] + t * aby,
            w[0][2] + t * (w[1][2] - w[0][2]),
        ];
        let d_sq = (cand[0] - pos[0]).powi(2) + (cand[1] - pos[1]).powi(2);
        if d_sq < best_d_sq {
            best_d_sq = d_sq;
            best_seg = i;
            proj = cand;
        }
    }

    let mut remaining_len = (reference_path[best_seg + 1][0] - proj[0])
        .hypot(reference_path[best_seg + 1][1] - proj[1]);
    for w in reference_path[best_seg + 1..].windows(2) {
        remaining_len += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
    }

    let mut target_s = remaining_len.min(PLANNING_HORIZON_M);
    let (mut target, mut target_dir, mut is_final) =
        sample_polyline_at(reference_path, best_seg, proj, target_s);
    while (target[0] - pos[0]).hypot(target[1] - pos[1]) > PLANNING_HORIZON_M && target_s > 0.40 {
        target_s = (target_s - 0.25).max(0.40);
        let sampled = sample_polyline_at(reference_path, best_seg, proj, target_s);
        target = sampled.0;
        target_dir = sampled.1;
        is_final = false;
        if (target[0] - pos[0]).hypot(target[1] - pos[1]) <= PLANNING_HORIZON_M || target_s <= 0.40
        {
            break;
        }
    }

    // Retreat smoothly along the polyline if the chosen horizon point sits inside an inflated obstacle.
    let mut truncated = false;
    if !grid.pose_clear(target, target_dir[1].atan2(target_dir[0])) {
        truncated = true;
        let mut cand_s = target_s - 0.25;
        while cand_s >= 0.40 {
            let (cand, cand_dir, _) = sample_polyline_at(reference_path, best_seg, proj, cand_s);
            if grid.pose_clear(cand, cand_dir[1].atan2(cand_dir[0])) {
                target = cand;
                target_dir = cand_dir;
                is_final = false;
                break;
            }
            cand_s -= 0.25;
        }
    }
    (target, target_dir, is_final, truncated, total_len)
}

fn cstr_label(bytes: &'static [u8]) -> &'static str {
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..len]).unwrap_or("unknown")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geofence::GeofenceStore;
    use crate::navd::{
        build_final_eval_input, NavdConfig, ObstacleScene3D, PathTracker, TrackOutcome,
    };
    use lingtu_zenoh_bus::generated::{enums, messages as msg};

    fn make_cloud(points: &[[f32; 3]], stamp_s: f64) -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(points.len() * 12);
        for p in points {
            data.extend_from_slice(&p[0].to_le_bytes());
            data.extend_from_slice(&p[1].to_le_bytes());
            data.extend_from_slice(&p[2].to_le_bytes());
        }
        let sec = stamp_s.floor() as i32;
        let nanosec = ((stamp_s - stamp_s.floor()) * 1e9).round() as u32;
        msg::PointCloud2 {
            header: msg::Header {
                stamp: msg::Time { sec, nanosec },
                frame_id: "map".into(),
            },
            height: 1,
            width: points.len() as u32,
            fields: vec![
                msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 12,
            row_step: (points.len() * 12) as u32,
            data,
            is_dense: true,
        }
    }

    // Verifies SCAN L-BFGS B-spline rebound curves smoothly around a 3D pillar and
    // ClosedLoopController produces bounded forward tracking commands.
    #[test]
    fn scan_bspline_rebounds_around_pillar_and_tracks() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = ScanLocalPlanner::new();

        // Inject a narrow 3D pillar directly at (1.5, 0.0) blocking the straight chord to (3.5, 0.0).
        let mut pts = Vec::new();
        for ix in -1..=1 {
            for iy in -1..=1 {
                for iz in 2..=6 {
                    pts.push([
                        1.5 + (ix as f32) * 0.08,
                        (iy as f32) * 0.08,
                        (iz as f32) * 0.10,
                    ]);
                }
            }
        }
        let cloud = make_cloud(&pts, 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);

        let ref_path = vec![[0.0, 0.0, 0.0], [1.5, 0.0, 0.0], [3.5, 0.0, 0.0]];
        let outcome = scene.plan_scan_spline(
            &mut planner,
            [0.0, 0.0, 0.0],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [3.5, 0.0, 0.0],
            Some(0.0),
            false,
            0.25,
            0.75,
            0.8,
            1.2,
            1.0,
            &geofence,
        );
        let local_path = match outcome {
            ScanPlanOutcome::Ready { local_path } => local_path,
            ScanPlanOutcome::TooShort => panic!("expected B-spline, got TooShort"),
            ScanPlanOutcome::Blocked(r) => panic!("expected B-spline rebound, got Blocked({r})"),
        };
        assert!(local_path.len() >= 5);
        // Curve must bend laterally away from the pillar at y = 0.
        let max_lateral = local_path.iter().map(|p| p[1].abs()).fold(0.0_f64, f64::max);
        assert!(
            max_lateral > 0.25,
            "B-spline should curve laterally around pillar, max_lateral={max_lateral:.3}"
        );
        assert!(planner.has_trajectory());

        // Step ClosedLoopController over a short closed-loop rollout and verify smooth
        // detour alignment + bounded forward acceleration along the rebounded B-spline.
        let mut sim_pos = [0.0_f64, 0.0, 0.0];
        let mut sim_yaw = 0.0_f64;
        let mut peak_vx = 0.0_f64;
        let mut peak_wz = 0.0_f64;
        for step_idx in 1..=20 {
            let now_s = 1.0 + (step_idx as f64) * 0.1;
            match planner.step(sim_pos, sim_yaw, [3.5, 0.0, 0.0], now_s, &cfg, None) {
                ScanStepOutcome::Command { twist, .. } => {
                    assert!(
                        twist.vx.hypot(twist.vy) <= cfg.max_speed_mps + 1e-6,
                        "speed exceeded limit: {:?}",
                        twist
                    );
                    peak_vx = peak_vx.max(twist.vx);
                    peak_wz = peak_wz.max(twist.wz.abs());
                    let c = sim_yaw.cos();
                    let s = sim_yaw.sin();
                    sim_pos[0] += (c * twist.vx - s * twist.vy) * 0.1;
                    sim_pos[1] += (s * twist.vx + c * twist.vy) * 0.1;
                    sim_yaw += twist.wz * 0.1;
                }
                ScanStepOutcome::Reached => break,
                ScanStepOutcome::NoSpline => panic!("unexpected NoSpline during rollout"),
            }
        }
        assert!(
            peak_wz > 0.1,
            "expected steering turn around pillar, peak_wz={peak_wz:.3}"
        );
        assert!(
            peak_vx > 0.15,
            "expected forward acceleration along B-spline, peak_vx={peak_vx:.3}"
        );
    }

    // Verifies MotionLayer confirms a moving 3D obstacle, feeds predicted volumes into
    // final safety evaluation, and triggers safety braking ahead of an oncoming obstacle.
    #[test]
    fn motion_layer_predicts_moving_obstacle_for_safety_braking() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.10;
        cfg.live_obstacle_inflation_radius_m = 0.20;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let origin = [0.0, 0.0, 0.35];

        // 1. Prime free-space rays along x = 1.0..2.5 so MotionLayer knows the corridor was empty.
        let mut far_wall = Vec::new();
        for iy in -4..=4 {
            for iz in 2..=6 {
                far_wall.push([3.5_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
            }
        }
        for (idx, t) in [0.1, 0.2, 0.3, 0.4].iter().enumerate() {
            let cloud = make_cloud(&far_wall, *t);
            scene.ingest_cloud(origin, &cloud, *t, 0.1 * (idx as f64 + 1.0));
        }

        // 2. Move a pedestrian-sized 3D cluster toward the robot from x=2.2 -> 1.4 at -1.0 m/s.
        let cluster_pts = |cx: f32| -> Vec<[f32; 3]> {
            let mut pts = Vec::new();
            for ix in 0..=1 {
                for iy in -1..=1 {
                    for iz in 2..=6 {
                        pts.push([
                            cx + (ix as f32) * 0.08,
                            (iy as f32) * 0.10,
                            (iz as f32) * 0.10,
                        ]);
                    }
                }
            }
            pts
        };
        for (i, cx) in [2.2_f32, 2.0, 1.8, 1.6, 1.4].iter().enumerate() {
            let t = 1.0 + (i as f64) * 0.2;
            let cloud = make_cloud(&cluster_pts(*cx), t);
            scene.ingest_cloud(origin, &cloud, t, t);
        }
        assert!(
            scene.dynamic_cluster_count() >= 1,
            "MotionLayer should confirm moving cluster"
        );
        assert!(
            scene.predicted_volume_count() >= 1,
            "MotionLayer should emit predicted volumes for oncoming obstacle"
        );

        // 3. Evaluate final safety with forward command -> oncoming prediction reduces or stops speed.
        let raw_cmd = LtNavTwist { vx: 0.8, vy: 0.0, wz: 0.0 };
        let eval_in = build_final_eval_input(
            &cfg,
            enums::NavigationControlMode::AUTONOMY,
            true,
            false,
            false,
            false,
            raw_cmd,
            LtNavTwist::default(),
            true,
            Some(([0.0, 0.0, 0.0], 0.0)),
            None,
            false,
        );
        let decision = scene.evaluate_safety(&eval_in, &geofence, true, 1.85);
        assert!(
            decision.stopped != 0 || decision.cmd.vx < raw_cmd.vx,
            "oncoming dynamic prediction should brake or stop forward command, got {:?}",
            decision
        );
    }

    #[test]
    fn sparse_reference_interpolates_horizon() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = ScanLocalPlanner::new();
        let ref_path = vec![[0.0, 0.0, 0.45], [15.0, 0.0, 0.45]];

        for (i, pos) in [[0.0, 0.0, 0.45], [5.0, 0.0, 0.45]].into_iter().enumerate() {
            let t = (i as f64) + 1.0;
            let floor_pt = [[(pos[0] + 1.0) as f32, 0.0, 0.0]];
            scene.ingest_cloud(pos, &make_cloud(&floor_pt, t), t, t);
            let outcome = scene.plan_scan_spline(
                &mut planner,
                pos,
                0.0,
                LtNavTwist::default(),
                &ref_path,
                [15.0, 0.0, 0.45],
                Some(0.0),
                false,
                0.25,
                0.75,
                0.8,
                1.2,
                t,
                &geofence,
            );
            let local_path = match outcome {
                ScanPlanOutcome::Ready { local_path } => local_path,
                ScanPlanOutcome::TooShort => panic!("expected interpolated spline, got TooShort"),
                ScanPlanOutcome::Blocked(r) => panic!("expected clear horizon spline, got Blocked({r})"),
            };
            let end = local_path.last().copied().unwrap();
            let dist = (end[0] - pos[0]).hypot(end[1] - pos[1]);
            assert!(
                dist <= PLANNING_HORIZON_M + 0.5 && end[0] > pos[0] + 1.0,
                "horizon endpoint {end:?} should interpolate forward from {pos:?}"
            );
        }
    }

    #[test]
    fn blocked_forward_allows_inplace_turn() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut wall = Vec::new();
        for iy in -4..=4 {
            for iz in 3..=7 {
                wall.push([0.55_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
            }
        }
        let cloud = make_cloud(&wall, 1.0);
        scene.ingest_cloud([0.04, 0.0, 0.45], &cloud, 1.0, 1.0);

        let raw_cmd = LtNavTwist { vx: 0.8, vy: 0.0, wz: 0.8 };
        let eval_in = build_final_eval_input(
            &cfg,
            enums::NavigationControlMode::AUTONOMY,
            true,
            false,
            false,
            false,
            raw_cmd,
            LtNavTwist::default(),
            true,
            Some(([0.04, 0.0, 0.45], 0.0)),
            None,
            false,
        );
        let decision = scene.evaluate_safety(&eval_in, &geofence, true, 1.0);
        assert_eq!(decision.cmd.vx, 0.0);
        assert_eq!(decision.cmd.vy, 0.0);
        assert!(
            decision.cmd.wz > 0.1,
            "expected in-place yaw command when forward path is blocked, got {:?}",
            decision
        );
    }

    #[test]
    fn tracker_projects_cursor_forward() {
        let cfg = NavdConfig::default();
        let mut tracker = PathTracker::default();
        tracker.set_path(
            vec![
                [3.0, 4.0, 0.45],
                [24.5, 17.5, 0.45],
                [38.3, 17.5, 0.45],
                [56.0, 32.0, 0.45],
            ],
            0.25,
            0.75,
        );
        assert_eq!(tracker.cursor, 0);
        match tracker.step([34.69, 17.94, 0.45], 0.0, &cfg, None) {
            TrackOutcome::Follow { twist, .. } => {
                assert!(tracker.cursor >= 2, "cursor stayed stale: {}", tracker.cursor);
                assert!(twist.vx > 0.3, "expected forward vx, got {:?}", twist);
                assert!(!tracker.aligning_heading, "unexpected backward turn alignment");
            }
            TrackOutcome::Reached => panic!("expected Follow, got Reached"),
        }
    }

    #[test]
    fn corner_rebound_retimes_cleanly() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let pos = [34.69, 17.94, 0.45];

        let mut pts = vec![[35.5_f32, 17.9, 0.0]];
        for ix in 0..=2 {
            for iy in 0..=20 {
                for iz in 2..=8 {
                    pts.push([
                        37.8 + (ix as f32) * 0.10,
                        18.0 + (iy as f32) * 0.15,
                        (iz as f32) * 0.10,
                    ]);
                }
            }
        }
        scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

        let ref_path = vec![
            [29.5, 17.5, 0.45],
            [38.3, 17.5, 0.45],
            [38.9, 18.1, 0.45],
            [51.7, 30.9, 0.45],
        ];
        for (i, vel) in [
            LtNavTwist::default(),
            LtNavTwist { vx: 0.99, vy: 0.0, wz: 0.0 },
        ]
        .into_iter()
        .enumerate()
        {
            let mut planner = ScanLocalPlanner::new();
            let outcome = scene.plan_scan_spline(
                &mut planner,
                pos,
                0.0,
                vel,
                &ref_path,
                [51.7, 30.9, 0.45],
                Some(0.785),
                false,
                0.25,
                0.75,
                1.0,
                1.0,
                1.0 + (i as f64),
                &geofence,
            );
            match outcome {
                ScanPlanOutcome::Ready { local_path } => assert!(local_path.len() >= 5),
                ScanPlanOutcome::TooShort => panic!("case {i}: unexpected TooShort"),
                ScanPlanOutcome::Blocked(r) => panic!("case {i}: blocked with {r}"),
            }
        }
    }

    #[test]
    fn scan_worker_plans_async_spline() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let pos = [34.69, 17.94, 0.45];
        let mut pts = vec![[35.5_f32, 17.9, 0.0]];
        for ix in 0..=2 {
            for iy in 0..=20 {
                for iz in 2..=8 {
                    pts.push([
                        37.8 + (ix as f32) * 0.10,
                        18.0 + (iy as f32) * 0.15,
                        (iz as f32) * 0.10,
                    ]);
                }
            }
        }
        scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

        let worker = ScanPlanWorker::spawn(0.05);
        let mut planner = ScanLocalPlanner::new();
        let handoff = planner.prepare_handoff_state(pos, 0.0, LtNavTwist::default(), 1.0);
        let grid_snapshot = scene.snapshot_scan_grid(pos, 0.0, &geofence, 1.0);
        assert!(worker.submit(ScanPlanRequest {
            job_id: 1,
            goal_epoch: 1,
            collision_hit: None,
            replan_failures: 0,
            handoff,
            pos,
            yaw: 0.0,
            measured_body_vel: LtNavTwist::default(),
            reference_path: vec![
                [29.5, 17.5, 0.45],
                [38.3, 17.5, 0.45],
                [38.9, 18.1, 0.45],
                [51.7, 30.9, 0.45],
            ],
            goal_xyz: [51.7, 30.9, 0.45],
            goal_yaw: Some(0.785),
            align_terminal_yaw: false,
            acceptance_radius_m: 0.25,
            height_tolerance_m: 0.75,
            max_vel: 1.0,
            max_acc: 1.0,
            submit_s: 1.0,
            grid_snapshot,
            terrain_semantics: None,
        }));

        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        let reply = loop {
            if let Some(r) = worker.try_recv() {
                break r;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "timed out waiting for ScanPlanWorker reply"
            );
            std::thread::sleep(std::time::Duration::from_millis(5));
        };
        let planned = match reply.outcome {
            ScanWorkerOutcome::Ready(p) => p,
            ScanWorkerOutcome::TooShort => panic!("unexpected TooShort"),
            ScanWorkerOutcome::Blocked(r) => panic!("unexpected Blocked({r})"),
        };
        let path = planner.install_spline(planned, 1.02).expect("install spline");
        assert!(planner.has_trajectory());
        assert!(path.len() >= 5);
    }

    #[test]
    fn departure_spline_clears_active_check() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let pos = [24.99, 17.32, 0.45];
        let mut pts = Vec::new();
        for ix in 0..=20 {
            for iy in 0..=1 {
                for iz in 2..=8 {
                    pts.push([
                        25.3 + (ix as f32) * 0.10,
                        16.9 + (iy as f32) * 0.15,
                        (iz as f32) * 0.10,
                    ]);
                }
            }
        }
        scene.ingest_cloud(pos, &make_cloud(&pts, 1.0), 1.0, 1.0);

        let mut planner = ScanLocalPlanner::new();
        let ref_path = vec![
            [21.0, 14.5, 0.45],
            [24.5, 17.5, 0.45],
            [30.0, 17.5, 0.45],
        ];
        match scene.plan_scan_spline(
            &mut planner,
            pos,
            0.45,
            LtNavTwist::default(),
            &ref_path,
            [30.0, 17.5, 0.45],
            Some(0.0),
            false,
            0.25,
            0.75,
            1.0,
            1.0,
            1.0,
            &geofence,
        ) {
            ScanPlanOutcome::Ready { .. } => {}
            ScanPlanOutcome::TooShort => panic!("unexpected TooShort"),
            ScanPlanOutcome::Blocked(r) => panic!("unexpected Blocked({r})"),
        }
        assert_eq!(
            scene.check_scan_spline_collision(&mut planner, pos, 0.45, 1.06, &geofence),
            None
        );
    }

    #[test]
    fn slow_clock_tracks_without_overshoot() {
        let mut cfg = NavdConfig::default();
        cfg.max_speed_mps = 1.0;
        cfg.max_yaw_rate_rad_s = 0.8;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = ScanLocalPlanner::new();
        let mut pos = [0.0, 0.0, 0.45];
        let mut yaw = std::f64::consts::FRAC_PI_2;
        scene.ingest_cloud(pos, &make_cloud(&[[0.0, 0.5, 0.0]], 1.0), 1.0, 1.0);

        let ref_path = vec![[0.0, 0.0, 0.45], [0.0, 1.5, 0.45], [1.5, 1.5, 0.45]];
        match scene.plan_scan_spline(
            &mut planner,
            pos,
            yaw,
            LtNavTwist::default(),
            &ref_path,
            [1.5, 1.5, 0.45],
            Some(0.0),
            false,
            0.25,
            0.75,
            1.0,
            1.0,
            1.0,
            &geofence,
        ) {
            ScanPlanOutcome::Ready { .. } => {}
            ScanPlanOutcome::TooShort => panic!("unexpected TooShort"),
            ScanPlanOutcome::Blocked(r) => panic!("unexpected Blocked({r})"),
        }

        let dt = 0.05;
        for step_idx in 1..=10 {
            let sim_s = 1.0 + (step_idx as f64) * dt;
            match planner.step(pos, yaw, [1.5, 1.5, 0.45], sim_s, &cfg, None) {
                ScanStepOutcome::Command { twist, .. } => {
                    let c = yaw.cos();
                    let s = yaw.sin();
                    pos[0] += (c * twist.vx - s * twist.vy) * dt;
                    pos[1] += (s * twist.vx + c * twist.vy) * dt;
                    yaw = normalize_angle(yaw + twist.wz * dt);
                }
                ScanStepOutcome::Reached | ScanStepOutcome::NoSpline => {
                    panic!("expected Command on north leg at step {step_idx}")
                }
            }
        }
        assert!(
            planner.last_exec_time_s <= 0.55,
            "execution_time_s exceeded sim clock: {}",
            planner.last_exec_time_s
        );
        assert!(
            pos[0].abs() < 0.20,
            "robot cut east prematurely off north leg: {pos:?}"
        );
    }

    // Verifies confirmed moving clusters clear earlier open-sky static ghost voxels while
    // keeping unrelated static walls occupied in LocalObstacleMap.
    #[test]
    fn dynamic_clears_ghost_voxels() {
        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.10;
        cfg.live_obstacle_inflation_radius_m = 0.20;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let origin = [0.0, 0.0, 0.35];

        let static_wall = || -> Vec<[f32; 3]> {
            let mut pts = Vec::new();
            for iy in 6..=12 {
                for iz in 2..=6 {
                    pts.push([3.5_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
                }
            }
            pts
        };

        // Prime free-space rays along y = 0 up to x = 4.0 alongside the side static wall.
        let mut prime_pts = static_wall();
        for iy in -3..=3 {
            for iz in 2..=6 {
                prime_pts.push([4.0_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
            }
        }
        for (idx, t) in [0.1, 0.2, 0.3, 0.4].iter().enumerate() {
            let cloud = make_cloud(&prime_pts, *t);
            scene.ingest_cloud(origin, &cloud, *t, 0.1 * (idx as f64 + 1.0));
        }

        // Move a pedestrian-sized cluster across open space from x = 2.4 to x = 1.2.
        for (i, cx) in [2.4_f32, 2.1, 1.8, 1.5, 1.2].iter().enumerate() {
            let t = 1.0 + (i as f64) * 0.2;
            let mut pts = static_wall();
            for ix in 0..=1 {
                for iy in -1..=1 {
                    for iz in 2..=6 {
                        pts.push([
                            *cx + (ix as f32) * 0.08,
                            (iy as f32) * 0.10,
                            (iz as f32) * 0.10,
                        ]);
                    }
                }
            }
            let cloud = make_cloud(&pts, t);
            scene.ingest_cloud(origin, &cloud, t, t);
        }

        assert!(
            scene.dynamic_cluster_count() >= 1,
            "expected confirmed dynamic cluster"
        );
        assert!(
            scene.predicted_volume_count() >= 1,
            "expected predicted volumes for confirmed cluster"
        );

        let (vacated_clear, current_clear, wall_clear) = scene
            .with_grid_view(origin, 0.0, &geofence, false, |view| {
                let g = view.expect("static grid view");
                (
                    g.pose_clear([1.8, 0.0, 0.45], 0.0),
                    g.pose_clear([1.2, 0.0, 0.45], 0.0),
                    g.pose_clear([3.5, 0.9, 0.45], 0.0),
                )
            });
        assert!(vacated_clear, "vacated trail in static map should be clear");
        assert!(current_clear, "current dynamic actor should be excluded from static map");
        assert!(!wall_clear, "unrelated static wall should remain occupied");
    }

    // Verifies body-pose ingest uses floor elevation (tz - support_height_m) so
    // open-sky clearing rays (z = 0.10..0.48 m) confirm a crossing pedestrian.
    #[test]
    fn body_pose_dynamic_separation() {
        use crate::traversability::RigidTransform;

        let mut cfg = NavdConfig::default();
        cfg.obstacle_voxel_size_m = 0.10;
        cfg.live_obstacle_inflation_radius_m = 0.20;
        cfg.sensor_offset_x_m = 0.40;
        cfg.sensor_offset_y_m = 0.0;
        cfg.sensor_offset_z_m = 0.06;
        cfg.octo_options.support_height_m = 0.45;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);

        let yaw = std::f64::consts::FRAC_PI_2;
        let half = 0.5 * yaw;
        let map_body = RigidTransform {
            tx: 42.0,
            ty: 6.0,
            tz: 0.44,
            qx: 0.0,
            qy: 0.0,
            qz: half.sin(),
            qw: half.cos(),
            stamp_s: 1.0,
        };
        let origin = map_body.transform_point([
            cfg.sensor_offset_x_m,
            cfg.sensor_offset_y_m,
            cfg.sensor_offset_z_m,
        ]);

        let static_bg = || -> Vec<[f32; 3]> {
            let mut pts = Vec::new();
            for iy in 0..=4 {
                for iz in 2..=8 {
                    pts.push([40.0_f32, 7.6 + (iy as f32) * 0.10, (iz as f32) * 0.10]);
                }
            }
            // Open-sky floor hits beyond y = 8.0 keep clearing rays in z = 0.10..0.45 m.
            for ix in 0..=24 {
                let x = 40.2 + (ix as f32) * 0.10;
                for &y in &[8.8_f32, 9.6, 10.6, 12.0, 14.0] {
                    pts.push([x, y, 0.0]);
                }
            }
            pts
        };

        for (idx, t) in [1.2, 1.4, 1.6, 1.8].iter().enumerate() {
            let cloud = make_cloud(&static_bg(), *t);
            scene.ingest_cloud_transformed(
                origin,
                &cloud,
                Some(&map_body),
                None,
                *t,
                1.2 + 0.2 * (idx as f64),
            );
        }

        // Cross pedestrian cluster at y = 8.0 from x = 40.8 to x = 42.0 (0.20 s steps -> 1.0 m/s).
        for (i, cx) in [40.8_f32, 41.0, 41.2, 41.4, 41.6, 41.8, 42.0].iter().enumerate() {
            let t = 2.0 + (i as f64) * 0.2;
            let mut pts = static_bg();
            for ix in -1..=1 {
                for iy in -1..=1 {
                    for iz in 1..=15 {
                        pts.push([
                            *cx + (ix as f32) * 0.08,
                            8.0 + (iy as f32) * 0.08,
                            (iz as f32) * 0.10,
                        ]);
                    }
                }
            }
            let cloud = make_cloud(&pts, t);
            scene.ingest_cloud_transformed(origin, &cloud, Some(&map_body), None, t, t);
        }

        assert!(
            scene.dynamic_cluster_count() >= 1,
            "expected confirmed dynamic pedestrian cluster with body_pose height"
        );
        assert!(
            scene.predicted_volume_count() >= 1,
            "expected predicted volumes for crossing pedestrian"
        );

        let (vacated_clear, current_clear, wall_clear) = scene
            .with_grid_view([42.0, 6.0, 0.44], yaw, &geofence, false, |view| {
                let g = view.expect("static grid view");
                (
                    g.pose_clear([41.4, 8.0, 0.44], yaw),
                    g.pose_clear([42.0, 8.0, 0.44], yaw),
                    g.pose_clear([40.0, 7.8, 0.44], yaw),
                )
            });
        assert!(vacated_clear, "vacated trail in static map should be clear");
        assert!(current_clear, "current pedestrian should be excluded from static map");
        assert!(!wall_clear, "unrelated static wall should remain occupied");
    }

    // Verifies tight under-belly leg/wheel self-hits from a nose-mounted LiDAR
    // are filtered out without suppressing close external obstacles.
    #[test]
    fn chassis_core_filters_self_hit() {
        use crate::traversability::RigidTransform;

        let mut cfg = NavdConfig::default();
        cfg.sensor_offset_x_m = 0.40;
        cfg.sensor_offset_y_m = 0.0;
        cfg.sensor_offset_z_m = 0.06;
        cfg.octo_options.support_height_m = 0.45;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);

        let map_body = RigidTransform {
            tx: 10.51,
            ty: 7.50,
            tz: 0.44,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            stamp_s: 15.0,
        };
        let origin = map_body.transform_point([
            cfg.sensor_offset_x_m,
            cfg.sensor_offset_y_m,
            cfg.sensor_offset_z_m,
        ]);

        let self_hit = map_body.transform_point([0.24, 0.05, -0.28]);
        let ext_hit = map_body.transform_point([0.45, 0.22, 0.0]);
        let cloud = make_cloud(
            &[
                [self_hit[0] as f32, self_hit[1] as f32, self_hit[2] as f32],
                [ext_hit[0] as f32, ext_hit[1] as f32, ext_hit[2] as f32],
            ],
            15.0,
        );
        scene.ingest_cloud_transformed(origin, &cloud, Some(&map_body), None, 15.0, 15.0);

        assert!(
            scene.occupied_cells() >= 1,
            "external obstacle should remain occupied"
        );
        let (pose_ok, ext_ok) = scene
            .with_grid_view([10.51, 7.50, 0.44], 0.0, &geofence, false, |view| {
                let g = view.expect("grid view");
                (
                    g.pose_clear([10.51, 7.50, 0.44], 0.0),
                    g.pose_clear([ext_hit[0], ext_hit[1], 0.44], 0.0),
                )
            });
        assert!(pose_ok, "robot pose should remain clear of under-chassis self-hit");
        assert!(!ext_ok, "external obstacle near robot must still block");
    }

    // Replan failure counter must clear on reset so prior blocked cycles do not trigger immediate resets later.
    #[test]
    fn reset_clears_replan_failures() {
        let mut planner = ScanLocalPlanner::new();
        planner.record_replan_failure();
        planner.record_replan_failure();
        assert_eq!(planner.replan_failures(), 2);
        planner.reset();
        assert_eq!(planner.replan_failures(), 0);
    }

    #[test]
    fn plan_scan_spline_detours_flat_semantic_zone() {
        use lingtu_map_core_rs::terrain_semantics::{
            TerrainSample, TerrainSemanticsGrid,
        };

        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let pos = [0.0, 0.0, 0.35];
        scene.ensure_initialized(pos);
        let snap = scene.snapshot_scan_grid(pos, 0.0, &geofence, 1.0);
        let grid = snap.build_grid();
        let view = grid.view(snap.bitmaps());

        let ref_path = vec![[0.0, 0.0, 0.35], [5.0, 0.0, 0.35]];
        let handoff = ScanLocalPlanner::new().prepare_handoff_state(
            pos,
            0.0,
            LtNavTwist::default(),
            1.0,
        );

        let empty_sem = CombinedTerrainSemantics::default();
        let params = TerrainCostParams::default();
        let mut astar_empty = DynAStar::new();
        astar_empty.init_pool(search_pool_size(0.15));
        let mut ws_empty = OptWorkspace::new();
        let out_empty = plan_scan_spline_core(
            &mut ws_empty,
            &mut astar_empty,
            0,
            handoff,
            pos,
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [5.0, 0.0, 0.35],
            Some(0.0),
            false,
            0.25,
            0.75,
            1.0,
            1.0,
            1.0,
            &view,
            Some((&empty_sem, &params, 1.5)),
        )
        .expect("empty semantics plan")
        .expect("non-empty spline");
        let max_y_empty = out_empty
            .local_path
            .iter()
            .map(|p| p[1].abs())
            .fold(0.0_f64, f64::max);
        assert!(max_y_empty < 0.05, "empty semantics stays straight: {max_y_empty}");

        // Inject flat puddle across (1.4..=3.2, -0.5..=0.5) at ground z=0.0.
        let mut sem_grid = TerrainSemanticsGrid::new(0.15, 0.35, 100_000);
        let mut samples = Vec::new();
        for ix in 9..=21 {
            for iy in -3..=3 {
                samples.push(TerrainSample {
                    x: (ix as f32 + 0.5) * 0.15,
                    y: (iy as f32 + 0.5) * 0.15,
                    z: 0.0,
                    risk: 245,
                    steppable: 15,
                    preferred: 10,
                    weight: 220,
                });
            }
        }
        sem_grid.ingest_samples(&samples);
        let sem = CombinedTerrainSemantics {
            static_grid: None,
            live_grid: Some(Arc::new(sem_grid)),
        };

        let mut astar_sem = DynAStar::new();
        astar_sem.init_pool(search_pool_size(0.15));
        let mut ws_sem = OptWorkspace::new();
        let out_sem = plan_scan_spline_core(
            &mut ws_sem,
            &mut astar_sem,
            0,
            handoff,
            pos,
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [5.0, 0.0, 0.35],
            Some(0.0),
            false,
            0.25,
            0.75,
            1.0,
            1.0,
            1.0,
            &view,
            Some((&sem, &params, 1.5)),
        )
        .expect("semantic plan")
        .expect("non-empty semantic spline");
        let max_y_sem = out_sem
            .local_path
            .iter()
            .map(|p| p[1].abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_y_sem > 0.45,
            "live semantics must detour around flat puddle: max_y_sem={max_y_sem}"
        );
    }

    #[test]
    fn plan_scan_spline_does_not_hard_detour_soft_grass_cost() {
        use lingtu_map_core_rs::terrain_semantics::{
            TerrainSample, TerrainSemanticsGrid,
        };

        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let pos = [0.0, 0.0, 0.35];
        scene.ensure_initialized(pos);
        let snap = scene.snapshot_scan_grid(pos, 0.0, &geofence, 1.0);
        let grid = snap.build_grid();
        let view = grid.view(snap.bitmaps());
        let ref_path = vec![[0.0, 0.0, 0.35], [5.0, 0.0, 0.35]];
        let handoff = ScanLocalPlanner::new().prepare_handoff_state(
            pos,
            0.0,
            LtNavTwist::default(),
            1.0,
        );
        let params = TerrainCostParams::default();

        // Walkable non-preferred grass (cost ~ 4.29 <= 6.5) should not trigger hard DynAStar jump.
        let mut sem_grid = TerrainSemanticsGrid::new(0.15, 0.35, 100_000);
        let mut samples = Vec::new();
        for ix in 6..=26 {
            for iy in -4..=4 {
                samples.push(TerrainSample {
                    x: (ix as f32 + 0.5) * 0.15,
                    y: (iy as f32 + 0.5) * 0.15,
                    z: 0.0,
                    risk: 55,
                    steppable: 255,
                    preferred: 0,
                    weight: 220,
                });
            }
        }
        sem_grid.ingest_samples(&samples);
        let sem = CombinedTerrainSemantics {
            static_grid: None,
            live_grid: Some(Arc::new(sem_grid)),
        };

        let mut astar = DynAStar::new();
        astar.init_pool(search_pool_size(0.15));
        let mut ws = OptWorkspace::new();
        let out = plan_scan_spline_core(
            &mut ws,
            &mut astar,
            0,
            handoff,
            pos,
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [5.0, 0.0, 0.35],
            Some(0.0),
            false,
            0.25,
            0.75,
            1.0,
            1.0,
            1.0,
            &view,
            Some((&sem, &params, 1.5)),
        )
        .expect("soft grass plan")
        .expect("non-empty soft grass spline");
        let max_y = out
            .local_path
            .iter()
            .map(|p| p[1].abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_y < 0.25,
            "soft walkable grass must not trigger hard DynAStar jump: max_y={max_y}"
        );
    }
}

