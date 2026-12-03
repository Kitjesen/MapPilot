//! Pure-Rust SCAN local B-spline planner & closed-loop trajectory controller.
//!
//! Directly calls `lingtu_nav_core::{bspline, bspline_opt, plan_manage}` without
//! FFI or unsafe code. Preserves the documented SCAN contract:
//! - Planning & 20 Hz active-spline checks query static/measured 3D occupancy
//!   (never dynamic predictions, which belong to final safety/braking).
//! - Continuous replans hand off from the executing spline's forward state when
//!   tracking error stays within one control-point spacing.

use std::sync::mpsc::{self, Receiver, Sender};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use lingtu_nav_core::bspline::{
    derivative_control_points, evaluate_de_boor_3d, heading_direction_3d,
    parameterize_to_bspline_3d, set_spline_boundary_3d,
};
use lingtu_nav_core::bspline_opt::{
    init_control_points, opt_reason_cstr, solve_rebound, AStarBackend, OptWorkspace,
    LT_SCAN_OPT_REASON_ACCEPTED,
};
use lingtu_nav_core::control::LtNavTwist;
use lingtu_nav_core::dyn_astar::DynAStar;
use lingtu_nav_core::plan_manage::{
    apply_reference_seed, check_deadend_retreat, rebound_poly_seed, retime_trajectory,
    search_pool_size, LtScanReboundPolySeedInput, LtScanRetimeInput,
    LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY, LT_SCAN_RETIME_STAGE_RETIMED_COLLISION,
};
use lingtu_nav_core::scan_grid::{
    LtScanClearanceDeparture, ScanBspline3d, ScanGridView, LT_SCAN_TRAJ_HIT_CLEAR,
};

use crate::navd::{normalize_angle, NavdConfig, ScanGridSnapshot};

const DEGREE: usize = 3;
const COLLISION_CHECK_PERIOD_S: f64 = 0.05; // 20 Hz upstream SCAN schedule
const REPLAN_COOLDOWN_S: f64 = 0.25;
const NORMAL_REPLAN_COOLDOWN_S: f64 = 0.60;
const PLANNING_HORIZON_M: f64 = 4.0;
const HORIZON_GOAL_SNAP_M: f64 = 0.85;
const CTRL_PT_DIST_M: f64 = 0.20;
const REPLAN_DISTANCE_M: f64 = 2.0;
const TRACKING_REPLAN_ERROR_M: f64 = 0.30;
const CLEARANCE_M: f64 = 0.12;
const HEADING_PREVIEW_S: f64 = 0.80;
const MAX_JERK_MPS3: f64 = 4.0;
const SETTLE_SPEED_MPS: f64 = 0.10;
const RETRY_BUDGET_MS: u128 = 150;
pub const EMERGENCY_COLLISION_TIME_S: f64 = 1.0;
const FAR_COLLISION_CONFIRM_TICKS: u8 = 2;
const LATERAL_JITTER_DEADBAND_MPS: f64 = 0.035;
const YAW_JITTER_DEADBAND_RAD_S: f64 = 0.04;

#[derive(Clone, Copy)]
pub struct ActiveDepartureWindow {
    pub origin: [f64; 3],
    pub min_clearance_m: f64,
    pub max_distance_m: f64,
}

#[derive(Clone, Copy, Default)]
struct ScanCommandShaper {
    last_cmd: LtNavTwist,
    last_time_s: Option<f64>,
}

impl ScanCommandShaper {
    fn reset(&mut self) {
        self.last_cmd = LtNavTwist::default();
        self.last_time_s = None;
    }

    #[inline]
    fn last_speed(&self) -> f64 {
        self.last_cmd.vx.hypot(self.last_cmd.vy)
    }

    #[inline]
    fn slew_axis(prev: f64, target: f64, accel: f64, decel: f64, dt: f64) -> f64 {
        let same_dir = prev.abs() <= 1e-6
            || target.abs() <= 1e-6
            || prev.is_sign_negative() == target.is_sign_negative();
        let rate = if same_dir && target.abs() > prev.abs() {
            accel
        } else {
            decel
        };
        let step = rate * dt;
        prev + (target - prev).clamp(-step, step)
    }

    #[allow(clippy::too_many_arguments)]
    fn shape(
        &mut self,
        raw: LtNavTwist,
        execution_frozen: bool,
        now_s: f64,
        cfg: &NavdConfig,
        max_speed_mps: f64,
        max_yaw_rate_rad_s: f64,
        min_speed_mps: f64,
    ) -> LtNavTwist {
        let default_dt = (1.0 / cfg.tick_hz.max(10.0)).clamp(0.01, 0.10);
        let dt = match self.last_time_s {
            Some(prev) if now_s > prev && (now_s - prev) <= 0.25 => {
                (now_s - prev).clamp(0.005, 0.20)
            }
            _ => {
                self.last_cmd = LtNavTwist::default();
                default_dt
            }
        };
        self.last_time_s = Some(now_s);

        let yaw_accel = cfg.max_yaw_accel_rad_s2.clamp(2.0, 6.0);
        let yaw_decel = (1.5 * yaw_accel).clamp(3.0, 9.0);
        let max_yaw = max_yaw_rate_rad_s.max(0.0);

        // Alignment freeze drops translation immediately (zero obstacle coasting)
        // while rate-limiting yaw transitions against 1-tick head-whip spikes.
        if execution_frozen {
            let wz = Self::slew_axis(self.last_cmd.wz, raw.wz, yaw_accel, yaw_decel, dt)
                .clamp(-max_yaw, max_yaw);
            let out = LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz,
            };
            self.last_cmd = out;
            return out;
        }

        let target_vx = raw.vx;
        let target_vy = if target_vx > 0.15
            && raw.vy.abs() < LATERAL_JITTER_DEADBAND_MPS
            && self.last_cmd.vy.abs() < 2.0 * LATERAL_JITTER_DEADBAND_MPS
        {
            0.0
        } else {
            raw.vy
        };
        let target_wz = if raw.wz.abs() < YAW_JITTER_DEADBAND_RAD_S
            && self.last_cmd.wz.abs() < 2.0 * YAW_JITTER_DEADBAND_RAD_S
        {
            0.0
        } else {
            raw.wz
        };

        let lin_accel = (cfg.max_accel_mps2 * 1.6).clamp(1.2, 2.0);
        let lin_decel = 4.0_f64.max(lin_accel);
        let mut vx = if target_vx.abs() <= 1e-4 {
            0.0
        } else {
            Self::slew_axis(self.last_cmd.vx, target_vx, lin_accel, lin_decel, dt)
        };
        let mut vy = if target_vy.abs() <= 1e-4 {
            0.0
        } else {
            Self::slew_axis(self.last_cmd.vy, target_vy, lin_accel, lin_decel, dt)
        };
        // Avoid emitting a sub-min-motion ramp value that evaluate_command_safety clips to zero
        // when the controller is already requesting a movable speed.
        let raw_speed = target_vx.hypot(target_vy);
        let min_spd = min_speed_mps.max(0.0);
        let mut speed = vx.hypot(vy);
        if raw_speed >= min_spd && speed > 1e-6 && speed < min_spd {
            let s = min_spd / speed;
            vx *= s;
            vy *= s;
            speed = min_spd;
        }
        let cap = max_speed_mps.max(0.0);
        if speed > cap && speed > 1e-6 {
            let s = cap / speed;
            vx *= s;
            vy *= s;
        }
        let wz = Self::slew_axis(self.last_cmd.wz, target_wz, yaw_accel, yaw_decel, dt)
            .clamp(-max_yaw, max_yaw);
        // Zero sub-min-motion startup creep when aligned so evaluate_command_safety
        // does not report false BELOW_MIN_MOTION safety stops during B-spline launch.
        if speed > 0.0 && speed < min_spd && wz.abs() < 1e-4 {
            vx = 0.0;
            vy = 0.0;
        }
        let out = LtNavTwist { vx, vy, wz };
        self.last_cmd = out;
        out
    }
}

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
    pub detour_side: i8,
    pub departure_window: Option<ActiveDepartureWindow>,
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
    pub preferred_side: i8,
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
    pub fn spawn(voxel_resolution_m: f64, clearance_m: f64) -> Self {
        let clearance_m = clearance_m.clamp(0.05, 0.50);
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
                        let outcome = match plan_scan_spline_core(
                            &mut opt_ws,
                            &mut dyn_astar,
                            clearance_m,
                            req.replan_failures,
                            req.preferred_side,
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
    /// Latched once inside `acceptance_radius_m` during `align_terminal_yaw` so 2–4 cm
    /// quadruped spin drift does not drop back to spline tracking and chatter.
    terminal_aligning: bool,
    last_finished: bool,
    splines_planned: u64,
    replan_failures: u64,
    detour_side: i8,
    active_departure: Option<ActiveDepartureWindow>,
    far_collision_streak: u8,
    cmd_shaper: ScanCommandShaper,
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
            terminal_aligning: false,
            last_finished: false,
            splines_planned: 0,
            replan_failures: 0,
            detour_side: 0,
            active_departure: None,
            far_collision_streak: 0,
            cmd_shaper: ScanCommandShaper::default(),
        }
    }

    pub fn reset(&mut self) {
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
        self.terminal_aligning = false;
        self.last_finished = false;
        self.replan_failures = 0;
        self.detour_side = 0;
        self.active_departure = None;
        self.far_collision_streak = 0;
        self.cmd_shaper.reset();
    }

    #[inline]
    pub fn reset_command_shaper(&mut self) {
        self.cmd_shaper.reset();
    }

    #[inline]
    pub fn has_trajectory(&self) -> bool {
        self.pos_cols > DEGREE && self.duration_s > 0.0
    }

    /// Sample the remaining unexecuted spline tail `[last_exec_time_s ..= duration_s]`
    /// so UI visualization tracks robot progress in real time.
    pub fn sample_remaining_path(&self) -> Vec<[f64; 3]> {
        if !self.has_trajectory() {
            return Vec::new();
        }
        let last_knot = self.pos_cols + DEGREE;
        let t_start = self.last_exec_time_s.clamp(0.0, self.duration_s);
        let rem = (self.duration_s - t_start).max(0.0);
        if rem <= 1e-3 {
            return Vec::new();
        }
        let u0 = self.pos_knots[DEGREE] + t_start;
        let steps = ((rem / 0.12).ceil() as usize).clamp(2, 128);
        let mut pts = Vec::with_capacity(steps + 1);
        for i in 0..=steps {
            let u = u0 + rem * (i as f64 / steps as f64);
            pts.push(evaluate_de_boor_3d(
                &self.pos_controls,
                self.pos_cols,
                DEGREE,
                last_knot,
                &self.pos_knots,
                true,
                self.interval_s,
                u,
            ));
        }
        pts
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
    pub fn detour_side(&self) -> i8 {
        self.detour_side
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
        if planned.pos_cols <= DEGREE
            || !planned.duration_s.is_finite()
            || planned.duration_s <= 1e-4
        {
            return Err("controller_reject");
        }
        let start_s = if planned.from_spline {
            planned.submit_s.max(now_s - 0.25)
        } else {
            now_s
        };
        self.trajectory_id += 1;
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
        if !planned.align_terminal_yaw || planned.goal_yaw.is_none() {
            self.terminal_aligning = false;
        }
        self.acceptance_radius_m = planned.acceptance_radius_m;
        self.height_tolerance_m = planned.height_tolerance_m;
        self.total_length_m = planned.total_length_m;
        self.last_finished = false;
        self.replan_failures = 0;
        self.detour_side = planned.detour_side;
        self.active_departure = planned.departure_window;
        self.far_collision_streak = 0;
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
        self.mark_replan_submitted(now_s);
        let max_vel_c = max_vel.clamp(0.15, 2.5);
        let handoff = self.prepare_handoff_state(pos, yaw, measured_body_vel, max_vel_c);
        match plan_scan_spline_core(
            &mut self.opt_ws,
            astar,
            CLEARANCE_M,
            self.replan_failures,
            self.detour_side,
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
        yaw: f64,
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
        if let Some(dep) = self.active_departure {
            let dx = pos[0] - dep.origin[0];
            let dy = pos[1] - dep.origin[1];
            if dx * dx + dy * dy > dep.max_distance_m * dep.max_distance_m {
                self.active_departure = None;
            }
        }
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
            if let Some(dep) = self.active_departure {
                departure.origin = dep.origin;
                departure.current_yaw = yaw;
                departure.min_clearance_m = dep.min_clearance_m;
                departure.max_distance_m = dep.max_distance_m;
                departure.started = 1;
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
        if res.hit_kind == LT_SCAN_TRAJ_HIT_CLEAR {
            self.far_collision_streak = 0;
            return None;
        }
        let hit_in_s = (res.hit_time_s - start_t).max(0.0);
        // Near/imminent hits (< 1.0 s) trigger immediately; distant hits require 2 ticks
        // (100 ms at 20 Hz) so single-scan 5 cm LiDAR boundary speckle never causes chatter.
        if hit_in_s < EMERGENCY_COLLISION_TIME_S {
            self.far_collision_streak = 0;
            return Some(hit_in_s);
        }
        self.far_collision_streak = self.far_collision_streak.saturating_add(1);
        (self.far_collision_streak >= FAR_COLLISION_CONFIRM_TICKS).then_some(hit_in_s)
    }

    #[inline]
    fn eval_pos_t(&self, t: f64) -> [f64; 3] {
        let u = self.pos_knots[DEGREE] + t.clamp(0.0, self.duration_s);
        evaluate_de_boor_3d(
            &self.pos_controls,
            self.pos_cols,
            DEGREE,
            self.pos_cols + DEGREE,
            &self.pos_knots,
            true,
            self.interval_s,
            u,
        )
    }

    #[inline]
    fn eval_vel_t(&self, t: f64) -> [f64; 3] {
        let u = self.vel_knots[DEGREE - 1] + t.clamp(0.0, self.duration_s);
        evaluate_de_boor_3d(
            &self.vel_controls,
            self.vel_cols,
            DEGREE - 1,
            self.vel_cols + DEGREE - 1,
            &self.vel_knots,
            true,
            self.interval_s,
            u,
        )
    }

    /// Project robot XY onto the active B-spline near `last_exec_time_s` so progress stays
    /// locked to physical motion instead of running ahead on quadruped lag or slip.
    fn project_spline_t(&self, pos: [f64; 3]) -> (f64, [f64; 3], f64) {
        let t_lo = (self.last_exec_time_s - 0.12).max(0.0);
        let t_hi = (self.last_exec_time_s + 0.90).min(self.duration_s);
        if t_hi <= t_lo + 1e-6 {
            let p = self.eval_pos_t(t_lo);
            return (t_lo, p, (p[0] - pos[0]).hypot(p[1] - pos[1]));
        }
        let samples = 16usize;
        let step = (t_hi - t_lo) / (samples as f64);
        let mut best_t = t_lo;
        let mut best_d_sq = f64::INFINITY;
        for i in 0..=samples {
            let t = t_lo + (i as f64) * step;
            let p = self.eval_pos_t(t);
            let d_sq = (p[0] - pos[0]).powi(2) + (p[1] - pos[1]).powi(2);
            if d_sq < best_d_sq {
                best_d_sq = d_sq;
                best_t = t;
            }
        }
        let mut lo = (best_t - step).max(t_lo);
        let mut hi = (best_t + step).min(t_hi);
        for _ in 0..6 {
            let m1 = lo + (hi - lo) * (1.0 / 3.0);
            let m2 = hi - (hi - lo) * (1.0 / 3.0);
            let p1 = self.eval_pos_t(m1);
            let p2 = self.eval_pos_t(m2);
            let d1 = (p1[0] - pos[0]).powi(2) + (p1[1] - pos[1]).powi(2);
            let d2 = (p2[0] - pos[0]).powi(2) + (p2[1] - pos[1]).powi(2);
            if d1 <= d2 {
                hi = m2;
            } else {
                lo = m1;
            }
        }
        let t_proj = (0.5 * (lo + hi)).max((self.last_exec_time_s - 0.03).max(0.0));
        let p_near = self.eval_pos_t(t_proj);
        (t_proj, p_near, (p_near[0] - pos[0]).hypot(p_near[1] - pos[1]))
    }

    /// Walk along the active spline from `t_start` in arc length, returning
    /// `(lookahead_pt, heading_pt, remaining_arc_m, upcoming_max_kappa)`.
    fn sample_spatial_lookahead(
        &self,
        t_start: f64,
        look_dist_m: f64,
        head_dist_m: f64,
    ) -> ([f64; 3], [f64; 3], f64, f64) {
        let mut t = t_start.clamp(0.0, self.duration_s);
        let mut prev = self.eval_pos_t(t);
        let mut look_pt = prev;
        let mut head_pt = prev;
        let mut got_look = false;
        let mut got_head = false;
        let mut arc = 0.0_f64;
        let mut bend_rad = 0.0_f64;
        let mut bend_arc = 0.0_f64;
        let mut prev_dir: Option<[f64; 2]> = None;

        let dt = 0.05_f64;
        while t < self.duration_s - 1e-6 {
            let next_t = (t + dt).min(self.duration_s);
            let cur = self.eval_pos_t(next_t);
            let dx = cur[0] - prev[0];
            let dy = cur[1] - prev[1];
            let seg = dx.hypot(dy);
            if seg > 1e-5 {
                let dir = [dx / seg, dy / seg];
                if !got_look && arc + seg >= look_dist_m {
                    let frac = ((look_dist_m - arc) / seg).clamp(0.0, 1.0);
                    look_pt = [
                        prev[0] + frac * dx,
                        prev[1] + frac * dy,
                        prev[2] + frac * (cur[2] - prev[2]),
                    ];
                    got_look = true;
                }
                if !got_head && arc + seg >= head_dist_m {
                    let frac = ((head_dist_m - arc) / seg).clamp(0.0, 1.0);
                    head_pt = [
                        prev[0] + frac * dx,
                        prev[1] + frac * dy,
                        prev[2] + frac * (cur[2] - prev[2]),
                    ];
                    got_head = true;
                }
                if arc <= 0.85 {
                    if let Some(pd) = prev_dir {
                        bend_rad +=
                            normalize_angle(dir[1].atan2(dir[0]) - pd[1].atan2(pd[0])).abs();
                        bend_arc += seg;
                    }
                    prev_dir = Some(dir);
                }
                arc += seg;
                prev = cur;
            }
            t = next_t;
        }
        let end_pt = self.eval_pos_t(self.duration_s);
        if !got_look {
            look_pt = end_pt;
        }
        if !got_head {
            head_pt = end_pt;
        }
        let avg_kappa = if bend_arc >= 0.15 {
            (bend_rad / bend_arc).min(3.5)
        } else {
            0.0
        };
        (look_pt, head_pt, arc, avg_kappa)
    }

    /// Step the quadruped spatial-progress B-spline tracker for one control tick.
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
            self.cmd_shaper.reset();
            return ScanStepOutcome::NoSpline;
        }

        let vmax = speed_limit
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.min(cfg.max_speed_mps))
            .unwrap_or(cfg.max_speed_mps)
            .max(0.0);
        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();
        let wmax = cfg.max_yaw_rate_rad_s.max(0.0);

        // Point-goal arrival precedes spline endpoint (matches UPSTREAM.md 2026-11-09).
        // Latch terminal alignment with 18 cm hysteresis once inside `acceptance_radius_m`
        // so normal 2–4 cm quadruped stepping drift during in-place spin never chatters.
        let in_goal_zone =
            d_goal_xy <= self.acceptance_radius_m && d_goal_z <= self.height_tolerance_m;
        let stay_terminal = self.terminal_aligning
            && self.align_terminal_yaw
            && self.goal_yaw.is_some()
            && d_goal_xy <= self.acceptance_radius_m + 0.18
            && d_goal_z <= self.height_tolerance_m + 0.10;
        if in_goal_zone || stay_terminal {
            if self.align_terminal_yaw {
                if let Some(target_yaw) = self.goal_yaw {
                    let err = normalize_angle(target_yaw - yaw);
                    self.last_yaw_error_rad = err;
                    if err.abs() > self.yaw_tolerance_rad {
                        self.terminal_aligning = true;
                        self.execution_frozen = true;
                        self.last_finished = false;
                        // Keep terminal alignment above real quadruped RL in-place yaw deadband (~0.35 rad/s).
                        let floor = 0.40_f64.min(wmax);
                        let mag = (1.8 * err.abs()).clamp(floor, wmax);
                        let raw = LtNavTwist {
                            vx: 0.0,
                            vy: 0.0,
                            wz: mag.copysign(err),
                        };
                        let shaped = self.cmd_shaper.shape(
                            raw,
                            true,
                            now_s,
                            cfg,
                            vmax,
                            wmax,
                            cfg.min_speed_mps.max(0.0),
                        );
                        return ScanStepOutcome::Command {
                            twist: shaped,
                            progress: 0.99,
                            execution_frozen: true,
                            yaw_error_rad: err,
                            needs_replan: false,
                        };
                    }
                }
            }
            self.terminal_aligning = false;
            self.execution_frozen = false;
            self.last_finished = false;
            self.last_yaw_error_rad = 0.0;
            self.cmd_shaper.reset();
            return ScanStepOutcome::Reached;
        }
        self.terminal_aligning = false;

        let (t_proj, p_near, cross_track_m) = self.project_spline_t(pos);
        self.last_exec_time_s = t_proj;

        let cur_spd = self.cmd_shaper.last_speed();
        let look_dist = (0.38 + 0.38 * cur_spd).clamp(0.38, 0.78);
        let head_dist = (0.70 + 0.25 * cur_spd).clamp(0.70, 0.95);
        let (p_look, p_head, rem_arc_m, upcoming_kappa) =
            self.sample_spatial_lookahead(t_proj, look_dist, head_dist);

        let end_pt = self.eval_pos_t(self.duration_s);
        let end_dist = (end_pt[0] - pos[0]).hypot(end_pt[1] - pos[1]);
        let finished =
            rem_arc_m <= 0.10 && end_dist <= self.acceptance_radius_m.max(0.18);
        self.last_finished = finished;

        // Desired heading from robot pose to arc-length lookahead point (falls back to
        // spline tangent near the endpoint so heading never jitters right at arrival).
        let head_dx = p_head[0] - pos[0];
        let head_dy = p_head[1] - pos[1];
        let yaw_des = if head_dx.hypot(head_dy) >= 0.18 {
            head_dy.atan2(head_dx)
        } else {
            let v_tan = self.eval_vel_t(t_proj);
            if v_tan[0].hypot(v_tan[1]) > 0.03 {
                v_tan[1].atan2(v_tan[0])
            } else {
                (goal_xyz[1] - pos[1]).atan2(goal_xyz[0] - pos[0])
            }
        };
        let yaw_err = normalize_angle(yaw_des - yaw);
        self.last_yaw_error_rad = yaw_err;

        // Continuous speed modulation up to ~65 deg eliminates abrupt 45 deg stop-start;
        // full in-place freeze triggers only on large reversals (>= 65 deg), exiting at 20 deg.
        let freeze_enter = (cfg.heading_align_enter_rad * 1.45).clamp(1.10, 1.30);
        let freeze_exit = cfg.heading_align_exit_rad.clamp(0.25, 0.50);
        if self.execution_frozen {
            if yaw_err.abs() <= freeze_exit {
                self.execution_frozen = false;
            }
        } else if yaw_err.abs() >= freeze_enter {
            self.execution_frozen = true;
        }

        let raw_twist = if finished {
            LtNavTwist::default()
        } else if self.execution_frozen {
            LtNavTwist {
                vx: 0.0,
                vy: 0.0,
                wz: (2.0 * yaw_err).clamp(-wmax, wmax),
            }
        } else {
            let align_scale = if yaw_err.abs() <= 0.35 {
                1.0
            } else {
                let frac = ((freeze_enter - yaw_err.abs()) / (freeze_enter - 0.35)).clamp(0.0, 1.0);
                frac.powf(1.25)
            };

            let look_dx = p_look[0] - pos[0];
            let look_dy = p_look[1] - pos[1];
            let look_len = look_dx.hypot(look_dy).max(1e-6);
            let alpha = normalize_angle(look_dy.atan2(look_dx) - yaw);

            let kappa_pursuit = (2.0 * alpha.sin().abs() / look_len.max(0.28)).min(3.5);
            let kappa = kappa_pursuit.max(0.70 * upcoming_kappa);
            let v_curv = vmax / (1.0 + 0.38 * kappa);

            // Brake smoothly only when approaching the final goal, never toward a rolling horizon.
            let v_des = if self.is_final_segment {
                let brake_a = (cfg.max_accel_mps2 * 1.15).clamp(0.65, 1.25);
                let v_term = (2.0 * brake_a * rem_arc_m.max(0.0)).sqrt();
                v_curv.min(v_term) * align_scale
            } else {
                v_curv * align_scale
            };

            let c = yaw.cos();
            let s = yaw.sin();
            let dir_bx = (c * look_dx + s * look_dy) / look_len;
            let dir_by = (-s * look_dx + c * look_dy) / look_len;
            let body_ct_y = -s * (p_near[0] - pos[0]) + c * (p_near[1] - pos[1]);

            // Forward-dominant quadruped motion: steer arcs with wz and keep vy bounded to
            // gentle centerline hold instead of omnidirectional crabbing.
            let mut vx = (v_des * dir_bx.max(0.0)).min(vmax);
            let mut vy = (1.35 * body_ct_y + 0.25 * v_des * dir_by).clamp(-0.30, 0.30) * align_scale;
            let spd = vx.hypot(vy);
            if spd > vmax && spd > 1e-6 {
                let sc = vmax / spd;
                vx *= sc;
                vy *= sc;
            }
            let wz_ff = vx * (2.0 * alpha.sin() / look_len.max(0.32));
            let wz = (0.55 * wz_ff + 1.9 * yaw_err).clamp(-wmax, wmax);
            LtNavTwist { vx, vy, wz }
        };

        let traveled_xy = (pos[0] - self.start_pos[0]).hypot(pos[1] - self.start_pos[1]);
        let normal_cooldown_ok = now_s - self.last_replan_s >= NORMAL_REPLAN_COOLDOWN_S;
        let needs_replan = !self.execution_frozen
            && ((finished && d_goal_xy > self.acceptance_radius_m)
                || (normal_cooldown_ok
                    && ((!self.is_final_segment
                        && traveled_xy >= REPLAN_DISTANCE_M
                        && d_goal_xy > 0.60)
                        || (!self.is_final_segment && rem_arc_m < 1.6)
                        || (cross_track_m > TRACKING_REPLAN_ERROR_M))));

        let progress = if self.total_length_m > 1e-3 {
            (1.0 - d_goal_xy / self.total_length_m).clamp(0.0, 0.99) as f32
        } else {
            0.0
        };

        let shaped_twist = self.cmd_shaper.shape(
            raw_twist,
            self.execution_frozen,
            now_s,
            cfg,
            vmax,
            wmax,
            cfg.min_speed_mps.max(0.0),
        );

        ScanStepOutcome::Command {
            twist: shaped_twist,
            progress,
            execution_frozen: self.execution_frozen,
            yaw_error_rad: yaw_err,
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
                let meas_spd = measured_body_vel.vx.hypot(measured_body_vel.vy);
                if v_norm > 1e-6 {
                    let target_spd = if meas_spd.is_finite() && meas_spd >= SETTLE_SPEED_MPS {
                        meas_spd.clamp(0.25, cap)
                    } else {
                        v_norm.min(cap)
                    };
                    let s = target_spd / v_norm;
                    sp_vel = [sp_vel[0] * s, sp_vel[1] * s, sp_vel[2] * s];
                }
                return (sp_pos, sp_vel, [0.0; 3], true, true);
            }
        }
        let (mp, mv, ma, pres) = Self::measured_handoff_state(pos, yaw, measured_body_vel, max_vel);
        (mp, mv, ma, pres, false)
    }
}

#[allow(clippy::too_many_arguments)]
fn plan_scan_spline_core(
    opt_ws: &mut OptWorkspace,
    astar: &mut DynAStar,
    clearance_m: f64,
    _replan_failures: u64,
    preferred_side: i8,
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
) -> Result<Option<PlannedSpline>, &'static str> {
    let plan_started = Instant::now();
    let max_vel = max_vel.clamp(0.15, 2.5);
    let max_acc = max_acc.clamp(0.25, 4.0);

    let (target_pt, target_dir, is_final, truncated_at_obstacle, ref_total_len) =
        select_local_target(pos, reference_path, goal_xyz, grid);
    if truncated_at_obstacle
        && !grid.pose_clear(target_pt, target_dir[1].atan2(target_dir[0]))
        && !grid.pose_clear(target_pt, yaw)
    {
        return Err("local_target_blocked");
    }
    let dist_xy = (target_pt[0] - pos[0]).hypot(target_pt[1] - pos[1]);
    if !dist_xy.is_finite() || dist_xy < 0.30 {
        if is_final {
            return Ok(None);
        }
        return Err("local_target_blocked");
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
    let sanitize_vel =
        |p: [f64; 3], v: [f64; 3], a: [f64; 3], pres: bool| -> ([f64; 3], [f64; 3], bool, bool) {
            let chord_dir = unit_xy_dir(p, target_pt);
            let v_par = v[0] * chord_dir[0] + v[1] * chord_dir[1];
            let v_perp = (v[0] * chord_dir[1] - v[1] * chord_dir[0]).abs();
            let v_xy = v[0].hypot(v[1]);
            // Misaligned or oversized lateral handoff velocity whips short cubic B-splines sideways.
            let misaligned = v_xy > 1e-3
                && (v_par < 0.0
                    || v_perp > 0.25
                    || (dist_xy < 1.2 && (v_perp > 0.12 || v_xy > 0.45 * dist_xy)));
            if misaligned {
                ([0.0; 3], [0.0; 3], false, true)
            } else {
                (v, a, pres, false)
            }
        };
    // Preserve C2 moving spline handoffs around tight corners first (matches C++ Backend);
    // only sanitize/zero velocity on non-spline starts or if the continuous handoff fails.
    let (h_pt, h_vel, h_acc, h_pres, h_stripped) = if handoff.from_spline {
        (
            handoff.start_pt,
            handoff.start_vel,
            handoff.start_acc,
            handoff.preserve,
            false,
        )
    } else {
        let (v, a, p, s) = sanitize_vel(
            handoff.start_pt,
            handoff.start_vel,
            handoff.start_acc,
            handoff.preserve,
        );
        (if s { pos } else { handoff.start_pt }, v, a, p, s)
    };
    let calc_preserve = |hp: bool, sv: [f64; 3], sa: [f64; 3], tv: [f64; 3]| -> bool {
        hp || dist_xy <= CTRL_PT_DIST_M
            || sq3(sv).sqrt() > max_vel
            || (sq3(sv) == 0.0 && sq3(sa) == 0.0 && sq3(tv) == 0.0)
    };
    let preserve_boundary = calc_preserve(h_pres, h_vel, h_acc, target_vel);

    let mut from_spline_used = handoff.from_spline && !h_stripped;
    let mut chosen_side: i8 = preferred_side;
    let mut solved = solve_and_retime(
        opt_ws,
        h_pt,
        h_vel,
        h_acc,
        target_pt,
        target_vel,
        preserve_boundary,
        false,
        0.5,
        0,
        clearance_m,
        max_vel,
        max_acc,
        yaw,
        reference_path,
        grid,
        astar,
    );

    if matches!(solved, Err("retime_dynamic"))
        && sq3(target_vel) > 0.0
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        let p_zero = calc_preserve(h_pres, h_vel, h_acc, [0.0; 3]);
        solved = solve_and_retime(
            opt_ws,
            h_pt,
            h_vel,
            h_acc,
            target_pt,
            [0.0; 3],
            p_zero,
            false,
            0.5,
            0,
            clearance_m,
            max_vel,
            max_acc,
            yaw,
            reference_path,
            grid,
            astar,
        );
    }

    let meas = if solved.is_err() {
        let (mp, raw_mv, raw_ma, raw_pres) =
            ScanLocalPlanner::measured_handoff_state(pos, yaw, measured_body_vel, max_vel);
        let (mv, ma, mp_pres, _) = sanitize_vel(mp, raw_mv, raw_ma, raw_pres);
        Some((mp, mv, ma, mp_pres))
    } else {
        None
    };

    if solved.is_err()
        && (from_spline_used || sq3(h_vel) > 0.0)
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
                clearance_m,
                max_vel,
                max_acc,
                yaw,
                reference_path,
                grid,
                astar,
            );
            if solved.is_ok() {
                from_spline_used = false;
            }
        }
    }

    if matches!(solved, Err(r) if r != "reference_deadend_retreat")
        && dist_xy >= 0.85
        && plan_started.elapsed().as_millis() < RETRY_BUDGET_MS
    {
        if let Some((mp, mv, _, mp_pres)) = meas {
            let p_pert = calc_preserve(mp_pres, mv, [0.0; 3], [0.0; 3]);
            // Commit to the prior detour side or the side already aligned with current yaw
            // instead of blindly flipping left/right across retries.
            let primary_side: i8 = if preferred_side != 0 {
                preferred_side
            } else {
                let chord_yaw = (target_pt[1] - mp[1]).atan2(target_pt[0] - mp[0]);
                if normalize_angle(yaw - chord_yaw) >= 0.0 {
                    1
                } else {
                    -1
                }
            };
            for side in [primary_side, -primary_side] {
                if plan_started.elapsed().as_millis() >= RETRY_BUDGET_MS {
                    break;
                }
                let rand_h = if side > 0 { 1.0 } else { 0.0 };
                let cand = solve_and_retime(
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
                    clearance_m,
                    max_vel,
                    max_acc,
                    yaw,
                    reference_path,
                    grid,
                    astar,
                );
                if cand.is_ok() {
                    solved = cand;
                    from_spline_used = false;
                    chosen_side = side;
                    break;
                }
            }
        }
    }

    let (pos_controls, pos_cols, interval_s, pos_knots, local_path) = solved?;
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
    let goal_yaw_f = goal_yaw.filter(|y| y.is_finite());

    // Capture active twin-cylinder departure envelope when starting inside static inflation
    // margin (matches C++ Backend::adoptManagerTrajectory).
    let start_pos = evaluate_de_boor_3d(
        &pos_controls,
        pos_cols,
        DEGREE,
        pos_cols + DEGREE,
        &pos_knots,
        true,
        interval_s,
        pos_knots[DEGREE],
    );
    let v0 = evaluate_de_boor_3d(
        &vel_controls,
        vel_cols,
        DEGREE - 1,
        vel_cols + DEGREE - 1,
        &vel_knots,
        true,
        interval_s,
        vel_knots[DEGREE - 1],
    );
    let start_yaw = if v0[0].hypot(v0[1]) > 0.03 {
        v0[1].atan2(v0[0])
    } else {
        yaw
    };
    let departure_window = if grid.cylinder_occupancy(start_pos, start_yaw) > 0 {
        grid.begin_clearance_departure(start_pos, start_yaw, 0.0, false, None)
            .map(|dep| ActiveDepartureWindow {
                origin: dep.origin,
                min_clearance_m: dep.min_clearance_m,
                max_distance_m: dep.max_distance_m,
            })
    } else {
        None
    };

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
        detour_side: chosen_side,
        departure_window,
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
    clearance_m: f64,
    max_vel: f64,
    max_acc: f64,
    yaw: f64,
    reference_path: &[[f64; 3]],
    grid: &ScanGridView<'_>,
    astar: &mut DynAStar,
) -> Result<(Vec<f64>, usize, f64, Vec<f64>, Vec<[f64; 3]>), &'static str> {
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

    let solve_out = solve_rebound(
        &mut controls,
        cols,
        DEGREE,
        ts,
        clearance_m,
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

    let local_path = sample_spline_path(&final_controls, final_cols, &final_knots, final_ts);
    if is_spline_flyaway(&local_path, start_pt, target_pt, reference_path) {
        return Err("local_spline_flyaway");
    }

    Ok((final_controls, final_cols, final_ts, final_knots, local_path))
}

fn point_to_segment_xy(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let len_sq = abx * abx + aby * aby;
    let t = if len_sq > 1e-12 {
        (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - (a[0] + t * abx)).hypot(p[1] - (a[1] + t * aby))
}

fn project_arc_xy(p: [f64; 3], path: &[[f64; 3]]) -> Option<(f64, f64)> {
    if path.len() < 2 {
        return None;
    }
    let mut best_d = f64::INFINITY;
    let mut best_s = 0.0;
    let mut cum_s = 0.0;
    for w in path.windows(2) {
        let abx = w[1][0] - w[0][0];
        let aby = w[1][1] - w[0][1];
        let seg_len = abx.hypot(aby);
        let t = if seg_len > 1e-9 {
            (((p[0] - w[0][0]) * abx + (p[1] - w[0][1]) * aby) / (seg_len * seg_len))
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d = (p[0] - (w[0][0] + t * abx)).hypot(p[1] - (w[0][1] + t * aby));
        if d < best_d {
            best_d = d;
            best_s = cum_s + t * seg_len;
        }
        cum_s += seg_len;
    }
    Some((best_s, best_d))
}

// Reject splines that whip sideways, loop, or blow up in Z relative to the local corridor.
fn is_spline_flyaway(
    samples: &[[f64; 3]],
    start_pt: [f64; 3],
    target_pt: [f64; 3],
    reference_path: &[[f64; 3]],
) -> bool {
    if samples.len() < 2 {
        return true;
    }
    let dist_xy = (target_pt[0] - start_pt[0]).hypot(target_pt[1] - start_pt[1]);
    let ref_arc_xy = match (
        project_arc_xy(start_pt, reference_path),
        project_arc_xy(target_pt, reference_path),
    ) {
        (Some((s0, d0)), Some((s1, d1))) if d0 <= 0.8 && d1 <= 0.8 => (s1 - s0).abs(),
        _ => dist_xy,
    };
    let span_xy = dist_xy.max(ref_arc_xy);
    let lat_limit = (0.50 * span_xy + 0.25).clamp(0.45, 1.25);

    let mut z_min = start_pt[2].min(target_pt[2]);
    let mut z_max = start_pt[2].max(target_pt[2]);
    for p in reference_path {
        if p[2].is_finite() {
            z_min = z_min.min(p[2]);
            z_max = z_max.max(p[2]);
        }
    }
    let z_lo = z_min - 0.50;
    let z_hi = z_max + 0.50;

    let mut arc_xy = 0.0;
    for (idx, &p) in samples.iter().enumerate() {
        if !(p[0].is_finite() && p[1].is_finite() && p[2].is_finite()) {
            return true;
        }
        if p[2] < z_lo || p[2] > z_hi {
            return true;
        }
        let d_chord = point_to_segment_xy(p, start_pt, target_pt);
        let d_ref = if reference_path.len() >= 2 {
            reference_path
                .windows(2)
                .map(|w| point_to_segment_xy(p, w[0], w[1]))
                .fold(d_chord, f64::min)
        } else {
            d_chord
        };
        if d_ref > lat_limit {
            return true;
        }
        if idx > 0 {
            arc_xy += (p[0] - samples[idx - 1][0]).hypot(p[1] - samples[idx - 1][1]);
        }
    }

    let arc_limit = (2.1 * span_xy.max(0.30) + 0.75).max(1.8);
    if span_xy < 1.5 && arc_xy > arc_limit {
        return true;
    }
    let ref_bound = if reference_path.len() >= 2 {
        arc_limit.max(PLANNING_HORIZON_M * 1.8)
    } else {
        arc_limit
    };
    arc_xy > ref_bound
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

    let snap_horizon = PLANNING_HORIZON_M + HORIZON_GOAL_SNAP_M;
    let mut target_s = if remaining_len <= snap_horizon {
        remaining_len
    } else {
        PLANNING_HORIZON_M
    };
    let (mut target, mut target_dir, mut is_final) =
        sample_polyline_at(reference_path, best_seg, proj, target_s);
    let euclid_cap = if is_final {
        snap_horizon
    } else {
        PLANNING_HORIZON_M
    };
    while (target[0] - pos[0]).hypot(target[1] - pos[1]) > euclid_cap && target_s > 0.40 {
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

    // Search forward past narrow pinch points and backward along the polyline if
    // the horizon point sits inside an inflated obstacle (matches C++ Backend::selectLocalTarget).
    let mut truncated = false;
    if !grid.pose_clear(target, target_dir[1].atan2(target_dir[0])) {
        truncated = true;
        let max_fwd_s = remaining_len.min(target_s + 1.0);
        let mut delta = 0.25;
        while target_s + delta <= max_fwd_s + 1e-6 || target_s - delta >= 0.40 - 1e-6 {
            let fwd_s = target_s + delta;
            if fwd_s <= max_fwd_s + 1e-6 {
                let (cand, cand_dir, cand_final) =
                    sample_polyline_at(reference_path, best_seg, proj, fwd_s.min(remaining_len));
                if (cand[0] - pos[0]).hypot(cand[1] - pos[1]) <= PLANNING_HORIZON_M + 1.0
                    && grid.pose_clear(cand, cand_dir[1].atan2(cand_dir[0]))
                {
                    target = cand;
                    target_dir = cand_dir;
                    is_final = cand_final;
                    break;
                }
            }
            let back_s = target_s - delta;
            if back_s >= 0.40 - 1e-6 {
                let (cand, cand_dir, _) =
                    sample_polyline_at(reference_path, best_seg, proj, back_s.max(0.40));
                if grid.pose_clear(cand, cand_dir[1].atan2(cand_dir[0])) {
                    target = cand;
                    target_dir = cand_dir;
                    is_final = false;
                    break;
                }
            }
            delta += 0.25;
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
        // Wall right ahead of default front cylinder (x=0.048 + offset 0.15 = 0.198, inflated wall starts at x=0.20).
        for iy in -4..=4 {
            for iz in 3..=7 {
                wall.push([0.48_f32, (iy as f32) * 0.10, (iz as f32) * 0.10]);
            }
        }
        let cloud = make_cloud(&wall, 1.0);
        scene.ingest_cloud([0.048, 0.0, 0.45], &cloud, 1.0, 1.0);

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
            Some(([0.048, 0.0, 0.45], 0.0)),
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

        let worker = ScanPlanWorker::spawn(0.05, CLEARANCE_M);
        let mut planner = ScanLocalPlanner::new();
        let handoff = planner.prepare_handoff_state(pos, 0.0, LtNavTwist::default(), 1.0);
        let grid_snapshot = scene.snapshot_scan_grid(pos, 0.0, &geofence, 1.0);
        assert!(worker.submit(ScanPlanRequest {
            job_id: 1,
            goal_epoch: 1,
            collision_hit: None,
            replan_failures: 0,
            preferred_side: 0,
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
            planner.last_exec_time_s <= 0.85,
            "spatial progress jumped ahead of slow sim clock: {}",
            planner.last_exec_time_s
        );
        assert!(
            pos[1] > 0.05 && pos[1] < 0.50,
            "expected bounded progress along north leg: {pos:?}"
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

    // Flyaway guard rejects sideways whips on short approaches while allowing clean pillar detours.
    #[test]
    fn flyaway_guard_rejects_sideways_whip() {
        let start = [0.0, 0.0, 0.0];
        let short_goal = [0.8, 0.0, 0.0];
        let short_ref = vec![start, short_goal];
        let whip = vec![
            [0.0, 0.0, 0.0],
            [0.2, 0.75, 0.0],
            [0.5, 0.85, 0.0],
            [0.8, 0.0, 0.0],
        ];
        assert!(is_spline_flyaway(&whip, start, short_goal, &short_ref));

        let clean_short = vec![
            [0.0, 0.0, 0.0],
            [0.25, 0.08, 0.0],
            [0.55, 0.05, 0.0],
            [0.8, 0.0, 0.0],
        ];
        assert!(!is_spline_flyaway(&clean_short, start, short_goal, &short_ref));

        let long_goal = [3.5, 0.0, 0.0];
        let long_ref = vec![start, long_goal];
        let pillar_detour = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.55, 0.0],
            [1.75, 0.85, 0.0],
            [2.6, 0.45, 0.0],
            [3.5, 0.0, 0.0],
        ];
        assert!(!is_spline_flyaway(&pillar_detour, start, long_goal, &long_ref));

        // U-turn around a thin partition has a short straight chord (< 1.5 m) but long reference arc.
        let uturn_goal = [0.3, 0.8, 0.0];
        let uturn_ref = vec![[0.0, 0.0, 0.0], [1.6, 0.0, 0.0], [1.6, 0.8, 0.0], uturn_goal];
        let uturn_spline = vec![
            [0.0, 0.0, 0.0],
            [0.9, 0.05, 0.0],
            [1.65, 0.4, 0.0],
            [1.0, 0.82, 0.0],
            uturn_goal,
        ];
        assert!(!is_spline_flyaway(&uturn_spline, start, uturn_goal, &uturn_ref));
    }

    // Remaining path sampler trims the already-traversed head as execution advances.
    #[test]
    fn remaining_path_trims_traversed_head() {
        let cfg = NavdConfig::default();
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let mut planner = ScanLocalPlanner::new();
        let cloud = make_cloud(&[[6.0, 0.0, 0.3]], 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.35], &cloud, 1.0, 1.0);
        let ref_path = vec![[0.0, 0.0, 0.0], [2.4, 0.0, 0.0]];
        let outcome = scene.plan_scan_spline(
            &mut planner,
            [0.0, 0.0, 0.0],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            [2.4, 0.0, 0.0],
            None,
            false,
            0.25,
            0.5,
            0.8,
            0.8,
            1.0,
            &geofence,
        );
        assert!(matches!(outcome, ScanPlanOutcome::Ready { .. }));
        let full = planner.sample_remaining_path();
        assert!(full.len() >= 3);
        let full_start_x = full[0][0];

        planner.last_exec_time_s = planner.duration_s * 0.5;
        let tail = planner.sample_remaining_path();
        assert!(tail.len() >= 2);
        assert!(
            tail[0][0] > full_start_x + 0.5,
            "expected trimmed head to advance past start (full_x={full_start_x}, tail_x={})",
            tail[0][0]
        );
    }

    // Command shaper drops translation instantly when frozen, caps yaw slew rate,
    // and suppresses sub-deadband lateral/yaw micro-jitter during forward tracking.
    #[test]
    fn command_shaper_smooths_and_freezes() {
        let mut cfg = NavdConfig::default();
        cfg.tick_hz = 50.0;
        cfg.max_speed_mps = 1.0;
        cfg.max_accel_mps2 = 0.75;
        cfg.max_yaw_rate_rad_s = 1.0;
        cfg.max_yaw_accel_rad_s2 = 4.0;
        let mut shaper = ScanCommandShaper::default();

        // First tick ramps smoothly from zero instead of stepping to full speed.
        let t1 = shaper.shape(
            LtNavTwist { vx: 0.8, vy: 0.02, wz: 0.02 },
            false,
            1.00,
            &cfg,
            cfg.max_speed_mps,
            cfg.max_yaw_rate_rad_s,
            cfg.min_speed_mps,
        );
        assert!(t1.vx > 0.0 && t1.vx < 0.10, "expected smooth vx ramp, got {t1:?}");
        assert_eq!(t1.vy, 0.0, "sub-deadband lateral micro-jitter must be suppressed");
        assert_eq!(t1.wz, 0.0, "sub-deadband yaw micro-jitter must be suppressed");

        // Rapidly build forward motion then trigger alignment freeze -> translation drops to zero immediately.
        let mut cur = t1;
        for i in 1..=25 {
            cur = shaper.shape(
                LtNavTwist { vx: 0.8, vy: 0.0, wz: 0.8 },
                false,
                1.00 + (i as f64) * 0.02,
                &cfg,
                cfg.max_speed_mps,
                cfg.max_yaw_rate_rad_s,
                cfg.min_speed_mps,
            );
        }
        assert!(cur.vx > 0.6 && cur.wz > 0.7);
        let frozen = shaper.shape(
            LtNavTwist { vx: 0.0, vy: 0.0, wz: -0.9 },
            true,
            1.52,
            &cfg,
            cfg.max_speed_mps,
            cfg.max_yaw_rate_rad_s,
            cfg.min_speed_mps,
        );
        assert_eq!(frozen.vx, 0.0, "freeze must drop vx immediately");
        assert_eq!(frozen.vy, 0.0, "freeze must drop vy immediately");
        assert!(
            (frozen.wz - cur.wz).abs() <= 0.13,
            "yaw reversal must be slew-limited: prev={} next={}",
            cur.wz,
            frozen.wz
        );
    }

    // Terminal alignment stays latched across 5 cm quadruped spin drift, clears the ~0.35 rad/s
    // RL yaw deadband at small residual yaw error, and returns Reached once within tolerance.
    #[test]
    fn terminal_align_hysteresis_and_deadband() {
        let mut cfg = NavdConfig::default();
        cfg.tick_hz = 50.0;
        cfg.max_speed_mps = 0.8;
        cfg.max_yaw_rate_rad_s = 1.0;
        cfg.max_yaw_accel_rad_s2 = 6.0;
        let mut scene = ObstacleScene3D::new(&cfg);
        let geofence = GeofenceStore::new(None);
        let cloud = make_cloud(&[[6.0, 0.0, 0.44]], 1.0);
        scene.ingest_cloud([0.0, 0.0, 0.44], &cloud, 1.0, 1.0);
        let mut planner = ScanLocalPlanner::new();
        let goal = [2.0, 0.0, 0.44];
        let ref_path = [[0.0, 0.0, 0.44], goal];
        let outcome = scene.plan_scan_spline(
            &mut planner,
            [0.0, 0.0, 0.44],
            0.0,
            LtNavTwist::default(),
            &ref_path,
            goal,
            Some(0.5 * std::f64::consts::PI),
            true,
            0.28,
            0.75,
            0.8,
            0.8,
            1.0,
            &geofence,
        );
        assert!(matches!(outcome, ScanPlanOutcome::Ready { .. }));

        // Enter terminal acceptance zone (d = 0.24 <= 0.28), then drift 5 cm outside (d = 0.33 <= 0.46)
        // with small remaining yaw_err = 0.20 rad: must remain latched and clear 0.40 rad/s floor.
        let mut term_wz = 0.0_f64;
        for i in 0..15 {
            let pos = if i == 0 { [1.76, 0.0, 0.44] } else { [1.67, 0.0, 0.44] };
            let yaw = 0.5 * std::f64::consts::PI - 0.20;
            match planner.step(pos, yaw, goal, 2.0 + (i as f64) * 0.02, &cfg, None) {
                ScanStepOutcome::Command { twist, execution_frozen, .. } => {
                    assert!(execution_frozen, "must stay latched across 5 cm spin drift");
                    assert_eq!(twist.vx, 0.0);
                    term_wz = twist.wz.abs();
                }
                _ => panic!("expected latched terminal yaw Command"),
            }
        }
        assert!(
            term_wz >= 0.40 - 1e-6,
            "terminal yaw align must clear RL deadband >= 0.40 rad/s, got {term_wz:.3}"
        );
        let done = planner.step(
            [1.67, 0.0, 0.44],
            0.5 * std::f64::consts::PI - 0.10,
            goal,
            2.32,
            &cfg,
            None,
        );
        assert!(matches!(done, ScanStepOutcome::Reached), "must reach once yaw error <= 0.15 rad");
    }
}

