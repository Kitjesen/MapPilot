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

#[derive(Clone, Copy, Debug)]
pub(crate) struct QuadrupedTrackLimits {
    pub max_speed_mps: f64,
    pub max_vy_mps: f64,
    pub max_yaw_rate_rad_s: f64,
    pub min_speed_mps: f64,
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
    pub rolling_target: bool,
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
    Ready(Box<PlannedSpline>),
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
                            false,
                            false,
                        ) {
                            Ok(Some(planned)) => ScanWorkerOutcome::Ready(Box::new(planned)),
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
    rolling_target: bool,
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
            rolling_target: false,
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
        self.rolling_target = false;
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
        self.rolling_target = planned.rolling_target;
        self.goal_yaw = planned.goal_yaw;
        self.align_terminal_yaw = planned.align_terminal_yaw;
        if planned.rolling_target || !planned.align_terminal_yaw || planned.goal_yaw.is_none() {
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
            false,
            false,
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
        self.check_active_collision_with_predictions(grid, pos, yaw, now_s, false)
    }

    /// 20 Hz future-collision check along the executing spline, optionally checking predicted volumes.
    pub(crate) fn check_active_collision_with_predictions(
        &mut self,
        grid: &ScanGridView<'_>,
        pos: [f64; 3],
        yaw: f64,
        now_s: f64,
        check_predictions: bool,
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
        let dynamic_horizon_s = if check_predictions { -1.0 } else { 0.0 };
        let res = grid.check_bspline_trajectory(
            pos_traj,
            vel_traj,
            start_t,
            self.duration_s,
            0.02,
            two_thirds,
            true,
            check_predictions,
            dynamic_horizon_s,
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
        let vmax = speed_limit
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|v| v.min(cfg.max_speed_mps))
            .unwrap_or(cfg.max_speed_mps)
            .max(0.0);
        self.step_with_limits(
            pos,
            yaw,
            goal_xyz,
            now_s,
            cfg,
            QuadrupedTrackLimits {
                max_speed_mps: vmax,
                max_vy_mps: 0.30,
                max_yaw_rate_rad_s: cfg.max_yaw_rate_rad_s.max(0.0),
                min_speed_mps: cfg.min_speed_mps.max(0.0),
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step_with_limits(
        &mut self,
        pos: [f64; 3],
        yaw: f64,
        goal_xyz: [f64; 3],
        now_s: f64,
        cfg: &NavdConfig,
        limits: QuadrupedTrackLimits,
    ) -> ScanStepOutcome {
        if !self.has_trajectory() {
            self.cmd_shaper.reset();
            return ScanStepOutcome::NoSpline;
        }

        let d_goal_xy = (goal_xyz[0] - pos[0]).hypot(goal_xyz[1] - pos[1]);
        let d_goal_z = (goal_xyz[2] - pos[2]).abs();
        let wmax = limits.max_yaw_rate_rad_s.max(0.0);
        let vmax = limits.max_speed_mps.max(0.0);

        // Point-goal arrival precedes spline endpoint (matches UPSTREAM.md 2026-11-09).
        // Latch terminal alignment with 18 cm hysteresis once inside `acceptance_radius_m`
        // so normal 2–4 cm quadruped stepping drift during in-place spin never chatters.
        let in_goal_zone = !self.rolling_target
            && d_goal_xy <= self.acceptance_radius_m
            && d_goal_z <= self.height_tolerance_m;
        let stay_terminal = !self.rolling_target
            && self.terminal_aligning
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
                            limits.min_speed_mps,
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

        let stop_at_end = !self.rolling_target && finished;
        let raw_twist = if stop_at_end {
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
            let vy_lim = 0.30_f64.min(limits.max_vy_mps.max(0.0));
            let mut vy = (1.35 * body_ct_y + 0.25 * v_des * dir_by).clamp(-vy_lim, vy_lim) * align_scale;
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
            && ((finished
                && (self.rolling_target
                    || d_goal_xy > self.acceptance_radius_m
                    || d_goal_z > self.height_tolerance_m))
                || (normal_cooldown_ok
                    && ((!self.is_final_segment
                        && traveled_xy >= REPLAN_DISTANCE_M
                        && (self.rolling_target || d_goal_xy > 0.60))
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
            limits.min_speed_mps,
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
                        meas_spd.clamp(0.25_f64.min(cap), cap)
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


mod spline;
use spline::*;

#[cfg(test)]
mod tests;
