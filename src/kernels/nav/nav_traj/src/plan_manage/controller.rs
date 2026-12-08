use std::f64::consts::PI;

use lingtu_nav_geom::bspline;

use super::{
    finite3, norm2, LtScanControllerOutput, LtScanControllerParams,
    LtScanControllerState, CONTROLLER_MAX_YAW_RATE_LIMIT,
};

// ============================================================================
// Closed-Loop Reference Tracking Law (`closed_loop_controller.cpp`)
// ============================================================================

#[derive(Clone, Debug, Default)]
struct OwnedBspline3D {
    controls: Vec<f64>,
    cols: usize,
    degree: usize,
    last_knot: usize,
    knots: Vec<f64>,
    uniform_step: f64,
    uniform_knots: bool,
}

impl OwnedBspline3D {
    fn new(controls: Vec<f64>, cols: usize, degree: usize, knots: Vec<f64>) -> Self {
        let last_knot = cols + degree;
        let (uniform_knots, uniform_step) = bspline::is_uniform_knots(&knots, degree, last_knot);
        Self {
            controls,
            cols,
            degree,
            last_knot,
            knots,
            uniform_step,
            uniform_knots,
        }
    }

    #[inline]
    fn eval_t(&self, time: f64) -> [f64; 3] {
        bspline::evaluate_de_boor_3d(
            &self.controls,
            self.cols,
            self.degree,
            self.last_knot,
            &self.knots,
            self.uniform_knots,
            self.uniform_step,
            time + self.knots[self.degree],
        )
    }

    fn derivative(&self) -> Self {
        let out_cols = self.cols - 1;
        let mut deriv_ctrl = vec![0.0_f64; 3 * out_cols];
        bspline::derivative_control_points(
            &self.controls,
            3,
            self.cols,
            self.degree,
            &self.knots,
            &mut deriv_ctrl,
        );
        let deriv_knots = self.knots[1..self.knots.len() - 1].to_vec();
        Self::new(deriv_ctrl, out_cols, self.degree - 1, deriv_knots)
    }
}

#[inline]
fn normalize_angle(mut angle: f64) -> f64 {
    while angle > PI {
        angle -= 2.0 * PI;
    }
    while angle < -PI {
        angle += 2.0 * PI;
    }
    angle
}

#[inline]
fn clamp_norm_2d(vx: f64, vy: f64, max_norm: f64) -> (f64, f64) {
    let n = norm2(vx, vy);
    if n <= max_norm || n < 1e-6 {
        (vx, vy)
    } else {
        (vx / n * max_norm, vy / n * max_norm)
    }
}

#[derive(Clone, Default)]
pub struct ClosedLoopControllerCore {
    receive_trajectory: bool,
    trajectory_id: i64,
    pos_traj: OwnedBspline3D,
    vel_traj: OwnedBspline3D,
    acc_traj: OwnedBspline3D,
    has_acceleration: bool,
    duration_s: f64,
    execution_time_s: f64,
    last_update_time_s: f64,
}

impl ClosedLoopControllerCore {
    pub fn reset(&mut self) {
        self.receive_trajectory = false;
        self.trajectory_id = 0;
        self.pos_traj = OwnedBspline3D::default();
        self.vel_traj = OwnedBspline3D::default();
        self.acc_traj = OwnedBspline3D::default();
        self.has_acceleration = false;
        self.duration_s = 0.0;
        self.execution_time_s = 0.0;
        self.last_update_time_s = 0.0;
    }

    #[inline]
    pub fn has_trajectory(&self) -> bool {
        self.receive_trajectory
    }

    #[inline]
    pub fn trajectory_id(&self) -> i64 {
        self.trajectory_id
    }

    #[allow(clippy::too_many_arguments)]
    pub fn set_trajectory(
        &mut self,
        controls_xyz: &[f64],
        cols: usize,
        knots: &[f64],
        order: i32,
        trajectory_id: i64,
        start_time_s: f64,
        now_s: f64,
    ) -> bool {
        if order < 1 {
            self.reset();
            return false;
        }
        let degree = order as usize;
        if cols <= degree
            || controls_xyz.len() != 3 * cols
            || knots.len() != cols + degree + 1
            || !controls_xyz.iter().all(|v| v.is_finite())
            || !knots.iter().all(|v| v.is_finite())
            || !now_s.is_finite()
            || !start_time_s.is_finite()
        {
            self.reset();
            return false;
        }

        let pos = OwnedBspline3D::new(controls_xyz.to_vec(), cols, degree, knots.to_vec());
        let duration = pos.knots[pos.last_knot - pos.degree] - pos.knots[pos.degree];
        if !duration.is_finite() || duration <= 0.0 {
            self.reset();
            return false;
        }
        let vel = pos.derivative();
        let has_acc = degree >= 2;
        let acc = if has_acc {
            vel.derivative()
        } else {
            OwnedBspline3D::default()
        };

        self.pos_traj = pos;
        self.vel_traj = vel;
        self.acc_traj = acc;
        self.has_acceleration = has_acc;
        self.duration_s = duration;
        self.trajectory_id = trajectory_id;
        self.execution_time_s = (now_s - start_time_s).clamp(0.0, duration);
        self.last_update_time_s = now_s;
        self.receive_trajectory = true;
        true
    }

    fn desired_yaw(&self, time: f64, current_yaw: f64, time_forward: f64) -> f64 {
        let dir = bspline::heading_direction_3d(
            &self.pos_traj.controls,
            self.pos_traj.cols,
            self.pos_traj.degree,
            self.pos_traj.last_knot,
            &self.pos_traj.knots,
            self.pos_traj.uniform_knots,
            self.pos_traj.uniform_step,
            &self.vel_traj.controls,
            self.vel_traj.cols,
            self.vel_traj.degree,
            self.vel_traj.last_knot,
            &self.vel_traj.knots,
            self.vel_traj.uniform_knots,
            self.vel_traj.uniform_step,
            time,
            time_forward,
        );
        if dir[0] * dir[0] + dir[1] * dir[1] == 0.0 {
            current_yaw
        } else {
            dir[1].atan2(dir[0])
        }
    }

    pub fn step(
        &mut self,
        state: &LtScanControllerState,
        params: &LtScanControllerParams,
    ) -> LtScanControllerOutput {
        let mut out = LtScanControllerOutput::default();
        if !self.receive_trajectory
            || !finite3(state.position)
            || !state.yaw.is_finite()
            || !state.now_s.is_finite()
            || (state.has_desired_heading != 0 && !state.desired_heading.is_finite())
            || (state.has_desired_yaw_rate != 0 && !state.desired_yaw_rate.is_finite())
        {
            return out;
        }

        let dt = (state.now_s - self.last_update_time_s).max(0.0);
        let eval_t = self.execution_time_s.min(self.duration_s);
        let mut desired_pos = self.pos_traj.eval_t(eval_t);
        let mut desired_vel = self.vel_traj.eval_t(eval_t);

        let desired_heading = if state.has_desired_heading != 0 {
            state.desired_heading
        } else {
            self.desired_yaw(eval_t, state.yaw, params.time_forward.max(0.0))
        };
        let yaw_error = if state.has_desired_yaw_rate != 0 {
            0.0
        } else {
            normalize_angle(desired_heading - state.yaw)
        };
        let yaw_limit = CONTROLLER_MAX_YAW_RATE_LIMIT.min(params.max_yaw_rate.max(0.0));
        let aligning = state.has_desired_yaw_rate == 0
            && yaw_error.abs() > params.heading_error_threshold.max(0.0);

        let mut yaw_ff = 0.0_f64;
        if self.has_acceleration
            && params.time_forward <= 0.0
            && state.has_desired_heading == 0
            && state.has_desired_yaw_rate == 0
            && !aligning
            && norm2(desired_vel[0], desired_vel[1]) > 0.03
        {
            let acc = self.acc_traj.eval_t(eval_t);
            let v_sq = desired_vel[0] * desired_vel[0] + desired_vel[1] * desired_vel[1];
            yaw_ff = (desired_vel[0] * acc[1] - desired_vel[1] * acc[0]) / v_sq;
        }
        let raw_wz = if state.has_desired_yaw_rate != 0 {
            state.desired_yaw_rate
        } else {
            params.yaw_gain.max(0.0) * yaw_error + yaw_ff
        };
        let yaw_cmd = raw_wz.clamp(-yaw_limit, yaw_limit);

        out.yaw_error = yaw_error;
        out.duration_s = self.duration_s;
        out.position_error_m = norm2(
            desired_pos[0] - state.position[0],
            desired_pos[1] - state.position[1],
        );
        out.execution_time_s = self.execution_time_s;
        let endpoint = self.pos_traj.eval_t(self.duration_s);
        out.end_distance = norm2(
            endpoint[0] - state.position[0],
            endpoint[1] - state.position[1],
        );

        if aligning {
            out.wz = yaw_cmd;
            out.execution_frozen = 1;
            self.last_update_time_s = state.now_s;
            return out;
        }

        self.execution_time_s = self.duration_s.min(self.execution_time_s + dt);
        self.last_update_time_s = state.now_s;

        desired_pos = self.pos_traj.eval_t(self.execution_time_s);
        desired_vel = self.vel_traj.eval_t(self.execution_time_s);

        let err_x = desired_pos[0] - state.position[0];
        let err_y = desired_pos[1] - state.position[1];
        let err_norm = norm2(err_x, err_y);
        out.position_error_m = err_norm;

        let pg = params.position_gain.max(0.0);
        let (wx, wy) = clamp_norm_2d(
            desired_vel[0] + pg * err_x,
            desired_vel[1] + pg * err_y,
            params.max_linear_speed.max(0.0),
        );
        let c = state.yaw.cos();
        let s = state.yaw.sin();
        let body_vx = c * wx + s * wy;
        let body_vy = -s * wx + c * wy;
        let max_vx = params.max_vx.max(0.0);
        let max_vy = params.max_vy.max(0.0);
        out.vx = body_vx.clamp(-max_vx, max_vx);
        out.vy = body_vy.clamp(-max_vy, max_vy);
        out.wz = yaw_cmd;
        out.execution_time_s = self.execution_time_s;

        if self.execution_time_s >= self.duration_s && err_norm < params.finish_distance.max(0.0) {
            out.vx = 0.0;
            out.vy = 0.0;
            out.wz = 0.0;
            out.finished = 1;
        }
        out
    }
}

