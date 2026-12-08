use std::f64::consts::PI;

use lingtu_nav_geom::bspline::{derivative_control_points, evaluate_de_boor_3d, heading_direction_3d};

use super::{linear_speed, LtNavTwist, FOLLOWER_MAX_YAW_RATE_LIMIT, FOLLOWER_SPEED_EPSILON};

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtNavFollowerParams {
    pub time_forward: f64,
    pub heading_error_threshold: f64,
    pub position_gain: f64,
    pub yaw_gain: f64,
    pub max_linear_speed: f64,
    pub max_vx: f64,
    pub max_vy: f64,
    pub max_yaw_rate: f64,
    pub finish_distance: f64,
}

impl Default for LtNavFollowerParams {
    fn default() -> Self {
        Self {
            time_forward: 0.8,
            heading_error_threshold: 0.8,
            position_gain: 0.8,
            yaw_gain: 1.5,
            max_linear_speed: 1.0,
            max_vx: 1.0,
            max_vy: 1.0,
            max_yaw_rate: 0.8,
            finish_distance: 0.15,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerState {
    pub pos_x: f64,
    pub pos_y: f64,
    pub pos_z: f64,
    pub yaw: f64,
    pub now_s: f64,
    pub desired_heading: f64,
    pub desired_yaw_rate: f64,
    pub has_desired_heading: u8,
    pub has_desired_yaw_rate: u8,
    pub safety_stop: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerTracking {
    pub trajectory_id: i64,
    pub execution_time_s: f64,
    pub duration_s: f64,
    pub position_error_m: f64,
    pub heading_error_rad: f64,
    pub end_distance_m: f64,
    pub speed_limit_mps: f64,
    pub sample_time_s: f64,
    pub active: u8,
    pub execution_frozen: u8,
    pub finished: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerOutput {
    pub cmd: LtNavTwist,
    pub direction_error: f64,
    pub end_distance: f64,
    pub tracking: LtNavFollowerTracking,
    pub can_accelerate: u8,
    pub execution_frozen: u8,
    pub finished: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtNavFollowerDiagnostics {
    pub linear_speed: f64,
    pub tracking: LtNavFollowerTracking,
    pub active: u8,
    pub forward: u8,
}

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
        let mut uniform_knots = false;
        let mut uniform_step = 0.0;
        if knots.len() >= 2 && last_knot >= 2 * degree && knots.len() > last_knot {
            let step = knots[1] - knots[0];
            if step.is_finite() && step > 0.0 {
                let tol = 1e-12 * step.max(1.0);
                let mut is_uniform = true;
                for w in knots.windows(2).skip(1) {
                    if ((w[1] - w[0]) - step).abs() > tol {
                        is_uniform = false;
                        break;
                    }
                }
                if is_uniform {
                    uniform_step = step;
                    uniform_knots = true;
                }
            }
        }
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
        evaluate_de_boor_3d(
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
        derivative_control_points(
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
fn normalize_angle_loop(mut angle: f64) -> f64 {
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
    let norm = vx.hypot(vy);
    if norm <= max_norm || norm < 1e-6 {
        (vx, vy)
    } else {
        (vx / norm * max_norm, vy / norm * max_norm)
    }
}

#[derive(Default)]
pub struct SplineFollower {
    has_trajectory: bool,
    trajectory_id: i64,
    pos_spline: OwnedBspline3D,
    vel_spline: OwnedBspline3D,
    acc_spline: OwnedBspline3D,
    has_acceleration: bool,
    endpoint: [f64; 3],
    duration_s: f64,
    execution_time_s: f64,
    last_update_time_s: f64,
    last_command: LtNavTwist,
    tracking: LtNavFollowerTracking,
}

impl SplineFollower {
    pub fn reset(&mut self) {
        self.has_trajectory = false;
        self.trajectory_id = 0;
        self.pos_spline = OwnedBspline3D::default();
        self.vel_spline = OwnedBspline3D::default();
        self.acc_spline = OwnedBspline3D::default();
        self.has_acceleration = false;
        self.endpoint = [0.0; 3];
        self.duration_s = 0.0;
        self.execution_time_s = 0.0;
        self.last_update_time_s = 0.0;
        self.last_command = LtNavTwist::default();
        self.tracking = LtNavFollowerTracking::default();
    }

    pub fn stop_linear(&mut self) {
        self.last_command = LtNavTwist::default();
        self.tracking.execution_frozen = 1;
    }

    #[inline]
    pub fn has_trajectory(&self) -> bool {
        self.has_trajectory
    }

    #[inline]
    pub fn trajectory_id(&self) -> i64 {
        self.trajectory_id
    }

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
            self.reset_controller_only();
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
            self.reset_controller_only();
            return false;
        }

        let pos = OwnedBspline3D::new(controls_xyz.to_vec(), cols, degree, knots.to_vec());
        let duration = pos.knots[pos.last_knot - pos.degree] - pos.knots[pos.degree];
        if !duration.is_finite() || duration <= 0.0 {
            self.reset_controller_only();
            return false;
        }
        let vel = pos.derivative();
        let has_acc = degree >= 2;
        let acc = if has_acc {
            vel.derivative()
        } else {
            OwnedBspline3D::default()
        };
        let endpoint = pos.eval_t(duration);

        self.pos_spline = pos;
        self.vel_spline = vel;
        self.acc_spline = acc;
        self.has_acceleration = has_acc;
        self.endpoint = endpoint;
        self.duration_s = duration;
        self.trajectory_id = trajectory_id;
        self.execution_time_s = (now_s - start_time_s).clamp(0.0, duration);
        self.last_update_time_s = now_s;
        self.has_trajectory = true;
        true
    }

    fn reset_controller_only(&mut self) {
        self.has_trajectory = false;
        self.trajectory_id = 0;
        self.pos_spline = OwnedBspline3D::default();
        self.vel_spline = OwnedBspline3D::default();
        self.acc_spline = OwnedBspline3D::default();
        self.has_acceleration = false;
        self.endpoint = [0.0; 3];
        self.duration_s = 0.0;
        self.execution_time_s = 0.0;
        self.last_update_time_s = 0.0;
    }

    fn desired_yaw(&self, time: f64, current_yaw: f64, time_forward: f64) -> f64 {
        let dir = heading_direction_3d(
            &self.pos_spline.controls,
            self.pos_spline.cols,
            self.pos_spline.degree,
            self.pos_spline.last_knot,
            &self.pos_spline.knots,
            self.pos_spline.uniform_knots,
            self.pos_spline.uniform_step,
            &self.vel_spline.controls,
            self.vel_spline.cols,
            self.vel_spline.degree,
            self.vel_spline.last_knot,
            &self.vel_spline.knots,
            self.vel_spline.uniform_knots,
            self.vel_spline.uniform_step,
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
        state: &LtNavFollowerState,
        params: &LtNavFollowerParams,
    ) -> LtNavFollowerOutput {
        let mut out = LtNavFollowerOutput::default();
        if !self.has_trajectory
            || !state.pos_x.is_finite()
            || !state.pos_y.is_finite()
            || !state.pos_z.is_finite()
            || !state.yaw.is_finite()
            || !state.now_s.is_finite()
            || (state.has_desired_heading != 0 && !state.desired_heading.is_finite())
            || (state.has_desired_yaw_rate != 0 && !state.desired_yaw_rate.is_finite())
        {
            return out;
        }

        let dt = (state.now_s - self.last_update_time_s).max(0.0);
        let eval_t = self.execution_time_s.min(self.duration_s);
        let mut desired_pos = self.pos_spline.eval_t(eval_t);
        let mut desired_vel = self.vel_spline.eval_t(eval_t);

        let desired_heading = if state.has_desired_heading != 0 {
            state.desired_heading
        } else if state.has_desired_yaw_rate != 0 {
            state.yaw
        } else {
            self.desired_yaw(eval_t, state.yaw, params.time_forward.max(0.0))
        };
        let yaw_error = if state.has_desired_yaw_rate != 0 {
            0.0
        } else {
            normalize_angle_loop(desired_heading - state.yaw)
        };
        let yaw_limit = FOLLOWER_MAX_YAW_RATE_LIMIT.min(params.max_yaw_rate.max(0.0));
        let aligning = state.has_desired_yaw_rate == 0
            && yaw_error.abs() > params.heading_error_threshold.max(0.0);
        let mut yaw_ff = 0.0_f64;
        if self.has_acceleration
            && params.time_forward <= 0.0
            && state.has_desired_heading == 0
            && state.has_desired_yaw_rate == 0
            && !aligning
            && desired_vel[0].hypot(desired_vel[1]) > 0.03
        {
            let acc = self.acc_spline.eval_t(eval_t);
            let v_sq = desired_vel[0] * desired_vel[0] + desired_vel[1] * desired_vel[1];
            yaw_ff = (desired_vel[0] * acc[1] - desired_vel[1] * acc[0]) / v_sq;
        }
        let raw_wz = if state.has_desired_yaw_rate != 0 {
            state.desired_yaw_rate
        } else {
            params.yaw_gain.max(0.0) * yaw_error + yaw_ff
        };
        let yaw_cmd = raw_wz.clamp(-yaw_limit, yaw_limit);

        let mut pos_err_m = (desired_pos[0] - state.pos_x).hypot(desired_pos[1] - state.pos_y);
        let end_dist = (self.endpoint[0] - state.pos_x).hypot(self.endpoint[1] - state.pos_y);

        let mut cmd = LtNavTwist::default();
        let mut execution_frozen = false;
        let mut finished = false;
        if aligning {
            cmd.wz = yaw_cmd;
            execution_frozen = true;
            self.last_update_time_s = state.now_s;
        } else {
            self.execution_time_s = self.duration_s.min(self.execution_time_s + dt);
            self.last_update_time_s = state.now_s;

            desired_pos = self.pos_spline.eval_t(self.execution_time_s);
            desired_vel = self.vel_spline.eval_t(self.execution_time_s);

            let err_x = desired_pos[0] - state.pos_x;
            let err_y = desired_pos[1] - state.pos_y;
            pos_err_m = err_x.hypot(err_y);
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
            cmd.vx = body_vx.clamp(-max_vx, max_vx);
            cmd.vy = body_vy.clamp(-max_vy, max_vy);
            cmd.wz = yaw_cmd;

            if self.execution_time_s >= self.duration_s
                && pos_err_m < params.finish_distance.max(0.0)
            {
                cmd = LtNavTwist::default();
                finished = true;
            }
        }

        if state.safety_stop >= 1 {
            cmd.vx = 0.0;
            cmd.vy = 0.0;
            execution_frozen = true;
            if state.safety_stop >= 2 {
                cmd.wz = 0.0;
            }
        }

        let tracking = LtNavFollowerTracking {
            trajectory_id: self.trajectory_id,
            execution_time_s: self.execution_time_s,
            duration_s: self.duration_s,
            position_error_m: pos_err_m,
            heading_error_rad: yaw_error,
            end_distance_m: end_dist,
            speed_limit_mps: params.max_linear_speed,
            sample_time_s: state.now_s,
            active: u8::from(self.has_trajectory),
            execution_frozen: u8::from(execution_frozen),
            finished: u8::from(finished),
        };
        self.last_command = cmd;
        self.tracking = tracking;

        out.cmd = cmd;
        out.direction_error = yaw_error;
        out.end_distance = end_dist;
        out.tracking = tracking;
        out.execution_frozen = u8::from(execution_frozen);
        out.finished = u8::from(finished);
        out.can_accelerate = u8::from(linear_speed(cmd) > FOLLOWER_SPEED_EPSILON);
        out
    }

    pub fn diagnostics(&self) -> LtNavFollowerDiagnostics {
        LtNavFollowerDiagnostics {
            linear_speed: linear_speed(self.last_command),
            tracking: self.tracking,
            active: u8::from(self.has_trajectory),
            forward: u8::from(self.last_command.vx >= 0.0),
        }
    }
}

// ============================================================================
// Command Safety & Final Braking-Scale Decision Math
// ============================================================================

