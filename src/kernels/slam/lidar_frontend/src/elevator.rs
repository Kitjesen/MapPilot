//! Elevator door detector, transport mode enter/exit covariance transitions,
//! vertical ZUPT with world<-odom continuity, and 5-phase self-exit FSM.

use std::collections::VecDeque;

use crate::esekf::{joseph_update, LtSlamEskfState, STATE_AZ, STATE_DIM, STATE_V, STATE_VZ, STATE_Z};
use crate::math::{mat3_mul, mat3_vec, quat_wxyz_to_rot, sub3, transpose3};

pub const LT_SLAM_ELEV_PHASE_IDLE: i32 = 0;
pub const LT_SLAM_ELEV_PHASE_ACCELERATING: i32 = 1;
pub const LT_SLAM_ELEV_PHASE_CONSTANT_SPEED: i32 = 2;
pub const LT_SLAM_ELEV_PHASE_DECELERATING: i32 = 3;
pub const LT_SLAM_ELEV_PHASE_STOP_CHECK: i32 = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamDoorConfig {
    pub filter_percent: f64,
    pub dist_threshold: f64,
    pub cooldown_time: f64,
    pub time_threshold: f64,
    pub entry_motion_m: f64,
    pub elevator_enable: u8,
    pub door_detector_enable: u8,
    pub _pad: [u8; 6],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamDoorOutput {
    pub filtered_max_distance: f64,
    pub trigger_enter: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamSelfExitConfig {
    pub waiting_zupt_vz_abs_thresh: f64,
    pub waiting_zupt_az_abs_thresh: f64,
    pub waiting_zupt_period_s: f64,
    pub elevator_enable: u8,
    pub zupt_enable: u8,
    pub waiting_zupt_enable: u8,
    pub self_exit_detector: u8,
    pub _pad: [u8; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamSelfExitFrame {
    pub timestamp: f64,
    pub acc_z: f64,
    pub vel_z: f64,
    pub state_az: f64,
    pub in_elevator: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamSelfExitOutput {
    pub debug_acc_z: f64,
    pub debug_vel_z: f64,
    pub debug_std_dev: f64,
    pub state: i32,
    pub stop_check_lidar_zupt_count: i32,
    pub apply_waiting_zupt: u8,
    pub stop_confirmed: u8,
    pub stop_check_confirmed: u8,
    pub _pad: [u8; 5],
}

// ============================================================================
// Elevator Door Detector & ESKF Transport Transitions
// ============================================================================

pub struct DoorDetector {
    last_door_timestamp: f64,
    door_closed_triggered: bool,
    door_low_dist_start_time: f64,
    door_entry_origin: [f64; 3],
    door_last_enter_trigger_time: f64,
    door_last_filtered_max_distance: f64,
    distances_sq: Vec<f64>,
}

impl Default for DoorDetector {
    fn default() -> Self {
        Self::new()
    }
}

impl DoorDetector {
    pub fn new() -> Self {
        Self {
            last_door_timestamp: f64::NEG_INFINITY,
            door_closed_triggered: false,
            door_low_dist_start_time: -1.0,
            door_entry_origin: [0.0; 3],
            door_last_enter_trigger_time: f64::NEG_INFINITY,
            door_last_filtered_max_distance: -1.0,
            distances_sq: Vec::new(),
        }
    }

    pub fn last_filtered_max_distance(&self) -> f64 {
        self.door_last_filtered_max_distance
    }

    /// Evaluate LiDAR enclosure range quantile and temporal entry hold.
    #[allow(clippy::too_many_arguments)]
    pub fn process(
        &mut self,
        points_xyz: &[f32],
        point_count: usize,
        timestamp: f64,
        state_p: [f64; 3],
        in_elevator: bool,
        elevator_trigger: bool,
        lidar_process_active: bool,
        cfg: &LtSlamDoorConfig,
    ) -> LtSlamDoorOutput {
        let mut out = LtSlamDoorOutput {
            filtered_max_distance: self.door_last_filtered_max_distance,
            trigger_enter: 0,
            _pad: [0; 7],
        };
        if cfg.elevator_enable == 0 || cfg.door_detector_enable == 0 || !lidar_process_active {
            return out;
        }

        self.distances_sq.clear();
        self.distances_sq.reserve(point_count);
        for i in 0..point_count {
            let x = points_xyz[i * 3];
            let y = points_xyz[i * 3 + 1];
            let z = points_xyz[i * 3 + 2];
            if x == 0.0 && y == 0.0 && z == 0.0 {
                continue;
            }
            let xd = x as f64;
            let yd = y as f64;
            let zd = z as f64;
            self.distances_sq.push(xd * xd + yd * yd + zd * zd);
        }
        if self.distances_sq.is_empty() {
            return out;
        }

        let n = self.distances_sq.len();
        let raw_idx = (n as f64) * (1.0 - cfg.filter_percent);
        let idx = if !raw_idx.is_finite() || raw_idx <= 0.0 {
            0
        } else if raw_idx >= (n as f64) {
            n - 1
        } else {
            raw_idx as usize
        };
        let (_, nth, _) = self.distances_sq.select_nth_unstable_by(idx, f64::total_cmp);
        let filtered_max_d = (*nth).sqrt();
        self.door_last_filtered_max_distance = filtered_max_d;
        out.filtered_max_distance = filtered_max_d;

        // Duplicate/out-of-order scans still update the diagnostic quantile,
        // but must not advance hold or cooldown timers.
        if self.last_door_timestamp.is_finite() && timestamp <= self.last_door_timestamp {
            return out;
        }
        self.last_door_timestamp = timestamp;

        let door_closed_like = filtered_max_d > 0.1 && filtered_max_d < cfg.dist_threshold;
        if !in_elevator && !elevator_trigger {
            if (timestamp - self.door_last_enter_trigger_time) < cfg.cooldown_time {
                return out;
            }
            if door_closed_like {
                let dp = sub3(state_p, self.door_entry_origin);
                let excursion = (dp[0] * dp[0] + dp[1] * dp[1] + dp[2] * dp[2]).sqrt();
                if self.door_low_dist_start_time < 0.0 || excursion > cfg.entry_motion_m {
                    self.door_low_dist_start_time = timestamp;
                    self.door_entry_origin = state_p;
                }
                if !self.door_closed_triggered
                    && (timestamp - self.door_low_dist_start_time) >= cfg.time_threshold
                {
                    out.trigger_enter = 1;
                    self.door_closed_triggered = true;
                    self.door_last_enter_trigger_time = timestamp;
                }
            } else {
                self.door_low_dist_start_time = -1.0;
                self.door_closed_triggered = false;
            }
        }
        out
    }

    /// Enter elevator transport mode and consume the active closed-door episode.
    pub fn mode_enter(&mut self, state: &mut LtSlamEskfState) {
        self.door_closed_triggered = true;
        self.door_low_dist_start_time = -1.0;
        state.z = 0.0;
        state.vz = 0.0;
        state.az = 0.0;
        state.in_elevator = 1;
        reset_elevator_cov_block(&mut state.cov, 1.0e-4, 1.0e-4, 1.0e-3);
    }
}

fn reset_elevator_cov_block(cov: &mut [f64; STATE_DIM * STATE_DIM], vz_z: f64, vz_v: f64, vz_a: f64) {
    for r in 0..STATE_DIM {
        for c in 0..STATE_DIM {
            if r >= STATE_Z || c >= STATE_Z {
                cov[r * STATE_DIM + c] = 0.0;
            }
        }
    }
    cov[STATE_Z * STATE_DIM + STATE_Z] = vz_z;
    cov[STATE_VZ * STATE_DIM + STATE_VZ] = vz_v;
    cov[STATE_AZ * STATE_DIM + STATE_AZ] = vz_a;
    symmetrize_cov(cov);
}

fn symmetrize_cov(cov: &mut [f64; STATE_DIM * STATE_DIM]) {
    for r in 0..STATE_DIM {
        for c in (r + 1)..STATE_DIM {
            let avg = 0.5 * (cov[r * STATE_DIM + c] + cov[c * STATE_DIM + r]);
            cov[r * STATE_DIM + c] = avg;
            cov[c * STATE_DIM + r] = avg;
        }
    }
}

/// Exit elevator transport mode: fold transport displacement and velocity into
/// the robot state, propagate `J * P * J^T` for `v.z += vz`, and reset the
/// elevator covariance block.
pub fn mode_exit(state: &mut LtSlamEskfState) {
    let vz_row = STATE_V + 2;
    // Left-multiply by J (I with J[vz_row, STATE_VZ] = 1): row[vz_row] += row[STATE_VZ].
    for c in 0..STATE_DIM {
        state.cov[vz_row * STATE_DIM + c] += state.cov[STATE_VZ * STATE_DIM + c];
    }
    // Right-multiply by J^T: col[vz_row] += col[STATE_VZ].
    for r in 0..STATE_DIM {
        state.cov[r * STATE_DIM + vz_row] += state.cov[r * STATE_DIM + STATE_VZ];
    }

    state.p[2] += state.z;
    state.v[2] += state.vz;
    state.z = 0.0;
    state.vz = 0.0;
    state.az = 0.0;
    state.in_elevator = 0;
    reset_elevator_cov_block(&mut state.cov, 1.0e-4, 1.0e-3, 1.0e-2);
}

/// Apply 2D vertical ZUPT (`vz = 0`, `az = 0`) via Joseph-form ESKF update and
/// carry the resulting world-pose correction into `world_from_odom`.
pub fn apply_zupt_z(
    state: &mut LtSlamEskfState,
    world_from_odom_col_major: Option<&mut [f64; 16]>,
) -> Result<(), &'static str> {
    let r_before = quat_wxyz_to_rot(state.q_wxyz).ok_or("invalid state quaternion")?;
    let t_before = [state.p[0], state.p[1], state.p[2] + state.z];

    let mut h = [0.0_f64; 2 * STATE_DIM];
    h[STATE_VZ] = 1.0;
    h[STATE_DIM + STATE_AZ] = 1.0;
    let r_vec = [-state.vz, -state.az];
    let r_cov = [1.0e-5, 0.0, 0.0, 1.0e-4];
    joseph_update(state, 2, &h, &r_vec, &r_cov)?;

    if let Some(wo) = world_from_odom_col_major {
        let r_after = quat_wxyz_to_rot(state.q_wxyz).ok_or("invalid updated quaternion")?;
        let t_after = [state.p[0], state.p[1], state.p[2] + state.z];
        let r_delta = mat3_mul(&r_after, &transpose3(&r_before));
        let t_delta = sub3(t_after, mat3_vec(&r_delta, t_before));

        let mut r_wo = [[0.0_f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                r_wo[r][c] = wo[c * 4 + r];
            }
        }
        let t_wo = [wo[12], wo[13], wo[14]];
        let r_new = mat3_mul(&r_delta, &r_wo);
        let rt_wo = mat3_vec(&r_delta, t_wo);
        let t_new = [
            rt_wo[0] + t_delta[0],
            rt_wo[1] + t_delta[1],
            rt_wo[2] + t_delta[2],
        ];
        for r in 0..3 {
            for c in 0..3 {
                wo[c * 4 + r] = r_new[r][c];
            }
            wo[12 + r] = t_new[r];
        }
        wo[3] = 0.0;
        wo[7] = 0.0;
        wo[11] = 0.0;
        wo[15] = 1.0;
    }
    Ok(())
}

// ============================================================================
// Elevator Self-Exit State Machine
// ============================================================================

struct WindowVariance {
    win_size: usize,
    sum: f64,
    sq_sum: f64,
    hist: VecDeque<f64>,
}

impl WindowVariance {
    fn new(win_size: usize) -> Self {
        let cap = win_size.max(1);
        Self {
            win_size: cap,
            sum: 0.0,
            sq_sum: 0.0,
            hist: VecDeque::with_capacity(cap + 1),
        }
    }

    fn update(&mut self, value: f64) -> f64 {
        self.hist.push_back(value);
        self.sum += value;
        self.sq_sum += value * value;
        if self.hist.len() > self.win_size {
            if let Some(oldest) = self.hist.pop_front() {
                self.sum -= oldest;
                self.sq_sum -= oldest * oldest;
            }
        }
        if self.hist.len() == self.win_size {
            let n = self.win_size as f64;
            let mean = self.sum / n;
            let variance = (self.sq_sum / n) - (mean * mean);
            variance.max(0.0)
        } else {
            0.0
        }
    }

    fn full(&self) -> bool {
        self.hist.len() == self.win_size
    }

    fn clear(&mut self) {
        self.sum = 0.0;
        self.sq_sum = 0.0;
        self.hist.clear();
    }
}

pub struct SelfExitMachine {
    phase: i32,
    stop_check_lidar_zupt_count: i32,
    stop_check_confirmed: bool,
    low_var_hold_s: f64,
    waiting_quiet_hold_s: f64,
    last_exit_eval_time: f64,
    last_waiting_zupt_time: f64,
    rolling_var: WindowVariance,
    acc_z_hist: VecDeque<f64>,
    acc_z_sum: f64,
    acc_z_win: usize,
    debug_acc_z: f64,
    debug_vel_z: f64,
    debug_std_dev: f64,
    debug_state: i32,
}

impl SelfExitMachine {
    pub fn new(window_size: usize) -> Self {
        let acc_z_win = (window_size / 15).clamp(5, 20);
        Self {
            phase: LT_SLAM_ELEV_PHASE_IDLE,
            stop_check_lidar_zupt_count: 0,
            stop_check_confirmed: false,
            low_var_hold_s: 0.0,
            waiting_quiet_hold_s: 0.0,
            last_exit_eval_time: -1.0,
            last_waiting_zupt_time: f64::NEG_INFINITY,
            rolling_var: WindowVariance::new(window_size),
            acc_z_hist: VecDeque::with_capacity(acc_z_win + 1),
            acc_z_sum: 0.0,
            acc_z_win,
            debug_acc_z: 0.0,
            debug_vel_z: 0.0,
            debug_std_dev: 0.0,
            debug_state: LT_SLAM_ELEV_PHASE_IDLE,
        }
    }

    pub fn snapshot(&self, apply_waiting_zupt: bool, stop_confirmed: bool) -> LtSlamSelfExitOutput {
        LtSlamSelfExitOutput {
            debug_acc_z: self.debug_acc_z,
            debug_vel_z: self.debug_vel_z,
            debug_std_dev: self.debug_std_dev,
            state: self.debug_state,
            stop_check_lidar_zupt_count: self.stop_check_lidar_zupt_count,
            apply_waiting_zupt: u8::from(apply_waiting_zupt),
            stop_confirmed: u8::from(stop_confirmed),
            stop_check_confirmed: u8::from(self.stop_check_confirmed),
            _pad: [0; 5],
        }
    }

    pub fn set_stop_check_lidar_zupt_count(&mut self, count: i32) {
        self.stop_check_lidar_zupt_count = count;
    }

    pub fn invalidate_imu_continuity(&mut self) -> LtSlamSelfExitOutput {
        self.low_var_hold_s = 0.0;
        self.waiting_quiet_hold_s = 0.0;
        self.stop_check_lidar_zupt_count = 0;
        self.stop_check_confirmed = false;
        self.last_waiting_zupt_time = f64::NEG_INFINITY;
        self.last_exit_eval_time = -1.0;
        self.rolling_var.clear();
        self.acc_z_hist.clear();
        self.acc_z_sum = 0.0;
        self.debug_std_dev = 0.0;
        self.debug_state = self.phase;
        self.snapshot(false, false)
    }

    pub fn reset(&mut self) -> LtSlamSelfExitOutput {
        self.phase = LT_SLAM_ELEV_PHASE_IDLE;
        self.stop_check_lidar_zupt_count = 0;
        self.stop_check_confirmed = false;
        self.low_var_hold_s = 0.0;
        self.waiting_quiet_hold_s = 0.0;
        self.last_exit_eval_time = -1.0;
        self.last_waiting_zupt_time = f64::NEG_INFINITY;
        self.rolling_var.clear();
        self.acc_z_hist.clear();
        self.acc_z_sum = 0.0;
        self.debug_acc_z = 0.0;
        self.debug_vel_z = 0.0;
        self.debug_std_dev = 0.0;
        self.debug_state = LT_SLAM_ELEV_PHASE_IDLE;
        self.snapshot(false, false)
    }

    pub fn process(
        &mut self,
        frame: &LtSlamSelfExitFrame,
        cfg: &LtSlamSelfExitConfig,
    ) -> LtSlamSelfExitOutput {
        if cfg.elevator_enable == 0 {
            return self.reset();
        }
        if self.last_exit_eval_time >= 0.0 && frame.timestamp <= self.last_exit_eval_time {
            return self.snapshot(false, false);
        }

        let eval_dt = if self.last_exit_eval_time > 0.0 {
            frame.timestamp - self.last_exit_eval_time
        } else {
            0.0
        };
        self.last_exit_eval_time = frame.timestamp;

        let variance_window_was_full = self.rolling_var.full();
        self.debug_acc_z = frame.acc_z;
        self.debug_vel_z = frame.vel_z;
        self.debug_std_dev = self.rolling_var.update(frame.vel_z);
        self.acc_z_hist.push_back(frame.acc_z);
        self.acc_z_sum += frame.acc_z;
        if self.acc_z_hist.len() > self.acc_z_win {
            if let Some(oldest) = self.acc_z_hist.pop_front() {
                self.acc_z_sum -= oldest;
            }
        }
        let mean_acc_z = self.acc_z_sum / (self.acc_z_hist.len().max(1) as f64);

        if frame.in_elevator == 0 {
            self.phase = LT_SLAM_ELEV_PHASE_IDLE;
            self.low_var_hold_s = 0.0;
            self.waiting_quiet_hold_s = 0.0;
            self.stop_check_lidar_zupt_count = 0;
            self.stop_check_confirmed = false;
            self.last_waiting_zupt_time = f64::NEG_INFINITY;
            self.debug_state = self.phase;
            return self.snapshot(false, false);
        }

        let waiting_like = frame.vel_z.abs() < cfg.waiting_zupt_vz_abs_thresh
            && frame.state_az.abs() < cfg.waiting_zupt_az_abs_thresh;

        // Require sustained quietness across vel_z, state_az, mean world acc_z, and
        // rolling variance so liftoff vibration zero-crossings cannot falsely fire ZUPT.
        const WAITING_ZUPT_QUIET_HOLD_S: f64 = 0.5;
        let acc_z_thresh = cfg.waiting_zupt_az_abs_thresh.max(0.15);
        let waiting_quiet = waiting_like
            && mean_acc_z.abs() < acc_z_thresh
            && (!self.rolling_var.full() || self.debug_std_dev < 0.01);
        if self.phase == LT_SLAM_ELEV_PHASE_IDLE && waiting_quiet {
            self.waiting_quiet_hold_s += eval_dt.max(0.0);
        } else {
            self.waiting_quiet_hold_s = 0.0;
        }

        let mut apply_waiting_zupt = false;
        if cfg.zupt_enable != 0
            && cfg.waiting_zupt_enable != 0
            && self.phase == LT_SLAM_ELEV_PHASE_IDLE
            && waiting_quiet
            && self.waiting_quiet_hold_s >= WAITING_ZUPT_QUIET_HOLD_S
            && (frame.timestamp - self.last_waiting_zupt_time) >= cfg.waiting_zupt_period_s
        {
            apply_waiting_zupt = true;
            self.last_waiting_zupt_time = frame.timestamp;
        }
        if cfg.self_exit_detector == 0 {
            return self.snapshot(apply_waiting_zupt, false);
        }

        if !self.rolling_var.full() {
            self.debug_state = self.phase;
            return self.snapshot(apply_waiting_zupt, false);
        }

        const VEL_THRESH: f64 = 0.2;
        const STOP_VEL_PROTECT: f64 = 0.5;
        const STD_HIGH: f64 = 0.01;
        const STD_LOW: f64 = 0.01;
        const CONFIRM_HOLD_S: f64 = 1.5;

        let abs_vel = frame.vel_z.abs();
        let current_std = self.debug_std_dev;
        let mut stop_confirmed = false;

        // After an IMU gap, if the first rebuilt window during an active ride
        // is already waiting-like, resume at STOP_CHECK for a fresh 1.5 s hold.
        if !variance_window_was_full
            && self.phase != LT_SLAM_ELEV_PHASE_IDLE
            && current_std < STD_LOW
            && waiting_like
        {
            self.phase = LT_SLAM_ELEV_PHASE_STOP_CHECK;
            self.low_var_hold_s = 0.0;
            self.stop_check_lidar_zupt_count = 0;
            self.stop_check_confirmed = false;
        }

        match self.phase {
            LT_SLAM_ELEV_PHASE_IDLE => {
                if abs_vel > VEL_THRESH && current_std > STD_HIGH {
                    self.phase = LT_SLAM_ELEV_PHASE_ACCELERATING;
                }
            }
            LT_SLAM_ELEV_PHASE_ACCELERATING => {
                if abs_vel > VEL_THRESH && current_std < STD_LOW {
                    self.phase = LT_SLAM_ELEV_PHASE_CONSTANT_SPEED;
                }
            }
            LT_SLAM_ELEV_PHASE_CONSTANT_SPEED => {
                if current_std > STD_HIGH {
                    self.phase = LT_SLAM_ELEV_PHASE_DECELERATING;
                }
            }
            LT_SLAM_ELEV_PHASE_DECELERATING => {
                if current_std < STD_LOW && abs_vel < STOP_VEL_PROTECT {
                    self.phase = LT_SLAM_ELEV_PHASE_STOP_CHECK;
                    self.low_var_hold_s = 0.0;
                    self.stop_check_lidar_zupt_count = 0;
                    self.stop_check_confirmed = false;
                }
            }
            LT_SLAM_ELEV_PHASE_STOP_CHECK => {
                if current_std < STD_LOW && abs_vel < STOP_VEL_PROTECT {
                    if variance_window_was_full {
                        self.low_var_hold_s += eval_dt;
                    }
                    if self.low_var_hold_s >= CONFIRM_HOLD_S && !self.stop_check_confirmed {
                        self.stop_check_confirmed = true;
                        self.stop_check_lidar_zupt_count = 0;
                        stop_confirmed = true;
                    }
                } else {
                    self.low_var_hold_s = 0.0;
                    self.stop_check_confirmed = false;
                    self.stop_check_lidar_zupt_count = 0;
                    if current_std > STD_HIGH {
                        self.phase = LT_SLAM_ELEV_PHASE_DECELERATING;
                    }
                }
            }
            _ => {}
        }

        self.debug_state = self.phase;
        self.snapshot(apply_waiting_zupt, stop_confirmed)
    }
}
