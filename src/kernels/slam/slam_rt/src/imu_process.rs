#![forbid(unsafe_code)]

//! IMU static initialization, acceleration scaling, gyro spike filtering,
//! ESKF ring-buffer propagation, and scan-interval pose interpolation.
//!
//! Ported from `src/localization/ltlio/detail/IMUProcess.{h,cpp}` and
//! `src/localization/ltlio/frontend.cpp` directly over `lingtu_slam_core::esekf`.

use std::collections::VecDeque;

use lingtu_slam_core::deskew::LtSlamImuPose;
use lingtu_slam_core::esekf::{
    predict, quat_normalize, LtSlamEskfNoise, LtSlamEskfState, STATE_AZ, STATE_BA, STATE_BW,
    STATE_DIM, STATE_G, STATE_P, STATE_R, STATE_V, STATE_VZ, STATE_Z,
};
use lingtu_slam_core::math::{
    add3, cross3, dot3, mat3_vec, norm3, quat_wxyz_to_rot, scale3, sub3,
};

pub const DEFAULT_IMU_BUFFER_LEN: usize = 1000;
pub const DEFAULT_GRAVITY_NORM: f64 = 9.80665;
pub const DEFAULT_MAX_IMU_GAP_S: f64 = 0.25;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RawImu {
    pub stamp_s: f64,
    pub acc: [f64; 3],
    pub gyr: [f64; 3],
}

#[derive(Clone, Copy, Debug)]
pub struct ImuConfig {
    pub imu_init_samples: usize,
    pub acc_scale: f64,
    pub static_acc_thresh: f64,
    pub static_gyro_thresh: f64,
    pub gyro_spike_thresh_rad_s: f64,
    /// Reject IMU propagation steps larger than this gap (seconds) to prevent ESKF blowup.
    pub max_imu_gap_s: f64,
    pub buffer_capacity: usize,
    pub noise: LtSlamEskfNoise,
}

impl Default for ImuConfig {
    fn default() -> Self {
        Self {
            imu_init_samples: 100,
            acc_scale: 1.0,
            static_acc_thresh: 0.0,
            static_gyro_thresh: 0.0,
            gyro_spike_thresh_rad_s: 10.0,
            max_imu_gap_s: DEFAULT_MAX_IMU_GAP_S,
            buffer_capacity: DEFAULT_IMU_BUFFER_LEN,
            // Match FAST-LIO2 Mid-360 / LtSlamEskfNoise defaults (acc=5e-4, gyro=5e-4, ba_rw=5e-7, bw_rw=5e-7).
            noise: LtSlamEskfNoise::default(),
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct ImuBufferEntry {
    state: LtSlamEskfState,
    /// Acceleration already scaled by `acc_scale` (m/s^2); angular rate in rad/s.
    imu: RawImu,
    entered_elevator: bool,
}

/// Shortest-arc unit quaternion `[w, x, y, z]` rotating `from` onto `to`.
pub fn quat_from_two_vectors(from: [f64; 3], to: [f64; 3]) -> [f64; 4] {
    let nf = norm3(from);
    let nt = norm3(to);
    if !(nf > 1.0e-12) || !(nt > 1.0e-12) || !nf.is_finite() || !nt.is_finite() {
        return [1.0, 0.0, 0.0, 0.0];
    }
    let u = scale3(from, 1.0 / nf);
    let v = scale3(to, 1.0 / nt);
    let cos_theta = dot3(u, v).clamp(-1.0, 1.0);
    if cos_theta > 1.0 - 1.0e-12 {
        return [1.0, 0.0, 0.0, 0.0];
    }
    if cos_theta < -1.0 + 1.0e-12 {
        let mut ortho = cross3([1.0, 0.0, 0.0], u);
        if norm3(ortho) < 1.0e-6 {
            ortho = cross3([0.0, 1.0, 0.0], u);
        }
        let n = norm3(ortho);
        if n > 1.0e-12 {
            return [0.0, ortho[0] / n, ortho[1] / n, ortho[2] / n];
        }
        return [0.0, 1.0, 0.0, 0.0];
    }
    let axis = cross3(u, v);
    let w = 1.0 + cos_theta;
    quat_normalize([w, axis[0], axis[1], axis[2]]).unwrap_or([1.0, 0.0, 0.0, 0.0])
}

fn initial_covariance() -> [f64; STATE_DIM * STATE_DIM] {
    let mut cov = [0.0_f64; STATE_DIM * STATE_DIM];
    let set_block = |cov: &mut [f64; STATE_DIM * STATE_DIM], start: usize, len: usize, val: f64| {
        for i in 0..len {
            let idx = start + i;
            cov[idx * STATE_DIM + idx] = val;
        }
    };
    set_block(&mut cov, STATE_R, 3, 1.0e-3);
    set_block(&mut cov, STATE_P, 3, 1.0e-2);
    set_block(&mut cov, STATE_V, 3, 1.0e-2);
    set_block(&mut cov, STATE_BW, 3, 1.0e-4);
    set_block(&mut cov, STATE_BA, 3, 1.0e-2);
    set_block(&mut cov, STATE_G, 3, 1.0e-3);
    set_block(&mut cov, STATE_Z, 1, 1.0e-3);
    set_block(&mut cov, STATE_VZ, 1, 1.0e-2);
    set_block(&mut cov, STATE_AZ, 1, 1.0e-1);
    cov
}

pub(crate) fn world_linear_acc(state: &LtSlamEskfState, acc_scaled: [f64; 3]) -> [f64; 3] {
    let r_wb = quat_wxyz_to_rot(state.q_wxyz).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let acc_unbiased = sub3(acc_scaled, state.ba);
    let mut acc_w = add3(mat3_vec(&r_wb, acc_unbiased), state.g);
    if state.in_elevator != 0 {
        let g_norm = norm3(state.g);
        let ezu = if g_norm > 1.0e-9 && g_norm.is_finite() {
            scale3(state.g, -1.0 / g_norm)
        } else {
            [0.0, 0.0, 1.0]
        };
        acc_w = sub3(acc_w, scale3(ezu, state.az));
    }
    acc_w
}

fn lerp3(a: [f64; 3], b: [f64; 3], alpha: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * alpha,
        a[1] + (b[1] - a[1]) * alpha,
        a[2] + (b[2] - a[2]) * alpha,
    ]
}

fn apply_elevator_entry_to_state(state: &mut LtSlamEskfState) {
    state.z = 0.0;
    state.vz = 0.0;
    state.az = 0.0;
    state.in_elevator = 1;
    for r in 0..STATE_DIM {
        for c in 0..STATE_DIM {
            if r >= STATE_Z || c >= STATE_Z {
                state.cov[r * STATE_DIM + c] = 0.0;
            }
        }
    }
    state.cov[STATE_Z * STATE_DIM + STATE_Z] = 1.0e-4;
    state.cov[STATE_VZ * STATE_DIM + STATE_VZ] = 1.0e-4;
    state.cov[STATE_AZ * STATE_DIM + STATE_AZ] = 1.0e-3;
}

pub struct ImuProcess {
    cfg: ImuConfig,
    /// Chronological ring buffer (oldest at front, newest at back; O(1) front eviction).
    buffer: VecDeque<ImuBufferEntry>,
    init_acc: Vec<[f64; 3]>,
    init_gyr: Vec<[f64; 3]>,
    initialized: bool,
    initial_state: Option<LtSlamEskfState>,
    gravity_norm: f64,
    has_gyro_history: bool,
    last_accepted_gyro: [f64; 3],
    last_raw_gyro: [f64; 3],
}

impl ImuProcess {
    pub fn new(cfg: ImuConfig) -> Self {
        let cap = cfg.buffer_capacity.max(16);
        Self {
            cfg: ImuConfig {
                buffer_capacity: cap,
                ..cfg
            },
            buffer: VecDeque::with_capacity(cap.min(1024)),
            init_acc: Vec::with_capacity(cfg.imu_init_samples.max(1).min(1024)),
            init_gyr: Vec::with_capacity(cfg.imu_init_samples.max(1).min(1024)),
            initialized: false,
            initial_state: None,
            gravity_norm: DEFAULT_GRAVITY_NORM,
            has_gyro_history: false,
            last_accepted_gyro: [0.0; 3],
            last_raw_gyro: [0.0; 3],
        }
    }

    pub fn configure(&mut self, cfg: ImuConfig) {
        let cap = cfg.buffer_capacity.max(16);
        self.cfg = ImuConfig {
            buffer_capacity: cap,
            ..cfg
        };
        self.reset();
    }

    pub fn reset(&mut self) {
        self.buffer.clear();
        self.init_acc.clear();
        self.init_gyr.clear();
        self.initialized = false;
        self.initial_state = None;
        self.gravity_norm = DEFAULT_GRAVITY_NORM;
        self.has_gyro_history = false;
        self.last_accepted_gyro = [0.0; 3];
        self.last_raw_gyro = [0.0; 3];
    }

    pub fn reset_initialization(&mut self) {
        self.init_acc.clear();
        self.init_gyr.clear();
        self.initialized = false;
        self.initial_state = None;
    }

    pub fn config(&self) -> &ImuConfig {
        &self.cfg
    }

    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    pub fn initial_state(&self) -> Option<LtSlamEskfState> {
        self.initial_state
    }

    pub fn gravity_norm(&self) -> f64 {
        self.gravity_norm
    }

    pub fn acc_scale(&self) -> f64 {
        self.cfg.acc_scale
    }

    pub fn set_acc_scale(&mut self, scale: f64) {
        if scale.is_finite() && scale > 0.0 {
            self.cfg.acc_scale = scale;
        }
    }

    pub fn len(&self) -> usize {
        self.buffer.len()
    }

    pub fn is_empty(&self) -> bool {
        self.buffer.is_empty()
    }

    pub fn latest_state(&self) -> Option<LtSlamEskfState> {
        self.buffer.back().map(|e| e.state)
    }

    pub fn latest_time(&self) -> Option<f64> {
        self.buffer.back().map(|e| e.state.time)
    }

    pub fn oldest_time(&self) -> Option<f64> {
        self.buffer.front().map(|e| e.state.time)
    }

    pub fn contains_time(&self, t: f64) -> bool {
        match (self.oldest_time(), self.latest_time()) {
            (Some(lo), Some(hi)) => t.is_finite() && t >= lo - 1.0e-6 && t <= hi + 1.0e-6,
            _ => false,
        }
    }

    /// Ingest one raw IMU sample (pre-scaling acceleration, rad/s gyro).
    /// Returns `true` once IMU initialization is complete and the sample was propagated.
    pub fn add_imu_data(&mut self, raw: RawImu) -> bool {
        if !raw.stamp_s.is_finite()
            || !raw.acc.iter().all(|v| v.is_finite())
            || !raw.gyr.iter().all(|v| v.is_finite())
        {
            return false;
        }

        let mut filtered_gyr = raw.gyr;
        if self.has_gyro_history && self.cfg.gyro_spike_thresh_rad_s > 0.0 {
            let jump_from_accepted = norm3(sub3(raw.gyr, self.last_accepted_gyro));
            if jump_from_accepted > self.cfg.gyro_spike_thresh_rad_s {
                if !self.initialized {
                    self.reset_initialization();
                } else {
                    let jump_from_raw = norm3(sub3(raw.gyr, self.last_raw_gyro));
                    if jump_from_raw > self.cfg.gyro_spike_thresh_rad_s {
                        filtered_gyr = self.last_accepted_gyro;
                    }
                }
            }
        }
        self.has_gyro_history = true;
        self.last_raw_gyro = raw.gyr;
        self.last_accepted_gyro = filtered_gyr;

        if !self.initialized {
            return self.try_initialize(RawImu {
                stamp_s: raw.stamp_s,
                acc: raw.acc,
                gyr: filtered_gyr,
            });
        }

        let scaled_imu = RawImu {
            stamp_s: raw.stamp_s,
            acc: scale3(raw.acc, self.cfg.acc_scale),
            gyr: filtered_gyr,
        };

        let Some(prev) = self.buffer.back().copied() else {
            return false;
        };
        let dt = scaled_imu.stamp_s - prev.imu.stamp_s;
        if !dt.is_finite()
            || dt <= 0.0
            || (self.cfg.max_imu_gap_s > 0.0 && dt > self.cfg.max_imu_gap_s)
        {
            return false;
        }

        let mid_acc = scale3(add3(prev.imu.acc, scaled_imu.acc), 0.5);
        let mid_gyr = scale3(add3(prev.imu.gyr, scaled_imu.gyr), 0.5);
        let Ok(next_state) = predict(
            &prev.state,
            mid_acc,
            mid_gyr,
            dt,
            scaled_imu.stamp_s,
            &self.cfg.noise,
        ) else {
            return false;
        };

        self.push_entry(ImuBufferEntry {
            state: next_state,
            imu: scaled_imu,
            entered_elevator: false,
        });
        true
    }

    fn try_initialize(&mut self, raw: RawImu) -> bool {
        self.init_acc.push(raw.acc);
        self.init_gyr.push(raw.gyr);

        let required = self.cfg.imu_init_samples.max(1);
        if self.init_acc.len() < required {
            return false;
        }

        let n = self.init_acc.len() as f64;
        let mut mean_acc = [0.0; 3];
        let mut mean_gyr = [0.0; 3];
        for i in 0..self.init_acc.len() {
            mean_acc = add3(mean_acc, self.init_acc[i]);
            mean_gyr = add3(mean_gyr, self.init_gyr[i]);
        }
        mean_acc = scale3(mean_acc, 1.0 / n);
        mean_gyr = scale3(mean_gyr, 1.0 / n);

        if self.cfg.static_acc_thresh > 0.0 || self.cfg.static_gyro_thresh > 0.0 {
            let mut acc_var = 0.0;
            let mut gyr_var = 0.0;
            for i in 0..self.init_acc.len() {
                let da = scale3(sub3(self.init_acc[i], mean_acc), self.cfg.acc_scale);
                let dg = sub3(self.init_gyr[i], mean_gyr);
                acc_var += dot3(da, da);
                gyr_var += dot3(dg, dg);
            }
            acc_var /= n;
            gyr_var /= n;
            let acc_fail = self.cfg.static_acc_thresh > 0.0
                && acc_var >= self.cfg.static_acc_thresh * self.cfg.static_acc_thresh;
            let gyr_fail = self.cfg.static_gyro_thresh > 0.0
                && gyr_var >= self.cfg.static_gyro_thresh * self.cfg.static_gyro_thresh;
            // Reject constant-rate turning during re-init so yaw rate is never baked into gyro bias.
            let max_static_mean_gyr = if self.cfg.static_gyro_thresh > 0.0 {
                (self.cfg.static_gyro_thresh * 5.0).max(0.15)
            } else {
                0.5
            };
            let mean_gyr_fail = norm3(mean_gyr) >= max_static_mean_gyr;
            if acc_fail || gyr_fail || mean_gyr_fail {
                self.init_acc.clear();
                self.init_gyr.clear();
                return false;
            }
        } else if norm3(mean_gyr) >= 0.5 {
            self.init_acc.clear();
            self.init_gyr.clear();
            return false;
        }

        let scaled_mean_acc = scale3(mean_acc, self.cfg.acc_scale);
        let g_norm = norm3(scaled_mean_acc);
        if !g_norm.is_finite() || g_norm < 1.0e-3 {
            self.init_acc.clear();
            self.init_gyr.clear();
            return false;
        }

        self.gravity_norm = g_norm;
        let g_vec = [0.0, 0.0, -g_norm];
        let neg_acc = [-scaled_mean_acc[0], -scaled_mean_acc[1], -scaled_mean_acc[2]];
        let q_wxyz = quat_from_two_vectors(neg_acc, g_vec);

        let state = LtSlamEskfState {
            q_wxyz,
            p: [0.0; 3],
            v: [0.0; 3],
            bw: mean_gyr,
            ba: [0.0; 3],
            g: g_vec,
            z: 0.0,
            vz: 0.0,
            az: 0.0,
            time: raw.stamp_s,
            cov: initial_covariance(),
            in_elevator: 0,
            _pad: [0; 7],
        };

        self.buffer.clear();
        self.push_entry(ImuBufferEntry {
            state,
            imu: RawImu {
                stamp_s: raw.stamp_s,
                acc: scale3(raw.acc, self.cfg.acc_scale),
                gyr: raw.gyr,
            },
            entered_elevator: false,
        });
        self.initialized = true;
        self.initial_state = Some(state);
        self.init_acc.clear();
        self.init_gyr.clear();
        true
    }

    fn push_entry(&mut self, entry: ImuBufferEntry) {
        while self.buffer.len() >= self.cfg.buffer_capacity {
            self.buffer.pop_front();
        }
        self.buffer.push_back(entry);
    }

    /// Interpolates or propagates the ESKF state to timestamp `t`.
    pub fn get_state_at_t(&self, t: f64) -> Option<LtSlamEskfState> {
        if !self.initialized || self.buffer.is_empty() || !t.is_finite() {
            return None;
        }
        let first = self.buffer.front()?;
        let last = self.buffer.back()?;
        if t < first.state.time - 1.0e-6 {
            return None;
        }
        if t <= first.state.time + 1.0e-9 {
            let mut s = first.state;
            s.time = t;
            return Some(s);
        }
        if t >= last.state.time - 1.0e-9 {
            let dt = (t - last.state.time).max(0.0);
            if dt <= 1.0e-9 {
                return Some(last.state);
            }
            return predict(&last.state, last.imu.acc, last.imu.gyr, dt, t, &self.cfg.noise).ok();
        }

        let idx = self.buffer.partition_point(|e| e.state.time < t);
        if idx == 0 {
            return Some(first.state);
        }
        let next = self.buffer[idx];
        if (next.state.time - t).abs() <= 1.0e-9 {
            return Some(next.state);
        }
        let prev = self.buffer[idx - 1];
        let span = next.state.time - prev.state.time;
        let dt = t - prev.state.time;
        if !(span > 0.0) || dt <= 0.0 {
            return Some(prev.state);
        }
        let alpha = (dt / span).clamp(0.0, 1.0);
        let acc_t = lerp3(prev.imu.acc, next.imu.acc, alpha);
        let gyr_t = lerp3(prev.imu.gyr, next.imu.gyr, alpha);
        let mid_acc = scale3(add3(prev.imu.acc, acc_t), 0.5);
        let mid_gyr = scale3(add3(prev.imu.gyr, gyr_t), 0.5);
        predict(&prev.state, mid_acc, mid_gyr, dt, t, &self.cfg.noise).ok()
    }

    /// Replaces/inserts the ESKF state at `t` and re-integrates all buffered IMU
    /// samples after `t` up to the head, preserving elevator-entry transitions.
    pub fn set_state_at_t(
        &mut self,
        t: f64,
        mut updated: LtSlamEskfState,
        mark_entered_elevator: bool,
    ) -> bool {
        if !self.initialized || self.buffer.is_empty() || !t.is_finite() {
            return false;
        }
        updated.time = t;
        let first_t = self.buffer.front().map(|e| e.state.time).unwrap_or(t);
        if t < first_t - 1.0e-6 {
            return false;
        }

        let pos = self.buffer.partition_point(|e| e.state.time < t);
        let anchor_idx = if pos < self.buffer.len() && (self.buffer[pos].state.time - t).abs() <= 1.0e-6 {
            self.buffer[pos].state = updated;
            if mark_entered_elevator {
                self.buffer[pos].entered_elevator = true;
            }
            pos
        } else if pos == self.buffer.len() {
            // Do not advance the IMU head past real IMU timestamps (which would cause
            // subsequent real IMU samples with `stamp_s <= t` to hit `dt <= 0` and drop).
            let last_idx = pos - 1;
            let last_t = self.buffer[last_idx].state.time;
            if (t - last_t).abs() <= 1.0e-6 {
                updated.time = last_t;
                self.buffer[last_idx].state = updated;
                if mark_entered_elevator {
                    self.buffer[last_idx].entered_elevator = true;
                }
                return true;
            }
            return false;
        } else if pos == 0 {
            let next_imu = self.buffer[0].imu;
            self.buffer.push_front(ImuBufferEntry {
                state: updated,
                imu: RawImu {
                    stamp_s: t,
                    acc: next_imu.acc,
                    gyr: next_imu.gyr,
                },
                entered_elevator: mark_entered_elevator,
            });
            0
        } else {
            let prev = self.buffer[pos - 1];
            let next = self.buffer[pos];
            let span = (next.state.time - prev.state.time).max(1.0e-9);
            let alpha = ((t - prev.state.time) / span).clamp(0.0, 1.0);
            let interp_imu = RawImu {
                stamp_s: t,
                acc: lerp3(prev.imu.acc, next.imu.acc, alpha),
                gyr: lerp3(prev.imu.gyr, next.imu.gyr, alpha),
            };
            self.buffer.insert(
                pos,
                ImuBufferEntry {
                    state: updated,
                    imu: interp_imu,
                    entered_elevator: mark_entered_elevator,
                },
            );
            pos
        };

        for i in (anchor_idx + 1)..self.buffer.len() {
            let prev = self.buffer[i - 1];
            let curr = self.buffer[i];
            let dt = curr.imu.stamp_s - prev.imu.stamp_s;
            if dt <= 0.0 {
                continue;
            }
            let mid_acc = scale3(add3(prev.imu.acc, curr.imu.acc), 0.5);
            let mid_gyr = scale3(add3(prev.imu.gyr, curr.imu.gyr), 0.5);
            let Ok(mut next_state) = predict(
                &prev.state,
                mid_acc,
                mid_gyr,
                dt,
                curr.imu.stamp_s,
                &self.cfg.noise,
            ) else {
                return false;
            };
            if curr.entered_elevator && next_state.in_elevator == 0 {
                apply_elevator_entry_to_state(&mut next_state);
            }
            self.buffer[i].state = next_state;
        }

        while self.buffer.len() > self.cfg.buffer_capacity {
            self.buffer.pop_front();
        }
        true
    }

    /// Builds piecewise IMU pose table over `[t1, t2]` for `deskew::undistort_scan_points`.
    pub fn get_imu_poses_for_scan(&self, t1: f64, t2: f64) -> Option<Vec<LtSlamImuPose>> {
        if !self.initialized || self.buffer.is_empty() || !t1.is_finite() || !t2.is_finite() {
            return None;
        }
        let t_end = t2.max(t1);
        let s1 = self.get_state_at_t(t1)?;
        let imu1 = self.interpolate_scaled_imu(t1)?;

        let make_pose = |state: &LtSlamEskfState, imu: &RawImu, offset_time: f64| LtSlamImuPose {
            offset_time,
            q_wxyz: state.q_wxyz,
            p: state.p,
            v: state.v,
            gyr: sub3(imu.gyr, state.bw),
            acc: world_linear_acc(state, imu.acc),
        };

        let mut poses = Vec::with_capacity(32);
        poses.push(make_pose(&s1, &imu1, 0.0));

        let start_idx = self.buffer.partition_point(|e| e.state.time <= t1 + 1.0e-9);
        for entry in self.buffer.range(start_idx..) {
            if entry.state.time >= t_end - 1.0e-9 {
                break;
            }
            poses.push(make_pose(
                &entry.state,
                &entry.imu,
                entry.state.time - t1,
            ));
        }

        let s2 = self.get_state_at_t(t_end)?;
        let imu2 = self.interpolate_scaled_imu(t_end)?;
        poses.push(make_pose(&s2, &imu2, t_end - t1));
        Some(poses)
    }

    /// Returns `(state, scaled_imu)` entries with timestamps in `(after_s, up_to_s]`.
    pub fn entries_in_range(&self, after_s: f64, up_to_s: f64) -> Vec<(LtSlamEskfState, RawImu)> {
        if self.buffer.is_empty() || !up_to_s.is_finite() {
            return Vec::new();
        }
        let start = if after_s.is_finite() {
            self.buffer.partition_point(|e| e.state.time <= after_s)
        } else {
            0
        };
        let mut out = Vec::new();
        for entry in self.buffer.range(start..) {
            if entry.state.time > up_to_s + 1.0e-9 {
                break;
            }
            out.push((entry.state, entry.imu));
        }
        out
    }

    fn interpolate_scaled_imu(&self, t: f64) -> Option<RawImu> {
        let first = self.buffer.front()?;
        let last = self.buffer.back()?;
        if t <= first.imu.stamp_s {
            return Some(RawImu {
                stamp_s: t,
                ..first.imu
            });
        }
        if t >= last.imu.stamp_s {
            return Some(RawImu {
                stamp_s: t,
                ..last.imu
            });
        }
        let idx = self.buffer.partition_point(|e| e.imu.stamp_s < t);
        if idx == 0 {
            return Some(first.imu);
        }
        let prev = self.buffer[idx - 1].imu;
        let next = self.buffer[idx].imu;
        let span = (next.stamp_s - prev.stamp_s).max(1.0e-9);
        let alpha = ((t - prev.stamp_s) / span).clamp(0.0, 1.0);
        Some(RawImu {
            stamp_s: t,
            acc: lerp3(prev.acc, next.acc, alpha),
            gyr: lerp3(prev.gyr, next.gyr, alpha),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    // 6,000 200 Hz IMU samples stay bounded at max_imu_buffer (4000) with O(1) front eviction
    // and exact interpolation / tail re-integration across wrapped VecDeque storage.
    #[test]
    fn ring_buffer_6000_bounded() {
        let mut cfg = ImuConfig::default();
        cfg.imu_init_samples = 10;
        cfg.buffer_capacity = 4000;
        let mut imu = ImuProcess::new(cfg);

        let t0 = Instant::now();
        for i in 0..6000usize {
            let stamp_s = 1.0 + (i as f64) * 0.005;
            let ok = imu.add_imu_data(RawImu {
                stamp_s,
                acc: [0.0, 0.0, DEFAULT_GRAVITY_NORM],
                gyr: [0.0; 3],
            });
            if i >= 9 {
                assert!(ok);
            }
        }
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;

        assert!(imu.is_initialized());
        assert_eq!(imu.len(), 4000);
        // Samples 9..6000 were pushed (5991 entries); oldest retained is sample 2000 (t=11.000),
        // newest is sample 5999 (t=30.995).
        assert!((imu.oldest_time().unwrap() - (1.0 + 2000.0 * 0.005)).abs() < 1e-9);
        assert!((imu.latest_time().unwrap() - (1.0 + 5999.0 * 0.005)).abs() < 1e-9);

        // Interpolation, scan pose table, range query, and tail state update all work after wrap.
        let query_t = 30.9225;
        let mut mid = imu.get_state_at_t(query_t).expect("mid state");
        mid.p[0] += 0.25;
        assert!(imu.set_state_at_t(query_t, mid, false));
        assert_eq!(imu.len(), 4000);
        let latest = imu.latest_state().expect("latest");
        assert!((latest.p[0] - 0.25).abs() < 1e-3);

        let poses = imu.get_imu_poses_for_scan(30.89, 30.99).expect("scan poses");
        assert!(poses.len() >= 15);
        assert!((poses.last().unwrap().offset_time - 0.10).abs() < 1e-6);

        let window = imu.entries_in_range(30.95, 30.995);
        assert!(window.len() >= 8);
        assert!(
            elapsed_ms < 5_000.0,
            "6000 IMU samples took unexpectedly long: {elapsed_ms:.1} ms"
        );
    }
}
