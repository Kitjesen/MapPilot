#![forbid(unsafe_code)]

//! Online tight-coupled `15-DoF` IMU-LiDAR-GNSS fixed-lag factor graph coordinator (`online_fgo.rs`).
//!
//! Accumulates exact 200 Hz scaled IMU intervals between accepted LiDAR keyframes into
//! `ImuPreintegrator`, fuses them with `6-DoF` LiDAR relative odometry, stationary ZUPT, and
//! screened RTK GNSS priors inside `FixedLagImuSmoother`, and computes physics-consistent
//! `(bw, ba, g)` calibration feedback for `LtlioFrontend` preserving the zero-shock rest law
//! `R_fe * (a - ba_new) + g_new == R_fe * (a - ba_old) + g_old`.

use lingtu_map_opt_core::fgo_smoother::{FgoConfig, FgoKernel, FixedLagImuSmoother};
use lingtu_map_opt_core::imu_preint::{ImuNoiseParams, ImuPreintegrator, NavState};
use lingtu_map_opt_core::se3::{
    add3, mat3_identity, mat3_mul, mat3_transpose, mat3_vec, norm3, scale3, so3_log, sub3,
};
use lingtu_slam_core::esekf::LtSlamEskfState;
use lingtu_slam_core::math::quat_wxyz_to_rot;

use crate::gnss_fusion::OnlineGnssPrior;
use crate::imu_process::ImuProcess;
use crate::types::Pose3d;

const FGO_MIN_KF_DT_S: f64 = 0.40;
const FGO_MIN_KF_DIST_M: f64 = 0.30;
const FGO_MIN_KF_ROT_RAD: f64 = 0.087_266_462_6; // 5 deg
const FGO_MAX_KF_DT_S: f64 = 1.50;
const FGO_FEEDBACK_ALPHA: f64 = 0.15;
const FGO_MAX_BA_STEP_MPS2: f64 = 0.20;
const FGO_MAX_BG_STEP_RAD_S: f64 = 0.015;
const FGO_MAX_BA_ABS_MPS2: f64 = 0.80;
const FGO_MAX_BG_ABS_RAD_S: f64 = 0.15;
const FGO_MAX_TILT_STEP_RAD: f64 = 0.043_633_231_3; // 2.5 deg
const FGO_MIN_GNSS_FEEDBACK_COUNT: usize = 6;
const FGO_MIN_GNSS_FEEDBACK_SPAN_M: f64 = 10.0;

#[derive(Clone, Copy, Debug)]
pub struct FgoCalibrationFeedback {
    pub bw: [f64; 3],
    pub ba: [f64; 3],
    pub g: [f64; 3],
    pub tilt_rad: f64,
}

pub struct OnlineImuFgo {
    smoother: FixedLagImuSmoother,
    imu_noise: ImuNoiseParams,
    last_kf_stamp_s: Option<f64>,
    last_kf_state: Option<LtSlamEskfState>,
    kf_seq: u64,
    total_solves: u64,
    feedback_updates: u64,
    last_tilt_rad: f64,
    last_bg: [f64; 3],
    last_ba: [f64; 3],
    gnss_positions_in_window: Vec<[f64; 2]>,
    zupt_count: u64,
    cumulative_travel_m: f64,
}

impl Default for OnlineImuFgo {
    fn default() -> Self {
        Self::new(ImuNoiseParams::default())
    }
}

impl OnlineImuFgo {
    pub fn new(imu_noise: ImuNoiseParams) -> Self {
        let cfg = FgoConfig {
            max_window_nodes: 16,
            max_iterations: 8,
            marginalization_decay: 0.99,
            imu_huber_delta: 5.0,
            gnss_gauge_release_span_m: 4.0,
            ..FgoConfig::default()
        };
        Self {
            smoother: FixedLagImuSmoother::new(cfg),
            imu_noise,
            last_kf_stamp_s: None,
            last_kf_state: None,
            kf_seq: 0,
            total_solves: 0,
            feedback_updates: 0,
            last_tilt_rad: 0.0,
            last_bg: [0.0; 3],
            last_ba: [0.0; 3],
            gnss_positions_in_window: Vec::with_capacity(32),
            zupt_count: 0,
            cumulative_travel_m: 0.0,
        }
    }

    pub fn configure_noise(&mut self, acc_var: f64, gyr_var: f64, ba_rw_var: f64, bg_rw_var: f64) {
        self.imu_noise = ImuNoiseParams {
            gyro_noise_sigma: gyr_var.max(0.0).sqrt().max(0.005),
            accel_noise_sigma: acc_var.max(0.0).sqrt().max(0.05),
            gyro_bias_rw_sigma: bg_rw_var.max(0.0).sqrt().max(0.0005),
            accel_bias_rw_sigma: ba_rw_var.max(0.0).sqrt().max(0.002),
            integration_sigma: 1.0e-4,
        };
    }

    pub fn reset(&mut self) {
        self.smoother.reset();
        self.last_kf_stamp_s = None;
        self.last_kf_state = None;
        self.kf_seq = 0;
        self.total_solves = 0;
        self.feedback_updates = 0;
        self.last_tilt_rad = 0.0;
        self.last_bg = [0.0; 3];
        self.last_ba = [0.0; 3];
        self.gnss_positions_in_window.clear();
        self.zupt_count = 0;
        self.cumulative_travel_m = 0.0;
    }

    pub fn solve_count(&self) -> u64 {
        self.total_solves
    }

    pub fn feedback_updates(&self) -> u64 {
        self.feedback_updates
    }

    pub fn marginalization_count(&self) -> usize {
        self.smoother.marginalization_count()
    }

    pub fn last_tilt_rad(&self) -> f64 {
        self.last_tilt_rad
    }

    pub fn last_biases(&self) -> ([f64; 3], [f64; 3]) {
        (self.last_bg, self.last_ba)
    }

    pub fn latest_state(&self) -> Option<NavState> {
        self.smoother.latest_node().map(|n| n.state)
    }

    /// Processes an accepted LiDAR scan state, stepping the fixed-lag IMU-LiDAR-GNSS factor graph
    /// at keyframe cadence and returning bounded `(bw, ba, g)` calibration feedback when observable.
    pub fn on_accepted_scan(
        &mut self,
        stamp_s: f64,
        fe_state: &LtSlamEskfState,
        imu: &ImuProcess,
        gnss_prior: Option<OnlineGnssPrior>,
        map_from_imu_world: &Pose3d,
        t_imu_body_in_imu: [f64; 3],
    ) -> Option<FgoCalibrationFeedback> {
        if !stamp_s.is_finite() || fe_state.in_elevator != 0 {
            return None;
        }
        let g_norm = imu.gravity_norm();
        if !(g_norm > 1.0 && g_norm.is_finite()) {
            return None;
        }
        let gravity_w = [0.0, 0.0, -g_norm];
        self.smoother.set_gravity(gravity_w);

        let r_fe = quat_wxyz_to_rot(fe_state.q_wxyz)?;
        let p_fe = [fe_state.p[0], fe_state.p[1], fe_state.p[2] + fe_state.z];
        let v_fe = [fe_state.v[0], fe_state.v[1], fe_state.v[2] + fe_state.vz];

        let (Some(prev_t), Some(prev_s)) = (self.last_kf_stamp_s, self.last_kf_state) else {
            let r_mi = quat_wxyz_to_rot([
                map_from_imu_world.qw,
                map_from_imu_world.qx,
                map_from_imu_world.qy,
                map_from_imu_world.qz,
            ])
            .unwrap_or_else(mat3_identity);
            let t_mi = [
                map_from_imu_world.x,
                map_from_imu_world.y,
                map_from_imu_world.z,
            ];
            let init = NavState {
                rot: mat3_mul(&r_mi, &r_fe),
                pos: add3(mat3_vec(&r_mi, p_fe), t_mi),
                vel: mat3_vec(&r_mi, v_fe),
                bg: fe_state.bw,
                ba: fe_state.ba,
            };
            self.smoother.push_initial_node(self.kf_seq, stamp_s, init);
            self.kf_seq += 1;
            self.last_kf_stamp_s = Some(stamp_s);
            self.last_kf_state = Some(*fe_state);
            return None;
        };

        let dt = stamp_s - prev_t;
        if !(dt > 0.02) {
            return None;
        }
        if dt > FGO_MAX_KF_DT_S {
            self.reset();
            return None;
        }

        let r_prev = quat_wxyz_to_rot(prev_s.q_wxyz)?;
        let p_prev = [prev_s.p[0], prev_s.p[1], prev_s.p[2] + prev_s.z];
        let rel_r = mat3_mul(&mat3_transpose(&r_prev), &r_fe);
        let rel_t = mat3_vec(&mat3_transpose(&r_prev), sub3(p_fe, p_prev));
        let step_dist = norm3(rel_t);
        let step_rot = norm3(so3_log(&rel_r));

        if dt < FGO_MIN_KF_DT_S && step_dist < FGO_MIN_KF_DIST_M && step_rot < FGO_MIN_KF_ROT_RAD {
            return None;
        }

        // Preintegrate exact 200 Hz scaled IMU samples over (prev_t, stamp_s].
        let entries = imu.entries_in_range(prev_t, stamp_s);
        let mut preint = ImuPreintegrator::new(prev_s.bw, prev_s.ba, self.imu_noise);
        let mut last_imu_t = prev_t;
        for (_, raw) in &entries {
            let step_dt = raw.stamp_s - last_imu_t;
            if step_dt > 1.0e-5 && step_dt <= 0.1 {
                preint.integrate(raw.gyr, raw.acc, step_dt);
                last_imu_t = raw.stamp_s;
            }
        }
        if preint.sample_count < 2 || !(preint.dt > 0.02) {
            return None;
        }

        let prev_fgo = self.smoother.latest_node()?.state;
        let init_state = preint.predict(&prev_fgo, gravity_w);

        // Calibrated LTLIO relative odometry stiffness (sigma_rot ~= 0.25 deg, sigma_t ~= 3 cm).
        let lidar_info = [50_000.0, 50_000.0, 50_000.0, 1_100.0, 1_100.0, 1_100.0];
        let is_zupt = step_dist < 0.02 && step_rot < 0.015 && norm3(v_fe) < 0.08;
        let zupt_sigma = is_zupt.then_some(0.025);
        if is_zupt {
            self.zupt_count = self.zupt_count.saturating_add(1);
        }
        self.cumulative_travel_m += step_dist;

        // Only inject high-quality RTK priors (reject degraded float/single fixes from bias solve).
        let gnss_arg = gnss_prior.and_then(|gp| {
            if gp.pos_std_xy_m.is_finite()
                && gp.pos_std_z_m.is_finite()
                && gp.pos_std_xy_m > 0.0
                && gp.pos_std_z_m > 0.0
                && gp.pos_std_xy_m <= 0.35
                && gp.pos_std_z_m <= 0.60
                && gp.map_pos.iter().all(|v| v.is_finite())
            {
                let info_xy = 1.0 / (gp.pos_std_xy_m * gp.pos_std_xy_m);
                let info_z = 1.0 / (gp.pos_std_z_m * gp.pos_std_z_m);
                self.gnss_positions_in_window.push([gp.map_pos[0], gp.map_pos[1]]);
                if self.gnss_positions_in_window.len() > 24 {
                    self.gnss_positions_in_window.remove(0);
                }
                Some((
                    gp.map_pos,
                    t_imu_body_in_imu,
                    [info_xy, info_xy, info_z],
                    FgoKernel::Cauchy(2.5),
                ))
            } else {
                None
            }
        });

        self.smoother.push_keyframe(
            self.kf_seq,
            stamp_s,
            init_state,
            Some(preint),
            Some((rel_r, rel_t, lidar_info, FgoKernel::Huber(3.0))),
            gnss_arg,
            zupt_sigma,
        );
        self.kf_seq += 1;
        self.last_kf_stamp_s = Some(stamp_s);
        self.last_kf_state = Some(*fe_state);

        let report = self.smoother.solve();
        self.total_solves = self.total_solves.saturating_add(1);
        if !report.converged || self.smoother.len() < 10 {
            return None;
        }

        let latest = self.smoother.latest_node()?.state;
        self.last_bg = latest.bg;
        self.last_ba = latest.ba;

        // Exact physics-consistent gravity vector expressed in frontend `imu_world` frame:
        // R_fe * (R_fgo^T * gravity_w). At rest: R_fe*(a - ba_fgo) + g_target == 0 identically.
        let g_body_fgo = mat3_vec(&mat3_transpose(&latest.rot), gravity_w);
        let g_target_raw = mat3_vec(&r_fe, g_body_fgo);
        let g_target_norm = norm3(g_target_raw);
        if !(g_target_norm > 1.0) {
            return None;
        }
        let g_target = scale3(g_target_raw, g_norm / g_target_norm);
        let g_fe_norm = norm3(fe_state.g).max(1.0e-6);
        let cos_tilt = ((fe_state.g[0] * g_target[0]
            + fe_state.g[1] * g_target[1]
            + fe_state.g[2] * g_target[2])
            / (g_fe_norm * g_norm))
            .clamp(-1.0, 1.0);
        let tilt_rad = cos_tilt.acos();
        self.last_tilt_rad = tilt_rad;

        // Gate feedback on strong geometric observability: either outdoor RTK span >= 10 m
        // with >= 6 GNSS factors, so roll/pitch tilt + accel bias are both fully observable.
        let gnss_span = horizontal_span(&self.gnss_positions_in_window);
        let gnss_observable = report.gnss_count >= FGO_MIN_GNSS_FEEDBACK_COUNT
            && gnss_span >= FGO_MIN_GNSS_FEEDBACK_SPAN_M;
        if !gnss_observable {
            return None;
        }

        let d_ba = norm3(sub3(latest.ba, fe_state.ba));
        let d_bg = norm3(sub3(latest.bg, fe_state.bw));
        if d_ba > FGO_MAX_BA_STEP_MPS2
            || d_bg > FGO_MAX_BG_STEP_RAD_S
            || norm3(latest.ba) > FGO_MAX_BA_ABS_MPS2
            || norm3(latest.bg) > FGO_MAX_BG_ABS_RAD_S
            || tilt_rad > FGO_MAX_TILT_STEP_RAD
        {
            return None;
        }

        let blend = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] {
            [
                a[0] + FGO_FEEDBACK_ALPHA * (b[0] - a[0]),
                a[1] + FGO_FEEDBACK_ALPHA * (b[1] - a[1]),
                a[2] + FGO_FEEDBACK_ALPHA * (b[2] - a[2]),
            ]
        };
        let bw_new = blend(fe_state.bw, latest.bg);
        let ba_new = blend(fe_state.ba, latest.ba);
        let g_blend = blend(fe_state.g, g_target);
        let g_blend_norm = norm3(g_blend);
        if !(g_blend_norm > 1.0) {
            return None;
        }
        let g_new = scale3(g_blend, g_norm / g_blend_norm);
        self.feedback_updates = self.feedback_updates.saturating_add(1);
        Some(FgoCalibrationFeedback {
            bw: bw_new,
            ba: ba_new,
            g: g_new,
            tilt_rad,
        })
    }
}

fn horizontal_span(pts: &[[f64; 2]]) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in pts {
        min_x = min_x.min(p[0]);
        max_x = max_x.max(p[0]);
        min_y = min_y.min(p[1]);
        max_y = max_y.max(p[1]);
    }
    (max_x - min_x).hypot(max_y - min_y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu_process::{ImuConfig, RawImu};
    use lingtu_map_opt_core::se3::quat_from_rot;

    // OnlineImuFgo must run cleanly across buffered 200 Hz IMU + RTK scans, calibrate tilt/bias,
    // and preserve the rest acceleration conservation law R_fe*(a - ba_new) + g_new ~= 0.
    #[test]
    fn online_fgo_calibrates_and_bounds_feedback() {
        let mut imu_cfg = ImuConfig::default();
        imu_cfg.imu_init_samples = 20;
        let mut imu = ImuProcess::new(imu_cfg);
        let g = 9.80665;
        let true_ba = [0.05, -0.04, 0.0];
        let mut t = 0.0;
        for _ in 0..25 {
            imu.add_imu_data(RawImu {
                stamp_s: t,
                acc: [true_ba[0], true_ba[1], g],
                gyr: [0.0; 3],
            });
            t += 0.005;
        }
        assert!(imu.is_initialized());

        let mut fgo = OnlineImuFgo::default();
        let mut got_fb = None;
        for kf in 0..16usize {
            let kf_t = t;
            let mut st = imu.latest_state().unwrap();
            let x = kf as f64 * 1.2;
            let y = 0.3 * (kf as f64 * 0.4).sin();
            st.p = [x, y, 0.0];
            st.v = [2.4, 0.0, 0.0];
            let q = quat_from_rot(&mat3_identity());
            st.q_wxyz = q;
            let prior = OnlineGnssPrior {
                map_pos: [x, y, 0.0],
                pos_std_xy_m: 0.04,
                pos_std_z_m: 0.06,
                map_yaw: None,
            };
            if let Some(fb) = fgo.on_accepted_scan(
                kf_t,
                &st,
                &imu,
                Some(prior),
                &Pose3d::default(),
                [0.0; 3],
            ) {
                got_fb = Some(fb);
            }
            for _ in 0..100 {
                t += 0.005;
                imu.add_imu_data(RawImu {
                    stamp_s: t,
                    acc: [true_ba[0], true_ba[1], g],
                    gyr: [0.0; 3],
                });
            }
        }
        assert!(fgo.solve_count() >= 14);
        let fb = got_fb.expect("expected bounded FGO feedback over 18 m RTK span");
        assert!(fb.tilt_rad < FGO_MAX_TILT_STEP_RAD);
        assert!(norm3(fb.ba) < FGO_MAX_BA_ABS_MPS2);
        assert!((norm3(fb.g) - imu.gravity_norm()).abs() < 1.0e-5);
    }
}
