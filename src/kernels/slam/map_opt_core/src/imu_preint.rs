//! On-Manifold SO(3) IMU Preintegration (`imu_preint.rs`).
//!
//! Pure safe Rust (`#![forbid(unsafe_code)]`, `std` only) implementing Forster et al.,
//! *"On-Manifold Preintegration for Real-Time Visual-Inertial Odometry"* (IEEE T-RO 2017):
//! - Midpoint (RK2) integration of `(delta_r, delta_v, delta_p)` between keyframes.
//! - Exact discrete analytical bias Jacobians `(J^R_bg, J^v_bg, J^v_ba, J^p_bg, J^p_ba)`
//!   enabling O(1) first-order bias updates without re-integrating raw 200 Hz IMU buffers.
//! - `9 x 9` preintegrated measurement covariance propagation (`[dphi, dv, dp]`) and
//!   Cholesky inversion to exact `9 x 9` information matrix.
//! - Exact `9`-DoF residual and analytical right-tangent Jacobians wrt decoupled
//!   `15`-DoF keyframe state `[dphi, dp, dv, dbg, dba]` (`R <- R * Exp(dphi)`, `p <- p + dp`).

#![forbid(unsafe_code)]

use crate::se3::{
    add3, mat3_identity, mat3_mul, mat3_transpose, mat3_vec, norm3, scale3, skew3, so3_exp,
    so3_log, so3_right_jacobian_inv, sub3, Mat3,
};

pub const DEFAULT_GRAVITY_WORLD: [f64; 3] = [0.0, 0.0, -9.80665];

/// Continuous-time IMU noise densities and bias random-walk parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuNoiseParams {
    /// Gyroscope white noise density (`rad / s / sqrt(Hz)`).
    pub gyro_noise_sigma: f64,
    /// Accelerometer white noise density (`m / s^2 / sqrt(Hz)`).
    pub accel_noise_sigma: f64,
    /// Gyroscope bias random-walk density (`rad / s^2 / sqrt(Hz)`).
    pub gyro_bias_rw_sigma: f64,
    /// Accelerometer bias random-walk density (`m / s^3 / sqrt(Hz)`).
    pub accel_bias_rw_sigma: f64,
    /// Discrete integration position regularization (`m / sqrt(s)`).
    pub integration_sigma: f64,
}

impl Default for ImuNoiseParams {
    fn default() -> Self {
        Self {
            gyro_noise_sigma: 0.005,
            accel_noise_sigma: 0.05,
            gyro_bias_rw_sigma: 0.0005,
            accel_bias_rw_sigma: 0.002,
            integration_sigma: 1.0e-4,
        }
    }
}

/// 15-DoF navigation state at a keyframe: `(R_wb, p_w, v_w, b_g, b_a)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavState {
    pub rot: Mat3,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub bg: [f64; 3],
    pub ba: [f64; 3],
}

impl Default for NavState {
    fn default() -> Self {
        Self {
            rot: mat3_identity(),
            pos: [0.0; 3],
            vel: [0.0; 3],
            bg: [0.0; 3],
            ba: [0.0; 3],
        }
    }
}

impl NavState {
    /// Applies a 15-DoF right-tangent perturbation `[dphi(3), dp(3), dv(3), dbg(3), dba(3)]`.
    pub fn retract(&self, dx: &[f64; 15]) -> Self {
        let dr = so3_exp([dx[0], dx[1], dx[2]]);
        Self {
            rot: mat3_mul(&self.rot, &dr),
            pos: [self.pos[0] + dx[3], self.pos[1] + dx[4], self.pos[2] + dx[5]],
            vel: [self.vel[0] + dx[6], self.vel[1] + dx[7], self.vel[2] + dx[8]],
            bg: [self.bg[0] + dx[9], self.bg[1] + dx[10], self.bg[2] + dx[11]],
            ba: [self.ba[0] + dx[12], self.ba[1] + dx[13], self.ba[2] + dx[14]],
        }
    }
}

/// Closed-form right Jacobian `J_r(phi)` of `SO(3)`:
/// `Exp(phi + dphi) ≈ Exp(phi) * Exp(J_r(phi) * dphi)`.
pub fn so3_right_jacobian(phi: [f64; 3]) -> Mat3 {
    let theta = norm3(phi);
    let k = skew3(phi);
    let k2 = mat3_mul(&k, &k);
    let (c1, c2) = if theta < 1.0e-5 {
        let t2 = theta * theta;
        (0.5 - t2 / 24.0, 1.0 / 6.0 - t2 / 120.0)
    } else {
        let t2 = theta * theta;
        let t3 = t2 * theta;
        ((1.0 - theta.cos()) / t2, (theta - theta.sin()) / t3)
    };
    let mut jr = mat3_identity();
    for r in 0..3 {
        for c in 0..3 {
            jr[r][c] += -c1 * k[r][c] + c2 * k2[r][c];
        }
    }
    jr
}

#[inline]
fn mat3_scale(m: &Mat3, s: f64) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = m[r][c] * s;
        }
    }
    out
}

#[inline]
fn mat3_add(a: &Mat3, b: &Mat3) -> Mat3 {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][c] + b[r][c];
        }
    }
    out
}

#[inline]
fn mat3_neg(m: &Mat3) -> Mat3 {
    mat3_scale(m, -1.0)
}

/// Preintegrated IMU factor data accumulated between keyframe `i` and keyframe `j`.
#[derive(Clone, Debug)]
pub struct ImuPreintegrator {
    pub noise: ImuNoiseParams,
    /// Linearization biases at which preintegration was computed.
    pub lin_bg: [f64; 3],
    pub lin_ba: [f64; 3],
    /// Total integrated duration in seconds.
    pub dt: f64,
    /// Number of IMU integration intervals accumulated.
    pub sample_count: usize,
    /// Preintegrated relative rotation `Delta R_ij`.
    pub delta_r: Mat3,
    /// Preintegrated velocity increment `Delta v_ij` in frame `i`.
    pub delta_v: [f64; 3],
    /// Preintegrated position increment `Delta p_ij` in frame `i`.
    pub delta_p: [f64; 3],
    /// Analytical bias Jacobians.
    pub j_r_bg: Mat3,
    pub j_v_bg: Mat3,
    pub j_v_ba: Mat3,
    pub j_p_bg: Mat3,
    pub j_p_ba: Mat3,
    /// `9 x 9` covariance of `[dphi, dv, dp]`.
    pub cov: [[f64; 9]; 9],
    /// Previous raw IMU sample for RK2 midpoint integration.
    prev_sample: Option<([f64; 3], [f64; 3])>,
}

impl ImuPreintegrator {
    pub fn new(lin_bg: [f64; 3], lin_ba: [f64; 3], noise: ImuNoiseParams) -> Self {
        Self {
            noise,
            lin_bg,
            lin_ba,
            dt: 0.0,
            sample_count: 0,
            delta_r: mat3_identity(),
            delta_v: [0.0; 3],
            delta_p: [0.0; 3],
            j_r_bg: [[0.0; 3]; 3],
            j_v_bg: [[0.0; 3]; 3],
            j_v_ba: [[0.0; 3]; 3],
            j_p_bg: [[0.0; 3]; 3],
            j_p_ba: [[0.0; 3]; 3],
            cov: [[0.0; 9]; 9],
            prev_sample: None,
        }
    }

    /// Integrates one raw IMU interval `(gyr_rad_s, acc_m_s2, dt_s)` using midpoint RK2
    /// with exact discrete bias-Jacobian and `9 x 9` covariance propagation.
    pub fn integrate(&mut self, gyr: [f64; 3], acc: [f64; 3], dt: f64) {
        if !dt.is_finite()
            || !(dt > 0.0)
            || !gyr.iter().all(|v| v.is_finite())
            || !acc.iter().all(|v| v.is_finite())
        {
            return;
        }
        let (prev_gyr, prev_acc) = self.prev_sample.unwrap_or((gyr, acc));
        self.prev_sample = Some((gyr, acc));

        let w_mid = [
            0.5 * (prev_gyr[0] + gyr[0]) - self.lin_bg[0],
            0.5 * (prev_gyr[1] + gyr[1]) - self.lin_bg[1],
            0.5 * (prev_gyr[2] + gyr[2]) - self.lin_bg[2],
        ];
        let a0 = sub3(prev_acc, self.lin_ba);
        let a1 = sub3(acc, self.lin_ba);
        let a_mid_b = scale3(add3(a0, a1), 0.5);

        let phi = scale3(w_mid, dt);
        let d_r = so3_exp(phi);
        let jr = so3_right_jacobian(phi);
        let r0 = self.delta_r;
        let r1 = mat3_mul(&r0, &d_r);

        let acc_0 = mat3_vec(&r0, a0);
        let acc_1 = mat3_vec(&r1, a1);
        let acc_mid = scale3(add3(acc_0, acc_1), 0.5);

        let dt2 = dt * dt;
        self.delta_p = add3(
            add3(self.delta_p, scale3(self.delta_v, dt)),
            scale3(acc_mid, 0.5 * dt2),
        );
        self.delta_v = add3(self.delta_v, scale3(acc_mid, dt));
        self.delta_r = r1;

        // Exact discrete midpoint bias Jacobians.
        let dr_t = mat3_transpose(&d_r);
        let j_r_1 = mat3_add(&mat3_mul(&dr_t, &self.j_r_bg), &mat3_scale(&jr, -dt));

        let term_0 = mat3_mul(&mat3_mul(&r0, &skew3(a0)), &self.j_r_bg);
        let term_1 = mat3_mul(&mat3_mul(&r1, &skew3(a1)), &j_r_1);
        let d_amid_dbg = mat3_scale(&mat3_add(&term_0, &term_1), -0.5);
        let d_amid_dba = mat3_scale(&mat3_add(&r0, &r1), -0.5);

        self.j_p_bg = mat3_add(
            &mat3_add(&self.j_p_bg, &mat3_scale(&self.j_v_bg, dt)),
            &mat3_scale(&d_amid_dbg, 0.5 * dt2),
        );
        self.j_p_ba = mat3_add(
            &mat3_add(&self.j_p_ba, &mat3_scale(&self.j_v_ba, dt)),
            &mat3_scale(&d_amid_dba, 0.5 * dt2),
        );
        self.j_v_bg = mat3_add(&self.j_v_bg, &mat3_scale(&d_amid_dbg, dt));
        self.j_v_ba = mat3_add(&self.j_v_ba, &mat3_scale(&d_amid_dba, dt));
        self.j_r_bg = j_r_1;

        // 9 x 9 covariance propagation: cov <- A * cov * A^T + B * Q * B^T.
        let mut a_mat = [[0.0_f64; 9]; 9];
        for r in 0..3 {
            for c in 0..3 {
                a_mat[r][c] = dr_t[r][c];
            }
            a_mat[3 + r][3 + r] = 1.0;
            a_mat[6 + r][6 + r] = 1.0;
            a_mat[6 + r][3 + r] = dt;
        }
        let r_sk_a = mat3_mul(&r0, &skew3(a_mid_b));
        for r in 0..3 {
            for c in 0..3 {
                a_mat[3 + r][c] = -r_sk_a[r][c] * dt;
                a_mat[6 + r][c] = -0.5 * r_sk_a[r][c] * dt2;
            }
        }

        // B (9 x 6) mapping [n_g(3), n_a(3)] into [dphi, dv, dp].
        let mut b_mat = [[0.0_f64; 6]; 9];
        for r in 0..3 {
            for c in 0..3 {
                b_mat[r][c] = jr[r][c] * dt;
                b_mat[3 + r][3 + c] = r0[r][c] * dt;
                b_mat[6 + r][3 + c] = 0.5 * r0[r][c] * dt2;
            }
        }
        // Discrete white-noise variance per step = sigma_continuous^2 / dt.
        let inv_dt = 1.0 / dt;
        let q_g = self.noise.gyro_noise_sigma * self.noise.gyro_noise_sigma * inv_dt;
        let q_a = self.noise.accel_noise_sigma * self.noise.accel_noise_sigma * inv_dt;
        let q_diag = [q_g, q_g, q_g, q_a, q_a, q_a];

        let mut tmp = [[0.0_f64; 9]; 9];
        for r in 0..9 {
            for c in 0..9 {
                let mut sum = 0.0;
                for k in 0..9 {
                    sum += a_mat[r][k] * self.cov[k][c];
                }
                tmp[r][c] = sum;
            }
        }
        let mut next_cov = [[0.0_f64; 9]; 9];
        for r in 0..9 {
            for c in r..9 {
                let mut sum = 0.0;
                for k in 0..9 {
                    sum += tmp[r][k] * a_mat[c][k];
                }
                for k in 0..6 {
                    sum += b_mat[r][k] * q_diag[k] * b_mat[c][k];
                }
                next_cov[r][c] = sum;
                next_cov[c][r] = sum;
            }
        }
        let int_var = self.noise.integration_sigma * self.noise.integration_sigma * dt;
        for r in 6..9 {
            next_cov[r][r] += int_var;
        }
        self.cov = next_cov;
        self.dt += dt;
        self.sample_count += 1;
    }

    /// Computes exact `9 x 9` information matrix `cov^{-1}` via dense Cholesky.
    pub fn information_9x9(&self) -> Option<[[f64; 9]; 9]> {
        if !(self.dt > 1.0e-6) || self.sample_count == 0 {
            return None;
        }
        let mut cov = self.cov;
        // Tiny numerical ridge guards short 1-sample windows from singular position blocks.
        for i in 0..3 {
            cov[i][i] += 1.0e-10;
            cov[3 + i][3 + i] += 1.0e-8;
            cov[6 + i][6 + i] += 1.0e-8;
        }
        invert_spd_9x9(&cov)
    }

    /// Predicts state `j` from state `i` using the first-order bias-corrected preintegration.
    pub fn predict(&self, state_i: &NavState, gravity_w: [f64; 3]) -> NavState {
        let dbg = sub3(state_i.bg, self.lin_bg);
        let dba = sub3(state_i.ba, self.lin_ba);
        let dr_corr = mat3_mul(&self.delta_r, &so3_exp(mat3_vec(&self.j_r_bg, dbg)));
        let dv_corr = add3(
            add3(self.delta_v, mat3_vec(&self.j_v_bg, dbg)),
            mat3_vec(&self.j_v_ba, dba),
        );
        let dp_corr = add3(
            add3(self.delta_p, mat3_vec(&self.j_p_bg, dbg)),
            mat3_vec(&self.j_p_ba, dba),
        );
        let dt = self.dt;
        let rot_j = mat3_mul(&state_i.rot, &dr_corr);
        let vel_j = add3(
            add3(state_i.vel, scale3(gravity_w, dt)),
            mat3_vec(&state_i.rot, dv_corr),
        );
        let pos_j = add3(
            add3(
                add3(state_i.pos, scale3(state_i.vel, dt)),
                scale3(gravity_w, 0.5 * dt * dt),
            ),
            mat3_vec(&state_i.rot, dp_corr),
        );
        NavState {
            rot: rot_j,
            pos: pos_j,
            vel: vel_j,
            bg: state_i.bg,
            ba: state_i.ba,
        }
    }

    /// Evaluates the 9-DoF preintegration residual `[r_R(3), r_v(3), r_p(3)]` and exact
    /// analytical Jacobians `J_i (9 x 15)` wrt `[dphi_i, dp_i, dv_i, dbg_i, dba_i]` and
    /// `J_j (9 x 15)` wrt `[dphi_j, dp_j, dv_j, dbg_j, dba_j]` (zero in bias columns of `j`).
    pub fn residual_and_jacobians(
        &self,
        state_i: &NavState,
        state_j: &NavState,
        gravity_w: [f64; 3],
    ) -> ([f64; 9], [[f64; 15]; 9], [[f64; 15]; 9]) {
        let dbg = sub3(state_i.bg, self.lin_bg);
        let dba = sub3(state_i.ba, self.lin_ba);
        let phi_bg = mat3_vec(&self.j_r_bg, dbg);
        let dr_corr = mat3_mul(&self.delta_r, &so3_exp(phi_bg));
        let dv_corr = add3(
            add3(self.delta_v, mat3_vec(&self.j_v_bg, dbg)),
            mat3_vec(&self.j_v_ba, dba),
        );
        let dp_corr = add3(
            add3(self.delta_p, mat3_vec(&self.j_p_bg, dbg)),
            mat3_vec(&self.j_p_ba, dba),
        );

        let ri_t = mat3_transpose(&state_i.rot);
        let rj_t = mat3_transpose(&state_j.rot);
        let dt = self.dt;
        let dt2 = dt * dt;

        // 1. Rotation residual r_R = Log(dr_corr^T * R_i^T * R_j).
        let ri_t_rj = mat3_mul(&ri_t, &state_j.rot);
        let r_err = mat3_mul(&mat3_transpose(&dr_corr), &ri_t_rj);
        let res_r = so3_log(&r_err);

        // 2. Velocity residual r_v = R_i^T * (v_j - v_i - g * dt) - dv_corr.
        let dv_w = sub3(sub3(state_j.vel, state_i.vel), scale3(gravity_w, dt));
        let dv_i = mat3_vec(&ri_t, dv_w);
        let res_v = sub3(dv_i, dv_corr);

        // 3. Position residual r_p = R_i^T * (p_j - p_i - v_i * dt - 0.5 * g * dt^2) - dp_corr.
        let dp_w = sub3(
            sub3(sub3(state_j.pos, state_i.pos), scale3(state_i.vel, dt)),
            scale3(gravity_w, 0.5 * dt2),
        );
        let dp_i = mat3_vec(&ri_t, dp_w);
        let res_p = sub3(dp_i, dp_corr);

        let residual = [
            res_r[0], res_r[1], res_r[2], res_v[0], res_v[1], res_v[2], res_p[0], res_p[1],
            res_p[2],
        ];

        let mut ji = [[0.0_f64; 15]; 9];
        let mut jj = [[0.0_f64; 15]; 9];

        let jr_inv = so3_right_jacobian_inv(res_r);
        let rj_t_ri = mat3_mul(&rj_t, &state_i.rot);
        let dr_dphi_i = mat3_neg(&mat3_mul(&jr_inv, &rj_t_ri));
        let dr_dphi_j = jr_inv;
        let dr_dbg = mat3_neg(&mat3_mul(
            &mat3_mul(&jr_inv, &mat3_transpose(&r_err)),
            &mat3_mul(&so3_right_jacobian(phi_bg), &self.j_r_bg),
        ));

        let dv_dphi_i = skew3(dv_i);
        let dp_dphi_i = skew3(dp_i);
        let neg_ri_t = mat3_neg(&ri_t);
        let neg_ri_t_dt = mat3_scale(&ri_t, -dt);
        let neg_jv_bg = mat3_neg(&self.j_v_bg);
        let neg_jv_ba = mat3_neg(&self.j_v_ba);
        let neg_jp_bg = mat3_neg(&self.j_p_bg);
        let neg_jp_ba = mat3_neg(&self.j_p_ba);

        let put3 = |dst: &mut [[f64; 15]; 9], row0: usize, col0: usize, blk: &Mat3| {
            for r in 0..3 {
                for c in 0..3 {
                    dst[row0 + r][col0 + c] = blk[r][c];
                }
            }
        };

        // Row 0..3: r_R
        put3(&mut ji, 0, 0, &dr_dphi_i);
        put3(&mut ji, 0, 9, &dr_dbg);
        put3(&mut jj, 0, 0, &dr_dphi_j);

        // Row 3..6: r_v
        put3(&mut ji, 3, 0, &dv_dphi_i);
        put3(&mut ji, 3, 6, &neg_ri_t);
        put3(&mut ji, 3, 9, &neg_jv_bg);
        put3(&mut ji, 3, 12, &neg_jv_ba);
        put3(&mut jj, 3, 6, &ri_t);

        // Row 6..9: r_p
        put3(&mut ji, 6, 0, &dp_dphi_i);
        put3(&mut ji, 6, 3, &neg_ri_t);
        put3(&mut ji, 6, 6, &neg_ri_t_dt);
        put3(&mut ji, 6, 9, &neg_jp_bg);
        put3(&mut ji, 6, 12, &neg_jp_ba);
        put3(&mut jj, 6, 3, &ri_t);

        (residual, ji, jj)
    }
}

/// Exact SPD `9 x 9` matrix inversion via Cholesky factorization.
fn invert_spd_9x9(a: &[[f64; 9]; 9]) -> Option<[[f64; 9]; 9]> {
    let mut l = [[0.0_f64; 9]; 9];
    for i in 0..9 {
        for j in 0..=i {
            let mut sum = a[i][j];
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(sum > 0.0) || !sum.is_finite() {
                    return None;
                }
                l[i][j] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    let mut inv = [[0.0_f64; 9]; 9];
    for col in 0..9 {
        let mut y = [0.0_f64; 9];
        for i in 0..9 {
            let mut sum = if i == col { 1.0 } else { 0.0 };
            for k in 0..i {
                sum -= l[i][k] * y[k];
            }
            y[i] = sum / l[i][i];
        }
        let mut x = [0.0_f64; 9];
        for i in (0..9).rev() {
            let mut sum = y[i];
            for k in (i + 1)..9 {
                sum -= l[k][i] * x[k];
            }
            x[i] = sum / l[i][i];
        }
        for i in 0..9 {
            inv[i][col] = x[i];
        }
    }
    // Symmetrize floating-point rounding.
    for i in 0..9 {
        for j in (i + 1)..9 {
            let avg = 0.5 * (inv[i][j] + inv[j][i]);
            inv[i][j] = avg;
            inv[j][i] = avg;
        }
    }
    Some(inv)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_preint(bg: [f64; 3], ba: [f64; 3]) -> ImuPreintegrator {
        let mut pre = ImuPreintegrator::new(bg, ba, ImuNoiseParams::default());
        let dt = 0.005;
        for k in 0..80 {
            let t = k as f64 * dt;
            let gyr = [0.25 * (2.0 * t).sin(), -0.18 * (1.7 * t).cos(), 0.35];
            let acc = [0.6 * t.cos(), -0.4 * (1.3 * t).sin(), 9.81 + 0.3 * t.sin()];
            pre.integrate(gyr, acc, dt);
        }
        pre
    }

    // First-order bias Jacobians must match direct re-integration to <1e-6.
    #[test]
    fn bias_jacobians_match_reintegration() {
        let bg0 = [0.01, -0.02, 0.015];
        let ba0 = [0.05, -0.04, 0.08];
        let pre = synthetic_preint(bg0, ba0);
        let eps = 1.0e-6;

        for axis in 0..3 {
            let mut bg_p = bg0;
            let mut bg_m = bg0;
            bg_p[axis] += eps;
            bg_m[axis] -= eps;
            let pp = synthetic_preint(bg_p, ba0);
            let pm = synthetic_preint(bg_m, ba0);

            let num_dr = scale3(
                so3_log(&mat3_mul(&mat3_transpose(&pm.delta_r), &pp.delta_r)),
                0.5 / eps,
            );
            let num_dv = scale3(sub3(pp.delta_v, pm.delta_v), 0.5 / eps);
            let num_dp = scale3(sub3(pp.delta_p, pm.delta_p), 0.5 / eps);

            for r in 0..3 {
                assert!(
                    (num_dr[r] - pre.j_r_bg[r][axis]).abs() < 1.0e-6,
                    "J_r_bg[{r}][{axis}]: num={} ana={}",
                    num_dr[r],
                    pre.j_r_bg[r][axis]
                );
                assert!(
                    (num_dv[r] - pre.j_v_bg[r][axis]).abs() < 1.0e-6,
                    "J_v_bg[{r}][{axis}]: num={} ana={}",
                    num_dv[r],
                    pre.j_v_bg[r][axis]
                );
                assert!(
                    (num_dp[r] - pre.j_p_bg[r][axis]).abs() < 1.0e-6,
                    "J_p_bg[{r}][{axis}]: num={} ana={}",
                    num_dp[r],
                    pre.j_p_bg[r][axis]
                );
            }

            let mut ba_p = ba0;
            let mut ba_m = ba0;
            ba_p[axis] += eps;
            ba_m[axis] -= eps;
            let ap = synthetic_preint(bg0, ba_p);
            let am = synthetic_preint(bg0, ba_m);
            let num_dv_a = scale3(sub3(ap.delta_v, am.delta_v), 0.5 / eps);
            let num_dp_a = scale3(sub3(ap.delta_p, am.delta_p), 0.5 / eps);
            for r in 0..3 {
                assert!(
                    (num_dv_a[r] - pre.j_v_ba[r][axis]).abs() < 1.0e-6,
                    "J_v_ba[{r}][{axis}]: num={} ana={}",
                    num_dv_a[r],
                    pre.j_v_ba[r][axis]
                );
                assert!(
                    (num_dp_a[r] - pre.j_p_ba[r][axis]).abs() < 1.0e-6,
                    "J_p_ba[{r}][{axis}]: num={} ana={}",
                    num_dp_a[r],
                    pre.j_p_ba[r][axis]
                );
            }
        }
    }

    // All 9 x 15 analytical factor Jacobians wrt state_i and state_j must match central FD <1e-6.
    #[test]
    fn factor_jacobians_match_fd() {
        let pre = synthetic_preint([0.005, -0.008, 0.004], [0.03, -0.02, 0.04]);
        let si = NavState {
            rot: so3_exp([0.21, -0.17, 0.85]),
            pos: [1.5, -2.3, 0.7],
            vel: [0.8, -0.4, 0.15],
            bg: [0.012, -0.003, -0.005],
            ba: [0.06, -0.05, 0.01],
        };
        let mut sj = pre.predict(&si, DEFAULT_GRAVITY_WORLD);
        // Perturb state_j away from zero residual to exercise nonlinear J_r^{-1}(r_R).
        sj = sj.retract(&[
            0.07, -0.05, 0.09, 0.12, -0.08, 0.06, -0.10, 0.09, -0.04, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0,
        ]);

        let (_, ji, jj) = pre.residual_and_jacobians(&si, &sj, DEFAULT_GRAVITY_WORLD);
        let eps = 1.0e-6;
        for col in 0..15 {
            let mut dp = [0.0; 15];
            let mut dm = [0.0; 15];
            dp[col] = eps;
            dm[col] = -eps;

            let (rp_i, _, _) = pre.residual_and_jacobians(&si.retract(&dp), &sj, DEFAULT_GRAVITY_WORLD);
            let (rm_i, _, _) = pre.residual_and_jacobians(&si.retract(&dm), &sj, DEFAULT_GRAVITY_WORLD);
            let (rp_j, _, _) = pre.residual_and_jacobians(&si, &sj.retract(&dp), DEFAULT_GRAVITY_WORLD);
            let (rm_j, _, _) = pre.residual_and_jacobians(&si, &sj.retract(&dm), DEFAULT_GRAVITY_WORLD);

            for row in 0..9 {
                let fd_i = (rp_i[row] - rm_i[row]) / (2.0 * eps);
                let fd_j = (rp_j[row] - rm_j[row]) / (2.0 * eps);
                assert!(
                    (fd_i - ji[row][col]).abs() < 1.0e-6,
                    "Ji[{row}][{col}]: fd={fd_i:.8} ana={:.8}",
                    ji[row][col]
                );
                assert!(
                    (fd_j - jj[row][col]).abs() < 1.0e-6,
                    "Jj[{row}][{col}]: fd={fd_j:.8} ana={:.8}",
                    jj[row][col]
                );
            }
        }

        // Verify 9x9 information matrix is exact inverse of SPD covariance.
        let info = pre.information_9x9().expect("SPD 9x9 information");
        for r in 0..9 {
            for c in 0..9 {
                let mut prod = 0.0;
                for k in 0..9 {
                    let cov_rk = pre.cov[r][k]
                        + if r == k {
                            if r < 3 { 1e-10 } else { 1e-8 }
                        } else {
                            0.0
                        };
                    prod += cov_rk * info[k][c];
                }
                let target = if r == c { 1.0 } else { 0.0 };
                assert!((prod - target).abs() < 1.0e-6, "cov*info[{r}][{c}]={prod}");
            }
        }
    }
}
