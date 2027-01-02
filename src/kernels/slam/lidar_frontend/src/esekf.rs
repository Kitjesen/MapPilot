//! Deterministic 21-state transport-augmented Error-State Extended Kalman Filter
//! (`SO(3) x R^18`) propagation, Pose6 Woodbury / Full21 IEKF update, and
//! Joseph-form small-dimension EKF measurement update for LTLIO.

use crate::math::{
    add3, is_finite3, is_finite_mat3, mat3_mul, mat3_vec, norm3, norm_sq3, quat_wxyz_to_rot,
    row_major_to_mat3, scale3, sub3, transpose3,
};

pub const STATE_DIM: usize = 21;
pub const POSE_DIM: usize = 6;

pub const STATE_R: usize = 0;
pub const STATE_P: usize = 3;
pub const STATE_V: usize = 6;
pub const STATE_BW: usize = 9;
pub const STATE_BA: usize = 12;
pub const STATE_G: usize = 15;
pub const STATE_Z: usize = 18;
pub const STATE_VZ: usize = 19;
pub const STATE_AZ: usize = 20;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamEskfState {
    pub q_wxyz: [f64; 4],
    pub p: [f64; 3],
    pub v: [f64; 3],
    pub bw: [f64; 3],
    pub ba: [f64; 3],
    pub g: [f64; 3],
    pub z: f64,
    pub vz: f64,
    pub az: f64,
    pub time: f64,
    /// Row-major 21x21 error-state covariance matrix `P`.
    pub cov: [f64; STATE_DIM * STATE_DIM],
    pub in_elevator: u8,
    pub _pad: [u8; 7],
}

impl Default for LtSlamEskfState {
    fn default() -> Self {
        Self {
            q_wxyz: [1.0, 0.0, 0.0, 0.0],
            p: [0.0; 3],
            v: [0.0; 3],
            bw: [0.0; 3],
            ba: [0.0; 3],
            g: [0.0, 0.0, -9.80665],
            z: 0.0,
            vz: 0.0,
            az: 0.0,
            time: 0.0,
            cov: [0.0; STATE_DIM * STATE_DIM],
            in_elevator: 0,
            _pad: [0; 7],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamEskfNoise {
    pub gyro_noise_var: f64,
    pub acc_noise_var: f64,
    pub gyro_bias_rw_var: f64,
    pub acc_bias_rw_var: f64,
    pub gravity_noise_var: f64,
    pub elevator_acc_noise_var: f64,
}

impl Default for LtSlamEskfNoise {
    fn default() -> Self {
        // Matched to upstream FAST-LIO2 Mid-360 (`acc_cov=0.1, gyr_cov=0.1,
        // b_acc_cov=1e-4, b_gyr_cov=1e-4` applied as `Q * dt^2`) at 200 Hz (`dt = 0.005 s`),
        // expressed as continuous-time PSD (`Q_c = Q_fastlio * dt`) for `predict`'s `Q * dt`.
        Self {
            gyro_noise_var: 5.0e-4,
            acc_noise_var: 5.0e-4,
            gyro_bias_rw_var: 5.0e-7,
            acc_bias_rw_var: 5.0e-7,
            gravity_noise_var: 1.0e-9,
            elevator_acc_noise_var: 1.0e-1,
        }
    }
}

// ============================================================================
// SO(3), Quaternion & Fixed-Dimension Linear Algebra Helpers
// ============================================================================

#[inline]
pub fn skew3(a: [f64; 3]) -> [[f64; 3]; 3] {
    [
        [0.0, -a[2], a[1]],
        [a[2], 0.0, -a[0]],
        [-a[1], a[0], 0.0],
    ]
}

#[inline]
pub fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

#[inline]
pub fn quat_conj(q: [f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

#[inline]
pub fn quat_normalize(q: [f64; 4]) -> Option<[f64; 4]> {
    if !q.iter().all(|v| v.is_finite()) {
        return None;
    }
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if !(n > 0.0) || !n.is_finite() {
        return None;
    }
    Some([q[0] / n, q[1] / n, q[2] / n, q[3] / n])
}

#[inline]
pub fn so3_exp_quat(dtheta: [f64; 3]) -> [f64; 4] {
    let th_sq = norm_sq3(dtheta);
    if th_sq < 1.0e-12 {
        let s = 0.5 - th_sq / 48.0;
        let q = [1.0 - th_sq / 8.0, dtheta[0] * s, dtheta[1] * s, dtheta[2] * s];
        quat_normalize(q).unwrap_or([1.0, 0.0, 0.0, 0.0])
    } else {
        let th = th_sq.sqrt();
        let half = 0.5 * th;
        let s = half.sin() / th;
        [half.cos(), dtheta[0] * s, dtheta[1] * s, dtheta[2] * s]
    }
}

/// Exact Rodrigues exponential map `Exp(ang_vel * dt)` on `SO(3)`.
#[inline]
pub fn so3_exp(ang_vel: [f64; 3], dt: f64) -> Option<[[f64; 3]; 3]> {
    if !is_finite3(ang_vel) || !dt.is_finite() {
        return None;
    }
    let v = scale3(ang_vel, dt);
    let th_sq = norm_sq3(v);
    let k = skew3(v);
    let k2 = mat3_mul(&k, &k);
    let (c1, c2) = if th_sq < 1.0e-12 {
        (1.0 - th_sq / 6.0, 0.5 - th_sq / 24.0)
    } else {
        let th = th_sq.sqrt();
        (th.sin() / th, (1.0 - th.cos()) / th_sq)
    };
    let mut r = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let eye = if i == j { 1.0 } else { 0.0 };
            r[i][j] = eye + c1 * k[i][j] + c2 * k2[i][j];
        }
    }
    Some(r)
}

/// Shepperd's method converting a 3x3 rotation matrix to unit quaternion `[w, x, y, z]`.
fn rot_to_quat_wxyz(r: &[[f64; 3]; 3]) -> Option<[f64; 4]> {
    if !is_finite_mat3(r) {
        return None;
    }
    let trace = r[0][0] + r[1][1] + r[2][2];
    let q = if trace > 0.0 {
        let s = (trace + 1.0).max(0.0).sqrt() * 2.0;
        [
            0.25 * s,
            (r[2][1] - r[1][2]) / s,
            (r[0][2] - r[2][0]) / s,
            (r[1][0] - r[0][1]) / s,
        ]
    } else if r[0][0] > r[1][1] && r[0][0] > r[2][2] {
        let s = (1.0 + r[0][0] - r[1][1] - r[2][2]).max(0.0).sqrt() * 2.0;
        [
            (r[2][1] - r[1][2]) / s,
            0.25 * s,
            (r[0][1] + r[1][0]) / s,
            (r[0][2] + r[2][0]) / s,
        ]
    } else if r[1][1] > r[2][2] {
        let s = (1.0 + r[1][1] - r[0][0] - r[2][2]).max(0.0).sqrt() * 2.0;
        [
            (r[0][2] - r[2][0]) / s,
            (r[0][1] + r[1][0]) / s,
            0.25 * s,
            (r[1][2] + r[2][1]) / s,
        ]
    } else {
        let s = (1.0 + r[2][2] - r[0][0] - r[1][1]).max(0.0).sqrt() * 2.0;
        [
            (r[1][0] - r[0][1]) / s,
            (r[0][2] + r[2][0]) / s,
            (r[1][2] + r[2][1]) / s,
            0.25 * s,
        ]
    };
    quat_normalize(q)
}

#[inline]
fn quat_to_so3_log(q_unit: [f64; 4]) -> [f64; 3] {
    // Ensure shortest-arc representative (w >= 0) so angle is in [0, pi].
    let (qw, qx, qy, qz) = if q_unit[0] < 0.0 {
        (-q_unit[0], -q_unit[1], -q_unit[2], -q_unit[3])
    } else {
        (q_unit[0], q_unit[1], q_unit[2], q_unit[3])
    };
    let v_norm = (qx * qx + qy * qy + qz * qz).sqrt();
    if v_norm < 1.0e-12 {
        [2.0 * qx, 2.0 * qy, 2.0 * qz]
    } else {
        let scale = 2.0 * v_norm.atan2(qw) / v_norm;
        [qx * scale, qy * scale, qz * scale]
    }
}

/// Exact `SO(3)` logarithm `Log(R)` preserving precision near both `0` and `pi`.
#[inline]
pub fn so3_log(r: &[[f64; 3]; 3]) -> Option<[f64; 3]> {
    let q = rot_to_quat_wxyz(r)?;
    Some(quat_to_so3_log(q))
}

/// Left Jacobian `A_T(v) = I + ((1 - cos th)/th^2) [v]_x + ((th - sin th)/th^3) [v]_x^2`
/// matching `ESEKF.cpp::A_T`.
#[inline]
pub fn so3_a_t(v: [f64; 3]) -> [[f64; 3]; 3] {
    let th_sq = norm_sq3(v);
    let th = th_sq.sqrt();
    let k = skew3(v);
    let k2 = mat3_mul(&k, &k);
    let (c1, c2) = if th < 1.0e-6 {
        (0.5, 1.0 / 6.0)
    } else {
        ((1.0 - th.cos()) / th_sq, (th - th.sin()) / (th_sq * th))
    };
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            let eye = if i == j { 1.0 } else { 0.0 };
            out[i][j] = eye + c1 * k[i][j] + c2 * k2[i][j];
        }
    }
    out
}

#[inline]
fn ezu_from_g(g: [f64; 3]) -> [f64; 3] {
    let n = norm3(g);
    if n.is_finite() && n > 1.0e-6 {
        scale3(g, -1.0 / n)
    } else {
        [0.0, 0.0, 1.0]
    }
}

/// Solves `A * X = B` for `A: N x N`, `B: N x M` using partial-pivoting LU.
fn lu_solve<const N: usize, const M: usize>(
    a: &[[f64; N]; N],
    b: &[[f64; M]; N],
) -> Option<[[f64; M]; N]> {
    let mut lu = *a;
    let mut rhs = *b;
    for col in 0..N {
        let mut pivot_row = col;
        let mut max_abs = lu[col][col].abs();
        for r in (col + 1)..N {
            let v = lu[r][col].abs();
            if v > max_abs {
                max_abs = v;
                pivot_row = r;
            }
        }
        if !max_abs.is_finite() || max_abs == 0.0 {
            return None;
        }
        if pivot_row != col {
            lu.swap(col, pivot_row);
            rhs.swap(col, pivot_row);
        }
        let diag = lu[col][col];
        for r in (col + 1)..N {
            let factor = lu[r][col] / diag;
            lu[r][col] = 0.0;
            for c in (col + 1)..N {
                lu[r][c] -= factor * lu[col][c];
            }
            for c in 0..M {
                rhs[r][c] -= factor * rhs[col][c];
            }
        }
    }
    let mut x = [[0.0; M]; N];
    for r in (0..N).rev() {
        let diag = lu[r][r];
        if !diag.is_finite() || diag == 0.0 {
            return None;
        }
        for c in 0..M {
            let mut sum = rhs[r][c];
            for k in (r + 1)..N {
                sum -= lu[r][k] * x[k][c];
            }
            let val = sum / diag;
            if !val.is_finite() {
                return None;
            }
            x[r][c] = val;
        }
    }
    Some(x)
}

/// Symmetric `L D L^T` solver for small `m x m` (`1 <= m <= 6`) matrices with
/// `1e-9` diagonal damping retry matching `ElevatorProcess.h::ekfUpdate`.
fn ldlt_invert_small(s_in: &[f64], m: usize) -> Option<[f64; 36]> {
    fn factor_and_invert(a: &[[f64; 6]; 6], m: usize) -> Option<[f64; 36]> {
        let mut l = [[0.0_f64; 6]; 6];
        let mut d = [0.0_f64; 6];
        for i in 0..m {
            l[i][i] = 1.0;
            let mut sum = a[i][i];
            for k in 0..i {
                sum -= l[i][k] * l[i][k] * d[k];
            }
            if !sum.is_finite() || sum.abs() <= 1.0e-18 {
                return None;
            }
            d[i] = sum;
            for j in (i + 1)..m {
                let mut s = a[j][i];
                for k in 0..i {
                    s -= l[j][k] * l[i][k] * d[k];
                }
                l[j][i] = s / d[i];
                if !l[j][i].is_finite() {
                    return None;
                }
            }
        }
        let mut inv = [0.0_f64; 36];
        for col in 0..m {
            let mut y = [0.0_f64; 6];
            for i in 0..m {
                let mut s = if i == col { 1.0 } else { 0.0 };
                for k in 0..i {
                    s -= l[i][k] * y[k];
                }
                y[i] = s;
            }
            let mut z = [0.0_f64; 6];
            for i in 0..m {
                z[i] = y[i] / d[i];
            }
            let mut x = [0.0_f64; 6];
            for i in (0..m).rev() {
                let mut s = z[i];
                for k in (i + 1)..m {
                    s -= l[k][i] * x[k];
                }
                if !s.is_finite() {
                    return None;
                }
                x[i] = s;
            }
            for i in 0..m {
                inv[i * m + col] = x[i];
            }
        }
        Some(inv)
    }

    if m == 0 || m > 6 || s_in.len() < m * m {
        return None;
    }
    let mut a = [[0.0_f64; 6]; 6];
    for r in 0..m {
        for c in 0..m {
            let v = s_in[r * m + c];
            if !v.is_finite() {
                return None;
            }
            a[r][c] = v;
        }
    }
    for r in 0..m {
        for c in (r + 1)..m {
            let sym = 0.5 * (a[r][c] + a[c][r]);
            a[r][c] = sym;
            a[c][r] = sym;
        }
    }
    if let Some(inv) = factor_and_invert(&a, m) {
        return Some(inv);
    }
    for i in 0..m {
        a[i][i] += 1.0e-9;
    }
    factor_and_invert(&a, m)
}

#[inline]
fn cov_to_mat(cov: &[f64; STATE_DIM * STATE_DIM]) -> [[f64; STATE_DIM]; STATE_DIM] {
    let mut m = [[0.0; STATE_DIM]; STATE_DIM];
    for r in 0..STATE_DIM {
        m[r].copy_from_slice(&cov[r * STATE_DIM..(r + 1) * STATE_DIM]);
    }
    m
}

#[inline]
fn mat_to_cov(m: &[[f64; STATE_DIM]; STATE_DIM], out: &mut [f64; STATE_DIM * STATE_DIM]) {
    for r in 0..STATE_DIM {
        out[r * STATE_DIM..(r + 1) * STATE_DIM].copy_from_slice(&m[r]);
    }
}

#[inline]
fn symmetrize_21(m: &mut [[f64; STATE_DIM]; STATE_DIM]) {
    for r in 0..STATE_DIM {
        for c in (r + 1)..STATE_DIM {
            let s = 0.5 * (m[r][c] + m[c][r]);
            m[r][c] = s;
            m[c][r] = s;
        }
    }
}

#[inline]
fn congruence_rot3(p: &mut [[f64; STATE_DIM]; STATE_DIM], r3: &[[f64; 3]; 3]) {
    let mut top = [[0.0_f64; STATE_DIM]; 3];
    for r in 0..3 {
        for c in 0..STATE_DIM {
            top[r][c] = r3[r][0] * p[0][c] + r3[r][1] * p[1][c] + r3[r][2] * p[2][c];
        }
    }
    p[0] = top[0];
    p[1] = top[1];
    p[2] = top[2];

    let r3_t = transpose3(r3);
    for row in p.iter_mut() {
        let (c0, c1, c2) = (row[0], row[1], row[2]);
        row[0] = c0 * r3_t[0][0] + c1 * r3_t[1][0] + c2 * r3_t[2][0];
        row[1] = c0 * r3_t[0][1] + c1 * r3_t[1][1] + c2 * r3_t[2][1];
        row[2] = c0 * r3_t[0][2] + c1 * r3_t[1][2] + c2 * r3_t[2][2];
    }
}

// ============================================================================
// 1. Error-State Boxminus (s1 [-] s2) & Nominal Kinematics Propagation
// ============================================================================

/// Computes `s1 [-] s2` in the 21-dimensional error-state tangent space:
/// `es[0..3] = Log(s2.q^{-1} * s1.q)`, linear difference for remaining components.
pub fn error_state(s1: &LtSlamEskfState, s2: &LtSlamEskfState) -> Result<[f64; STATE_DIM], &'static str> {
    let q1 = quat_normalize(s1.q_wxyz).ok_or("non-finite or zero s1.q")?;
    let q2 = quat_normalize(s2.q_wxyz).ok_or("non-finite or zero s2.q")?;
    let q_rel = quat_normalize(quat_mul(quat_conj(q2), q1)).ok_or("invalid relative quaternion")?;
    let dtheta = quat_to_so3_log(q_rel);
    let mut es = [0.0_f64; STATE_DIM];
    es[0] = dtheta[0];
    es[1] = dtheta[1];
    es[2] = dtheta[2];
    for i in 0..3 {
        es[STATE_P + i] = s1.p[i] - s2.p[i];
        es[STATE_V + i] = s1.v[i] - s2.v[i];
        es[STATE_BW + i] = s1.bw[i] - s2.bw[i];
        es[STATE_BA + i] = s1.ba[i] - s2.ba[i];
        es[STATE_G + i] = s1.g[i] - s2.g[i];
    }
    es[STATE_Z] = s1.z - s2.z;
    es[STATE_VZ] = s1.vz - s2.vz;
    es[STATE_AZ] = s1.az - s2.az;
    Ok(es)
}

/// Deterministic 21-state IMU kinematics and covariance propagation (`IMUProcess::predictOnce`).
/// Computes `P_next = F * P_prev * F^T + U * Q * U^T * dt`, preserving both ordinary
/// and elevator-transport modes identically.
pub fn predict(
    prev: &LtSlamEskfState,
    acc_b: [f64; 3],
    gyr_b: [f64; 3],
    dt: f64,
    stamp: f64,
    noise: &LtSlamEskfNoise,
) -> Result<LtSlamEskfState, &'static str> {
    if !is_finite3(acc_b) || !is_finite3(gyr_b) || !dt.is_finite() || !stamp.is_finite() {
        return Err("non-finite IMU input or timestamp");
    }
    let q_prev = quat_normalize(prev.q_wxyz).ok_or("invalid prev.q")?;
    let mut nxt = *prev;
    nxt.time = stamp;

    // 1. Attitude propagation (right multiplication by incremental body rotation).
    let omega = sub3(gyr_b, prev.bw);
    let dtheta = scale3(omega, dt);
    let dq = so3_exp_quat(dtheta);
    nxt.q_wxyz = quat_normalize(quat_mul(q_prev, dq)).ok_or("quaternion normalization failed")?;

    // 2. World-frame linear acceleration.
    let r_nxt = quat_wxyz_to_rot(nxt.q_wxyz).ok_or("invalid propagated rotation")?;
    let acc_unbiased = sub3(acc_b, prev.ba);
    let mut acc_w = add3(mat3_vec(&r_nxt, acc_unbiased), prev.g);
    let in_elev = prev.in_elevator != 0;
    if in_elev {
        let ezu = ezu_from_g(prev.g);
        acc_w = sub3(acc_w, scale3(ezu, prev.az));
    }

    // 3. Position, velocity, and optional transport substate.
    let dt2 = dt * dt;
    let half_dt2 = 0.5 * dt2;
    for i in 0..3 {
        nxt.p[i] = prev.p[i] + prev.v[i] * dt + half_dt2 * acc_w[i];
        nxt.v[i] = prev.v[i] + acc_w[i] * dt;
    }
    if in_elev {
        nxt.z = prev.z + prev.vz * dt + half_dt2 * prev.az;
        nxt.vz = prev.vz + prev.az * dt;
    }

    // 4. Exact block-sparse `P_next = F * P_prev * F^T + U * Q * U^T * dt` without
    //    materializing dense 21x21 `F` or running 21^3 zero-checked loops.
    let skew_w = skew3(omega);
    let skew_a = skew3(acc_unbiased);
    let a_vr = mat3_mul(&r_nxt, &skew_a);

    let f_rr = [
        [1.0 - dt * skew_w[0][0], -dt * skew_w[0][1], -dt * skew_w[0][2]],
        [-dt * skew_w[1][0], 1.0 - dt * skew_w[1][1], -dt * skew_w[1][2]],
        [-dt * skew_w[2][0], -dt * skew_w[2][1], 1.0 - dt * skew_w[2][2]],
    ];
    let f_vr = [
        [-dt * a_vr[0][0], -dt * a_vr[0][1], -dt * a_vr[0][2]],
        [-dt * a_vr[1][0], -dt * a_vr[1][1], -dt * a_vr[1][2]],
        [-dt * a_vr[2][0], -dt * a_vr[2][1], -dt * a_vr[2][2]],
    ];
    let f_vba = [
        [-dt * r_nxt[0][0], -dt * r_nxt[0][1], -dt * r_nxt[0][2]],
        [-dt * r_nxt[1][0], -dt * r_nxt[1][1], -dt * r_nxt[1][2]],
        [-dt * r_nxt[2][0], -dt * r_nxt[2][1], -dt * r_nxt[2][2]],
    ];

    let p_prev = cov_to_mat(&prev.cov);
    let mut fp = p_prev;

    // Step 4a: `FP = F * P_prev` (rows 9..18 and 20 are exact identity; 18..20 identity if !in_elev).
    for r in 0..3 {
        let (rr0, rr1, rr2) = (f_rr[r][0], f_rr[r][1], f_rr[r][2]);
        let (vr0, vr1, vr2) = (f_vr[r][0], f_vr[r][1], f_vr[r][2]);
        let (vb0, vb1, vb2) = (f_vba[r][0], f_vba[r][1], f_vba[r][2]);
        for j in 0..STATE_DIM {
            fp[STATE_R + r][j] =
                rr0 * p_prev[0][j] + rr1 * p_prev[1][j] + rr2 * p_prev[2][j] - dt * p_prev[STATE_BW + r][j];
            fp[STATE_V + r][j] = p_prev[STATE_V + r][j]
                + vr0 * p_prev[0][j]
                + vr1 * p_prev[1][j]
                + vr2 * p_prev[2][j]
                + vb0 * p_prev[12][j]
                + vb1 * p_prev[13][j]
                + vb2 * p_prev[14][j];
        }
    }
    if !in_elev {
        for r in 0..3 {
            for j in 0..STATE_DIM {
                fp[STATE_P + r][j] = p_prev[STATE_P + r][j] + dt * p_prev[STATE_V + r][j];
            }
        }
    } else {
        let f_pr = [
            [-half_dt2 * a_vr[0][0], -half_dt2 * a_vr[0][1], -half_dt2 * a_vr[0][2]],
            [-half_dt2 * a_vr[1][0], -half_dt2 * a_vr[1][1], -half_dt2 * a_vr[1][2]],
            [-half_dt2 * a_vr[2][0], -half_dt2 * a_vr[2][1], -half_dt2 * a_vr[2][2]],
        ];
        let f_pba = [
            [-half_dt2 * r_nxt[0][0], -half_dt2 * r_nxt[0][1], -half_dt2 * r_nxt[0][2]],
            [-half_dt2 * r_nxt[1][0], -half_dt2 * r_nxt[1][1], -half_dt2 * r_nxt[1][2]],
            [-half_dt2 * r_nxt[2][0], -half_dt2 * r_nxt[2][1], -half_dt2 * r_nxt[2][2]],
        ];
        for r in 0..3 {
            let (pr0, pr1, pr2) = (f_pr[r][0], f_pr[r][1], f_pr[r][2]);
            let (pb0, pb1, pb2) = (f_pba[r][0], f_pba[r][1], f_pba[r][2]);
            for j in 0..STATE_DIM {
                fp[STATE_P + r][j] = p_prev[STATE_P + r][j]
                    + dt * p_prev[STATE_V + r][j]
                    + pr0 * p_prev[0][j]
                    + pr1 * p_prev[1][j]
                    + pr2 * p_prev[2][j]
                    + pb0 * p_prev[12][j]
                    + pb1 * p_prev[13][j]
                    + pb2 * p_prev[14][j];
            }
        }
        for j in 0..STATE_DIM {
            fp[STATE_P + 2][j] -= half_dt2 * p_prev[STATE_AZ][j];
            fp[STATE_V + 2][j] -= dt * p_prev[STATE_AZ][j];
            fp[STATE_Z][j] = p_prev[STATE_Z][j] + dt * p_prev[STATE_VZ][j] + half_dt2 * p_prev[STATE_AZ][j];
            fp[STATE_VZ][j] = p_prev[STATE_VZ][j] + dt * p_prev[STATE_AZ][j];
        }
    }

    // Step 4b: `P_next = FP * F^T` written directly into `nxt.cov`.
    if !in_elev {
        for i in 0..STATE_DIM {
            let row = &fp[i];
            let out = &mut nxt.cov[i * STATE_DIM..(i + 1) * STATE_DIM];
            out[9..STATE_DIM].copy_from_slice(&row[9..STATE_DIM]);
            let (r0, r1, r2) = (row[0], row[1], row[2]);
            let (b0, b1, b2) = (row[12], row[13], row[14]);
            for c in 0..3 {
                out[c] = r0 * f_rr[c][0] + r1 * f_rr[c][1] + r2 * f_rr[c][2] - dt * row[STATE_BW + c];
                out[STATE_P + c] = row[STATE_P + c] + dt * row[STATE_V + c];
                out[STATE_V + c] = row[STATE_V + c]
                    + r0 * f_vr[c][0]
                    + r1 * f_vr[c][1]
                    + r2 * f_vr[c][2]
                    + b0 * f_vba[c][0]
                    + b1 * f_vba[c][1]
                    + b2 * f_vba[c][2];
            }
        }
    } else {
        let f_pr = [
            [-half_dt2 * a_vr[0][0], -half_dt2 * a_vr[0][1], -half_dt2 * a_vr[0][2]],
            [-half_dt2 * a_vr[1][0], -half_dt2 * a_vr[1][1], -half_dt2 * a_vr[1][2]],
            [-half_dt2 * a_vr[2][0], -half_dt2 * a_vr[2][1], -half_dt2 * a_vr[2][2]],
        ];
        let f_pba = [
            [-half_dt2 * r_nxt[0][0], -half_dt2 * r_nxt[0][1], -half_dt2 * r_nxt[0][2]],
            [-half_dt2 * r_nxt[1][0], -half_dt2 * r_nxt[1][1], -half_dt2 * r_nxt[1][2]],
            [-half_dt2 * r_nxt[2][0], -half_dt2 * r_nxt[2][1], -half_dt2 * r_nxt[2][2]],
        ];
        for i in 0..STATE_DIM {
            let row = &fp[i];
            let out = &mut nxt.cov[i * STATE_DIM..(i + 1) * STATE_DIM];
            out[9..18].copy_from_slice(&row[9..18]);
            out[STATE_AZ] = row[STATE_AZ];
            let (r0, r1, r2) = (row[0], row[1], row[2]);
            let (b0, b1, b2) = (row[12], row[13], row[14]);
            let az = row[STATE_AZ];
            for c in 0..3 {
                out[c] = r0 * f_rr[c][0] + r1 * f_rr[c][1] + r2 * f_rr[c][2] - dt * row[STATE_BW + c];
                out[STATE_P + c] = row[STATE_P + c]
                    + dt * row[STATE_V + c]
                    + r0 * f_pr[c][0]
                    + r1 * f_pr[c][1]
                    + r2 * f_pr[c][2]
                    + b0 * f_pba[c][0]
                    + b1 * f_pba[c][1]
                    + b2 * f_pba[c][2];
                out[STATE_V + c] = row[STATE_V + c]
                    + r0 * f_vr[c][0]
                    + r1 * f_vr[c][1]
                    + r2 * f_vr[c][2]
                    + b0 * f_vba[c][0]
                    + b1 * f_vba[c][1]
                    + b2 * f_vba[c][2];
            }
            out[STATE_P + 2] -= half_dt2 * az;
            out[STATE_V + 2] -= dt * az;
            out[STATE_Z] = row[STATE_Z] + dt * row[STATE_VZ] + half_dt2 * az;
            out[STATE_VZ] = row[STATE_VZ] + dt * az;
        }
    }

    // Add `U * Q * U^T * dt`.
    let q_gyr = noise.gyro_noise_var * dt;
    let q_acc = noise.acc_noise_var * dt;
    let q_bw = noise.gyro_bias_rw_var * dt;
    let q_ba = noise.acc_bias_rw_var * dt;
    let r_rt = mat3_mul(&r_nxt, &transpose3(&r_nxt));
    for i in 0..3 {
        nxt.cov[(STATE_R + i) * STATE_DIM + (STATE_R + i)] += q_gyr;
        nxt.cov[(STATE_BW + i) * STATE_DIM + (STATE_BW + i)] += q_bw;
        nxt.cov[(STATE_BA + i) * STATE_DIM + (STATE_BA + i)] += q_ba;
        for j in 0..3 {
            nxt.cov[(STATE_V + i) * STATE_DIM + (STATE_V + j)] += q_acc * r_rt[i][j];
        }
    }
    if in_elev {
        nxt.cov[STATE_AZ * STATE_DIM + STATE_AZ] += noise.elevator_acc_noise_var * dt;
    }

    Ok(nxt)
}

// ============================================================================
// 2. Iterated EKF Pose6 Woodbury Step & Final Covariance Correction
// ============================================================================

/// Executes one Pose6 Woodbury IEKF iteration matching `ESEKF.cpp` lines 149-243:
/// - Applies SO(3) tangent-space correction `A_T(error_s[0..3])^T` to `dx` and `P_iter`.
/// - Solves `6x6` Woodbury system `S = s * I_6 + HTH * P_iter[0..6, 0..6]`.
/// - Injects `update_x` into `s_next` (retaining `g` and `s_next.cov` during iterations).
pub fn pose6_iter_step(
    prior: &LtSlamEskfState,
    s_next: &mut LtSlamEskfState,
    hth_rm: &[f64; POSE_DIM * POSE_DIM],
    htr: &[f64; POSE_DIM],
    lidar_prior_scale: f64,
    update_x_out: &mut [f64; STATE_DIM],
    k_x_rm_out: &mut [f64; STATE_DIM * POSE_DIM],
    p_iter_rm_out: &mut [f64; STATE_DIM * STATE_DIM],
) -> Result<(), &'static str> {
    if !lidar_prior_scale.is_finite() || !(lidar_prior_scale > 0.0) {
        return Err("invalid lidar_prior_scale");
    }
    if !hth_rm.iter().all(|v| v.is_finite()) || !htr.iter().all(|v| v.is_finite()) {
        return Err("non-finite HTH or Htr");
    }

    let err = error_state(s_next, prior)?;
    let mut dx_new = err;
    let mut p_iter = cov_to_mat(&s_next.cov);
    if err[0] != 0.0 || err[1] != 0.0 || err[2] != 0.0 {
        let so3_corr = transpose3(&so3_a_t([err[0], err[1], err[2]]));
        let dx_r = mat3_vec(&so3_corr, [err[0], err[1], err[2]]);
        dx_new[0] = dx_r[0];
        dx_new[1] = dx_r[1];
        dx_new[2] = dx_r[2];
        congruence_rot3(&mut p_iter, &so3_corr);
    }

    // Build `S^T = (s * I_6 + HTH * P_iter[0..6, 0..6])^T` and solve `S^T * X = P_iter[:, 0..6]^T`.
    let mut s_t = [[0.0_f64; POSE_DIM]; POSE_DIM];
    for r in 0..POSE_DIM {
        for c in 0..POSE_DIM {
            let mut acc = if r == c { lidar_prior_scale } else { 0.0 };
            for k in 0..POSE_DIM {
                acc += hth_rm[r * POSE_DIM + k] * p_iter[k][c];
            }
            s_t[c][r] = acc;
        }
    }
    let mut rhs = [[0.0_f64; STATE_DIM]; POSE_DIM];
    for r in 0..POSE_DIM {
        for c in 0..STATE_DIM {
            rhs[r][c] = p_iter[c][r];
        }
    }
    let x_sol = lu_solve::<POSE_DIM, STATE_DIM>(&s_t, &rhs).ok_or("singular 6x6 Woodbury system")?;

    // `P_post_6 = X^T` (21 x 6), `K_h = P_post_6 * Ht_h`, `K_x = P_post_6 * HTH` written directly.
    let mut update_x = [0.0_f64; STATE_DIM];
    for r in 0..STATE_DIM {
        let xr0 = x_sol[0][r];
        let xr1 = x_sol[1][r];
        let xr2 = x_sol[2][r];
        let xr3 = x_sol[3][r];
        let xr4 = x_sol[4][r];
        let xr5 = x_sol[5][r];
        let k_h_r = xr0 * htr[0]
            + xr1 * htr[1]
            + xr2 * htr[2]
            + xr3 * htr[3]
            + xr4 * htr[4]
            + xr5 * htr[5];
        let mut kx_dx_r = 0.0;
        let kx_row = &mut k_x_rm_out[r * POSE_DIM..(r + 1) * POSE_DIM];
        for c in 0..POSE_DIM {
            let sum = xr0 * hth_rm[c]
                + xr1 * hth_rm[6 + c]
                + xr2 * hth_rm[12 + c]
                + xr3 * hth_rm[18 + c]
                + xr4 * hth_rm[24 + c]
                + xr5 * hth_rm[30 + c];
            kx_row[c] = sum;
            kx_dx_r += sum * dx_new[c];
        }
        update_x[r] = k_h_r + kx_dx_r - dx_new[r];
    }

    // Boxplus injection into `s_next` (LiDAR IESKF does not update gravity `g`).
    let dq = so3_exp_quat([update_x[0], update_x[1], update_x[2]]);
    let q_cur = quat_normalize(s_next.q_wxyz).ok_or("invalid s_next.q")?;
    s_next.q_wxyz = quat_normalize(quat_mul(q_cur, dq)).ok_or("non-finite updated quaternion")?;
    for i in 0..3 {
        s_next.p[i] += update_x[STATE_P + i];
        s_next.v[i] += update_x[STATE_V + i];
        s_next.bw[i] += update_x[STATE_BW + i];
        s_next.ba[i] += update_x[STATE_BA + i];
    }
    s_next.z += update_x[STATE_Z];
    s_next.vz += update_x[STATE_VZ];
    s_next.az += update_x[STATE_AZ];

    *update_x_out = update_x;
    mat_to_cov(&p_iter, p_iter_rm_out);
    Ok(())
}

/// Finalizes posterior covariance for Pose6 IEKF (`ESEKF.cpp` lines 263-267).
pub fn pose6_finalize_cov(
    final_update_x: &[f64; STATE_DIM],
    final_iter_p_rm: &[f64; STATE_DIM * STATE_DIM],
    final_k_x_rm: &[f64; STATE_DIM * POSE_DIM],
    cov_out_rm: &mut [f64; STATE_DIM * STATE_DIM],
) -> Result<(), &'static str> {
    if !final_update_x[0].is_finite()
        || !final_update_x[1].is_finite()
        || !final_update_x[2].is_finite()
    {
        return Err("non-finite final_update_x");
    }
    let has_rot = final_update_x[0] != 0.0 || final_update_x[1] != 0.0 || final_update_x[2] != 0.0;

    let mut l = cov_to_mat(final_iter_p_rm);
    let mut p_base6 = [[0.0_f64; STATE_DIM]; POSE_DIM];
    for r in 0..POSE_DIM {
        p_base6[r] = l[r];
    }
    let mut k_x = [[0.0_f64; POSE_DIM]; STATE_DIM];
    for r in 0..STATE_DIM {
        k_x[r].copy_from_slice(&final_k_x_rm[r * POSE_DIM..(r + 1) * POSE_DIM]);
    }

    if has_rot {
        let so3_corr = transpose3(&so3_a_t([
            final_update_x[0],
            final_update_x[1],
            final_update_x[2],
        ]));
        congruence_rot3(&mut l, &so3_corr);

        // `K_x[0..3, :] = so3_corr * K_x[0..3, :]`
        let mut kx_top = [[0.0_f64; POSE_DIM]; 3];
        for r in 0..3 {
            for c in 0..POSE_DIM {
                kx_top[r][c] = so3_corr[r][0] * k_x[0][c]
                    + so3_corr[r][1] * k_x[1][c]
                    + so3_corr[r][2] * k_x[2][c];
            }
        }
        k_x[0] = kx_top[0];
        k_x[1] = kx_top[1];
        k_x[2] = kx_top[2];

        // `P_base[0..6, 0..3] = P_base[0..6, 0..3] * so3_corr^T`
        for row in p_base6.iter_mut() {
            let (c0, c1, c2) = (row[0], row[1], row[2]);
            row[0] = c0 * so3_corr[0][0] + c1 * so3_corr[0][1] + c2 * so3_corr[0][2];
            row[1] = c0 * so3_corr[1][0] + c1 * so3_corr[1][1] + c2 * so3_corr[1][2];
            row[2] = c0 * so3_corr[2][0] + c1 * so3_corr[2][1] + c2 * so3_corr[2][2];
        }
    }

    // Transpose `p_base6` (`6 x 21` -> `21 x 6`) for contiguous 6-element dot products, then
    // evaluate symmetrized `P = 0.5 * ((L - K_x P_base6) + (L - K_x P_base6)^T)` directly.
    let mut pb_t = [[0.0_f64; POSE_DIM]; STATE_DIM];
    for c in 0..STATE_DIM {
        pb_t[c] = [
            p_base6[0][c],
            p_base6[1][c],
            p_base6[2][c],
            p_base6[3][c],
            p_base6[4][c],
            p_base6[5][c],
        ];
    }

    for r in 0..STATE_DIM {
        let kr = &k_x[r];
        let pbr = &pb_t[r];
        let diag_sub = kr[0] * pbr[0]
            + kr[1] * pbr[1]
            + kr[2] * pbr[2]
            + kr[3] * pbr[3]
            + kr[4] * pbr[4]
            + kr[5] * pbr[5];
        cov_out_rm[r * STATE_DIM + r] = l[r][r] - diag_sub;
        for c in (r + 1)..STATE_DIM {
            let pbc = &pb_t[c];
            let kc = &k_x[c];
            let sub_rc = kr[0] * pbc[0]
                + kr[1] * pbc[1]
                + kr[2] * pbc[2]
                + kr[3] * pbc[3]
                + kr[4] * pbc[4]
                + kr[5] * pbc[5];
            let sub_cr = kc[0] * pbr[0]
                + kc[1] * pbr[1]
                + kc[2] * pbr[2]
                + kc[3] * pbr[3]
                + kc[4] * pbr[4]
                + kc[5] * pbr[5];
            let sym = 0.5 * ((l[r][c] - sub_rc) + (l[c][r] - sub_cr));
            cov_out_rm[r * STATE_DIM + c] = sym;
            cov_out_rm[c * STATE_DIM + r] = sym;
        }
    }
    Ok(())
}

// ============================================================================
// 3. Full-21 Iterated EKF Step (Zero Dynamic K Allocation)
// ============================================================================

/// Executes one full-21 IEKF iteration matching `ESEKF.cpp` lines 280-333 without
/// materializing an `O(21 * M)` gain matrix.
#[allow(clippy::too_many_arguments)]
pub fn full21_iter_step(
    prior: &LtSlamEskfState,
    s_next: &mut LtSlamEskfState,
    h_rm: &[f64],
    z: &[f64],
    inv_var: &[f64],
    meas_count: usize,
    lidar_prior_scale: f64,
    update_x_out: &mut [f64; STATE_DIM],
    p_post_rm_out: &mut [f64; STATE_DIM * STATE_DIM],
) -> Result<(), &'static str> {
    if !lidar_prior_scale.is_finite() || !(lidar_prior_scale > 0.0) {
        return Err("invalid lidar_prior_scale");
    }
    let Some(h_len) = meas_count.checked_mul(STATE_DIM) else {
        return Err("meas_count overflow");
    };
    if h_rm.len() < h_len || z.len() < meas_count || inv_var.len() < meas_count {
        return Err("measurement buffer shorter than meas_count");
    }

    let err = error_state(s_next, prior)?;
    let j_rot = transpose3(&so3_a_t([err[0], err[1], err[2]]));

    // `P_k = J_k_inv * s_next.P * J_k_inv^T` where `J_k_inv` has `A_T(err[0..3])^T` at `0..3`.
    let mut p_k = cov_to_mat(&s_next.cov);
    congruence_rot3(&mut p_k, &j_rot);

    let mut eye21 = [[0.0_f64; STATE_DIM]; STATE_DIM];
    for i in 0..STATE_DIM {
        eye21[i][i] = 1.0;
    }
    let p_k_inv = lu_solve::<STATE_DIM, STATE_DIM>(&p_k, &eye21).ok_or("singular 21x21 P_k")?;

    // Accumulate `HTH = H^T W H` and `HTz = H^T W Z`.
    let mut hth = [[0.0_f64; STATE_DIM]; STATE_DIM];
    let mut htz = [0.0_f64; STATE_DIM];
    for row_i in 0..meas_count {
        let w = inv_var[row_i];
        let zi = z[row_i];
        if !w.is_finite() || !zi.is_finite() {
            return Err("non-finite residual or weight");
        }
        let h_row = &h_rm[row_i * STATE_DIM..(row_i + 1) * STATE_DIM];
        for r in 0..STATE_DIM {
            let hr = h_row[r];
            if hr == 0.0 {
                continue;
            }
            let whr = w * hr;
            htz[r] += whr * zi;
            for c in r..STATE_DIM {
                let hc = h_row[c];
                if hc != 0.0 {
                    hth[r][c] += whr * hc;
                }
            }
        }
    }
    for r in 0..STATE_DIM {
        for c in (r + 1)..STATE_DIM {
            hth[c][r] = hth[r][c];
        }
    }

    // `A = HTH + P_k_inv * lidar_prior_scale`
    let mut a_mat = [[0.0_f64; STATE_DIM]; STATE_DIM];
    for r in 0..STATE_DIM {
        for c in 0..STATE_DIM {
            a_mat[r][c] = hth[r][c] + p_k_inv[r][c] * lidar_prior_scale;
        }
    }

    // Solve `A * K_H = HTH` and `A * k_z = HTz`.
    let mut rhs = [[0.0_f64; STATE_DIM + 1]; STATE_DIM];
    for r in 0..STATE_DIM {
        rhs[r][..STATE_DIM].copy_from_slice(&hth[r]);
        rhs[r][STATE_DIM] = htz[r];
    }
    let sol = lu_solve::<STATE_DIM, { STATE_DIM + 1 }>(&a_mat, &rhs)
        .ok_or("singular 21x21 IEKF normal matrix")?;

    // `j_err = J_k_inv * err`
    let mut j_err = err;
    let j_err_r = mat3_vec(&j_rot, [err[0], err[1], err[2]]);
    j_err[0] = j_err_r[0];
    j_err[1] = j_err_r[1];
    j_err[2] = j_err_r[2];

    let mut update_x = [0.0_f64; STATE_DIM];
    for r in 0..STATE_DIM {
        let left_r = -sol[r][STATE_DIM];
        let mut i_minus_kh_dot_jerr = 0.0;
        for c in 0..STATE_DIM {
            let entry = if r == c { 1.0 - sol[r][c] } else { -sol[r][c] };
            i_minus_kh_dot_jerr += entry * j_err[c];
        }
        update_x[r] = left_r - i_minus_kh_dot_jerr;
    }

    // `P_post = (I - K H) * P_k`, followed by tangent-space reset `A_T(update_x[0..3])^T`.
    let mut p_post = [[0.0_f64; STATE_DIM]; STATE_DIM];
    for r in 0..STATE_DIM {
        for c in 0..STATE_DIM {
            let mut sum = 0.0;
            for k in 0..STATE_DIM {
                let entry = if r == k { 1.0 - sol[r][k] } else { -sol[r][k] };
                sum += entry * p_k[k][c];
            }
            p_post[r][c] = sum;
        }
    }
    let so3_reset = transpose3(&so3_a_t([update_x[0], update_x[1], update_x[2]]));
    congruence_rot3(&mut p_post, &so3_reset);
    symmetrize_21(&mut p_post);

    // Inject into `s_next`.
    let dq = so3_exp_quat([update_x[0], update_x[1], update_x[2]]);
    let q_cur = quat_normalize(s_next.q_wxyz).ok_or("invalid s_next.q")?;
    s_next.q_wxyz = quat_normalize(quat_mul(q_cur, dq)).ok_or("non-finite updated quaternion")?;
    for i in 0..3 {
        s_next.p[i] += update_x[STATE_P + i];
        s_next.v[i] += update_x[STATE_V + i];
        s_next.bw[i] += update_x[STATE_BW + i];
        s_next.ba[i] += update_x[STATE_BA + i];
    }
    s_next.z += update_x[STATE_Z];
    s_next.vz += update_x[STATE_VZ];
    s_next.az += update_x[STATE_AZ];

    *update_x_out = update_x;
    mat_to_cov(&p_post, p_post_rm_out);
    Ok(())
}

// ============================================================================
// 4. Small-Dimension Joseph-Form EKF Update + SO(3) Error-State Reset
// ============================================================================

/// Exact Joseph-form EKF measurement update (`1 <= meas_dim <= 6`) with
/// right-perturbation SO(3) injection and tangent-space reset `Gamma = I - 0.5 [dtheta]_x`,
/// matching `ElevatorProcess.h::ekfUpdate<M>` and `ESEKF::applyVelocityObservation`.
pub fn joseph_update(
    state: &mut LtSlamEskfState,
    meas_dim: usize,
    h_rm: &[f64],
    r_vec: &[f64],
    r_cov_rm: &[f64],
) -> Result<(), &'static str> {
    if meas_dim == 0 || meas_dim > 6 {
        return Err("meas_dim must be in 1..=6");
    }
    if h_rm.len() < meas_dim * STATE_DIM
        || r_vec.len() < meas_dim
        || r_cov_rm.len() < meas_dim * meas_dim
    {
        return Err("measurement slices too small for meas_dim");
    }
    if !h_rm[..meas_dim * STATE_DIM].iter().all(|v| v.is_finite())
        || !r_vec[..meas_dim].iter().all(|v| v.is_finite())
        || !r_cov_rm[..meas_dim * meas_dim].iter().all(|v| v.is_finite())
    {
        return Err("non-finite measurement matrix or residual");
    }

    let p = cov_to_mat(&state.cov);
    // 1. `PHt = P * H^T` (21 x m) and `HP = H * P` (m x 21), skipping zero entries in `H`.
    let mut p_ht = [[0.0_f64; 6]; STATE_DIM];
    let mut hp = [[0.0_f64; STATE_DIM]; 6];
    for j in 0..meas_dim {
        let h_row = &h_rm[j * STATE_DIM..(j + 1) * STATE_DIM];
        for k in 0..STATE_DIM {
            let h_jk = h_row[k];
            if h_jk != 0.0 {
                let p_k = &p[k];
                for i in 0..STATE_DIM {
                    p_ht[i][j] += p[i][k] * h_jk;
                    hp[j][i] += h_jk * p_k[i];
                }
            }
        }
    }

    // 2. `S = H * PHt + R` (m x m)
    let mut s_innov = [0.0_f64; 36];
    for i in 0..meas_dim {
        let h_row = &h_rm[i * STATE_DIM..(i + 1) * STATE_DIM];
        for j in 0..meas_dim {
            let mut sum = r_cov_rm[i * meas_dim + j];
            for k in 0..STATE_DIM {
                let h_ik = h_row[k];
                if h_ik != 0.0 {
                    sum += h_ik * p_ht[k][j];
                }
            }
            s_innov[i * meas_dim + j] = sum;
        }
    }

    // 3. `K = PHt * S^{-1}` (21 x m) via LDLT
    let s_inv = ldlt_invert_small(&s_innov, meas_dim).ok_or("singular innovation covariance S")?;
    let mut k_gain = [[0.0_f64; 6]; STATE_DIM];
    for i in 0..STATE_DIM {
        for j in 0..meas_dim {
            let mut sum = 0.0;
            for k in 0..meas_dim {
                sum += p_ht[i][k] * s_inv[k * meas_dim + j];
            }
            k_gain[i][j] = sum;
        }
    }

    // 4. `dx = K * r` and state injection (including gravity `g`).
    let mut dx = [0.0_f64; STATE_DIM];
    for i in 0..STATE_DIM {
        let mut sum = 0.0;
        for j in 0..meas_dim {
            sum += k_gain[i][j] * r_vec[j];
        }
        if !sum.is_finite() {
            return Err("non-finite state increment");
        }
        dx[i] = sum;
    }

    let dtheta = [dx[0], dx[1], dx[2]];
    let dq = so3_exp_quat(dtheta);
    let q_cur = quat_normalize(state.q_wxyz).ok_or("invalid state.q")?;
    state.q_wxyz = quat_normalize(quat_mul(q_cur, dq)).ok_or("non-finite updated quaternion")?;
    for i in 0..3 {
        state.p[i] += dx[STATE_P + i];
        state.v[i] += dx[STATE_V + i];
        state.bw[i] += dx[STATE_BW + i];
        state.ba[i] += dx[STATE_BA + i];
        state.g[i] += dx[STATE_G + i];
    }
    state.z += dx[STATE_Z];
    state.vz += dx[STATE_VZ];
    state.az += dx[STATE_AZ];

    // 5. Factored exact Joseph-form covariance without 21^3 matrix multiplies:
    //    `tmp = (I - K H) P = P - K * HP`
    //    `P_j = tmp * (I - K H)^T + K R K^T = tmp + (K R - tmp * H^T) * K^T`
    let mut tmp = p;
    for i in 0..STATE_DIM {
        let tmp_i = &mut tmp[i];
        for a in 0..meas_dim {
            let kia = k_gain[i][a];
            if kia != 0.0 {
                let hp_a = &hp[a];
                for j in 0..STATE_DIM {
                    tmp_i[j] -= kia * hp_a[j];
                }
            }
        }
    }

    // `u = K * R - tmp * H^T` (21 x m)
    let mut u = [[0.0_f64; 6]; STATE_DIM];
    for i in 0..STATE_DIM {
        for a in 0..meas_dim {
            let mut sum = 0.0;
            for b in 0..meas_dim {
                sum += k_gain[i][b] * r_cov_rm[b * meas_dim + a];
            }
            u[i][a] = sum;
        }
    }
    for a in 0..meas_dim {
        let h_row = &h_rm[a * STATE_DIM..(a + 1) * STATE_DIM];
        for k in 0..STATE_DIM {
            let h_ak = h_row[k];
            if h_ak != 0.0 {
                for i in 0..STATE_DIM {
                    u[i][a] -= tmp[i][k] * h_ak;
                }
            }
        }
    }

    // Transpose `K` (`21 x m` -> `m x 21`) so `P_post = tmp + u * K^T` runs contiguous
    // 21-wide vectorizable inner loops instead of runtime-bounded `0..meas_dim` inner loops.
    let mut k_t = [[0.0_f64; STATE_DIM]; 6];
    for a in 0..meas_dim {
        for j in 0..STATE_DIM {
            k_t[a][j] = k_gain[j][a];
        }
    }
    let mut p_post = tmp;
    for i in 0..STATE_DIM {
        let p_i = &mut p_post[i];
        for a in 0..meas_dim {
            let uia = u[i][a];
            if uia != 0.0 {
                let kt_a = &k_t[a];
                for j in 0..STATE_DIM {
                    p_i[j] += uia * kt_a[j];
                }
            }
        }
    }

    // 6. ESKF SO(3) reset: `Gamma = I_21; Gamma[0..3, 0..3] -= 0.5 * skew(dtheta)`.
    if dtheta[0] != 0.0 || dtheta[1] != 0.0 || dtheta[2] != 0.0 {
        let sk = skew3(dtheta);
        let gamma_r = [
            [1.0 - 0.5 * sk[0][0], -0.5 * sk[0][1], -0.5 * sk[0][2]],
            [-0.5 * sk[1][0], 1.0 - 0.5 * sk[1][1], -0.5 * sk[1][2]],
            [-0.5 * sk[2][0], -0.5 * sk[2][1], 1.0 - 0.5 * sk[2][2]],
        ];
        congruence_rot3(&mut p_post, &gamma_r);
    }

    symmetrize_21(&mut p_post);
    mat_to_cov(&p_post, &mut state.cov);
    Ok(())
}

/// Row-major `r_rm` adapter for `so3_log`.
#[inline]
pub fn so3_log_row_major(r_rm: &[f64; 9]) -> Option<[f64; 3]> {
    let r = row_major_to_mat3(r_rm);
    so3_log(&r)
}

#[cfg(test)]
mod tests {
    use super::*;

    // Default Mid-360 noise matches FAST-LIO2 Q * dt^2 per 200 Hz step (acc/gyr=2.5e-6, ba/bw=2.5e-9).
    #[test]
    fn fastlio_mid360_noise_defaults() {
        let noise = LtSlamEskfNoise::default();
        let dt = 0.005_f64;
        let state = LtSlamEskfState::default();
        let next = predict(&state, [0.0, 0.0, 9.80665], [0.0; 3], dt, dt, &noise).unwrap();
        let exp_imu = 0.1 * dt * dt;
        let exp_bias = 1.0e-4 * dt * dt;
        for i in 0..3 {
            let r_var = next.cov[(STATE_R + i) * STATE_DIM + (STATE_R + i)];
            let v_var = next.cov[(STATE_V + i) * STATE_DIM + (STATE_V + i)];
            let bw_var = next.cov[(STATE_BW + i) * STATE_DIM + (STATE_BW + i)];
            let ba_var = next.cov[(STATE_BA + i) * STATE_DIM + (STATE_BA + i)];
            assert!((r_var - exp_imu).abs() < 1e-15, "r_var={r_var}");
            assert!((v_var - exp_imu).abs() < 1e-15, "v_var={v_var}");
            assert!((bw_var - exp_bias).abs() < 1e-18, "bw_var={bw_var}");
            assert!((ba_var - exp_bias).abs() < 1e-18, "ba_var={ba_var}");
        }
    }
}
