use crate::se3::{
    compose_pose, pack_upper_21, pose_with_rpy, se3_adjoint, sym_eigen, LtMapOptPose, Mat4,
    Mat4x6, Mat6, RigidTransform,
};

use super::types::{LtMapOptPlaneInfo, LtMapOptPlaneSample};

// ============================================================================
// Point-to-Plane Objective, Refinement & Body-Right Information Transport
// ============================================================================

#[inline]
pub fn point_to_plane_jacobian(transformed_source: [f64; 3], normal: [f64; 3]) -> [f64; 4] {
    [
        -normal[0] * transformed_source[1] + normal[1] * transformed_source[0],
        normal[0],
        normal[1],
        normal[2],
    ]
}

pub(super) fn median_f64(mut values: Vec<f64>) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    values.sort_by(|a, b| a.total_cmp(b));
    let mid = values.len() / 2;
    if values.len() % 2 != 0 {
        values[mid]
    } else {
        0.5 * (values[mid - 1] + values[mid])
    }
}

pub(super) fn evaluate_plane_objective(
    samples: &[LtMapOptPlaneSample],
    transform: LtMapOptPose,
) -> (Mat4, [f64; 4], Vec<f64>) {
    let mut hessian = [[0.0; 4]; 4];
    let mut gradient = [0.0; 4];
    let mut residuals = Vec::with_capacity(samples.len());
    let tf = RigidTransform::from_pose(transform);
    for s in samples {
        let tr = tf.apply(s.source[0], s.source[1], s.source[2]);
        let residual = s.normal[0] * (tr[0] - s.target[0])
            + s.normal[1] * (tr[1] - s.target[1])
            + s.normal[2] * (tr[2] - s.target[2]);
        let j = point_to_plane_jacobian(tr, s.normal);
        residuals.push(residual);
        for row in 0..4 {
            gradient[row] += j[row] * residual;
            for col in row..4 {
                hessian[row][col] += j[row] * j[col];
                hessian[col][row] = hessian[row][col];
            }
        }
    }
    (hessian, gradient, residuals)
}

pub(super) fn matrix_rank_4(evals: &[f64; 4]) -> usize {
    let scale = evals[3].max(1.0);
    let tol = scale * 1.0e-10;
    evals
        .iter()
        .filter(|&&v| v.is_finite() && v > tol)
        .count()
}

pub(super) fn flatten_mat4(m: &Mat4) -> [f64; 16] {
    let mut out = [0.0; 16];
    for r in 0..4 {
        for c in 0..4 {
            out[r * 4 + c] = m[r][c];
        }
    }
    out
}

pub fn unflatten_mat4(flat: &[f64; 16]) -> Mat4 {
    let mut out = [[0.0; 4]; 4];
    for r in 0..4 {
        for c in 0..4 {
            out[r][c] = flat[r * 4 + c];
        }
    }
    out
}

pub fn measure_plane_information(
    samples: &[LtMapOptPlaneSample],
    transform: LtMapOptPose,
) -> (LtMapOptPlaneInfo, Vec<f64>) {
    let mut info = LtMapOptPlaneInfo {
        transform,
        ..Default::default()
    };
    let (hessian, gradient, residuals) = evaluate_plane_objective(samples, transform);
    info.hessian = flatten_mat4(&hessian);
    info.gradient = gradient;
    let Some((evals, _)) = sym_eigen(&hessian) else {
        return (info, residuals);
    };
    info.rank = matrix_rank_4(&evals);
    if info.rank == 0 || samples.len() <= info.rank {
        return (info, residuals);
    }
    let mut sum_sq = 0.0;
    for &r in &residuals {
        if !r.is_finite() {
            return (info, residuals);
        }
        sum_sq += r * r;
    }
    let sigma_dof = (sum_sq / ((samples.len() - info.rank) as f64)).sqrt();
    let res_med = median_f64(residuals.clone());
    let deviations: Vec<f64> = residuals.iter().map(|&r| (r - res_med).abs()).collect();
    let sigma_mad = 1.4826 * median_f64(deviations);
    info.sigma = sigma_dof.max(sigma_mad);
    info.valid = u8::from(info.sigma.is_finite() && info.sigma > 0.0);
    (info, residuals)
}

pub fn refine_plane_information(
    samples: &[LtMapOptPlaneSample],
    initial: LtMapOptPose,
    iterations: usize,
) -> (LtMapOptPlaneInfo, Vec<f64>) {
    let mut transform = initial;
    let solve_iters = iterations.clamp(2, 5);
    for _ in 0..solve_iters {
        let (hessian, gradient, residuals) = evaluate_plane_objective(samples, transform);
        let Some((evals, evecs)) = sym_eigen(&hessian) else {
            let mut out = LtMapOptPlaneInfo {
                transform,
                hessian: flatten_mat4(&hessian),
                gradient,
                ..Default::default()
            };
            out.rank = 0;
            return (out, residuals);
        };
        let rank = matrix_rank_4(&evals);
        if rank == 0 {
            let out = LtMapOptPlaneInfo {
                transform,
                hessian: flatten_mat4(&hessian),
                gradient,
                rank: 0,
                ..Default::default()
            };
            return (out, residuals);
        }
        let tol = evals[3].max(1.0) * 1.0e-10;
        let mut delta = [0.0; 4];
        for mode in 0..4 {
            if !evals[mode].is_finite() || evals[mode] <= tol {
                continue;
            }
            let mut proj_g = 0.0;
            for axis in 0..4 {
                proj_g += evecs[axis][mode] * gradient[axis];
            }
            let step = -proj_g / evals[mode];
            for axis in 0..4 {
                delta[axis] += evecs[axis][mode] * step;
            }
        }
        let mut increment = pose_with_rpy(LtMapOptPose::identity(), 0.0, 0.0, delta[0]);
        increment.x = delta[1];
        increment.y = delta[2];
        increment.z = delta[3];
        transform = compose_pose(increment, transform);
        if delta[1].hypot(delta[2]) < 1.0e-7 && delta[3].abs() < 1.0e-7 && delta[0].abs() < 1.0e-8
        {
            break;
        }
    }
    measure_plane_information(samples, transform)
}

/// 4x6 Jacobian mapping body-right SE(3) tangent `[omega; upsilon]` to gravity-left 4-DoF `[yaw, x, y, z]`.
pub fn gravity_left_to_body_right_jacobian(
    gravity_from_to: LtMapOptPose,
    gravity_body_to: LtMapOptPose,
) -> Mat4x6 {
    let t_pose = compose_pose(gravity_from_to, gravity_body_to);
    let tf = RigidTransform::from_pose(t_pose);
    let adj = se3_adjoint(&tf.r, tf.t);
    [adj[2], adj[3], adj[4], adj[5]]
}

/// Transport gravity-left 4x4 Hessian + residual scale `sigma` into packed upper-21 body-right information.
pub fn body_right_information_upper(
    gravity_hessian: &Mat4,
    sigma: f64,
    gravity_from_to: LtMapOptPose,
    gravity_body_to: LtMapOptPose,
) -> [f64; 21] {
    if !sigma.is_finite() || sigma <= 0.0 {
        return [0.0; 21];
    }
    let c_mat = gravity_left_to_body_right_jacobian(gravity_from_to, gravity_body_to);
    let inv_var = 1.0 / (sigma * sigma);
    let mut info: Mat6 = [[0.0; 6]; 6];
    for row in 0..6 {
        for col in row..6 {
            let mut val = 0.0;
            for i in 0..4 {
                for j in 0..4 {
                    val += c_mat[i][row] * gravity_hessian[i][j] * c_mat[j][col];
                }
            }
            let scaled = val * inv_var;
            info[row][col] = scaled;
            info[col][row] = scaled;
        }
    }
    pack_upper_21(&info)
}
