//! Sparse 4-DoF Fixed-Gravity Pose-Graph LM Optimizer with zero external dependencies.
//!
//! Features:
//! - Exact pivoted Schur-complement PSD validation of packed upper-21 information
//! - Reachability / connectivity check from fixed gauge anchor
//! - Block-sparse Cholesky (`L L^T`) with greedy Minimum-Degree ordering
//! - Robust kernels (`L2`, `Huber`, `Cauchy`)
//! - 4-DoF Fixed-Gravity LM matching `gravity_graph.cpp` (eliminating GTSAM + Eigen)

use crate::se3::{
    add3, dot3, evaluate_gravity_relative_rt, is_valid_pose, mat3_mul, mat3_vec, norm3,
    normalize_pose, pose_from_rt, pose_rpy, project_psd_6x6, rot_from_pose, rot_z, scale3,
    se3_between_residual_and_jacobians, se3_exp, skew3, unpack_upper_21, LtMapOptPose, Mat3, Mat6,
    RigidTransform,
};

pub const LT_MAP_OPT_KERNEL_L2: u32 = 0;
pub const LT_MAP_OPT_KERNEL_HUBER: u32 = 1;
pub const LT_MAP_OPT_KERNEL_CAUCHY: u32 = 2;

pub const LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY: u32 = 0;
pub const LT_MAP_OPT_SOLVER_PCG: u32 = 1;

pub const LT_MAP_OPT_PGO_OK: i32 = 0;
pub const LT_MAP_OPT_PGO_INVALID_INPUT: i32 = 1;
pub const LT_MAP_OPT_PGO_NO_CONSTRAINTS: i32 = 2;
pub const LT_MAP_OPT_PGO_INVALID_POSE: i32 = 3;
pub const LT_MAP_OPT_PGO_INVALID_CONSTRAINT: i32 = 4;
pub const LT_MAP_OPT_PGO_DISCONNECTED: i32 = 5;
pub const LT_MAP_OPT_PGO_INVALID_GRAVITY_REF: i32 = 6;
pub const LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT: i32 = 7;
pub const LT_MAP_OPT_PGO_QUALITY_FAILED: i32 = 8;
pub const LT_MAP_OPT_PGO_SOLVER_FAILED: i32 = 9;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptEdge {
    pub from_index: usize,
    pub to_index: usize,
    pub pose_from_to: LtMapOptPose,
    pub information_upper: [f64; 21],
    /// Optional per-edge robust kernel override (`0 = use global config`, `1 = Huber`, `2 = Cauchy`).
    pub robust_kernel: u32,
    pub _pad: u32,
    pub robust_delta: f64,
}

impl Default for LtMapOptEdge {
    fn default() -> Self {
        Self {
            from_index: 0,
            to_index: 0,
            pose_from_to: LtMapOptPose::identity(),
            information_upper: [0.0; 21],
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            _pad: 0,
            robust_delta: 0.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptGravityPrior {
    pub node_index: usize,
    /// Measured unit gravity direction in the node's body frame (`R_i^T * e_z`).
    pub body_gravity: [f64; 3],
    pub weight: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptPgoConfig {
    pub max_iterations: usize,
    pub relative_error_tol: f64,
    pub absolute_error_tol: f64,
    pub max_gravity_error_rad: f64,
    pub lambda_initial: f64,
    pub lambda_factor: f64,
    pub robust_delta: f64,
    pub robust_kernel: u32,
    pub linear_solver: u32,
    pub pcg_max_iterations: u32,
    pub _pad: u32,
    pub pcg_tolerance: f64,
}

impl Default for LtMapOptPgoConfig {
    fn default() -> Self {
        Self {
            max_iterations: 200,
            relative_error_tol: 1e-9,
            absolute_error_tol: 1e-9,
            max_gravity_error_rad: 0.03,
            lambda_initial: 1e-5,
            lambda_factor: 10.0,
            robust_delta: 0.0,
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            linear_solver: LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
            pcg_max_iterations: 200,
            _pad: 0,
            pcg_tolerance: 1e-10,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMapOptPgoReport {
    pub status: i32,
    pub converged: u8,
    pub _pad: [u8; 3],
    pub iterations: usize,
    pub initial_cost: f64,
    pub final_cost: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RobustKernel {
    L2,
    Huber(f64),
    Cauchy(f64),
}

impl RobustKernel {
    pub fn from_raw(kind: u32, delta: f64) -> Result<Self, &'static str> {
        match kind {
            LT_MAP_OPT_KERNEL_L2 => Ok(Self::L2),
            LT_MAP_OPT_KERNEL_HUBER => {
                if delta.is_finite() && delta > 0.0 {
                    Ok(Self::Huber(delta))
                } else {
                    Err("Huber robust_delta must be finite and positive")
                }
            }
            LT_MAP_OPT_KERNEL_CAUCHY => {
                if delta.is_finite() && delta > 0.0 {
                    Ok(Self::Cauchy(delta))
                } else {
                    Err("Cauchy robust_delta must be finite and positive")
                }
            }
            _ => Err("unknown robust kernel kind"),
        }
    }

    /// Evaluate `(rho_cost, irls_weight)` for squared Mahalanobis error `s = e^T Omega e >= 0`.
    /// Under L2, `rho_cost = 0.5 * s` and `irls_weight = 1.0`.
    #[inline]
    pub fn eval(self, s: f64) -> (f64, f64) {
        let s = s.max(0.0);
        match self {
            Self::L2 => (0.5 * s, 1.0),
            Self::Huber(delta) => {
                let d = s.sqrt();
                if d <= delta {
                    (0.5 * s, 1.0)
                } else {
                    (delta * (d - 0.5 * delta), delta / d)
                }
            }
            Self::Cauchy(delta) => {
                let d2 = delta * delta;
                let ratio = s / d2;
                (0.5 * d2 * (1.0 + ratio).ln(), 1.0 / (1.0 + ratio))
            }
        }
    }
}

// ============================================================================
// Information Matrix Validation & Graph Connectivity
// ============================================================================

/// Exact pivoted Schur-complement PSD check matching `constraints.cpp::valid_information_upper`.
pub fn valid_information_upper(upper: &[f64; 21]) -> bool {
    let mut matrix = [[0.0_f64; 6]; 6];
    let mut packed = 0usize;
    let mut scale = 0.0_f64;
    let mut nonzero = false;
    for row in 0..6 {
        for col in row..6 {
            let value = upper[packed];
            packed += 1;
            if !value.is_finite() {
                return false;
            }
            matrix[row][col] = value;
            matrix[col][row] = value;
            if row == col {
                if value < 0.0 {
                    return false;
                }
                scale = scale.max(value);
                nonzero = nonzero || value > 0.0;
            }
        }
    }
    if !nonzero {
        return false;
    }

    let tolerance = scale.max(1.0) * 1.0e-12;
    for row in 0..6 {
        let mut pivot_index = row;
        for i in (row + 1)..6 {
            if matrix[i][i] > matrix[pivot_index][pivot_index] {
                pivot_index = i;
            }
        }
        if pivot_index != row {
            matrix.swap(row, pivot_index);
            for m_row in &mut matrix {
                m_row.swap(row, pivot_index);
            }
        }
        let pivot = matrix[row][row];
        if pivot < -tolerance {
            return false;
        }
        if pivot <= tolerance {
            for m_row in &matrix[row..6] {
                for &val in &m_row[row..6] {
                    if val.abs() > tolerance {
                        return false;
                    }
                }
            }
            return true;
        }
        for i in (row + 1)..6 {
            let factor = matrix[i][row] / pivot;
            for j in i..6 {
                matrix[i][j] -= factor * matrix[j][row];
                matrix[j][i] = matrix[i][j];
            }
        }
    }
    true
}

/// Sorted list of pose indices reachable from `root` through `edges`.
pub fn connected_pose_indices(
    pose_count: usize,
    edges: &[(usize, usize)],
    root: usize,
) -> Result<Vec<usize>, &'static str> {
    let mut neighbors = vec![Vec::new(); pose_count];
    for &(from, to) in edges {
        if from >= pose_count || to >= pose_count {
            return Err("graph edge index exceeds pose count");
        }
        neighbors[from].push(to);
        neighbors[to].push(from);
    }
    if pose_count == 0 {
        return Ok(Vec::new());
    }
    if root >= pose_count {
        return Err("graph root exceeds pose count");
    }
    let mut visited = vec![false; pose_count];
    let mut indices = Vec::with_capacity(pose_count);
    visited[root] = true;
    indices.push(root);
    let mut head = 0usize;
    while head < indices.len() {
        let cur = indices[head];
        head += 1;
        for &next in &neighbors[cur] {
            if !visited[next] {
                visited[next] = true;
                indices.push(next);
            }
        }
    }
    indices.sort_unstable();
    Ok(indices)
}

// ============================================================================
// Block-Sparse Symmetric Linear System (`B x B` blocks, Cholesky + PCG)
// ============================================================================

/// Dense `B x B` Cholesky factorization `A = L L^T`, storing lower triangle in `l`.
fn dense_chol<const B: usize>(a: &[[f64; B]; B]) -> Option<[[f64; B]; B]> {
    let mut l = [[0.0_f64; B]; B];
    for i in 0..B {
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
    Some(l)
}

/// Solve `L X = M` for lower-triangular `L` and `B x B` matrix `M`.
fn solve_lower_mat<const B: usize>(l: &[[f64; B]; B], m: &[[f64; B]; B]) -> [[f64; B]; B] {
    let mut x = [[0.0_f64; B]; B];
    for c in 0..B {
        for r in 0..B {
            let mut sum = m[r][c];
            for k in 0..r {
                sum -= l[r][k] * x[k][c];
            }
            x[r][c] = sum / l[r][r];
        }
    }
    x
}

/// Solve `L x = b` for lower-triangular `L`.
#[inline]
fn solve_lower_vec<const B: usize>(l: &[[f64; B]; B], b: &[f64; B]) -> [f64; B] {
    let mut x = [0.0_f64; B];
    for r in 0..B {
        let mut sum = b[r];
        for k in 0..r {
            sum -= l[r][k] * x[k];
        }
        x[r] = sum / l[r][r];
    }
    x
}

/// Solve `L^T x = b` for lower-triangular `L`.
#[inline]
fn solve_upper_t_vec<const B: usize>(l: &[[f64; B]; B], b: &[f64; B]) -> [f64; B] {
    let mut x = [0.0_f64; B];
    for r in (0..B).rev() {
        let mut sum = b[r];
        for k in (r + 1)..B {
            sum -= l[k][r] * x[k];
        }
        x[r] = sum / l[r][r];
    }
    x
}

#[inline]
fn mat_b_add_assign<const B: usize>(dst: &mut [[f64; B]; B], src: &[[f64; B]; B]) {
    for r in 0..B {
        for c in 0..B {
            dst[r][c] += src[r][c];
        }
    }
}

#[inline]
fn mat_b_sub_at_b<const B: usize>(
    dst: &mut [[f64; B]; B],
    a: &[[f64; B]; B],
    b: &[[f64; B]; B],
) {
    // dst -= a^T * b
    for r in 0..B {
        for c in 0..B {
            let mut sum = 0.0;
            for k in 0..B {
                sum += a[k][r] * b[k][c];
            }
            dst[r][c] -= sum;
        }
    }
}

#[inline]
fn mat_b_vec<const B: usize>(m: &[[f64; B]; B], v: &[f64; B]) -> [f64; B] {
    let mut out = [0.0; B];
    for r in 0..B {
        let mut sum = 0.0;
        for c in 0..B {
            sum += m[r][c] * v[c];
        }
        out[r] = sum;
    }
    out
}

#[inline]
fn mat_b_t_vec<const B: usize>(m: &[[f64; B]; B], v: &[f64; B]) -> [f64; B] {
    let mut out = [0.0; B];
    for r in 0..B {
        let mut sum = 0.0;
        for c in 0..B {
            sum += m[c][r] * v[c];
        }
        out[r] = sum;
    }
    out
}

/// Symmetric block-sparse normal-equation accumulator storing the upper block triangle.
pub struct BlockSparseSystem<const B: usize> {
    n_blocks: usize,
    /// `rows[i]` stores sorted `(col_j, block_ij)` for `col_j >= i`.
    rows: Vec<Vec<(usize, [[f64; B]; B])>>,
    /// Gradient vector `g` (solve solves `(H + lambda I) dx = -g`).
    grad: Vec<[f64; B]>,
}

impl<const B: usize> BlockSparseSystem<B> {
    pub fn new(n_blocks: usize) -> Self {
        let mut rows = Vec::with_capacity(n_blocks);
        for i in 0..n_blocks {
            rows.push(vec![(i, [[0.0; B]; B])]);
        }
        Self {
            n_blocks,
            rows,
            grad: vec![[0.0; B]; n_blocks],
        }
    }

    pub fn clear(&mut self) {
        for (i, row) in self.rows.iter_mut().enumerate() {
            row.clear();
            row.push((i, [[0.0; B]; B]));
        }
        for g in &mut self.grad {
            *g = [0.0; B];
        }
    }

    pub fn add_block(&mut self, i: usize, j: usize, block: &[[f64; B]; B]) {
        if i <= j {
            self.add_upper_block(i, j, block);
        } else {
            let mut bt = [[0.0; B]; B];
            for r in 0..B {
                for c in 0..B {
                    bt[r][c] = block[c][r];
                }
            }
            self.add_upper_block(j, i, &bt);
        }
    }

    fn add_upper_block(&mut self, i: usize, j: usize, block: &[[f64; B]; B]) {
        let row = &mut self.rows[i];
        match row.binary_search_by_key(&j, |&(c, _)| c) {
            Ok(pos) => mat_b_add_assign(&mut row[pos].1, block),
            Err(pos) => row.insert(pos, (j, *block)),
        }
    }

    #[inline]
    pub fn add_grad(&mut self, i: usize, g: &[f64; B]) {
        for k in 0..B {
            self.grad[i][k] += g[k];
        }
    }

    pub fn grad_inf_norm(&self) -> f64 {
        let mut max_g = 0.0_f64;
        for g in &self.grad {
            for &v in g {
                let a = v.abs();
                if a > max_g {
                    max_g = a;
                }
            }
        }
        max_g
    }

    /// Compute a greedy Minimum-Degree permutation for `n_blocks > 16` to reduce Cholesky fill-in.
    pub(crate) fn compute_min_degree_order(&self) -> Vec<usize> {
        let n = self.n_blocks;
        if n <= 16 {
            return (0..n).collect();
        }
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        for (i, row) in self.rows.iter().enumerate() {
            for &(j, _) in row {
                if j > i {
                    adj[i].push(j);
                    adj[j].push(i);
                }
            }
        }
        for list in &mut adj {
            list.sort_unstable();
            list.dedup();
        }
        let mut eliminated = vec![false; n];
        let mut order = Vec::with_capacity(n);
        for _ in 0..n {
            let mut best = usize::MAX;
            let mut best_deg = usize::MAX;
            for v in 0..n {
                if !eliminated[v] {
                    let deg = adj[v].len();
                    if deg < best_deg {
                        best_deg = deg;
                        best = v;
                        if deg <= 1 {
                            break;
                        }
                    }
                }
            }
            order.push(best);
            eliminated[best] = true;
            let nbrs = std::mem::take(&mut adj[best]);
            for &u in &nbrs {
                if let Ok(pos) = adj[u].binary_search(&best) {
                    adj[u].remove(pos);
                }
            }
            // Limit clique fill simulation on very high degree hubs to stay O(N).
            if nbrs.len() <= 24 {
                for a in 0..nbrs.len() {
                    let u = nbrs[a];
                    for &w in &nbrs[(a + 1)..] {
                        if let Err(pos) = adj[u].binary_search(&w) {
                            adj[u].insert(pos, w);
                        }
                        if let Err(pos) = adj[w].binary_search(&u) {
                            adj[w].insert(pos, u);
                        }
                    }
                }
            }
        }
        order
    }

    /// Solve `(H + lambda * I) dx = -g` using right-looking block-sparse Cholesky `U^T U`.
    pub fn solve_sparse_cholesky(&self, lambda: f64, order: &[usize]) -> Option<Vec<[f64; B]>> {
        let n = self.n_blocks;
        if n == 0 {
            return Some(Vec::new());
        }
        let mut inv_order = vec![0usize; n];
        for (new_idx, &old_idx) in order.iter().enumerate() {
            inv_order[old_idx] = new_idx;
        }

        // Permute upper triangle into elimination order and apply LM diagonal damping.
        let mut work: Vec<Vec<(usize, [[f64; B]; B])>> = (0..n)
            .map(|i| vec![(i, [[0.0; B]; B])])
            .collect();
        for (old_i, row) in self.rows.iter().enumerate() {
            let ni = inv_order[old_i];
            for &(old_j, ref blk) in row {
                let nj = inv_order[old_j];
                if ni == nj {
                    let mut d = *blk;
                    for k in 0..B {
                        d[k][k] += lambda;
                    }
                    mat_b_add_assign(&mut work[ni][0].1, &d);
                } else if ni < nj {
                    match work[ni].binary_search_by_key(&nj, |&(c, _)| c) {
                        Ok(pos) => mat_b_add_assign(&mut work[ni][pos].1, blk),
                        Err(pos) => work[ni].insert(pos, (nj, *blk)),
                    }
                } else {
                    let mut bt = [[0.0; B]; B];
                    for r in 0..B {
                        for c in 0..B {
                            bt[r][c] = blk[c][r];
                        }
                    }
                    match work[nj].binary_search_by_key(&ni, |&(c, _)| c) {
                        Ok(pos) => mat_b_add_assign(&mut work[nj][pos].1, &bt),
                        Err(pos) => work[nj].insert(pos, (ni, bt)),
                    }
                }
            }
        }

        // Numeric block Cholesky: for each row i, factor A_ii = L_ii L_ii^T,
        // compute U_ij = L_ii^{-1} A_ij, and update Schur complement A_{ja, jb} -= U_{i,ja}^T U_{i,jb}.
        let mut diag_l: Vec<[[f64; B]; B]> = Vec::with_capacity(n);
        let mut upper_u: Vec<Vec<(usize, [[f64; B]; B])>> = Vec::with_capacity(n);
        for i in 0..n {
            let row = std::mem::take(&mut work[i]);
            let l_ii = dense_chol(&row[0].1)?;
            let mut u_row: Vec<(usize, [[f64; B]; B])> = Vec::with_capacity(row.len() - 1);
            for &(j, ref a_ij) in &row[1..] {
                u_row.push((j, solve_lower_mat(&l_ii, a_ij)));
            }
            for a in 0..u_row.len() {
                let (ja, ref u_ia) = u_row[a];
                for b in a..u_row.len() {
                    let (jb, ref u_ib) = u_row[b];
                    let target_row = &mut work[ja];
                    match target_row.binary_search_by_key(&jb, |&(c, _)| c) {
                        Ok(pos) => mat_b_sub_at_b(&mut target_row[pos].1, u_ia, u_ib),
                        Err(pos) => {
                            let mut blk = [[0.0; B]; B];
                            mat_b_sub_at_b(&mut blk, u_ia, u_ib);
                            target_row.insert(pos, (jb, blk));
                        }
                    }
                }
            }
            diag_l.push(l_ii);
            upper_u.push(u_row);
        }

        // Forward substitution: U^T y = -g_perm.
        let mut y = vec![[0.0_f64; B]; n];
        for i in 0..n {
            let old_i = order[i];
            for k in 0..B {
                y[i][k] -= self.grad[old_i][k];
            }
            let yi = solve_lower_vec(&diag_l[i], &y[i]);
            y[i] = yi;
            for &(j, ref u_ij) in &upper_u[i] {
                let contrib = mat_b_t_vec(u_ij, &yi);
                for k in 0..B {
                    y[j][k] -= contrib[k];
                }
            }
        }

        // Back substitution: U x_perm = y.
        let mut x_perm = vec![[0.0_f64; B]; n];
        for i in (0..n).rev() {
            let mut rhs = y[i];
            for &(j, ref u_ij) in &upper_u[i] {
                let contrib = mat_b_vec(u_ij, &x_perm[j]);
                for k in 0..B {
                    rhs[k] -= contrib[k];
                }
            }
            x_perm[i] = solve_upper_t_vec(&diag_l[i], &rhs);
        }

        let mut dx = vec![[0.0_f64; B]; n];
        for i in 0..n {
            if !x_perm[i].iter().all(|v| v.is_finite()) {
                return None;
            }
            dx[order[i]] = x_perm[i];
        }
        Some(dx)
    }
}

struct PreparedEdge {
    from: usize,
    to: usize,
    rel_r: Mat3,
    rel_t: [f64; 3],
    omega: Mat6,
    kernel: RobustKernel,
}

fn validate_common(
    poses: &[LtMapOptPose],
    edges: &[LtMapOptEdge],
    config: &LtMapOptPgoConfig,
) -> Result<(RobustKernel, Vec<PreparedEdge>), i32> {
    if poses.is_empty()
        || config.max_iterations == 0
        || !config.relative_error_tol.is_finite()
        || config.relative_error_tol < 0.0
        || !config.absolute_error_tol.is_finite()
        || config.absolute_error_tol < 0.0
        || !config.lambda_initial.is_finite()
        || config.lambda_initial <= 0.0
        || !config.lambda_factor.is_finite()
        || config.lambda_factor <= 1.0
    {
        return Err(LT_MAP_OPT_PGO_INVALID_INPUT);
    }
    let global_kernel = RobustKernel::from_raw(config.robust_kernel, config.robust_delta)
        .map_err(|_| LT_MAP_OPT_PGO_INVALID_INPUT)?;
    if edges.is_empty() {
        return Err(LT_MAP_OPT_PGO_NO_CONSTRAINTS);
    }
    for &p in poses {
        if !is_valid_pose(p) {
            return Err(LT_MAP_OPT_PGO_INVALID_POSE);
        }
    }
    let mut pairs = Vec::with_capacity(edges.len());
    let mut prepared = Vec::with_capacity(edges.len());
    for edge in edges {
        if !is_valid_pose(edge.pose_from_to)
            || edge.from_index >= poses.len()
            || edge.to_index >= poses.len()
            || edge.from_index == edge.to_index
            || !valid_information_upper(&edge.information_upper)
        {
            return Err(LT_MAP_OPT_PGO_INVALID_CONSTRAINT);
        }
        let edge_kernel = if edge.robust_kernel != LT_MAP_OPT_KERNEL_L2 {
            RobustKernel::from_raw(edge.robust_kernel, edge.robust_delta)
                .map_err(|_| LT_MAP_OPT_PGO_INVALID_CONSTRAINT)?
        } else {
            global_kernel
        };
        let info = unpack_upper_21(&edge.information_upper);
        let omega = project_psd_6x6(&info).ok_or(LT_MAP_OPT_PGO_SOLVER_FAILED)?;
        let tf = RigidTransform::from_pose(edge.pose_from_to);
        pairs.push((edge.from_index, edge.to_index));
        prepared.push(PreparedEdge {
            from: edge.from_index,
            to: edge.to_index,
            rel_r: tf.r,
            rel_t: tf.t,
            omega,
            kernel: edge_kernel,
        });
    }
    let connected = connected_pose_indices(poses.len(), &pairs, 0)
        .map_err(|_| LT_MAP_OPT_PGO_INVALID_CONSTRAINT)?;
    if connected.len() != poses.len() {
        return Err(LT_MAP_OPT_PGO_DISCONNECTED);
    }
    Ok((global_kernel, prepared))
}

#[inline]
fn quad_form_6(omega: &Mat6, e: &[f64; 6]) -> ([f64; 6], f64) {
    let mut we = [0.0; 6];
    let mut s = 0.0;
    for r in 0..6 {
        let mut sum = 0.0;
        for c in 0..6 {
            sum += omega[r][c] * e[c];
        }
        we[r] = sum;
        s += e[r] * sum;
    }
    (we, s)
}

// ============================================================================
// 1. 4-DoF Fixed-Gravity Pose-Graph LM Optimizer (`gravity_graph.cpp`)
// ============================================================================

/// Solve the fixed-gravity pose graph optimizing `[delta_yaw, x, y, z]` per free pose
/// while holding pose 0 fixed and preserving each pose's observed gravity reference.
pub fn solve_gravity_pgo(
    initial_poses: &[LtMapOptPose],
    gravity_ref: &[LtMapOptPose],
    edges: &[LtMapOptEdge],
    config: &LtMapOptPgoConfig,
) -> (Vec<LtMapOptPose>, LtMapOptPgoReport) {
    let mut report = LtMapOptPgoReport::default();
    let (_, prepared) = match validate_common(initial_poses, edges, config) {
        Ok(v) => v,
        Err(code) => {
            report.status = code;
            return (Vec::new(), report);
        }
    };
    if !config.max_gravity_error_rad.is_finite() || config.max_gravity_error_rad <= 0.0 {
        report.status = LT_MAP_OPT_PGO_INVALID_GRAVITY_REF;
        return (Vec::new(), report);
    }
    let refs = if gravity_ref.is_empty() {
        initial_poses
    } else {
        if gravity_ref.len() != initial_poses.len() {
            report.status = LT_MAP_OPT_PGO_INVALID_GRAVITY_REF;
            return (Vec::new(), report);
        }
        for &rp in gravity_ref {
            if !is_valid_pose(rp) {
                report.status = LT_MAP_OPT_PGO_INVALID_GRAVITY_REF;
                return (Vec::new(), report);
            }
        }
        gravity_ref
    };

    let n = initial_poses.len();
    let mut states: Vec<[f64; 4]> = Vec::with_capacity(n);
    let mut ref_rots: Vec<Mat3> = Vec::with_capacity(n);
    for i in 0..n {
        let est = initial_poses[i];
        let rpose = refs[i];
        let dyaw = pose_rpy(est)[2] - pose_rpy(rpose)[2];
        states.push([dyaw, est.x, est.y, est.z]);
        ref_rots.push(rot_from_pose(rpose));
    }

    // Gravity consistency gate (matching gravity_graph.cpp lines 172-179).
    for edge in &prepared {
        let g_from = [
            ref_rots[edge.from][2][0],
            ref_rots[edge.from][2][1],
            ref_rots[edge.from][2][2],
        ];
        let g_to = [
            ref_rots[edge.to][2][0],
            ref_rots[edge.to][2][1],
            ref_rots[edge.to][2][2],
        ];
        let predicted = mat3_vec(&edge.rel_r, g_to);
        let angle = dot3(g_from, predicted).clamp(-1.0, 1.0).acos();
        if angle > config.max_gravity_error_rad {
            report.status = LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT;
            return (Vec::new(), report);
        }
    }

    let eval_cost = |st: &[[f64; 4]]| -> f64 {
        let mut total = 0.0;
        for edge in &prepared {
            let (err, _, _) = evaluate_gravity_relative_rt(
                &edge.rel_r,
                edge.rel_t,
                &ref_rots[edge.from],
                &ref_rots[edge.to],
                st[edge.from],
                st[edge.to],
                false,
            );
            let (_, s) = quad_form_6(&edge.omega, &err);
            let (rho, _) = edge.kernel.eval(s);
            total += rho;
        }
        total
    };

    let initial_cost = eval_cost(&states);
    report.initial_cost = initial_cost;
    if n == 1 {
        report.final_cost = initial_cost;
        report.iterations = 0;
        report.converged = 1;
        report.status = LT_MAP_OPT_PGO_OK;
        return (initial_poses.iter().map(|&p| normalize_pose(p)).collect(), report);
    }

    let free_n = n - 1;
    let mut sys = BlockSparseSystem::<4>::new(free_n);
    // Pre-populate structure once to compute Minimum-Degree elimination order.
    for edge in &prepared {
        if edge.from > 0 && edge.to > 0 {
            sys.add_block(edge.from - 1, edge.to - 1, &[[0.0; 4]; 4]);
        }
    }
    let order = sys.compute_min_degree_order();

    let mut current_cost = initial_cost;
    let mut lambda = config.lambda_initial;
    let lambda_factor = config.lambda_factor;
    let max_lambda = 1e12;
    let mut iterations = 0usize;
    let mut step_converged = false;
    let mut solver_failed = false;

    for _iter in 0..config.max_iterations {
        sys.clear();
        for edge in &prepared {
            let (err, hf, ht) = evaluate_gravity_relative_rt(
                &edge.rel_r,
                edge.rel_t,
                &ref_rots[edge.from],
                &ref_rots[edge.to],
                states[edge.from],
                states[edge.to],
                true,
            );
            let (we, s) = quad_form_6(&edge.omega, &err);
            let (_, w_irls) = edge.kernel.eval(s);

            // Accumulate weighted H^T Omega H and H^T Omega e into free nodes (index > 0).
            if edge.from > 0 {
                let fi = edge.from - 1;
                let mut hff = [[0.0; 4]; 4];
                let mut gf = [0.0; 4];
                // Precompute W * H_f (6x4)
                let mut whf = [[0.0; 4]; 6];
                for r in 0..6 {
                    for c in 0..4 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += edge.omega[r][k] * hf[k][c];
                        }
                        whf[r][c] = sum * w_irls;
                    }
                }
                for r in 0..4 {
                    let mut gsum = 0.0;
                    for k in 0..6 {
                        gsum += hf[k][r] * we[k];
                    }
                    gf[r] = gsum * w_irls;
                    for c in 0..4 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += hf[k][r] * whf[k][c];
                        }
                        hff[r][c] = sum;
                    }
                }
                sys.add_block(fi, fi, &hff);
                sys.add_grad(fi, &gf);
            }
            if edge.to > 0 {
                let ti = edge.to - 1;
                let mut htt = [[0.0; 4]; 4];
                let mut gt = [0.0; 4];
                let mut wht = [[0.0; 4]; 6];
                for r in 0..6 {
                    for c in 0..4 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += edge.omega[r][k] * ht[k][c];
                        }
                        wht[r][c] = sum * w_irls;
                    }
                }
                for r in 0..4 {
                    let mut gsum = 0.0;
                    for k in 0..6 {
                        gsum += ht[k][r] * we[k];
                    }
                    gt[r] = gsum * w_irls;
                    for c in 0..4 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += ht[k][r] * wht[k][c];
                        }
                        htt[r][c] = sum;
                    }
                }
                sys.add_block(ti, ti, &htt);
                sys.add_grad(ti, &gt);

                if edge.from > 0 {
                    let fi = edge.from - 1;
                    let mut hft = [[0.0; 4]; 4];
                    for r in 0..4 {
                        for c in 0..4 {
                            let mut sum = 0.0;
                            for k in 0..6 {
                                sum += hf[k][r] * wht[k][c];
                            }
                            hft[r][c] = sum;
                        }
                    }
                    sys.add_block(fi, ti, &hft);
                }
            }
        }

        if sys.grad_inf_norm() <= 1e-10 {
            step_converged = true;
            break;
        }

        let prev_cost = current_cost;
        let mut accepted = false;
        let mut candidate = states.clone();
        for _try in 0..24 {
            if let Some(dx) = sys.solve_sparse_cholesky(lambda, &order) {
                candidate.copy_from_slice(&states);
                let mut step_sq = 0.0;
                for i in 1..n {
                    for k in 0..4 {
                        candidate[i][k] += dx[i - 1][k];
                        step_sq += dx[i - 1][k] * dx[i - 1][k];
                    }
                }
                let new_cost = eval_cost(&candidate);
                if new_cost.is_finite()
                    && (new_cost <= prev_cost + 1e-15 * prev_cost.max(1.0) || step_sq == 0.0)
                {
                    states.copy_from_slice(&candidate);
                    current_cost = new_cost;
                    lambda = (lambda / lambda_factor).max(1e-12);
                    accepted = true;
                    break;
                }
            }
            lambda *= lambda_factor;
            if lambda > max_lambda {
                break;
            }
        }

        iterations += 1;
        if !accepted {
            solver_failed = true;
            break;
        }
        let decrease = (prev_cost - current_cost).abs();
        let abs_ok = decrease <= config.absolute_error_tol;
        let rel_ok = if prev_cost > 0.0 {
            decrease / prev_cost <= config.relative_error_tol
        } else {
            true
        };
        if abs_ok || rel_ok {
            step_converged = true;
            break;
        }
    }

    report.iterations = iterations;
    report.final_cost = current_cost;
    let converged = step_converged && !solver_failed && iterations < config.max_iterations;
    report.converged = u8::from(converged);
    if solver_failed {
        report.status = LT_MAP_OPT_PGO_SOLVER_FAILED;
        return (Vec::new(), report);
    }
    if !converged
        || !initial_cost.is_finite()
        || !current_cost.is_finite()
        || current_cost > initial_cost + 1e-9
    {
        report.status = LT_MAP_OPT_PGO_QUALITY_FAILED;
        return (Vec::new(), report);
    }

    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        if !states[i].iter().all(|v| v.is_finite()) {
            report.status = LT_MAP_OPT_PGO_SOLVER_FAILED;
            return (Vec::new(), report);
        }
        let rot = mat3_mul(&rot_z(states[i][0]), &ref_rots[i]);
        out.push(pose_from_rt(&rot, [states[i][1], states[i][2], states[i][3]]));
    }
    report.status = LT_MAP_OPT_PGO_OK;
    (out, report)
}

// ============================================================================
// 2. 6-DoF Soft-Gravity Pose-Graph LM Optimizer (`SE(3)` + `LtMapOptGravityPrior`)
// ============================================================================

struct PreparedGravityPrior {
    node_index: usize,
    body_up: [f64; 3],
    weight: f64,
}

/// Evaluates world-frame gravity alignment residual `e = R * g_b - e_z` and its
/// analytic `3 x 3` right-tangent rotation Jacobian `H_r = -R * [g_b]_x`.
#[inline]
pub fn evaluate_gravity_prior(rot: &Mat3, body_up: [f64; 3]) -> ([f64; 3], Mat3) {
    let r_gb = mat3_vec(rot, body_up);
    let err = [r_gb[0], r_gb[1], r_gb[2] - 1.0];
    let sk = skew3(body_up);
    let r_sk = mat3_mul(rot, &sk);
    let mut jac = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            jac[r][c] = -r_sk[r][c];
        }
    }
    (err, jac)
}

/// Solve a full 6-DoF `SE(3)` pose graph with soft per-node gravity priors
/// (`LtMapOptGravityPrior`), holding pose 0 fixed. Unlike 4-DoF `solve_gravity_pgo`,
/// this lets roll/pitch bend back out across staircases when floor-normal priors or
/// cross-floor loop closures are present.
pub fn solve_6dof_gravity_pgo(
    initial_poses: &[LtMapOptPose],
    edges: &[LtMapOptEdge],
    gravity_priors: &[LtMapOptGravityPrior],
    config: &LtMapOptPgoConfig,
) -> (Vec<LtMapOptPose>, LtMapOptPgoReport) {
    let mut report = LtMapOptPgoReport::default();
    let (_, prepared) = match validate_common(initial_poses, edges, config) {
        Ok(v) => v,
        Err(code) => {
            report.status = code;
            return (Vec::new(), report);
        }
    };

    let n = initial_poses.len();
    let mut priors = Vec::with_capacity(gravity_priors.len());
    for p in gravity_priors {
        let g_norm = norm3(p.body_gravity);
        if p.node_index >= n
            || !p.weight.is_finite()
            || !(p.weight > 0.0)
            || !g_norm.is_finite()
            || g_norm <= 1e-6
        {
            report.status = LT_MAP_OPT_PGO_INVALID_GRAVITY_REF;
            return (Vec::new(), report);
        }
        priors.push(PreparedGravityPrior {
            node_index: p.node_index,
            body_up: scale3(p.body_gravity, 1.0 / g_norm),
            weight: p.weight,
        });
    }

    let mut states: Vec<(Mat3, [f64; 3])> = initial_poses
        .iter()
        .map(|&p| {
            let tf = RigidTransform::from_pose(p);
            (tf.r, tf.t)
        })
        .collect();

    let eval_cost = |st: &[(Mat3, [f64; 3])]| -> f64 {
        let mut total = 0.0;
        for edge in &prepared {
            let (fr, ft) = st[edge.from];
            let (tr, tt) = st[edge.to];
            let (err, _, _) =
                se3_between_residual_and_jacobians(&edge.rel_r, edge.rel_t, &fr, ft, &tr, tt);
            let (_, s) = quad_form_6(&edge.omega, &err);
            let (rho, _) = edge.kernel.eval(s);
            total += rho;
        }
        for pr in &priors {
            let (eg, _) = evaluate_gravity_prior(&st[pr.node_index].0, pr.body_up);
            total += 0.5 * pr.weight * dot3(eg, eg);
        }
        total
    };

    let initial_cost = eval_cost(&states);
    report.initial_cost = initial_cost;
    if n == 1 {
        report.final_cost = initial_cost;
        report.iterations = 0;
        report.converged = 1;
        report.status = LT_MAP_OPT_PGO_OK;
        return (initial_poses.iter().map(|&p| normalize_pose(p)).collect(), report);
    }

    let free_n = n - 1;
    let mut sys = BlockSparseSystem::<6>::new(free_n);
    for edge in &prepared {
        if edge.from > 0 && edge.to > 0 {
            sys.add_block(edge.from - 1, edge.to - 1, &[[0.0; 6]; 6]);
        }
    }
    let order = sys.compute_min_degree_order();

    let mut current_cost = initial_cost;
    let mut lambda = config.lambda_initial;
    let lambda_factor = config.lambda_factor;
    let max_lambda = 1e12;
    let mut iterations = 0usize;
    let mut step_converged = false;
    let mut solver_failed = false;

    for _iter in 0..config.max_iterations {
        sys.clear();
        for edge in &prepared {
            let (fr, ft) = states[edge.from];
            let (tr, tt) = states[edge.to];
            let (err, hf, ht) =
                se3_between_residual_and_jacobians(&edge.rel_r, edge.rel_t, &fr, ft, &tr, tt);
            let (we, s) = quad_form_6(&edge.omega, &err);
            let (_, w_irls) = edge.kernel.eval(s);

            if edge.from > 0 {
                let fi = edge.from - 1;
                let mut whf = [[0.0; 6]; 6];
                for r in 0..6 {
                    for c in 0..6 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += edge.omega[r][k] * hf[k][c];
                        }
                        whf[r][c] = sum * w_irls;
                    }
                }
                let mut hff = [[0.0; 6]; 6];
                let mut gf = [0.0; 6];
                for r in 0..6 {
                    let mut gsum = 0.0;
                    for k in 0..6 {
                        gsum += hf[k][r] * we[k];
                    }
                    gf[r] = gsum * w_irls;
                    for c in 0..6 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += hf[k][r] * whf[k][c];
                        }
                        hff[r][c] = sum;
                    }
                }
                sys.add_block(fi, fi, &hff);
                sys.add_grad(fi, &gf);
            }
            if edge.to > 0 {
                let ti = edge.to - 1;
                let mut wht = [[0.0; 6]; 6];
                for r in 0..6 {
                    for c in 0..6 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += edge.omega[r][k] * ht[k][c];
                        }
                        wht[r][c] = sum * w_irls;
                    }
                }
                let mut htt = [[0.0; 6]; 6];
                let mut gt = [0.0; 6];
                for r in 0..6 {
                    let mut gsum = 0.0;
                    for k in 0..6 {
                        gsum += ht[k][r] * we[k];
                    }
                    gt[r] = gsum * w_irls;
                    for c in 0..6 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += ht[k][r] * wht[k][c];
                        }
                        htt[r][c] = sum;
                    }
                }
                sys.add_block(ti, ti, &htt);
                sys.add_grad(ti, &gt);

                if edge.from > 0 {
                    let fi = edge.from - 1;
                    let mut hft = [[0.0; 6]; 6];
                    for r in 0..6 {
                        for c in 0..6 {
                            let mut sum = 0.0;
                            for k in 0..6 {
                                sum += hf[k][r] * wht[k][c];
                            }
                            hft[r][c] = sum;
                        }
                    }
                    sys.add_block(fi, ti, &hft);
                }
            }
        }

        for pr in &priors {
            if pr.node_index == 0 {
                continue;
            }
            let ni = pr.node_index - 1;
            let (eg, jr) = evaluate_gravity_prior(&states[pr.node_index].0, pr.body_up);
            let mut h_blk = [[0.0; 6]; 6];
            let mut g_vec = [0.0; 6];
            for r in 0..3 {
                let mut gsum = 0.0;
                for k in 0..3 {
                    gsum += jr[k][r] * eg[k];
                }
                g_vec[r] = pr.weight * gsum;
                for c in 0..3 {
                    let mut sum = 0.0;
                    for k in 0..3 {
                        sum += jr[k][r] * jr[k][c];
                    }
                    h_blk[r][c] = pr.weight * sum;
                }
            }
            sys.add_block(ni, ni, &h_blk);
            sys.add_grad(ni, &g_vec);
        }

        if sys.grad_inf_norm() <= 1e-10 {
            step_converged = true;
            break;
        }

        let prev_cost = current_cost;
        let mut accepted = false;
        let mut candidate = states.clone();
        for _try in 0..24 {
            if let Some(dx) = sys.solve_sparse_cholesky(lambda, &order) {
                candidate.copy_from_slice(&states);
                let mut step_sq = 0.0;
                for i in 1..n {
                    let d = &dx[i - 1];
                    for &v in d {
                        step_sq += v * v;
                    }
                    let (dr, dt) = se3_exp(d);
                    let (r_i, t_i) = states[i];
                    candidate[i] = (mat3_mul(&r_i, &dr), add3(t_i, mat3_vec(&r_i, dt)));
                }
                let new_cost = eval_cost(&candidate);
                if new_cost.is_finite()
                    && (new_cost <= prev_cost + 1e-15 * prev_cost.max(1.0) || step_sq == 0.0)
                {
                    states.copy_from_slice(&candidate);
                    current_cost = new_cost;
                    lambda = (lambda / lambda_factor).max(1e-12);
                    accepted = true;
                    break;
                }
            }
            lambda *= lambda_factor;
            if lambda > max_lambda {
                break;
            }
        }

        iterations += 1;
        if !accepted {
            solver_failed = true;
            break;
        }
        let decrease = (prev_cost - current_cost).abs();
        let abs_ok = decrease <= config.absolute_error_tol;
        let rel_ok = if prev_cost > 0.0 {
            decrease / prev_cost <= config.relative_error_tol
        } else {
            true
        };
        if abs_ok || rel_ok {
            step_converged = true;
            break;
        }
    }

    report.iterations = iterations;
    report.final_cost = current_cost;
    let converged = step_converged && !solver_failed && iterations < config.max_iterations;
    report.converged = u8::from(converged);
    if solver_failed {
        report.status = LT_MAP_OPT_PGO_SOLVER_FAILED;
        return (Vec::new(), report);
    }
    if !converged
        || !initial_cost.is_finite()
        || !current_cost.is_finite()
        || current_cost > initial_cost + 1e-9
    {
        report.status = LT_MAP_OPT_PGO_QUALITY_FAILED;
        return (Vec::new(), report);
    }

    let mut out = Vec::with_capacity(n);
    for (rot, t) in &states {
        let p = pose_from_rt(rot, *t);
        if !is_valid_pose(p) {
            report.status = LT_MAP_OPT_PGO_SOLVER_FAILED;
            return (Vec::new(), report);
        }
        out.push(p);
    }
    report.status = LT_MAP_OPT_PGO_OK;
    (out, report)
}
