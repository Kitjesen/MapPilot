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

/// Unary 4-DoF absolute GNSS/RTK prior on a pose node (position + optional dual-antenna yaw).
/// Position and yaw channels apply independent robust kernels so a single-channel anomaly
/// (e.g., multipath position jump or heading slip) cannot corrupt the healthy channel.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptGnssPrior {
    pub node_index: usize,
    pub position_xyz: [f64; 3],
    /// Diagonal position information `[1/var_x, 1/var_y, 1/var_z]`.
    pub position_info: [f64; 3],
    /// Measured yaw in the graph frame (CCW radians from +X). Ignored when `yaw_info <= 0`.
    pub yaw_rad: f64,
    /// Yaw information `1/var_yaw` (`<= 0` disables heading prior).
    pub yaw_info: f64,
    pub robust_kernel: u32,
    pub _pad: u32,
    pub robust_delta: f64,
}

impl Default for LtMapOptGnssPrior {
    fn default() -> Self {
        Self {
            node_index: 0,
            position_xyz: [0.0; 3],
            position_info: [0.0; 3],
            yaw_rad: 0.0,
            yaw_info: 0.0,
            robust_kernel: LT_MAP_OPT_KERNEL_CAUCHY,
            _pad: 0,
            robust_delta: 2.5,
        }
    }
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

    /// Zeroes accumulated block entries and gradient in place while preserving the
    /// pre-populated sparsity slots across LM iterations (zero reallocations).
    pub fn zero_values(&mut self) {
        for row in &mut self.rows {
            for (_, blk) in row.iter_mut() {
                *blk = [[0.0; B]; B];
            }
        }
        for g in &mut self.grad {
            *g = [0.0; B];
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

    /// Compute an O(N + E) bucket-queue Approximate Minimum-Degree permutation for
    /// `n_blocks > 16` to minimize Cholesky fill-in without an O(N^2) vertex scan.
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
        const MAX_BUCKET: usize = 256;
        let mut buckets: Vec<Vec<usize>> = vec![Vec::new(); MAX_BUCKET + 1];
        let mut min_deg = MAX_BUCKET;
        for (v, list) in adj.iter_mut().enumerate() {
            list.sort_unstable();
            list.dedup();
            let b = list.len().min(MAX_BUCKET);
            buckets[b].push(v);
            if b < min_deg {
                min_deg = b;
            }
        }

        let mut eliminated = vec![false; n];
        let mut order = Vec::with_capacity(n);
        let mut mark = vec![0u32; n];
        let mut mark_tick = 0u32;

        for _ in 0..n {
            // Pop the lowest-degree uneliminated vertex using lazy staleness skipping.
            let mut best = usize::MAX;
            while min_deg <= MAX_BUCKET {
                if let Some(v) = buckets[min_deg].pop() {
                    if eliminated[v] {
                        continue;
                    }
                    let d = adj[v].len();
                    if min_deg < MAX_BUCKET {
                        if d != min_deg {
                            continue;
                        }
                        best = v;
                        break;
                    }
                    // Overflow bucket: pick minimum degree among remaining entries.
                    let mut ov_best = v;
                    let mut ov_deg = d;
                    let mut keep = Vec::new();
                    while let Some(u) = buckets[MAX_BUCKET].pop() {
                        if eliminated[u] {
                            continue;
                        }
                        let du = adj[u].len();
                        if du < ov_deg {
                            keep.push(ov_best);
                            ov_best = u;
                            ov_deg = du;
                        } else {
                            keep.push(u);
                        }
                    }
                    buckets[MAX_BUCKET] = keep;
                    best = ov_best;
                    break;
                }
                min_deg += 1;
            }
            if best == usize::MAX {
                for v in 0..n {
                    if !eliminated[v] {
                        best = v;
                        break;
                    }
                }
            }

            order.push(best);
            eliminated[best] = true;
            let nbrs = std::mem::take(&mut adj[best]);
            for &u in &nbrs {
                if let Some(pos) = adj[u].iter().position(|&x| x == best) {
                    adj[u].swap_remove(pos);
                }
            }
            // Track clique fill across typical multi-loop/revisit hubs using an O(1) stamp array.
            if nbrs.len() >= 2 && nbrs.len() <= 128 {
                for &u in &nbrs {
                    mark_tick = mark_tick.wrapping_add(1);
                    if mark_tick == 0 {
                        mark.fill(0);
                        mark_tick = 1;
                    }
                    mark[u] = mark_tick;
                    for &existing in &adj[u] {
                        mark[existing] = mark_tick;
                    }
                    for &w in &nbrs {
                        if mark[w] != mark_tick {
                            mark[w] = mark_tick;
                            adj[u].push(w);
                        }
                    }
                }
            }
            for &u in &nbrs {
                if !eliminated[u] {
                    let b = adj[u].len().min(MAX_BUCKET);
                    buckets[b].push(u);
                    if b < min_deg {
                        min_deg = b;
                    }
                }
            }
        }
        order
    }

    /// Precomputes the exact static CSR fill pattern of upper Cholesky factor `U`
    /// via one-pass elimination-tree row merging (`O(nnz(U))`), allocating numeric
    /// workspace buffers once so every LM iteration & damping retry is zero-allocation.
    pub fn prepare_cholesky(&self, order: &[usize]) -> CholeskyWorkspace<B> {
        let n = self.n_blocks;
        let mut inv_order = vec![0usize; n];
        for (new_idx, &old_idx) in order.iter().enumerate() {
            inv_order[old_idx] = new_idx;
        }
        let mut u_rows: Vec<Vec<usize>> = vec![Vec::new(); n];
        for (old_i, row) in self.rows.iter().enumerate() {
            let ni = inv_order[old_i];
            for &(old_j, _) in row {
                let nj = inv_order[old_j];
                if ni < nj {
                    u_rows[ni].push(nj);
                } else if nj < ni {
                    u_rows[nj].push(ni);
                }
            }
        }
        // Elimination-tree symbolic factorization: forward tail `{j_2..j_k}` only to
        // row `j_1 = parent(i)` so every descendant fill reaches its ancestors in O(nnz(U)).
        let mut u_row_ptr = Vec::with_capacity(n + 1);
        let mut u_col_idx = Vec::new();
        u_row_ptr.push(0);
        for i in 0..n {
            let mut row = std::mem::take(&mut u_rows[i]);
            if row.len() > 1 {
                row.sort_unstable();
                row.dedup();
            }
            if row.len() > 1 {
                let parent = row[0];
                let p_row = &mut u_rows[parent];
                p_row.extend_from_slice(&row[1..]);
                if p_row.len() > 256 {
                    p_row.sort_unstable();
                    p_row.dedup();
                }
            }
            u_col_idx.extend_from_slice(&row);
            u_row_ptr.push(u_col_idx.len());
        }
        let nnz_u = u_col_idx.len();
        CholeskyWorkspace {
            order: order.to_vec(),
            inv_order,
            u_row_ptr,
            u_col_idx,
            diag_l: vec![[[0.0; B]; B]; n],
            u_vals: vec![[[0.0; B]; B]; nnz_u],
            col_slot: vec![usize::MAX; n],
            y: vec![[0.0; B]; n],
            x_perm: vec![[0.0; B]; n],
            dx: vec![[0.0; B]; n],
        }
    }

    /// Zero-allocation numeric block-sparse Cholesky `(H + lambda * I) dx = -g`
    /// reusing a precomputed `CholeskyWorkspace<B>`.
    pub fn solve_cholesky_with_workspace<'a>(
        &self,
        lambda: f64,
        ws: &'a mut CholeskyWorkspace<B>,
    ) -> Option<&'a [[f64; B]]> {
        let n = self.n_blocks;
        if n == 0 {
            return Some(&ws.dx);
        }
        ws.diag_l.fill([[0.0; B]; B]);
        ws.u_vals.fill([[0.0; B]; B]);

        // Scatter upper triangle of H + lambda*I into permuted CSR storage.
        for (old_i, row) in self.rows.iter().enumerate() {
            let ni = ws.inv_order[old_i];
            for k in 0..B {
                ws.diag_l[ni][k][k] += lambda;
            }
            for &(old_j, ref blk) in row {
                let nj = ws.inv_order[old_j];
                if ni == nj {
                    mat_b_add_assign(&mut ws.diag_l[ni], blk);
                } else if ni < nj {
                    let s = ws.u_row_ptr[ni];
                    let e = ws.u_row_ptr[ni + 1];
                    let rel = ws.u_col_idx[s..e].binary_search(&nj).ok()?;
                    mat_b_add_assign(&mut ws.u_vals[s + rel], blk);
                } else {
                    let s = ws.u_row_ptr[nj];
                    let e = ws.u_row_ptr[nj + 1];
                    let rel = ws.u_col_idx[s..e].binary_search(&ni).ok()?;
                    let dst = &mut ws.u_vals[s + rel];
                    for r in 0..B {
                        for c in 0..B {
                            dst[r][c] += blk[c][r];
                        }
                    }
                }
            }
        }

        // Right-looking in-place block Cholesky directly on flat CSR arrays.
        for i in 0..n {
            let l_ii = dense_chol(&ws.diag_l[i])?;
            ws.diag_l[i] = l_ii;
            let r_start = ws.u_row_ptr[i];
            let r_end = ws.u_row_ptr[i + 1];
            for p in r_start..r_end {
                ws.u_vals[p] = solve_lower_mat(&l_ii, &ws.u_vals[p]);
            }
            for a in r_start..r_end {
                let ja = ws.u_col_idx[a];
                let u_ia = ws.u_vals[a];
                mat_b_sub_at_b(&mut ws.diag_l[ja], &u_ia, &u_ia);
                if a + 1 < r_end {
                    let ja_start = ws.u_row_ptr[ja];
                    let ja_end = ws.u_row_ptr[ja + 1];
                    for q in ja_start..ja_end {
                        ws.col_slot[ws.u_col_idx[q]] = q;
                    }
                    for b in (a + 1)..r_end {
                        let jb = ws.u_col_idx[b];
                        let dst = ws.col_slot[jb];
                        if dst == usize::MAX {
                            for q in ja_start..ja_end {
                                ws.col_slot[ws.u_col_idx[q]] = usize::MAX;
                            }
                            return None;
                        }
                        let u_ib = ws.u_vals[b];
                        mat_b_sub_at_b(&mut ws.u_vals[dst], &u_ia, &u_ib);
                    }
                    for q in ja_start..ja_end {
                        ws.col_slot[ws.u_col_idx[q]] = usize::MAX;
                    }
                }
            }
        }

        // Forward substitution: U^T y = -g_perm.
        ws.y.fill([0.0; B]);
        for i in 0..n {
            let old_i = ws.order[i];
            for k in 0..B {
                ws.y[i][k] -= self.grad[old_i][k];
            }
            let yi = solve_lower_vec(&ws.diag_l[i], &ws.y[i]);
            ws.y[i] = yi;
            let r_start = ws.u_row_ptr[i];
            let r_end = ws.u_row_ptr[i + 1];
            for p in r_start..r_end {
                let j = ws.u_col_idx[p];
                let contrib = mat_b_t_vec(&ws.u_vals[p], &yi);
                for k in 0..B {
                    ws.y[j][k] -= contrib[k];
                }
            }
        }

        // Back substitution: U x_perm = y.
        for i in (0..n).rev() {
            let mut rhs = ws.y[i];
            let r_start = ws.u_row_ptr[i];
            let r_end = ws.u_row_ptr[i + 1];
            for p in r_start..r_end {
                let j = ws.u_col_idx[p];
                let contrib = mat_b_vec(&ws.u_vals[p], &ws.x_perm[j]);
                for k in 0..B {
                    rhs[k] -= contrib[k];
                }
            }
            ws.x_perm[i] = solve_upper_t_vec(&ws.diag_l[i], &rhs);
        }

        for i in 0..n {
            if !ws.x_perm[i].iter().all(|v| v.is_finite()) {
                return None;
            }
            ws.dx[ws.order[i]] = ws.x_perm[i];
        }
        Some(&ws.dx)
    }

    /// Solve `(H + lambda * I) dx = -g` using right-looking block-sparse Cholesky `U^T U`.
    pub fn solve_sparse_cholesky(&self, lambda: f64, order: &[usize]) -> Option<Vec<[f64; B]>> {
        let mut ws = self.prepare_cholesky(order);
        self.solve_cholesky_with_workspace(lambda, &mut ws)
            .map(|dx| dx.to_vec())
    }

    /// Solve `(H + lambda * I) dx = -g` with O(E)-memory Block-Jacobi Preconditioned Conjugate
    /// Gradient (used when `LT_MAP_OPT_SOLVER_PCG` is selected).
    pub fn solve_block_pcg(
        &self,
        lambda: f64,
        max_iters: usize,
        tol: f64,
    ) -> Option<Vec<[f64; B]>> {
        let n = self.n_blocks;
        if n == 0 {
            return Some(Vec::new());
        }
        let mut inv_l = Vec::with_capacity(n);
        let mut r = vec![[0.0_f64; B]; n];
        let mut b_norm_sq = 0.0_f64;
        for i in 0..n {
            let mut d = self.rows[i][0].1;
            for k in 0..B {
                d[k][k] += lambda;
                r[i][k] = -self.grad[i][k];
                b_norm_sq += r[i][k] * r[i][k];
            }
            inv_l.push(dense_chol(&d)?);
        }
        let mut x = vec![[0.0_f64; B]; n];
        if b_norm_sq <= 1e-30 {
            return Some(x);
        }
        let apply_precond = |inv_l: &[[[f64; B]; B]], v: &[[f64; B]], out: &mut [[f64; B]]| {
            for i in 0..n {
                let y = solve_lower_vec(&inv_l[i], &v[i]);
                out[i] = solve_upper_t_vec(&inv_l[i], &y);
            }
        };
        let mut z = vec![[0.0_f64; B]; n];
        apply_precond(&inv_l, &r, &mut z);
        let mut p = z.clone();
        let mut ap = vec![[0.0_f64; B]; n];
        let mut rz: f64 = r
            .iter()
            .zip(z.iter())
            .flat_map(|(a, b)| a.iter().zip(b.iter()).map(|(u, v)| u * v))
            .sum();
        if !rz.is_finite() || rz <= 0.0 {
            return None;
        }
        let tol_sq = (tol.max(1e-14) * tol.max(1e-14)) * b_norm_sq;
        let limit = max_iters.max(1);
        for _ in 0..limit {
            ap.fill([0.0; B]);
            for (i, row) in self.rows.iter().enumerate() {
                let d_prod = mat_b_vec(&row[0].1, &p[i]);
                for k in 0..B {
                    ap[i][k] += d_prod[k] + lambda * p[i][k];
                }
                for &(j, ref blk) in &row[1..] {
                    let pj = mat_b_vec(blk, &p[j]);
                    let pi = mat_b_t_vec(blk, &p[i]);
                    for k in 0..B {
                        ap[i][k] += pj[k];
                        ap[j][k] += pi[k];
                    }
                }
            }
            let pap: f64 = p
                .iter()
                .zip(ap.iter())
                .flat_map(|(a, b)| a.iter().zip(b.iter()).map(|(u, v)| u * v))
                .sum();
            if !pap.is_finite() || pap <= 1e-30 {
                break;
            }
            let alpha = rz / pap;
            let mut r_norm_sq = 0.0;
            for i in 0..n {
                for k in 0..B {
                    x[i][k] += alpha * p[i][k];
                    r[i][k] -= alpha * ap[i][k];
                    r_norm_sq += r[i][k] * r[i][k];
                }
            }
            if !r_norm_sq.is_finite() {
                return None;
            }
            if r_norm_sq <= tol_sq {
                break;
            }
            apply_precond(&inv_l, &r, &mut z);
            let rz_new: f64 = r
                .iter()
                .zip(z.iter())
                .flat_map(|(a, b)| a.iter().zip(b.iter()).map(|(u, v)| u * v))
                .sum();
            if !rz_new.is_finite() || rz_new <= 0.0 {
                break;
            }
            let beta = rz_new / rz;
            for i in 0..n {
                for k in 0..B {
                    p[i][k] = z[i][k] + beta * p[i][k];
                }
            }
            rz = rz_new;
        }
        if x.iter().all(|v| v.iter().all(|c| c.is_finite())) {
            Some(x)
        } else {
            None
        }
    }
}

/// Precomputed symbolic CSR pattern and reusable numeric buffers for `BlockSparseSystem<B>`.
pub struct CholeskyWorkspace<const B: usize> {
    order: Vec<usize>,
    inv_order: Vec<usize>,
    u_row_ptr: Vec<usize>,
    u_col_idx: Vec<usize>,
    diag_l: Vec<[[f64; B]; B]>,
    u_vals: Vec<[[f64; B]; B]>,
    col_slot: Vec<usize>,
    y: Vec<[f64; B]>,
    x_perm: Vec<[f64; B]>,
    dx: Vec<[f64; B]>,
}

/// Fast path for strictly diagonal PSD information matrices (all 15 off-diagonals == 0,
/// all 6 diagonals finite >= 0, at least one > 0), avoiding a 6x6 Jacobi eigendecomposition.
#[inline]
fn diagonal_psd_omega(upper: &[f64; 21]) -> Option<Mat6> {
    const DIAG_SLOTS: [usize; 6] = [0, 6, 11, 15, 18, 20];
    let mut diag_idx = 0usize;
    let mut any_pos = false;
    let mut omega = [[0.0_f64; 6]; 6];
    for (idx, &val) in upper.iter().enumerate() {
        if diag_idx < 6 && idx == DIAG_SLOTS[diag_idx] {
            if !val.is_finite() || val < 0.0 {
                return None;
            }
            if val > 0.0 {
                any_pos = true;
            }
            omega[diag_idx][diag_idx] = val;
            diag_idx += 1;
        } else if val != 0.0 {
            return None;
        }
    }
    any_pos.then_some(omega)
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
        {
            return Err(LT_MAP_OPT_PGO_INVALID_CONSTRAINT);
        }
        let omega = if let Some(diag) = diagonal_psd_omega(&edge.information_upper) {
            diag
        } else {
            if !valid_information_upper(&edge.information_upper) {
                return Err(LT_MAP_OPT_PGO_INVALID_CONSTRAINT);
            }
            let info = unpack_upper_21(&edge.information_upper);
            project_psd_6x6(&info).ok_or(LT_MAP_OPT_PGO_SOLVER_FAILED)?
        };
        let edge_kernel = if edge.robust_kernel != LT_MAP_OPT_KERNEL_L2 {
            RobustKernel::from_raw(edge.robust_kernel, edge.robust_delta)
                .map_err(|_| LT_MAP_OPT_PGO_INVALID_CONSTRAINT)?
        } else {
            global_kernel
        };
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
    solve_gravity_pgo_with_priors(initial_poses, gravity_ref, edges, &[], true, config)
}

#[derive(Clone, Copy)]
struct PreparedGnssPrior {
    node: usize,
    pos: [f64; 3],
    pos_info: [f64; 3],
    yaw_rad: f64,
    yaw_info: f64,
    kernel: RobustKernel,
}

#[inline]
fn wrap_angle_pi(mut a: f64) -> f64 {
    let pi = std::f64::consts::PI;
    a = (a + pi).rem_euclid(2.0 * pi) - pi;
    if a <= -pi {
        a + 2.0 * pi
    } else {
        a
    }
}

/// Solve the fixed-gravity 4-DoF pose graph with optional unary GNSS/RTK position &
/// dual-antenna heading priors. When `fix_pose_zero == false`, all nodes are free and
/// global gauge is anchored by the absolute RTK priors.
pub fn solve_gravity_pgo_with_priors(
    initial_poses: &[LtMapOptPose],
    gravity_ref: &[LtMapOptPose],
    edges: &[LtMapOptEdge],
    gnss_priors: &[LtMapOptGnssPrior],
    fix_pose_zero: bool,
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
    let mut prepared_priors = Vec::with_capacity(gnss_priors.len());
    for gp in gnss_priors {
        if gp.node_index >= n
            || !gp.position_xyz.iter().all(|v| v.is_finite())
            || !gp.position_info.iter().all(|v| v.is_finite() && *v >= 0.0)
            || !gp.yaw_rad.is_finite()
            || !gp.yaw_info.is_finite()
            || gp.yaw_info < 0.0
        {
            report.status = LT_MAP_OPT_PGO_INVALID_CONSTRAINT;
            return (Vec::new(), report);
        }
        let has_pos = gp.position_info.iter().any(|&v| v > 0.0);
        let has_yaw = gp.yaw_info > 0.0;
        if !has_pos && !has_yaw {
            continue;
        }
        let kernel = match RobustKernel::from_raw(gp.robust_kernel, gp.robust_delta) {
            Ok(k) => k,
            Err(_) => {
                report.status = LT_MAP_OPT_PGO_INVALID_CONSTRAINT;
                return (Vec::new(), report);
            }
        };
        prepared_priors.push(PreparedGnssPrior {
            node: gp.node_index,
            pos: gp.position_xyz,
            pos_info: gp.position_info,
            yaw_rad: gp.yaw_rad,
            yaw_info: gp.yaw_info,
            kernel,
        });
    }
    if !fix_pose_zero && prepared_priors.is_empty() {
        report.status = LT_MAP_OPT_PGO_NO_CONSTRAINTS;
        return (Vec::new(), report);
    }

    let mut states: Vec<[f64; 4]> = Vec::with_capacity(n);
    let mut ref_rots: Vec<Mat3> = Vec::with_capacity(n);
    let mut ref_yaws: Vec<f64> = Vec::with_capacity(n);
    for i in 0..n {
        let est = initial_poses[i];
        let rpose = refs[i];
        let ref_yaw = pose_rpy(rpose)[2];
        let dyaw = wrap_angle_pi(pose_rpy(est)[2] - ref_yaw);
        states.push([dyaw, est.x, est.y, est.z]);
        ref_rots.push(rot_from_pose(rpose));
        ref_yaws.push(ref_yaw);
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
        for gp in &prepared_priors {
            let s_node = st[gp.node];
            let ex = s_node[1] - gp.pos[0];
            let ey = s_node[2] - gp.pos[1];
            let ez = s_node[3] - gp.pos[2];
            let s_pos = gp.pos_info[0] * ex * ex
                + gp.pos_info[1] * ey * ey
                + gp.pos_info[2] * ez * ez;
            if s_pos > 0.0 {
                let (rho_p, _) = gp.kernel.eval(s_pos);
                total += rho_p;
            }
            if gp.yaw_info > 0.0 {
                let eyaw = wrap_angle_pi(ref_yaws[gp.node] + s_node[0] - gp.yaw_rad);
                let s_yaw = gp.yaw_info * eyaw * eyaw;
                let (rho_y, _) = gp.kernel.eval(s_yaw);
                total += rho_y;
            }
        }
        total
    };

    let initial_cost = eval_cost(&states);
    report.initial_cost = initial_cost;
    if fix_pose_zero && n == 1 {
        report.final_cost = initial_cost;
        report.iterations = 0;
        report.converged = 1;
        report.status = LT_MAP_OPT_PGO_OK;
        return (
            initial_poses.iter().map(|&p| normalize_pose(p)).collect(),
            report,
        );
    }

    let free_offset = usize::from(fix_pose_zero);
    let free_n = n - free_offset;
    let mut sys = BlockSparseSystem::<4>::new(free_n);
    for edge in &prepared {
        if edge.from >= free_offset && edge.to >= free_offset {
            sys.add_block(
                edge.from - free_offset,
                edge.to - free_offset,
                &[[0.0; 4]; 4],
            );
        }
    }
    let use_pcg = config.linear_solver == LT_MAP_OPT_SOLVER_PCG;
    let mut chol_ws = (!use_pcg).then(|| {
        let order = sys.compute_min_degree_order();
        sys.prepare_cholesky(&order)
    });

    let mut current_cost = initial_cost;
    let mut lambda = config.lambda_initial;
    let lambda_factor = config.lambda_factor;
    let max_lambda = 1e12;
    let mut iterations = 0usize;
    let mut step_converged = false;
    let mut solver_failed = false;

    for _iter in 0..config.max_iterations {
        sys.zero_values();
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

            if edge.from >= free_offset {
                let fi = edge.from - free_offset;
                let mut hff = [[0.0; 4]; 4];
                let mut gf = [0.0; 4];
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
            if edge.to >= free_offset {
                let ti = edge.to - free_offset;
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

                if edge.from >= free_offset {
                    let fi = edge.from - free_offset;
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

        // Accumulate unary 4-DoF GNSS position and dual-antenna heading factors.
        for gp in &prepared_priors {
            if gp.node < free_offset {
                continue;
            }
            let ni = gp.node - free_offset;
            let s_node = states[gp.node];
            let mut h_diag = [[0.0; 4]; 4];
            let mut g_vec = [0.0; 4];

            let ex = s_node[1] - gp.pos[0];
            let ey = s_node[2] - gp.pos[1];
            let ez = s_node[3] - gp.pos[2];
            let s_pos = gp.pos_info[0] * ex * ex
                + gp.pos_info[1] * ey * ey
                + gp.pos_info[2] * ez * ez;
            let (_, wp) = gp.kernel.eval(s_pos);
            let wx = wp * gp.pos_info[0];
            let wy = wp * gp.pos_info[1];
            let wz = wp * gp.pos_info[2];
            h_diag[1][1] += wx;
            h_diag[2][2] += wy;
            h_diag[3][3] += wz;
            g_vec[1] += wx * ex;
            g_vec[2] += wy * ey;
            g_vec[3] += wz * ez;

            if gp.yaw_info > 0.0 {
                let eyaw = wrap_angle_pi(ref_yaws[gp.node] + s_node[0] - gp.yaw_rad);
                let s_yaw = gp.yaw_info * eyaw * eyaw;
                let (_, wyaw_k) = gp.kernel.eval(s_yaw);
                let wyaw = wyaw_k * gp.yaw_info;
                h_diag[0][0] += wyaw;
                g_vec[0] += wyaw * eyaw;
            }
            sys.add_block(ni, ni, &h_diag);
            sys.add_grad(ni, &g_vec);
        }

        if sys.grad_inf_norm() <= 1e-10 {
            step_converged = true;
            break;
        }

        let prev_cost = current_cost;
        let mut accepted = false;
        let mut candidate = states.clone();
        let mut pcg_buf: Vec<[f64; 4]>;
        for _try in 0..24 {
            let dx_opt: Option<&[[f64; 4]]> = if let Some(ws) = chol_ws.as_mut() {
                sys.solve_cholesky_with_workspace(lambda, ws)
            } else if let Some(v) =
                sys.solve_block_pcg(
                    lambda,
                    config.pcg_max_iterations as usize,
                    config.pcg_tolerance,
                )
            {
                pcg_buf = v;
                Some(pcg_buf.as_slice())
            } else {
                None
            };
            if let Some(dx) = dx_opt {
                candidate.copy_from_slice(&states);
                let mut step_sq = 0.0;
                for i in free_offset..n {
                    let li = i - free_offset;
                    for k in 0..4 {
                        candidate[i][k] += dx[li][k];
                        step_sq += dx[li][k] * dx[li][k];
                    }
                    candidate[i][0] = wrap_angle_pi(candidate[i][0]);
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
    let converged = step_converged && !solver_failed && iterations <= config.max_iterations;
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

/// Jointly estimate `T_map_enu` (4-DoF rigid alignment) and solve fixed-gravity PGO anchored
/// to pose 0, using Graduated Non-Convexity (Huber coarse pull -> Cauchy outlier rejection)
/// so trajectories with >100 m open-loop drift and 20% gross multipath spikes converge cleanly.
pub fn solve_gravity_pgo_with_gnss_alignment(
    initial_poses: &[LtMapOptPose],
    gravity_ref: &[LtMapOptPose],
    edges: &[LtMapOptEdge],
    enu_priors: &[crate::georef::GnssKeyframePrior],
    mut georef: crate::georef::MapGeoRef,
    cauchy_delta: f64,
    config: &LtMapOptPgoConfig,
) -> (Vec<LtMapOptPose>, crate::georef::MapGeoRef, LtMapOptPgoReport) {
    let mut cur_poses = initial_poses.to_vec();
    let mut last_report = LtMapOptPgoReport::default();

    // Anchor initial T_map_enu from the earliest GNSS prefix (least accumulated odometry drift)
    // so large downstream open-loop curvature does not skew the initial alignment angle.
    let prefix_len = enu_priors.len().min(12);
    let init_align = crate::georef::estimate_4dof_enu_to_map(&cur_poses, &enu_priors[..prefix_len])
        .or_else(|| crate::georef::estimate_4dof_enu_to_map(&cur_poses, enu_priors));
    let Some((init_yaw, init_t, init_rms)) = init_align else {
        let (solved, rep) = solve_gravity_pgo(initial_poses, gravity_ref, edges, config);
        return (solved, georef, rep);
    };
    georef.yaw_enu_to_map_rad = init_yaw;
    georef.t_enu_to_map_m = init_t;
    georef.rms_m = init_rms;
    georef.sample_count = enu_priors.len();
    georef.locked = true;

    // GNC schedule:
    //  Pass 0: Huber (delta = 15.0) — globally pulls large (>100 m) open-loop drift onto RTK
    //          while capping leverage of gross multipath spikes.
    //  Pass 1: Huber (delta = 3.0)  — tightens alignment and trajectory into the centimeter basin.
    //  Pass 2: Cauchy (cauchy_delta) — redescending polish eliminates residual bias from outliers.
    let schedule = [
        (LT_MAP_OPT_KERNEL_HUBER, 15.0_f64, 80usize, 1e-4_f64),
        (LT_MAP_OPT_KERNEL_HUBER, 3.0_f64, 80usize, 1e-6_f64),
        (
            LT_MAP_OPT_KERNEL_CAUCHY,
            if cauchy_delta > 0.0 { cauchy_delta } else { 2.5 },
            100usize,
            1e-7_f64,
        ),
    ];

    for (pass, &(kernel_id, delta, min_iters, min_rel_tol)) in schedule.iter().enumerate() {
        if pass > 0 {
            if let Some((yaw_e2m, t_e2m, rms_m)) =
                crate::georef::estimate_4dof_enu_to_map(&cur_poses, enu_priors)
            {
                georef.yaw_enu_to_map_rad = yaw_e2m;
                georef.t_enu_to_map_m = t_e2m;
                georef.rms_m = rms_m;
            }
        }

        let map_priors: Vec<LtMapOptGnssPrior> = enu_priors
            .iter()
            .map(|p| {
                let mut mp = p.to_map_pgo_prior(&georef, delta);
                mp.robust_kernel = kernel_id;
                mp.robust_delta = delta;
                mp
            })
            .collect();
        let pass_edges: Vec<LtMapOptEdge> = if pass < 2 {
            edges
                .iter()
                .map(|e| {
                    let mut edge = *e;
                    if edge.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY {
                        edge.robust_kernel = LT_MAP_OPT_KERNEL_HUBER;
                        edge.robust_delta = edge.robust_delta.max(3.0);
                    }
                    edge
                })
                .collect()
        } else {
            edges.to_vec()
        };
        let mut pass_cfg = *config;
        pass_cfg.max_iterations = config.max_iterations.max(min_iters);
        pass_cfg.relative_error_tol = config.relative_error_tol.max(min_rel_tol);
        let (solved, rep) = solve_gravity_pgo_with_priors(
            &cur_poses,
            gravity_ref,
            &pass_edges,
            &map_priors,
            true,
            &pass_cfg,
        );
        last_report = rep;
        if rep.status != LT_MAP_OPT_PGO_OK || solved.is_empty() {
            return (Vec::new(), georef, rep);
        }
        cur_poses = solved;
    }

    if let Some((yaw_e2m, t_e2m, rms_m)) =
        crate::georef::estimate_4dof_enu_to_map(&cur_poses, enu_priors)
    {
        georef.yaw_enu_to_map_rad = yaw_e2m;
        georef.t_enu_to_map_m = t_e2m;
        georef.rms_m = rms_m;
        georef.locked = true;
    }
    (cur_poses, georef, last_report)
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
    let use_pcg = config.linear_solver == LT_MAP_OPT_SOLVER_PCG;
    let mut chol_ws = (!use_pcg).then(|| {
        let order = sys.compute_min_degree_order();
        sys.prepare_cholesky(&order)
    });

    let mut current_cost = initial_cost;
    let mut lambda = config.lambda_initial;
    let lambda_factor = config.lambda_factor;
    let max_lambda = 1e12;
    let mut iterations = 0usize;
    let mut step_converged = false;
    let mut solver_failed = false;

    for _iter in 0..config.max_iterations {
        sys.zero_values();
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
        let mut pcg_buf: Vec<[f64; 6]>;
        for _try in 0..24 {
            let dx_opt: Option<&[[f64; 6]]> = if let Some(ws) = chol_ws.as_mut() {
                sys.solve_cholesky_with_workspace(lambda, ws)
            } else if let Some(v) =
                sys.solve_block_pcg(
                    lambda,
                    config.pcg_max_iterations as usize,
                    config.pcg_tolerance,
                )
            {
                pcg_buf = v;
                Some(pcg_buf.as_slice())
            } else {
                None
            };
            if let Some(dx) = dx_opt {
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
    let converged = step_converged && !solver_failed && iterations <= config.max_iterations;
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

/// Full 6-DoF `SE(3)` pose-graph LM solver with soft per-node gravity priors AND robust
/// unary GNSS position/yaw priors. All `n` nodes are free (allowing global roll/pitch
/// refinement to eliminate initial IMU gravity-tilt bias across GNSS-Z baselines) with a
/// tiny gauge stabilizer on Pose 0 in `(x, y, yaw)`.
pub fn solve_6dof_gravity_pgo_with_priors(
    initial_poses: &[LtMapOptPose],
    edges: &[LtMapOptEdge],
    gravity_priors: &[LtMapOptGravityPrior],
    gnss_priors: &[LtMapOptGnssPrior],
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

    let mut prepared_gnss = Vec::with_capacity(gnss_priors.len());
    for gp in gnss_priors {
        if gp.node_index >= n
            || !gp.position_xyz.iter().all(|v| v.is_finite())
            || !gp.position_info.iter().all(|v| v.is_finite() && *v >= 0.0)
            || !gp.yaw_rad.is_finite()
            || !gp.yaw_info.is_finite()
            || gp.yaw_info < 0.0
        {
            report.status = LT_MAP_OPT_PGO_INVALID_CONSTRAINT;
            return (Vec::new(), report);
        }
        let Ok(kernel) = RobustKernel::from_raw(gp.robust_kernel, gp.robust_delta) else {
            report.status = LT_MAP_OPT_PGO_INVALID_CONSTRAINT;
            return (Vec::new(), report);
        };
        if gp.position_info[0] > 0.0
            || gp.position_info[1] > 0.0
            || gp.position_info[2] > 0.0
            || gp.yaw_info > 0.0
        {
            prepared_gnss.push(PreparedGnssPrior {
                node: gp.node_index,
                pos: gp.position_xyz,
                pos_info: gp.position_info,
                yaw_rad: gp.yaw_rad,
                yaw_info: gp.yaw_info,
                kernel,
            });
        }
    }

    let mut states: Vec<(Mat3, [f64; 3])> = initial_poses
        .iter()
        .map(|&p| {
            let tf = RigidTransform::from_pose(p);
            (tf.r, tf.t)
        })
        .collect();
    let p0_init_t = states[0].1;
    let p0_init_yaw = states[0].0[1][0].atan2(states[0].0[0][0]);
    const ANCHOR_XY_W: f64 = 1.0e-3;
    const ANCHOR_YAW_W: f64 = 1.0e-2;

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
        for gp in &prepared_gnss {
            let (r_i, t_i) = st[gp.node];
            let ex = t_i[0] - gp.pos[0];
            let ey = t_i[1] - gp.pos[1];
            let ez = t_i[2] - gp.pos[2];
            let s_pos =
                gp.pos_info[0] * ex * ex + gp.pos_info[1] * ey * ey + gp.pos_info[2] * ez * ez;
            let (rho_p, _) = gp.kernel.eval(s_pos);
            total += rho_p;
            if gp.yaw_info > 0.0 {
                let yaw_i = r_i[1][0].atan2(r_i[0][0]);
                let eyaw = wrap_angle_pi(yaw_i - gp.yaw_rad);
                let (rho_y, _) = gp.kernel.eval(gp.yaw_info * eyaw * eyaw);
                total += rho_y;
            }
        }
        let d0x = st[0].1[0] - p0_init_t[0];
        let d0y = st[0].1[1] - p0_init_t[1];
        let d0yaw = wrap_angle_pi(st[0].0[1][0].atan2(st[0].0[0][0]) - p0_init_yaw);
        total += 0.5 * ANCHOR_XY_W * (d0x * d0x + d0y * d0y) + 0.5 * ANCHOR_YAW_W * d0yaw * d0yaw;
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

    let mut sys = BlockSparseSystem::<6>::new(n);
    for edge in &prepared {
        sys.add_block(edge.from, edge.to, &[[0.0; 6]; 6]);
    }
    let use_pcg = config.linear_solver == LT_MAP_OPT_SOLVER_PCG;
    let mut chol_ws = (!use_pcg).then(|| {
        let order = sys.compute_min_degree_order();
        sys.prepare_cholesky(&order)
    });

    let mut current_cost = initial_cost;
    let mut lambda = config.lambda_initial;
    let lambda_factor = config.lambda_factor;
    let max_lambda = 1e12;
    let mut iterations = 0usize;
    let mut step_converged = false;
    let mut solver_failed = false;

    for _iter in 0..config.max_iterations {
        sys.zero_values();
        for edge in &prepared {
            let (fr, ft) = states[edge.from];
            let (tr, tt) = states[edge.to];
            let (err, hf, ht) =
                se3_between_residual_and_jacobians(&edge.rel_r, edge.rel_t, &fr, ft, &tr, tt);
            let (we, s) = quad_form_6(&edge.omega, &err);
            let (_, w_irls) = edge.kernel.eval(s);

            let mut whf = [[0.0; 6]; 6];
            let mut wht = [[0.0; 6]; 6];
            for r in 0..6 {
                for c in 0..6 {
                    let mut sf = 0.0;
                    let mut st_sum = 0.0;
                    for k in 0..6 {
                        sf += edge.omega[r][k] * hf[k][c];
                        st_sum += edge.omega[r][k] * ht[k][c];
                    }
                    whf[r][c] = sf * w_irls;
                    wht[r][c] = st_sum * w_irls;
                }
            }
            let mut hff = [[0.0; 6]; 6];
            let mut htt = [[0.0; 6]; 6];
            let mut hft = [[0.0; 6]; 6];
            let mut gf = [0.0; 6];
            let mut gt = [0.0; 6];
            for r in 0..6 {
                let mut gfs = 0.0;
                let mut gts = 0.0;
                for k in 0..6 {
                    gfs += hf[k][r] * we[k];
                    gts += ht[k][r] * we[k];
                }
                gf[r] = gfs * w_irls;
                gt[r] = gts * w_irls;
                for c in 0..6 {
                    let mut sff = 0.0;
                    let mut stt = 0.0;
                    let mut sft = 0.0;
                    for k in 0..6 {
                        sff += hf[k][r] * whf[k][c];
                        stt += ht[k][r] * wht[k][c];
                        sft += hf[k][r] * wht[k][c];
                    }
                    hff[r][c] = sff;
                    htt[r][c] = stt;
                    hft[r][c] = sft;
                }
            }
            sys.add_block(edge.from, edge.from, &hff);
            sys.add_grad(edge.from, &gf);
            sys.add_block(edge.to, edge.to, &htt);
            sys.add_grad(edge.to, &gt);
            sys.add_block(edge.from, edge.to, &hft);
        }

        // Soft per-node gravity priors on all nodes (including Pose 0).
        for pr in &priors {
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
            sys.add_block(pr.node_index, pr.node_index, &h_blk);
            sys.add_grad(pr.node_index, &g_vec);
        }

        // Unary 3D GNSS position & optional yaw factors (exact right-tangent Jacobians).
        for gp in &prepared_gnss {
            let (r_i, t_i) = states[gp.node];
            let ex = t_i[0] - gp.pos[0];
            let ey = t_i[1] - gp.pos[1];
            let ez = t_i[2] - gp.pos[2];
            let s_pos =
                gp.pos_info[0] * ex * ex + gp.pos_info[1] * ey * ey + gp.pos_info[2] * ez * ez;
            let (_, wp) = gp.kernel.eval(s_pos);
            let w_xyz = [wp * gp.pos_info[0], wp * gp.pos_info[1], wp * gp.pos_info[2]];
            let we_p = [w_xyz[0] * ex, w_xyz[1] * ey, w_xyz[2] * ez];
            let mut h_blk = [[0.0; 6]; 6];
            let mut g_vec = [0.0; 6];
            for a in 0..3 {
                g_vec[3 + a] = r_i[0][a] * we_p[0] + r_i[1][a] * we_p[1] + r_i[2][a] * we_p[2];
                for b in 0..3 {
                    h_blk[3 + a][3 + b] = w_xyz[0] * r_i[0][a] * r_i[0][b]
                        + w_xyz[1] * r_i[1][a] * r_i[1][b]
                        + w_xyz[2] * r_i[2][a] * r_i[2][b];
                }
            }
            if gp.yaw_info > 0.0 {
                let yaw_i = r_i[1][0].atan2(r_i[0][0]);
                let eyaw = wrap_angle_pi(yaw_i - gp.yaw_rad);
                let (_, wy_k) = gp.kernel.eval(gp.yaw_info * eyaw * eyaw);
                let wy = wy_k * gp.yaw_info;
                let denom = (r_i[0][0] * r_i[0][0] + r_i[1][0] * r_i[1][0]).max(1.0e-6);
                let j_yaw = [
                    0.0,
                    (r_i[1][0] * r_i[0][2] - r_i[0][0] * r_i[1][2]) / denom,
                    (r_i[0][0] * r_i[1][1] - r_i[1][0] * r_i[0][1]) / denom,
                ];
                for a in 0..3 {
                    g_vec[a] += wy * eyaw * j_yaw[a];
                    for b in 0..3 {
                        h_blk[a][b] += wy * j_yaw[a] * j_yaw[b];
                    }
                }
            }
            sys.add_block(gp.node, gp.node, &h_blk);
            sys.add_grad(gp.node, &g_vec);
        }

        // Tiny Pose 0 (x, y, yaw) gauge stabilizer keeping normal matrix SPD even if GNSS is colinear.
        {
            let (r0, t0) = states[0];
            let d0x = t0[0] - p0_init_t[0];
            let d0y = t0[1] - p0_init_t[1];
            let d0yaw = wrap_angle_pi(r0[1][0].atan2(r0[0][0]) - p0_init_yaw);
            let mut h0 = [[0.0; 6]; 6];
            let mut g0 = [0.0; 6];
            let denom = (r0[0][0] * r0[0][0] + r0[1][0] * r0[1][0]).max(1.0e-6);
            let j_yaw = [
                0.0,
                (r0[1][0] * r0[0][2] - r0[0][0] * r0[1][2]) / denom,
                (r0[0][0] * r0[1][1] - r0[1][0] * r0[0][1]) / denom,
            ];
            for a in 0..3 {
                g0[a] = ANCHOR_YAW_W * d0yaw * j_yaw[a];
                g0[3 + a] = ANCHOR_XY_W * (r0[0][a] * d0x + r0[1][a] * d0y);
                for b in 0..3 {
                    h0[a][b] = ANCHOR_YAW_W * j_yaw[a] * j_yaw[b];
                    h0[3 + a][3 + b] = ANCHOR_XY_W * (r0[0][a] * r0[0][b] + r0[1][a] * r0[1][b]);
                }
            }
            sys.add_block(0, 0, &h0);
            sys.add_grad(0, &g0);
        }

        if sys.grad_inf_norm() <= 1e-10 {
            step_converged = true;
            break;
        }

        let prev_cost = current_cost;
        let mut accepted = false;
        let mut candidate = states.clone();
        let mut pcg_buf: Vec<[f64; 6]>;
        for _try in 0..24 {
            let dx_opt: Option<&[[f64; 6]]> = if let Some(ws) = chol_ws.as_mut() {
                sys.solve_cholesky_with_workspace(lambda, ws)
            } else if let Some(v) =
                sys.solve_block_pcg(
                    lambda,
                    config.pcg_max_iterations as usize,
                    config.pcg_tolerance,
                )
            {
                pcg_buf = v;
                Some(pcg_buf.as_slice())
            } else {
                None
            };
            if let Some(dx) = dx_opt {
                candidate.copy_from_slice(&states);
                let mut step_sq = 0.0;
                for i in 0..n {
                    let d = &dx[i];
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
    let converged = step_converged && !solver_failed && iterations <= config.max_iterations;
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

/// Jointly estimate `T_map_enu` and solve full 6-DoF soft-gravity + GNSS PGO via 3-stage
/// Graduated Non-Convexity (Huber 15 m -> Huber 3 m -> Cauchy). Allowing soft roll/pitch
/// adjustment (`total global gravity stiffness ~= 4e4`) eliminates `0.2-0.5 deg` initial
/// IMU accelerometer-bias gravity tilt across outdoor GNSS baselines and long indoor halls.
pub fn solve_6dof_gravity_pgo_with_gnss_alignment(
    initial_poses: &[LtMapOptPose],
    gravity_ref: &[LtMapOptPose],
    edges: &[LtMapOptEdge],
    enu_priors: &[crate::georef::GnssKeyframePrior],
    mut georef: crate::georef::MapGeoRef,
    cauchy_delta: f64,
    config: &LtMapOptPgoConfig,
) -> (Vec<LtMapOptPose>, crate::georef::MapGeoRef, LtMapOptPgoReport) {
    let n = initial_poses.len();
    if n == 0 || gravity_ref.len() != n {
        let mut rep = LtMapOptPgoReport::default();
        rep.status = LT_MAP_OPT_PGO_INVALID_GRAVITY_REF;
        return (Vec::new(), georef, rep);
    }

    let mut cur_poses = initial_poses.to_vec();
    let mut last_report = LtMapOptPgoReport::default();

    let prefix_len = enu_priors.len().min(12);
    let init_align = crate::georef::estimate_4dof_enu_to_map(&cur_poses, &enu_priors[..prefix_len])
        .or_else(|| crate::georef::estimate_4dof_enu_to_map(&cur_poses, enu_priors));
    let Some((init_yaw, init_t, init_rms)) = init_align else {
        let (solved, rep) = solve_gravity_pgo(initial_poses, gravity_ref, edges, config);
        return (solved, georef, rep);
    };
    georef.yaw_enu_to_map_rad = init_yaw;
    georef.t_enu_to_map_m = init_t;
    georef.rms_m = init_rms;
    georef.sample_count = enu_priors.len();
    georef.locked = true;

    // Pass 1-2 use a very light soft gravity prior (~1_000 global stiffness) so outdoor
    // GNSS Z baselines freely level the outdoor segment without fighting indoor gravity priors.
    // After Pass 2 rejects multipath outliers, we measure the global IMU startup tilt
    // `v = R_raw * (R_opt^T * e_z) = R_tilt * e_z` (yaw-invariant) across inlier GNSS nodes
    // and recalibrate all `grav_priors` (including GPS-denied indoor halls) before Pass 3.
    let raw_rots: Vec<Mat3> = gravity_ref.iter().map(|&p| rot_from_pose(p)).collect();
    let init_grav_w = (1_000.0 / (n as f64).max(1.0)).clamp(0.5, 50.0);
    let mut grav_priors: Vec<LtMapOptGravityPrior> = raw_rots
        .iter()
        .enumerate()
        .map(|(i, r)| LtMapOptGravityPrior {
            node_index: i,
            body_gravity: [r[2][0], r[2][1], r[2][2]],
            weight: init_grav_w,
        })
        .collect();

    let schedule = [
        (LT_MAP_OPT_KERNEL_HUBER, 15.0_f64, 80usize, 1e-4_f64),
        (LT_MAP_OPT_KERNEL_HUBER, 3.0_f64, 80usize, 1e-6_f64),
        (
            LT_MAP_OPT_KERNEL_CAUCHY,
            if cauchy_delta > 0.0 { cauchy_delta } else { 2.5 },
            100usize,
            1e-7_f64,
        ),
    ];

    for (pass, &(kernel_id, delta, min_iters, min_rel_tol)) in schedule.iter().enumerate() {
        if pass > 0 {
            if let Some((yaw_e2m, t_e2m, rms_m)) =
                crate::georef::estimate_4dof_enu_to_map(&cur_poses, enu_priors)
            {
                georef.yaw_enu_to_map_rad = yaw_e2m;
                georef.t_enu_to_map_m = t_e2m;
                georef.rms_m = rms_m;
            }
        }
        let map_priors: Vec<LtMapOptGnssPrior> = enu_priors
            .iter()
            .map(|p| {
                let mut mp = p.to_map_pgo_prior(&georef, delta);
                mp.robust_kernel = kernel_id;
                mp.robust_delta = delta;
                mp
            })
            .collect();
        let pass_edges: Vec<LtMapOptEdge> = if pass < 2 {
            edges
                .iter()
                .map(|e| {
                    let mut edge = *e;
                    if edge.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY {
                        edge.robust_kernel = LT_MAP_OPT_KERNEL_HUBER;
                        edge.robust_delta = edge.robust_delta.max(3.0);
                    }
                    edge
                })
                .collect()
        } else {
            edges.to_vec()
        };
        let mut pass_cfg = *config;
        pass_cfg.max_iterations = config.max_iterations.max(min_iters);
        pass_cfg.relative_error_tol = config.relative_error_tol.max(min_rel_tol);
        let (solved, rep) = solve_6dof_gravity_pgo_with_priors(
            &cur_poses,
            &pass_edges,
            &grav_priors,
            &map_priors,
            &pass_cfg,
        );
        last_report = rep;
        if rep.status != LT_MAP_OPT_PGO_OK || solved.is_empty() {
            return (Vec::new(), georef, rep);
        }
        cur_poses = solved;

        // After Pass 2 (Huber 3 m), calibrate global IMU gravity axis across clean open-sky
        // GNSS inliers only (filtering multipath-inflated priors so canopy false-fixes cannot
        // tilt the calibrated gravity axis).
        if pass == 1 {
            let mut strict_vx: Vec<f64> = Vec::new();
            let mut strict_vy: Vec<f64> = Vec::new();
            let mut loose_vx: Vec<f64> = Vec::new();
            let mut loose_vy: Vec<f64> = Vec::new();
            for (gp, mp) in enu_priors.iter().zip(map_priors.iter()) {
                let idx = gp.node_index;
                if idx >= n {
                    continue;
                }
                let p = cur_poses[idx];
                let dz_abs = (p.z - mp.position_xyz[2]).abs();
                let err_3d = ((p.x - mp.position_xyz[0]).powi(2)
                    + (p.y - mp.position_xyz[1]).powi(2)
                    + dz_abs * dz_abs)
                .sqrt();
                if err_3d > 0.50 {
                    continue;
                }
                // Exact yaw-invariant SO(3) identity:
                // v_i = R_raw,i * (R_opt,i^T * e_z) = R_tilt * R_z(-dyaw_i) * e_z = R_tilt * e_z.
                let r_opt = rot_from_pose(p);
                let opt_up = [r_opt[2][0], r_opt[2][1], r_opt[2][2]];
                let v = mat3_vec(&raw_rots[idx], opt_up);
                if gp.pos_info[2] >= 25.0 && err_3d <= 0.25 && dz_abs <= 0.15 {
                    strict_vx.push(v[0]);
                    strict_vy.push(v[1]);
                }
                loose_vx.push(v[0]);
                loose_vy.push(v[1]);
            }
            let (mut vx_samples, mut vy_samples) = if strict_vx.len() >= 3 {
                (strict_vx, strict_vy)
            } else {
                (loose_vx, loose_vy)
            };
            if vx_samples.len() >= 3 {
                vx_samples.sort_by(|a, b| a.total_cmp(b));
                vy_samples.sort_by(|a, b| a.total_cmp(b));
                let mut vx = vx_samples[vx_samples.len() / 2];
                let mut vy = vy_samples[vy_samples.len() / 2];
                let max_sin = 3.0_f64.to_radians().sin();
                let h_norm = vx.hypot(vy);
                if h_norm > max_sin {
                    let s = max_sin / h_norm;
                    vx *= s;
                    vy *= s;
                }
                let vz = (1.0 - vx * vx - vy * vy).max(1.0e-6).sqrt();
                let v_tilt_ez = [vx, vy, vz];
                // Per-node IMU gravity stiffness is an intensive physical property (~4 deg/node
                // once global startup tilt is calibrated), preventing local pitch hinging on
                // long trajectories without over-constraining genuine slow IMU tilt drift.
                let cal_grav_w = 200.0_f64;
                for (i, pr) in grav_priors.iter_mut().enumerate() {
                    let r = &raw_rots[i];
                    pr.body_gravity = [
                        r[0][0] * v_tilt_ez[0] + r[1][0] * v_tilt_ez[1] + r[2][0] * v_tilt_ez[2],
                        r[0][1] * v_tilt_ez[0] + r[1][1] * v_tilt_ez[1] + r[2][1] * v_tilt_ez[2],
                        r[0][2] * v_tilt_ez[0] + r[1][2] * v_tilt_ez[1] + r[2][2] * v_tilt_ez[2],
                    ];
                    pr.weight = cal_grav_w;
                }
            }
        }
    }

    if let Some((yaw_e2m, t_e2m, rms_m)) =
        crate::georef::estimate_4dof_enu_to_map(&cur_poses, enu_priors)
    {
        georef.yaw_enu_to_map_rad = yaw_e2m;
        georef.t_enu_to_map_m = t_e2m;
        georef.rms_m = rms_m;
        georef.locked = true;
    }
    (cur_poses, georef, last_report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::georef::{GnssKeyframePrior, MapGeoRef};
    use crate::se3::{between_poses, compose_pose, pose_with_rpy};

    // Pass-2 gravity calibration must recover a 2 deg IMU tilt accurately even when
    // open-loop yaw drifts a full 180 deg across the outdoor GNSS stretch before an indoor hall.
    #[test]
    fn gnss_pgo_6dof_tilt_under_yaw_drift() {
        let n = 100usize;
        let gnss_n = 60usize;
        let step_m = 1.0_f64;
        let gt_poses: Vec<LtMapOptPose> = (0..n)
            .map(|i| LtMapOptPose {
                x: i as f64 * step_m,
                y: 0.0,
                z: 0.0,
                ..Default::default()
            })
            .collect();

        // Accumulate 180 deg open-loop yaw drift over nodes 0..60, then walk straight 40 m indoors.
        let dyaw_step = std::f64::consts::PI / ((gnss_n - 1) as f64);
        let mut drifted = Vec::with_capacity(n);
        let mut cur = LtMapOptPose::identity();
        for i in 0..n {
            drifted.push(cur);
            let step_yaw = if i + 1 < gnss_n { dyaw_step } else { 0.0 };
            let rel = pose_with_rpy(
                LtMapOptPose {
                    x: step_m,
                    y: 0.0,
                    z: 0.0,
                    ..Default::default()
                },
                0.0,
                0.0,
                step_yaw,
            );
            cur = compose_pose(cur, rel);
        }

        // Inject 2.0 deg initial IMU pitch tilt on the entire raw LIO frame.
        let tilt_rad = -2.0_f64.to_radians();
        let r_tilt = pose_with_rpy(LtMapOptPose::identity(), 0.0, tilt_rad, 0.0);
        let tilted: Vec<LtMapOptPose> = drifted
            .iter()
            .map(|&p| compose_pose(r_tilt, p))
            .collect();

        let mut edges = Vec::with_capacity(n - 1);
        for i in 0..(n - 1) {
            let rel = between_poses(tilted[i], tilted[i + 1]);
            let mut info = [0.0; 21];
            info[0] = 50_000.0;
            info[6] = 50_000.0;
            info[11] = 25.0;
            info[15] = 400.0;
            info[18] = 400.0;
            info[20] = 400.0;
            edges.push(LtMapOptEdge {
                from_index: i,
                to_index: i + 1,
                pose_from_to: rel,
                information_upper: info,
                robust_kernel: LT_MAP_OPT_KERNEL_L2,
                _pad: 0,
                robust_delta: 0.0,
            });
        }

        let z_rmse_raw = (tilted.iter().map(|p| p.z * p.z).sum::<f64>() / n as f64).sqrt();
        assert!(
            z_rmse_raw > 0.50,
            "expected tilted raw Z RMSE > 0.50 m, got {z_rmse_raw:.3}"
        );

        let priors: Vec<GnssKeyframePrior> = (0..gnss_n)
            .map(|i| GnssKeyframePrior {
                node_index: i,
                enu_xyz: [gt_poses[i].x, gt_poses[i].y, gt_poses[i].z],
                pos_info: [2500.0, 2500.0, 625.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            })
            .collect();

        let cfg = LtMapOptPgoConfig {
            max_iterations: 200,
            ..Default::default()
        };
        let (solved, georef, rep) = solve_6dof_gravity_pgo_with_gnss_alignment(
            &tilted,
            &tilted,
            &edges,
            &priors,
            MapGeoRef {
                origin_lat_deg: 48.78,
                origin_lon_deg: 9.17,
                origin_alt_m: 250.0,
                ..Default::default()
            },
            2.0,
            &cfg,
        );
        assert_eq!(rep.status, LT_MAP_OPT_PGO_OK, "6-DoF GNSS PGO failed: {rep:?}");
        let z_rmse_post = (solved
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let enu = georef.map_to_enu_point([p.x, p.y, p.z]);
                (enu[2] - gt_poses[i].z).powi(2)
            })
            .sum::<f64>()
            / n as f64)
            .sqrt();
        assert!(
            z_rmse_post < 0.15 && z_rmse_post < z_rmse_raw * 0.25,
            "Pass-2 tilt calibration corrupted under 180 deg yaw drift: raw={z_rmse_raw:.3}m post={z_rmse_post:.4}m"
        );
        // Also verify exact SO(3) yaw-invariance under a full 180 deg heading offset (where
        // the old R_opt * R_raw^T * e_z bug inverted tilt sign and doubled error to ~4 deg).
        let yaw_pi = pose_with_rpy(LtMapOptPose::identity(), 0.0, 0.0, std::f64::consts::PI);
        let rotated_gt: Vec<LtMapOptPose> = gt_poses
            .iter()
            .map(|&p| compose_pose(r_tilt, compose_pose(yaw_pi, p)))
            .collect();
        let rot_edges: Vec<LtMapOptEdge> = (0..(n - 1))
            .map(|i| LtMapOptEdge {
                from_index: i,
                to_index: i + 1,
                pose_from_to: between_poses(rotated_gt[i], rotated_gt[i + 1]),
                information_upper: edges[i].information_upper,
                robust_kernel: LT_MAP_OPT_KERNEL_L2,
                _pad: 0,
                robust_delta: 0.0,
            })
            .collect();
        let (rot_solved, rot_georef, rot_rep) = solve_6dof_gravity_pgo_with_gnss_alignment(
            &rotated_gt,
            &rotated_gt,
            &rot_edges,
            &priors,
            MapGeoRef {
                origin_lat_deg: 48.78,
                origin_lon_deg: 9.17,
                origin_alt_m: 250.0,
                ..Default::default()
            },
            2.0,
            &cfg,
        );
        assert_eq!(rot_rep.status, LT_MAP_OPT_PGO_OK);
        let rot_z_rmse = (rot_solved
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let enu = rot_georef.map_to_enu_point([p.x, p.y, p.z]);
                (enu[2] - gt_poses[i].z).powi(2)
            })
            .sum::<f64>()
            / n as f64)
            .sqrt();
        assert!(
            rot_z_rmse < 0.03,
            "180 deg yaw offset must recover exact 2 deg tilt (<3cm Z RMSE), got {rot_z_rmse:.4}m"
        );
    }

    // Symbolic CSR Cholesky workspace and Block-Jacobi PCG must converge to identical
    // solutions on multi-loop 4-DoF and 6-DoF graphs, and scale cleanly to 2,000+ nodes.
    #[test]
    fn pgo_symbolic_csr_and_pcg_parity() {
        use crate::se3::pose_translation_distance;
        let n = 400usize;
        let radius = 25.0_f64;
        let mut gt = Vec::with_capacity(n);
        let mut drifted = Vec::with_capacity(n);
        for i in 0..n {
            let theta = 2.0 * std::f64::consts::PI * (i as f64) / 200.0;
            let p_gt = pose_with_rpy(
                LtMapOptPose {
                    x: radius * theta.cos(),
                    y: radius * theta.sin(),
                    z: 0.0,
                    ..LtMapOptPose::identity()
                },
                0.0,
                0.0,
                theta + std::f64::consts::FRAC_PI_2,
            );
            let drift = (i as f64) / (n as f64);
            let p_dr = pose_with_rpy(
                LtMapOptPose {
                    x: p_gt.x + 1.8 * drift,
                    y: p_gt.y - 1.2 * drift,
                    z: 0.4 * drift,
                    ..LtMapOptPose::identity()
                },
                0.0,
                0.0,
                theta + std::f64::consts::FRAC_PI_2 + 0.06 * drift,
            );
            gt.push(p_gt);
            drifted.push(p_dr);
        }
        let mut info = [0.0_f64; 21];
        for s in [0usize, 6, 11] {
            info[s] = 4_000.0;
        }
        for s in [15usize, 18, 20] {
            info[s] = 400.0;
        }
        let mut edges = Vec::with_capacity(n + 10);
        for i in 0..(n - 1) {
            edges.push(LtMapOptEdge {
                from_index: i,
                to_index: i + 1,
                pose_from_to: between_poses(drifted[i], drifted[i + 1]),
                information_upper: info,
                robust_kernel: LT_MAP_OPT_KERNEL_L2,
                _pad: 0,
                robust_delta: 0.0,
            });
        }
        for k in (0..200).step_by(20) {
            edges.push(LtMapOptEdge {
                from_index: k + 200,
                to_index: k,
                pose_from_to: between_poses(gt[k + 200], gt[k]),
                information_upper: info,
                robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
                _pad: 0,
                robust_delta: 2.0,
            });
        }

        let cfg_chol = LtMapOptPgoConfig {
            max_iterations: 40,
            linear_solver: LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
            ..Default::default()
        };
        let cfg_pcg = LtMapOptPgoConfig {
            max_iterations: 40,
            linear_solver: LT_MAP_OPT_SOLVER_PCG,
            pcg_max_iterations: 1200,
            pcg_tolerance: 1e-9,
            ..Default::default()
        };
        let (sol_chol, rep_chol) = solve_gravity_pgo(&drifted, &drifted, &edges, &cfg_chol);
        let (sol_pcg, rep_pcg) = solve_gravity_pgo(&drifted, &drifted, &edges, &cfg_pcg);
        assert_eq!(rep_chol.status, LT_MAP_OPT_PGO_OK, "chol={rep_chol:?}");
        assert_eq!(rep_pcg.status, LT_MAP_OPT_PGO_OK, "pcg={rep_pcg:?}");
        let max_diff = sol_chol
            .iter()
            .zip(sol_pcg.iter())
            .map(|(a, b)| pose_translation_distance(*a, *b))
            .fold(0.0_f64, f64::max);
        assert!(max_diff < 1e-4, "Cholesky vs PCG max_diff={max_diff:.6} m");
        let loop_gap = pose_translation_distance(sol_chol[200], sol_chol[0]);
        assert!(loop_gap < 0.05, "loop not closed: gap={loop_gap:.4} m");

        // Scale check on 2,000-node multi-loop graph: verify symbolic CSR + bucket AMD
        // stays fast and closes every revisit cleanly.
        let n2 = 2_000usize;
        let mut poses2 = Vec::with_capacity(n2);
        let mut edges2 = Vec::with_capacity(n2 + 40);
        for i in 0..n2 {
            let theta = 2.0 * std::f64::consts::PI * (i as f64) / 500.0;
            let drift = (i as f64) / (n2 as f64);
            poses2.push(pose_with_rpy(
                LtMapOptPose {
                    x: 40.0 * theta.cos() + 2.5 * drift,
                    y: 40.0 * theta.sin() - 1.5 * drift,
                    z: 0.6 * drift,
                    ..LtMapOptPose::identity()
                },
                0.0,
                0.0,
                theta + std::f64::consts::FRAC_PI_2,
            ));
        }
        for i in 0..(n2 - 1) {
            edges2.push(LtMapOptEdge {
                from_index: i,
                to_index: i + 1,
                pose_from_to: between_poses(poses2[i], poses2[i + 1]),
                information_upper: info,
                robust_kernel: LT_MAP_OPT_KERNEL_L2,
                _pad: 0,
                robust_delta: 0.0,
            });
        }
        for lap in 1..4 {
            for k in (0..500).step_by(50) {
                edges2.push(LtMapOptEdge {
                    from_index: lap * 500 + k,
                    to_index: k,
                    pose_from_to: LtMapOptPose::identity(),
                    information_upper: info,
                    robust_kernel: LT_MAP_OPT_KERNEL_CAUCHY,
                    _pad: 0,
                    robust_delta: 4.74,
                });
            }
        }
        let t0 = std::time::Instant::now();
        let (sol2, rep2) = solve_gravity_pgo(&poses2, &poses2, &edges2, &cfg_chol);
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(rep2.status, LT_MAP_OPT_PGO_OK, "2000-node PGO failed: {rep2:?}");
        let gap2 = pose_translation_distance(sol2[1500], sol2[0]);
        assert!(gap2 < 0.05, "2000-node loop gap={gap2:.4}m elapsed={elapsed_ms:.1}ms");
        eprintln!(
            "[bench] pgo 2000-node 30-loop solve: {elapsed_ms:.1} ms ({} iters, gap={gap2:.4} m)",
            rep2.iterations
        );
    }
}
