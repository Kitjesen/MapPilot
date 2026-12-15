//! Online incremental LIO-SAM loop-closure backend and adaptive voxel preview
//! accumulator (`lingtu_map_opt_core` ABI v2).
//!
//! Pure safe Rust (`0 unsafe`, `std` only), replacing `gtsam::ISAM2` and PCL ICP
//! in `src/localization/online_mapping/{backend.cpp,worker.cpp}`:
//! - Incremental SE(3) pose graph with exact gauge anchoring on node 0
//!   (mathematically identical global minimum to the weak global prior +
//!   odometry/loop relative factors without Cholesky's 1e14 condition-number loss),
//!   diagonal Gaussian odometry factors, and Huber-robust loop factors
//! - Uncapped deterministic voxel centroid submap downsampling
//! - 32-hypothesis 3-step rigid SVD coarse candidate retrieval over a shared
//!   coarse history union with SE(3) mode deduplication
//! - Point-to-point SVD ICP fine registration + unbounded fitness score +
//!   inlier overlap & RMSE verification
//! - Competing-place ambiguity gate & 4-pose raw-odometry SE(3) cycle consistency
//! - Adaptive resolution-doubling voxel preview grid (`addPreviewPoint`)

use std::time::Instant;

use crate::loop_icp::FlatKdTree;
use crate::pgo::{BlockSparseSystem, RobustKernel};
use crate::se3::{
    add3, between_poses, compose_pose, cross3, dot3, fast_map_with_capacity, inverse_pose,
    is_valid_pose, mat3_identity, mat3_mul, mat3_transpose, mat3_vec, norm3, normalize_pose,
    pose_from_rt, se3_between_residual_and_jacobians, se3_exp, se3_log, so3_log, sub3,
    FastHashMap, LtMapOptPoint, LtMapOptPose, Mat3, RigidTransform,
};

pub const LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE: u32 = 0;
pub const LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY: u32 = 1;
pub const LT_MAP_OPT_ONLINE_REASON_CANDIDATE_BUDGET_PENDING: u32 = 2;
pub const LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED: u32 = 3;
pub const LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM: u32 = 4;
pub const LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED: u32 = 5;
pub const LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED: u32 = 6;
pub const LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY: u32 = 7;
pub const LT_MAP_OPT_ONLINE_REASON_AMBIGUOUS_PLACE: u32 = 8;
pub const LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_PENDING: u32 = 9;
pub const LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT: u32 = 10;
pub const LT_MAP_OPT_ONLINE_REASON_ACCEPTED: u32 = 11;

pub fn online_reason_to_cstr_bytes(code: u32) -> &'static [u8] {
    match code {
        LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE => b"no_candidate\0",
        LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY => b"insufficient_geometry\0",
        LT_MAP_OPT_ONLINE_REASON_CANDIDATE_BUDGET_PENDING => b"candidate_budget_pending\0",
        LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED => b"icp_not_converged\0",
        LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM => b"nonfinite_transform\0",
        LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED => b"fitness_rejected\0",
        LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED => b"overlap_rejected\0",
        LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY => b"valid_geometry\0",
        LT_MAP_OPT_ONLINE_REASON_AMBIGUOUS_PLACE => b"ambiguous_place\0",
        LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_PENDING => b"confirmation_pending\0",
        LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT => b"confirmation_inconsistent\0",
        LT_MAP_OPT_ONLINE_REASON_ACCEPTED => b"accepted\0",
        _ => b"unknown\0",
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptOnlineConfig {
    pub radius_m: f64,
    pub min_time_s: f64,
    pub submap_half_window: i32,
    pub _pad: u32,
    pub voxel_m: f64,
    pub max_fitness: f64,
    pub correspondence_m: f64,
    pub inlier_distance_m: f64,
    pub min_overlap: f64,
    pub translation_sigma_m: f64,
    pub rotation_sigma_rad: f64,
    pub huber_k: f64,
    pub confirm_distance_m: f64,
    pub consistency_m: f64,
    pub consistency_rad: f64,
    pub odom_variance: [f64; 6],
}

impl Default for LtMapOptOnlineConfig {
    fn default() -> Self {
        Self {
            radius_m: 15.0,
            min_time_s: 30.0,
            submap_half_window: 25,
            _pad: 0,
            voxel_m: 0.2,
            max_fitness: 0.3,
            correspondence_m: 2.0,
            inlier_distance_m: 0.3,
            min_overlap: 0.5,
            translation_sigma_m: 0.1,
            rotation_sigma_rad: 0.05,
            huber_k: 1.345,
            confirm_distance_m: 1.0,
            consistency_m: 0.4,
            consistency_rad: 0.1,
            odom_variance: [1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptOnlineLoopResult {
    pub current: usize,
    pub stamp_s: f64,
    pub accepted: u8,
    pub _pad0: [u8; 3],
    pub previous: i32,
    pub reason_code: u32,
    pub _pad1: u32,
    pub fitness: f64,
    pub overlap: f64,
    pub inlier_rmse_m: f64,
    pub correction_translation_m: f64,
    pub correction_rotation_rad: f64,
    pub variance: [f64; 6],
    pub measurement: LtMapOptPose,
    pub support_current: i32,
    pub support_previous: i32,
    pub consistency_translation_m: f64,
    pub consistency_rotation_rad: f64,
    pub candidate_count: usize,
    pub verified_candidates: usize,
    pub elapsed_ms: f64,
    pub source_points: usize,
    pub target_points: usize,
    pub target_frame_count: usize,
}

impl Default for LtMapOptOnlineLoopResult {
    fn default() -> Self {
        Self {
            current: 0,
            stamp_s: 0.0,
            accepted: 0,
            _pad0: [0; 3],
            previous: -1,
            reason_code: LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE,
            _pad1: 0,
            fitness: -1.0,
            overlap: 0.0,
            inlier_rmse_m: -1.0,
            correction_translation_m: 0.0,
            correction_rotation_rad: 0.0,
            variance: [0.0; 6],
            measurement: LtMapOptPose::identity(),
            support_current: -1,
            support_previous: -1,
            consistency_translation_m: -1.0,
            consistency_rotation_rad: -1.0,
            candidate_count: 0,
            verified_candidates: 0,
            elapsed_ms: 0.0,
            source_points: 0,
            target_points: 0,
            target_frame_count: 0,
        }
    }
}

pub fn validate_online_config(c: &LtMapOptOnlineConfig) -> Result<(), &'static str> {
    if !c.radius_m.is_finite()
        || c.radius_m <= 0.0
        || !c.min_time_s.is_finite()
        || c.min_time_s < 0.0
        || c.submap_half_window < 0
        || c.submap_half_window > 100
        || !c.voxel_m.is_finite()
        || c.voxel_m <= 0.0
        || !c.max_fitness.is_finite()
        || c.max_fitness <= 0.0
    {
        return Err("invalid LIO-SAM configuration");
    }
    for value in [
        c.correspondence_m,
        c.inlier_distance_m,
        c.translation_sigma_m,
        c.rotation_sigma_rad,
        c.huber_k,
        c.confirm_distance_m,
        c.consistency_m,
        c.consistency_rad,
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err("invalid loop verification configuration");
        }
    }
    if !c.min_overlap.is_finite()
        || c.min_overlap <= 0.0
        || c.min_overlap > 1.0
        || c.inlier_distance_m > c.correspondence_m
    {
        return Err("invalid loop overlap configuration");
    }
    for variance in c.odom_variance {
        if !variance.is_finite() || variance <= 0.0 {
            return Err("invalid LIO-SAM odometry variance");
        }
    }
    Ok(())
}

// ============================================================================
// Pure-Rust 3x3 One-Sided Jacobi SVD & Kabsch Rigid Transform Estimation
// ============================================================================

#[inline]
fn det3(m: &Mat3) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Exact 3x3 SVD `M = U * diag(s) * V^T` via one-sided Jacobi orthogonalization.
/// Singular values are returned descending (`s[0] >= s[1] >= s[2] >= 0`).
pub fn svd_3x3(m: &Mat3) -> (Mat3, [f64; 3], Mat3) {
    let mut a = *m;
    let mut v = mat3_identity();
    for _ in 0..32 {
        let mut converged = true;
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            let mut app = 0.0;
            let mut aqq = 0.0;
            let mut apq = 0.0;
            for r in 0..3 {
                app += a[r][p] * a[r][p];
                aqq += a[r][q] * a[r][q];
                apq += a[r][p] * a[r][q];
            }
            if apq.abs() <= 1e-15 * (app * aqq).sqrt() {
                continue;
            }
            converged = false;
            let tau = (aqq - app) / (2.0 * apq);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;
            for r in 0..3 {
                let arp = a[r][p];
                let arq = a[r][q];
                a[r][p] = c * arp - s * arq;
                a[r][q] = s * arp + c * arq;

                let vrp = v[r][p];
                let vrq = v[r][q];
                v[r][p] = c * vrp - s * vrq;
                v[r][q] = s * vrp + c * vrq;
            }
        }
        if converged {
            break;
        }
    }

    let mut s = [0.0; 3];
    for c in 0..3 {
        s[c] = (a[0][c] * a[0][c] + a[1][c] * a[1][c] + a[2][c] * a[2][c]).sqrt();
    }
    // Sort descending by singular value.
    let mut order = [0usize, 1, 2];
    if s[order[0]] < s[order[1]] {
        order.swap(0, 1);
    }
    if s[order[1]] < s[order[2]] {
        order.swap(1, 2);
    }
    if s[order[0]] < s[order[1]] {
        order.swap(0, 1);
    }
    let s_sorted = [s[order[0]], s[order[1]], s[order[2]]];
    let mut a_sorted = [[0.0; 3]; 3];
    let mut v_sorted = [[0.0; 3]; 3];
    for new_c in 0..3 {
        let old_c = order[new_c];
        for r in 0..3 {
            a_sorted[r][new_c] = a[r][old_c];
            v_sorted[r][new_c] = v[r][old_c];
        }
    }

    // Orthonormal left singular vectors `U`.
    let mut u0 = if s_sorted[0] > 1e-15 {
        [
            a_sorted[0][0] / s_sorted[0],
            a_sorted[1][0] / s_sorted[0],
            a_sorted[2][0] / s_sorted[0],
        ]
    } else {
        [1.0, 0.0, 0.0]
    };
    let n0 = norm3(u0);
    if n0 > 1e-15 {
        u0 = [u0[0] / n0, u0[1] / n0, u0[2] / n0];
    }

    let u1 = if s_sorted[1] > 1e-15 {
        let mut raw = [
            a_sorted[0][1] / s_sorted[1],
            a_sorted[1][1] / s_sorted[1],
            a_sorted[2][1] / s_sorted[1],
        ];
        let proj = dot3(raw, u0);
        raw = [raw[0] - proj * u0[0], raw[1] - proj * u0[1], raw[2] - proj * u0[2]];
        let n1 = norm3(raw);
        if n1 > 1e-15 {
            [raw[0] / n1, raw[1] / n1, raw[2] / n1]
        } else {
            orthonormal_perp(u0)
        }
    } else {
        orthonormal_perp(u0)
    };

    let mut u2 = cross3(u0, u1);
    if s_sorted[2] > 1e-15 {
        let raw2 = [
            a_sorted[0][2] / s_sorted[2],
            a_sorted[1][2] / s_sorted[2],
            a_sorted[2][2] / s_sorted[2],
        ];
        if dot3(u2, raw2) < 0.0 {
            u2 = [-u2[0], -u2[1], -u2[2]];
        }
    }
    let u = [
        [u0[0], u1[0], u2[0]],
        [u0[1], u1[1], u2[1]],
        [u0[2], u1[2], u2[2]],
    ];
    (u, s_sorted, v_sorted)
}

#[inline]
fn orthonormal_perp(u: [f64; 3]) -> [f64; 3] {
    let basis = if u[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let c = cross3(u, basis);
    let n = norm3(c);
    if n > 1e-15 {
        [c[0] / n, c[1] / n, c[2] / n]
    } else {
        [0.0, 1.0, 0.0]
    }
}

/// Compute rigid Kabsch step `(R, t)` mapping `x -> y` from cross-covariance
/// `cross = sum (x_i - mx)(y_i - my)^T`, rejecting if `s1 <= min_s1_ratio * s0`.
fn kabsch_step(
    cross: &Mat3,
    mx: [f64; 3],
    my: [f64; 3],
    min_s1_ratio: f64,
) -> Option<(Mat3, [f64; 3])> {
    let (u, s, v) = svd_3x3(cross);
    if !s[0].is_finite() || s[0] <= 1e-15 || s[1] <= min_s1_ratio * s[0] {
        return None;
    }
    let ut = mat3_transpose(&u);
    let mut vut = mat3_mul(&v, &ut);
    if det3(&vut) < 0.0 {
        let mut v_flip = v;
        for r in 0..3 {
            v_flip[r][2] = -v_flip[r][2];
        }
        vut = mat3_mul(&v_flip, &ut);
    }
    let t = sub3(my, mat3_vec(&vut, mx));
    Some((vut, t))
}

// ============================================================================
// Uncapped Deterministic Voxel Centroid Downsampling (matching pcl::VoxelGrid)
// ============================================================================

#[derive(Clone, Copy, Default)]
struct CellAccum {
    x: f64,
    y: f64,
    z: f64,
    intensity: f64,
    count: usize,
}

#[inline]
fn voxel_key_i64(x: f64, y: f64, z: f64, leaf: f64) -> (i64, i64, i64) {
    (
        (x / leaf).floor() as i64,
        (y / leaf).floor() as i64,
        (z / leaf).floor() as i64,
    )
}

fn voxel_centroid_uncapped(points: &[LtMapOptPoint], leaf: f64) -> Vec<LtMapOptPoint> {
    let cap = (points.len() / 2).max(64);
    let mut voxel_ids: FastHashMap<(i64, i64, i64), u32> = fast_map_with_capacity(cap);
    let mut accums: Vec<CellAccum> = Vec::with_capacity(cap);
    let mut ordered: Vec<((i64, i64, i64), u32)> = Vec::with_capacity(cap);
    for &p in points {
        if !p.is_finite() {
            continue;
        }
        let key = voxel_key_i64(p.x as f64, p.y as f64, p.z as f64, leaf);
        let slot = match voxel_ids.entry(key) {
            std::collections::hash_map::Entry::Occupied(e) => *e.get() as usize,
            std::collections::hash_map::Entry::Vacant(e) => {
                let id = accums.len() as u32;
                e.insert(id);
                accums.push(CellAccum::default());
                ordered.push((key, id));
                id as usize
            }
        };
        let acc = &mut accums[slot];
        acc.x += p.x as f64;
        acc.y += p.y as f64;
        acc.z += p.z as f64;
        acc.intensity += p.intensity as f64;
        acc.count += 1;
    }
    ordered.sort_unstable_by_key(|&(k, _)| k);
    let mut out = Vec::with_capacity(ordered.len());
    for (_, id) in ordered {
        let acc = accums[id as usize];
        let inv = 1.0 / (acc.count as f64);
        out.push(LtMapOptPoint {
            x: (acc.x * inv) as f32,
            y: (acc.y * inv) as f32,
            z: (acc.z * inv) as f32,
            intensity: (acc.intensity * inv) as f32,
        });
    }
    out
}

// ============================================================================
// Online Incremental Pose-Graph Backend (`Backend`)
// ============================================================================

struct StoredFrame {
    stamp_s: f64,
    odom: LtMapOptPose,
    session_id: u32,
    filtered: Vec<LtMapOptPoint>,
}

struct GraphEdge {
    from: usize,
    to: usize,
    rel_r: Mat3,
    rel_t: [f64; 3],
    inv_var: [f64; 6],
    kernel: RobustKernel,
}

struct StoredRecord {
    target_frames: Vec<usize>,
}

struct PendingObservation {
    current: usize,
    previous: usize,
    measurement: LtMapOptPose,
}

struct CoarseHypothesis {
    previous: usize,
    indices: Vec<usize>,
    coarse_score: f64,
    guess_r: Mat3,
    guess_t: [f64; 3],
    mode: LtMapOptPose,
}

pub struct OnlineBackend {
    config: LtMapOptOnlineConfig,
    frames: Vec<StoredFrame>,
    poses: Vec<LtMapOptPose>,
    edges: Vec<GraphEdge>,
    records: Vec<StoredRecord>,
    pending: Vec<PendingObservation>,
    loops: usize,
    current_session_id: u32,
}

impl OnlineBackend {
    pub fn new(config: LtMapOptOnlineConfig) -> Result<Self, &'static str> {
        validate_online_config(&config)?;
        Ok(Self {
            config,
            frames: Vec::new(),
            poses: Vec::new(),
            edges: Vec::new(),
            records: Vec::new(),
            pending: Vec::new(),
            loops: 0,
            current_session_id: 0,
        })
    }

    pub fn reset(&mut self) {
        self.frames.clear();
        self.poses.clear();
        self.edges.clear();
        self.records.clear();
        self.pending.clear();
        self.loops = 0;
        self.current_session_id = 0;
    }

    pub fn configure(&mut self, config: LtMapOptOnlineConfig) -> Result<(), &'static str> {
        validate_online_config(&config)?;
        self.config = config;
        self.reset();
        Ok(())
    }

    pub fn poses(&self) -> &[LtMapOptPose] {
        &self.poses
    }

    pub fn loops(&self) -> usize {
        self.loops
    }

    pub fn record_target_frames(&self, record_index: usize) -> Option<&[usize]> {
        self.records
            .get(record_index)
            .map(|r| r.target_frames.as_slice())
    }

    pub fn filtered_point_bytes(&self) -> usize {
        self.frames
            .iter()
            .map(|f| f.filtered.capacity() * std::mem::size_of::<LtMapOptPoint>())
            .sum()
    }

    /// Exact factor-graph nonlinear error matching GTSAM `NonlinearFactorGraph::error`.
    pub fn error(&self) -> f64 {
        if self.poses.is_empty() {
            return 0.0;
        }
        let tfs: Vec<(Mat3, [f64; 3])> = self
            .poses
            .iter()
            .map(|&p| {
                let tf = RigidTransform::from_pose(p);
                (tf.r, tf.t)
            })
            .collect();
        self.eval_graph_cost(&tfs)
    }

    fn eval_graph_cost(&self, states: &[(Mat3, [f64; 3])]) -> f64 {
        let mut total = 0.0;
        for edge in &self.edges {
            let (from_r, from_t) = states[edge.from];
            let (to_r, to_t) = states[edge.to];
            let from_rt = mat3_transpose(&from_r);
            let p_r = mat3_mul(&from_rt, &to_r);
            let p_t = mat3_vec(&from_rt, sub3(to_t, from_t));
            let z_rt = mat3_transpose(&edge.rel_r);
            let d_r = mat3_mul(&z_rt, &p_r);
            let d_t = mat3_vec(&z_rt, sub3(p_t, edge.rel_t));
            let err = se3_log(&d_r, d_t);
            let mut s = 0.0;
            for k in 0..6 {
                s += err[k] * err[k] * edge.inv_var[k];
            }
            let (rho, _) = edge.kernel.eval(s);
            total += rho;
        }
        total
    }

    /// Solve the incremental SE(3) pose graph holding node 0 anchored at `frames[0].odom`.
    /// Because all between factors are strictly left-invariant in SE(3) and node 0's prior
    /// is the sole absolute factor, fixing node 0 at `frames[0].odom` produces the exact
    /// global optimum of the weak-prior + relative factor graph without any 1e14
    /// ill-conditioning in Cholesky.
    fn optimize_graph(&mut self) -> Result<(), &'static str> {
        let n = self.poses.len();
        if n <= 1 {
            return Ok(());
        }
        let mut states: Vec<(Mat3, [f64; 3])> = self
            .poses
            .iter()
            .map(|&p| {
                let tf = RigidTransform::from_pose(p);
                (tf.r, tf.t)
            })
            .collect();

        let free_n = n - 1;
        let mut sys = BlockSparseSystem::<6>::new(free_n);
        for edge in &self.edges {
            if edge.from > 0 && edge.to > 0 {
                sys.add_block(edge.from - 1, edge.to - 1, &[[0.0; 6]; 6]);
            }
        }
        let order = sys.compute_min_degree_order();

        let mut current_cost = self.eval_graph_cost(&states);
        let mut lambda = 1e-9_f64;
        let lambda_factor = 10.0_f64;
        let max_lambda = 1e12_f64;
        let mut candidate = states.clone();

        for iter_idx in 0..50usize {
            sys.clear();
            for edge in &self.edges {
                let (from_r, from_t) = states[edge.from];
                let (to_r, to_t) = states[edge.to];
                let (err, hf, ht) = se3_between_residual_and_jacobians(
                    &edge.rel_r,
                    edge.rel_t,
                    &from_r,
                    from_t,
                    &to_r,
                    to_t,
                );
                let mut s = 0.0;
                for k in 0..6 {
                    s += err[k] * err[k] * edge.inv_var[k];
                }
                let (_, w_irls) = edge.kernel.eval(s);
                let mut w_diag = [0.0; 6];
                let mut we = [0.0; 6];
                for k in 0..6 {
                    let w = edge.inv_var[k] * w_irls;
                    w_diag[k] = w;
                    we[k] = w * err[k];
                }

                if edge.from > 0 {
                    let fi = edge.from - 1;
                    let mut hff = [[0.0; 6]; 6];
                    let mut gf = [0.0; 6];
                    for r in 0..6 {
                        let mut gsum = 0.0;
                        for k in 0..6 {
                            gsum += hf[k][r] * we[k];
                        }
                        gf[r] = gsum;
                        for c in r..6 {
                            let mut sum = 0.0;
                            for k in 0..6 {
                                sum += hf[k][r] * w_diag[k] * hf[k][c];
                            }
                            hff[r][c] = sum;
                            hff[c][r] = sum;
                        }
                    }
                    sys.add_block(fi, fi, &hff);
                    sys.add_grad(fi, &gf);
                }

                if edge.to > 0 {
                    let ti = edge.to - 1;
                    let mut htt = [[0.0; 6]; 6];
                    let mut gt = [0.0; 6];
                    for r in 0..6 {
                        let mut gsum = 0.0;
                        for k in 0..6 {
                            gsum += ht[k][r] * we[k];
                        }
                        gt[r] = gsum;
                        for c in r..6 {
                            let mut sum = 0.0;
                            for k in 0..6 {
                                sum += ht[k][r] * w_diag[k] * ht[k][c];
                            }
                            htt[r][c] = sum;
                            htt[c][r] = sum;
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
                                    sum += hf[k][r] * w_diag[k] * ht[k][c];
                                }
                                hft[r][c] = sum;
                            }
                        }
                        sys.add_block(fi, ti, &hft);
                    }
                }
            }

            if sys.grad_inf_norm() <= 1e-10 {
                break;
            }
            let prev_cost = current_cost;
            let mut accepted = false;
            let mut max_step_sq = 0.0_f64;
            for _try in 0..24 {
                if let Some(dx) = sys.solve_sparse_cholesky(lambda, &order) {
                    candidate[0] = states[0];
                    let mut step_sq = 0.0;
                    for i in 1..n {
                        let delta = dx[i - 1];
                        let mut d2 = 0.0;
                        for &c in &delta {
                            d2 += c * c;
                        }
                        if d2 > step_sq {
                            step_sq = d2;
                        }
                        let (dr, dt) = se3_exp(&delta);
                        let (cur_r, cur_t) = states[i];
                        let new_r = mat3_mul(&cur_r, &dr);
                        let new_t = add3(cur_t, mat3_vec(&cur_r, dt));
                        candidate[i] = (new_r, new_t);
                    }
                    let new_cost = self.eval_graph_cost(&candidate);
                    if new_cost.is_finite()
                        && (new_cost <= prev_cost + 1e-14 * prev_cost.max(1.0) || step_sq == 0.0)
                    {
                        states.copy_from_slice(&candidate);
                        current_cost = new_cost;
                        max_step_sq = step_sq;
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

            if !accepted {
                if iter_idx == 0 {
                    return Err("online PGO LM failed to accept initial step");
                }
                break;
            }
            let decrease = (prev_cost - current_cost).abs();
            if max_step_sq <= 1e-22
                || decrease <= 1e-12
                || (prev_cost > 0.0 && decrease / prev_cost <= 1e-12)
            {
                break;
            }
        }

        let mut next_poses = Vec::with_capacity(states.len());
        for (r, t) in &states {
            let p = pose_from_rt(r, *t);
            if !is_valid_pose(p) {
                return Err("nonfinite iSAM2 estimate");
            }
            next_poses.push(p);
        }
        self.poses = next_poses;
        Ok(())
    }

    pub fn append(
        &mut self,
        stamp_s: f64,
        odom: LtMapOptPose,
        cloud: &[LtMapOptPoint],
        relocalized: bool,
        recorded: Option<(&LtMapOptOnlineLoopResult, &[usize])>,
    ) -> Result<LtMapOptOnlineLoopResult, &'static str> {
        self.append_anchored(stamp_s, odom, None, cloud, relocalized, recorded)
    }

    /// Appends a keyframe whose raw odometry pose is `odom`, optionally anchoring its
    /// initial map-frame pose at `initial_map_pose` (used after relocalization or
    /// `restore_mapping` so `odom` remains in the raw frontend `odom` frame).
    pub fn append_anchored(
        &mut self,
        stamp_s: f64,
        odom: LtMapOptPose,
        initial_map_pose: Option<LtMapOptPose>,
        cloud: &[LtMapOptPoint],
        relocalized: bool,
        recorded: Option<(&LtMapOptOnlineLoopResult, &[usize])>,
    ) -> Result<LtMapOptOnlineLoopResult, &'static str> {
        if !stamp_s.is_finite()
            || !is_valid_pose(odom)
            || initial_map_pose.is_some_and(|p| !is_valid_pose(p))
            || cloud.is_empty()
            || (!self.frames.is_empty() && stamp_s <= self.frames.last().unwrap().stamp_s)
        {
            return Err("invalid or discontinuous LIO-SAM frame");
        }
        let odom_norm = normalize_pose(odom);
        let initial_map_norm = initial_map_pose.map(normalize_pose);
        let index = self.frames.len();
        if let Some((rec, _)) = recorded {
            if rec.current != index
                || rec.stamp_s != stamp_s
                || (rec.accepted != 0
                    && (rec.previous < 0
                        || (rec.previous as usize) >= index
                        || !is_valid_pose(rec.measurement)))
            {
                return Err("invalid archived loop identity");
            }
            if rec.accepted != 0 {
                for &v in &rec.variance {
                    if !v.is_finite() || v <= 0.0 {
                        return Err("invalid archived loop variance");
                    }
                }
            }
        }

        let prev_poses_len = self.poses.len();
        let prev_edges_len = self.edges.len();
        let prev_frames_len = self.frames.len();
        let prev_records_len = self.records.len();
        let prev_session_id = self.current_session_id;
        let prev_loops = self.loops;

        if index == 0 {
            self.poses.push(initial_map_norm.unwrap_or(odom_norm));
        } else {
            let (delta, init_pose) = if let Some(target_map) = initial_map_norm {
                // Anchor to an explicit map pose across an odom session discontinuity.
                self.current_session_id = self.current_session_id.saturating_add(1);
                (between_poses(self.poses[index - 1], target_map), target_map)
            } else {
                let delta = between_poses(self.frames[index - 1].odom, odom_norm);
                let init_pose = compose_pose(self.poses[index - 1], delta);
                (delta, init_pose)
            };
            if !is_valid_pose(init_pose) {
                self.current_session_id = prev_session_id;
                return Err("nonfinite iSAM2 estimate");
            }
            let mut variance = self.config.odom_variance;
            if relocalized {
                let rv = self.config.rotation_sigma_rad * self.config.rotation_sigma_rad;
                let tv = self.config.translation_sigma_m * self.config.translation_sigma_m;
                variance = [rv, rv, rv, tv, tv, tv];
            }
            let delta_tf = RigidTransform::from_pose(delta);
            let mut inv_var = [0.0; 6];
            for k in 0..6 {
                inv_var[k] = 1.0 / variance[k];
            }
            self.edges.push(GraphEdge {
                from: index - 1,
                to: index,
                rel_r: delta_tf.r,
                rel_t: delta_tf.t,
                inv_var,
                kernel: RobustKernel::L2,
            });
            self.poses.push(init_pose);
        }

        let filtered = voxel_centroid_uncapped(cloud, self.config.voxel_m);
        self.frames.push(StoredFrame {
            stamp_s,
            odom: odom_norm,
            session_id: self.current_session_id,
            filtered,
        });

        let started = Instant::now();
        let outcome = if let Some((rec, tf_slice)) = recorded {
            let mut r = *rec;
            r.target_frame_count = tf_slice.len();
            if r.accepted != 0 {
                let meas_tf = RigidTransform::from_pose(r.measurement);
                let mut inv_var = [0.0; 6];
                for k in 0..6 {
                    inv_var[k] = 1.0 / r.variance[k];
                }
                self.edges.push(GraphEdge {
                    from: index,
                    to: r.previous as usize,
                    rel_r: meas_tf.r,
                    rel_t: meas_tf.t,
                    inv_var,
                    kernel: RobustKernel::Huber(self.config.huber_k),
                });
                self.optimize_graph().map(|()| {
                    self.loops += 1;
                    (r, tf_slice.to_vec())
                })
            } else {
                Ok((r, tf_slice.to_vec()))
            }
        } else {
            self.close_loop().map(|(mut r, tfs)| {
                r.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
                r.target_frame_count = tfs.len();
                (r, tfs)
            })
        };
        let (mut result, target_frames) = match outcome {
            Ok(ok) => ok,
            Err(err) => {
                // Keep graph arrays aligned when optimization fails.
                self.poses.truncate(prev_poses_len);
                self.edges.truncate(prev_edges_len);
                self.frames.truncate(prev_frames_len);
                self.records.truncate(prev_records_len);
                self.current_session_id = prev_session_id;
                self.loops = prev_loops;
                return Err(err);
            }
        };
        result.target_frame_count = target_frames.len();
        self.records.push(StoredRecord { target_frames });
        Ok(result)
    }

    fn submap(&self, indices: &[usize]) -> Vec<LtMapOptPoint> {
        let mut total_pts = 0usize;
        for &i in indices {
            total_pts += self.frames[i].filtered.len();
        }
        let mut accumulated = Vec::with_capacity(total_pts);
        for &i in indices {
            let tf = RigidTransform::from_pose(self.poses[i]);
            for &p in &self.frames[i].filtered {
                accumulated.push(tf.apply_point(p));
            }
        }
        voxel_centroid_uncapped(&accumulated, self.config.voxel_m)
    }

    fn close_loop(&mut self) -> Result<(LtMapOptOnlineLoopResult, Vec<usize>), &'static str> {
        let mut result = LtMapOptOnlineLoopResult::default();
        let current = self.frames.len() - 1;
        let current_stamp = self.frames[current].stamp_s;
        let current_pose = self.poses[current];
        let current_t = [current_pose.x, current_pose.y, current_pose.z];
        result.current = current;
        result.stamp_s = current_stamp;

        let mut anchors: Vec<(f64, usize)> = Vec::new();
        for i in 0..current {
            let p = self.poses[i];
            let dist = norm3([p.x - current_t[0], p.y - current_t[1], p.z - current_t[2]]);
            if dist < self.config.radius_m
                && current_stamp - self.frames[i].stamp_s > self.config.min_time_s
            {
                anchors.push((dist, i));
            }
        }
        anchors.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        if anchors.is_empty() {
            return Ok((result, Vec::new()));
        }

        let source = self.submap(&[current]);
        result.source_points = source.len();
        if source.len() < 300 {
            result.reason_code = LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY;
            return Ok((result, Vec::new()));
        }

        let half_win = self.config.submap_half_window as usize;
        let coarse_indices: Vec<usize> = anchors.iter().map(|&(_, idx)| idx).collect();
        let coarse_target = self.submap(&coarse_indices);
        if coarse_target.is_empty() {
            let first_prev = anchors[0].1;
            result.previous = first_prev as i32;
            let lo = first_prev.saturating_sub(half_win);
            let hi = (first_prev + half_win).min(current - 1);
            let mut tfs = Vec::new();
            for i in lo..=hi {
                if current_stamp - self.frames[i].stamp_s > self.config.min_time_s {
                    tfs.push(i);
                }
            }
            result.target_points = 0;
            result.reason_code = LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY;
            return Ok((result, tfs));
        }

        let coarse_tree = FlatKdTree::build(&coarse_target);
        let max_corr_sq = self.config.correspondence_m * self.config.correspondence_m;
        let sample_count = source.len().min(256);
        let mut hypotheses: Vec<CoarseHypothesis> = Vec::new();
        let mut discarded_score = f64::INFINITY;
        let mut xs: Vec<[f64; 3]> = Vec::with_capacity(sample_count);
        let mut ys: Vec<[f64; 3]> = Vec::with_capacity(sample_count);

        for &(_, previous) in &anchors {
            let lo = previous.saturating_sub(half_win);
            let hi = (previous + half_win).min(current - 1);
            let mut indices = Vec::with_capacity(hi - lo + 1);
            for i in lo..=hi {
                if current_stamp - self.frames[i].stamp_s > self.config.min_time_s {
                    indices.push(i);
                }
            }

            let mut guess_r = mat3_identity();
            let mut guess_t = [
                self.poses[previous].x - current_t[0],
                self.poses[previous].y - current_t[1],
                self.poses[previous].z - current_t[2],
            ];

            // Three bounded rigid SVD steps for coarse candidate retrieval only.
            for _iteration in 0..3 {
                xs.clear();
                ys.clear();
                let mut mx = [0.0; 3];
                let mut my = [0.0; 3];
                for i in 0..sample_count {
                    let pt = source[i * source.len() / sample_count];
                    let x = add3(
                        mat3_vec(&guess_r, [pt.x as f64, pt.y as f64, pt.z as f64]),
                        guess_t,
                    );
                    let Some((nbr_idx, _)) = coarse_tree.nearest_xyz(x, max_corr_sq, true) else {
                        continue;
                    };
                    let tp = coarse_target[nbr_idx];
                    let y = [tp.x as f64, tp.y as f64, tp.z as f64];
                    xs.push(x);
                    ys.push(y);
                    mx = add3(mx, x);
                    my = add3(my, y);
                }
                if xs.len() < 6 {
                    break;
                }
                let inv_n = 1.0 / (xs.len() as f64);
                mx = [mx[0] * inv_n, mx[1] * inv_n, mx[2] * inv_n];
                my = [my[0] * inv_n, my[1] * inv_n, my[2] * inv_n];
                let mut cross = [[0.0; 3]; 3];
                for (x, y) in xs.iter().zip(ys.iter()) {
                    let dx = sub3(*x, mx);
                    let dy = sub3(*y, my);
                    for r in 0..3 {
                        for c in 0..3 {
                            cross[r][c] += dx[r] * dy[c];
                        }
                    }
                }
                let Some((rot, tr)) = kabsch_step(&cross, mx, my, 1e-6) else {
                    break;
                };
                guess_r = mat3_mul(&rot, &guess_r);
                guess_t = add3(mat3_vec(&rot, guess_t), tr);
            }

            let mut coarse_score = 0.0;
            for i in 0..sample_count {
                let pt = source[i * source.len() / sample_count];
                let q = add3(
                    mat3_vec(&guess_r, [pt.x as f64, pt.y as f64, pt.z as f64]),
                    guess_t,
                );
                if let Some((_, d2)) = coarse_tree.nearest_xyz(q, f64::INFINITY, false) {
                    coarse_score += d2;
                }
            }
            coarse_score /= sample_count as f64;

            let guess_pose = pose_from_rt(&guess_r, guess_t);
            let mode = compose_pose(guess_pose, current_pose);
            let hyp = CoarseHypothesis {
                previous,
                indices,
                coarse_score,
                guess_r,
                guess_t,
                mode,
            };

            let mut match_pos = None;
            for (idx, existing) in hypotheses.iter().enumerate() {
                let delta = between_poses(existing.mode, hyp.mode);
                let dt = norm3([delta.x, delta.y, delta.z]);
                let dr = norm3(so3_log(&RigidTransform::from_pose(delta).r));
                if dt < self.config.consistency_m && dr < self.config.consistency_rad {
                    match_pos = Some(idx);
                    break;
                }
            }
            if let Some(idx) = match_pos {
                if hyp.coarse_score < hypotheses[idx].coarse_score {
                    hypotheses[idx] = hyp;
                }
                continue;
            }
            hypotheses.push(hyp);
            if hypotheses.len() > 32 {
                hypotheses.sort_by(|a, b| {
                    a.coarse_score
                        .total_cmp(&b.coarse_score)
                        .then_with(|| a.previous.cmp(&b.previous))
                });
                if let Some(dropped) = hypotheses.pop() {
                    discarded_score = discarded_score.min(dropped.coarse_score);
                }
            }
        }

        result.candidate_count = hypotheses.len();
        if hypotheses.is_empty() {
            result.reason_code = LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY;
            return Ok((result, Vec::new()));
        }
        hypotheses.sort_by(|a, b| {
            a.coarse_score
                .total_cmp(&b.coarse_score)
                .then_with(|| a.previous.cmp(&b.previous))
        });

        let indistinguishable = self.config.translation_sigma_m * self.config.translation_sigma_m;
        if discarded_score <= hypotheses[0].coarse_score + indistinguishable
            || (hypotheses.len() > 2
                && hypotheses[2].coarse_score <= hypotheses[0].coarse_score + indistinguishable)
        {
            result.reason_code = LT_MAP_OPT_ONLINE_REASON_CANDIDATE_BUDGET_PENDING;
            return Ok((result, Vec::new()));
        }

        let verify_count = hypotheses.len().min(2);
        let mut matches: Vec<(LtMapOptOnlineLoopResult, Vec<usize>)> = Vec::new();
        let mut fallback_tfs: Vec<usize> = Vec::new();
        for hyp in &hypotheses[..verify_count] {
            let (cand, cand_tfs) = self.verify_hypothesis(current, &source, hyp);
            if cand.reason_code == LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY {
                matches.push((cand, cand_tfs));
            } else if matches.is_empty() {
                result = cand;
                fallback_tfs = cand_tfs;
            }
        }
        if matches.is_empty() {
            result.candidate_count = hypotheses.len();
            result.verified_candidates = verify_count;
            return Ok((result, fallback_tfs));
        }
        matches.sort_by(|a, b| a.0.fitness.total_cmp(&b.0.fitness));
        let (mut best, best_tfs) = matches.remove(0);
        best.candidate_count = hypotheses.len();
        best.verified_candidates = verify_count;

        let best_pose = compose_pose(
            self.poses[best.previous as usize],
            inverse_pose(best.measurement),
        );
        for (other, _) in &matches {
            if other.fitness > best.fitness + indistinguishable {
                continue;
            }
            let other_pose = compose_pose(
                self.poses[other.previous as usize],
                inverse_pose(other.measurement),
            );
            let diff = between_poses(best_pose, other_pose);
            let dt = norm3([diff.x, diff.y, diff.z]);
            let dr = norm3(so3_log(&RigidTransform::from_pose(diff).r));
            if dt > self.config.consistency_m || dr > self.config.consistency_rad {
                best.reason_code = LT_MAP_OPT_ONLINE_REASON_AMBIGUOUS_PLACE;
                return Ok((best, best_tfs));
            }
        }

        // 4-pose SE(3) cycle consistency check using raw odometry only.
        best.reason_code = LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_PENDING;
        let mut confirmed = false;
        let prev_idx = best.previous as usize;
        let cur_session = self.frames[current].session_id;
        let prev_session = self.frames[prev_idx].session_id;
        for earlier in &self.pending {
            if earlier.current == prev_idx
                || self.frames[earlier.current].session_id != cur_session
                || self.frames[earlier.previous].session_id != prev_session
            {
                continue;
            }
            let source_delta = between_poses(self.frames[earlier.current].odom, self.frames[current].odom);
            let target_delta = between_poses(self.frames[earlier.previous].odom, self.frames[prev_idx].odom);
            if norm3([source_delta.x, source_delta.y, source_delta.z]) < self.config.confirm_distance_m
                || norm3([target_delta.x, target_delta.y, target_delta.z]) < self.config.confirm_distance_m
            {
                continue;
            }
            let predicted = compose_pose(
                compose_pose(inverse_pose(source_delta), earlier.measurement),
                target_delta,
            );
            let cycle = between_poses(predicted, best.measurement);
            let trans = norm3([cycle.x, cycle.y, cycle.z]);
            let rot = norm3(so3_log(&RigidTransform::from_pose(cycle).r));
            best.reason_code = LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT;
            best.consistency_translation_m = trans;
            best.consistency_rotation_rad = rot;
            if trans <= self.config.consistency_m && rot <= self.config.consistency_rad {
                best.support_current = earlier.current as i32;
                best.support_previous = earlier.previous as i32;
                confirmed = true;
                break;
            }
        }

        // Retain spatially independent pending representatives (max 32).
        let cur_odom_t = [
            self.frames[current].odom.x,
            self.frames[current].odom.y,
            self.frames[current].odom.z,
        ];
        let prev_odom_t = [
            self.frames[prev_idx].odom.x,
            self.frames[prev_idx].odom.y,
            self.frames[prev_idx].odom.z,
        ];
        let mut represented = false;
        for earlier in &self.pending {
            if self.frames[earlier.current].session_id != cur_session
                || self.frames[earlier.previous].session_id != prev_session
            {
                continue;
            }
            let ec = &self.frames[earlier.current].odom;
            let ep = &self.frames[earlier.previous].odom;
            if norm3([ec.x - cur_odom_t[0], ec.y - cur_odom_t[1], ec.z - cur_odom_t[2]])
                < self.config.confirm_distance_m
                && norm3([ep.x - prev_odom_t[0], ep.y - prev_odom_t[1], ep.z - prev_odom_t[2]])
                    < self.config.confirm_distance_m
            {
                represented = true;
                break;
            }
        }
        if !represented {
            if self.pending.len() == 32 {
                self.pending.remove(0);
            }
            self.pending.push(PendingObservation {
                current,
                previous: prev_idx,
                measurement: best.measurement,
            });
        }

        if !confirmed {
            return Ok((best, best_tfs));
        }

        let meas_tf = RigidTransform::from_pose(best.measurement);
        let mut inv_var = [0.0; 6];
        for k in 0..6 {
            inv_var[k] = 1.0 / best.variance[k];
        }
        self.edges.push(GraphEdge {
            from: current,
            to: prev_idx,
            rel_r: meas_tf.r,
            rel_t: meas_tf.t,
            inv_var,
            kernel: RobustKernel::Huber(self.config.huber_k),
        });
        if self.optimize_graph().is_err() {
            self.edges.pop();
            return Ok((best, best_tfs));
        }
        self.loops += 1;
        best.accepted = 1;
        best.reason_code = LT_MAP_OPT_ONLINE_REASON_ACCEPTED;
        Ok((best, best_tfs))
    }

    fn verify_hypothesis(
        &self,
        current: usize,
        source: &[LtMapOptPoint],
        hypothesis: &CoarseHypothesis,
    ) -> (LtMapOptOnlineLoopResult, Vec<usize>) {
        let mut res = LtMapOptOnlineLoopResult::default();
        res.current = current;
        res.stamp_s = self.frames[current].stamp_s;
        res.previous = hypothesis.previous as i32;
        let tfs = hypothesis.indices.clone();
        let target = self.submap(&hypothesis.indices);
        res.source_points = source.len();
        res.target_points = target.len();
        res.reason_code = LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY;
        if source.len() < 300 || target.len() < 1000 {
            return (res, tfs);
        }

        let fine_tree = FlatKdTree::build(&target);
        let max_corr_sq = self.config.correspondence_m * self.config.correspondence_m;
        let (converged, icp_r, icp_t) = run_point_to_point_svd_icp(
            source,
            &target,
            &fine_tree,
            hypothesis.guess_r,
            hypothesis.guess_t,
            max_corr_sq,
            100,
        );

        let all_finite = icp_r
            .iter()
            .all(|row| row.iter().all(|v| v.is_finite()))
            && icp_t.iter().all(|v| v.is_finite());

        // Single pass computes unbounded PCL fitness score + inlier overlap & RMSE.
        let inlier_sq = self.config.inlier_distance_m * self.config.inlier_distance_m;
        let mut total_d2 = 0.0_f64;
        let mut total_hits = 0usize;
        let mut inliers = 0usize;
        let mut inlier_d2_sum = 0.0_f64;
        if all_finite {
            for &p in source {
                let q = add3(
                    mat3_vec(&icp_r, [p.x as f64, p.y as f64, p.z as f64]),
                    icp_t,
                );
                if let Some((_, d2)) = fine_tree.nearest_xyz(q, f64::INFINITY, false) {
                    total_d2 += d2;
                    total_hits += 1;
                    if d2 <= inlier_sq {
                        inliers += 1;
                        inlier_d2_sum += d2;
                    }
                }
            }
        }
        res.fitness = if total_hits > 0 {
            total_d2 / (total_hits as f64)
        } else {
            f64::MAX
        };

        res.reason_code = LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED;
        if !converged {
            return (res, tfs);
        }
        res.reason_code = LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM;
        if !all_finite {
            return (res, tfs);
        }
        res.reason_code = LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED;
        if !res.fitness.is_finite() || res.fitness > self.config.max_fitness {
            return (res, tfs);
        }

        res.overlap = (inliers as f64) / (source.len() as f64);
        res.inlier_rmse_m = if inliers > 0 {
            (inlier_d2_sum / (inliers as f64)).sqrt()
        } else {
            -1.0
        };
        res.reason_code = LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED;
        if res.overlap < self.config.min_overlap {
            return (res, tfs);
        }

        let icp_pose = pose_from_rt(&icp_r, icp_t);
        let cur_pose = self.poses[current];
        let corrected = compose_pose(icp_pose, cur_pose);
        res.correction_translation_m = norm3([
            corrected.x - cur_pose.x,
            corrected.y - cur_pose.y,
            corrected.z - cur_pose.z,
        ]);
        res.correction_rotation_rad = norm3(so3_log(&icp_r));

        let rot_var = self.config.rotation_sigma_rad * self.config.rotation_sigma_rad;
        let trans_var = (self.config.translation_sigma_m * self.config.translation_sigma_m)
            .max(res.inlier_rmse_m * res.inlier_rmse_m);
        res.variance = [rot_var, rot_var, rot_var, trans_var, trans_var, trans_var];
        res.measurement = between_poses(corrected, self.poses[hypothesis.previous]);
        res.reason_code = LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY;
        (res, tfs)
    }
}

/// Point-to-point Kabsch-SVD ICP matching `pcl::IterativeClosestPoint` (0 RANSAC iters,
/// `transformation_epsilon = 1e-6`, `euclidean_fitness_epsilon = 1e-6`).
fn run_point_to_point_svd_icp(
    source: &[LtMapOptPoint],
    target: &[LtMapOptPoint],
    target_tree: &FlatKdTree,
    init_r: Mat3,
    init_t: [f64; 3],
    max_corr_sq: f64,
    max_iterations: usize,
) -> (bool, Mat3, [f64; 3]) {
    let mut cur_r = init_r;
    let mut cur_t = init_t;
    let mut prev_mse = f64::INFINITY;
    let mut matched_xs: Vec<[f64; 3]> = Vec::with_capacity(source.len());
    let mut matched_ys: Vec<[f64; 3]> = Vec::with_capacity(source.len());
    let mut any_valid_step = false;

    for iter in 0..max_iterations {
        matched_xs.clear();
        matched_ys.clear();
        let mut mx = [0.0; 3];
        let mut my = [0.0; 3];
        let mut d2_sum = 0.0;

        for &p in source {
            let x = add3(
                mat3_vec(&cur_r, [p.x as f64, p.y as f64, p.z as f64]),
                cur_t,
            );
            let Some((nbr_idx, d2)) = target_tree.nearest_xyz(x, max_corr_sq, true) else {
                continue;
            };
            let tp = target[nbr_idx];
            let y = [tp.x as f64, tp.y as f64, tp.z as f64];
            matched_xs.push(x);
            matched_ys.push(y);
            mx = add3(mx, x);
            my = add3(my, y);
            d2_sum += d2;
        }

        if matched_xs.len() < 3 {
            return (false, cur_r, cur_t);
        }

        let inv_n = 1.0 / (matched_xs.len() as f64);
        mx = [mx[0] * inv_n, mx[1] * inv_n, mx[2] * inv_n];
        my = [my[0] * inv_n, my[1] * inv_n, my[2] * inv_n];
        let mut cross = [[0.0; 3]; 3];
        for (x, y) in matched_xs.iter().zip(matched_ys.iter()) {
            let dx = sub3(*x, mx);
            let dy = sub3(*y, my);
            for r in 0..3 {
                for c in 0..3 {
                    cross[r][c] += dx[r] * dy[c];
                }
            }
        }

        let Some((dr, dt)) = kabsch_step(&cross, mx, my, 1e-10) else {
            return (any_valid_step, cur_r, cur_t);
        };
        any_valid_step = true;
        cur_r = mat3_mul(&dr, &cur_r);
        cur_t = add3(mat3_vec(&dr, cur_t), dt);

        let dt_sq = dot3(dt, dt);
        let cos_angle = 0.5 * (dr[0][0] + dr[1][1] + dr[2][2] - 1.0);
        let cur_mse = d2_sum * inv_n;
        // Tighter than PCL's 1e-6 translation-squared threshold (1e-8 -> 0.1 mm)
        // for higher accuracy while staying well inside the 100-iteration budget.
        if dt_sq <= 1e-8 && (1.0 - cos_angle) <= 1e-8 {
            return (true, cur_r, cur_t);
        }
        if iter >= 2 && (prev_mse - cur_mse).abs() <= 1e-7 {
            return (true, cur_r, cur_t);
        }
        prev_mse = cur_mse;
    }
    (any_valid_step, cur_r, cur_t)
}

// ============================================================================
// Adaptive Resolution-Doubling Voxel Preview Grid (`worker.cpp::addPreviewPoint`)
// ============================================================================

pub struct OnlinePreviewGrid {
    resolution_m: f64,
    max_points: usize,
    cells: FastHashMap<(i64, i64, i64), CellAccum>,
}

impl OnlinePreviewGrid {
    pub fn new(initial_voxel_m: f64, max_points: usize) -> Result<Self, &'static str> {
        if !initial_voxel_m.is_finite() || initial_voxel_m <= 0.0 || max_points == 0 {
            return Err("invalid preview voxel grid limits");
        }
        Ok(Self {
            resolution_m: initial_voxel_m,
            max_points,
            cells: fast_map_with_capacity(256),
        })
    }

    pub fn reset(&mut self, initial_voxel_m: f64, max_points: usize) -> Result<(), &'static str> {
        if !initial_voxel_m.is_finite() || initial_voxel_m <= 0.0 || max_points == 0 {
            return Err("invalid preview voxel grid limits");
        }
        self.resolution_m = initial_voxel_m;
        self.max_points = max_points;
        self.cells.clear();
        Ok(())
    }

    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    pub fn resolution_m(&self) -> f64 {
        self.resolution_m
    }

    /// Transform body-local points by `pose` and insert into the adaptive voxel grid,
    /// doubling `resolution_m` whenever the cell count exceeds `max_points`.
    pub fn add_transformed_points(&mut self, body_points: &[LtMapOptPoint], pose: LtMapOptPose) {
        let tf = RigidTransform::from_pose(pose);
        for &p in body_points {
            if !p.is_finite() {
                continue;
            }
            let w = tf.apply(p.x as f64, p.y as f64, p.z as f64);
            if !w[0].is_finite() || !w[1].is_finite() || !w[2].is_finite() {
                continue;
            }
            let key = voxel_key_i64(w[0], w[1], w[2], self.resolution_m);
            let cell = self.cells.entry(key).or_default();
            cell.x += w[0];
            cell.y += w[1];
            cell.z += w[2];
            cell.intensity += p.intensity as f64;
            cell.count += 1;

            while self.cells.len() > self.max_points {
                self.resolution_m *= 2.0;
                let mut reduced: FastHashMap<(i64, i64, i64), CellAccum> =
                    fast_map_with_capacity(self.cells.len());
                for (_, old) in self.cells.drain() {
                    let inv = 1.0 / (old.count as f64);
                    let rkey =
                        voxel_key_i64(old.x * inv, old.y * inv, old.z * inv, self.resolution_m);
                    let dst = reduced.entry(rkey).or_default();
                    dst.x += old.x;
                    dst.y += old.y;
                    dst.z += old.z;
                    dst.intensity += old.intensity;
                    dst.count += old.count;
                }
                self.cells = reduced;
            }
        }
    }

    /// Copy voxel centroids directly into `out` without O(N log N) sorting on every preview publish.
    pub fn copy_points_into(&self, out: &mut [LtMapOptPoint]) -> Result<usize, &'static str> {
        if out.len() < self.cells.len() {
            return Err("preview output buffer capacity insufficient");
        }
        for (dst, cell) in out.iter_mut().zip(self.cells.values()) {
            let scale = 1.0 / (cell.count as f64);
            *dst = LtMapOptPoint {
                x: (cell.x * scale) as f32,
                y: (cell.y * scale) as f32,
                z: (cell.z * scale) as f32,
                intensity: (cell.intensity * scale) as f32,
            };
        }
        Ok(self.cells.len())
    }
}
