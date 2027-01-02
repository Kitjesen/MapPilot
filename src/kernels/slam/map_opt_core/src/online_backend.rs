//! Online incremental LIO-SAM loop-closure backend and adaptive voxel preview
//! accumulator (`lingtu_map_opt_core` ABI v2).
//!
//! Pure safe Rust (`0 unsafe`, `std` only), replacing `gtsam::ISAM2` and PCL ICP
//! in `src/localization/online_mapping/{backend.cpp,worker.cpp}`:
//! - Incremental 4-DoF gravity-locked pose graph (`solve_gravity_pgo`) locking
//!   roll/pitch to IMU gravity and optimizing `[yaw, x, y, z]` with exact gauge
//!   anchoring on node 0, diagonal Gaussian odometry factors, and Huber-robust loop factors
//! - Uncapped deterministic voxel centroid submap downsampling
//! - Descriptor-initialized 3-step rigid SVD coarse candidate retrieval with
//!   floor `|dz|` gating, loop cooldown, and SE(3) mode deduplication
//! - Point-to-point SVD ICP fine registration + truncated inlier RMSE + overlap,
//!   correction, roll/pitch tilt, and point-to-plane observability verification
//! - Competing-place ambiguity gate & raw-odometry SE(3) cycle consistency
//! - Adaptive resolution-doubling voxel preview grid (`addPreviewPoint`)

use std::time::Instant;

use crate::btc::{extract_btc_frame, BtcIndex};
use crate::georef::GnssKeyframePrior;
use crate::gnss_adaptive::{adapt_gnss_priors_by_lio_consistency, GnssAdaptiveConfig};
use crate::lidar_ba::{run_sliding_window_ba, OnlineWindowBaConfig};
use crate::loop_icp::{
    descriptor_yaw_hypotheses, evaluate_p2plane_observability, make_descriptor, Descriptor,
    FlatKdTree, LtMapOptLoopOptions,
};
use crate::pgo::{
    solve_6dof_gravity_pgo_with_priors, solve_gravity_pgo_with_priors, LtMapOptEdge,
    LtMapOptGnssPrior, LtMapOptGravityPrior, LtMapOptPgoConfig, RobustKernel,
    LT_MAP_OPT_KERNEL_CAUCHY, LT_MAP_OPT_KERNEL_HUBER, LT_MAP_OPT_KERNEL_L2, LT_MAP_OPT_PGO_OK,
    LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
};
use crate::place_rec::{PcmCandidate, PcmVerifier, ScanContext};
use crate::se3::{
    add3, between_poses, compose_pose, cross3, dot3, fast_map_with_capacity, inverse_pose,
    is_valid_pose, mat3_identity, mat3_mul, mat3_transpose, mat3_vec, norm3, normalize_pose,
    pose_from_rt, pose_rpy, pose_translation_distance, rot_from_pose, rot_z, se3_log, so3_log,
    sub3, FastHashMap, LtMapOptPoint, LtMapOptPose, Mat3, RigidTransform,
};
use crate::vgicp::{register_vgicp, VgicpConfig};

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
            min_overlap: 0.45,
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

const LOOP_COOLDOWN_TRAVEL_M: f64 = 5.0;
const LOOP_COOLDOWN_TIME_S: f64 = 5.0;
const MAX_CANDIDATE_Z_M: f64 = 2.0;
const MAX_LOOP_TILT_RAD: f64 = 5.0 * std::f64::consts::PI / 180.0;
// Same-session LIO yaw drift stays well below 30 deg; gating yaw and arc-proportional XY
// stops 90 deg T-junction and 180 deg symmetric corridor aliasing while keeping full
// 360 deg yaw search for cross-session relocalization.
const MAX_SAME_SESSION_YAW_RAD: f64 = 30.0 * std::f64::consts::PI / 180.0;
const SAME_SESSION_YAW_SEED_MARGIN_RAD: f64 = 0.15;
const SAME_SESSION_XY_BASE_M: f64 = 1.0;
const SAME_SESSION_XY_DRIFT_RATIO: f64 = 0.025;
const MAX_SAME_SESSION_XY_M: f64 = 4.0;
const MAX_GLOBAL_SAME_SESSION_XY_M: f64 = 12.0;
const GLOBAL_SC_MIN_RING_SIM: f64 = 0.72;
const GLOBAL_SC_MIN_SIM: f64 = 0.65;
const GLOBAL_SC_MIN_YAW_MARGIN: f64 = 0.03;
const GLOBAL_SC_MAX_Z_M: f64 = 3.0;
const ONLINE_GNSS_OPT_MIN_PRIORS: usize = 3;
const ONLINE_GNSS_OPT_TRAVEL_M: f64 = 10.0;
const ONLINE_GNSS_CAUCHY_DELTA: f64 = 2.5;
const MIN_PLANAR_INLIERS: usize = 30;
const MIN_P2PLANE_EIGENVALUE: f64 = 0.01;
const MAX_P2PLANE_CONDITION: f64 = 100.0;
// Fast pre-screen gates before building a full submap and running fine ICP.
const MIN_DESCRIPTOR_SIMILARITY: f64 = 0.45;
const REJECT_CLUSTER_HALF_WINDOW: usize = 3;
const REJECT_COOLDOWN_FRAMES: usize = 3;
const REJECT_COOLDOWN_TRAVEL_M: f64 = 2.0;
const MAX_COARSE_CANDIDATES: usize = 4;

/// Compact 6-byte body-frame point quantized at 2.5 mm (`±81.9 m` range).
/// Cuts online backend keyframe cloud RAM by 62.5% vs 16-byte `LtMapOptPoint`
/// while staying ~8x below Livox Mid-360 / Hesai range noise.
pub const ONLINE_BODY_QUANT_STEP_M: f32 = 0.0025;
const BODY_QUANT_STEP_M: f32 = ONLINE_BODY_QUANT_STEP_M;
const BODY_QUANT_INV_STEP: f32 = 1.0 / BODY_QUANT_STEP_M;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct QuantizedBodyPoint {
    x: i16,
    y: i16,
    z: i16,
}

impl QuantizedBodyPoint {
    #[inline]
    fn from_point(p: LtMapOptPoint) -> Self {
        #[inline]
        fn q(v: f32) -> i16 {
            (v * BODY_QUANT_INV_STEP)
                .round()
                .clamp(i16::MIN as f32, i16::MAX as f32) as i16
        }
        Self {
            x: q(p.x),
            y: q(p.y),
            z: q(p.z),
        }
    }

    #[inline]
    fn to_point(self) -> LtMapOptPoint {
        LtMapOptPoint {
            x: self.x as f32 * BODY_QUANT_STEP_M,
            y: self.y as f32 * BODY_QUANT_STEP_M,
            z: self.z as f32 * BODY_QUANT_STEP_M,
            intensity: 0.0,
        }
    }
}

struct StoredFrame {
    stamp_s: f64,
    odom: LtMapOptPose,
    gravity_ref: LtMapOptPose,
    session_id: u32,
    travel_m: f64,
    filtered: Vec<QuantizedBodyPoint>,
    /// 45 m 2D max-height ScanContext in gravity-leveled body frame (PGO-invariant).
    scan_context: ScanContext,
    // Cached cylindrical descriptor over `[lo, hi]` around this anchor; invalidated on PGO.
    cached_desc: Option<(usize, usize, Descriptor)>,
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

struct RejectedCluster {
    anchor: usize,
    frame: usize,
    travel_m: f64,
}

struct ScreenedAnchor {
    dist: f64,
    previous: usize,
    desc_sim: f64,
    yaw_seeds: Vec<f64>,
}

struct CoarseHypothesis {
    previous: usize,
    indices: Vec<usize>,
    coarse_score: f64,
    desc_sim: f64,
    dist: f64,
    guess_r: Mat3,
    guess_t: [f64; 3],
    mode: LtMapOptPose,
}

pub struct OnlineBackend {
    config: LtMapOptOnlineConfig,
    frames: Vec<StoredFrame>,
    poses: Vec<LtMapOptPose>,
    edges: Vec<GraphEdge>,
    gnss_priors: Vec<LtMapOptGnssPrior>,
    gnss_priors_since_opt: usize,
    last_gnss_opt_travel_m: f64,
    records: Vec<StoredRecord>,
    btc_index: BtcIndex,
    pcm: PcmVerifier,
    rejected_clusters: Vec<RejectedCluster>,
    loops: usize,
    current_session_id: u32,
    cumulative_travel_m: f64,
    last_loop_stamp_s: Option<f64>,
    last_loop_travel_m: Option<f64>,
    window_ba_cfg: OnlineWindowBaConfig,
    window_ba_enabled: bool,
    window_ba_runs: usize,
    last_window_ba_frame: usize,
}

impl OnlineBackend {
    pub fn new(config: LtMapOptOnlineConfig) -> Result<Self, &'static str> {
        validate_online_config(&config)?;
        Ok(Self {
            config,
            frames: Vec::new(),
            poses: Vec::new(),
            edges: Vec::new(),
            gnss_priors: Vec::new(),
            gnss_priors_since_opt: 0,
            last_gnss_opt_travel_m: 0.0,
            records: Vec::new(),
            btc_index: BtcIndex::new(),
            pcm: PcmVerifier::new(),
            rejected_clusters: Vec::new(),
            loops: 0,
            current_session_id: 0,
            cumulative_travel_m: 0.0,
            last_loop_stamp_s: None,
            last_loop_travel_m: None,
            window_ba_cfg: OnlineWindowBaConfig::default(),
            window_ba_enabled: true,
            window_ba_runs: 0,
            last_window_ba_frame: 0,
        })
    }

    pub fn reset(&mut self) {
        self.frames.clear();
        self.poses.clear();
        self.edges.clear();
        self.gnss_priors.clear();
        self.gnss_priors_since_opt = 0;
        self.last_gnss_opt_travel_m = 0.0;
        self.records.clear();
        self.btc_index.clear();
        self.pcm.clear();
        self.rejected_clusters.clear();
        self.loops = 0;
        self.current_session_id = 0;
        self.cumulative_travel_m = 0.0;
        self.last_loop_stamp_s = None;
        self.last_loop_travel_m = None;
        self.window_ba_runs = 0;
        self.last_window_ba_frame = 0;
    }

    pub fn set_local_window_ba_enabled(&mut self, enabled: bool) {
        self.window_ba_enabled = enabled;
    }

    pub fn local_window_ba_runs(&self) -> usize {
        self.window_ba_runs
    }

    pub fn btc_index(&self) -> &BtcIndex {
        &self.btc_index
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

    pub fn gnss_prior_count(&self) -> usize {
        self.gnss_priors.len()
    }

    /// Attaches a verified Cauchy-robust unary RTK/GNSS prior (in `map` frame) to keyframe
    /// `node_index`. Periodically triggers online PGO so long outdoor open-loop runs stay
    /// drift-bounded without fighting `online_loop` over `map_odom_tf` ownership.
    /// Returns `true` if a pose-graph optimization was executed.
    pub fn attach_gnss_prior(
        &mut self,
        node_index: usize,
        map_pos: [f64; 3],
        pos_std_xy_m: f64,
        pos_std_z_m: f64,
        map_yaw: Option<(f64, f64)>,
    ) -> bool {
        if node_index >= self.poses.len()
            || !map_pos.iter().all(|v| v.is_finite())
            || !pos_std_xy_m.is_finite()
            || !pos_std_z_m.is_finite()
            || pos_std_xy_m <= 0.0
            || pos_std_z_m <= 0.0
        {
            return false;
        }
        let sxy = pos_std_xy_m.clamp(0.02, 5.0);
        let sz = pos_std_z_m.clamp(0.04, 10.0);
        let (yaw_rad, yaw_info) = match map_yaw {
            Some((y, y_std)) if y.is_finite() && y_std.is_finite() && y_std > 0.0 => {
                let ys = y_std.clamp(0.01, 1.0);
                (y, 1.0 / (ys * ys))
            }
            _ => (0.0, 0.0),
        };
        let prior = LtMapOptGnssPrior {
            node_index,
            position_xyz: map_pos,
            position_info: [1.0 / (sxy * sxy), 1.0 / (sxy * sxy), 1.0 / (sz * sz)],
            yaw_rad,
            yaw_info,
            robust_kernel: LT_MAP_OPT_KERNEL_CAUCHY,
            _pad: 0,
            robust_delta: ONLINE_GNSS_CAUCHY_DELTA,
        };
        self.gnss_priors.push(prior);
        self.gnss_priors_since_opt += 1;

        let due = self.gnss_priors.len() >= ONLINE_GNSS_OPT_MIN_PRIORS
            && (self.gnss_priors_since_opt >= ONLINE_GNSS_OPT_MIN_PRIORS
                || self.cumulative_travel_m - self.last_gnss_opt_travel_m
                    >= ONLINE_GNSS_OPT_TRAVEL_M);
        if !due {
            return false;
        }
        let saved_poses = self.poses.clone();
        if self.optimize_graph().is_ok() {
            self.gnss_priors_since_opt = 0;
            self.last_gnss_opt_travel_m = self.cumulative_travel_m;
            true
        } else {
            self.poses = saved_poses;
            false
        }
    }

    pub fn copy_frame_filtered(&self, index: usize, out: &mut Vec<LtMapOptPoint>) -> bool {
        let Some(frame) = self.frames.get(index) else {
            return false;
        };
        out.clear();
        out.reserve(frame.filtered.len());
        for &qp in &frame.filtered {
            out.push(qp.to_point());
        }
        !out.is_empty()
    }

    pub fn copy_frame_quantized_xyz(&self, index: usize, out: &mut Vec<[i16; 3]>) -> bool {
        let Some(frame) = self.frames.get(index) else {
            return false;
        };
        out.clear();
        out.reserve(frame.filtered.len());
        for &qp in &frame.filtered {
            out.push([qp.x, qp.y, qp.z]);
        }
        !out.is_empty()
    }

    pub fn record_target_frames(&self, record_index: usize) -> Option<&[usize]> {
        self.records
            .get(record_index)
            .map(|r| r.target_frames.as_slice())
    }

    pub fn filtered_point_bytes(&self) -> usize {
        self.frames
            .iter()
            .map(|f| f.filtered.capacity() * std::mem::size_of::<QuantizedBodyPoint>())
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

    /// Solve the 4-DoF gravity-locked pose graph (`[yaw, x, y, z]`) holding node 0 fixed
    /// and locking every node's roll/pitch to its IMU gravity reference so Z drift is
    /// absorbed cleanly along Z rather than pitching/rolling the building floor.
    fn optimize_graph(&mut self) -> Result<(), &'static str> {
        let n = self.poses.len();
        if n <= 1 || self.edges.is_empty() {
            return Ok(());
        }
        let mut pgo_edges = Vec::with_capacity(self.edges.len());
        for edge in &self.edges {
            let mut info_upper = [0.0; 21];
            for (slot, &inv_v) in [0usize, 6, 11, 15, 18, 20].iter().zip(edge.inv_var.iter()) {
                info_upper[*slot] = inv_v;
            }
            let (robust_kernel, robust_delta) = match edge.kernel {
                RobustKernel::L2 => (LT_MAP_OPT_KERNEL_L2, 0.0),
                RobustKernel::Huber(k) => (LT_MAP_OPT_KERNEL_HUBER, k),
                RobustKernel::Cauchy(k) => (LT_MAP_OPT_KERNEL_CAUCHY, k),
            };
            pgo_edges.push(LtMapOptEdge {
                from_index: edge.from,
                to_index: edge.to,
                pose_from_to: pose_from_rt(&edge.rel_r, edge.rel_t),
                information_upper: info_upper,
                robust_kernel,
                _pad: 0,
                robust_delta,
            });
        }
        let gravity_ref: Vec<LtMapOptPose> = self.frames.iter().map(|f| f.gravity_ref).collect();
        let cfg = LtMapOptPgoConfig {
            max_iterations: 25,
            relative_error_tol: 1e-6,
            absolute_error_tol: 1e-6,
            // Loop edges are already gated <= 5 deg roll/pitch tilt; allow modest margin for
            // archived records while still catching flipped/corrupt gravity frames.
            max_gravity_error_rad: 10.0_f64.to_radians(),
            lambda_initial: 1e-5,
            lambda_factor: 10.0,
            robust_delta: 0.0,
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            linear_solver: LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
            pcg_max_iterations: 200,
            _pad: 0,
            pcg_tolerance: 1e-10,
        };
        // Decoupled online GNSS-LIO multipath consistency adaptation (DLIG-SLAM / canopy
        // burst defense): evaluates accumulated RTK priors against clean continuous raw odom
        // without irreversibly mutating `self.gnss_priors`.
        let mut adapted_3d_gnss: Option<Vec<LtMapOptGnssPrior>> = None;
        let effective_gnss: Vec<LtMapOptGnssPrior> =
            if self.gnss_priors.len() >= 12 && self.current_session_id == 0 {
                let raw_odom: Vec<LtMapOptPose> = self.frames.iter().map(|f| f.odom).collect();
                let enu_view: Vec<GnssKeyframePrior> = self
                    .gnss_priors
                    .iter()
                    .map(|p| GnssKeyframePrior {
                        node_index: p.node_index,
                        enu_xyz: p.position_xyz,
                        pos_info: p.position_info,
                        has_yaw: p.yaw_info > 0.0,
                        yaw_enu_rad: p.yaw_rad,
                        yaw_info: p.yaw_info,
                        fix_type: 4,
                    })
                    .collect();
                let (adapted, _) = adapt_gnss_priors_by_lio_consistency(
                    &raw_odom,
                    &enu_view,
                    &GnssAdaptiveConfig::default(),
                );
                let full_3d: Vec<LtMapOptGnssPrior> = self
                    .gnss_priors
                    .iter()
                    .zip(adapted.iter())
                    .map(|(orig, ad)| LtMapOptGnssPrior {
                        position_info: ad.pos_info,
                        ..*orig
                    })
                    .collect();
                adapted_3d_gnss = Some(full_3d);
                // 4-DoF fallback keeps Z un-inflated under Cauchy so uncalibrated startup tilt
                // cannot plunge if 6-DoF gravity leveling is not yet observable.
                self.gnss_priors
                    .iter()
                    .zip(adapted.iter())
                    .map(|(orig, ad)| LtMapOptGnssPrior {
                        position_info: [ad.pos_info[0], ad.pos_info[1], orig.position_info[2]],
                        ..*orig
                    })
                    .collect()
            } else {
                self.gnss_priors.clone()
            };

        // Causal online 6-DoF gravity-calibrated PGO: once >= 8 clean open-sky RTK priors span
        // >= 15 m horizontally, level out initial IMU roll/pitch tilt online using the same
        // 2-pass Huber -> yaw-invariant median tilt calibration -> intensive Cauchy pipeline
        // proven offline (leaving GPS-denied indoor halls leveled to true vertical in real time).
        // Always pass immutable raw `f.odom` (single consistent IMU gravity frame for session 0),
        // never `f.gravity_ref` which inherits post-leveling `init_pose` on newer frames.
        if let Some(full_3d_gnss) = adapted_3d_gnss.as_ref() {
            if online_gnss_supports_6dof_leveling(&self.poses, full_3d_gnss) {
                let raw_odom_ref: Vec<LtMapOptPose> = self.frames.iter().map(|f| f.odom).collect();
                if let Some(leveled) = solve_online_6dof_gravity_pgo(
                    &self.poses,
                    &raw_odom_ref,
                    &pgo_edges,
                    full_3d_gnss,
                    &cfg,
                    self.config.huber_k,
                ) {
                    self.poses = leveled;
                    for frame in &mut self.frames {
                        frame.cached_desc = None;
                    }
                    self.rejected_clusters.clear();
                    return Ok(());
                }
            }
        }

        // Two-stage GNC: convex Huber warm-start pulls true meter-scale drift into the inlier
        // basin before redescending Cauchy polishes inliers and zeros conflicting outliers.
        let has_cauchy = pgo_edges
            .iter()
            .any(|e| e.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY)
            || !effective_gnss.is_empty();
        let warm_poses = if has_cauchy {
            let huber_edges: Vec<LtMapOptEdge> = pgo_edges
                .iter()
                .map(|e| {
                    if e.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY {
                        LtMapOptEdge {
                            robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
                            robust_delta: self.config.huber_k,
                            ..*e
                        }
                    } else {
                        *e
                    }
                })
                .collect();
            let huber_gnss: Vec<LtMapOptGnssPrior> = effective_gnss
                .iter()
                .map(|g| LtMapOptGnssPrior {
                    robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
                    robust_delta: g.robust_delta.max(3.0),
                    ..*g
                })
                .collect();
            let (warm, wrep) = solve_gravity_pgo_with_priors(
                &self.poses,
                &gravity_ref,
                &huber_edges,
                &huber_gnss,
                true,
                &cfg,
            );
            if wrep.status == LT_MAP_OPT_PGO_OK && warm.len() == n {
                warm
            } else {
                self.poses.clone()
            }
        } else {
            self.poses.clone()
        };
        let (solved, report) = solve_gravity_pgo_with_priors(
            &warm_poses,
            &gravity_ref,
            &pgo_edges,
            &effective_gnss,
            true,
            &cfg,
        );
        if report.status != LT_MAP_OPT_PGO_OK || solved.len() != n {
            return Err("online gravity PGO failed");
        }
        for &p in &solved {
            if !is_valid_pose(p) {
                return Err("nonfinite iSAM2 estimate");
            }
        }
        self.poses = solved;
        for frame in &mut self.frames {
            frame.cached_desc = None;
        }
        self.rejected_clusters.clear();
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
        let prev_travel = self.cumulative_travel_m;
        let prev_last_loop_stamp = self.last_loop_stamp_s;
        let prev_last_loop_travel = self.last_loop_travel_m;

        let init_pose = if index == 0 {
            let p0 = initial_map_norm.unwrap_or(odom_norm);
            self.poses.push(p0);
            p0
        } else {
            let (delta, init_pose) = if let Some(target_map) = initial_map_norm {
                // Anchor to an explicit map pose across an odom session discontinuity.
                self.current_session_id = self.current_session_id.saturating_add(1);
                (between_poses(self.poses[index - 1], target_map), target_map)
            } else {
                let delta = between_poses(self.frames[index - 1].odom, odom_norm);
                let init_pose = compose_pose(self.poses[index - 1], delta);
                self.cumulative_travel_m +=
                    pose_translation_distance(self.frames[index - 1].odom, odom_norm);
                (delta, init_pose)
            };
            if !is_valid_pose(init_pose) {
                self.current_session_id = prev_session_id;
                self.cumulative_travel_m = prev_travel;
                return Err("nonfinite iSAM2 estimate");
            }
            let mut variance = self.config.odom_variance;
            if relocalized {
                let rv = self.config.rotation_sigma_rad * self.config.rotation_sigma_rad;
                let tv = self.config.translation_sigma_m * self.config.translation_sigma_m;
                variance = [rv, rv, rv, tv, tv, tv];
            } else {
                // Physical per-step LIO drift floor for 4-DoF gravity-locked PGO: roll/pitch
                // are hard-locked by solve_gravity_pgo, while yaw/XYZ must reflect realistic
                // step drift so a single cooldown-gated loop closure absorbs real drift instead
                // of being paralyzed by the legacy 1e-6/1e-4 6-DoF stiffness.
                let step_m = if initial_map_norm.is_none() {
                    pose_translation_distance(self.frames[index - 1].odom, odom_norm)
                } else {
                    pose_translation_distance(self.poses[index - 1], init_pose)
                };
                let min_rot_var = (0.015 * step_m).max(0.005).powi(2);
                let min_trans_var = (0.05 * step_m).max(0.02).powi(2);
                for v in &mut variance[0..3] {
                    *v = v.max(min_rot_var);
                }
                for v in &mut variance[3..6] {
                    *v = v.max(min_trans_var);
                }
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
            init_pose
        };

        let filtered_raw = voxel_centroid_uncapped(cloud, self.config.voxel_m);
        let scan_context = ScanContext::from_body_gravity(&filtered_raw, init_pose);
        let btc_frame = extract_btc_frame(&filtered_raw, init_pose);
        let mut filtered: Vec<QuantizedBodyPoint> = filtered_raw
            .into_iter()
            .map(QuantizedBodyPoint::from_point)
            .collect();
        filtered.shrink_to_fit();
        self.btc_index.insert(btc_frame);
        self.frames.push(StoredFrame {
            stamp_s,
            odom: odom_norm,
            gravity_ref: init_pose,
            session_id: self.current_session_id,
            travel_m: self.cumulative_travel_m,
            filtered,
            scan_context,
            cached_desc: None,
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
                // 6-DoF chi2(0.999) ≈ 22.46 -> sqrt ≈ 4.74 keeps true meter/yaw drift in the
                // inlier basin while redescending 15-150 sigma false loops below 1% weight.
                let cauchy_delta = (self.config.huber_k * 3.5).max(4.74);
                self.edges.push(GraphEdge {
                    from: index,
                    to: r.previous as usize,
                    rel_r: meas_tf.r,
                    rel_t: meas_tf.t,
                    inv_var,
                    kernel: RobustKernel::Cauchy(cauchy_delta),
                });
                self.optimize_graph().map(|()| {
                    self.loops += 1;
                    self.last_loop_stamp_s = Some(stamp_s);
                    self.last_loop_travel_m = Some(self.cumulative_travel_m);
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
                self.btc_index.truncate(prev_frames_len);
                self.records.truncate(prev_records_len);
                self.current_session_id = prev_session_id;
                self.loops = prev_loops;
                self.cumulative_travel_m = prev_travel;
                self.last_loop_stamp_s = prev_last_loop_stamp;
                self.last_loop_travel_m = prev_last_loop_travel;
                return Err(err);
            }
        };
        result.target_frame_count = target_frames.len();
        self.records.push(StoredRecord { target_frames });
        Ok(result)
    }

    /// Runs bounded real-time BALM2 planar voxel BA over the trailing GPS-denied window,
    /// sharpening local poses and sequential odometry factors without disturbing GNSS anchors
    /// or closed loop constraints.
    pub fn run_local_window_ba(&mut self) -> bool {
        if !self.window_ba_enabled {
            return false;
        }
        let n = self.poses.len();
        let w = self.window_ba_cfg.window_size.max(4);
        let stride = self.window_ba_cfg.stride.max(1);
        if n < w || n.saturating_sub(self.last_window_ba_frame) < stride {
            return false;
        }
        let lo = n - w;
        let sess = self.frames[lo].session_id;
        if self.frames[lo..n].iter().any(|f| f.session_id != sess) {
            return false;
        }
        // Skip outdoor GNSS-covered windows where RTK already anchors geometry at 2-4 cm.
        if self
            .gnss_priors
            .iter()
            .any(|gp| gp.node_index >= lo && gp.node_index < n)
        {
            return false;
        }
        // Skip windows containing an active non-sequential loop closure edge.
        if self
            .edges
            .iter()
            .any(|e| e.from.abs_diff(e.to) > 1 && ((e.from > lo && e.from < n) || (e.to > lo && e.to < n)))
        {
            return false;
        }

        let body_clouds: Vec<Vec<LtMapOptPoint>> = (lo..n)
            .map(|i| self.frames[i].filtered.iter().map(|qp| qp.to_point()).collect())
            .collect();
        self.last_window_ba_frame = n;
        let Some((opt_poses, _rep)) =
            run_sliding_window_ba(&self.poses[lo..n], &body_clouds, &self.window_ba_cfg)
        else {
            return false;
        };

        // Clamp the endpoint geodesic back to `self.poses[n - 1]` so local BA polishes
        // interior wall/floor consistency without introducing cantilevered open-loop drift,
        // and leave sequential 200 Hz LIO odometry edges (`self.edges`) untouched.
        let end_delta = compose_pose(self.poses[n - 1], inverse_pose(opt_poses[w - 1]));
        let end_tf = RigidTransform::from_pose(end_delta);
        let end_xi = se3_log(&end_tf.r, end_tf.t);
        let span = (w - 1) as f64;
        for (k, pose) in opt_poses.iter().copied().enumerate() {
            let alpha = (k as f64) / span;
            let scaled = [
                alpha * end_xi[0],
                alpha * end_xi[1],
                alpha * end_xi[2],
                alpha * end_xi[3],
                alpha * end_xi[4],
                alpha * end_xi[5],
            ];
            let (dr, dt) = crate::se3::se3_exp(&scaled);
            let clamped = compose_pose(pose_from_rt(&dr, dt), pose);
            self.poses[lo + k] = clamped;
            self.frames[lo + k].cached_desc = None;
        }
        self.window_ba_runs += 1;
        true
    }

    fn submap(&self, indices: &[usize]) -> Vec<LtMapOptPoint> {
        self.submap_with_voxel(indices, self.config.voxel_m)
    }

    fn submap_with_voxel(&self, indices: &[usize], voxel_m: f64) -> Vec<LtMapOptPoint> {
        let mut total_pts = 0usize;
        for &i in indices {
            total_pts += self.frames[i].filtered.len();
        }
        let mut accumulated = Vec::with_capacity(total_pts);
        for &i in indices {
            let tf = RigidTransform::from_pose(self.poses[i]);
            for &qp in &self.frames[i].filtered {
                accumulated.push(tf.apply_point(qp.to_point()));
            }
        }
        voxel_centroid_uncapped(&accumulated, voxel_m)
    }

    fn is_cluster_in_cooldown(&self, anchor: usize) -> bool {
        self.rejected_clusters
            .iter()
            .any(|r| anchor.abs_diff(r.anchor) <= REJECT_CLUSTER_HALF_WINDOW)
    }

    fn record_rejected_cluster(&mut self, anchor: usize, frame: usize) {
        if let Some(entry) = self
            .rejected_clusters
            .iter_mut()
            .find(|r| r.anchor == anchor)
        {
            entry.frame = frame;
            entry.travel_m = self.cumulative_travel_m;
        } else {
            self.rejected_clusters.push(RejectedCluster {
                anchor,
                frame,
                travel_m: self.cumulative_travel_m,
            });
        }
    }

    /// Return (computing and caching on miss) the local-submap cylindrical descriptor centered
    /// at `poses[anchor]` over `±coarse_nbr` frames older than `min_time_s`.
    fn anchor_descriptor(
        &mut self,
        anchor: usize,
        current: usize,
        current_stamp: f64,
        coarse_nbr: usize,
        desc_opts: &LtMapOptLoopOptions,
    ) -> &Descriptor {
        let lo = anchor.saturating_sub(coarse_nbr);
        let max_hi = (anchor + coarse_nbr).min(current.saturating_sub(1));
        let mut hi = anchor;
        for i in (anchor + 1)..=max_hi {
            if current_stamp - self.frames[i].stamp_s > self.config.min_time_s {
                hi = i;
            } else {
                break;
            }
        }
        let cache_hit = matches!(
            self.frames[anchor].cached_desc,
            Some((c_lo, c_hi, _)) if c_lo == lo && c_hi == hi
        );
        if !cache_hit {
            let prev_t = [
                self.poses[anchor].x,
                self.poses[anchor].y,
                self.poses[anchor].z,
            ];
            let mut total_pts = 0usize;
            for i in lo..=hi {
                total_pts += self.frames[i].filtered.len();
            }
            let mut prev_centered = Vec::with_capacity(total_pts);
            for i in lo..=hi {
                let tf = RigidTransform::from_pose(self.poses[i]);
                for &qp in &self.frames[i].filtered {
                    let p = qp.to_point();
                    let w = tf.apply(p.x as f64, p.y as f64, p.z as f64);
                    prev_centered.push(LtMapOptPoint {
                        x: (w[0] - prev_t[0]) as f32,
                        y: (w[1] - prev_t[1]) as f32,
                        z: (w[2] - prev_t[2]) as f32,
                        intensity: p.intensity,
                    });
                }
            }
            let desc = make_descriptor(&prev_centered, desc_opts);
            self.frames[anchor].cached_desc = Some((lo, hi, desc));
        }
        &self.frames[anchor].cached_desc.as_ref().unwrap().2
    }

    fn close_loop(&mut self) -> Result<(LtMapOptOnlineLoopResult, Vec<usize>), &'static str> {
        let mut result = LtMapOptOnlineLoopResult::default();
        let current = self.frames.len() - 1;
        let current_stamp = self.frames[current].stamp_s;
        let current_pose = self.poses[current];
        let current_t = [current_pose.x, current_pose.y, current_pose.z];
        result.current = current;
        result.stamp_s = current_stamp;

        // Loop-closure cooldown matching LIO-SAM spacing & frequency to prevent 1 Hz PGO storms.
        if let (Some(last_stamp), Some(last_travel)) =
            (self.last_loop_stamp_s, self.last_loop_travel_m)
        {
            if current_stamp - last_stamp < LOOP_COOLDOWN_TIME_S
                || self.cumulative_travel_m - last_travel < LOOP_COOLDOWN_TRAVEL_M
            {
                return Ok((result, Vec::new()));
            }
        }

        // Expire per-cluster ICP rejection cooldowns once the robot has moved past them.
        self.rejected_clusters.retain(|r| {
            current.saturating_sub(r.frame) <= REJECT_COOLDOWN_FRAMES
                && (self.cumulative_travel_m - r.travel_m) < REJECT_COOLDOWN_TRAVEL_M
        });

        let max_z_m = MAX_CANDIDATE_Z_M.min(self.config.radius_m);
        let mut anchors: Vec<(f64, usize)> = Vec::new();
        for i in 0..current {
            let p = self.poses[i];
            // Floor gate: prevent pulling Floor N+1 onto Floor N across stairwells/atriums.
            if (p.z - current_t[2]).abs() > max_z_m {
                continue;
            }
            let dist = norm3([p.x - current_t[0], p.y - current_t[1], p.z - current_t[2]]);
            if dist < self.config.radius_m
                && current_stamp - self.frames[i].stamp_s > self.config.min_time_s
            {
                anchors.push((dist, i));
            }
        }
        anchors.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

        // Global 45 m ScanContext recall beyond `radius_m`: catches long-arc outdoor/campus
        // drift (up to 40 m) in O(N) ring-key dot products (<0.1 ms for 5k frames).
        let cur_sc = &self.frames[current].scan_context;
        if current >= 15 && cur_sc.occupied_cells() >= 24 {
            let mut ring_hits: Vec<(f64, f64, usize)> = Vec::new();
            for i in 0..current {
                if current_stamp - self.frames[i].stamp_s <= self.config.min_time_s {
                    continue;
                }
                let p = self.poses[i];
                if (p.z - current_t[2]).abs() > GLOBAL_SC_MAX_Z_M {
                    continue;
                }
                let dist = norm3([p.x - current_t[0], p.y - current_t[1], p.z - current_t[2]]);
                if dist < self.config.radius_m || self.is_cluster_in_cooldown(i) {
                    continue;
                }
                let arc_m = (self.frames[current].travel_m - self.frames[i].travel_m).max(0.0);
                let global_r = (4.0 + 0.05 * arc_m).clamp(self.config.radius_m, 40.0);
                if dist > global_r {
                    continue;
                }
                let rsim = self.frames[i].scan_context.ring_similarity(cur_sc);
                if rsim >= GLOBAL_SC_MIN_RING_SIM {
                    ring_hits.push((rsim, dist, i));
                }
            }
            if !ring_hits.is_empty() {
                ring_hits.sort_by(|a, b| b.0.total_cmp(&a.0));
                for &(_, dist, idx) in ring_hits.iter().take(6) {
                    let m = self.frames[idx].scan_context.match_query(cur_sc);
                    if m.similarity >= GLOBAL_SC_MIN_SIM && m.yaw_margin >= GLOBAL_SC_MIN_YAW_MARGIN
                    {
                        anchors.push((dist, idx));
                    }
                }
            }
        }

        // BTC / STD 3D stable-triangle recall: viewpoint- & 180-deg reverse-traversal invariant
        // place recognition using structural wall/corner triangles and plane-overlap verification.
        let mut btc_hints: FastHashMap<usize, (f64, f64)> = fast_map_with_capacity(8);
        if current >= 10 {
            if let Some(cur_btc) = self.btc_index.frame(current) {
                let btc_hits = self.btc_index.query(cur_btc, 4, |fid| {
                    if fid >= current
                        || current_stamp - self.frames[fid].stamp_s <= self.config.min_time_s
                        || self.is_cluster_in_cooldown(fid)
                    {
                        return false;
                    }
                    let p = self.poses[fid];
                    if (p.z - current_t[2]).abs() > GLOBAL_SC_MAX_Z_M {
                        return false;
                    }
                    let dist = norm3([p.x - current_t[0], p.y - current_t[1], p.z - current_t[2]]);
                    let arc_m = (self.frames[current].travel_m - self.frames[fid].travel_m).max(0.0);
                    let global_r = (4.0 + 0.05 * arc_m).clamp(self.config.radius_m, 40.0);
                    dist <= global_r
                });
                for hit in btc_hits {
                    if hit.score >= 0.50 && hit.plane_overlap >= 0.40 && hit.triangle_inliers >= 2 {
                        let p = self.poses[hit.frame_id];
                        let dist =
                            norm3([p.x - current_t[0], p.y - current_t[1], p.z - current_t[2]]);
                        btc_hints.insert(hit.frame_id, (hit.score, hit.yaw_rad));
                        if anchors.iter().all(|&(_, idx)| idx != hit.frame_id) {
                            anchors.push((dist, hit.frame_id));
                        }
                    }
                }
            }
        }
        if anchors.is_empty() {
            return Ok((result, Vec::new()));
        }

        // Cap & spatially thin revisited anchors (max 12 distinct spatial/temporal modes) so
        // looping in a revisited room does not build a 300-anchor target cloud and run 300k
        // single-threaded KD queries per keyframe.
        const MAX_COARSE_ANCHORS: usize = 12;
        const ANCHOR_MIN_SEP_SQ: f64 = 2.0 * 2.0;
        const ANCHOR_MIN_IDX_GAP: usize = 20;
        if anchors.len() > MAX_COARSE_ANCHORS {
            let mut thinned: Vec<(f64, usize)> = Vec::with_capacity(MAX_COARSE_ANCHORS);
            for &(dist, idx) in &anchors {
                let p = self.poses[idx];
                let sess = self.frames[idx].session_id;
                let duplicate = thinned.iter().any(|&(_, kept_idx)| {
                    if self.frames[kept_idx].session_id != sess
                        || idx.abs_diff(kept_idx) >= ANCHOR_MIN_IDX_GAP
                    {
                        return false;
                    }
                    let q = self.poses[kept_idx];
                    let dx = p.x - q.x;
                    let dy = p.y - q.y;
                    let dz = p.z - q.z;
                    dx * dx + dy * dy + dz * dz < ANCHOR_MIN_SEP_SQ
                });
                if !duplicate {
                    thinned.push((dist, idx));
                    if thinned.len() >= MAX_COARSE_ANCHORS {
                        break;
                    }
                }
            }
            if !thinned.is_empty() {
                anchors = thinned;
            }
        }

        // Skip candidate clusters that just failed fine ICP until the robot moves enough.
        anchors.retain(|&(_, idx)| !self.is_cluster_in_cooldown(idx));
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
        let coarse_nbr = half_win.min(2);
        let desc_opts = LtMapOptLoopOptions::default();
        let cur_centered: Vec<LtMapOptPoint> = source
            .iter()
            .map(|&p| LtMapOptPoint {
                x: (p.x as f64 - current_t[0]) as f32,
                y: (p.y as f64 - current_t[1]) as f32,
                z: (p.z as f64 - current_t[2]) as f32,
                intensity: p.intensity,
            })
            .collect();
        let cur_desc = make_descriptor(&cur_centered, &desc_opts);

        let cur_yaw = pose_rpy(current_pose)[2];
        // Pre-screen anchors using cached cylindrical descriptors + 45 m 2D ScanContext before
        // building any coarse KD-tree or full submap, rejecting dissimilar geometry in <0.2 ms.
        let mut screened: Vec<ScreenedAnchor> = Vec::with_capacity(anchors.len());
        let mut near_fallback: Option<ScreenedAnchor> = None;
        for &(dist, previous) in &anchors {
            let prev_desc =
                self.anchor_descriptor(previous, current, current_stamp, coarse_nbr, &desc_opts);
            let (yaw_hyps, _) = descriptor_yaw_hypotheses(prev_desc, &cur_desc, 3);
            let same_session = self.frames[current].session_id == self.frames[previous].session_id;
            let max_seed_yaw = MAX_SAME_SESSION_YAW_RAD + SAME_SESSION_YAW_SEED_MARGIN_RAD;
            let mut yaw_seeds: Vec<f64> = Vec::with_capacity(5);
            let mut desc_sim = 0.0_f64;
            for h in &yaw_hyps {
                let wrapped = h.yaw_rad.sin().atan2(h.yaw_rad.cos());
                if same_session && wrapped.abs() > max_seed_yaw {
                    continue;
                }
                if h.score > desc_sim {
                    desc_sim = h.score;
                }
                if h.score > 0.0 && yaw_seeds.iter().all(|&y| (y - wrapped).abs() >= 0.05) {
                    yaw_seeds.push(wrapped);
                }
            }
            // Fuse 45 m 2D max-height ScanContext yaw hypothesis (density-invariant & 360 deg).
            let sc_match = self.frames[previous]
                .scan_context
                .match_query(&self.frames[current].scan_context);
            if sc_match.similarity >= 0.55 {
                let prev_yaw = pose_rpy(self.poses[previous])[2];
                let raw_delta = prev_yaw - cur_yaw + sc_match.yaw_rad;
                let world_dyaw = raw_delta.sin().atan2(raw_delta.cos());
                if !same_session || world_dyaw.abs() <= max_seed_yaw {
                    if sc_match.similarity > desc_sim {
                        desc_sim = sc_match.similarity;
                    }
                    if yaw_seeds.iter().all(|&y| (y - world_dyaw).abs() >= 0.05) {
                        yaw_seeds.push(world_dyaw);
                    }
                }
            }
            // Fuse BTC/STD 3D triangle yaw hypothesis (reverse-traversal & offset invariant).
            if let Some(&(btc_score, btc_yaw)) = btc_hints.get(&previous) {
                let prev_yaw = pose_rpy(self.poses[previous])[2];
                let raw_delta = prev_yaw - cur_yaw + btc_yaw;
                let world_dyaw = raw_delta.sin().atan2(raw_delta.cos());
                if !same_session || world_dyaw.abs() <= max_seed_yaw {
                    if btc_score > desc_sim {
                        desc_sim = btc_score;
                    }
                    if yaw_seeds.iter().all(|&y| (y - world_dyaw).abs() >= 0.05) {
                        yaw_seeds.push(world_dyaw);
                    }
                }
            }
            if desc_sim == 0.0 && !same_session {
                desc_sim = yaw_hyps.first().map(|h| h.score).unwrap_or(0.0);
            }
            if yaw_seeds.iter().all(|&y| y.abs() >= 0.05) {
                yaw_seeds.push(0.0);
            }
            let cand = ScreenedAnchor {
                dist,
                previous,
                desc_sim,
                yaw_seeds,
            };
            if desc_sim >= MIN_DESCRIPTOR_SIMILARITY {
                screened.push(cand);
            } else if dist <= 2.5
                && near_fallback
                    .as_ref()
                    .is_none_or(|best| dist < best.dist)
            {
                near_fallback = Some(cand);
            }
        }
        if screened.is_empty() {
            if let Some(fb) = near_fallback {
                screened.push(fb);
            } else {
                return Ok((result, Vec::new()));
            }
        }

        // Prioritize closer anchors with higher descriptor similarity before coarse alignment.
        let radius_scale = 0.15 / self.config.radius_m.max(1.0);
        screened.sort_by(|a, b| {
            let sa = a.desc_sim - radius_scale * a.dist;
            let sb = b.desc_sim - radius_scale * b.dist;
            sb.total_cmp(&sa)
                .then_with(|| a.dist.total_cmp(&b.dist))
                .then_with(|| a.previous.cmp(&b.previous))
        });
        screened.truncate(MAX_COARSE_CANDIDATES);

        let mut coarse_indices: Vec<usize> =
            Vec::with_capacity(screened.len() * (2 * coarse_nbr + 1));
        for cand in &screened {
            let lo = cand.previous.saturating_sub(coarse_nbr);
            let hi = (cand.previous + coarse_nbr).min(current - 1);
            for i in lo..=hi {
                if current_stamp - self.frames[i].stamp_s > self.config.min_time_s {
                    coarse_indices.push(i);
                }
            }
        }
        coarse_indices.sort_unstable();
        coarse_indices.dedup();
        // Cap coarse retrieval voxel at 0.5 * correspondence_m so quantization offset cannot
        // starve coarse KD matches (e.g. production voxel_m=0.4, correspondence_m=1.0).
        let coarse_voxel = (self.config.voxel_m * 2.0)
            .min(0.5 * self.config.correspondence_m)
            .max(self.config.voxel_m);
        let coarse_target = self.submap_with_voxel(&coarse_indices, coarse_voxel);
        if coarse_target.is_empty() {
            let first_prev = screened[0].previous;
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
        let score_cap_sq = (4.0 * max_corr_sq).max(4.0);
        let sample_count = source.len().min(160);
        let eval_anchor = |cand: &ScreenedAnchor| -> CoarseHypothesis {
            let previous = cand.previous;
            let lo = previous.saturating_sub(half_win);
            let hi = (previous + half_win).min(current - 1);
            let mut indices = Vec::with_capacity(hi - lo + 1);
            for i in lo..=hi {
                if current_stamp - self.frames[i].stamp_s > self.config.min_time_s {
                    indices.push(i);
                }
            }
            let prev_t = [
                self.poses[previous].x,
                self.poses[previous].y,
                self.poses[previous].z,
            ];

            let mut best_score = f64::INFINITY;
            let mut best_r = mat3_identity();
            let mut best_t = sub3(prev_t, current_t);
            let mut xs: Vec<[f64; 3]> = Vec::with_capacity(sample_count);
            let mut ys: Vec<[f64; 3]> = Vec::with_capacity(sample_count);

            for &yaw0 in &cand.yaw_seeds {
                let mut guess_r = rot_z(yaw0);
                let mut guess_t = sub3(prev_t, mat3_vec(&guess_r, current_t));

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
                        let Some((nbr_idx, _)) = coarse_tree.nearest_xyz(x, max_corr_sq, true)
                        else {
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
                    if let Some((_, d2)) = coarse_tree.nearest_xyz(q, score_cap_sq, true) {
                        coarse_score += d2;
                    } else {
                        coarse_score += score_cap_sq;
                    }
                }
                coarse_score /= sample_count as f64;
                if coarse_score < best_score {
                    best_score = coarse_score;
                    best_r = guess_r;
                    best_t = guess_t;
                }
            }

            let guess_pose = pose_from_rt(&best_r, best_t);
            let mode = compose_pose(guess_pose, current_pose);
            CoarseHypothesis {
                previous,
                indices,
                coarse_score: best_score,
                desc_sim: cand.desc_sim,
                dist: cand.dist,
                guess_r: best_r,
                guess_t: best_t,
                mode,
            }
        };

        let raw_hyps: Vec<CoarseHypothesis> = screened.iter().map(eval_anchor).collect();

        // Drop coarse modes that already exceed verify_hypothesis's physical XY/Z correction
        // gate (plus generous fine-ICP pull margin) so distant 9-15 m candidates cannot waste
        // a 25-keyframe submap build or steal the top verification slot.
        let max_xy_m = (0.5 * self.config.radius_m)
            .clamp(3.0, 8.0)
            .min(self.config.radius_m);
        let coarse_max_xy = max_xy_m + 1.5 * self.config.correspondence_m;
        let coarse_max_z = MAX_CANDIDATE_Z_M + self.config.correspondence_m;

        let mut hypotheses: Vec<CoarseHypothesis> = Vec::new();
        for hyp in raw_hyps {
            let corr_xy = (hyp.mode.x - current_pose.x).hypot(hyp.mode.y - current_pose.y);
            let corr_z = (hyp.mode.z - current_pose.z).abs();
            if corr_xy > coarse_max_xy || corr_z > coarse_max_z {
                continue;
            }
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
        }

        result.candidate_count = hypotheses.len();
        if hypotheses.is_empty() {
            return Ok((result, Vec::new()));
        }
        hypotheses.sort_by(|a, b| {
            a.coarse_score
                .total_cmp(&b.coarse_score)
                .then_with(|| b.desc_sim.total_cmp(&a.desc_sim))
                .then_with(|| a.dist.total_cmp(&b.dist))
                .then_with(|| a.previous.cmp(&b.previous))
        });

        // Fitness is truncated RMSE in meters, so ambiguity margin must also be in meters.
        let indistinguishable = (0.5 * self.config.translation_sigma_m).max(0.02);

        // Verify the single best candidate first; avoid building multiple full submaps and
        // running parallel ICPs on distant non-matching candidates in the same tick.
        let (primary, primary_tfs) = self.verify_hypothesis(current, &source, &hypotheses[0]);
        if primary.reason_code != LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY {
            let anchor = hypotheses[0].previous;
            let has_pending_near = self.pcm.has_near_anchor(anchor, REJECT_CLUSTER_HALF_WINDOW);
            if !has_pending_near
                && matches!(
                    primary.reason_code,
                    LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED
                        | LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED
                        | LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED
                        | LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY
                        | LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM
                )
            {
                self.record_rejected_cluster(anchor, current);
            }
            let mut rejected = primary;
            rejected.candidate_count = hypotheses.len();
            rejected.verified_candidates = 1;
            return Ok((rejected, primary_tfs));
        }

        // Only check competitive runner-ups when the primary candidate actually passed fine
        // geometry verification, preserving competing-place ambiguity rejection at zero extra
        // cost on non-matching ticks.
        let mut verified_count = 1usize;
        let mut matches: Vec<(LtMapOptOnlineLoopResult, Vec<usize>)> =
            vec![(primary, primary_tfs)];
        let coarse_tie_limit = hypotheses[0].coarse_score * 2.0 + indistinguishable;
        for hyp in hypotheses.iter().skip(1) {
            if hyp.coarse_score > coarse_tie_limit {
                break;
            }
            let (cand, cand_tfs) = self.verify_hypothesis(current, &source, hyp);
            verified_count += 1;
            if cand.reason_code == LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY {
                matches.push((cand, cand_tfs));
            }
        }
        matches.sort_by(|a, b| a.0.fitness.total_cmp(&b.0.fitness));
        let (mut best, best_tfs) = matches.remove(0);
        best.candidate_count = hypotheses.len();
        best.verified_candidates = verified_count;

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

        // Persistent Pairwise Consistency Maximization (PCM) maximum-clique verification:
        // standard local loops require a 2-clique; large-drift (>4 m) long-arc loops require
        // a 3-clique of spatially independent mutually consistent viewpoints.
        let prev_idx = best.previous as usize;
        let cur_session = self.frames[current].session_id;
        let prev_session = self.frames[prev_idx].session_id;
        let pcm_res = self.pcm.evaluate_and_record(
            PcmCandidate {
                current,
                previous: prev_idx,
                cur_session,
                prev_session,
                cur_odom: self.frames[current].odom,
                prev_odom: self.frames[prev_idx].odom,
                measurement: best.measurement,
            },
            self.config.confirm_distance_m,
            self.config.consistency_m,
            self.config.consistency_rad,
        );
        let required_clique = if cur_session == prev_session
            && best.correction_translation_m > MAX_SAME_SESSION_XY_M
        {
            3usize
        } else {
            2usize
        };
        if pcm_res.compared {
            best.consistency_translation_m = pcm_res.consistency_translation_m;
            best.consistency_rotation_rad = pcm_res.consistency_rotation_rad;
        }
        best.support_current = pcm_res.support_current;
        best.support_previous = pcm_res.support_previous;
        if pcm_res.clique_size < required_clique {
            best.reason_code = if pcm_res.compared && pcm_res.support_current < 0 {
                LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT
            } else {
                LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_PENDING
            };
            return Ok((best, best_tfs));
        }

        let meas_tf = RigidTransform::from_pose(best.measurement);
        let mut inv_var = [0.0; 6];
        for k in 0..6 {
            inv_var[k] = 1.0 / best.variance[k];
        }
        let saved_poses = self.poses.clone();
        let cauchy_delta = (self.config.huber_k * 3.5).max(4.74);
        self.edges.push(GraphEdge {
            from: current,
            to: prev_idx,
            rel_r: meas_tf.r,
            rel_t: meas_tf.t,
            inv_var,
            kernel: RobustKernel::Cauchy(cauchy_delta),
        });
        if self.optimize_graph().is_err() {
            self.edges.pop();
            self.poses = saved_poses;
            return Ok((best, best_tfs));
        }
        // Post-solve cycle-consistency veto: roll back any loop edge that Cauchy left as a
        // high-residual outlier contradicting the pose graph.
        let solved_rel = between_poses(self.poses[current], self.poses[prev_idx]);
        let post_err = between_poses(solved_rel, best.measurement);
        let post_t = norm3([post_err.x, post_err.y, post_err.z]);
        let post_r = norm3(so3_log(&RigidTransform::from_pose(post_err).r));
        let max_post_t = (2.0 * self.config.consistency_m).max(0.8);
        let max_post_r = (2.0 * self.config.consistency_rad).max(0.20);
        if !post_t.is_finite() || !post_r.is_finite() || post_t > max_post_t || post_r > max_post_r {
            self.edges.pop();
            self.poses = saved_poses;
            best.reason_code = LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT;
            best.consistency_translation_m = post_t;
            best.consistency_rotation_rad = post_r;
            return Ok((best, best_tfs));
        }
        self.loops += 1;
        self.last_loop_stamp_s = Some(current_stamp);
        self.last_loop_travel_m = Some(self.cumulative_travel_m);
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

        let max_corr_sq = self.config.correspondence_m * self.config.correspondence_m;
        let vgicp_cfg = VgicpConfig {
            coarse_voxel_m: (0.75 * self.config.correspondence_m).clamp(0.75, 1.5),
            fine_voxel_m: (2.0 * self.config.voxel_m).clamp(0.35, 0.80),
            max_correspondence_m: self.config.correspondence_m,
            ..VgicpConfig::default()
        };
        let vg = register_vgicp(
            source,
            &target,
            hypothesis.guess_r,
            hypothesis.guess_t,
            &vgicp_cfg,
        );
        let (converged, icp_r, icp_t) = (vg.converged, vg.r, vg.t);

        let all_finite = icp_r
            .iter()
            .all(|row| row.iter().all(|v| v.is_finite()))
            && icp_t.iter().all(|v| v.is_finite());

        res.reason_code = LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED;
        if !converged {
            return (res, tfs);
        }
        res.reason_code = LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM;
        if !all_finite {
            return (res, tfs);
        }

        // Only build FlatKdTree after VGICP converges: evaluates exact Euclidean fitness,
        // overlap, and point-to-plane observability without wasting KD builds on rejects.
        let fine_tree = FlatKdTree::build(&target);

        // Truncated inlier RMSE within correspondence_m + tight inlier overlap & RMSE so a
        // small fraction of newly visible outdoor background at far range cannot reject valid loops.
        let inlier_sq = self.config.inlier_distance_m * self.config.inlier_distance_m;
        let mut corr_d2_sum = 0.0_f64;
        let mut corr_hits = 0usize;
        let mut inliers = 0usize;
        let mut inlier_d2_sum = 0.0_f64;
        let mut inlier_pairs: Vec<([f64; 3], usize)> = Vec::with_capacity(source.len());
        for &p in source {
            let q = add3(
                mat3_vec(&icp_r, [p.x as f64, p.y as f64, p.z as f64]),
                icp_t,
            );
            if let Some((tgt_idx, d2)) = fine_tree.nearest_xyz(q, max_corr_sq, true) {
                corr_d2_sum += d2;
                corr_hits += 1;
                if d2 <= inlier_sq {
                    inliers += 1;
                    inlier_d2_sum += d2;
                    inlier_pairs.push((q, tgt_idx));
                }
            }
        }
        res.fitness = if corr_hits > 0 {
            (corr_d2_sum / (corr_hits as f64)).sqrt()
        } else {
            f64::MAX
        };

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

        // Physical gates: roll/pitch tilt <= 5 deg, bounded |dz|, XY correction, and
        // same-session yaw / arc-proportional drift bounds.
        let tilt_rad = icp_r[2][2].clamp(-1.0, 1.0).acos();
        if !tilt_rad.is_finite() || tilt_rad > MAX_LOOP_TILT_RAD {
            res.reason_code = LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED;
            return (res, tfs);
        }
        let dyaw = icp_r[1][0].atan2(icp_r[0][0]);
        let icp_pose = pose_from_rt(&icp_r, icp_t);
        let cur_pose = self.poses[current];
        let corrected_raw = compose_pose(icp_pose, cur_pose);
        let corr_xy = (corrected_raw.x - cur_pose.x).hypot(corrected_raw.y - cur_pose.y);
        let corr_z = (corrected_raw.z - cur_pose.z).abs();
        let max_xy_m = (0.5 * self.config.radius_m)
            .clamp(3.0, 8.0)
            .min(self.config.radius_m);
        if corr_xy > max_xy_m || corr_z > MAX_CANDIDATE_Z_M {
            res.reason_code = LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED;
            return (res, tfs);
        }
        if self.frames[current].session_id == self.frames[hypothesis.previous].session_id {
            let arc_m =
                (self.frames[current].travel_m - self.frames[hypothesis.previous].travel_m).max(0.0);
            // Short arcs (<120 m) stay strictly bounded at <=4 m; long outdoor loops (>=120 m)
            // may scale up to 12 m and are gated by a 3-viewpoint PCM clique before acceptance.
            let cap_xy = if arc_m >= 120.0 {
                MAX_GLOBAL_SAME_SESSION_XY_M
            } else {
                MAX_SAME_SESSION_XY_M.min(max_xy_m)
            };
            let arc_max_xy =
                (SAME_SESSION_XY_BASE_M + SAME_SESSION_XY_DRIFT_RATIO * arc_m).min(cap_xy);
            if !dyaw.is_finite()
                || dyaw.abs() > MAX_SAME_SESSION_YAW_RAD
                || corr_xy > arc_max_xy
            {
                res.reason_code = LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED;
                return (res, tfs);
            }
        }

        // Point-to-plane observability gate to reject featureless corridor slides.
        let normal_radius = (self.config.voxel_m * 2.75).clamp(0.65, 1.5);
        let obs = evaluate_p2plane_observability(&target, &inlier_pairs, normal_radius);
        if obs.planar_inliers < MIN_PLANAR_INLIERS
            || !obs.min_eigenvalue.is_finite()
            || obs.min_eigenvalue < MIN_P2PLANE_EIGENVALUE
            || !obs.condition.is_finite()
            || obs.condition > MAX_P2PLANE_CONDITION
        {
            res.reason_code = LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY;
            return (res, tfs);
        }

        // Preserve cur_pose's IMU gravity roll/pitch while applying ICP's 3D translation and yaw.
        let corr_rot = mat3_mul(&rot_z(dyaw), &rot_from_pose(cur_pose));
        let corrected = pose_from_rt(&corr_rot, [corrected_raw.x, corrected_raw.y, corrected_raw.z]);
        res.correction_translation_m = norm3([
            corrected.x - cur_pose.x,
            corrected.y - cur_pose.y,
            corrected.z - cur_pose.z,
        ]);
        res.correction_rotation_rad = norm3(so3_log(&icp_r));

        let eff_n = (inliers as f64).clamp(1.0, 25.0);
        let rot_sigma = 0.25 * self.config.rotation_sigma_rad;
        let rot_var = rot_sigma * rot_sigma;
        let min_trans_var = (0.25 * self.config.translation_sigma_m).powi(2);
        let max_trans_var = self.config.translation_sigma_m * self.config.translation_sigma_m;
        let trans_var =
            (res.inlier_rmse_m * res.inlier_rmse_m / eff_n).clamp(min_trans_var, max_trans_var);
        res.variance = [rot_var, rot_var, rot_var, trans_var, trans_var, trans_var];
        res.measurement = between_poses(corrected, self.poses[hypothesis.previous]);
        res.reason_code = LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY;
        (res, tfs)
    }
}

/// Point-to-point Kabsch-SVD ICP retained for baseline unit comparison against VGICP.
#[cfg(test)]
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
            return (false, cur_r, cur_t);
        };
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
    (false, cur_r, cur_t)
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

#[cfg(test)]
mod tests {
    use super::*;

    fn make_asymmetric_hall_cloud(pose: LtMapOptPose) -> Vec<LtMapOptPoint> {
        let inv = RigidTransform::from_pose(inverse_pose(pose));
        let mut pts = Vec::with_capacity(1600);
        let step = 0.38_f64;
        // Floor z = 0 spanning x in [-4, 10], y in [-4, 4].
        for ix in 0..37 {
            let x = -4.0 + ix as f64 * step;
            for iy in 0..22 {
                let y = -4.0 + iy as f64 * step;
                let l = inv.apply(x, y, 0.0);
                pts.push(LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: 1.0,
                });
            }
        }
        // Asymmetric walls + corner pillar for unambiguous 3D registration.
        for iz in 1..=9 {
            let z = iz as f64 * step;
            for ix in 0..37 {
                let x = -4.0 + ix as f64 * step;
                let l = inv.apply(x, -4.0, z);
                pts.push(LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: 1.0,
                });
            }
            for iy in 0..22 {
                let y = -4.0 + iy as f64 * step;
                let l = inv.apply(10.0, y, z);
                pts.push(LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: 1.0,
                });
            }
            for ix in 0..18 {
                let x = -4.0 + ix as f64 * step;
                let l = inv.apply(x, 4.0, z);
                pts.push(LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: 1.0,
                });
            }
            for dy in 0..5 {
                let l = inv.apply(2.0, 1.0 + dy as f64 * step, z);
                pts.push(LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: 1.0,
                });
            }
        }
        pts
    }

    // Production slam.yaml settings (voxel_m=0.4, correspondence_m=1.0) with >12 anchors
    // under ~0.8 m drift must still retrieve coarse matches and confirm loop closure.
    #[test]
    fn prod_voxel_loop_under_drift() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.4;
        cfg.correspondence_m = 1.0;
        cfg.inlier_distance_m = 0.4;
        cfg.radius_m = 15.0;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 3;
        cfg.confirm_distance_m = 1.0;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        // 16 outbound frames (x: 0 -> 5.25) with modest drift, then 10 return frames back
        // to the anchored start (x: 4.5 -> 0.0) accumulating ~0.80 m total drift (>12 anchors).
        for i in 0..16 {
            let x = i as f64 * 0.35;
            let frac = i as f64 / 25.0;
            let truth = LtMapOptPose { x, ..Default::default() };
            let odom = LtMapOptPose {
                x: x + 0.76 * frac,
                y: 0.20 * frac,
                z: 0.12 * frac,
                ..Default::default()
            };
            let cloud = make_asymmetric_hall_cloud(truth);
            backend
                .append(1.0 + i as f64 * 2.0, odom, &cloud, false, None)
                .expect("append outbound");
        }
        let mut last_truth = LtMapOptPose::identity();
        let mut last_odom = LtMapOptPose::identity();
        for k in 0..10 {
            let x = 4.5 - k as f64 * 0.5;
            let frac = (16 + k) as f64 / 25.0;
            let truth = LtMapOptPose { x, ..Default::default() };
            let odom = LtMapOptPose {
                x: x + 0.76 * frac,
                y: 0.20 * frac,
                z: 0.12 * frac,
                ..Default::default()
            };
            last_truth = truth;
            last_odom = odom;
            let cloud = make_asymmetric_hall_cloud(truth);
            backend
                .append(70.0 + k as f64 * 3.0, odom, &cloud, false, None)
                .expect("append revisit");
        }

        assert!(
            backend.loops() > 0,
            "expected loop closure with voxel_m=0.4, correspondence_m=1.0 under ~0.8m drift"
        );
        let raw_drift = norm3([
            last_odom.x - last_truth.x,
            last_odom.y - last_truth.y,
            last_odom.z - last_truth.z,
        ]);
        let est = *backend.poses().last().unwrap();
        let err = norm3([
            est.x - last_truth.x,
            est.y - last_truth.y,
            est.z - last_truth.z,
        ]);
        assert!(
            err < raw_drift - 0.05,
            "expected loop closure to reduce ~0.80m drift (raw={raw_drift:.3}m, err={err:.3}m)"
        );
    }

    fn make_hall_at_z(pose: LtMapOptPose, floor_z: f64) -> Vec<LtMapOptPoint> {
        let shifted = LtMapOptPose {
            z: pose.z - floor_z,
            ..pose
        };
        make_asymmetric_hall_cloud(shifted)
    }

    fn make_featureless_corridor_cloud(pose: LtMapOptPose) -> Vec<LtMapOptPoint> {
        let inv = RigidTransform::from_pose(inverse_pose(pose));
        let mut pts = Vec::with_capacity(2000);
        let step = 0.35_f64;
        for ix in 0..50 {
            let x = -6.0 + ix as f64 * step;
            for iy in 0..17 {
                let y = -2.8 + iy as f64 * step;
                let l = inv.apply(x, y, 0.0);
                pts.push(LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: 1.0,
                });
            }
            for iz in 1..=8 {
                let z = iz as f64 * step;
                for &wall_y in &[-2.8, 2.8] {
                    let l = inv.apply(x, wall_y, z);
                    pts.push(LtMapOptPoint {
                        x: l[0] as f32,
                        y: l[1] as f32,
                        z: l[2] as f32,
                        intensity: 1.0,
                    });
                }
            }
        }
        pts
    }

    // 1.0 m Z drift under default odom_variance must absorb into Z without bending roll/pitch.
    #[test]
    fn gravity_pgo_blocks_tilt() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 3;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        let total = 28usize;
        for i in 0..18 {
            let x = i as f64 * 0.35;
            let frac = i as f64 / (total as f64);
            let truth = LtMapOptPose { x, ..Default::default() };
            let odom = LtMapOptPose {
                x,
                z: 1.0 * frac,
                ..Default::default()
            };
            backend
                .append(1.0 + i as f64 * 2.0, odom, &make_asymmetric_hall_cloud(truth), false, None)
                .expect("outbound");
        }
        for k in 0..10 {
            let x = 5.0 - k as f64 * 0.5;
            let frac = (18 + k) as f64 / (total as f64);
            let truth = LtMapOptPose { x, ..Default::default() };
            let odom = LtMapOptPose {
                x,
                z: 1.0 * frac,
                ..Default::default()
            };
            backend
                .append(70.0 + k as f64 * 2.0, odom, &make_asymmetric_hall_cloud(truth), false, None)
                .expect("revisit");
        }

        assert!(backend.loops() > 0, "expected Z-drift loop closure");
        for (idx, &p) in backend.poses().iter().enumerate() {
            let rpy = crate::se3::pose_rpy(p);
            assert!(
                rpy[0].abs() < 1e-9 && rpy[1].abs() < 1e-9,
                "pose {idx} bent roll/pitch: roll={} pitch={}",
                rpy[0],
                rpy[1]
            );
        }
        let final_z = backend.poses().last().unwrap().z;
        assert!(final_z.abs() < 0.75, "expected Z drift reduced, got {final_z:.3}m");
    }

    // Identical geometry on Floor 2 (z=3.5m) above Floor 1 (z=0.0m) must never collapse floors.
    #[test]
    fn floor_gate_blocks_collapse() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.radius_m = 15.0;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 3;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        for i in 0..10 {
            let pose = LtMapOptPose { x: i as f64 * 0.4, z: 0.0, ..Default::default() };
            backend
                .append(1.0 + i as f64 * 2.0, pose, &make_hall_at_z(pose, 0.0), false, None)
                .expect("floor1");
        }
        for k in 0..10 {
            let pose = LtMapOptPose { x: 3.6 - k as f64 * 0.4, z: 3.5, ..Default::default() };
            backend
                .append(60.0 + k as f64 * 2.0, pose, &make_hall_at_z(pose, 3.5), false, None)
                .expect("floor2");
        }

        assert_eq!(backend.loops(), 0, "Floor 2 must never close onto Floor 1");
        for &p in &backend.poses()[10..] {
            assert!((p.z - 3.5).abs() < 1e-6, "Floor 2 height pulled to {}", p.z);
        }
    }

    // Loop cooldown prevents 1 Hz PGO storms within <5 m / <5 s and re-enables afterwards.
    #[test]
    fn cooldown_stops_pgo_storm() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 2;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        for i in 0..12 {
            let pose = LtMapOptPose { x: i as f64 * 0.4, ..Default::default() };
            backend
                .append(1.0 + i as f64 * 2.0, pose, &make_asymmetric_hall_cloud(pose), false, None)
                .expect("outbound");
        }
        // Revisit 3.6 m (< 5 m cooldown travel) at 1 Hz: only 1 loop should fire.
        for k in 0..10 {
            let pose = LtMapOptPose { x: 4.0 - k as f64 * 0.4, ..Default::default() };
            backend
                .append(60.0 + k as f64, pose, &make_asymmetric_hall_cloud(pose), false, None)
                .expect("revisit1");
        }
        assert_eq!(backend.loops(), 1, "cooldown must prevent redundant PGO storm");

        // Travel >= 6 m and >= 10 s before revisiting again so a second loop can accept.
        for k in 0..12 {
            let pose = LtMapOptPose { x: 0.4 + k as f64 * 0.5, ..Default::default() };
            backend
                .append(80.0 + k as f64 * 2.0, pose, &make_asymmetric_hall_cloud(pose), false, None)
                .expect("excursion");
        }
        for k in 0..8 {
            let pose = LtMapOptPose { x: 5.5 - k as f64 * 0.6, ..Default::default() };
            backend
                .append(110.0 + k as f64 * 2.0, pose, &make_asymmetric_hall_cloud(pose), false, None)
                .expect("revisit2");
        }
        assert!(backend.loops() >= 2, "expected second loop after cooldown elapsed");
    }

    // 4% newly visible outdoor background points at 35 m must not reject valid loops.
    #[test]
    fn outdoor_outliers_still_close() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 2;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        for i in 0..12 {
            let pose = LtMapOptPose { x: i as f64 * 0.4, ..Default::default() };
            backend
                .append(1.0 + i as f64 * 2.0, pose, &make_asymmetric_hall_cloud(pose), false, None)
                .expect("outbound");
        }
        for k in 0..10 {
            let truth = LtMapOptPose { x: 4.0 - k as f64 * 0.4, ..Default::default() };
            let odom = LtMapOptPose { x: truth.x + 0.15, ..truth };
            let mut cloud = make_asymmetric_hall_cloud(truth);
            // Inject ~4% far outdoor background points at 35 m range.
            for j in 0..60 {
                let ang = (j as f64) * 0.10;
                cloud.push(LtMapOptPoint {
                    x: (35.0 * ang.cos()) as f32,
                    y: (35.0 * ang.sin()) as f32,
                    z: 2.0 + (j % 5) as f32 * 0.5,
                    intensity: 1.0,
                });
            }
            backend
                .append(60.0 + k as f64 * 2.0, odom, &cloud, false, None)
                .expect("revisit");
        }
        assert!(
            backend.loops() > 0,
            "truncated inlier RMSE must accept valid loop despite 35 m outdoor outliers"
        );
    }

    // Opposite-heading revisit with 20 deg yaw drift must initialize via descriptor and close.
    #[test]
    fn yaw_drift_opposite_heading() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 3;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        let total = 22usize;
        let max_yaw_drift = 20.0_f64.to_radians();
        for i in 0..12 {
            let x = i as f64 * 0.4;
            let frac = i as f64 / (total as f64);
            let truth = LtMapOptPose { x, ..Default::default() };
            let odom = crate::se3::pose_with_rpy(truth, 0.0, 0.0, max_yaw_drift * frac);
            backend
                .append(1.0 + i as f64 * 2.0, odom, &make_asymmetric_hall_cloud(truth), false, None)
                .expect("outbound");
        }
        let mut last_truth = LtMapOptPose::identity();
        for k in 0..10 {
            let x = 4.0 - k as f64 * 0.4;
            let frac = (12 + k) as f64 / (total as f64);
            let truth = crate::se3::pose_with_rpy(
                LtMapOptPose { x, ..Default::default() },
                0.0,
                0.0,
                std::f64::consts::PI,
            );
            let odom = crate::se3::pose_with_rpy(
                LtMapOptPose { x, ..Default::default() },
                0.0,
                0.0,
                std::f64::consts::PI + max_yaw_drift * frac,
            );
            last_truth = truth;
            backend
                .append(60.0 + k as f64 * 2.0, odom, &make_asymmetric_hall_cloud(truth), false, None)
                .expect("revisit");
        }
        assert!(
            backend.loops() > 0,
            "descriptor yaw init must close opposite-heading 20-deg yaw-drifted revisit"
        );
        let final_pose = *backend.poses().last().unwrap();
        let yaw_err = crate::se3::pose_yaw_difference(final_pose, last_truth);
        assert!(
            yaw_err < max_yaw_drift - 0.05,
            "expected loop closure to reduce 20 deg yaw drift, remaining err={:.3} rad",
            yaw_err
        );
    }

    // Featureless corridor (parallel walls + floor, no X constraint) must fail observability gate.
    #[test]
    fn corridor_degeneracy_rejected() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 2;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        for i in 0..12 {
            let pose = LtMapOptPose { x: i as f64 * 0.4, ..Default::default() };
            backend
                .append(
                    1.0 + i as f64 * 2.0,
                    pose,
                    &make_featureless_corridor_cloud(pose),
                    false,
                    None,
                )
                .expect("outbound");
        }
        for k in 0..10 {
            let pose = LtMapOptPose { x: 4.0 - k as f64 * 0.4, ..Default::default() };
            backend
                .append(
                    60.0 + k as f64 * 2.0,
                    pose,
                    &make_featureless_corridor_cloud(pose),
                    false,
                    None,
                )
                .expect("revisit");
        }
        assert_eq!(
            backend.loops(),
            0,
            "featureless corridor must be rejected by point-to-plane observability gate"
        );
    }

    // Orthogonal crossing targeting the same intersection anchor must confirm via source baseline.
    #[test]
    fn orthogonal_crossing_confirms() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 2;
        cfg.confirm_distance_m = 1.0;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        // Outbound north along x=2, y=-2..+2.
        for i in 0..9 {
            let pose = LtMapOptPose {
                x: 2.0,
                y: -2.0 + i as f64 * 0.5,
                ..Default::default()
            };
            backend
                .append(1.0 + i as f64 * 2.0, pose, &make_asymmetric_hall_cloud(pose), false, None)
                .expect("north");
        }
        // Orthogonal east crossing along y=0, x=0.5..3.5 matching the single intersection anchor.
        for k in 0..8 {
            let pose = crate::se3::pose_with_rpy(
                LtMapOptPose {
                    x: 0.5 + k as f64 * 0.45,
                    y: 0.0,
                    ..Default::default()
                },
                0.0,
                0.0,
                std::f64::consts::FRAC_PI_2,
            );
            backend
                .append(60.0 + k as f64 * 2.0, pose, &make_asymmetric_hall_cloud(pose), false, None)
                .expect("east");
        }
        assert!(
            backend.loops() > 0,
            "orthogonal crossing with ||source_delta|| >= confirm_distance_m must confirm"
        );
    }

    // Rejected-cluster cooldown skips redundant submap ICP for kf_j +/- 3 across the next 3
    // keyframes (<2 m travel) while still accepting the true loop once the robot arrives.
    #[test]
    fn reject_cooldown_skips_icp() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.radius_m = 15.0;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 2;
        cfg.confirm_distance_m = 1.0;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        // 4 outbound keyframes (0..=3) inside the hall so every anchor is within +/-3 of kf 3.
        for i in 0..4 {
            let pose = LtMapOptPose {
                x: i as f64 * 0.4,
                ..Default::default()
            };
            backend
                .append(
                    1.0 + i as f64 * 2.0,
                    pose,
                    &make_asymmetric_hall_cloud(pose),
                    false,
                    None,
                )
                .expect("outbound");
        }

        // Partially similar cloud (~5 m away, inside max_xy_m=7.5 m): keeps the floor and
        // coarse layout so descriptor cosine similarity passes >=0.45, while alternating wall
        // offsets (+/-0.9 m) force fine ICP to fail fitness/overlap and arm cluster cooldown.
        let mut warped_cloud = make_asymmetric_hall_cloud(LtMapOptPose {
            x: 1.2,
            ..Default::default()
        });
        for (idx, pt) in warped_cloud.iter_mut().enumerate() {
            if pt.z > 0.1 {
                let sign = if idx % 2 == 0 { 1.0_f32 } else { -1.0_f32 };
                pt.x += 0.9 * sign;
                pt.y += 0.9 * sign;
            }
        }

        let first_rej = backend
            .append(
                40.0,
                LtMapOptPose { x: 6.0, ..Default::default() },
                &warped_cloud,
                false,
                None,
            )
            .expect("distant reject");
        assert!(
            matches!(
                first_rej.reason_code,
                LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED
                    | LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED
            ),
            "expected fitness/overlap rejection, got {}",
            first_rej.reason_code
        );
        assert_eq!(first_rej.verified_candidates, 1);
        assert!(backend.frames[3].cached_desc.is_some());

        // Next 3 keyframes move 0.4 m each (total 1.2 m < 2.0 m): kf 0..=3 are in cooldown,
        // so submap ICP must not re-run.
        for k in 1..=3 {
            let skipped = backend
                .append(
                    40.0 + k as f64,
                    LtMapOptPose {
                        x: 6.0 - k as f64 * 0.4,
                        ..Default::default()
                    },
                    &warped_cloud,
                    false,
                    None,
                )
                .expect("cooldown frame");
            assert_eq!(
                skipped.verified_candidates, 0,
                "cooldown frame {k} must skip redundant submap ICP"
            );
            assert_eq!(skipped.reason_code, LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE);
        }

        // Drive back to the true revisit point (>2 m travel clears cooldown) and confirm loop.
        for k in 0..10 {
            let x = 2.8 - k as f64 * 0.4;
            let truth = LtMapOptPose { x, ..Default::default() };
            let odom = LtMapOptPose {
                x: x + 0.20,
                ..Default::default()
            };
            backend
                .append(
                    45.0 + k as f64,
                    odom,
                    &make_asymmetric_hall_cloud(truth),
                    false,
                    None,
                )
                .expect("arrive revisit");
        }
        assert!(
            backend.loops() > 0,
            "true loop closure must still accept once robot arrives at revisit point"
        );
    }

    // Dissimilar distant geometry inside radius_m must be rejected by cached descriptor cosine
    // similarity before building any full submap or running ICP.
    #[test]
    fn descriptor_gate_skips_mismatch() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.radius_m = 15.0;
        cfg.min_time_s = 30.0;
        cfg.submap_half_window = 2;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        for i in 0..4 {
            let pose = LtMapOptPose {
                x: i as f64 * 0.4,
                ..Default::default()
            };
            backend
                .append(
                    1.0 + i as f64 * 2.0,
                    pose,
                    &make_asymmetric_hall_cloud(pose),
                    false,
                    None,
                )
                .expect("outbound");
        }

        // Distant elevated ring at r ~ 20 m, z in [3.2, 4.8] m: >= 300 voxels, disjoint from
        // the hall's near-range floor/walls so descriptor cosine similarity stays well below 0.45.
        let mut disjoint_cloud = Vec::with_capacity(900);
        for ia in 0..90 {
            let ang = (ia as f64) * std::f64::consts::TAU / 90.0;
            for ir in 0..3 {
                let r = 19.0 + ir as f64 * 0.6;
                for iz in 0..4 {
                    disjoint_cloud.push(LtMapOptPoint {
                        x: (r * ang.cos()) as f32,
                        y: (r * ang.sin()) as f32,
                        z: (3.2 + iz as f64 * 0.45) as f32,
                        intensity: 1.0,
                    });
                }
            }
        }
        for k in 0..4 {
            let res = backend
                .append(
                    60.0 + k as f64 * 2.0,
                    LtMapOptPose {
                        x: 8.0 - k as f64 * 0.5,
                        ..Default::default()
                    },
                    &disjoint_cloud,
                    false,
                    None,
                )
                .expect("mismatch");
            assert_eq!(
                res.verified_candidates, 0,
                "descriptor similarity gate must reject dissimilar frame {k} before ICP"
            );
            assert_eq!(res.reason_code, LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE);
        }
        assert!(backend.frames[3].cached_desc.is_some());
    }

    // Same-session 90 deg / 180 deg perceptual aliasing and short-arc large XY jumps must be
    // rejected while preserving legitimate small-drift revisits.
    #[test]
    fn same_session_alias_rejected() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.3;
        cfg.correspondence_m = 1.5;
        cfg.inlier_distance_m = 0.4;
        cfg.radius_m = 15.0;
        cfg.min_time_s = 12.0;
        cfg.submap_half_window = 3;

        let mut backend = OnlineBackend::new(cfg).expect("backend");
        for i in 0..8 {
            let truth = LtMapOptPose {
                x: i as f64 * 0.5,
                ..Default::default()
            };
            backend
                .append(
                    1.0 + i as f64 * 1.0,
                    truth,
                    &make_asymmetric_hall_cloud(truth),
                    false,
                    None,
                )
                .expect("outbound");
        }

        // Feed the exact same hall geometry rotated by 90 deg yaw (aliased T-junction)
        // in the same session: descriptor + fine ICP would otherwise find a high-overlap
        // 90 deg yaw match and twist the map.
        for k in 0..8 {
            let truth = LtMapOptPose {
                x: 3.5 - k as f64 * 0.4,
                ..Default::default()
            };
            let aliased_odom = crate::se3::pose_with_rpy(
                truth,
                0.0,
                0.0,
                std::f64::consts::FRAC_PI_2,
            );
            backend
                .append(
                    30.0 + k as f64 * 1.0,
                    aliased_odom,
                    &make_asymmetric_hall_cloud(truth),
                    false,
                    None,
                )
                .expect("aliased 90 deg");
        }
        assert_eq!(
            backend.loops(),
            0,
            "same-session 90 deg yaw alias must be rejected"
        );
    }

    // Exhausting max_iterations without meeting transformation/MSE tolerances must report non-convergence.
    #[test]
    fn icp_max_iter_not_converged() {
        let mut target = Vec::new();
        for i in 0..20 {
            target.push(LtMapOptPoint {
                x: i as f32 * 0.25,
                y: 0.0,
                z: 0.0,
                intensity: 1.0,
            });
            target.push(LtMapOptPoint {
                x: 0.0,
                y: i as f32 * 0.25,
                z: 0.0,
                intensity: 1.0,
            });
            target.push(LtMapOptPoint {
                x: 0.0,
                y: 0.0,
                z: i as f32 * 0.25,
                intensity: 1.0,
            });
        }
        // Shift source by 0.6 m so a single Kabsch iteration makes progress but cannot converge in 1 step.
        let source: Vec<LtMapOptPoint> = target
            .iter()
            .map(|p| LtMapOptPoint {
                x: p.x + 0.6,
                y: p.y + 0.4,
                z: p.z,
                intensity: p.intensity,
            })
            .collect();
        let tree = FlatKdTree::build(&target);
        let (converged, _, _) =
            run_point_to_point_svd_icp(&source, &target, &tree, mat3_identity(), [0.0; 3], 4.0, 1);
        assert!(
            !converged,
            "ICP hitting max_iterations without convergence tolerance must return false"
        );
    }

    // Online Cauchy-robust RTK priors must pin a 250 m drifted open-loop trajectory to <0.15 m
    // while rejecting a 15 m multipath outlier spike.
    #[test]
    fn online_rtk_pins_open_loop_drift() {
        let mut cfg = LtMapOptOnlineConfig::default();
        cfg.voxel_m = 0.4;
        cfg.min_time_s = 1000.0;
        let mut backend = OnlineBackend::new(cfg).expect("backend");
        let cloud = make_asymmetric_hall_cloud(LtMapOptPose::identity());

        let n = 50usize;
        let mut opts_ran = 0usize;
        let mut truths = Vec::with_capacity(n);
        for i in 0..n {
            let x = i as f64 * 5.0; // 245 m open-loop outdoor road
            let truth = LtMapOptPose { x, ..Default::default() };
            truths.push(truth);
            let frac = i as f64 / ((n - 1) as f64);
            // 6.0 m lateral + 1.5 m vertical accumulated LIO drift
            let odom = LtMapOptPose {
                x,
                y: 6.0 * frac * frac,
                z: 1.5 * frac,
                ..Default::default()
            };
            backend
                .append(1.0 + i as f64 * 2.0, odom, &cloud, false, None)
                .expect("append");
            if i > 0 && i % 3 == 0 {
                // Inject one severe 15 m multipath spike at keyframe 24 to verify Cauchy robustness.
                let gnss_pos = if i == 24 {
                    [x, 15.0, 4.0]
                } else {
                    [x, 0.0, 0.0]
                };
                if backend.attach_gnss_prior(i, gnss_pos, 0.05, 0.10, None) {
                    opts_ran += 1;
                }
            }
        }
        assert!(opts_ran >= 3, "expected periodic online GNSS PGO solves, got {opts_ran}");
        let end_pose = *backend.poses().last().unwrap();
        let end_err = pose_translation_distance(end_pose, *truths.last().unwrap());
        let spike_err = pose_translation_distance(backend.poses()[24], truths[24]);
        assert!(
            end_err < 0.15,
            "online RTK PGO must pin 6 m open-loop drift to <0.15 m, got {end_err:.3} m"
        );
        assert!(
            spike_err < 0.35,
            "Cauchy kernel must reject 15 m multipath spike, got spike_err={spike_err:.3} m"
        );
    }

    // 6-byte quantized body storage must cut RAM >60% vs 16-byte LtMapOptPoint with <=1.25 mm error.
    #[test]
    fn quantized_storage_saves_ram() {
        assert_eq!(std::mem::size_of::<QuantizedBodyPoint>(), 6);
        let mut pts = Vec::new();
        for i in 0..400 {
            let a = i as f32 * 0.13;
            let r = 2.0 + (i % 40) as f32 * 1.1; // up to ~45 m
            pts.push(LtMapOptPoint {
                x: r * a.cos(),
                y: r * a.sin(),
                z: -1.5 + (i % 15) as f32 * 0.4,
                intensity: 10.0,
            });
        }
        let mut backend = OnlineBackend::new(LtMapOptOnlineConfig::default()).unwrap();
        backend
            .append(1.0, LtMapOptPose::identity(), &pts, false, None)
            .unwrap();
        let mut out = Vec::new();
        assert!(backend.copy_frame_filtered(0, &mut out));
        let raw_bytes = out.len() * std::mem::size_of::<LtMapOptPoint>();
        let quant_bytes = backend.filtered_point_bytes();
        assert!(
            quant_bytes * 100 <= raw_bytes * 42,
            "expected >58% RAM reduction: quant={quant_bytes} raw={raw_bytes}"
        );
        // Round-trip precision check across 80 m range.
        for &p in &[
            LtMapOptPoint { x: 0.1234, y: -44.8761, z: 12.3456, intensity: 0.0 },
            LtMapOptPoint { x: -79.5, y: 78.25, z: -2.999, intensity: 0.0 },
        ] {
            let rt = QuantizedBodyPoint::from_point(p).to_point();
            assert!((rt.x - p.x).abs() <= BODY_QUANT_STEP_M * 0.5 + 1e-6);
            assert!((rt.y - p.y).abs() <= BODY_QUANT_STEP_M * 0.5 + 1e-6);
            assert!((rt.z - p.z).abs() <= BODY_QUANT_STEP_M * 0.5 + 1e-6);
        }
    }

    // Online decoupled GNSS adaptation must shield against a post-outage degraded canopy burst
    // while keeping clean open-sky and post-outage open-sky clusters tightly pinned.
    #[test]
    fn online_gnss_adapts_canopy_burst() {
        let mut backend = OnlineBackend::new(LtMapOptOnlineConfig::default()).unwrap();
        backend.set_local_window_ba_enabled(false);
        let cloud: Vec<LtMapOptPoint> = (0..12)
            .map(|k| LtMapOptPoint {
                x: (k % 4) as f32 * 1.5 - 2.0,
                y: (k / 4) as f32 * 1.5 - 1.5,
                z: 0.5,
                intensity: 1.0,
            })
            .collect();

        for i in 0..175usize {
            let x = if i < 155 {
                i as f64
            } else {
                155.0 + (i - 155) as f64 * 0.2
            };
            let odom = LtMapOptPose { x, y: 0.0, z: 0.0, ..Default::default() };
            backend
                .append(1.0 + i as f64 * 1.0, odom, &cloud, false, None)
                .unwrap();

            if i < 90 {
                backend.attach_gnss_prior(i, [x, 0.0, 0.0], 0.045, 0.09, None);
            } else if (120..125).contains(&i) {
                backend.attach_gnss_prior(i, [x, 0.01, 0.01], 0.045, 0.09, None);
            } else if (155..164).contains(&i) {
                // Degraded short canopy burst with internal Z jitter + XY/Z false-fix bias.
                let z_jit = [0.22, 0.19, 0.16, 0.24, 0.28, 0.31, 0.42, 0.56, 0.38][i - 155];
                backend.attach_gnss_prior(i, [x + 0.32, 0.30, z_jit], 0.072, 0.145, None);
            }
        }

        let err_clean = (backend.poses()[124].y.powi(2) + backend.poses()[124].z.powi(2)).sqrt();
        let err_tail_y = backend.poses()[163].y.abs();
        assert!(
            err_clean < 0.06,
            "clean post-outage cluster must stay pinned, got err={err_clean:.3}m"
        );
        assert!(
            err_tail_y < 0.28,
            "degraded canopy burst yanked online XY pose: y={err_tail_y:.3}m (pose={:?})",
            backend.poses()[163]
        );
    }

    // Online 6-DoF gravity calibration must level a 1.0 deg startup IMU tilt across a broad
    // 60 m outdoor RTK stretch and hold the subsequent 20 m GPS-denied hall flat (< 6 cm Z RMSE).
    #[test]
    fn online_gnss_levels_startup_tilt() {
        use crate::se3::pose_with_rpy;

        let mut backend = OnlineBackend::new(LtMapOptOnlineConfig::default()).unwrap();
        backend.set_local_window_ba_enabled(false);
        let cloud: Vec<LtMapOptPoint> = (0..12)
            .map(|k| LtMapOptPoint {
                x: (k % 4) as f32 * 1.5 - 2.0,
                y: (k / 4) as f32 * 1.5 - 1.5,
                z: 0.5,
                intensity: 1.0,
            })
            .collect();

        let r_tilt = pose_with_rpy(LtMapOptPose::identity(), 0.0, -1.0_f64.to_radians(), 0.0);
        for i in 0..80usize {
            let gt = LtMapOptPose {
                x: i as f64 * 1.0,
                y: 0.0,
                z: 0.0,
                ..Default::default()
            };
            let tilted_odom = compose_pose(r_tilt, gt);
            backend
                .append(1.0 + i as f64 * 0.5, tilted_odom, &cloud, false, None)
                .unwrap();
            if i < 60 {
                backend.attach_gnss_prior(i, [gt.x, gt.y, gt.z], 0.04, 0.07, None);
            }
        }
        let z_rmse_indoor = (backend.poses()[60..80]
            .iter()
            .map(|p| p.z * p.z)
            .sum::<f64>()
            / 20.0)
            .sqrt();
        assert!(
            z_rmse_indoor < 0.06,
            "online 6-DoF gravity PGO failed to level GPS-denied indoor hall: z_rmse={z_rmse_indoor:.4}m"
        );
    }

    // Small 20 m outdoor entrance yard + 60 m blind indoor cantilever must stay in 4-DoF
    // gravity-locked PGO so RTK Z noise at the doorway cannot lever-arm tilt the deep hall.
    #[test]
    fn online_gnss_blocks_cantilever_tilt() {
        let mut backend = OnlineBackend::new(LtMapOptOnlineConfig::default()).unwrap();
        backend.set_local_window_ba_enabled(false);
        let cloud: Vec<LtMapOptPoint> = (0..12)
            .map(|k| LtMapOptPoint {
                x: (k % 4) as f32 * 1.5 - 2.0,
                y: (k / 4) as f32 * 1.5 - 1.5,
                z: 0.5,
                intensity: 1.0,
            })
            .collect();

        for i in 0..80usize {
            let odom = LtMapOptPose {
                x: i as f64 * 1.0,
                y: 0.0,
                z: 0.0,
                ..Default::default()
            };
            backend
                .append(1.0 + i as f64 * 0.5, odom, &cloud, false, None)
                .unwrap();
            if i < 20 {
                // Inject 6 cm vertical slope noise across the 20 m doorway (would tilt a 60 m hall by ~18 cm).
                let z_noise = 0.003 * (i as f64);
                backend.attach_gnss_prior(i, [odom.x, 0.0, z_noise], 0.04, 0.07, None);
            }
        }
        let max_hall_z = backend.poses()[20..80]
            .iter()
            .map(|p| p.z.abs())
            .fold(0.0_f64, f64::max);
        assert!(
            max_hall_z < 0.08,
            "cantilevered hall was falsely tilted by doorway GNSS Z noise: max_z={max_hall_z:.4}m"
        );
    }
}

/// Mirrors `pipeline::gnss_supports_6dof_leveling`: unlock 6-DoF online gravity leveling
/// only when clean open-sky GNSS spans a broad baseline (`>= 40 m`) without deep blind
/// indoor cantilevers extending outside the GNSS bounding box (`max_outside <= 0.35 * diag`).
fn online_gnss_supports_6dof_leveling(
    poses: &[LtMapOptPose],
    priors: &[LtMapOptGnssPrior],
) -> bool {
    if priors.len() < 10 || poses.len() < 10 {
        return false;
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut clean_n = 0usize;
    for p in priors {
        if p.position_info[0] >= 25.0 && p.position_info[2] >= 10.0 {
            min_x = min_x.min(p.position_xyz[0]);
            max_x = max_x.max(p.position_xyz[0]);
            min_y = min_y.min(p.position_xyz[1]);
            max_y = max_y.max(p.position_xyz[1]);
            clean_n += 1;
        }
    }
    let diag = (max_x - min_x).hypot(max_y - min_y);
    if clean_n < 10 || diag < 40.0 {
        return false;
    }
    let mut max_outside = 0.0_f64;
    for p in poses {
        let ox = if p.x < min_x {
            min_x - p.x
        } else if p.x > max_x {
            p.x - max_x
        } else {
            0.0
        };
        let oy = if p.y < min_y {
            min_y - p.y
        } else if p.y > max_y {
            p.y - max_y
        } else {
            0.0
        };
        max_outside = max_outside.max(ox.hypot(oy));
    }
    max_outside <= 0.35 * diag
}

fn solve_online_6dof_gravity_pgo(
    init_poses: &[LtMapOptPose],
    gravity_ref: &[LtMapOptPose],
    pgo_edges: &[LtMapOptEdge],
    gnss_priors: &[LtMapOptGnssPrior],
    cfg: &LtMapOptPgoConfig,
    huber_k: f64,
) -> Option<Vec<LtMapOptPose>> {
    let n = init_poses.len();
    if n < 2 || gravity_ref.len() != n {
        return None;
    }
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

    // Sequential edges in 4-DoF PGO relax roll/pitch variance alongside yaw (`~0.86 deg/m`)
    // because 4-DoF locks roll/pitch; restore physical 200 Hz IMU roll/pitch stiffness
    // (`sigma_rp <= 0.18 deg/kf`) for 6-DoF sequential edges while preserving yaw/XYZ & loop edges.
    let edges_6dof: Vec<LtMapOptEdge> = pgo_edges
        .iter()
        .map(|e| {
            let mut edge = *e;
            if edge.to_index == edge.from_index + 1 {
                edge.information_upper[0] = edge.information_upper[0].max(100_000.0);
                edge.information_upper[6] = edge.information_upper[6].max(100_000.0);
            }
            edge
        })
        .collect();
    let huber_edges: Vec<LtMapOptEdge> = edges_6dof
        .iter()
        .map(|e| {
            if e.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY {
                LtMapOptEdge {
                    robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
                    robust_delta: huber_k.max(3.0),
                    ..*e
                }
            } else {
                *e
            }
        })
        .collect();
    let huber15_gnss: Vec<LtMapOptGnssPrior> = gnss_priors
        .iter()
        .map(|g| LtMapOptGnssPrior {
            robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
            robust_delta: 15.0,
            ..*g
        })
        .collect();
    let huber3_gnss: Vec<LtMapOptGnssPrior> = gnss_priors
        .iter()
        .map(|g| LtMapOptGnssPrior {
            robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
            robust_delta: g.robust_delta.max(3.0),
            ..*g
        })
        .collect();

    let mut pass_cfg = *cfg;
    pass_cfg.max_iterations = cfg.max_iterations.max(60);
    let (pass0, rep0) = solve_6dof_gravity_pgo_with_priors(
        init_poses,
        &huber_edges,
        &grav_priors,
        &huber15_gnss,
        &pass_cfg,
    );
    if rep0.status != LT_MAP_OPT_PGO_OK || pass0.len() != n {
        return None;
    }
    let (pass1, rep1) = solve_6dof_gravity_pgo_with_priors(
        &pass0,
        &huber_edges,
        &grav_priors,
        &huber3_gnss,
        &pass_cfg,
    );
    if rep1.status != LT_MAP_OPT_PGO_OK || pass1.len() != n {
        return None;
    }

    // Calibrate yaw-invariant global startup IMU tilt from clean open-sky inliers.
    let mut strict_vx = Vec::new();
    let mut strict_vy = Vec::new();
    let mut loose_vx = Vec::new();
    let mut loose_vy = Vec::new();
    for gp in gnss_priors {
        let idx = gp.node_index;
        if idx >= n {
            continue;
        }
        let p = pass1[idx];
        let dz_abs = (p.z - gp.position_xyz[2]).abs();
        let err_3d = ((p.x - gp.position_xyz[0]).powi(2)
            + (p.y - gp.position_xyz[1]).powi(2)
            + dz_abs * dz_abs)
            .sqrt();
        if err_3d > 0.50 {
            continue;
        }
        let r_opt = rot_from_pose(p);
        let opt_up = [r_opt[2][0], r_opt[2][1], r_opt[2][2]];
        let v = mat3_vec(&raw_rots[idx], opt_up);
        if gp.position_info[2] >= 25.0 && err_3d <= 0.25 && dz_abs <= 0.15 {
            strict_vx.push(v[0]);
            strict_vy.push(v[1]);
        }
        loose_vx.push(v[0]);
        loose_vy.push(v[1]);
    }
    let (mut vx_s, mut vy_s) = if strict_vx.len() >= 3 {
        (strict_vx, strict_vy)
    } else {
        (loose_vx, loose_vy)
    };
    if vx_s.len() >= 3 {
        vx_s.sort_by(|a, b| a.total_cmp(b));
        vy_s.sort_by(|a, b| a.total_cmp(b));
        let mut vx = vx_s[vx_s.len() / 2];
        let mut vy = vy_s[vy_s.len() / 2];
        let max_sin = 3.0_f64.to_radians().sin();
        let h_norm = vx.hypot(vy);
        if h_norm > max_sin {
            let s = max_sin / h_norm;
            vx *= s;
            vy *= s;
        }
        let vz = (1.0 - vx * vx - vy * vy).max(1.0e-6).sqrt();
        let v_tilt_ez = [vx, vy, vz];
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

    let (solved, rep2) = solve_6dof_gravity_pgo_with_priors(
        &pass1,
        &edges_6dof,
        &grav_priors,
        gnss_priors,
        &pass_cfg,
    );
    if rep2.status != LT_MAP_OPT_PGO_OK || solved.len() != n {
        return None;
    }
    let min_cos_tilt = 4.0_f64.to_radians().cos();
    for (i, &p) in solved.iter().enumerate() {
        if !is_valid_pose(p) {
            return None;
        }
        let r = rot_from_pose(p);
        let up_s = [r[2][0], r[2][1], r[2][2]];
        let up_r = [raw_rots[i][2][0], raw_rots[i][2][1], raw_rots[i][2][2]];
        let cos_a = up_s[0] * up_r[0] + up_s[1] * up_r[1] + up_s[2] * up_r[2];
        if cos_a < min_cos_tilt {
            return None;
        }
    }
    Some(solved)
}
