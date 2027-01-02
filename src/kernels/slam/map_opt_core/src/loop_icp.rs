//! Loop-closure candidate filtering, submap voxel downsampling, directional
//! descriptors, flat KD-tree, PCA normal estimation, trimmed 4-DoF / 6-DoF
//! point-to-plane registration, Fisher/Hessian observability, inverse-consistency
//! verification, and temporal/spatial consensus.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::atomic::{AtomicUsize, Ordering as AtomicOrdering};
use std::sync::OnceLock;

use crate::pgo::{
    valid_information_upper, LtMapOptEdge, LT_MAP_OPT_KERNEL_CAUCHY, LT_MAP_OPT_KERNEL_L2,
};
use crate::se3::{
    between_poses, compose_pose, cross3, fast_map_with_capacity, gravity_body_pose,
    gravity_measurement_to_body, inverse_pose, is_valid_pose, map_gravity_pose, mat3_mul,
    mat3_vec, pack_upper_21, pose_from_rt, pose_rpy, pose_translation_distance, pose_with_rpy,
    pose_xy_distance, pose_yaw_difference, se3_adjoint, so3_exp, sym_eigen, wrap_angle,
    FastHashMap, LtMapOptPoint, LtMapOptPose, Mat4, Mat4x6, Mat6, RigidTransform, TWO_PI,
};

// ============================================================================
// Diagnostic Reason Codes (matching loop_constraints.cpp strings verbatim)
// ============================================================================

pub const REASON_NONE: u32 = 0;
pub const REASON_VERIFIED: u32 = 1;
pub const REASON_ACCEPTED: u32 = 2;
pub const REASON_INSUFFICIENT_POINTS: u32 = 3;
pub const REASON_INSUFFICIENT_CORRESPONDENCES: u32 = 4;
pub const REASON_INSUFFICIENT_TRIMMED_CORRESPONDENCES: u32 = 5;
pub const REASON_INSUFFICIENT_FINAL_INLIERS: u32 = 6;
pub const REASON_INSUFFICIENT_REFINED_INLIERS: u32 = 7;
pub const REASON_OVERLAP_GATE: u32 = 8;
pub const REASON_RESIDUAL_GATE: u32 = 9;
pub const REASON_GEOMETRY_SPAN_GATE: u32 = 10;
pub const REASON_INSUFFICIENT_PLANAR_CORRESPONDENCES: u32 = 11;
pub const REASON_POINT_TO_PLANE_RANK_GATE: u32 = 12;
pub const REASON_POINT_TO_PLANE_CONDITION_GATE: u32 = 13;
pub const REASON_INFORMATION_NOISE_OR_RANK_GATE: u32 = 14;
pub const REASON_REGISTRATION_FAILED: u32 = 15;
pub const REASON_CORRECTION_GATE: u32 = 16;
pub const REASON_REVERSE_REGISTRATION_FAILED: u32 = 17;
pub const REASON_REVERSE_OVERLAP_GATE: u32 = 18;
pub const REASON_REVERSE_RESIDUAL_GATE: u32 = 19;
pub const REASON_REVERSE_GEOMETRY_SPAN_GATE: u32 = 20;
pub const REASON_REVERSE_INSUFFICIENT_PLANAR_CORRESPONDENCES: u32 = 21;
pub const REASON_REVERSE_POINT_TO_PLANE_RANK_GATE: u32 = 22;
pub const REASON_REVERSE_POINT_TO_PLANE_CONDITION_GATE: u32 = 23;
pub const REASON_REVERSE_INFORMATION_NOISE_OR_RANK_GATE: u32 = 24;
pub const REASON_INVERSE_CONSISTENCY_GATE: u32 = 25;
pub const REASON_INVALID_GRAPH_INFORMATION: u32 = 26;
pub const REASON_CONSENSUS_GATE: u32 = 27;
pub const REASON_CONSENSUS_SUPPORT: u32 = 28;
pub const REASON_REVERSE_INSUFFICIENT_POINTS: u32 = 29;
pub const REASON_REVERSE_INSUFFICIENT_CORRESPONDENCES: u32 = 30;
pub const REASON_REVERSE_INSUFFICIENT_TRIMMED_CORRESPONDENCES: u32 = 31;
pub const REASON_REVERSE_INSUFFICIENT_FINAL_INLIERS: u32 = 32;
pub const REASON_REVERSE_INSUFFICIENT_REFINED_INLIERS: u32 = 33;

fn to_reverse_reason(code: u32) -> u32 {
    match code {
        REASON_OVERLAP_GATE => REASON_REVERSE_OVERLAP_GATE,
        REASON_RESIDUAL_GATE => REASON_REVERSE_RESIDUAL_GATE,
        REASON_GEOMETRY_SPAN_GATE => REASON_REVERSE_GEOMETRY_SPAN_GATE,
        REASON_INSUFFICIENT_PLANAR_CORRESPONDENCES => {
            REASON_REVERSE_INSUFFICIENT_PLANAR_CORRESPONDENCES
        }
        REASON_POINT_TO_PLANE_RANK_GATE => REASON_REVERSE_POINT_TO_PLANE_RANK_GATE,
        REASON_POINT_TO_PLANE_CONDITION_GATE => REASON_REVERSE_POINT_TO_PLANE_CONDITION_GATE,
        REASON_INFORMATION_NOISE_OR_RANK_GATE => REASON_REVERSE_INFORMATION_NOISE_OR_RANK_GATE,
        REASON_INSUFFICIENT_POINTS => REASON_REVERSE_INSUFFICIENT_POINTS,
        REASON_INSUFFICIENT_CORRESPONDENCES => REASON_REVERSE_INSUFFICIENT_CORRESPONDENCES,
        REASON_INSUFFICIENT_TRIMMED_CORRESPONDENCES => {
            REASON_REVERSE_INSUFFICIENT_TRIMMED_CORRESPONDENCES
        }
        REASON_INSUFFICIENT_FINAL_INLIERS => REASON_REVERSE_INSUFFICIENT_FINAL_INLIERS,
        REASON_INSUFFICIENT_REFINED_INLIERS => REASON_REVERSE_INSUFFICIENT_REFINED_INLIERS,
        _ => REASON_REVERSE_REGISTRATION_FAILED,
    }
}

// ============================================================================
// C-ABI Data Structures
// ============================================================================

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptLoopOptions {
    pub min_index_separation: usize,
    pub min_path_separation_m: f64,
    pub candidate_xy_radius_m: f64,
    pub candidate_max_abs_z_m: f64,
    pub submap_half_window: usize,
    pub voxel_size_m: f64,
    pub max_points_per_submap: usize,
    pub angular_bins: usize,
    pub radial_bins: usize,
    pub height_bins: usize,
    pub descriptor_max_radius_m: f64,
    pub descriptor_min_z_m: f64,
    pub descriptor_max_z_m: f64,
    pub descriptor_min_similarity: f64,
    pub descriptor_min_margin: f64,
    pub descriptor_min_yaw_margin: f64,
    pub yaw_hypotheses: usize,
    pub max_spatial_candidates_per_anchor: usize,
    pub max_candidates_per_anchor: usize,
    pub max_total_candidates: usize,
    pub max_correspondence_distance_m: f64,
    pub max_icp_iterations: usize,
    pub trim_fraction: f64,
    pub min_inliers: usize,
    pub min_inlier_ratio: f64,
    pub max_rmse_m: f64,
    pub max_p95_m: f64,
    pub min_xy_span_m: f64,
    pub min_z_span_m: f64,
    pub normal_radius_m: f64,
    pub normal_min_neighbors: usize,
    pub normal_max_small_to_middle_ratio: f64,
    pub normal_min_middle_to_large_ratio: f64,
    pub normal_min_middle_variance_m2: f64,
    pub min_planar_inliers: usize,
    pub min_planar_inlier_ratio: f64,
    pub min_point_to_plane_eigenvalue: f64,
    pub max_point_to_plane_condition: f64,
    pub max_correction_xy_m: f64,
    pub max_correction_z_m: f64,
    pub max_correction_yaw_rad: f64,
    pub max_inverse_translation_m: f64,
    pub max_inverse_yaw_rad: f64,
    pub min_consistent_matches: usize,
    pub consensus_anchor_tolerance: usize,
    pub consensus_step_tolerance: usize,
    pub consensus_translation_m: f64,
    pub consensus_yaw_rad: f64,
    pub require_consensus: u8,
    pub _pad: [u8; 7],
}

impl Default for LtMapOptLoopOptions {
    fn default() -> Self {
        Self {
            min_index_separation: 20,
            min_path_separation_m: 8.0,
            candidate_xy_radius_m: 6.0,
            candidate_max_abs_z_m: 4.0,
            submap_half_window: 2,
            voxel_size_m: 0.25,
            max_points_per_submap: 5000,
            angular_bins: 36,
            radial_bins: 12,
            height_bins: 8,
            descriptor_max_radius_m: 25.0,
            descriptor_min_z_m: -3.0,
            descriptor_max_z_m: 5.0,
            descriptor_min_similarity: 0.55,
            descriptor_min_margin: 0.02,
            descriptor_min_yaw_margin: 0.01,
            yaw_hypotheses: 3,
            max_spatial_candidates_per_anchor: 128,
            max_candidates_per_anchor: 3,
            max_total_candidates: 64,
            max_correspondence_distance_m: 1.2,
            max_icp_iterations: 12,
            trim_fraction: 0.70,
            min_inliers: 80,
            min_inlier_ratio: 0.25,
            max_rmse_m: 0.35,
            max_p95_m: 0.65,
            min_xy_span_m: 1.5,
            min_z_span_m: 0.25,
            normal_radius_m: 0.65,
            normal_min_neighbors: 8,
            normal_max_small_to_middle_ratio: 0.20,
            normal_min_middle_to_large_ratio: 0.05,
            normal_min_middle_variance_m2: 0.005,
            min_planar_inliers: 60,
            min_planar_inlier_ratio: 0.30,
            min_point_to_plane_eigenvalue: 0.01,
            max_point_to_plane_condition: 100.0,
            max_correction_xy_m: 3.0,
            max_correction_z_m: 2.0,
            max_correction_yaw_rad: 0.70,
            max_inverse_translation_m: 0.25,
            max_inverse_yaw_rad: 0.08,
            min_consistent_matches: 2,
            consensus_anchor_tolerance: 3,
            consensus_step_tolerance: 1,
            consensus_translation_m: 0.40,
            consensus_yaw_rad: 0.10,
            require_consensus: 1,
            _pad: [0; 7],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMapOptPlaneSample {
    pub source: [f64; 3],
    pub target: [f64; 3],
    pub normal: [f64; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptPlaneInfo {
    pub valid: u8,
    pub _pad: [u8; 7],
    pub transform: LtMapOptPose,
    pub hessian: [f64; 16],
    pub gradient: [f64; 4],
    pub rank: usize,
    pub sigma: f64,
}

impl Default for LtMapOptPlaneInfo {
    fn default() -> Self {
        Self {
            valid: 0,
            _pad: [0; 7],
            transform: LtMapOptPose::identity(),
            hessian: [0.0; 16],
            gradient: [0.0; 4],
            rank: 0,
            sigma: 0.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptCandidateDiag {
    pub from_index: usize,
    pub to_index: usize,
    pub accepted: u8,
    pub _pad: [u8; 3],
    pub reason_code: u32,
    pub descriptor_score: f64,
    pub descriptor_margin: f64,
    pub descriptor_yaw_margin: f64,
    pub yaw_hypothesis_rad: f64,
    pub source_points: usize,
    pub target_points: usize,
    pub inliers: usize,
    pub inlier_ratio: f64,
    pub rmse_m: f64,
    pub p50_m: f64,
    pub p95_m: f64,
    pub planar_inliers: usize,
    pub planar_inlier_ratio: f64,
    pub point_to_plane_eigenvalues: [f64; 4],
    pub point_to_plane_weak_mode: [f64; 4],
    pub point_to_plane_condition: f64,
    pub correction_xy_m: f64,
    pub correction_z_m: f64,
    pub correction_yaw_rad: f64,
    pub inverse_translation_error_m: f64,
    pub inverse_yaw_error_rad: f64,
    pub iterations: usize,
}

impl Default for LtMapOptCandidateDiag {
    fn default() -> Self {
        Self {
            from_index: 0,
            to_index: 0,
            accepted: 0,
            _pad: [0; 3],
            reason_code: REASON_NONE,
            descriptor_score: 0.0,
            descriptor_margin: 0.0,
            descriptor_yaw_margin: 0.0,
            yaw_hypothesis_rad: 0.0,
            source_points: 0,
            target_points: 0,
            inliers: 0,
            inlier_ratio: 0.0,
            rmse_m: -1.0,
            p50_m: -1.0,
            p95_m: -1.0,
            planar_inliers: 0,
            planar_inlier_ratio: 0.0,
            point_to_plane_eigenvalues: [0.0; 4],
            point_to_plane_weak_mode: [0.0; 4],
            point_to_plane_condition: -1.0,
            correction_xy_m: -1.0,
            correction_z_m: -1.0,
            correction_yaw_rad: -1.0,
            inverse_translation_error_m: -1.0,
            inverse_yaw_error_rad: -1.0,
            iterations: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptIcp6Config {
    pub max_correspondence_distance_m: f64,
    pub max_iterations: usize,
    pub huber_delta_m: f64,
    pub convergence_translation_m: f64,
    pub convergence_rotation_rad: f64,
    pub normal_radius_m: f64,
    pub normal_min_neighbors: usize,
    pub min_inliers: usize,
}

impl Default for LtMapOptIcp6Config {
    fn default() -> Self {
        Self {
            max_correspondence_distance_m: 1.0,
            max_iterations: 20,
            huber_delta_m: 0.2,
            convergence_translation_m: 1e-4,
            convergence_rotation_rad: 1e-4,
            normal_radius_m: 0.65,
            normal_min_neighbors: 8,
            min_inliers: 30,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMapOptIcp6Result {
    pub ok: u8,
    pub converged: u8,
    pub _pad: [u8; 6],
    pub transform: LtMapOptPose,
    pub iterations: usize,
    pub inliers: usize,
    pub inlier_ratio: f64,
    pub rmse_m: f64,
    pub information_upper: [f64; 21],
}

impl Default for LtMapOptIcp6Result {
    fn default() -> Self {
        Self {
            ok: 0,
            converged: 0,
            _pad: [0; 6],
            transform: LtMapOptPose::identity(),
            iterations: 0,
            inliers: 0,
            inlier_ratio: 0.0,
            rmse_m: -1.0,
            information_upper: [0.0; 21],
        }
    }
}

// ============================================================================
// Validation
// ============================================================================

pub fn validate_loop_options(options: &LtMapOptLoopOptions) -> Result<(), &'static str> {
    let finite_pos = |v: f64| v.is_finite() && v > 0.0;
    let finite_nonneg = |v: f64| v.is_finite() && v >= 0.0;
    let unit_interval = |v: f64| v.is_finite() && (0.0..=1.0).contains(&v);

    if options.min_index_separation == 0 || options.min_index_separation > 1_000_000 {
        return Err("min_index_separation must be positive");
    }
    if !finite_nonneg(options.min_path_separation_m)
        || options.min_path_separation_m > 100_000.0
        || !finite_pos(options.candidate_xy_radius_m)
        || options.candidate_xy_radius_m > 100.0
        || !finite_nonneg(options.candidate_max_abs_z_m)
        || options.candidate_max_abs_z_m > 50.0
    {
        return Err("candidate path/XY/Z gates must be finite and nonnegative");
    }
    if options.submap_half_window > 100
        || !finite_pos(options.voxel_size_m)
        || options.voxel_size_m < 1.0e-4
        || options.voxel_size_m > 5.0
        || options.max_points_per_submap == 0
        || options.max_points_per_submap > 100_000
    {
        return Err("submap voxel size and point budget must be positive");
    }
    if options.angular_bins < 4
        || options.angular_bins > 720
        || options.radial_bins < 2
        || options.radial_bins > 256
        || options.height_bins < 2
        || options.height_bins > 256
        || !finite_pos(options.descriptor_max_radius_m)
        || options.descriptor_max_radius_m > 200.0
        || !options.descriptor_min_z_m.is_finite()
        || !options.descriptor_max_z_m.is_finite()
        || options.descriptor_min_z_m.abs() > 100.0
        || options.descriptor_max_z_m.abs() > 100.0
        || options.descriptor_min_z_m >= options.descriptor_max_z_m
        || !unit_interval(options.descriptor_min_similarity)
        || !unit_interval(options.descriptor_min_margin)
        || !unit_interval(options.descriptor_min_yaw_margin)
    {
        return Err("descriptor dimensions, bounds, similarity, and margins are invalid");
    }
    if options.yaw_hypotheses == 0
        || options.yaw_hypotheses > 32
        || options.max_spatial_candidates_per_anchor == 0
        || options.max_spatial_candidates_per_anchor > 1024
        || options.max_candidates_per_anchor == 0
        || options.max_candidates_per_anchor > 32
        || options.max_total_candidates == 0
        || options.max_total_candidates > 4096
    {
        return Err("descriptor hypothesis and candidate budgets must be positive");
    }
    if !finite_pos(options.max_correspondence_distance_m)
        || options.max_correspondence_distance_m > 10.0
        || options.max_icp_iterations == 0
        || options.max_icp_iterations > 100
        || !finite_pos(options.trim_fraction)
        || options.trim_fraction > 1.0
        || options.min_inliers == 0
        || !unit_interval(options.min_inlier_ratio)
    {
        return Err("ICP distance, iteration, trim, and inlier gates are invalid");
    }
    if !finite_pos(options.max_rmse_m)
        || options.max_rmse_m > 10.0
        || !finite_pos(options.max_p95_m)
        || options.max_p95_m > 10.0
        || !finite_nonneg(options.min_xy_span_m)
        || !finite_nonneg(options.min_z_span_m)
    {
        return Err("registration residual and span gates are invalid");
    }
    if !finite_pos(options.normal_radius_m)
        || options.normal_radius_m > 5.0
        || options.normal_min_neighbors < 3
        || options.normal_min_neighbors > 256
        || !unit_interval(options.normal_max_small_to_middle_ratio)
        || !unit_interval(options.normal_min_middle_to_large_ratio)
        || !finite_nonneg(options.normal_min_middle_variance_m2)
        || options.normal_min_middle_variance_m2 > 25.0
        || options.min_planar_inliers == 0
        || options.min_planar_inliers > options.max_points_per_submap
        || !unit_interval(options.min_planar_inlier_ratio)
        || !finite_pos(options.min_point_to_plane_eigenvalue)
        || options.min_point_to_plane_eigenvalue > 1.0
        || !options.max_point_to_plane_condition.is_finite()
        || options.max_point_to_plane_condition < 1.0
        || options.max_point_to_plane_condition > 1.0e12
    {
        return Err("normal estimation and point-to-plane observability gates are invalid");
    }
    if !finite_nonneg(options.max_correction_xy_m)
        || !finite_nonneg(options.max_correction_z_m)
        || !finite_nonneg(options.max_correction_yaw_rad)
        || !finite_nonneg(options.max_inverse_translation_m)
        || !finite_nonneg(options.max_inverse_yaw_rad)
    {
        return Err("correction and inverse-consistency gates must be finite and nonnegative");
    }
    if options.min_consistent_matches == 0
        || (options.require_consensus != 0 && options.min_consistent_matches < 2)
        || options.consensus_anchor_tolerance == 0
        || options.consensus_step_tolerance > options.consensus_anchor_tolerance
        || !finite_nonneg(options.consensus_translation_m)
        || !finite_nonneg(options.consensus_yaw_rad)
    {
        return Err("consensus support, step, translation, and yaw gates are invalid");
    }
    Ok(())
}

pub fn validate_keyframes(poses: &[LtMapOptPose]) -> Result<(), String> {
    for (index, &pose) in poses.iter().enumerate() {
        if !pose.x.is_finite()
            || !pose.y.is_finite()
            || !pose.z.is_finite()
            || !pose.qw.is_finite()
            || !pose.qx.is_finite()
            || !pose.qy.is_finite()
            || !pose.qz.is_finite()
        {
            return Err(format!("keyframe {index} has a non-finite pose"));
        }
        if !is_valid_pose(pose) {
            return Err(format!("keyframe {index} has an invalid quaternion norm"));
        }
    }
    Ok(())
}

// ============================================================================
// Deterministic Voxel Downsampling & Gravity Alignment
// ============================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct VoxelKey {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[inline]
pub fn voxel_key(x: f64, y: f64, z: f64, resolution: f64) -> VoxelKey {
    let safe_res = resolution.max(1.0e-6);
    VoxelKey {
        x: (x / safe_res).floor() as i32,
        y: (y / safe_res).floor() as i32,
        z: (z / safe_res).floor() as i32,
    }
}

// Livox Mid-360 encodes diffuse Lambertian targets in 0..=150 and specular/retroreflective
// returns in 151..=255; threshold strictly above 150 to avoid biasing diffuse white walls.
const SPECULAR_GLASS_INTENSITY: f32 = 155.0;

#[derive(Clone, Copy)]
struct VoxelAccum {
    x: f64,
    y: f64,
    z: f64,
    intensity: f64,
    max_intensity: f32,
    peak_x: f32,
    peak_y: f32,
    peak_z: f32,
    count: usize,
}

impl Default for VoxelAccum {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            intensity: 0.0,
            max_intensity: f32::NEG_INFINITY,
            peak_x: 0.0,
            peak_y: 0.0,
            peak_z: 0.0,
            count: 0,
        }
    }
}

/// Deterministic voxel centroid downsampling matching `loop_constraints.cpp::voxel_downsample`,
/// while preserving narrow specular Fresnel glass peaks (`intensity >= 155`) without mean dilution.
pub fn voxel_downsample(
    input: &[LtMapOptPoint],
    resolution: f64,
    max_points: usize,
) -> Vec<LtMapOptPoint> {
    let init_cap = (input.len() / 2).min(max_points.saturating_mul(2).max(64)).max(64);
    // Keep hash table compact (VoxelKey -> dense u32 slot) and sort 16B (key, idx) pairs.
    let mut voxel_ids: FastHashMap<VoxelKey, u32> = fast_map_with_capacity(init_cap);
    let mut accums: Vec<VoxelAccum> = Vec::with_capacity(init_cap);
    let mut ordered: Vec<(VoxelKey, u32)> = Vec::with_capacity(init_cap);
    let safe_res = resolution.max(1.0e-6);
    for &p in input {
        if !p.is_finite() {
            continue;
        }
        let key = VoxelKey {
            x: (p.x as f64 / safe_res).floor() as i32,
            y: (p.y as f64 / safe_res).floor() as i32,
            z: (p.z as f64 / safe_res).floor() as i32,
        };
        let slot = match voxel_ids.entry(key) {
            std::collections::hash_map::Entry::Occupied(e) => *e.get() as usize,
            std::collections::hash_map::Entry::Vacant(e) => {
                let id = accums.len() as u32;
                e.insert(id);
                accums.push(VoxelAccum::default());
                ordered.push((key, id));
                id as usize
            }
        };
        let acc = &mut accums[slot];
        acc.x += p.x as f64;
        acc.y += p.y as f64;
        acc.z += p.z as f64;
        acc.intensity += p.intensity as f64;
        if p.intensity > acc.max_intensity {
            acc.max_intensity = p.intensity;
            acc.peak_x = p.x;
            acc.peak_y = p.y;
            acc.peak_z = p.z;
        }
        acc.count += 1;
    }

    ordered.sort_unstable_by(|a, b| a.0.cmp(&b.0));

    let emit = |acc: VoxelAccum| -> LtMapOptPoint {
        if acc.max_intensity >= SPECULAR_GLASS_INTENSITY {
            LtMapOptPoint {
                x: acc.peak_x,
                y: acc.peak_y,
                z: acc.peak_z,
                intensity: acc.max_intensity,
            }
        } else {
            let scale = 1.0 / (acc.count as f64);
            LtMapOptPoint {
                x: (acc.x * scale) as f32,
                y: (acc.y * scale) as f32,
                z: (acc.z * scale) as f32,
                intensity: (acc.intensity * scale) as f32,
            }
        }
    };

    let limit = max_points.max(1);
    let stride = if ordered.len() <= limit {
        1
    } else {
        ((ordered.len() as f64) / (limit as f64)).ceil() as usize
    };
    let mut output = Vec::with_capacity(limit.min(ordered.len()));
    if stride == 1 {
        for &(_, id) in ordered.iter().take(limit) {
            let acc = accums[id as usize];
            if acc.count > 0 {
                output.push(emit(acc));
            }
        }
    } else {
        // Retain off-stride specular Fresnel glass voxels first so thinning never drops them.
        let mut idx = 0usize;
        while idx < ordered.len() && output.len() < limit {
            let acc = accums[ordered[idx].1 as usize];
            if acc.count > 0 {
                output.push(emit(acc));
            }
            idx += stride;
        }
        for (pos, &(_, id)) in ordered.iter().enumerate() {
            if output.len() >= limit {
                break;
            }
            if pos % stride == 0 {
                continue;
            }
            let acc = accums[id as usize];
            if acc.count > 0 && acc.max_intensity >= SPECULAR_GLASS_INTENSITY {
                output.push(emit(acc));
            }
        }
    }
    output
}

pub(crate) fn stride_points(points: &[LtMapOptPoint], max_points: usize) -> Vec<LtMapOptPoint> {
    let limit = max_points.max(1);
    if points.len() <= limit {
        return points.to_vec();
    }
    let stride = ((points.len() as f64) / (limit as f64)).ceil() as usize;
    let mut out = Vec::with_capacity(limit);
    let mut idx = 0usize;
    while idx < points.len() && out.len() < limit {
        out.push(points[idx]);
        idx += stride;
    }
    out
}

pub fn gravity_aligned_cloud(
    body_cloud: &[LtMapOptPoint],
    map_body: LtMapOptPose,
) -> Vec<LtMapOptPoint> {
    let tf = RigidTransform::from_pose(gravity_body_pose(map_body));
    body_cloud.iter().map(|&p| tf.apply_point(p)).collect()
}

pub(crate) fn build_submap_unstrided(
    body_clouds: &[&[LtMapOptPoint]],
    poses: &[LtMapOptPose],
    anchor: usize,
    options: &LtMapOptLoopOptions,
) -> Vec<LtMapOptPoint> {
    if poses.is_empty() || anchor >= poses.len() {
        return Vec::new();
    }
    let begin = anchor.saturating_sub(options.submap_half_window);
    let end = (anchor + options.submap_half_window).min(poses.len() - 1);
    let mut accumulated = Vec::new();
    for index in begin..=end {
        let tf = RigidTransform::from_pose(between_poses(poses[anchor], poses[index]));
        let cloud = body_clouds[index];
        accumulated.reserve(cloud.len());
        for &p in cloud {
            if p.is_finite() {
                accumulated.push(tf.apply_point(p));
            }
        }
    }
    voxel_downsample(&accumulated, options.voxel_size_m, usize::MAX)
}

pub fn build_submap_cached(
    body_clouds: &[&[LtMapOptPoint]],
    poses: &[LtMapOptPose],
    anchor: usize,
    options: &LtMapOptLoopOptions,
) -> Vec<LtMapOptPoint> {
    let dense = build_submap_unstrided(body_clouds, poses, anchor, options);
    stride_points(&dense, options.max_points_per_submap)
}

// ============================================================================
// Exact Flat KD-Tree (Deterministic Tie-Breaking Matching PointKdTree)
// ============================================================================

#[derive(Clone, Copy)]
struct KdPoint {
    x: f32,
    y: f32,
    z: f32,
    original_index: u32,
}

#[derive(Clone, Copy, Default)]
struct KdNode {
    split_value: f32,
    left_or_start: u32,
    right_or_end: u32,
    axis: u8, // 0:x, 1:y, 2:z, 3:leaf
}

pub struct FlatKdTree {
    points: Vec<KdPoint>,
    nodes: Vec<KdNode>,
}

impl FlatKdTree {
    pub fn build(cloud: &[LtMapOptPoint]) -> Self {
        let mut points = Vec::with_capacity(cloud.len());
        for (i, &p) in cloud.iter().enumerate() {
            if p.is_finite() {
                points.push(KdPoint {
                    x: p.x,
                    y: p.y,
                    z: p.z,
                    original_index: i as u32,
                });
            }
        }
        let mut tree = Self {
            points,
            nodes: Vec::new(),
        };
        if !tree.points.is_empty() {
            let cap = (tree.points.len() / 8 + 1).max(1);
            tree.nodes.reserve(cap);
            let n = tree.points.len() as u32;
            tree.build_node(0, n);
        }
        tree
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.points.len()
    }

    fn build_node(&mut self, begin: u32, end: u32) -> u32 {
        let node_index = self.nodes.len() as u32;
        self.nodes.push(KdNode::default());
        const LEAF_SIZE: u32 = 16;
        if end - begin <= LEAF_SIZE {
            self.nodes[node_index as usize] = KdNode {
                split_value: 0.0,
                left_or_start: begin,
                right_or_end: end,
                axis: 3,
            };
            return node_index;
        }
        let b = begin as usize;
        let e = end as usize;
        let mut min_x = self.points[b].x;
        let mut max_x = min_x;
        let mut min_y = self.points[b].y;
        let mut max_y = min_y;
        let mut min_z = self.points[b].z;
        let mut max_z = min_z;
        for p in &self.points[(b + 1)..e] {
            if p.x < min_x {
                min_x = p.x;
            } else if p.x > max_x {
                max_x = p.x;
            }
            if p.y < min_y {
                min_y = p.y;
            } else if p.y > max_y {
                max_y = p.y;
            }
            if p.z < min_z {
                min_z = p.z;
            } else if p.z > max_z {
                max_z = p.z;
            }
        }
        let span_x = (max_x as f64) - (min_x as f64);
        let span_y = (max_y as f64) - (min_y as f64);
        let span_z = (max_z as f64) - (min_z as f64);
        let axis: u8 = if span_x >= span_y && span_x >= span_z {
            0
        } else if span_y >= span_z {
            1
        } else {
            2
        };
        let mid_rel = (e - b) / 2;
        let axis_val = |p: &KdPoint| match axis {
            0 => p.x,
            1 => p.y,
            _ => p.z,
        };
        self.points[b..e].select_nth_unstable_by(mid_rel, |lhs, rhs| {
            let a = axis_val(lhs);
            let b_val = axis_val(rhs);
            match a.total_cmp(&b_val) {
                Ordering::Equal => lhs.original_index.cmp(&rhs.original_index),
                other => other,
            }
        });
        let mid = begin + (mid_rel as u32);
        let split_value = axis_val(&self.points[mid as usize]);
        let left = self.build_node(begin, mid);
        let right = self.build_node(mid, end);
        self.nodes[node_index as usize] = KdNode {
            split_value,
            left_or_start: left,
            right_or_end: right,
            axis,
        };
        node_index
    }

    /// Exact nearest neighbor for an `[f64; 3]` query with either strict (`<`) or
    /// inclusive (`<=`) squared-distance gate, using a stack-allocated traversal buffer.
    pub fn nearest_xyz(
        &self,
        q: [f64; 3],
        max_distance_sq: f64,
        inclusive: bool,
    ) -> Option<(usize, f64)> {
        if self.nodes.is_empty()
            || !q[0].is_finite()
            || !q[1].is_finite()
            || !q[2].is_finite()
            || (inclusive && !(max_distance_sq >= 0.0))
            || (!inclusive && !(max_distance_sq > 0.0))
        {
            return None;
        }
        let mut best_d2 = max_distance_sq;
        let mut best_idx = 0usize;
        let mut found = false;

        let mut stack_buf = [(0u32, 0.0_f64); 64];
        let mut stack_len = 0usize;
        let mut overflow: Vec<(u32, f64)> = Vec::new();
        let mut curr = 0u32;
        loop {
            let node = self.nodes[curr as usize];
            if node.axis == 3 {
                let start = node.left_or_start as usize;
                let end = node.right_or_end as usize;
                for p in &self.points[start..end] {
                    let dx = (p.x as f64) - q[0];
                    let dy = (p.y as f64) - q[1];
                    let dz = (p.z as f64) - q[2];
                    let d2 = dx * dx + dy * dy + dz * dz;
                    let orig = p.original_index as usize;
                    let better = if found {
                        d2 < best_d2 || (d2 == best_d2 && orig < best_idx)
                    } else if inclusive {
                        d2 <= best_d2
                    } else {
                        d2 < best_d2
                    };
                    if better {
                        best_d2 = d2;
                        best_idx = orig;
                        found = true;
                    }
                }
                let mut has_next = false;
                loop {
                    let popped = if let Some(item) = overflow.pop() {
                        Some(item)
                    } else if stack_len > 0 {
                        stack_len -= 1;
                        Some(stack_buf[stack_len])
                    } else {
                        None
                    };
                    let Some((node_id, min_d2)) = popped else {
                        break;
                    };
                    let visit = if found || inclusive {
                        min_d2 <= best_d2
                    } else {
                        min_d2 < best_d2
                    };
                    if visit {
                        curr = node_id;
                        has_next = true;
                        break;
                    }
                }
                if !has_next {
                    break;
                }
            } else {
                let diff = q[node.axis as usize] - (node.split_value as f64);
                let plane_d2 = diff * diff;
                let (near_child, far_child) = if diff < 0.0 {
                    (node.left_or_start, node.right_or_end)
                } else {
                    (node.right_or_end, node.left_or_start)
                };
                let push_far = if found || inclusive {
                    plane_d2 <= best_d2
                } else {
                    plane_d2 < best_d2
                };
                if push_far {
                    if stack_len < stack_buf.len() {
                        stack_buf[stack_len] = (far_child, plane_d2);
                        stack_len += 1;
                    } else {
                        overflow.push((far_child, plane_d2));
                    }
                }
                curr = near_child;
            }
        }
        if found {
            Some((best_idx, best_d2))
        } else {
            None
        }
    }

    /// Exact nearest neighbor with strict `distance_sq < max_distance_sq`,
    /// breaking ties in favor of the smallest `original_index`.
    pub fn nearest_within_strict(
        &self,
        query: LtMapOptPoint,
        max_distance_sq: f64,
    ) -> Option<(usize, f64)> {
        self.nearest_xyz([query.x as f64, query.y as f64, query.z as f64], max_distance_sq, false)
    }

    /// All original point indices with `distance_sq <= radius_squared`.
    pub fn radius_search(
        &self,
        query: LtMapOptPoint,
        radius_squared: f64,
        out: &mut Vec<usize>,
    ) {
        out.clear();
        if self.nodes.is_empty() || !query.is_finite() || !(radius_squared >= 0.0) {
            return;
        }
        let q = [query.x as f64, query.y as f64, query.z as f64];
        let mut stack_buf = [0u32; 64];
        let mut stack_len = 0usize;
        let mut overflow: Vec<u32> = Vec::new();
        let mut curr = 0u32;
        loop {
            let node = self.nodes[curr as usize];
            if node.axis == 3 {
                let start = node.left_or_start as usize;
                let end = node.right_or_end as usize;
                for p in &self.points[start..end] {
                    let dx = (p.x as f64) - q[0];
                    let dy = (p.y as f64) - q[1];
                    let dz = (p.z as f64) - q[2];
                    if dx * dx + dy * dy + dz * dz <= radius_squared {
                        out.push(p.original_index as usize);
                    }
                }
                let next = if let Some(v) = overflow.pop() {
                    Some(v)
                } else if stack_len > 0 {
                    stack_len -= 1;
                    Some(stack_buf[stack_len])
                } else {
                    None
                };
                match next {
                    Some(n) => curr = n,
                    None => break,
                }
            } else {
                let diff = q[node.axis as usize] - (node.split_value as f64);
                let (near_child, far_child) = if diff < 0.0 {
                    (node.left_or_start, node.right_or_end)
                } else {
                    (node.right_or_end, node.left_or_start)
                };
                if diff * diff <= radius_squared {
                    if stack_len < stack_buf.len() {
                        stack_buf[stack_len] = far_child;
                        stack_len += 1;
                    } else {
                        overflow.push(far_child);
                    }
                }
                curr = near_child;
            }
        }
    }
}

// ============================================================================
// Prepared Cloud (KD-Tree + Parallel Voxel-Grid PCA Surface Normals)
// ============================================================================

#[derive(Clone, Copy, Default)]
pub struct NormalEstimate {
    pub unit: [f64; 3],
    pub valid: bool,
}

#[derive(Clone, Copy, Default)]
struct VoxelCellSlot {
    key: (i32, i32, i32),
    start: u32,
    end: u32,
}

struct VoxelRadiusGrid {
    inv_cell: f64,
    indices: Vec<u32>,
    slots: Vec<VoxelCellSlot>,
    mask: usize,
}

#[inline]
fn hash_cell_key(key: (i32, i32, i32)) -> usize {
    let mut h = (key.0 as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (key.1 as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9)
        ^ (key.2 as u64).wrapping_mul(0x94D0_49BB_1331_11EB);
    h ^= h >> 30;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 27;
    h as usize
}

impl VoxelRadiusGrid {
    fn build(points: &[LtMapOptPoint], radius_m: f64) -> Option<Self> {
        if points.is_empty() || !radius_m.is_finite() || radius_m <= 0.0 {
            return None;
        }
        // Slightly widen cell width so exact-radius boundary points never miss a neighbor cell due to ULP rounding.
        let inv_cell = 1.0 / (radius_m * (1.0 + 1.0e-6));
        const MAX_COORD: f64 = 1.0e8;
        let mut entries: Vec<((i32, i32, i32), u32)> = Vec::with_capacity(points.len());
        for (i, &p) in points.iter().enumerate() {
            if !p.is_finite() {
                continue;
            }
            let cx = (p.x as f64) * inv_cell;
            let cy = (p.y as f64) * inv_cell;
            let cz = (p.z as f64) * inv_cell;
            if cx.abs() > MAX_COORD || cy.abs() > MAX_COORD || cz.abs() > MAX_COORD {
                return None;
            }
            entries.push(((cx.floor() as i32, cy.floor() as i32, cz.floor() as i32), i as u32));
        }
        if entries.is_empty() {
            return None;
        }
        entries.sort_unstable_by_key(|e| e.0);

        let mut unique_cells = 1usize;
        for w in entries.windows(2) {
            if w[0].0 != w[1].0 {
                unique_cells += 1;
            }
        }
        let cap = (unique_cells * 2).next_power_of_two().max(16);
        let mask = cap - 1;
        let mut slots = vec![VoxelCellSlot::default(); cap];
        let mut indices = Vec::with_capacity(entries.len());

        let mut run_start = 0usize;
        while run_start < entries.len() {
            let key = entries[run_start].0;
            let mut run_end = run_start + 1;
            while run_end < entries.len() && entries[run_end].0 == key {
                run_end += 1;
            }
            for e in &entries[run_start..run_end] {
                indices.push(e.1);
            }
            let mut pos = hash_cell_key(key) & mask;
            while slots[pos].end != 0 {
                pos = (pos + 1) & mask;
            }
            slots[pos] = VoxelCellSlot {
                key,
                start: run_start as u32,
                end: run_end as u32,
            };
            run_start = run_end;
        }

        Some(Self {
            inv_cell,
            indices,
            slots,
            mask,
        })
    }

    #[inline]
    fn cell_slice(&self, key: (i32, i32, i32)) -> &[u32] {
        let mut pos = hash_cell_key(key) & self.mask;
        loop {
            let slot = self.slots[pos];
            if slot.end == 0 {
                return &[];
            }
            if slot.key == key {
                return &self.indices[slot.start as usize..slot.end as usize];
            }
            pos = (pos + 1) & self.mask;
        }
    }

    fn radius_search(
        &self,
        points: &[LtMapOptPoint],
        center: LtMapOptPoint,
        radius_sq: f64,
        out: &mut Vec<usize>,
    ) {
        out.clear();
        if !center.is_finite() {
            return;
        }
        let cx = ((center.x as f64) * self.inv_cell).floor() as i32;
        let cy = ((center.y as f64) * self.inv_cell).floor() as i32;
        let cz = ((center.z as f64) * self.inv_cell).floor() as i32;
        let qx = center.x as f64;
        let qy = center.y as f64;
        let qz = center.z as f64;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &idx in self.cell_slice((cx + dx, cy + dy, cz + dz)) {
                        let p = points[idx as usize];
                        let ddx = (p.x as f64) - qx;
                        let ddy = (p.y as f64) - qy;
                        let ddz = (p.z as f64) - qz;
                        if ddx * ddx + ddy * ddy + ddz * ddz <= radius_sq {
                            out.push(idx as usize);
                        }
                    }
                }
            }
        }
    }
}

fn estimate_normal_from_neighbors(
    points: &[LtMapOptPoint],
    neighbors: &[usize],
    options: &LtMapOptLoopOptions,
) -> NormalEstimate {
    if neighbors.len() < options.normal_min_neighbors {
        return NormalEstimate::default();
    }
    let inv_n = 1.0 / (neighbors.len() as f64);
    let mut centroid = [0.0_f64; 3];
    for &ni in neighbors {
        let p = points[ni];
        centroid[0] += p.x as f64;
        centroid[1] += p.y as f64;
        centroid[2] += p.z as f64;
    }
    centroid[0] *= inv_n;
    centroid[1] *= inv_n;
    centroid[2] *= inv_n;

    let mut cov = [[0.0_f64; 3]; 3];
    for &ni in neighbors {
        let p = points[ni];
        let dx = (p.x as f64) - centroid[0];
        let dy = (p.y as f64) - centroid[1];
        let dz = (p.z as f64) - centroid[2];
        cov[0][0] += dx * dx;
        cov[0][1] += dx * dy;
        cov[0][2] += dx * dz;
        cov[1][1] += dy * dy;
        cov[1][2] += dy * dz;
        cov[2][2] += dz * dz;
    }
    cov[0][0] *= inv_n;
    cov[0][1] *= inv_n;
    cov[0][2] *= inv_n;
    cov[1][1] *= inv_n;
    cov[1][2] *= inv_n;
    cov[2][2] *= inv_n;
    cov[1][0] = cov[0][1];
    cov[2][0] = cov[0][2];
    cov[2][1] = cov[1][2];

    let Some((evals, evecs)) = sym_eigen(&cov) else {
        return NormalEstimate::default();
    };
    let middle = evals[1];
    let largest = evals[2];
    if middle < options.normal_min_middle_variance_m2
        || largest <= 1.0e-12
        || evals[0] / middle > options.normal_max_small_to_middle_ratio
        || middle / largest < options.normal_min_middle_to_large_ratio
    {
        return NormalEstimate::default();
    }
    NormalEstimate {
        unit: [evecs[0][0], evecs[1][0], evecs[2][0]],
        valid: true,
    }
}

fn compute_normals_parallel(
    query_points: &[LtMapOptPoint],
    support_points: &[LtMapOptPoint],
    grid: &VoxelRadiusGrid,
    options: &LtMapOptLoopOptions,
    max_threads: usize,
) -> Vec<NormalEstimate> {
    let mut normals = vec![NormalEstimate::default(); query_points.len()];
    let radius_sq = options.normal_radius_m * options.normal_radius_m;
    let threads = if query_points.len() >= 2048 {
        max_threads.max(1)
    } else {
        1
    };
    if threads <= 1 {
        let mut neighbors = Vec::with_capacity(64);
        for (i, &center) in query_points.iter().enumerate() {
            grid.radius_search(support_points, center, radius_sq, &mut neighbors);
            normals[i] = estimate_normal_from_neighbors(support_points, &neighbors, options);
        }
        return normals;
    }

    let chunk_size = query_points.len().div_ceil(threads);
    std::thread::scope(|s| {
        for (chunk_idx, out_chunk) in normals.chunks_mut(chunk_size).enumerate() {
            let start = chunk_idx * chunk_size;
            s.spawn(move || {
                let mut neighbors = Vec::with_capacity(64);
                for (offset, dst) in out_chunk.iter_mut().enumerate() {
                    let center = query_points[start + offset];
                    grid.radius_search(support_points, center, radius_sq, &mut neighbors);
                    *dst = estimate_normal_from_neighbors(support_points, &neighbors, options);
                }
            });
        }
    });
    normals
}

pub struct PreparedCloud {
    pub points: Vec<LtMapOptPoint>,
    pub match_index: FlatKdTree,
    pub normals: Vec<NormalEstimate>,
}

impl PreparedCloud {
    fn build_with_support_inner(
        points: Vec<LtMapOptPoint>,
        support: Option<&[LtMapOptPoint]>,
        options: &LtMapOptLoopOptions,
        nested_threads: usize,
    ) -> Self {
        let support_pts = support.unwrap_or(&points);
        let budget = nested_threads.max(1);
        if let Some(grid) = VoxelRadiusGrid::build(support_pts, options.normal_radius_m) {
            let (match_index, normals) = if points.len() >= 2048 && budget > 1 {
                let normal_threads = (budget - 1).max(1);
                std::thread::scope(|s| {
                    let kd_handle = s.spawn(|| FlatKdTree::build(&points));
                    let normals = compute_normals_parallel(
                        &points,
                        support_pts,
                        &grid,
                        options,
                        normal_threads,
                    );
                    let match_index = kd_handle.join().expect("kd-tree builder panicked");
                    (match_index, normals)
                })
            } else {
                let match_index = FlatKdTree::build(&points);
                let normals = compute_normals_parallel(&points, support_pts, &grid, options, 1);
                (match_index, normals)
            };
            return Self {
                points,
                match_index,
                normals,
            };
        }

        let match_index = FlatKdTree::build(&points);
        let support_kd = support.map(FlatKdTree::build);
        let kd_ref = support_kd.as_ref().unwrap_or(&match_index);
        let mut normals = vec![NormalEstimate::default(); points.len()];
        let radius_sq = options.normal_radius_m * options.normal_radius_m;
        let mut neighbors = Vec::with_capacity(64);
        for (i, &center) in points.iter().enumerate() {
            kd_ref.radius_search(center, radius_sq, &mut neighbors);
            normals[i] = estimate_normal_from_neighbors(support_pts, &neighbors, options);
        }
        Self {
            points,
            match_index,
            normals,
        }
    }

    pub fn build(points: Vec<LtMapOptPoint>, options: &LtMapOptLoopOptions) -> Self {
        Self::build_with_support_inner(points, None, options, crate::map_opt_worker_threads(6, 6))
    }

    /// Builds KD-tree on `points` (bounded ICP cloud) while estimating PCA normals against
    /// `support` (unstrided voxel cloud) so submap striding never starves `normal_min_neighbors`.
    pub fn build_with_support(
        points: Vec<LtMapOptPoint>,
        support: &[LtMapOptPoint],
        options: &LtMapOptLoopOptions,
    ) -> Self {
        Self::build_with_support_inner(
            points,
            Some(support),
            options,
            crate::map_opt_worker_threads(6, 6),
        )
    }

    pub fn from_body_patch(
        body_cloud: &[LtMapOptPoint],
        map_body_pose: LtMapOptPose,
        options: &LtMapOptLoopOptions,
    ) -> Self {
        let gravity_points = gravity_aligned_cloud(body_cloud, map_body_pose);
        Self::build(gravity_points, options)
    }

    pub fn from_body_patch_with_budget(
        unstrided_body_cloud: &[LtMapOptPoint],
        map_body_pose: LtMapOptPose,
        options: &LtMapOptLoopOptions,
    ) -> Self {
        Self::from_body_patch_with_budget_threads(
            unstrided_body_cloud,
            map_body_pose,
            options,
            crate::map_opt_worker_threads(6, 6),
        )
    }

    pub(crate) fn from_body_patch_with_budget_threads(
        unstrided_body_cloud: &[LtMapOptPoint],
        map_body_pose: LtMapOptPose,
        options: &LtMapOptLoopOptions,
        nested_threads: usize,
    ) -> Self {
        let dense_grav = gravity_aligned_cloud(unstrided_body_cloud, map_body_pose);
        if dense_grav.len() <= options.max_points_per_submap {
            Self::build_with_support_inner(dense_grav, None, options, nested_threads)
        } else {
            let sampled = stride_points(&dense_grav, options.max_points_per_submap);
            Self::build_with_support_inner(sampled, Some(&dense_grav), options, nested_threads)
        }
    }
}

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

fn median_f64(mut values: Vec<f64>) -> f64 {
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

fn evaluate_plane_objective(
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

fn matrix_rank_4(evals: &[f64; 4]) -> usize {
    let scale = evals[3].max(1.0);
    let tol = scale * 1.0e-10;
    evals
        .iter()
        .filter(|&&v| v.is_finite() && v > tol)
        .count()
}

fn flatten_mat4(m: &Mat4) -> [f64; 16] {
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

#[derive(Clone, Copy, Debug)]
pub(crate) struct PlaneObservability {
    pub(crate) planar_inliers: usize,
    pub(crate) min_eigenvalue: f64,
    pub(crate) condition: f64,
}

/// Evaluate normalized 4-DoF `[yaw, x, y, z]` point-to-plane observability on matched
/// `(transformed_source_xyz, target_index)` pairs using target PCA surface normals.
pub(crate) fn evaluate_p2plane_observability(
    target: &[LtMapOptPoint],
    pairs: &[([f64; 3], usize)],
    normal_radius_m: f64,
) -> PlaneObservability {
    let degenerate = PlaneObservability {
        planar_inliers: 0,
        min_eigenvalue: 0.0,
        condition: f64::INFINITY,
    };
    if target.is_empty() || pairs.is_empty() || !normal_radius_m.is_finite() || normal_radius_m <= 0.0
    {
        return degenerate;
    }
    let opts = LtMapOptLoopOptions {
        normal_radius_m,
        normal_min_neighbors: 6,
        ..LtMapOptLoopOptions::default()
    };
    let radius_sq = normal_radius_m * normal_radius_m;
    let grid = VoxelRadiusGrid::build(target, normal_radius_m);
    let kd_fallback = if grid.is_none() {
        Some(FlatKdTree::build(target))
    } else {
        None
    };

    let mut used_target = vec![0u8; target.len()];
    let mut neighbors = Vec::with_capacity(64);
    let mut planar: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(pairs.len());
    let mut centroid = [0.0_f64; 2];

    for &(src_pt, tgt_idx) in pairs {
        if tgt_idx >= target.len() || used_target[tgt_idx] != 0 {
            continue;
        }
        used_target[tgt_idx] = 1;
        let center = target[tgt_idx];
        if let Some(ref g) = grid {
            g.radius_search(target, center, radius_sq, &mut neighbors);
        } else if let Some(ref kd) = kd_fallback {
            kd.radius_search(center, radius_sq, &mut neighbors);
        }
        let normal = estimate_normal_from_neighbors(target, &neighbors, &opts);
        if normal.valid {
            planar.push((src_pt, normal.unit));
            centroid[0] += src_pt[0];
            centroid[1] += src_pt[1];
        }
    }
    if planar.is_empty() {
        return degenerate;
    }

    let inv_p = 1.0 / (planar.len() as f64);
    centroid[0] *= inv_p;
    centroid[1] *= inv_p;
    let mut lever_sq = 0.0;
    for &(pt, _) in &planar {
        let dx = pt[0] - centroid[0];
        let dy = pt[1] - centroid[1];
        lever_sq += dx * dx + dy * dy;
    }
    let lever = (lever_sq * inv_p).sqrt().max(0.5);
    let mut hessian = [[0.0_f64; 4]; 4];
    for &(pt, n) in &planar {
        let cx = pt[0] - centroid[0];
        let cy = pt[1] - centroid[1];
        let j = [(-n[0] * cy + n[1] * cx) / lever, n[0], n[1], n[2]];
        for row in 0..4 {
            for col in row..4 {
                hessian[row][col] += j[row] * j[col] * inv_p;
                hessian[col][row] = hessian[row][col];
            }
        }
    }
    let Some((evals, _)) = sym_eigen(&hessian) else {
        return PlaneObservability {
            planar_inliers: planar.len(),
            min_eigenvalue: 0.0,
            condition: f64::INFINITY,
        };
    };
    let min_e = evals[0];
    let condition = if min_e > 1.0e-12 {
        evals[3] / min_e
    } else {
        f64::INFINITY
    };
    PlaneObservability {
        planar_inliers: planar.len(),
        min_eigenvalue: min_e,
        condition,
    }
}

// ============================================================================
// Descriptors & Spatial Candidate Selection
// ============================================================================

#[derive(Clone, Default)]
pub(crate) struct Descriptor {
    angular_bins: usize,
    features_per_angle: usize,
    values: Vec<f64>,
}

#[derive(Clone, Copy)]
pub(crate) struct YawHypothesis {
    pub(crate) score: f64,
    pub(crate) yaw_rad: f64,
    pub(crate) shift: usize,
}

#[derive(Clone)]
struct Candidate {
    from_index: usize,
    to_index: usize,
    descriptor_score: f64,
    descriptor_margin: f64,
    descriptor_yaw_margin: f64,
    yaw_hypotheses: Vec<YawHypothesis>,
}

pub struct SpatialQuery {
    pub to_index: usize,
    pub from_indices: Vec<usize>,
}

fn submaps_overlap(first: usize, second: usize, options: &LtMapOptLoopOptions) -> bool {
    first.abs_diff(second) <= 2 * options.submap_half_window
}

pub(crate) fn make_descriptor(cloud: &[LtMapOptPoint], options: &LtMapOptLoopOptions) -> Descriptor {
    let angular_bins = options.angular_bins.max(4);
    let radial_bins = options.radial_bins.max(2);
    let height_bins = options.height_bins.max(2);
    let features_per_angle = radial_bins + height_bins;
    let mut values = vec![0.0_f64; angular_bins * features_per_angle];

    let radius_limit = options.descriptor_max_radius_m.max(0.1);
    let height_span = (options.descriptor_max_z_m - options.descriptor_min_z_m).max(0.1);

    for &p in cloud {
        if !p.is_finite() {
            continue;
        }
        let px = p.x as f64;
        let py = p.y as f64;
        let pz = p.z as f64;
        let radius = px.hypot(py);
        if radius > radius_limit || pz < options.descriptor_min_z_m || pz > options.descriptor_max_z_m
        {
            continue;
        }
        let mut angle = py.atan2(px);
        if angle < 0.0 {
            angle += TWO_PI;
        }
        let angular = ((angle / TWO_PI * (angular_bins as f64)) as usize).min(angular_bins - 1);
        let radial = ((radius / radius_limit * (radial_bins as f64)) as usize).min(radial_bins - 1);
        let height = (((pz - options.descriptor_min_z_m) / height_span * (height_bins as f64))
            as usize)
            .min(height_bins - 1);
        let base = angular * features_per_angle;
        values[base + radial] += 1.0;
        values[base + radial_bins + height] += 1.0;
    }

    let norm = values.iter().map(|&v| v * v).sum::<f64>().sqrt();
    if norm > f64::EPSILON {
        for v in &mut values {
            *v /= norm;
        }
    }
    Descriptor {
        angular_bins,
        features_per_angle,
        values,
    }
}

fn shifted_similarity(target: &Descriptor, source: &Descriptor, shift: usize) -> f64 {
    if target.angular_bins != source.angular_bins
        || target.features_per_angle != source.features_per_angle
        || target.values.len() != source.values.len()
    {
        return 0.0;
    }
    let bins = target.angular_bins;
    let fpa = target.features_per_angle;
    let shift_mod = shift % bins;
    let mut score = 0.0;
    for t_ang in 0..bins {
        let s_ang = (t_ang + bins - shift_mod) % bins;
        let t_base = t_ang * fpa;
        let s_base = s_ang * fpa;
        for f in 0..fpa {
            score += target.values[t_base + f] * source.values[s_base + f];
        }
    }
    score
}

pub(crate) fn descriptor_yaw_hypotheses(
    target: &Descriptor,
    source: &Descriptor,
    requested: usize,
) -> (Vec<YawHypothesis>, f64) {
    let bins = target.angular_bins;
    if bins == 0 {
        return (Vec::new(), 0.0);
    }
    let mut scores = Vec::with_capacity(bins);
    for shift in 0..bins {
        scores.push(YawHypothesis {
            score: shifted_similarity(target, source, shift),
            yaw_rad: wrap_angle(TWO_PI * (shift as f64) / (bins as f64)),
            shift,
        });
    }
    scores.sort_by(|lhs, rhs| {
        if lhs.score != rhs.score {
            rhs.score.total_cmp(&lhs.score)
        } else {
            lhs.shift.cmp(&rhs.shift)
        }
    });

    let mut second = 0.0;
    for s in &scores[1..] {
        let d = ((s.shift + bins - scores[0].shift) % bins)
            .min((scores[0].shift + bins - s.shift) % bins);
        if d > 1 {
            second = s.score;
            break;
        }
    }
    let margin = scores[0].score - second;

    let limit = requested.max(1);
    let mut selected: Vec<YawHypothesis> = Vec::with_capacity(limit);
    for hyp in &scores {
        let separated = selected.iter().all(|ex| {
            let d = ((hyp.shift + bins - ex.shift) % bins)
                .min((ex.shift + bins - hyp.shift) % bins);
            d > 1
        });
        if separated {
            selected.push(*hyp);
            if selected.len() >= limit {
                break;
            }
        }
    }
    (selected, margin)
}

fn cumulative_path(poses: &[LtMapOptPose]) -> Vec<f64> {
    let mut out = vec![0.0_f64; poses.len()];
    for i in 1..poses.len() {
        out[i] = out[i - 1] + pose_xy_distance(poses[i - 1], poses[i]);
    }
    out
}

const REGION_BIN_XY_M: f64 = 10.0;
const REGION_BIN_Z_M: f64 = 4.0;
const MAX_CANDIDATES_PER_REGION: usize = 4;
const MAX_DRIFT_SCALED_RADIUS_M: f64 = 18.0;
const MAX_DRIFT_SCALED_CORRECTION_M: f64 = 15.0;
const PATH_DRIFT_SCALE: f64 = 0.03;

#[inline]
fn scaled_xy_limit(base_m: f64, path_sep_m: f64, max_scaled_m: f64) -> f64 {
    if base_m <= 0.0 {
        return 0.0;
    }
    let cap = base_m.max(max_scaled_m);
    base_m.max(PATH_DRIFT_SCALE * path_sep_m).min(cap)
}

pub fn collect_spatial_queries(
    poses: &[LtMapOptPose],
    options: &LtMapOptLoopOptions,
) -> Vec<SpatialQuery> {
    let mut queries = Vec::new();
    if poses.len() <= options.min_index_separation {
        return queries;
    }
    let path = cumulative_path(poses);
    let max_path = path.last().copied().unwrap_or(0.0);
    let max_xy_radius = scaled_xy_limit(
        options.candidate_xy_radius_m,
        max_path,
        MAX_DRIFT_SCALED_RADIUS_M,
    );
    let cell_size = max_xy_radius.max(0.1);
    let mut spatial: FastHashMap<VoxelKey, Vec<usize>> = fast_map_with_capacity(poses.len());
    let mut next_history = 0usize;

    for (to_index, &current_pose) in poses.iter().enumerate() {
        while next_history + options.min_index_separation <= to_index {
            let p = poses[next_history];
            let key = voxel_key(p.x, p.y, 0.0, cell_size);
            spatial.entry(key).or_default().push(next_history);
            next_history += 1;
        }
        if spatial.is_empty() {
            continue;
        }
        let center = voxel_key(current_pose.x, current_pose.y, 0.0, cell_size);
        let mut history_buckets: Vec<&Vec<usize>> = Vec::with_capacity(9);
        for dx in -1..=1 {
            for dy in -1..=1 {
                let key = VoxelKey {
                    x: center.x + dx,
                    y: center.y + dy,
                    z: 0,
                };
                if let Some(bucket) = spatial.get(&key) {
                    if !bucket.is_empty() {
                        history_buckets.push(bucket);
                    }
                }
            }
        }
        let mut from_indices = Vec::new();
        let mut remaining_budget = options.max_spatial_candidates_per_anchor;
        for (bucket_idx, bucket) in history_buckets.iter().enumerate() {
            if remaining_budget == 0 {
                break;
            }
            let buckets_left = history_buckets.len() - bucket_idx;
            let bucket_budget = bucket
                .len()
                .min((remaining_budget + buckets_left - 1) / buckets_left);
            for sample in 0..bucket_budget {
                let sampled_offset = if bucket_budget == bucket.len() {
                    sample
                } else {
                    ((2 * sample + 1) * bucket.len()) / (2 * bucket_budget)
                };
                let from_index = bucket[sampled_offset.min(bucket.len() - 1)];
                let path_sep = path[to_index] - path[from_index];
                let xy_radius = scaled_xy_limit(
                    options.candidate_xy_radius_m,
                    path_sep,
                    MAX_DRIFT_SCALED_RADIUS_M,
                );
                if submaps_overlap(from_index, to_index, options)
                    || path_sep < options.min_path_separation_m
                    || pose_xy_distance(poses[from_index], current_pose) > xy_radius
                    || (poses[from_index].z - current_pose.z).abs() > options.candidate_max_abs_z_m
                {
                    continue;
                }
                from_indices.push(from_index);
            }
            remaining_budget -= bucket_budget;
        }
        if !from_indices.is_empty() {
            queries.push(SpatialQuery {
                to_index,
                from_indices,
            });
        }
    }
    queries
}

pub fn collect_needed_indices(
    queries: &[SpatialQuery],
    keyframe_count: usize,
    submap_half_window: usize,
) -> (Vec<usize>, Vec<usize>) {
    let mut anchor_mask = vec![0u8; keyframe_count];
    for q in queries {
        anchor_mask[q.to_index] = 1;
        for &from_index in &q.from_indices {
            anchor_mask[from_index] = 1;
        }
    }
    let needed_anchors: Vec<usize> = (0..keyframe_count).filter(|&i| anchor_mask[i] != 0).collect();
    let mut patch_mask = vec![0u8; keyframe_count];
    for &anchor in &needed_anchors {
        let begin = anchor.saturating_sub(submap_half_window);
        let end = (anchor + submap_half_window).min(keyframe_count - 1);
        for item in &mut patch_mask[begin..=end] {
            *item = 1;
        }
    }
    let needed_patches: Vec<usize> = (0..keyframe_count).filter(|&p| patch_mask[p] != 0).collect();
    (needed_anchors, needed_patches)
}

/// Deterministic work-stealing parallel helper over a mutable output slice using `std::thread::scope`.
fn parallel_fill<T: Send, F: Fn(usize) -> T + Sync>(count: usize, f: F) -> Vec<T> {
    if count == 0 {
        return Vec::new();
    }
    let workers = crate::map_opt_worker_threads(8, 8).min(count);
    if workers <= 1 {
        return (0..count).map(f).collect();
    }

    let mut slots: Vec<Option<T>> = (0..count).map(|_| None).collect();
    let chunk_size = (count + workers - 1) / workers;
    let f_ref = &f;
    std::thread::scope(|scope| {
        for (chunk_idx, chunk) in slots.chunks_mut(chunk_size).enumerate() {
            let base = chunk_idx * chunk_size;
            scope.spawn(move || {
                for (offset, slot) in chunk.iter_mut().enumerate() {
                    *slot = Some(f_ref(base + offset));
                }
            });
        }
    });
    slots.into_iter().map(|s| s.expect("slot filled")).collect()
}

fn score_spatial_queries(
    queries: &[SpatialQuery],
    poses: &[LtMapOptPose],
    options: &LtMapOptLoopOptions,
    descriptors: &[Descriptor],
) -> Vec<Candidate> {
    let place_exclusion = (2 * options.submap_half_window).max(options.consensus_anchor_tolerance);
    let per_query = parallel_fill(queries.len(), |query_index| {
        let query = &queries[query_index];
        let mut current: Vec<Candidate> = Vec::with_capacity(query.from_indices.len());
        for &from_index in &query.from_indices {
            let (hypotheses, yaw_margin) = descriptor_yaw_hypotheses(
                &descriptors[from_index],
                &descriptors[query.to_index],
                options.yaw_hypotheses,
            );
            if hypotheses.is_empty()
                || hypotheses[0].score < options.descriptor_min_similarity
                || yaw_margin < options.descriptor_min_yaw_margin
            {
                continue;
            }
            current.push(Candidate {
                from_index,
                to_index: query.to_index,
                descriptor_score: hypotheses[0].score,
                descriptor_margin: 0.0,
                descriptor_yaw_margin: yaw_margin,
                yaw_hypotheses: hypotheses,
            });
        }
        if current.is_empty() {
            return Vec::new();
        }
        current.sort_by(|lhs, rhs| {
            if lhs.descriptor_score != rhs.descriptor_score {
                rhs.descriptor_score.total_cmp(&lhs.descriptor_score)
            } else {
                lhs.from_index.cmp(&rhs.from_index)
            }
        });
        let best_from = current[0].from_index;
        let mut second_place = 0.0;
        let mut has_second = false;
        for c in &current[1..] {
            if c.from_index.abs_diff(best_from) > place_exclusion {
                second_place = c.descriptor_score;
                has_second = true;
                break;
            }
        }
        let place_margin = current[0].descriptor_score - if has_second { second_place } else { 0.0 };
        if place_margin < options.descriptor_min_margin {
            return Vec::new();
        }
        let mut selected = Vec::new();
        for mut cand in current {
            if cand.from_index.abs_diff(best_from) > place_exclusion {
                continue;
            }
            cand.descriptor_margin = place_margin;
            selected.push(cand);
            if selected.len() >= options.max_candidates_per_anchor {
                break;
            }
        }
        selected
    });

    let raw_candidates: Vec<Candidate> = per_query.into_iter().flatten().collect();
    if raw_candidates.is_empty() {
        return Vec::new();
    }

    // Group candidates into 10 m XY / 4 m Z spatial regions so one dense room cannot
    // starve loop verification across the rest of a large multi-room / multi-floor map.
    let mut region_map: std::collections::BTreeMap<(i32, i32, i32), Vec<Candidate>> =
        std::collections::BTreeMap::new();
    for cand in raw_candidates {
        let p = poses[cand.to_index];
        let key = (
            (p.x / REGION_BIN_XY_M).floor() as i32,
            (p.y / REGION_BIN_XY_M).floor() as i32,
            (p.z / REGION_BIN_Z_M).floor() as i32,
        );
        region_map.entry(key).or_default().push(cand);
    }

    let mut regions: Vec<((i32, i32, i32), Vec<Candidate>)> = region_map
        .into_iter()
        .map(|(key, mut list)| {
            list.sort_by(|lhs, rhs| {
                rhs.descriptor_score
                    .total_cmp(&lhs.descriptor_score)
                    .then_with(|| rhs.descriptor_margin.total_cmp(&lhs.descriptor_margin))
                    .then_with(|| lhs.to_index.cmp(&rhs.to_index))
                    .then_with(|| lhs.from_index.cmp(&rhs.from_index))
            });
            // Interleave distinct `to_index` anchors first so each region's top slots
            // span multiple keyframes and can satisfy consensus (`to_gap > 0`).
            let mut anchor_counts: FastHashMap<usize, usize> = fast_map_with_capacity(list.len());
            let mut layered: Vec<(usize, usize, Candidate)> = Vec::with_capacity(list.len());
            for (rank, cand) in list.into_iter().enumerate() {
                let slot = anchor_counts.entry(cand.to_index).or_insert(0);
                let layer = *slot;
                *slot += 1;
                layered.push((layer, rank, cand));
            }
            layered.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
            (key, layered.into_iter().map(|(_, _, c)| c).collect())
        })
        .collect();

    regions.sort_by(|lhs, rhs| {
        let a = &lhs.1[0];
        let b = &rhs.1[0];
        b.descriptor_score
            .total_cmp(&a.descriptor_score)
            .then_with(|| b.descriptor_margin.total_cmp(&a.descriptor_margin))
            .then_with(|| lhs.0.cmp(&rhs.0))
    });

    let limit = options.max_total_candidates.max((poses.len() / 8).min(512));
    let batch = if options.require_consensus != 0 {
        options.min_consistent_matches.max(2)
    } else {
        1
    };
    let quota = MAX_CANDIDATES_PER_REGION.max(batch);
    let mut candidates = Vec::with_capacity(limit);
    let mut round = 0usize;
    while round < quota && candidates.len() < limit {
        let mut added = false;
        for (_, bin) in &regions {
            if candidates.len() >= limit {
                break;
            }
            let end = (round + batch).min(quota).min(bin.len());
            for item in bin.iter().take(end).skip(round) {
                if candidates.len() >= limit {
                    break;
                }
                candidates.push(item.clone());
                added = true;
            }
        }
        if !added {
            break;
        }
        round = (round + batch).min(quota);
    }
    let mut round = quota;
    while candidates.len() < limit {
        let mut added = false;
        for (_, bin) in &regions {
            if candidates.len() >= limit {
                break;
            }
            let end = (round + batch).min(bin.len());
            for item in bin.iter().take(end).skip(round) {
                if candidates.len() >= limit {
                    break;
                }
                candidates.push(item.clone());
                added = true;
            }
        }
        if !added {
            break;
        }
        round += batch;
    }

    candidates.sort_by(|lhs, rhs| {
        if lhs.to_index != rhs.to_index {
            lhs.to_index.cmp(&rhs.to_index)
        } else {
            lhs.from_index.cmp(&rhs.from_index)
        }
    });
    candidates
}

// ============================================================================
// Trimmed 4-DoF Registration + Point-to-Plane Observability
// ============================================================================

#[derive(Clone, Copy)]
struct Correspondence {
    source: [f64; 3],
    source_transformed: [f64; 3],
    target: [f64; 3],
    target_index: usize,
    distance_sq: f64,
}

#[derive(Clone)]
struct RegistrationResult {
    ok: bool,
    reason_code: u32,
    transform: LtMapOptPose,
    iterations: usize,
    source_points: usize,
    target_points: usize,
    inliers: usize,
    inlier_ratio: f64,
    rmse_m: f64,
    p50_m: f64,
    p95_m: f64,
    xy_span_m: f64,
    z_span_m: f64,
    planar_inliers: usize,
    planar_inlier_ratio: f64,
    point_to_plane_eigenvalues: [f64; 4],
    point_to_plane_weak_mode: [f64; 4],
    point_to_plane_condition: f64,
    information_hessian: Mat4,
    information_sigma: f64,
    information_valid: bool,
}

impl Default for RegistrationResult {
    fn default() -> Self {
        Self {
            ok: false,
            reason_code: REASON_NONE,
            transform: LtMapOptPose::identity(),
            iterations: 0,
            source_points: 0,
            target_points: 0,
            inliers: 0,
            inlier_ratio: 0.0,
            rmse_m: -1.0,
            p50_m: -1.0,
            p95_m: -1.0,
            xy_span_m: 0.0,
            z_span_m: 0.0,
            planar_inliers: 0,
            planar_inlier_ratio: 0.0,
            point_to_plane_eigenvalues: [0.0; 4],
            point_to_plane_weak_mode: [0.0; 4],
            point_to_plane_condition: -1.0,
            information_hessian: [[0.0; 4]; 4],
            information_sigma: 0.0,
            information_valid: false,
        }
    }
}

#[inline]
fn corr_cmp(lhs: &Correspondence, rhs: &Correspondence) -> Ordering {
    if lhs.distance_sq != rhs.distance_sq {
        lhs.distance_sq.total_cmp(&rhs.distance_sq)
    } else {
        lhs.target_index.cmp(&rhs.target_index)
    }
}

fn find_correspondences(
    source: &[LtMapOptPoint],
    prepared_target: &PreparedCloud,
    source_to_target: LtMapOptPose,
    max_distance: f64,
    out: &mut Vec<Correspondence>,
) {
    out.clear();
    out.reserve(source.len());
    let tf = RigidTransform::from_pose(source_to_target);
    let max_d2 = max_distance * max_distance;
    for &p in source {
        let tr = tf.apply_point(p);
        if let Some((best_idx, best_d2)) = prepared_target.match_index.nearest_within_strict(tr, max_d2) {
            let best = prepared_target.points[best_idx];
            out.push(Correspondence {
                source: [p.x as f64, p.y as f64, p.z as f64],
                source_transformed: [tr.x as f64, tr.y as f64, tr.z as f64],
                target: [best.x as f64, best.y as f64, best.z as f64],
                target_index: best_idx,
                distance_sq: best_d2,
            });
        }
    }
}

fn trim_correspondences(
    corrs: &mut Vec<Correspondence>,
    options: &LtMapOptLoopOptions,
    sort_kept: bool,
) {
    let frac = options.trim_fraction.clamp(0.1, 1.0);
    let keep = options
        .min_inliers
        .min(corrs.len())
        .max((frac * (corrs.len() as f64)).floor() as usize);
    if corrs.len() > keep {
        corrs.select_nth_unstable_by(keep, corr_cmp);
        corrs.truncate(keep);
    }
    if sort_kept {
        corrs.sort_by(corr_cmp);
    }
}

fn register_4dof(
    source: &[LtMapOptPoint],
    prepared_target: &PreparedCloud,
    initial: LtMapOptPose,
    options: &LtMapOptLoopOptions,
) -> RegistrationResult {
    let target = &prepared_target.points;
    let mut result = RegistrationResult {
        transform: initial,
        source_points: source.len(),
        target_points: target.len(),
        ..Default::default()
    };
    if source.len() < options.min_inliers || target.len() < options.min_inliers {
        result.reason_code = REASON_INSUFFICIENT_POINTS;
        return result;
    }

    let seed_rpy = pose_rpy(initial);
    let mut current = initial;
    let mut corrs = Vec::with_capacity(source.len());

    for iter in 0..options.max_icp_iterations {
        find_correspondences(
            source,
            prepared_target,
            current,
            options.max_correspondence_distance_m,
            &mut corrs,
        );
        if corrs.len() < options.min_inliers {
            result.reason_code = REASON_INSUFFICIENT_CORRESPONDENCES;
            return result;
        }
        trim_correspondences(&mut corrs, options, false);
        if corrs.len() < options.min_inliers {
            result.reason_code = REASON_INSUFFICIENT_TRIMMED_CORRESPONDENCES;
            return result;
        }

        let mut src_c = [0.0; 3];
        let mut tgt_c = [0.0; 3];
        for c in &corrs {
            for a in 0..3 {
                src_c[a] += c.source_transformed[a];
                tgt_c[a] += c.target[a];
            }
        }
        let inv_n = 1.0 / (corrs.len() as f64);
        for a in 0..3 {
            src_c[a] *= inv_n;
            tgt_c[a] *= inv_n;
        }

        let mut cross = 0.0;
        let mut dot = 0.0;
        for c in &corrs {
            let sx = c.source_transformed[0] - src_c[0];
            let sy = c.source_transformed[1] - src_c[1];
            let tx = c.target[0] - tgt_c[0];
            let ty = c.target[1] - tgt_c[1];
            cross += sx * ty - sy * tx;
            dot += sx * tx + sy * ty;
        }
        let delta_yaw = cross.atan2(dot);
        let (sine, cosine) = delta_yaw.sin_cos();
        let mut delta = pose_with_rpy(LtMapOptPose::identity(), 0.0, 0.0, delta_yaw);
        delta.x = tgt_c[0] - (cosine * src_c[0] - sine * src_c[1]);
        delta.y = tgt_c[1] - (sine * src_c[0] + cosine * src_c[1]);
        delta.z = tgt_c[2] - src_c[2];

        let mut updated = compose_pose(delta, current);
        let updated_yaw = pose_rpy(updated)[2];
        updated = pose_with_rpy(updated, seed_rpy[0], seed_rpy[1], updated_yaw);
        current = updated;
        result.iterations = iter + 1;
        if delta.x.hypot(delta.y) < 1.0e-4 && delta.z.abs() < 1.0e-4 && delta_yaw.abs() < 1.0e-5 {
            break;
        }
    }

    find_correspondences(
        source,
        prepared_target,
        current,
        options.max_correspondence_distance_m,
        &mut corrs,
    );
    let untrimmed_inliers = corrs.len();
    result.inlier_ratio = if source.is_empty() {
        0.0
    } else {
        (untrimmed_inliers as f64) / (source.len() as f64)
    };
    trim_correspondences(&mut corrs, options, true);
    result.inliers = corrs.len();
    if corrs.len() < options.min_inliers {
        result.reason_code = REASON_INSUFFICIENT_FINAL_INLIERS;
        return result;
    }

    // Refine with the same signed point-to-plane objective used for factor information.
    let mut ref_samples = Vec::with_capacity(corrs.len());
    let mut ref_used = vec![0u8; target.len()];
    for c in &corrs {
        if c.target_index >= prepared_target.normals.len()
            || ref_used[c.target_index] != 0
            || !prepared_target.normals[c.target_index].valid
        {
            continue;
        }
        ref_used[c.target_index] = 1;
        ref_samples.push(LtMapOptPlaneSample {
            source: c.source,
            target: c.target,
            normal: prepared_target.normals[c.target_index].unit,
        });
    }
    if !ref_samples.is_empty() {
        let pre_rmse_sq =
            corrs.iter().map(|c| c.distance_sq).sum::<f64>() / (corrs.len().max(1) as f64);
        let (refinement, _) = refine_plane_information(&ref_samples, current, 3);
        if refinement.valid != 0 {
            let mut ref_corrs = Vec::with_capacity(source.len());
            find_correspondences(
                source,
                prepared_target,
                refinement.transform,
                options.max_correspondence_distance_m,
                &mut ref_corrs,
            );
            let ref_inlier_ratio = (ref_corrs.len() as f64) / (source.len() as f64);
            trim_correspondences(&mut ref_corrs, options, true);
            if ref_corrs.len() >= options.min_inliers {
                let ref_rmse_sq = ref_corrs.iter().map(|c| c.distance_sq).sum::<f64>()
                    / (ref_corrs.len() as f64);
                // Reject undamped Gauss-Newton kicks that degrade alignment on weakly constrained corridors.
                if ref_rmse_sq.is_finite() && ref_rmse_sq <= pre_rmse_sq * 1.10 + 1e-6 {
                    current = refinement.transform;
                    corrs = ref_corrs;
                    result.inlier_ratio = ref_inlier_ratio;
                    result.inliers = corrs.len();
                }
            }
        }
    }

    let mut sq_err = 0.0;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for c in &corrs {
        sq_err += c.distance_sq;
        min_x = min_x.min(c.target[0]);
        max_x = max_x.max(c.target[0]);
        min_y = min_y.min(c.target[1]);
        max_y = max_y.max(c.target[1]);
        min_z = min_z.min(c.target[2]);
        max_z = max_z.max(c.target[2]);
    }
    let percentile = |frac: f64| -> f64 {
        if corrs.is_empty() {
            return -1.0;
        }
        let idx = ((frac * ((corrs.len() - 1) as f64)).floor() as usize).min(corrs.len() - 1);
        corrs[idx].distance_sq.sqrt()
    };
    result.rmse_m = (sq_err / (corrs.len() as f64)).sqrt();
    result.p50_m = percentile(0.50);
    result.p95_m = percentile(0.95);
    result.xy_span_m = (max_x - min_x).hypot(max_y - min_y);
    result.z_span_m = max_z - min_z;

    let mut planar_corrs: Vec<&Correspondence> = Vec::with_capacity(corrs.len());
    let mut used_target = vec![0u8; target.len()];
    let mut unique_targets = 0usize;
    let mut planar_centroid = [0.0; 2];
    for c in &corrs {
        if c.target_index >= prepared_target.normals.len() || used_target[c.target_index] != 0 {
            continue;
        }
        used_target[c.target_index] = 1;
        unique_targets += 1;
        if !prepared_target.normals[c.target_index].valid {
            continue;
        }
        planar_corrs.push(c);
        planar_centroid[0] += c.source_transformed[0];
        planar_centroid[1] += c.source_transformed[1];
    }
    result.planar_inliers = planar_corrs.len();
    result.planar_inlier_ratio = if unique_targets == 0 {
        0.0
    } else {
        (result.planar_inliers as f64) / (unique_targets as f64)
    };
    if !planar_corrs.is_empty() {
        let inv_p = 1.0 / (planar_corrs.len() as f64);
        planar_centroid[0] *= inv_p;
        planar_centroid[1] *= inv_p;
        let mut lever_sq = 0.0;
        for c in &planar_corrs {
            let dx = c.source_transformed[0] - planar_centroid[0];
            let dy = c.source_transformed[1] - planar_centroid[1];
            lever_sq += dx * dx + dy * dy;
        }
        let lever = (lever_sq * inv_p).sqrt().max(0.5);
        let mut plane_hessian = [[0.0; 4]; 4];
        for c in &planar_corrs {
            let n = prepared_target.normals[c.target_index].unit;
            let cx = c.source_transformed[0] - planar_centroid[0];
            let cy = c.source_transformed[1] - planar_centroid[1];
            let j = [(-n[0] * cy + n[1] * cx) / lever, n[0], n[1], n[2]];
            for row in 0..4 {
                for col in row..4 {
                    plane_hessian[row][col] += j[row] * j[col] * inv_p;
                    plane_hessian[col][row] = plane_hessian[row][col];
                }
            }
        }
        if let Some((evals, evecs)) = sym_eigen(&plane_hessian) {
            result.point_to_plane_eigenvalues = evals;
            for axis in 0..4 {
                result.point_to_plane_weak_mode[axis] = evecs[axis][0];
            }
            let min_e = evals[0];
            let max_e = evals[3];
            result.point_to_plane_condition = if min_e > 1.0e-12 {
                max_e / min_e
            } else {
                f64::INFINITY
            };
        } else {
            result.point_to_plane_condition = f64::INFINITY;
        }

        let info_samples: Vec<LtMapOptPlaneSample> = planar_corrs
            .iter()
            .map(|c| LtMapOptPlaneSample {
                source: c.source,
                target: c.target,
                normal: prepared_target.normals[c.target_index].unit,
            })
            .collect();
        let (info, _) = measure_plane_information(&info_samples, current);
        if info.valid != 0 {
            result.information_hessian = unflatten_mat4(&info.hessian);
            result.information_sigma = info.sigma;
            result.information_valid = true;
        }
    } else {
        result.point_to_plane_condition = f64::INFINITY;
    }

    result.transform = current;
    result.ok = true;
    result.reason_code = REASON_VERIFIED;
    result
}

fn registration_passes(
    reg: &RegistrationResult,
    options: &LtMapOptLoopOptions,
    require_information: bool,
) -> Result<(), u32> {
    if !reg.ok {
        return Err(reg.reason_code);
    }
    if reg.inliers < options.min_inliers || reg.inlier_ratio < options.min_inlier_ratio {
        return Err(REASON_OVERLAP_GATE);
    }
    if !reg.rmse_m.is_finite()
        || reg.rmse_m > options.max_rmse_m
        || !reg.p95_m.is_finite()
        || reg.p95_m > options.max_p95_m
    {
        return Err(REASON_RESIDUAL_GATE);
    }
    if reg.xy_span_m < options.min_xy_span_m || reg.z_span_m < options.min_z_span_m {
        return Err(REASON_GEOMETRY_SPAN_GATE);
    }
    if reg.planar_inliers < options.min_planar_inliers
        || reg.planar_inlier_ratio < options.min_planar_inlier_ratio
    {
        return Err(REASON_INSUFFICIENT_PLANAR_CORRESPONDENCES);
    }
    if !reg.point_to_plane_eigenvalues[0].is_finite()
        || reg.point_to_plane_eigenvalues[0] < options.min_point_to_plane_eigenvalue
    {
        return Err(REASON_POINT_TO_PLANE_RANK_GATE);
    }
    if !reg.point_to_plane_condition.is_finite()
        || reg.point_to_plane_condition > options.max_point_to_plane_condition
    {
        return Err(REASON_POINT_TO_PLANE_CONDITION_GATE);
    }
    if require_information && !reg.information_valid {
        return Err(REASON_INFORMATION_NOISE_OR_RANK_GATE);
    }
    Ok(())
}

fn registration_is_better(cand: &RegistrationResult, inc: &RegistrationResult) -> bool {
    // Rank competing verified hypotheses by trimmed RMSE per overlap so a corridor-rotated
    // local minimum with slightly more coarse (1.2 m) neighbors cannot beat a tighter true fit.
    let cand_valid = cand.inliers > 0 && cand.inlier_ratio > 0.0 && cand.rmse_m.is_finite();
    let inc_valid = inc.inliers > 0 && inc.inlier_ratio > 0.0 && inc.rmse_m.is_finite();
    if cand_valid && inc_valid {
        let cand_score = cand.rmse_m / cand.inlier_ratio.max(0.05);
        let inc_score = inc.rmse_m / inc.inlier_ratio.max(0.05);
        if (cand_score - inc_score).abs() > 1e-9 {
            return cand_score < inc_score;
        }
    }
    if cand.inlier_ratio != inc.inlier_ratio {
        return cand.inlier_ratio > inc.inlier_ratio;
    }
    if cand.inliers != inc.inliers {
        return cand.inliers > inc.inliers;
    }
    if cand.p95_m != inc.p95_m {
        return cand.p95_m < inc.p95_m;
    }
    if cand.rmse_m != inc.rmse_m {
        return cand.rmse_m < inc.rmse_m;
    }
    if cand.point_to_plane_eigenvalues[0] != inc.point_to_plane_eigenvalues[0] {
        return cand.point_to_plane_eigenvalues[0] > inc.point_to_plane_eigenvalues[0];
    }
    if cand.point_to_plane_condition != inc.point_to_plane_condition {
        return cand.point_to_plane_condition < inc.point_to_plane_condition;
    }
    cand.iterations < inc.iterations
}

fn copy_reg_diag(reg: &RegistrationResult, diag: &mut LtMapOptCandidateDiag) {
    diag.source_points = reg.source_points;
    diag.target_points = reg.target_points;
    diag.inliers = reg.inliers;
    diag.inlier_ratio = reg.inlier_ratio;
    diag.rmse_m = reg.rmse_m;
    diag.p50_m = reg.p50_m;
    diag.p95_m = reg.p95_m;
    diag.planar_inliers = reg.planar_inliers;
    diag.planar_inlier_ratio = reg.planar_inlier_ratio;
    diag.point_to_plane_eigenvalues = reg.point_to_plane_eigenvalues;
    diag.point_to_plane_weak_mode = reg.point_to_plane_weak_mode;
    diag.point_to_plane_condition = reg.point_to_plane_condition;
    diag.iterations = reg.iterations;
}

struct VerifiedCandidate {
    constraint: LtMapOptEdge,
    diagnostic_index: usize,
    correction: LtMapOptPose,
}

fn verify_candidate_inner<'a, F: Fn() -> &'a PreparedCloud>(
    candidate: &Candidate,
    poses: &[LtMapOptPose],
    path_sep_m: f64,
    prepared_target: &PreparedCloud,
    source: &[LtMapOptPoint],
    prepare_source: F,
    options: &LtMapOptLoopOptions,
    diag: &mut LtMapOptCandidateDiag,
) -> Option<VerifiedCandidate> {
    diag.from_index = candidate.from_index;
    diag.to_index = candidate.to_index;
    diag.descriptor_score = candidate.descriptor_score;
    diag.descriptor_margin = candidate.descriptor_margin;
    diag.descriptor_yaw_margin = candidate.descriptor_yaw_margin;

    let map_body_from = poses[candidate.from_index];
    let map_body_to = poses[candidate.to_index];
    let gravity_seed = between_poses(map_gravity_pose(map_body_from), map_gravity_pose(map_body_to));
    let seed_gravity_yaw = pose_rpy(gravity_seed)[2];
    // For descriptor-matched loop candidates whose drifted odometry offset exceeds the ICP
    // correspondence radius, also seed from zero translation so large-loop drift converges.
    let try_zero_seed = candidate.descriptor_score > 0.0
        && gravity_seed.x.hypot(gravity_seed.y) > options.max_correspondence_distance_m;

    let mut hypotheses = candidate.yaw_hypotheses.clone();
    hypotheses.push(YawHypothesis {
        score: candidate.descriptor_score,
        yaw_rad: seed_gravity_yaw,
        shift: 0,
    });
    hypotheses.sort_by(|lhs, rhs| {
        if lhs.score != rhs.score {
            rhs.score.total_cmp(&lhs.score)
        } else {
            lhs.yaw_rad.total_cmp(&rhs.yaw_rad)
        }
    });

    let mut best: Option<(RegistrationResult, f64)> = None;
    let mut best_rej: Option<(RegistrationResult, f64, u32)> = None;
    let mut used_yaw_bins: BTreeSet<i32> = BTreeSet::new();
    for hyp in &hypotheses {
        let yaw_key = (hyp.yaw_rad * 1000.0).round() as i32;
        if !used_yaw_bins.insert(yaw_key) {
            continue;
        }
        let mut seeds = Vec::with_capacity(2);
        seeds.push(pose_with_rpy(gravity_seed, 0.0, 0.0, hyp.yaw_rad));
        if try_zero_seed {
            seeds.push(pose_with_rpy(LtMapOptPose::identity(), 0.0, 0.0, hyp.yaw_rad));
        }
        for initial in seeds {
            let reg = register_4dof(source, prepared_target, initial, options);
            if !reg.ok {
                continue;
            }
            match registration_passes(&reg, options, true) {
                Err(rej_code) => {
                    if best_rej
                        .as_ref()
                        .map_or(true, |(inc, _, _)| registration_is_better(&reg, inc))
                    {
                        best_rej = Some((reg, hyp.yaw_rad, rej_code));
                    }
                }
                Ok(()) => {
                    if best
                        .as_ref()
                        .map_or(true, |(inc, _)| registration_is_better(&reg, inc))
                    {
                        best = Some((reg, hyp.yaw_rad));
                    }
                }
            }
        }
    }

    let Some((best_reg, best_yaw)) = best else {
        if let Some((rej, rej_yaw, rej_code)) = best_rej {
            diag.yaw_hypothesis_rad = rej_yaw;
            copy_reg_diag(&rej, diag);
            diag.reason_code = rej_code;
        } else {
            diag.reason_code = REASON_REGISTRATION_FAILED;
        }
        return None;
    };

    diag.yaw_hypothesis_rad = best_yaw;
    copy_reg_diag(&best_reg, diag);

    let body_meas = gravity_measurement_to_body(best_reg.transform, map_body_from, map_body_to);
    let corrected_to = compose_pose(map_body_from, body_meas);
    let corr_xy = (corrected_to.x - map_body_to.x).hypot(corrected_to.y - map_body_to.y);
    let corr_z = (corrected_to.z - map_body_to.z).abs();
    let corr_yaw = pose_yaw_difference(corrected_to, map_body_to);
    diag.correction_xy_m = corr_xy;
    diag.correction_z_m = corr_z;
    diag.correction_yaw_rad = corr_yaw;
    let max_corr_xy = scaled_xy_limit(
        options.max_correction_xy_m,
        path_sep_m,
        MAX_DRIFT_SCALED_CORRECTION_M,
    );
    if corr_xy > max_corr_xy
        || corr_z > options.max_correction_z_m
        || corr_yaw > options.max_correction_yaw_rad
    {
        diag.reason_code = REASON_CORRECTION_GATE;
        return None;
    }

    let prepared_source = prepare_source();
    let target_points = &prepared_target.points;
    let mut rev_best: Option<RegistrationResult> = None;
    let mut rev_rej: Option<(RegistrationResult, u32)> = None;
    let mut used_rev_bins: BTreeSet<i32> = BTreeSet::new();
    for hyp in &hypotheses {
        let fwd_init = pose_with_rpy(gravity_seed, 0.0, 0.0, hyp.yaw_rad);
        let rev_init = inverse_pose(fwd_init);
        let rev_yaw = pose_rpy(rev_init)[2];
        let yaw_key = (rev_yaw * 1000.0).round() as i32;
        if !used_rev_bins.insert(yaw_key) {
            continue;
        }
        let mut rev_seeds = Vec::with_capacity(2);
        rev_seeds.push(rev_init);
        if try_zero_seed {
            rev_seeds.push(pose_with_rpy(
                LtMapOptPose::identity(),
                0.0,
                0.0,
                wrap_angle(-hyp.yaw_rad),
            ));
        }
        for seed in rev_seeds {
            let reg = register_4dof(target_points, prepared_source, seed, options);
            if !reg.ok {
                continue;
            }
            match registration_passes(&reg, options, false) {
                Err(rej_code) => {
                    if rev_rej
                        .as_ref()
                        .map_or(true, |(inc, _)| registration_is_better(&reg, inc))
                    {
                        rev_rej = Some((reg, rej_code));
                    }
                }
                Ok(()) => {
                    if rev_best
                        .as_ref()
                        .map_or(true, |inc| registration_is_better(&reg, inc))
                    {
                        rev_best = Some(reg);
                    }
                }
            }
        }
    }

    let Some(reverse_reg) = rev_best else {
        diag.reason_code = rev_rej
            .map(|(_, code)| to_reverse_reason(code))
            .unwrap_or(REASON_REVERSE_REGISTRATION_FAILED);
        return None;
    };

    let round_trip = compose_pose(best_reg.transform, reverse_reg.transform);
    let identity = LtMapOptPose::identity();
    diag.inverse_translation_error_m = pose_translation_distance(round_trip, identity);
    diag.inverse_yaw_error_rad = pose_yaw_difference(round_trip, identity);
    if diag.inverse_translation_error_m > options.max_inverse_translation_m
        || diag.inverse_yaw_error_rad > options.max_inverse_yaw_rad
    {
        diag.reason_code = REASON_INVERSE_CONSISTENCY_GATE;
        return None;
    }

    let is_loop = candidate.from_index.abs_diff(candidate.to_index) >= options.min_index_separation;
    // Normalize raw point-summed Fisher info to bounded effective independent planar observations
    // and floor sigma so loop (Cauchy 4.74) and sequential ICP edges stay properly balanced.
    let (max_eff_n, min_sigma) = if is_loop { (25.0, 0.03) } else { (40.0, 0.025) };
    let planar_n = best_reg.planar_inliers.max(1) as f64;
    let eff_n = planar_n.clamp(1.0, max_eff_n);
    let scale = eff_n / planar_n;
    let mut scaled_hessian = best_reg.information_hessian;
    for row in &mut scaled_hessian {
        for val in row.iter_mut() {
            *val *= scale;
        }
    }
    let sigma = best_reg.information_sigma.max(min_sigma);
    let info_upper = body_right_information_upper(
        &scaled_hessian,
        sigma,
        best_reg.transform,
        gravity_body_pose(map_body_to),
    );
    if !valid_information_upper(&info_upper) {
        diag.reason_code = REASON_INVALID_GRAPH_INFORMATION;
        return None;
    }

    let constraint = LtMapOptEdge {
        from_index: candidate.from_index,
        to_index: candidate.to_index,
        pose_from_to: body_meas,
        information_upper: info_upper,
        // Use Cauchy redescending loss (6-DoF chi2(0.999) scale = 4.74) on loop edges so a
        // rare perceptual-aliasing outlier cannot tear the pose graph, while keeping sequential edges L2.
        robust_kernel: if is_loop { LT_MAP_OPT_KERNEL_CAUCHY } else { LT_MAP_OPT_KERNEL_L2 },
        _pad: 0,
        robust_delta: if is_loop { 4.74 } else { 0.0 },
    };
    let correction = compose_pose(corrected_to, inverse_pose(map_body_to));
    Some(VerifiedCandidate {
        constraint,
        diagnostic_index: 0,
        correction,
    })
}

/// Verify a single sequential (or bridge) edge using pre-built target and lazily built source.
pub fn verify_sequential_prepared(
    from_index: usize,
    to_index: usize,
    poses: &[LtMapOptPose],
    prepared_target: &PreparedCloud,
    prepared_source: &PreparedCloud,
    options: &LtMapOptLoopOptions,
) -> (Option<LtMapOptEdge>, LtMapOptCandidateDiag) {
    let mut diag = LtMapOptCandidateDiag::default();
    let cand = Candidate {
        from_index,
        to_index,
        descriptor_score: 0.0,
        descriptor_margin: 0.0,
        descriptor_yaw_margin: 0.0,
        yaw_hypotheses: Vec::new(),
    };
    let verified = verify_candidate_inner(
        &cand,
        poses,
        0.0,
        prepared_target,
        &prepared_source.points,
        || prepared_source,
        options,
        &mut diag,
    );
    (verified.map(|v| v.constraint), diag)
}

// ============================================================================
// Consensus & Full Cached Loop Verification Pipeline
// ============================================================================

fn correction_consistent(
    lhs: &VerifiedCandidate,
    rhs: &VerifiedCandidate,
    options: &LtMapOptLoopOptions,
) -> bool {
    let lhs_rpy = pose_rpy(lhs.correction);
    let rhs_rpy = pose_rpy(rhs.correction);
    pose_translation_distance(lhs.correction, rhs.correction) <= options.consensus_translation_m
        && wrap_angle(lhs_rpy[2] - rhs_rpy[2]).abs() <= options.consensus_yaw_rad
}

pub struct LoopBatchOutput {
    pub constraints: Vec<LtMapOptEdge>,
    pub diagnostics: Vec<LtMapOptCandidateDiag>,
    pub candidate_count: usize,
    pub geometrically_verified_count: usize,
    pub accepted_constraint_count: usize,
    pub consensus_support_count: usize,
    pub rejected_count: usize,
}

fn apply_consensus(
    verified: &[VerifiedCandidate],
    diagnostics: &mut [LtMapOptCandidateDiag],
    options: &LtMapOptLoopOptions,
) -> Vec<LtMapOptEdge> {
    let mut accepted_edges = Vec::new();
    if verified.is_empty() {
        return accepted_edges;
    }
    let mut assigned = vec![false; verified.len()];
    for index in 0..verified.len() {
        if assigned[index] {
            continue;
        }
        let mut cluster = vec![index];
        // Track whether this cluster advances in the same (+1) or reverse (-1) corridor direction.
        let mut cluster_dir: Option<i8> = None;
        for other in (index + 1)..verified.len() {
            if assigned[other] {
                continue;
            }
            let lhs = &verified[index].constraint;
            let rhs = &verified[other].constraint;
            let from_gap = lhs.from_index.abs_diff(rhs.from_index);
            let to_gap = lhs.to_index.abs_diff(rhs.to_index);
            let from_step = (rhs.from_index as i64) - (lhs.from_index as i64);
            let to_step = (rhs.to_index as i64) - (lhs.to_index as i64);
            let step_gap = from_gap.abs_diff(to_gap);
            let pair_dir = if (from_step > 0 && to_step > 0) || (from_step < 0 && to_step < 0) {
                1i8
            } else if (from_step > 0 && to_step < 0) || (from_step < 0 && to_step > 0) {
                -1i8
            } else {
                0i8
            };
            if from_gap > 0
                && to_gap > 0
                && pair_dir != 0
                && cluster_dir.is_none_or(|dir| dir == pair_dir)
                && from_gap <= options.consensus_anchor_tolerance
                && to_gap <= options.consensus_anchor_tolerance
                && step_gap <= options.consensus_step_tolerance
                && correction_consistent(&verified[index], &verified[other], options)
            {
                cluster_dir = Some(pair_dir);
                cluster.push(other);
            }
        }
        let accepted =
            options.require_consensus == 0 || cluster.len() >= options.min_consistent_matches;
        if !accepted {
            for &member in &cluster {
                assigned[member] = true;
                let d = &mut diagnostics[verified[member].diagnostic_index];
                d.accepted = 0;
                d.reason_code = REASON_CONSENSUS_GATE;
            }
            continue;
        }

        let mut best_member = cluster[0];
        for &member in &cluster {
            assigned[member] = true;
            let cand_rmse = diagnostics[verified[member].diagnostic_index].rmse_m;
            let best_rmse = diagnostics[verified[best_member].diagnostic_index].rmse_m;
            if cand_rmse < best_rmse {
                best_member = member;
            }
        }
        let best_diag = &mut diagnostics[verified[best_member].diagnostic_index];
        best_diag.accepted = 1;
        best_diag.reason_code = REASON_ACCEPTED;
        accepted_edges.push(verified[best_member].constraint);
        for &member in &cluster {
            if member == best_member {
                continue;
            }
            let sup = &mut diagnostics[verified[member].diagnostic_index];
            sup.accepted = 0;
            sup.reason_code = REASON_CONSENSUS_SUPPORT;
        }
    }
    accepted_edges
}

/// Complete cached loop-closure verification pipeline (parallel & bit-deterministic).
pub fn verify_loop_constraints_cached(
    body_clouds: &[&[LtMapOptPoint]],
    poses: &[LtMapOptPose],
    options: &LtMapOptLoopOptions,
) -> Result<LoopBatchOutput, String> {
    if body_clouds.len() != poses.len() {
        return Err("body_clouds count must match pose count".to_string());
    }
    validate_loop_options(options).map_err(|s| s.to_string())?;
    validate_keyframes(poses)?;

    let queries = collect_spatial_queries(poses, options);
    if queries.is_empty() {
        return Ok(LoopBatchOutput {
            constraints: Vec::new(),
            diagnostics: Vec::new(),
            candidate_count: 0,
            geometrically_verified_count: 0,
            accepted_constraint_count: 0,
            consensus_support_count: 0,
            rejected_count: 0,
        });
    }
    let (needed_anchors, _) = collect_needed_indices(&queries, poses.len(), options.submap_half_window);

    let anchor_data = parallel_fill(needed_anchors.len(), |k| {
        let index = needed_anchors[k];
        let dense = build_submap_unstrided(body_clouds, poses, index, options);
        let was_strided = dense.len() > options.max_points_per_submap;
        let submap = gravity_aligned_cloud(
            &stride_points(&dense, options.max_points_per_submap),
            poses[index],
        );
        let desc = make_descriptor(&submap, options);
        (index, submap, desc, was_strided)
    });

    let mut gravity_submaps: Vec<Vec<LtMapOptPoint>> = vec![Vec::new(); poses.len()];
    let mut descriptors: Vec<Descriptor> = vec![Descriptor::default(); poses.len()];
    let mut submap_strided: Vec<bool> = vec![false; poses.len()];
    for (idx, submap, desc, strided) in anchor_data {
        gravity_submaps[idx] = submap;
        descriptors[idx] = desc;
        submap_strided[idx] = strided;
    }

    let path = cumulative_path(poses);
    let candidates = score_spatial_queries(&queries, poses, options, &descriptors);
    let candidate_count = candidates.len();

    let workers = if candidate_count > 0 {
        crate::map_opt_worker_threads(8, 8).min(candidate_count)
    } else {
        1
    };
    let nested_threads = if workers > 1 {
        1
    } else {
        crate::map_opt_worker_threads(6, 6)
    };

    let prepared_submaps: Vec<OnceLock<PreparedCloud>> =
        (0..poses.len()).map(|_| OnceLock::new()).collect();
    let get_prepared = |index: usize| -> &PreparedCloud {
        prepared_submaps[index].get_or_init(|| {
            if submap_strided[index] {
                let dense_grav = gravity_aligned_cloud(
                    &build_submap_unstrided(body_clouds, poses, index, options),
                    poses[index],
                );
                PreparedCloud::build_with_support_inner(
                    gravity_submaps[index].clone(),
                    Some(&dense_grav),
                    options,
                    nested_threads,
                )
            } else {
                PreparedCloud::build_with_support_inner(
                    gravity_submaps[index].clone(),
                    None,
                    options,
                    nested_threads,
                )
            }
        })
    };

    // Work-stealing parallel verification across candidates.
    let mut diagnostics = vec![LtMapOptCandidateDiag::default(); candidate_count];
    let mut verified_slots: Vec<Option<VerifiedCandidate>> =
        (0..candidate_count).map(|_| None).collect();

    if candidate_count > 0 {
        if workers <= 1 {
            for k in 0..candidate_count {
                let c = &candidates[k];
                let tgt = get_prepared(c.from_index);
                let src = &gravity_submaps[c.to_index];
                verified_slots[k] = verify_candidate_inner(
                    c,
                    poses,
                    path[c.to_index] - path[c.from_index],
                    tgt,
                    src,
                    || get_prepared(c.to_index),
                    options,
                    &mut diagnostics[k],
                );
            }
        } else {
            let next_idx = AtomicUsize::new(0);
            let cand_ref = &candidates;
            let grav_ref = &gravity_submaps;
            let path_ref = &path;
            let get_prep_ref = &get_prepared;
            let results: Vec<(usize, LtMapOptCandidateDiag, Option<VerifiedCandidate>)> =
                std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(workers);
                    for _ in 0..workers {
                        handles.push(scope.spawn(|| {
                            let mut local = Vec::new();
                            loop {
                                let k = next_idx.fetch_add(1, AtomicOrdering::Relaxed);
                                if k >= candidate_count {
                                    break;
                                }
                                let c = &cand_ref[k];
                                let mut d = LtMapOptCandidateDiag::default();
                                let tgt = get_prep_ref(c.from_index);
                                let src = &grav_ref[c.to_index];
                                let v = verify_candidate_inner(
                                    c,
                                    poses,
                                    path_ref[c.to_index] - path_ref[c.from_index],
                                    tgt,
                                    src,
                                    || get_prep_ref(c.to_index),
                                    options,
                                    &mut d,
                                );
                                local.push((k, d, v));
                            }
                            local
                        }));
                    }
                    let mut all = Vec::with_capacity(candidate_count);
                    for h in handles {
                        if let Ok(local) = h.join() {
                            all.extend(local);
                        }
                    }
                    all
                });
            for (k, d, v) in results {
                diagnostics[k] = d;
                verified_slots[k] = v;
            }
        }
    }

    let mut verified = Vec::with_capacity(candidate_count);
    for (k, slot) in verified_slots.into_iter().enumerate() {
        if let Some(mut v) = slot {
            v.diagnostic_index = k;
            verified.push(v);
        }
    }
    let geometrically_verified_count = verified.len();
    let constraints = apply_consensus(&verified, &mut diagnostics, options);
    let accepted_constraint_count = constraints.len();
    let consensus_support_count = diagnostics
        .iter()
        .filter(|d| d.reason_code == REASON_CONSENSUS_SUPPORT)
        .count();
    let non_rejected = accepted_constraint_count + consensus_support_count;
    let rejected_count = candidate_count.saturating_sub(non_rejected);

    Ok(LoopBatchOutput {
        constraints,
        diagnostics,
        candidate_count,
        geometrically_verified_count,
        accepted_constraint_count,
        consensus_support_count,
        rejected_count,
    })
}

// ============================================================================
// Full 6-DoF Huber Point-to-Plane Registration (General SE(3) Alignment)
// ============================================================================

fn solve_spd_6x6(a: &Mat6, b: &[f64; 6]) -> Option<[f64; 6]> {
    let mut l = [[0.0_f64; 6]; 6];
    for i in 0..6 {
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
    let mut y = [0.0; 6];
    for i in 0..6 {
        let mut sum = b[i];
        for k in 0..i {
            sum -= l[i][k] * y[k];
        }
        y[i] = sum / l[i][i];
    }
    let mut x = [0.0; 6];
    for i in (0..6).rev() {
        let mut sum = y[i];
        for k in (i + 1)..6 {
            sum -= l[k][i] * x[k];
        }
        x[i] = sum / l[i][i];
    }
    if x.iter().all(|v| v.is_finite()) {
        Some(x)
    } else {
        None
    }
}

/// 6-DoF Huber-weighted point-to-plane SE(3) registration against a `PreparedCloud`.
pub fn register_6dof_p2plane(
    source: &[LtMapOptPoint],
    prepared_target: &PreparedCloud,
    initial: LtMapOptPose,
    config: &LtMapOptIcp6Config,
) -> LtMapOptIcp6Result {
    let mut out = LtMapOptIcp6Result {
        transform: initial,
        ..Default::default()
    };
    if source.len() < config.min_inliers
        || prepared_target.points.len() < config.min_inliers
        || !config.max_correspondence_distance_m.is_finite()
        || config.max_correspondence_distance_m <= 0.0
        || config.max_iterations == 0
    {
        return out;
    }

    let tf0 = RigidTransform::from_pose(initial);
    let mut cur_r = tf0.r;
    let mut cur_t = tf0.t;
    let max_d2 = config.max_correspondence_distance_m * config.max_correspondence_distance_m;
    let huber = config.huber_delta_m.max(1e-4);
    let mut best_r = cur_r;
    let mut best_t = cur_t;
    let mut best_hessian = [[0.0; 6]; 6];
    let mut best_inliers = 0usize;
    let mut best_rmse = -1.0;
    let mut best_cost = f64::INFINITY;
    let mut prev_cost = f64::INFINITY;
    let mut lambda = 1e-4_f64;

    // Pre-filter and widen finite source points once instead of every ICP iteration.
    let finite_src: Vec<[f64; 3]> = source
        .iter()
        .filter(|sp| sp.is_finite())
        .map(|sp| [sp.x as f64, sp.y as f64, sp.z as f64])
        .collect();
    if finite_src.len() < config.min_inliers {
        return out;
    }

    // Spawn persistent scoped helpers once across all ICP iterations when cloud size amortizes spawn.
    let icp_workers = if finite_src.len() >= 32_768 {
        crate::map_opt_worker_threads(4, 4)
            .min(finite_src.len() / 8_192)
            .max(1)
    } else {
        1
    };

    type IcpPartial = ([[f64; 6]; 6], [f64; 6], usize, f64, f64);

    let accum_chunk = |slice: &[[f64; 3]], cur_r: &[[f64; 3]; 3], cur_t: [f64; 3]| -> IcpPartial {
        let mut h = [[0.0; 6]; 6];
        let mut g = [0.0; 6];
        let mut inliers = 0usize;
        let mut sq_sum = 0.0;
        let mut huber_sum = 0.0;
        for &p_src in slice {
            let rp = mat3_vec(cur_r, p_src);
            let q = [rp[0] + cur_t[0], rp[1] + cur_t[1], rp[2] + cur_t[2]];
            let q_pt = LtMapOptPoint {
                x: q[0] as f32,
                y: q[1] as f32,
                z: q[2] as f32,
                intensity: 0.0,
            };
            let Some((tgt_idx, _)) = prepared_target.match_index.nearest_within_strict(q_pt, max_d2)
            else {
                continue;
            };
            let normal = prepared_target.normals[tgt_idx];
            if !normal.valid {
                continue;
            }
            let tp = prepared_target.points[tgt_idx];
            let n = normal.unit;
            let res = n[0] * (q[0] - tp.x as f64)
                + n[1] * (q[1] - tp.y as f64)
                + n[2] * (q[2] - tp.z as f64);
            let abs_res = res.abs();
            let (w, loss) = if abs_res <= huber {
                (1.0, 0.5 * res * res)
            } else {
                (huber / abs_res, huber * (abs_res - 0.5 * huber))
            };
            // Perturb around cur_t: q' = (cur_t + dt) + exp([dw]_x) * rp, keeping J and dt
            // invariant to distance from the map origin.
            let rpxn = cross3(rp, n);
            let j = [rpxn[0], rpxn[1], rpxn[2], n[0], n[1], n[2]];
            for r in 0..6 {
                let wjr = w * j[r];
                g[r] += wjr * res;
                for c in r..6 {
                    h[r][c] += wjr * j[c];
                }
            }
            sq_sum += res * res;
            huber_sum += loss;
            inliers += 1;
        }
        (h, g, inliers, sq_sum, huber_sum)
    };

    let mut aborted = false;
    let mut step_lm = |iter: usize,
                       cur_r: &mut [[f64; 3]; 3],
                       cur_t: &mut [f64; 3],
                       mut h: [[f64; 6]; 6],
                       g: [f64; 6],
                       inliers: usize,
                       sq_sum: f64,
                       huber_sum: f64|
     -> bool {
        for r in 0..6 {
            for c in (r + 1)..6 {
                h[c][r] = h[r][c];
            }
        }
        if inliers < config.min_inliers {
            if best_inliers < config.min_inliers {
                aborted = true;
            }
            return false;
        }
        let cur_rmse = (sq_sum / (inliers as f64)).sqrt();
        let cur_cost = huber_sum / (inliers as f64);
        if cur_cost < best_cost {
            best_cost = cur_cost;
            best_r = *cur_r;
            best_t = *cur_t;
            best_hessian = h;
            best_inliers = inliers;
            best_rmse = cur_rmse;
        }
        if iter > 0 {
            if cur_cost < prev_cost {
                lambda = (lambda * 0.5).max(1e-6);
            } else {
                // Damp out correspondence-flip oscillations near the minimum.
                lambda = (lambda * 4.0).min(1e2);
            }
        }
        prev_cost = cur_cost;

        let mut damped = h;
        for k in 0..6 {
            damped[k][k] += lambda * h[k][k].max(1.0) + 1e-6;
        }
        let neg_g = [-g[0], -g[1], -g[2], -g[3], -g[4], -g[5]];
        let Some(delta) = solve_spd_6x6(&damped, &neg_g) else {
            if best_inliers < config.min_inliers {
                aborted = true;
            }
            return false;
        };
        let dr = so3_exp([delta[0], delta[1], delta[2]]);
        *cur_r = mat3_mul(&dr, cur_r);
        *cur_t = [cur_t[0] + delta[3], cur_t[1] + delta[4], cur_t[2] + delta[5]];

        out.iterations = iter + 1;
        let d_rot = (delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]).sqrt();
        let d_trans = (delta[3] * delta[3] + delta[4] * delta[4] + delta[5] * delta[5]).sqrt();
        if d_trans < config.convergence_translation_m && d_rot < config.convergence_rotation_rad {
            best_r = *cur_r;
            best_t = *cur_t;
            best_hessian = h;
            best_inliers = inliers;
            best_rmse = cur_rmse;
            out.converged = 1;
            return false;
        }
        true
    };

    if icp_workers <= 1 {
        for iter in 0..config.max_iterations {
            let (h, g, inliers, sq_sum, huber_sum) = accum_chunk(&finite_src, &cur_r, cur_t);
            if !step_lm(iter, &mut cur_r, &mut cur_t, h, g, inliers, sq_sum, huber_sum) {
                break;
            }
        }
    } else {
        let chunk_len = finite_src.len().div_ceil(icp_workers);
        let slices: Vec<&[[f64; 3]]> = finite_src.chunks(chunk_len).collect();
        let active_workers = slices.len();
        let start_bar = std::sync::Barrier::new(active_workers);
        let end_bar = std::sync::Barrier::new(active_workers);
        let iter_pose: std::sync::Mutex<Option<([[f64; 3]; 3], [f64; 3])>> =
            std::sync::Mutex::new(None);
        let helper_partials: Vec<std::sync::Mutex<IcpPartial>> = (1..active_workers)
            .map(|_| std::sync::Mutex::new(([[0.0; 6]; 6], [0.0; 6], 0, 0.0, 0.0)))
            .collect();

        std::thread::scope(|s| {
            let start_ref = &start_bar;
            let end_ref = &end_bar;
            let pose_ref = &iter_pose;
            let accum_ref = &accum_chunk;
            for (&slice, slot) in slices[1..].iter().zip(helper_partials.iter()) {
                s.spawn(move || loop {
                    start_ref.wait();
                    let Some((r_val, t_val)) = *pose_ref.lock().unwrap() else {
                        break;
                    };
                    *slot.lock().unwrap() = accum_ref(slice, &r_val, t_val);
                    end_ref.wait();
                });
            }

            for iter in 0..config.max_iterations {
                *pose_ref.lock().unwrap() = Some((cur_r, cur_t));
                start_ref.wait();
                let p0 = accum_ref(slices[0], &cur_r, cur_t);
                end_ref.wait();

                let (mut h_tot, mut g_tot, mut inl_tot, mut sq_tot, mut hub_tot) = p0;
                for slot in &helper_partials {
                    let (ph, pg, pi, psq, phub) = *slot.lock().unwrap();
                    for r in 0..6 {
                        g_tot[r] += pg[r];
                        for c in r..6 {
                            h_tot[r][c] += ph[r][c];
                        }
                    }
                    inl_tot += pi;
                    sq_tot += psq;
                    hub_tot += phub;
                }
                if !step_lm(
                    iter,
                    &mut cur_r,
                    &mut cur_t,
                    h_tot,
                    g_tot,
                    inl_tot,
                    sq_tot,
                    hub_tot,
                ) {
                    break;
                }
            }
            *pose_ref.lock().unwrap() = None;
            start_ref.wait();
        });
    }

    if aborted {
        return out;
    }

    let sigma2 = (best_rmse * best_rmse).max(1e-6);
    let mut info = [[0.0; 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            info[r][c] = best_hessian[r][c] / sigma2;
        }
    }
    out.ok = 1;
    out.transform = pose_from_rt(&best_r, best_t);
    out.inliers = best_inliers;
    out.inlier_ratio = (best_inliers as f64) / (source.len() as f64);
    out.rmse_m = best_rmse;
    out.information_upper = pack_upper_21(&info);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn peaked_descriptor(peak_bin: usize, strength: f64) -> Descriptor {
        let angular_bins = 36usize;
        let features_per_angle = 20usize;
        let mut values = vec![0.0_f64; angular_bins * features_per_angle];
        values[peak_bin * features_per_angle] = strength;
        values[((peak_bin + 7) % angular_bins) * features_per_angle + 1] = 0.5 * strength;
        let norm = values.iter().map(|&v| v * v).sum::<f64>().sqrt();
        for v in &mut values {
            *v /= norm;
        }
        Descriptor {
            angular_bins,
            features_per_angle,
            values,
        }
    }

    // One high-scoring room must not starve loop candidates in distant 10 m spatial bins.
    #[test]
    fn region_quota_stops_starvation() {
        let mut opts = LtMapOptLoopOptions::default();
        opts.max_total_candidates = 12;
        opts.max_candidates_per_anchor = 3;
        opts.descriptor_min_similarity = 0.50;
        opts.descriptor_min_margin = 0.01;
        opts.descriptor_min_yaw_margin = 0.01;

        // 40 poses: Room A at (0,0) has 16 anchors (indices 0..16, revisited at 16..28),
        // Room B at (50,0) has 6 anchors (indices 28..34, revisited at 34..40).
        let mut poses = Vec::with_capacity(40);
        let mut descs = Vec::with_capacity(40);
        let mut queries = Vec::new();
        for i in 0..28 {
            poses.push(LtMapOptPose { x: (i % 4) as f64 * 0.5, ..Default::default() });
            descs.push(peaked_descriptor(0, 1.0));
        }
        for i in 28..40 {
            poses.push(LtMapOptPose { x: 50.0 + (i % 4) as f64 * 0.5, ..Default::default() });
            // Slightly noisier revisit in Room B (cosine similarity ~0.85 vs Room A's 1.0).
            let mut d = peaked_descriptor(12, 1.0);
            if i >= 34 {
                d.values[15 * 20 + 2] = 0.6;
                let n = d.values.iter().map(|&v| v * v).sum::<f64>().sqrt();
                for v in &mut d.values {
                    *v /= n;
                }
            }
            descs.push(d);
        }
        for to in 16..28 {
            queries.push(SpatialQuery {
                to_index: to,
                from_indices: vec![0, 1, 2],
            });
        }
        for to in 34..40 {
            queries.push(SpatialQuery {
                to_index: to,
                from_indices: vec![28, 29, 30],
            });
        }

        let selected = score_spatial_queries(&queries, &poses, &opts, &descs);
        assert_eq!(selected.len(), 12);
        let room_b: Vec<&Candidate> = selected.iter().filter(|c| c.to_index >= 34).collect();
        assert!(
            room_b.len() >= 4,
            "Room B starved by Room A: only {} candidates selected",
            room_b.len()
        );
        let mut room_b_anchors: Vec<usize> = room_b.iter().map(|c| c.to_index).collect();
        room_b_anchors.sort_unstable();
        room_b_anchors.dedup();
        assert!(
            room_b_anchors.len() >= 2,
            "Room B must span >= 2 distinct anchors for consensus"
        );
    }

    // Candidate XY radius and max XY correction scale modestly with path separation and cap cleanly.
    #[test]
    fn path_scaled_xy_radius() {
        let opts = LtMapOptLoopOptions::default();
        // 350 m square loop (88 m per side) returning 9.5 m away from origin due to drift.
        let mut poses = Vec::with_capacity(352);
        for i in 0..88 {
            poses.push(LtMapOptPose { x: i as f64, y: 0.0, ..Default::default() });
        }
        for i in 0..88 {
            poses.push(LtMapOptPose { x: 88.0, y: i as f64, ..Default::default() });
        }
        for i in 0..88 {
            poses.push(LtMapOptPose { x: 88.0 - i as f64, y: 88.0, ..Default::default() });
        }
        for i in 0..88 {
            let frac = (264 + i) as f64 / 351.0;
            poses.push(LtMapOptPose {
                x: 9.5 * frac,
                y: 88.0 - i as f64,
                ..Default::default()
            });
        }

        let queries = collect_spatial_queries(&poses, &opts);
        let last_idx = poses.len() - 1;
        let found_origin = queries
            .iter()
            .find(|q| q.to_index == last_idx)
            .is_some_and(|q| q.from_indices.contains(&0));
        assert!(
            found_origin,
            "expected 350 m loop with 9.5 m drift to find origin via scaled XY radius"
        );
        assert!((scaled_xy_limit(6.0, 2000.0, MAX_DRIFT_SCALED_RADIUS_M) - 18.0).abs() < 1e-9);
        assert!((scaled_xy_limit(3.0, 400.0, MAX_DRIFT_SCALED_CORRECTION_M) - 12.0).abs() < 1e-9);
    }

    // Specular Fresnel glass peak (>= 155) inside a voxel is preserved without mean
    // dilution and survives stride thinning when max_points < occupied voxels.
    #[test]
    fn voxel_downsample_preserves_specular_glass_peak() {
        let mut pts = vec![
            LtMapOptPoint { x: 1.01, y: 0.01, z: 0.50, intensity: 10.0 },
            LtMapOptPoint { x: 1.02, y: 0.02, z: 0.51, intensity: 12.0 },
            LtMapOptPoint { x: 1.03, y: 0.02, z: 0.52, intensity: 255.0 }, // glass peak
            LtMapOptPoint { x: 1.04, y: 0.03, z: 0.51, intensity: 14.0 },
        ];
        // Add 20 diffuse voxels so max_points=10 forces stride=2 thinning.
        for i in 0..20 {
            pts.push(LtMapOptPoint {
                x: 2.0 + i as f32 * 0.20,
                y: 0.0,
                z: 0.5,
                intensity: 20.0,
            });
        }
        let ds = voxel_downsample(&pts, 0.06, 10);
        let peak = ds.iter().find(|p| p.intensity >= 250.0);
        assert!(peak.is_some(), "255 Fresnel glass peak must survive centroid & stride thinning");
        let peak = peak.unwrap();
        assert!((peak.x - 1.03).abs() < 1e-5 && (peak.z - 0.52).abs() < 1e-5);
    }
}
