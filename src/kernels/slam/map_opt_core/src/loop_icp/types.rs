use crate::se3::{is_valid_pose, LtMapOptPose};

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

pub fn reason_to_cstr_bytes(code: u32) -> &'static [u8] {
    match code {
        REASON_VERIFIED => b"verified\0",
        REASON_ACCEPTED => b"accepted\0",
        REASON_INSUFFICIENT_POINTS => b"insufficient_points\0",
        REASON_INSUFFICIENT_CORRESPONDENCES => b"insufficient_correspondences\0",
        REASON_INSUFFICIENT_TRIMMED_CORRESPONDENCES => b"insufficient_trimmed_correspondences\0",
        REASON_INSUFFICIENT_FINAL_INLIERS => b"insufficient_final_inliers\0",
        REASON_INSUFFICIENT_REFINED_INLIERS => b"insufficient_refined_inliers\0",
        REASON_OVERLAP_GATE => b"overlap_gate\0",
        REASON_RESIDUAL_GATE => b"residual_gate\0",
        REASON_GEOMETRY_SPAN_GATE => b"geometry_span_gate\0",
        REASON_INSUFFICIENT_PLANAR_CORRESPONDENCES => b"insufficient_planar_correspondences\0",
        REASON_POINT_TO_PLANE_RANK_GATE => b"point_to_plane_rank_gate\0",
        REASON_POINT_TO_PLANE_CONDITION_GATE => b"point_to_plane_condition_gate\0",
        REASON_INFORMATION_NOISE_OR_RANK_GATE => b"information_noise_or_rank_gate\0",
        REASON_REGISTRATION_FAILED => b"registration_failed\0",
        REASON_CORRECTION_GATE => b"correction_gate\0",
        REASON_REVERSE_REGISTRATION_FAILED => b"reverse_registration_failed\0",
        REASON_REVERSE_OVERLAP_GATE => b"reverse_overlap_gate\0",
        REASON_REVERSE_RESIDUAL_GATE => b"reverse_residual_gate\0",
        REASON_REVERSE_GEOMETRY_SPAN_GATE => b"reverse_geometry_span_gate\0",
        REASON_REVERSE_INSUFFICIENT_PLANAR_CORRESPONDENCES => {
            b"reverse_insufficient_planar_correspondences\0"
        }
        REASON_REVERSE_POINT_TO_PLANE_RANK_GATE => b"reverse_point_to_plane_rank_gate\0",
        REASON_REVERSE_POINT_TO_PLANE_CONDITION_GATE => b"reverse_point_to_plane_condition_gate\0",
        REASON_REVERSE_INFORMATION_NOISE_OR_RANK_GATE => {
            b"reverse_information_noise_or_rank_gate\0"
        }
        REASON_INVERSE_CONSISTENCY_GATE => b"inverse_consistency_gate\0",
        REASON_INVALID_GRAPH_INFORMATION => b"invalid_graph_information\0",
        REASON_CONSENSUS_GATE => b"consensus_gate\0",
        REASON_CONSENSUS_SUPPORT => b"consensus_support\0",
        REASON_REVERSE_INSUFFICIENT_POINTS => b"reverse_insufficient_points\0",
        REASON_REVERSE_INSUFFICIENT_CORRESPONDENCES => b"reverse_insufficient_correspondences\0",
        REASON_REVERSE_INSUFFICIENT_TRIMMED_CORRESPONDENCES => {
            b"reverse_insufficient_trimmed_correspondences\0"
        }
        REASON_REVERSE_INSUFFICIENT_FINAL_INLIERS => b"reverse_insufficient_final_inliers\0",
        REASON_REVERSE_INSUFFICIENT_REFINED_INLIERS => b"reverse_insufficient_refined_inliers\0",
        _ => b"\0",
    }
}

pub(super) fn to_reverse_reason(code: u32) -> u32 {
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
