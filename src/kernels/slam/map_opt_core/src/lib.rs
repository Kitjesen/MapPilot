//! LingTu zero-dependency Rust SLAM pose-graph optimization, loop-closure ICP,
//! online incremental loop-closure backend, and map assembly compute kernel (`lingtu_map_opt_core`).

#![forbid(unsafe_code)]

pub mod assembly;
pub mod btc;
pub mod cloud_io;
pub mod constraints;
pub mod fgo_smoother;
pub mod georef;
pub mod gnss_adaptive;
pub mod imu_preint;
pub mod lidar_ba;
pub mod loop_icp;
pub mod map;
pub mod online_backend;
pub mod pgo;
pub mod pipeline;
pub mod place_rec;
pub mod pose_math;
pub mod se3;
pub mod vgicp;

pub use btc::{extract_btc_frame, BtcFrame, BtcIndex, BtcMatch, BtcPlane, BtcTriangle};
pub use fgo_smoother::{
    default_fgo_imu_noise, gravity_tilt_angle_rad, lidar_residual_and_jacobians, FgoConfig,
    FgoGnssFactor, FgoKernel, FgoLidarFactor, FgoNode, FgoReport, FgoZuptFactor,
    FixedLagImuSmoother, GaussianPrior15,
};
pub use georef::{
    enu_to_lla, estimate_4dof_enu_to_map, lla_to_ecef, lla_to_enu, read_georef_json,
    read_gnss_priors_txt, write_georef_json, write_gnss_priors_txt, GnssKeyframePrior, MapGeoRef,
    GEOREF_FILENAME, GNSS_PRIORS_FILENAME,
};
pub use gnss_adaptive::{
    adapt_gnss_priors_by_lio_consistency, GnssAdaptiveConfig, GnssAdaptiveReport,
};
pub use imu_preint::{
    so3_right_jacobian, ImuNoiseParams, ImuPreintegrator, NavState, DEFAULT_GRAVITY_WORLD,
};
pub use lidar_ba::{
    hba_passes_safety_gate, run_hba, run_hba_streaming, run_hba_with_cancel, run_lidar_ba,
    run_sliding_window_ba, HbaConfig, LidarBaConfig, LidarBaReport, OnlineWindowBaConfig,
};

pub use loop_icp::{
    FlatKdTree, LoopBatchOutput, LtMapOptCandidateDiag, LtMapOptIcp6Config, LtMapOptIcp6Result,
    LtMapOptLoopOptions, LtMapOptPlaneInfo, LtMapOptPlaneSample, PreparedCloud,
};
pub use online_backend::{
    LtMapOptOnlineConfig, LtMapOptOnlineLoopResult, OnlineBackend, OnlinePreviewGrid,
    LT_MAP_OPT_ONLINE_REASON_ACCEPTED, LT_MAP_OPT_ONLINE_REASON_AMBIGUOUS_PLACE,
    LT_MAP_OPT_ONLINE_REASON_CANDIDATE_BUDGET_PENDING,
    LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT,
    LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_PENDING, LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED,
    LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED, LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY,
    LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM, LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE,
    LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED, LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY,
};
pub use pgo::{
    evaluate_gravity_prior, solve_6dof_gravity_pgo, solve_6dof_gravity_pgo_with_gnss_alignment,
    solve_6dof_gravity_pgo_with_priors, solve_gravity_pgo, solve_gravity_pgo_with_gnss_alignment,
    solve_gravity_pgo_with_priors, LtMapOptEdge,
    LtMapOptGnssPrior, LtMapOptGravityPrior, LtMapOptPgoConfig, LtMapOptPgoReport,
    LT_MAP_OPT_KERNEL_CAUCHY, LT_MAP_OPT_KERNEL_HUBER, LT_MAP_OPT_KERNEL_L2,
    LT_MAP_OPT_PGO_DISCONNECTED, LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT,
    LT_MAP_OPT_PGO_INVALID_CONSTRAINT, LT_MAP_OPT_PGO_INVALID_GRAVITY_REF,
    LT_MAP_OPT_PGO_INVALID_INPUT, LT_MAP_OPT_PGO_INVALID_POSE, LT_MAP_OPT_PGO_NO_CONSTRAINTS,
    LT_MAP_OPT_PGO_OK, LT_MAP_OPT_PGO_QUALITY_FAILED, LT_MAP_OPT_PGO_SOLVER_FAILED,
    LT_MAP_OPT_SOLVER_PCG, LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
};
pub use se3::{LtMapOptPoint, LtMapOptPose};
pub use place_rec::{PcmCandidate, PcmResult, PcmVerifier, ScanContext, ScanContextMatch};
pub use vgicp::{register_vgicp, VgicpConfig, VgicpResult, VoxelGaussianMap};

pub(crate) fn map_opt_worker_threads(default: usize, max: usize) -> usize {
    let hw = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .max(1);
    let cap = max.max(1).min(hw);
    std::env::var("LINGTU_MAP_OPT_THREADS")
        .ok()
        .and_then(|v| v.trim().parse::<usize>().ok())
        .filter(|&v| v > 0)
        .or_else(|| {
            std::env::var("LINGTU_MAP_THREADS")
                .ok()
                .and_then(|v| v.trim().parse::<usize>().ok())
                .filter(|&v| v > 0)
        })
        .map(|v| v.clamp(1, cap))
        .unwrap_or_else(|| default.clamp(1, cap))
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_io_cli;
