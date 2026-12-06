pub(super) const MIN_GICP_POINTS: usize = 20;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamPlaneFit {
    pub normal: [f64; 3],
    pub center: [f64; 3],
    pub d: f64,
    pub rmse: f64,
    pub planarity: f64,
    pub valid: u32,
    pub _pad: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamProbabilityPlane {
    pub normal: [f64; 3],
    pub center: [f64; 3],
    /// Row-major 6x6 joint covariance of `[unit_normal, center]`.
    pub covariance: [f64; 36],
    pub radius: f64,
    pub support_points: usize,
}

impl Default for LtSlamProbabilityPlane {
    fn default() -> Self {
        Self {
            normal: [0.0; 3],
            center: [0.0; 3],
            covariance: [0.0; 36],
            radius: 0.0,
            support_points: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpEvalResult {
    pub fitness: f64,
    pub squared_error: f64,
    pub pos_cov_trace: f64,
    pub evaluated_points: i32,
    pub inliers: i32,
    pub converged: u8,
    pub _pad: [u8; 7],
}

impl Default for LtSlamIcpEvalResult {
    fn default() -> Self {
        Self {
            fitness: -1.0,
            squared_error: 0.0,
            pos_cov_trace: -1.0,
            evaluated_points: 0,
            inliers: -1,
            converged: 0,
            _pad: [0; 7],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpPlanarConfig {
    pub max_correspondence_distance_m: f64,
    pub max_xy_m: f64,
    pub max_z_m: f64,
    pub max_yaw_rad: f64,
    pub max_iterations: i32,
    pub compute_covariance: u8,
    pub _pad: [u8; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpPlanarResult {
    pub transform_col_major: [f32; 16],
    pub fitness_score: f64,
    pub pos_cov_trace: f64,
    pub iterations: i32,
    pub inliers: i32,
    pub evaluated_points: i32,
    pub ok: u8,
    pub converged: u8,
    pub _pad: [u8; 2],
}

impl Default for LtSlamIcpPlanarResult {
    fn default() -> Self {
        Self {
            transform_col_major: [
                1.0, 0.0, 0.0, 0.0, // col 0
                0.0, 1.0, 0.0, 0.0, // col 1
                0.0, 0.0, 1.0, 0.0, // col 2
                0.0, 0.0, 0.0, 1.0, // col 3
            ],
            fitness_score: -1.0,
            pos_cov_trace: -1.0,
            iterations: 0,
            inliers: -1,
            evaluated_points: 0,
            ok: 0,
            converged: 0,
            _pad: [0; 2],
        }
    }
}

pub const LT_SLAM_SEED_OK: u8 = 0;
pub const LT_SLAM_SEED_INVALID: u8 = 1;
pub const LT_SLAM_SEED_CANCELLED: u8 = 2;
pub const LT_SLAM_SEED_QUALITY_REJECTED: u8 = 3;
pub const LT_SLAM_SEED_OUTSIDE_SEARCH: u8 = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpSeedConfig {
    pub correspondence_distance_m: f64,
    pub coarse_distance_m: f64,
    pub max_seed_mse: f64,
    pub min_overlap_ratio: f64,
    pub max_xy_m: f64,
    pub max_z_m: f64,
    pub max_yaw_rad: f64,
    pub coarse_max_iterations: i32,
    pub fine_max_iterations: i32,
    pub num_threads: i32,
    pub _pad: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpSeedResult {
    pub transform_col_major: [f32; 16],
    pub fitness_score: f64,
    pub pos_cov_trace: f64,
    pub support_ratio: f64,
    pub overlap_inlier_ratio: f64,
    pub iterations: i32,
    pub inliers: i32,
    pub input_points: i32,
    pub evaluated_points: i32,
    pub converged: u8,
    pub status: u8,
    pub _pad: [u8; 6],
}

impl Default for LtSlamIcpSeedResult {
    fn default() -> Self {
        Self {
            transform_col_major: [
                1.0, 0.0, 0.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 1.0, 0.0,
                0.0, 0.0, 0.0, 1.0,
            ],
            fitness_score: -1.0,
            pos_cov_trace: -1.0,
            support_ratio: -1.0,
            overlap_inlier_ratio: -1.0,
            iterations: -1,
            inliers: -1,
            input_points: 0,
            evaluated_points: 0,
            converged: 0,
            status: LT_SLAM_SEED_INVALID,
            _pad: [0; 6],
        }
    }
}

