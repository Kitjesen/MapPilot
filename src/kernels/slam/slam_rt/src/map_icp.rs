#![forbid(unsafe_code)]

//! Thread-safe map ICP engine wrapping `lingtu_slam_core::icp_core` (single shared
//! `PreparedTargetCloud` for bounded planar seed verification, 6-DoF Huber point-to-plane
//! registration, and covariance evaluation).
//!
//! Ported from `src/localization/slam/cpp/map_icp.{hpp,cpp}` and
//! `src/localization/relocalization/src/localizers/icp_localizer.{h,cpp}`.

use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use lingtu_map_core_rs::pcd::load_pcd_file;
use lingtu_slam_core::icp_core::{
    align_p2plane_6dof_prepared, align_planar_prepared, evaluate_fixed_transform_prepared,
    pos_cov_trace_from_information_upper, verify_seed_planar_prepared, voxel_downsample_xyz,
    LtSlamIcp6Config, LtSlamIcpPlanarConfig, LtSlamIcpSeedConfig, PreparedTargetCloud,
    LT_SLAM_SEED_CANCELLED, LT_SLAM_SEED_OK, LT_SLAM_SEED_OUTSIDE_SEARCH,
    LT_SLAM_SEED_QUALITY_REJECTED,
};

use crate::map_chunks::ChunkPoint;
use crate::types::LoadedMapMetadata;

const IDENTITY_COL_MAJOR: [f32; 16] = [
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 1.0, 0.0, //
    0.0, 0.0, 0.0, 1.0,
];

// Match relocalization_gate::MAX_ALIGNMENT_ABSOLUTE_TILT_RAD so genuine 5-10 deg
// slopes/stairs preserve rough-to-fine init while catastrophic wrong-room fits reset.
const MAX_ROUGH_INIT_TILT_RAD: f64 = 12.0 * std::f64::consts::PI / 180.0;

/// Tilt angle of `R_a * R_b^T`, matching `relocalization_gate::pose_tilt(delta_map_odom)`.
fn relative_tilt_rad(a: &[f32; 16], b: &[f32; 16]) -> f64 {
    let dot = (a[2] as f64) * (b[2] as f64)
        + (a[6] as f64) * (b[6] as f64)
        + (a[10] as f64) * (b[10] as f64);
    if !dot.is_finite() {
        return f64::INFINITY;
    }
    dot.clamp(-1.0, 1.0).acos()
}

/// Keeps `fine`'s translation and yaw delta relative to `guess` while preserving `guess`'s
/// gravity-aligned roll/pitch (`R_out = R_z(delta_yaw) * R_guess`, exact zero tilt delta).
fn project_gravity_tilt(fine: &[f32; 16], guess: &[f32; 16]) -> [f32; 16] {
    let r00 = (fine[0] as f64) * (guess[0] as f64)
        + (fine[4] as f64) * (guess[4] as f64)
        + (fine[8] as f64) * (guess[8] as f64);
    let r10 = (fine[1] as f64) * (guess[0] as f64)
        + (fine[5] as f64) * (guess[4] as f64)
        + (fine[9] as f64) * (guess[8] as f64);
    let dyaw = r10.atan2(r00);
    let (sy, cy) = dyaw.sin_cos();
    let mut out = *guess;
    for col in 0..3 {
        let base = col * 4;
        let gx = guess[base] as f64;
        let gy = guess[base + 1] as f64;
        out[base] = (cy * gx - sy * gy) as f32;
        out[base + 1] = (sy * gx + cy * gy) as f32;
    }
    out[12] = fine[12];
    out[13] = fine[13];
    out[14] = fine[14];
    out
}

#[derive(Clone, Copy, Debug)]
pub struct MapIcpConfig {
    pub rough_map_resolution: f64,
    pub rough_scan_resolution: f64,
    pub refine_map_resolution: f64,
    pub refine_scan_resolution: f64,
    pub rough_max_iterations: usize,
    pub refine_max_iterations: usize,
    pub rough_max_corr_dist_m: f64,
    pub refine_max_corr_dist_m: f64,
    pub rough_score_thresh: f64,
    pub refine_score_thresh: f64,
    pub max_refine_tilt_rad: f64,
    pub seed_max_xy_m: f64,
    pub seed_max_z_m: f64,
    pub seed_max_yaw_rad: f64,
    pub seed_min_overlap_ratio: f64,
    pub seed_max_mse: f64,
    pub max_map_points: usize,
    pub max_scan_points: usize,
    pub num_threads: i32,
}

impl Default for MapIcpConfig {
    fn default() -> Self {
        Self {
            rough_map_resolution: 0.25,
            rough_scan_resolution: 0.25,
            refine_map_resolution: 0.10,
            refine_scan_resolution: 0.10,
            rough_max_iterations: 20,
            refine_max_iterations: 30,
            rough_max_corr_dist_m: 1.0,
            refine_max_corr_dist_m: 0.30,
            rough_score_thresh: 0.25,
            refine_score_thresh: 0.15,
            max_refine_tilt_rad: 5.0_f64.to_radians(),
            seed_max_xy_m: 0.75,
            // Allow grounded<->standing height shift (~0.32 m) and 2D Web pose-pick Z offset
            // while remaining well below inter-floor separation (>= 2.5 m).
            seed_max_z_m: 0.60,
            seed_max_yaw_rad: 15.0_f64.to_radians(),
            seed_min_overlap_ratio: 0.45,
            // Match refine_score_thresh by default instead of hardcoding 0.12^2 = 0.0144 m^2.
            seed_max_mse: 0.04,
            max_map_points: 200_000,
            max_scan_points: 20_000,
            num_threads: 4,
        }
    }
}

#[derive(Clone, Debug)]
pub struct MapIcpResult {
    pub ok: bool,
    pub converged: bool,
    pub cancelled: bool,
    pub generation_mismatch: bool,
    pub transform_col_major: [f32; 16],
    pub fitness: f64,
    pub pos_cov_trace: f64,
    pub support_ratio: f64,
    pub overlap_inlier_ratio: f64,
    pub iterations: i32,
    pub inliers: i32,
    pub input_points: i32,
    pub evaluated_points: i32,
    pub backend: String,
    pub message: String,
}

impl Default for MapIcpResult {
    fn default() -> Self {
        Self {
            ok: false,
            converged: false,
            cancelled: false,
            generation_mismatch: false,
            transform_col_major: IDENTITY_COL_MAJOR,
            fitness: -1.0,
            pos_cov_trace: -1.0,
            support_ratio: -1.0,
            overlap_inlier_ratio: -1.0,
            iterations: -1,
            inliers: -1,
            input_points: 0,
            evaluated_points: 0,
            backend: String::new(),
            message: String::new(),
        }
    }
}

struct TargetIndex {
    generation: u64,
    metadata: LoadedMapMetadata,
    prepared: Arc<PreparedTargetCloud>,
}

struct MapIcpInner {
    config: MapIcpConfig,
    target: Option<Arc<TargetIndex>>,
}

pub struct MapIcp {
    inner: Mutex<MapIcpInner>,
    generation: AtomicU64,
    cancel_flag: Arc<AtomicBool>,
}

fn chunks_to_flat_xyz(points: &[ChunkPoint]) -> (Vec<f32>, usize, LoadedMapMetadata) {
    let mut flat = Vec::with_capacity(points.len() * 3);
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut count = 0usize;
    for p in points {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            continue;
        }
        flat.push(p.x);
        flat.push(p.y);
        flat.push(p.z);
        let (x, y, z) = (p.x as f64, p.y as f64, p.z as f64);
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        min_z = min_z.min(z);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
        max_z = max_z.max(z);
        count += 1;
    }
    let metadata = if count > 0 {
        LoadedMapMetadata {
            bounds_valid: true,
            min_x,
            min_y,
            min_z,
            max_x,
            max_y,
            max_z,
            point_count: count,
        }
    } else {
        LoadedMapMetadata::default()
    };
    (flat, count, metadata)
}

fn chunks_to_cropped_xyz(
    points: &[ChunkPoint],
    center: [f32; 3],
    half_extents: [f32; 3],
) -> (Vec<[f32; 3]>, LoadedMapMetadata) {
    if !center.iter().all(|v| v.is_finite())
        || !half_extents.iter().all(|v| v.is_finite() && *v > 0.0)
    {
        return (Vec::new(), LoadedMapMetadata::default());
    }
    let min_x_box = center[0] - half_extents[0];
    let max_x_box = center[0] + half_extents[0];
    let min_y_box = center[1] - half_extents[1];
    let max_y_box = center[1] + half_extents[1];
    let min_z_box = center[2] - half_extents[2];
    let max_z_box = center[2] + half_extents[2];

    let mut cropped = Vec::with_capacity(points.len().min(65_536));
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for p in points {
        if p.x >= min_x_box
            && p.x <= max_x_box
            && p.y >= min_y_box
            && p.y <= max_y_box
            && p.z >= min_z_box
            && p.z <= max_z_box
        {
            cropped.push([p.x, p.y, p.z]);
            let (x, y, z) = (p.x as f64, p.y as f64, p.z as f64);
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            min_z = min_z.min(z);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
            max_z = max_z.max(z);
        }
    }
    let metadata = if !cropped.is_empty() {
        LoadedMapMetadata {
            bounds_valid: true,
            min_x,
            min_y,
            min_z,
            max_x,
            max_y,
            max_z,
            point_count: cropped.len(),
        }
    } else {
        LoadedMapMetadata::default()
    };
    (cropped, metadata)
}

impl MapIcp {
    pub fn new(config: MapIcpConfig) -> Self {
        Self {
            inner: Mutex::new(MapIcpInner {
                config,
                target: None,
            }),
            generation: AtomicU64::new(0),
            cancel_flag: Arc::new(AtomicBool::new(false)),
        }
    }

    pub fn config(&self) -> MapIcpConfig {
        self.inner
            .lock()
            .map(|g| g.config)
            .unwrap_or_default()
    }

    pub fn set_config(&self, config: MapIcpConfig) {
        if let Ok(mut guard) = self.inner.lock() {
            guard.config = config;
        }
    }

    pub fn generation(&self) -> u64 {
        self.generation.load(Ordering::Acquire)
    }

    pub fn has_map(&self) -> bool {
        self.inner
            .lock()
            .map(|g| g.target.is_some())
            .unwrap_or(false)
    }

    pub fn metadata(&self) -> LoadedMapMetadata {
        self.inner
            .lock()
            .ok()
            .and_then(|g| g.target.as_ref().map(|t| t.metadata))
            .unwrap_or_default()
    }

    pub fn cancel(&self) {
        self.cancel_flag.store(true, Ordering::Release);
    }

    pub fn clear_cancel(&self) {
        self.cancel_flag.store(false, Ordering::Release);
    }

    pub fn is_cancelled(&self) -> bool {
        self.cancel_flag.load(Ordering::Acquire)
    }

    pub fn clear(&self) {
        if let Ok(mut guard) = self.inner.lock() {
            guard.target = None;
        }
        self.generation.fetch_add(1, Ordering::AcqRel);
    }

    pub fn set_prepared_target(
        &self,
        prepared: Arc<PreparedTargetCloud>,
        metadata: LoadedMapMetadata,
    ) -> Result<u64, String> {
        if prepared.is_empty() {
            return Err("map_icp_empty_cloud".to_owned());
        }
        let next_gen = self.generation.fetch_add(1, Ordering::AcqRel) + 1;
        let target = Arc::new(TargetIndex {
            generation: next_gen,
            metadata,
            prepared,
        });

        let mut guard = self
            .inner
            .lock()
            .map_err(|_| "map_icp_lock_poisoned".to_owned())?;
        guard.target = Some(target);
        Ok(next_gen)
    }

    pub fn prepared_target(&self) -> Option<(Arc<PreparedTargetCloud>, LoadedMapMetadata)> {
        self.inner
            .lock()
            .ok()
            .and_then(|g| g.target.as_ref().map(|t| (Arc::clone(&t.prepared), t.metadata)))
    }

    pub fn set_map_points(&self, points: &[ChunkPoint]) -> Result<u64, String> {
        let (raw_xyz, raw_count, metadata) = chunks_to_flat_xyz(points);
        if raw_count == 0 {
            return Err("map_icp_empty_cloud".to_owned());
        }
        let cfg = self.config();
        let normal_radius = (cfg.refine_map_resolution * 5.0).max(0.50);
        // Build one shared PreparedTargetCloud (voxelized points + PCA normals + single FlatKdTree)
        // for both bounded seed verification and two-stage 6-DoF point-to-plane refinement.
        let prepared = PreparedTargetCloud::build(
            &raw_xyz,
            raw_count,
            cfg.refine_map_resolution,
            cfg.max_map_points,
            normal_radius,
        );
        drop(raw_xyz);
        self.set_prepared_target(Arc::new(prepared), metadata)
    }

    /// Crop `points` to `center +/- half_extents` and install a compact local-tile
    /// `PreparedTargetCloud` without building a full-map KD-tree.
    pub fn set_map_points_cropped(
        &self,
        points: &[ChunkPoint],
        center: [f32; 3],
        half_extents: [f32; 3],
    ) -> Result<u64, String> {
        let (cropped, metadata) = chunks_to_cropped_xyz(points, center, half_extents);
        if cropped.is_empty() {
            return Err("map_icp_empty_cloud".to_owned());
        }
        let cfg = self.config();
        let prepared = PreparedTargetCloud::from_xyz_cropped(
            &cropped,
            center,
            half_extents,
            cfg.refine_map_resolution as f32,
            cfg.max_map_points,
        );
        drop(cropped);
        self.set_prepared_target(Arc::new(prepared), metadata)
    }

    pub fn load_pcd(&self, path: &Path) -> Result<u64, String> {
        let xyz = load_pcd_file(path).map_err(|e| format!("map_icp_pcd_load_failed: {e}"))?;
        let pts: Vec<ChunkPoint> = xyz
            .into_iter()
            .map(|p| ChunkPoint {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: 0.0,
            })
            .collect();
        self.set_map_points(&pts)
    }

    fn snapshot_target(
        &self,
        expected_generation: Option<u64>,
    ) -> Result<(Arc<TargetIndex>, MapIcpConfig), MapIcpResult> {
        let guard = self.inner.lock().map_err(|_| MapIcpResult {
            message: "map_icp_lock_poisoned".to_owned(),
            ..MapIcpResult::default()
        })?;
        let Some(target) = guard.target.as_ref().map(Arc::clone) else {
            return Err(MapIcpResult {
                message: "map_not_loaded".to_owned(),
                ..MapIcpResult::default()
            });
        };
        if let Some(expected) = expected_generation {
            if target.generation != expected {
                return Err(MapIcpResult {
                    generation_mismatch: true,
                    message: "map_generation_changed".to_owned(),
                    ..MapIcpResult::default()
                });
            }
        }
        Ok((target, guard.config))
    }

    /// Bounded 7-offset coarse->fine planar seed verification matching `MapIcp::verifySeed`.
    pub fn verify_seed(
        &self,
        scan: &[ChunkPoint],
        guess_col_major: &[f32; 16],
        expected_generation: Option<u64>,
    ) -> MapIcpResult {
        if self.is_cancelled() {
            return MapIcpResult {
                cancelled: true,
                backend: "bounded_seed_planar_icp".to_owned(),
                message: "relocalization_cancelled".to_owned(),
                ..MapIcpResult::default()
            };
        }
        let (target, cfg) = match self.snapshot_target(expected_generation) {
            Ok(pair) => pair,
            Err(err_res) => return err_res,
        };
        let (scan_xyz, scan_count, _) = chunks_to_flat_xyz(scan);
        if scan_count == 0 {
            return MapIcpResult {
                backend: "bounded_seed_planar_icp".to_owned(),
                message: "empty_scan".to_owned(),
                ..MapIcpResult::default()
            };
        }
        let src_xyz = voxel_downsample_xyz(
            &scan_xyz,
            scan_count,
            cfg.refine_scan_resolution,
            cfg.max_scan_points,
        );
        let src_count = src_xyz.len() / 3;
        let corr_dist = (2.0 * cfg.refine_scan_resolution.max(cfg.refine_map_resolution)).max(0.15);
        let seed_max_mse = if cfg.seed_max_mse.is_finite() && cfg.seed_max_mse > 0.0 {
            cfg.seed_max_mse.min(cfg.refine_score_thresh.max(0.0144))
        } else {
            cfg.refine_score_thresh.max(0.0144)
        };
        let seed_cfg = LtSlamIcpSeedConfig {
            correspondence_distance_m: corr_dist,
            coarse_distance_m: cfg.rough_max_corr_dist_m.max(corr_dist),
            max_seed_mse: seed_max_mse,
            min_overlap_ratio: cfg.seed_min_overlap_ratio,
            max_xy_m: cfg.seed_max_xy_m,
            max_z_m: cfg.seed_max_z_m,
            max_yaw_rad: cfg.seed_max_yaw_rad,
            coarse_max_iterations: 40,
            fine_max_iterations: 20,
            num_threads: cfg.num_threads.max(1),
            _pad: 0,
        };

        let cancel_flag = Arc::clone(&self.cancel_flag);
        let seed_res = verify_seed_planar_prepared(
            &target.prepared,
            &src_xyz,
            src_count,
            guess_col_major,
            &seed_cfg,
            &|| cancel_flag.load(Ordering::Acquire),
        );

        let Ok(r) = seed_res else {
            return MapIcpResult {
                backend: "bounded_seed_planar_icp".to_owned(),
                message: "seed_verification_error".to_owned(),
                ..MapIcpResult::default()
            };
        };

        let (ok, cancelled, msg) = match r.status {
            LT_SLAM_SEED_OK => (true, false, "seed_verified"),
            LT_SLAM_SEED_CANCELLED => (false, true, "relocalization_cancelled"),
            LT_SLAM_SEED_OUTSIDE_SEARCH => (false, false, "seed_outside_search_window"),
            LT_SLAM_SEED_QUALITY_REJECTED => (false, false, "seed_quality_rejected"),
            _ => (false, false, "seed_invalid"),
        };
        MapIcpResult {
            ok,
            converged: r.converged != 0,
            cancelled,
            generation_mismatch: expected_generation.is_some_and(|g| g != self.generation()),
            transform_col_major: r.transform_col_major,
            fitness: r.fitness_score,
            pos_cov_trace: r.pos_cov_trace,
            support_ratio: r.support_ratio,
            overlap_inlier_ratio: r.overlap_inlier_ratio,
            iterations: r.iterations,
            inliers: r.inliers,
            input_points: r.input_points,
            evaluated_points: r.evaluated_points,
            backend: "bounded_seed_planar_icp".to_owned(),
            message: msg.to_owned(),
        }
    }

    pub fn verify_seeds(
        &self,
        scan: &[ChunkPoint],
        guesses: &[[f32; 16]],
        expected_generation: Option<u64>,
    ) -> Vec<MapIcpResult> {
        let mut results = Vec::with_capacity(guesses.len());
        for guess in guesses {
            let res = self.verify_seed(scan, guess, expected_generation);
            let stop = res.cancelled || res.generation_mismatch;
            results.push(res);
            if stop {
                break;
            }
        }
        results
    }

    /// Two-stage rough -> fine 6-DoF point-to-plane refinement with planar fallback and
    /// exact fixed-transform correspondence/covariance evaluation.
    pub fn refine(
        &self,
        scan: &[ChunkPoint],
        guess_col_major: &[f32; 16],
        expected_generation: Option<u64>,
    ) -> MapIcpResult {
        if self.is_cancelled() {
            return MapIcpResult {
                cancelled: true,
                backend: "p2plane_6dof_icp".to_owned(),
                message: "relocalization_cancelled".to_owned(),
                ..MapIcpResult::default()
            };
        }
        let (target, cfg) = match self.snapshot_target(expected_generation) {
            Ok(pair) => pair,
            Err(err_res) => return err_res,
        };
        let (scan_xyz, scan_count, _) = chunks_to_flat_xyz(scan);
        if scan_count == 0 {
            return MapIcpResult {
                backend: "p2plane_6dof_icp".to_owned(),
                message: "empty_scan".to_owned(),
                ..MapIcpResult::default()
            };
        }

        let rough_xyz = voxel_downsample_xyz(
            &scan_xyz,
            scan_count,
            cfg.rough_scan_resolution,
            cfg.max_scan_points,
        );
        let rough_count = rough_xyz.len() / 3;
        let refine_xyz = voxel_downsample_xyz(
            &scan_xyz,
            scan_count,
            cfg.refine_scan_resolution,
            cfg.max_scan_points,
        );
        let refine_count = refine_xyz.len() / 3;

        let rough_cfg = LtSlamIcp6Config {
            max_correspondence_distance_m: cfg.rough_max_corr_dist_m,
            max_iterations: cfg.rough_max_iterations.max(1),
            huber_delta_m: 0.25,
            convergence_translation_m: 5.0e-3,
            convergence_rotation_rad: 5.0e-3,
            min_inliers: 20,
        };
        let rough_res = align_p2plane_6dof_prepared(
            &target.prepared,
            &rough_xyz,
            rough_count,
            guess_col_major,
            &rough_cfg,
        );
        if self.is_cancelled() {
            return MapIcpResult {
                cancelled: true,
                backend: "p2plane_6dof_icp".to_owned(),
                message: "relocalization_cancelled".to_owned(),
                ..MapIcpResult::default()
            };
        }

        if rough_res.ok != 0
            && cfg.rough_score_thresh > 0.0
            && rough_res.rmse_m.is_finite()
            && rough_res.rmse_m * rough_res.rmse_m > cfg.rough_score_thresh
        {
            return MapIcpResult {
                ok: false,
                converged: false,
                cancelled: self.is_cancelled(),
                generation_mismatch: expected_generation.is_some_and(|g| g != self.generation()),
                transform_col_major: rough_res.transform_col_major,
                fitness: rough_res.rmse_m * rough_res.rmse_m,
                iterations: rough_res.iterations as i32,
                inliers: rough_res.inliers as i32,
                input_points: rough_count as i32,
                evaluated_points: rough_count as i32,
                backend: "p2plane_6dof_icp".to_owned(),
                message: "rough_icp_fitness_rejected".to_owned(),
                ..MapIcpResult::default()
            };
        }

        let max_refine_tilt = cfg.max_refine_tilt_rad.max(0.0);
        let fine_init = if rough_res.ok != 0
            && relative_tilt_rad(&rough_res.transform_col_major, guess_col_major)
                <= max_refine_tilt.max(MAX_ROUGH_INIT_TILT_RAD)
        {
            rough_res.transform_col_major
        } else {
            *guess_col_major
        };
        let fine_corr = cfg
            .refine_max_corr_dist_m
            .max(2.0 * cfg.refine_scan_resolution.max(cfg.refine_map_resolution));
        let fine_cfg = LtSlamIcp6Config {
            max_correspondence_distance_m: fine_corr,
            max_iterations: cfg.refine_max_iterations.max(1),
            huber_delta_m: 0.15,
            // Match upstream small_gicp::RegistrationPCL defaults (1 mm, 0.1 deg).
            convergence_translation_m: 1.0e-3,
            convergence_rotation_rad: 1.745_329_251_994_329_5e-3,
            min_inliers: 20,
        };
        let fine_res = align_p2plane_6dof_prepared(
            &target.prepared,
            &refine_xyz,
            refine_count,
            &fine_init,
            &fine_cfg,
        );

        let input_points = refine_count as i32;
        let eval_corr = (2.0 * cfg.refine_scan_resolution.max(cfg.refine_map_resolution))
            .max(cfg.refine_max_corr_dist_m);
        let tilt_exceeded = fine_res.ok != 0
            && relative_tilt_rad(&fine_res.transform_col_major, guess_col_major) > max_refine_tilt;

        let run_planar = |planar_init: &[f32; 16], corr_dist: f64| {
            let planar_cfg = LtSlamIcpPlanarConfig {
                max_correspondence_distance_m: corr_dist,
                max_xy_m: cfg.seed_max_xy_m.max(1.0),
                max_z_m: cfg.seed_max_z_m.max(0.5),
                max_yaw_rad: cfg.seed_max_yaw_rad.max(0.35),
                max_iterations: cfg.refine_max_iterations.max(10) as i32,
                compute_covariance: 0,
                _pad: [0; 3],
            };
            let planar = align_planar_prepared(
                &target.prepared,
                &refine_xyz,
                refine_count,
                planar_init,
                &planar_cfg,
            )
            .unwrap_or_default();
            let ev = evaluate_fixed_transform_prepared(
                &target.prepared,
                &refine_xyz,
                refine_count,
                &planar.transform_col_major,
                eval_corr,
                true,
            )
            .unwrap_or_default();
            (planar, ev)
        };

        // Use exact 6-DoF point-to-plane Fisher information when keeping 6-DoF, and
        // prepared surface normals on the 4-DoF planar fallback path.
        let (final_mat, total_iters, backend_name, converged_hint, eval, pos_cov_trace) =
            if fine_res.ok != 0 && !tilt_exceeded {
                let ev = evaluate_fixed_transform_prepared(
                    &target.prepared,
                    &refine_xyz,
                    refine_count,
                    &fine_res.transform_col_major,
                    eval_corr,
                    false,
                )
                .unwrap_or_default();
                let cov = pos_cov_trace_from_information_upper(
                    &fine_res.information_upper,
                    fine_res.inliers,
                );
                (
                    fine_res.transform_col_major,
                    (rough_res.iterations + fine_res.iterations) as i32,
                    "p2plane_6dof_icp",
                    // Accept max-iteration results when evaluate_fixed_transform confirms fit quality;
                    // real LiDAR scans often oscillate 1-2 mm at the 30-iter cap.
                    true,
                    ev,
                    cov,
                )
            } else if fine_res.ok != 0 {
                let eval_6dof = evaluate_fixed_transform_prepared(
                    &target.prepared,
                    &refine_xyz,
                    refine_count,
                    &fine_res.transform_col_major,
                    eval_corr,
                    false,
                )
                .unwrap_or_default();
                let overlap_6dof = if eval_6dof.evaluated_points > 0 && eval_6dof.inliers >= 0 {
                    (eval_6dof.inliers as f64) / (eval_6dof.evaluated_points as f64)
                } else {
                    -1.0
                };
                let cov_6dof = pos_cov_trace_from_information_upper(
                    &fine_res.information_upper,
                    fine_res.inliers,
                );

                // Compare 6-DoF vs gravity-preserving 4-DoF planar at identical `eval_corr`:
                // replace 6-DoF ONLY when planar preserves alignment quality; otherwise keep
                // 6-DoF truthfully so `relocalization_gate` sees the actual tilt.
                let planar_init =
                    project_gravity_tilt(&fine_res.transform_col_major, guess_col_major);
                let (planar, eval_planar) = run_planar(&planar_init, fine_corr);
                let overlap_planar = if eval_planar.evaluated_points > 0 && eval_planar.inliers >= 0
                {
                    (eval_planar.inliers as f64) / (eval_planar.evaluated_points as f64)
                } else {
                    -1.0
                };
                let planar_preserves_fit = planar.converged != 0
                    && eval_planar.converged != 0
                    && eval_planar.fitness.is_finite()
                    && (eval_6dof.converged == 0
                        || (eval_6dof.fitness.is_finite()
                            && eval_planar.fitness <= eval_6dof.fitness * 1.5 + 0.002
                            && overlap_planar >= overlap_6dof - 0.05));
                if planar_preserves_fit {
                    (
                        planar.transform_col_major,
                        planar.iterations,
                        "planar_icp_fallback",
                        true,
                        eval_planar,
                        eval_planar.pos_cov_trace,
                    )
                } else {
                    (
                        fine_res.transform_col_major,
                        (rough_res.iterations + fine_res.iterations) as i32,
                        "p2plane_6dof_icp",
                        true,
                        eval_6dof,
                        cov_6dof,
                    )
                }
            } else {
                let (planar, eval_planar) =
                    run_planar(guess_col_major, cfg.rough_max_corr_dist_m.max(fine_corr));
                (
                    planar.transform_col_major,
                    planar.iterations,
                    "planar_icp_fallback",
                    planar.converged != 0,
                    eval_planar,
                    eval_planar.pos_cov_trace,
                )
            };

        let support_ratio = if input_points > 0 {
            (eval.evaluated_points as f64) / (input_points as f64)
        } else {
            -1.0
        };
        let overlap_inlier_ratio = if eval.evaluated_points > 0 && eval.inliers >= 0 {
            (eval.inliers as f64) / (eval.evaluated_points as f64)
        } else {
            -1.0
        };
        let converged = converged_hint && eval.converged != 0;
        let fitness_ok = eval.fitness.is_finite()
            && eval.fitness >= 0.0
            && eval.fitness <= cfg.refine_score_thresh;
        let overlap_ok = overlap_inlier_ratio.is_finite()
            && overlap_inlier_ratio >= cfg.seed_min_overlap_ratio.max(0.0);
        let ok = converged && fitness_ok && overlap_ok;

        MapIcpResult {
            ok,
            converged,
            cancelled: self.is_cancelled(),
            generation_mismatch: expected_generation.is_some_and(|g| g != self.generation()),
            transform_col_major: final_mat,
            fitness: eval.fitness,
            pos_cov_trace,
            support_ratio,
            overlap_inlier_ratio,
            iterations: total_iters,
            inliers: eval.inliers,
            input_points,
            evaluated_points: eval.evaluated_points,
            backend: backend_name.to_owned(),
            message: if ok {
                "refined".to_owned()
            } else if !converged {
                "icp_not_converged".to_owned()
            } else if !overlap_ok {
                "icp_overlap_rejected".to_owned()
            } else {
                "icp_fitness_rejected".to_owned()
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Flat-ground-only alignment must report huge degenerate pos_cov_trace in both
    // `MapIcp::refine` (Fisher information_upper) and `MapIcp::verify_seed` (prepared normals).
    #[test]
    fn refine_flat_ground_degenerate() {
        let mut ground = Vec::new();
        for ix in -20..=20 {
            for iy in -20..=20 {
                ground.push(ChunkPoint {
                    x: ix as f32 * 0.15,
                    y: iy as f32 * 0.15,
                    z: 0.0,
                    intensity: 1.0,
                });
            }
        }
        let icp = MapIcp::new(MapIcpConfig::default());
        let gen = icp.set_map_points(&ground).unwrap();

        let refined = icp.refine(&ground, &IDENTITY_COL_MAJOR, Some(gen));
        assert!(
            refined.pos_cov_trace >= 1.0e5,
            "flat-ground refine must flag degeneracy, got {}",
            refined.pos_cov_trace
        );

        let seeded = icp.verify_seed(&ground, &IDENTITY_COL_MAJOR, Some(gen));
        assert!(
            seeded.pos_cov_trace >= 1.0e5,
            "flat-ground verify_seed must flag degeneracy, got {}",
            seeded.pos_cov_trace
        );

        // Full 3-plane corner must yield small well-conditioned pos_cov_trace.
        let mut corner = Vec::new();
        for a in 0..20 {
            for b in 0..20 {
                let u = a as f32 * 0.15;
                let v = b as f32 * 0.15;
                corner.push(ChunkPoint { x: u, y: v, z: 0.0, intensity: 1.0 });
                corner.push(ChunkPoint { x: 0.0, y: u, z: v, intensity: 1.0 });
                corner.push(ChunkPoint { x: u, y: 0.0, z: v, intensity: 1.0 });
            }
        }
        let gen2 = icp.set_map_points(&corner).unwrap();
        let ok_ref = icp.refine(&corner, &IDENTITY_COL_MAJOR, Some(gen2));
        assert!(ok_ref.ok, "corner refine failed: {}", ok_ref.message);
        assert!(
            ok_ref.pos_cov_trace > 0.0 && ok_ref.pos_cov_trace < 0.05,
            "3-plane corner pos_cov_trace should be small, got {}",
            ok_ref.pos_cov_trace
        );

        // Low-overlap scan (< seed_min_overlap_ratio) must be rejected even if the few
        // overlapping points have near-zero MSE (scan #145 false-lock guard).
        let mut partial_scan = Vec::new();
        for p in corner.iter().take(60) {
            partial_scan.push(*p);
        }
        // Add 300 unmapped interior points inside map bounds that do not touch the corner walls.
        for ix in 1..=15 {
            for iy in 1..=20 {
                partial_scan.push(ChunkPoint {
                    x: 0.8 + ix as f32 * 0.12,
                    y: 0.8 + iy as f32 * 0.10,
                    z: 1.5,
                    intensity: 1.0,
                });
            }
        }
        let low_ov = icp.refine(&partial_scan, &IDENTITY_COL_MAJOR, Some(gen2));
        assert!(
            !low_ov.ok,
            "low-overlap refine must reject false lock, got ok=true overlap={}",
            low_ov.overlap_inlier_ratio
        );
    }

    // True 6-deg tilted rigid 3D geometry keeps 6-DoF refinement (< 1 cm, true tilt exposed),
    // while degenerate level geometry where 4-DoF preserves alignment quality falls back to
    // gravity-preserving planar ICP.
    #[test]
    fn refine_bounds_tilt_via_planar() {
        let mut map = Vec::new();
        for a in -12..=12 {
            for b in -12..=12 {
                let u = a as f32 * 0.15;
                let v = b as f32 * 0.15;
                map.push(ChunkPoint { x: u, y: v, z: 0.0, intensity: 1.0 });
                map.push(ChunkPoint { x: 0.0, y: u, z: v + 1.8, intensity: 1.0 });
                map.push(ChunkPoint { x: u, y: 0.0, z: v + 1.8, intensity: 1.0 });
            }
        }
        // (a) True 6-deg pitch rigid 3-plane room: p_map = R_y(6 deg) * p_scan + t_true.
        let tilt = 6.0_f32.to_radians();
        let (st, ct) = tilt.sin_cos();
        let t_true = [0.20_f32, -0.15, 0.0];
        let scan_tilted: Vec<ChunkPoint> = map
            .iter()
            .map(|p| {
                let dx = p.x - t_true[0];
                let dy = p.y - t_true[1];
                let dz = p.z - t_true[2];
                ChunkPoint {
                    x: ct * dx + st * dz,
                    y: dy,
                    z: -st * dx + ct * dz,
                    intensity: 1.0,
                }
            })
            .collect();

        let icp = MapIcp::new(MapIcpConfig::default());
        let gen = icp.set_map_points(&map).unwrap();
        let res_6dof = icp.refine(&scan_tilted, &IDENTITY_COL_MAJOR, Some(gen));
        let tilt_6dof_deg =
            relative_tilt_rad(&res_6dof.transform_col_major, &IDENTITY_COL_MAJOR).to_degrees();
        let err_6dof = ((res_6dof.transform_col_major[12] - t_true[0]).powi(2)
            + (res_6dof.transform_col_major[13] - t_true[1]).powi(2)
            + (res_6dof.transform_col_major[14] - t_true[2]).powi(2))
        .sqrt();
        assert!(res_6dof.ok, "true 6-deg 3D room refine failed: {res_6dof:?}");
        assert_eq!(
            res_6dof.backend, "p2plane_6dof_icp",
            "true 6-deg tilt must not be clobbered by planar fallback: {res_6dof:?}"
        );
        assert!(
            err_6dof < 0.01,
            "true 6-deg 6-DoF translation error must be < 1 cm, got {err_6dof:.4} m"
        );
        assert!(
            (tilt_6dof_deg - 6.0).abs() < 0.25,
            "6-DoF must expose true ~6 deg tilt to gate, got {tilt_6dof_deg:.2} deg"
        );

        // (b) Degenerate narrow-strip level corridor: pitch around Y is unconstrained by the
        // parallel side walls (y = +-2.0), so a slight 6-deg slant across the narrow 0.8 m
        // floor strip pulls 6-DoF past max_refine_tilt_rad while level 4-DoF still matches
        // within MSE <= 1.5x + 0.002 and full overlap.
        let mut corridor = Vec::new();
        for ix in -4..=4 {
            let x = ix as f32 * 0.10;
            for iy in -20..=20 {
                let y = iy as f32 * 0.10;
                corridor.push(ChunkPoint { x, y, z: 0.0, intensity: 1.0 });
            }
            for iz in 0..=15 {
                let z = iz as f32 * 0.10;
                corridor.push(ChunkPoint { x, y: -2.0, z, intensity: 1.0 });
                corridor.push(ChunkPoint { x, y: 2.0, z, intensity: 1.0 });
            }
        }
        let scan_level_drift: Vec<ChunkPoint> = corridor
            .iter()
            .map(|p| {
                // Rotate only the narrow floor strip by 6 deg in pitch (|dz| <= 4.2 cm),
                // keeping vertical side walls level so 4-DoF planar preserves alignment quality.
                if p.z == 0.0 {
                    ChunkPoint {
                        x: ct * p.x - 0.12,
                        y: p.y + 0.10,
                        z: -st * p.x,
                        intensity: 1.0,
                    }
                } else {
                    ChunkPoint {
                        x: p.x - 0.12,
                        y: p.y + 0.10,
                        z: p.z,
                        intensity: 1.0,
                    }
                }
            })
            .collect();

        let gen_corr = icp.set_map_points(&corridor).unwrap();
        let res_planar = icp.refine(&scan_level_drift, &IDENTITY_COL_MAJOR, Some(gen_corr));
        let tilt_planar_deg =
            relative_tilt_rad(&res_planar.transform_col_major, &IDENTITY_COL_MAJOR).to_degrees();
        assert_eq!(
            res_planar.backend, "planar_icp_fallback",
            "degenerate level tilt drift must fall back to planar: {res_planar:?}"
        );
        assert!(
            tilt_planar_deg <= 0.1,
            "planar fallback must preserve gravity alignment, got {tilt_planar_deg:.2} deg"
        );
    }
}
