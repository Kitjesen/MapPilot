#![forbid(unsafe_code)]

//! Thread-safe map ICP engine wrapping `lingtu_slam_core::icp_core` (planar ICP,
//! bounded seed verification, covariance evaluation), `lingtu_map_opt_core::loop_icp`
//! (6-DoF Huber point-to-plane registration), and `semantic_map_client`.
//!
//! Ported from `src/localization/slam/cpp/map_icp.{hpp,cpp}` and
//! `src/localization/relocalization/src/localizers/icp_localizer.{h,cpp}`.

use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use lingtu_map_core_rs::pcd::load_pcd_file;
use lingtu_map_opt_core::loop_icp::{
    register_6dof_p2plane, voxel_downsample, LtMapOptIcp6Config, LtMapOptLoopOptions,
    PreparedCloud,
};
use lingtu_map_opt_core::se3::{LtMapOptPoint, LtMapOptPose};
use lingtu_slam_core::icp_core::{
    align_planar, evaluate_fixed_transform, verify_seed_planar, FlatKdTree, LtSlamIcpPlanarConfig,
    LtSlamIcpSeedConfig, LT_SLAM_SEED_CANCELLED, LT_SLAM_SEED_OK, LT_SLAM_SEED_OUTSIDE_SEARCH,
    LT_SLAM_SEED_QUALITY_REJECTED,
};
use lingtu_slam_core::reloc_core::{matrix_to_pose, pose_to_matrix, LtSlamPose3d};

use crate::map_chunks::ChunkPoint;
use crate::semantic_map_client::{SemanticMapClient, SemanticMapSnapshot};
use crate::types::LoadedMapMetadata;

const IDENTITY_COL_MAJOR: [f32; 16] = [
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 1.0, 0.0, //
    0.0, 0.0, 0.0, 1.0,
];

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
    target_min: [f32; 3],
    target_max: [f32; 3],
    refine_xyz: Vec<f32>,
    refine_count: usize,
    refine_kd: FlatKdTree,
    rough_prepared: PreparedCloud,
    refine_prepared: PreparedCloud,
}

struct MapIcpInner {
    config: MapIcpConfig,
    target: Option<Arc<TargetIndex>>,
    semantic_generation: u64,
}

pub struct MapIcp {
    inner: Mutex<MapIcpInner>,
    generation: AtomicU64,
    cancel_flag: Arc<AtomicBool>,
}

fn col_major_to_opt_pose(m: &[f32; 16]) -> LtMapOptPose {
    let p = matrix_to_pose(m);
    LtMapOptPose {
        x: p.x,
        y: p.y,
        z: p.z,
        qw: p.qw,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
    }
}

fn opt_pose_to_col_major(p: LtMapOptPose) -> [f32; 16] {
    pose_to_matrix(&LtSlamPose3d {
        x: p.x,
        y: p.y,
        z: p.z,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
        qw: p.qw,
    })
}

fn chunks_to_opt(points: &[ChunkPoint]) -> Vec<LtMapOptPoint> {
    points
        .iter()
        .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        .map(|p| LtMapOptPoint {
            x: p.x,
            y: p.y,
            z: p.z,
            intensity: p.intensity,
        })
        .collect()
}

fn opt_to_flat_xyz(points: &[LtMapOptPoint]) -> Vec<f32> {
    let mut flat = Vec::with_capacity(points.len() * 3);
    for p in points {
        flat.push(p.x);
        flat.push(p.y);
        flat.push(p.z);
    }
    flat
}

fn loop_options_for_normals(normal_radius_m: f64) -> LtMapOptLoopOptions {
    LtMapOptLoopOptions {
        normal_radius_m: normal_radius_m.max(0.35),
        normal_min_neighbors: 6,
        normal_min_middle_variance_m2: 1.0e-4,
        ..LtMapOptLoopOptions::default()
    }
}

impl MapIcp {
    pub fn new(config: MapIcpConfig) -> Self {
        Self {
            inner: Mutex::new(MapIcpInner {
                config,
                target: None,
                semantic_generation: 0,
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

    pub fn semantic_generation(&self) -> u64 {
        self.inner
            .lock()
            .map(|g| g.semantic_generation)
            .unwrap_or(0)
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
            guard.semantic_generation = 0;
        }
        self.generation.fetch_add(1, Ordering::AcqRel);
    }

    pub fn set_map_points(&self, points: &[ChunkPoint]) -> Result<u64, String> {
        let opt_all = chunks_to_opt(points);
        if opt_all.is_empty() {
            return Err("map_icp_empty_cloud".to_owned());
        }
        let cfg = self.config();

        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut min_z = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let mut max_z = f64::NEG_INFINITY;
        for p in &opt_all {
            let (x, y, z) = (p.x as f64, p.y as f64, p.z as f64);
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            min_z = min_z.min(z);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
            max_z = max_z.max(z);
        }
        let metadata = LoadedMapMetadata {
            bounds_valid: true,
            min_x,
            min_y,
            min_z,
            max_x,
            max_y,
            max_z,
            point_count: opt_all.len(),
        };

        let (rough_pts, refine_pts) = std::thread::scope(|s| {
            let rough_h = s.spawn(|| {
                if cfg.rough_map_resolution > 0.0 {
                    voxel_downsample(&opt_all, cfg.rough_map_resolution, cfg.max_map_points)
                } else {
                    opt_all.clone()
                }
            });
            let refine = if cfg.refine_map_resolution > 0.0 {
                voxel_downsample(&opt_all, cfg.refine_map_resolution, cfg.max_map_points)
            } else {
                opt_all.clone()
            };
            (rough_h.join().expect("rough downsample panicked"), refine)
        });
        drop(opt_all);

        let refine_xyz = opt_to_flat_xyz(&refine_pts);
        let refine_count = refine_pts.len();
        let rough_opts = loop_options_for_normals(cfg.rough_map_resolution * 3.5);
        let refine_opts = loop_options_for_normals(cfg.refine_map_resolution * 5.0);
        let (refine_kd, rough_prepared, refine_prepared) = std::thread::scope(|s| {
            let kd_h = s.spawn(|| FlatKdTree::build(&refine_xyz, refine_count));
            let rough_h = s.spawn(|| PreparedCloud::build(rough_pts, &rough_opts));
            let refine = PreparedCloud::build(refine_pts, &refine_opts);
            (
                kd_h.join().expect("refine kd build panicked"),
                rough_h.join().expect("rough prepared build panicked"),
                refine,
            )
        });

        let next_gen = self.generation.fetch_add(1, Ordering::AcqRel) + 1;
        let target = Arc::new(TargetIndex {
            generation: next_gen,
            metadata,
            target_min: [metadata.min_x as f32, metadata.min_y as f32, metadata.min_z as f32],
            target_max: [metadata.max_x as f32, metadata.max_y as f32, metadata.max_z as f32],
            refine_xyz,
            refine_count,
            refine_kd,
            rough_prepared,
            refine_prepared,
        });

        let mut guard = self
            .inner
            .lock()
            .map_err(|_| "map_icp_lock_poisoned".to_owned())?;
        guard.target = Some(target);
        Ok(next_gen)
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

    pub fn load_semantic_map(&self, path: &Path) -> Result<(u64, SemanticMapSnapshot), String> {
        let client = SemanticMapClient::new();
        let snapshot = client.load(path)?;
        let pts: Vec<ChunkPoint> = snapshot
            .points
            .iter()
            .map(|p| ChunkPoint {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: p.confidence,
            })
            .collect();
        let gen = self.set_map_points(&pts)?;
        if let Ok(mut guard) = self.inner.lock() {
            guard.semantic_generation = snapshot.generation;
        }
        Ok((gen, snapshot))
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
        let opt_scan = chunks_to_opt(scan);
        if opt_scan.is_empty() {
            return MapIcpResult {
                backend: "bounded_seed_planar_icp".to_owned(),
                message: "empty_scan".to_owned(),
                ..MapIcpResult::default()
            };
        }
        let downsampled = if cfg.refine_scan_resolution > 0.0 {
            voxel_downsample(&opt_scan, cfg.refine_scan_resolution, cfg.max_scan_points)
        } else {
            opt_scan
        };
        let src_xyz = opt_to_flat_xyz(&downsampled);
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
        let seed_res = verify_seed_planar(
            &target.refine_kd,
            &src_xyz,
            downsampled.len(),
            &target.refine_xyz,
            target.refine_count,
            guess_col_major,
            target.target_min,
            target.target_max,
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
        let opt_scan = chunks_to_opt(scan);
        if opt_scan.is_empty() {
            return MapIcpResult {
                backend: "p2plane_6dof_icp".to_owned(),
                message: "empty_scan".to_owned(),
                ..MapIcpResult::default()
            };
        }

        let rough_scan = if cfg.rough_scan_resolution > 0.0 {
            voxel_downsample(&opt_scan, cfg.rough_scan_resolution, cfg.max_scan_points)
        } else {
            opt_scan.clone()
        };
        let refine_scan = if cfg.refine_scan_resolution > 0.0 {
            voxel_downsample(&opt_scan, cfg.refine_scan_resolution, cfg.max_scan_points)
        } else {
            opt_scan
        };

        let init_pose = col_major_to_opt_pose(guess_col_major);
        let rough_cfg = LtMapOptIcp6Config {
            max_correspondence_distance_m: cfg.rough_max_corr_dist_m,
            max_iterations: cfg.rough_max_iterations.max(1),
            huber_delta_m: 0.25,
            convergence_translation_m: 5.0e-3,
            convergence_rotation_rad: 5.0e-3,
            min_inliers: 20,
            ..LtMapOptIcp6Config::default()
        };
        let rough_res = register_6dof_p2plane(
            &rough_scan,
            &target.rough_prepared,
            init_pose,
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
                transform_col_major: opt_pose_to_col_major(rough_res.transform),
                fitness: rough_res.rmse_m * rough_res.rmse_m,
                iterations: rough_res.iterations as i32,
                inliers: rough_res.inliers as i32,
                input_points: rough_scan.len() as i32,
                evaluated_points: rough_scan.len() as i32,
                backend: "p2plane_6dof_icp".to_owned(),
                message: "rough_icp_fitness_rejected".to_owned(),
                ..MapIcpResult::default()
            };
        }

        let fine_init = if rough_res.ok != 0 {
            rough_res.transform
        } else {
            init_pose
        };
        let fine_corr = cfg
            .refine_max_corr_dist_m
            .max(2.0 * cfg.refine_scan_resolution.max(cfg.refine_map_resolution));
        let fine_cfg = LtMapOptIcp6Config {
            max_correspondence_distance_m: fine_corr,
            max_iterations: cfg.refine_max_iterations.max(1),
            huber_delta_m: 0.15,
            // Match upstream small_gicp::RegistrationPCL defaults (1 mm, 0.1 deg).
            convergence_translation_m: 1.0e-3,
            convergence_rotation_rad: 1.745_329_251_994_329_5e-3,
            min_inliers: 20,
            ..LtMapOptIcp6Config::default()
        };
        let fine_res = register_6dof_p2plane(
            &refine_scan,
            &target.refine_prepared,
            fine_init,
            &fine_cfg,
        );

        let src_xyz = opt_to_flat_xyz(&refine_scan);
        let input_points = refine_scan.len() as i32;

        let (final_mat, total_iters, backend_name, converged_hint) = if fine_res.ok != 0 {
            (
                opt_pose_to_col_major(fine_res.transform),
                (rough_res.iterations + fine_res.iterations) as i32,
                "p2plane_6dof_icp",
                // Accept max-iteration results when evaluate_fixed_transform confirms fit quality;
                // real LiDAR scans often oscillate 1-2 mm at the 30-iter cap.
                true,
            )
        } else {
            // Fallback to bounded planar ICP when target lacks sufficient PCA normals.
            let planar_cfg = LtSlamIcpPlanarConfig {
                max_correspondence_distance_m: cfg.rough_max_corr_dist_m.max(fine_corr),
                max_xy_m: cfg.seed_max_xy_m.max(1.0),
                max_z_m: cfg.seed_max_z_m.max(0.5),
                max_yaw_rad: cfg.seed_max_yaw_rad.max(0.35),
                max_iterations: cfg.refine_max_iterations.max(10) as i32,
                compute_covariance: 1,
                _pad: [0; 3],
            };
            let planar = align_planar(
                &target.refine_kd,
                &src_xyz,
                refine_scan.len(),
                &target.refine_xyz,
                target.refine_count,
                guess_col_major,
                target.target_min,
                target.target_max,
                &planar_cfg,
            )
            .unwrap_or_default();
            (
                planar.transform_col_major,
                planar.iterations,
                "planar_icp_fallback",
                planar.converged != 0,
            )
        };

        let eval_corr = (2.0 * cfg.refine_scan_resolution.max(cfg.refine_map_resolution))
            .max(cfg.refine_max_corr_dist_m);
        let eval = evaluate_fixed_transform(
            &target.refine_kd,
            &src_xyz,
            refine_scan.len(),
            &target.refine_xyz,
            target.refine_count,
            &final_mat,
            eval_corr,
            target.target_min,
            target.target_max,
            true,
        )
        .unwrap_or_default();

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
        let ok = converged && eval.fitness >= 0.0 && eval.fitness <= cfg.refine_score_thresh;

        MapIcpResult {
            ok,
            converged,
            cancelled: self.is_cancelled(),
            generation_mismatch: expected_generation.is_some_and(|g| g != self.generation()),
            transform_col_major: final_mat,
            fitness: eval.fitness,
            pos_cov_trace: eval.pos_cov_trace,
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
            } else {
                "icp_fitness_rejected".to_owned()
            },
        }
    }
}
