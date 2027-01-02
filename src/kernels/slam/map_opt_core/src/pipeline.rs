//! High-level offline map-optimization pipelines:
//! - Pose-graph validation and fixed-gravity solve (`optimize_graph`, `optimize_map`, `pgo`)
//! - Chunked parallel constraint assembly (`assemble_pose_graph_constraints`)
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::collections::HashSet;
use std::ffi::OsString;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use crate::assembly::{merge_pose_graph_constraints, select_sequential_bridges};
use crate::cloud_io::{
    is_valid_patch_basename, read_point_cloud, read_poses, sorted_point_cloud_files, write_poses,
    write_transformed_map_pcd, Keyframe,
};
use crate::loop_icp::{
    validate_keyframes, validate_loop_options, verify_loop_constraints_cached,
    verify_sequential_prepared, voxel_downsample, LtMapOptLoopOptions, PreparedCloud,
};
use crate::map::{
    check, json_escape, path_is_within, read_patch_bundle_manifest, MapArtifacts, MapResult,
};
use crate::georef::{
    read_georef_json, read_gnss_priors_txt, write_georef_json, GnssKeyframePrior, MapGeoRef,
    GEOREF_FILENAME, GNSS_PRIORS_FILENAME,
};
use crate::gnss_adaptive::{
    adapt_gnss_priors_by_lio_consistency, GnssAdaptiveConfig, GnssAdaptiveReport,
};
use crate::lidar_ba::{
    hba_passes_safety_gate, run_hba_streaming, HbaConfig, LidarBaConfig, LidarBaReport,
};
use crate::pgo::{
    connected_pose_indices, solve_6dof_gravity_pgo, solve_6dof_gravity_pgo_with_gnss_alignment,
    solve_gravity_pgo, solve_gravity_pgo_with_gnss_alignment, valid_information_upper,
    LtMapOptEdge,
    LtMapOptGravityPrior, LtMapOptPgoConfig, LtMapOptPgoReport, LT_MAP_OPT_KERNEL_CAUCHY,
    LT_MAP_OPT_KERNEL_HUBER, LT_MAP_OPT_KERNEL_L2,
    LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT, LT_MAP_OPT_PGO_INVALID_GRAVITY_REF, LT_MAP_OPT_PGO_OK,
    LT_MAP_OPT_PGO_QUALITY_FAILED, LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
};
use crate::pose_math::is_valid_pose;
use crate::se3::{
    between_poses, mat3_vec, pose_translation_distance, rot_from_pose, sym_eigen, LtMapOptPoint,
    LtMapOptPose,
};

#[derive(Clone, Debug)]
pub struct OptimizeOptions {
    pub strategy: String,
    pub max_iterations: usize,
    pub geometric_constraints: Vec<LtMapOptEdge>,
    pub gravity_reference: Vec<Keyframe>,
    pub max_gravity_error_rad: f64,
    pub gnss_priors: Vec<GnssKeyframePrior>,
    pub georef: Option<MapGeoRef>,
    pub gnss_cauchy_delta: f64,
    pub enable_lidar_ba: bool,
    pub lidar_ba: LidarBaConfig,
    pub allow_floor_leveling: bool,
}

impl Default for OptimizeOptions {
    fn default() -> Self {
        Self {
            strategy: "pgo".to_string(),
            max_iterations: 30,
            geometric_constraints: Vec::new(),
            gravity_reference: Vec::new(),
            max_gravity_error_rad: 0.03,
            gnss_priors: Vec::new(),
            georef: None,
            gnss_cauchy_delta: 2.5,
            enable_lidar_ba: false,
            lidar_ba: LidarBaConfig::default(),
            allow_floor_leveling: true,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct GraphSolution {
    pub ok: bool,
    pub code: String,
    pub message: String,
    pub keyframes: Vec<Keyframe>,
    pub report: LtMapOptPgoReport,
    pub georef: Option<MapGeoRef>,
    pub gnss_adaptive_report: Option<GnssAdaptiveReport>,
}

#[derive(Clone, Debug, Default)]
pub struct PoseGraphConstraintAssembly {
    pub ready: bool,
    pub evidence_insufficient: bool,
    pub code: String,
    pub message: String,
    pub pose_count: usize,
    pub sequential_count: usize,
    pub loop_count: usize,
    pub constraints: Vec<LtMapOptEdge>,
}

fn append_suffix(path: &Path, suffix: &str) -> PathBuf {
    let mut os = OsString::from(path.as_os_str());
    os.push(suffix);
    PathBuf::from(os)
}

fn parallel_map<T, F>(count: usize, f: F) -> Vec<T>
where
    T: Send,
    F: Fn(usize) -> T + Sync,
{
    if count == 0 {
        return Vec::new();
    }
    let hw = crate::map_opt_worker_threads(8, 8).min(count);
    if hw <= 1 {
        return (0..count).map(f).collect();
    }
    let next_idx = AtomicUsize::new(0);
    let f_ref = &f;
    let indexed: Vec<(usize, T)> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(hw);
        for _ in 0..hw {
            handles.push(scope.spawn(|| {
                let mut local = Vec::new();
                loop {
                    let i = next_idx.fetch_add(1, Ordering::Relaxed);
                    if i >= count {
                        break;
                    }
                    local.push((i, f_ref(i)));
                }
                local
            }));
        }
        let mut all = Vec::with_capacity(count);
        for h in handles {
            if let Ok(part) = h.join() {
                all.extend(part);
            }
        }
        all
    });
    let mut slots: Vec<Option<T>> = (0..count).map(|_| None).collect();
    for (i, val) in indexed {
        slots[i] = Some(val);
    }
    slots.into_iter().map(|v| v.unwrap()).collect()
}

/// Unlock 6-DoF soft-gravity leveling only when GNSS spans a broad baseline (`>= 40 m`)
/// without deep GPS-denied cantilevers extending far outside the GNSS bounding box
/// (`max_outside <= 0.35 * gnss_diag`). When GNSS covers only a small outdoor entry yard
/// before a deep indoor hall, stay in 4-DoF gravity-locked PGO to avoid lever-arm tilt
/// amplification into the blind interior.
fn gnss_supports_6dof_leveling(
    poses: &[LtMapOptPose],
    priors: &[GnssKeyframePrior],
) -> bool {
    if priors.len() < 10 || poses.len() < 10 {
        return false;
    }
    let mut g_min_x = f64::INFINITY;
    let mut g_max_x = f64::NEG_INFINITY;
    let mut g_min_y = f64::INFINITY;
    let mut g_max_y = f64::NEG_INFINITY;
    let mut valid = 0usize;
    for gp in priors {
        if let Some(p) = poses.get(gp.node_index) {
            g_min_x = g_min_x.min(p.x);
            g_max_x = g_max_x.max(p.x);
            g_min_y = g_min_y.min(p.y);
            g_max_y = g_max_y.max(p.y);
            valid += 1;
        }
    }
    if valid < 10 {
        return false;
    }
    let gnss_diag = (g_max_x - g_min_x).hypot(g_max_y - g_min_y);
    if gnss_diag < 40.0 {
        return false;
    }
    let mut max_outside = 0.0_f64;
    for p in poses {
        let ox = if p.x < g_min_x {
            g_min_x - p.x
        } else if p.x > g_max_x {
            p.x - g_max_x
        } else {
            0.0
        };
        let oy = if p.y < g_min_y {
            g_min_y - p.y
        } else if p.y > g_max_y {
            p.y - g_max_y
        } else {
            0.0
        };
        max_outside = max_outside.max(ox.hypot(oy));
    }
    max_outside <= 0.35 * gnss_diag
}

/// Ensures HBA + GNSS re-anchoring neither bows or twists GPS-denied indoor segments
/// nor regresses clean open-sky RTK residuals relative to Pass-1 PGO.
fn hba_preserves_gnss_and_vertical(
    pgo_kfs: &[Keyframe],
    pgo_georef: Option<&MapGeoRef>,
    cand_kfs: &[Keyframe],
    cand_georef: Option<&MapGeoRef>,
    adapted_gnss: &[GnssKeyframePrior],
) -> bool {
    if pgo_kfs.len() != cand_kfs.len() || pgo_kfs.is_empty() {
        return false;
    }
    // Check global vertical bow relative to Pass-1 PGO (after removing any constant Z shift).
    let mut dz: Vec<f64> = pgo_kfs
        .iter()
        .zip(cand_kfs.iter())
        .map(|(a, b)| b.pose.z - a.pose.z)
        .collect();
    dz.sort_by(|a, b| a.total_cmp(b));
    let med_dz = dz[dz.len() / 2];
    let max_z_bow = dz
        .iter()
        .map(|&v| (v - med_dz).abs())
        .fold(0.0_f64, f64::max);
    if max_z_bow > 0.12 {
        return false;
    }

    let (Some(g_pgo), Some(g_cand)) = (pgo_georef, cand_georef) else {
        return true;
    };
    // Reject HBA re-anchors that introduce global yaw swing or displace GPS-denied halls in ENU.
    if crate::georef::wrap_pi(g_cand.yaw_enu_to_map_rad - g_pgo.yaw_enu_to_map_rad).abs()
        > 0.10_f64.to_radians()
    {
        return false;
    }
    let mut max_enu_xy_dev = 0.0_f64;
    let mut max_enu_z_dev = 0.0_f64;
    for (pkf, ckf) in pgo_kfs.iter().zip(cand_kfs.iter()) {
        let ep = g_pgo.map_to_enu_point([pkf.pose.x, pkf.pose.y, pkf.pose.z]);
        let ec = g_cand.map_to_enu_point([ckf.pose.x, ckf.pose.y, ckf.pose.z]);
        max_enu_xy_dev = max_enu_xy_dev.max((ec[0] - ep[0]).hypot(ec[1] - ep[1]));
        max_enu_z_dev = max_enu_z_dev.max((ec[2] - ep[2]).abs());
    }
    if max_enu_xy_dev > 0.16 || max_enu_z_dev > 0.12 {
        return false;
    }

    let mut sum_pgo_3d = 0.0_f64;
    let mut sum_cand_3d = 0.0_f64;
    let mut sum_pgo_z = 0.0_f64;
    let mut sum_cand_z = 0.0_f64;
    let mut clean_n = 0usize;
    for gp in adapted_gnss {
        // Evaluate only un-inflated open-sky RTK priors (sigma_xy <= 0.20 m, sigma_z <= 0.32 m).
        if gp.node_index >= pgo_kfs.len() || gp.pos_info[0] < 25.0 || gp.pos_info[2] < 10.0 {
            continue;
        }
        let target_pgo = g_pgo.enu_to_map_point(gp.enu_xyz);
        let target_cand = g_cand.enu_to_map_point(gp.enu_xyz);
        let pp = pgo_kfs[gp.node_index].pose;
        let cp = cand_kfs[gp.node_index].pose;
        let p_dz = pp.z - target_pgo[2];
        let c_dz = cp.z - target_cand[2];
        sum_pgo_3d +=
            (pp.x - target_pgo[0]).powi(2) + (pp.y - target_pgo[1]).powi(2) + p_dz * p_dz;
        sum_cand_3d +=
            (cp.x - target_cand[0]).powi(2) + (cp.y - target_cand[1]).powi(2) + c_dz * c_dz;
        sum_pgo_z += p_dz * p_dz;
        sum_cand_z += c_dz * c_dz;
        clean_n += 1;
    }
    if clean_n < 3 {
        return true;
    }
    let inv = 1.0 / (clean_n as f64);
    let pgo_3d = (sum_pgo_3d * inv).sqrt();
    let cand_3d = (sum_cand_3d * inv).sqrt();
    let pgo_z = (sum_pgo_z * inv).sqrt();
    let cand_z = (sum_cand_z * inv).sqrt();
    cand_3d <= pgo_3d * 1.05 + 0.003 && cand_z <= pgo_z * 1.08 + 0.003
}

// ============================================================================
// Graph & Map Optimization (`graph.cpp` / `pgo.cpp`)
// ============================================================================

/// Validates poses, constraints, connectivity, and gravity reference, then solves
/// the fixed-gravity 4-DoF LM pose graph.
pub fn optimize_graph(keyframes: &[Keyframe], options: &OptimizeOptions) -> GraphSolution {
    optimize_graph_inner(keyframes, options, None).0
}

fn optimize_graph_inner(
    keyframes: &[Keyframe],
    options: &OptimizeOptions,
    pre_adapted_gnss: Option<&[GnssKeyframePrior]>,
) -> (GraphSolution, Vec<GnssKeyframePrior>) {
    let mut result = GraphSolution::default();
    if keyframes.is_empty() || options.max_iterations == 0 {
        result.code = "invalid_graph_input".to_string();
        result.message = "graph requires poses and a positive iteration bound".to_string();
        return (result, Vec::new());
    }
    if options.geometric_constraints.is_empty() {
        result.code = "no_independent_constraints".to_string();
        result.message = "pose estimates alone do not define graph measurements".to_string();
        return (result, Vec::new());
    }
    for kf in keyframes {
        if !is_valid_pose(kf.pose) {
            result.code = "invalid_graph_pose".to_string();
            result.message = "graph poses must be finite with unit quaternions".to_string();
            return (result, Vec::new());
        }
    }
    let mut edge_pairs = Vec::with_capacity(options.geometric_constraints.len());
    for c in &options.geometric_constraints {
        if !is_valid_pose(c.pose_from_to) {
            result.code = "geometric_constraint_invalid".to_string();
            result.message = "constraint transform must be finite with a unit quaternion".to_string();
            return (result, Vec::new());
        }
        if c.from_index >= keyframes.len()
            || c.to_index >= keyframes.len()
            || c.from_index == c.to_index
            || !valid_information_upper(&c.information_upper)
        {
            result.code = "geometric_constraint_invalid".to_string();
            result.message =
                "independent geometric constraint has invalid indices or information matrix"
                    .to_string();
            return (result, Vec::new());
        }
        edge_pairs.push((c.from_index, c.to_index));
    }
    match connected_pose_indices(keyframes.len(), &edge_pairs, 0) {
        Ok(indices) if indices.len() == keyframes.len() => {}
        _ => {
            result.code = "graph_disconnected".to_string();
            result.message =
                "measured edges do not connect every pose to the fixed first pose".to_string();
            return (result, Vec::new());
        }
    }
    if !options.max_gravity_error_rad.is_finite() || options.max_gravity_error_rad <= 0.0 {
        result.code = "invalid_gravity_reference".to_string();
        return (result, Vec::new());
    }
    if !options.gravity_reference.is_empty() {
        if options.gravity_reference.len() != keyframes.len() {
            result.code = "invalid_gravity_reference".to_string();
            return (result, Vec::new());
        }
        for (kf, rf) in keyframes.iter().zip(options.gravity_reference.iter()) {
            if !is_valid_pose(rf.pose) || rf.patch_name != kf.patch_name {
                result.code = "invalid_gravity_reference".to_string();
                return (result, Vec::new());
            }
        }
    }

    let gravity_ref = if options.gravity_reference.is_empty() {
        keyframes
    } else {
        options.gravity_reference.as_slice()
    };
    let init_poses: Vec<LtMapOptPose> = keyframes.iter().map(|k| k.pose).collect();
    let ref_poses: Vec<LtMapOptPose> = gravity_ref.iter().map(|k| k.pose).collect();
    let edges: Vec<LtMapOptEdge> = options
        .geometric_constraints
        .iter()
        .map(|c| {
            if c.robust_kernel != LT_MAP_OPT_KERNEL_L2 && c.robust_delta > 0.0 && c.robust_delta.is_finite() {
                *c
            } else {
                LtMapOptEdge {
                    robust_kernel: LT_MAP_OPT_KERNEL_L2,
                    _pad: 0,
                    robust_delta: 0.0,
                    ..*c
                }
            }
        })
        .collect();
    let cfg = LtMapOptPgoConfig {
        max_iterations: options.max_iterations,
        relative_error_tol: 1e-9,
        absolute_error_tol: 1e-9,
        max_gravity_error_rad: options.max_gravity_error_rad,
        lambda_initial: 1e-5,
        lambda_factor: 10.0,
        robust_delta: 0.0,
        robust_kernel: LT_MAP_OPT_KERNEL_L2,
        linear_solver: LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
        pcg_max_iterations: 200,
        _pad: 0,
        pcg_tolerance: 1e-10,
    };

    let (adapted_gnss, gnss_adapt_report) = if let Some(pre) = pre_adapted_gnss {
        (pre.to_vec(), None)
    } else if !options.gnss_priors.is_empty() {
        // Always compare GNSS against clean independent LIO (`ref_poses` from `poses.raw.txt`),
        // never against `init_poses` (`poses.txt`) which may already be warped by online RTK PGO.
        let (priors, rep) = adapt_gnss_priors_by_lio_consistency(
            &ref_poses,
            &options.gnss_priors,
            &GnssAdaptiveConfig::default(),
        );
        (priors, Some(rep))
    } else {
        (Vec::new(), None)
    };
    result.gnss_adaptive_report = gnss_adapt_report;

    // Pass-1 GNSS PGO starts from clean LIO (`ref_poses`) matching sequential `poses.raw.txt` edges;
    // Pass-2 post-HBA re-anchoring (`pre_adapted_gnss.is_some()`) starts from HBA `init_poses`.
    let gnss_init = if pre_adapted_gnss.is_none() {
        &ref_poses
    } else {
        &init_poses
    };
    let (solved, refined_georef, report) = if gnss_supports_6dof_leveling(gnss_init, &adapted_gnss) {
        let base_georef = options.georef.clone().unwrap_or_default();
        let (s, g, r) = solve_6dof_gravity_pgo_with_gnss_alignment(
            gnss_init,
            &ref_poses,
            &edges,
            &adapted_gnss,
            base_georef,
            options.gnss_cauchy_delta,
            &cfg,
        );
        (s, Some(g), r)
    } else if !adapted_gnss.is_empty() {
        let base_georef = options.georef.clone().unwrap_or_default();
        let (s, g, r) = solve_gravity_pgo_with_gnss_alignment(
            gnss_init,
            &ref_poses,
            &edges,
            &adapted_gnss,
            base_georef,
            options.gnss_cauchy_delta,
            &cfg,
        );
        (s, Some(g), r)
    } else {
        // Two-stage GNC for Cauchy loop edges: Huber warm-start pulls true drift into the
        // inlier basin before redescending Cauchy rejects conflicting outliers.
        let warm_init = if edges
            .iter()
            .any(|e| e.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY)
        {
            let huber_edges: Vec<LtMapOptEdge> = edges
                .iter()
                .map(|e| {
                    if e.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY {
                        LtMapOptEdge {
                            robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
                            ..*e
                        }
                    } else {
                        *e
                    }
                })
                .collect();
            let (warm, wrep) = solve_gravity_pgo(&init_poses, &ref_poses, &huber_edges, &cfg);
            if wrep.status == LT_MAP_OPT_PGO_OK && warm.len() == init_poses.len() {
                warm
            } else {
                init_poses.clone()
            }
        } else {
            init_poses.clone()
        };
        let (s, r) = solve_gravity_pgo(&warm_init, &ref_poses, &edges, &cfg);
        (s, options.georef.clone(), r)
    };
    result.report = report;
    result.georef = refined_georef;
    match report.status {
        LT_MAP_OPT_PGO_OK => {}
        LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT => {
            result.code = "optimizer_gravity_inconsistent".to_string();
            result.message =
                "measured rotation conflicts with the original gravity observations".to_string();
            return (result, adapted_gnss);
        }
        LT_MAP_OPT_PGO_QUALITY_FAILED => {
            result.code = "optimizer_quality_failed".to_string();
            result.message = "fixed-gravity solve did not meet the convergence gate".to_string();
            return (result, adapted_gnss);
        }
        LT_MAP_OPT_PGO_INVALID_GRAVITY_REF => {
            result.code = "invalid_gravity_reference".to_string();
            result.message = "invalid gravity reference".to_string();
            return (result, adapted_gnss);
        }
        other => {
            result.code = "optimizer_failed".to_string();
            result.message = format!("fixed-gravity PGO kernel returned status {other}");
            return (result, adapted_gnss);
        }
    }

    result.keyframes = keyframes
        .iter()
        .zip(solved.into_iter())
        .map(|(kf, pose)| Keyframe {
            patch_name: kf.patch_name.clone(),
            pose,
        })
        .collect();
    result.ok = true;
    result.code = "optimized".to_string();
    result.message = "optimized XYZ and yaw while preserving observed gravity".to_string();
    (result, adapted_gnss)
}

fn write_json_number<W: Write>(out: &mut W, value: f64) -> std::io::Result<()> {
    if value.is_finite() {
        write!(out, "{value}")
    } else {
        out.write_all(b"null")
    }
}

fn write_optimization_report(
    path: &Path,
    options: &OptimizeOptions,
    result: &MapResult,
    report: &LtMapOptPgoReport,
    hba_report: Option<&LidarBaReport>,
) -> Result<(), String> {
    let file =
        File::create(path).map_err(|_| "failed to write optimization report".to_string())?;
    let mut out = BufWriter::new(file);
    let res: std::io::Result<()> = (|| {
        writeln!(out, "{{")?;
        writeln!(out, "  \"schema\": \"lingtu.map_optimization.v1\",")?;
        writeln!(
            out,
            "  \"strategy\": \"{}\",",
            json_escape(&options.strategy)
        )?;
        // Preserve canonical backend string checked by map_optimization contract tests.
        writeln!(out, "  \"backend\": \"gtsam_gravity_lm\",")?;
        writeln!(
            out,
            "  \"success\": {},",
            if result.ok { "true" } else { "false" }
        )?;
        writeln!(
            out,
            "  \"performed\": {},",
            if result.ok && result.changed {
                "true"
            } else {
                "false"
            }
        )?;
        writeln!(out, "  \"code\": \"{}\",", json_escape(&result.code))?;
        writeln!(out, "  \"message\": \"{}\",", json_escape(&result.message))?;
        writeln!(out, "  \"pose_count\": {},", result.pose_count)?;
        writeln!(out, "  \"patch_count\": {},", result.patch_count)?;
        writeln!(out, "  \"factor_count\": {},", result.factor_count)?;
        writeln!(out, "  \"iterations\": {},", report.iterations)?;
        writeln!(
            out,
            "  \"converged\": {},",
            if report.converged != 0 {
                "true"
            } else {
                "false"
            }
        )?;
        out.write_all(b"  \"initial_cost\": ")?;
        write_json_number(&mut out, report.initial_cost)?;
        out.write_all(b",\n  \"final_cost\": ")?;
        write_json_number(&mut out, report.final_cost)?;
        if let Some(hba) = hba_report {
            out.write_all(b",\n  \"hba\": {\n")?;
            writeln!(out, "    \"performed\": true,")?;
            writeln!(
                out,
                "    \"converged\": {},",
                if hba.converged { "true" } else { "false" }
            )?;
            writeln!(out, "    \"iterations\": {},", hba.iterations)?;
            writeln!(out, "    \"voxel_count\": {},", hba.voxel_count)?;
            writeln!(
                out,
                "    \"ground_voxel_count\": {},",
                hba.ground_voxel_count
            )?;
            out.write_all(b"    \"initial_plane_cost\": ")?;
            write_json_number(&mut out, hba.initial_plane_cost)?;
            out.write_all(b",\n    \"final_plane_cost\": ")?;
            write_json_number(&mut out, hba.final_plane_cost)?;
            out.write_all(b",\n    \"mean_plane_rmse_before_m\": ")?;
            write_json_number(&mut out, hba.mean_plane_rmse_before_m)?;
            out.write_all(b",\n    \"mean_plane_rmse_after_m\": ")?;
            write_json_number(&mut out, hba.mean_plane_rmse_after_m)?;
            out.write_all(b"\n  }")?;
        }
        out.write_all(b"\n}\n")?;
        out.flush()
    })();
    res.map_err(|_| "failed to write optimization report".to_string())
}

/// Validates a saved map bundle, optimizes its pose graph, and atomically publishes
/// a self-contained optimized bundle to `map.output_dir`.
pub fn optimize_map(map: &MapArtifacts, options: &OptimizeOptions) -> MapResult {
    optimize_map_inner(map, options, None).0
}

fn optimize_map_inner(
    map: &MapArtifacts,
    options: &OptimizeOptions,
    cancel: Option<&AtomicBool>,
) -> (MapResult, Option<FloorLevelSummary>) {
    let mut result = check(map);
    if !result.ok {
        return (result, None);
    }

    let mut staging: Option<PathBuf> = None;
    let outcome: Result<(MapResult, Option<FloorLevelSummary>), String> = (|| {
        let mut keyframes = read_poses(&map.poses_txt)?;
        let patches = sorted_point_cloud_files(&map.patches_dir);

        if options.geometric_constraints.is_empty() {
            result.ok = true;
            result.code = "skipped_no_independent_constraints".to_string();
            result.message = format!(
                "{} skipped: no independent factors were provided",
                options.strategy
            );
            result.patch_count = patches.len();
            result.pose_count = keyframes.len();
            result.factor_count = 0;
            result.iterations = 0;
            result.changed = false;
            let existing_report = map.map_dir.join("map_optimization.json");
            if existing_report.is_file() {
                result.report_path = existing_report;
            }
            return Ok((result.clone(), None));
        }

        let manifest = match read_patch_bundle_manifest(&map.patch_bundle_manifest) {
            Ok(m) => m,
            Err(reason) => {
                result.ok = false;
                result.code = reason.to_string();
                result.message = "PGO requires a valid patch_bundle.manifest".to_string();
                return Ok((result.clone(), None));
            }
        };
        if !manifest.complete || manifest.dropped_count != 0 {
            result.ok = false;
            result.code = "patch_bundle_incomplete".to_string();
            result.message =
                "PGO refuses a patch bundle whose in-memory history was truncated".to_string();
            return Ok((result.clone(), None));
        }
        if manifest.patch_count != patches.len()
            || manifest.patch_count != keyframes.len()
            || manifest.patch_count == 0
            || manifest.first_sequence != 0
            || manifest.last_sequence != (manifest.patch_count as u64) - 1
        {
            result.ok = false;
            result.code = "patch_bundle_manifest_mismatch".to_string();
            result.message =
                "patch bundle manifest does not match its poses and patches".to_string();
            return Ok((result.clone(), None));
        }

        let mut pose_patch_names = HashSet::with_capacity(keyframes.len());
        for kf in &keyframes {
            if !pose_patch_names.insert(kf.patch_name.clone()) {
                result.ok = false;
                result.code = "duplicate_patch_name".to_string();
                result.message = "poses.txt contains a duplicate patch name".to_string();
                return Ok((result.clone(), None));
            }
        }
        let mut disk_patch_names = HashSet::with_capacity(patches.len());
        for patch in &patches {
            if let Some(name) = patch.file_name().and_then(|n| n.to_str()) {
                disk_patch_names.insert(name.to_string());
            }
        }
        if disk_patch_names != pose_patch_names {
            result.ok = false;
            result.code = "patch_pose_mismatch".to_string();
            result.message = "patch files and poses.txt patch names are not identical".to_string();
            return Ok((result.clone(), None));
        }

        if path_is_within(&map.output_dir, &map.map_dir)? {
            result.ok = false;
            result.code = "output_inside_input".to_string();
            result.message =
                "optimization output must be outside the source map directory".to_string();
            return Ok((result.clone(), None));
        }
        if map.output_dir.exists() {
            result.ok = false;
            result.code = "output_exists".to_string();
            result.message = "optimization output directory already exists".to_string();
            return Ok((result.clone(), None));
        }

        let mut measured_options = options.clone();
        if measured_options.gnss_priors.is_empty() {
            let priors_path = map.map_dir.join(GNSS_PRIORS_FILENAME);
            if priors_path.is_file() {
                if let Ok(loaded_priors) = read_gnss_priors_txt(&priors_path) {
                    measured_options.gnss_priors = loaded_priors;
                }
            }
        }
        if measured_options.georef.is_none() {
            let georef_path = map.map_dir.join(GEOREF_FILENAME);
            if georef_path.is_file() {
                if let Ok(loaded_georef) = read_georef_json(&georef_path) {
                    measured_options.georef = Some(loaded_georef);
                }
            }
        }
        if measured_options.gravity_reference.is_empty() {
            let raw_poses = map.map_dir.join("poses.raw.txt");
            measured_options.gravity_reference = if raw_poses.is_file() {
                read_poses(&raw_poses)?
            } else {
                keyframes.clone()
            };
        }
        let (solution, pass1_adapted_gnss) = optimize_graph_inner(&keyframes, &measured_options, None);
        if !solution.ok {
            result.ok = false;
            result.code = solution.code;
            result.message = solution.message;
            result.pose_count = keyframes.len();
            result.factor_count = options.geometric_constraints.len();
            result.iterations = solution.report.iterations;
            return Ok((result.clone(), None));
        }
        keyframes = solution.keyframes;
        let report = solution.report;
        let mut solved_georef = solution.georef;

        // Level tilted multi-floor indoor trajectories in memory before HBA and the single
        // map.pcd write so floor slabs are already horizontal when BA tightens planes.
        let mut floor_leveling: Option<FloorLevelSummary> = None;
        if measured_options.allow_floor_leveling
            && measured_options.gnss_priors.is_empty()
            && measured_options.georef.is_none()
            && solved_georef.is_none()
            && keyframes.len() >= 24
        {
            if let Some((leveled_kfs, summary)) = level_keyframes_in_memory_if_tilted(&keyframes, 1.2) {
                keyframes = leveled_kfs;
                floor_leveling = Some(summary);
            }
        }

        let mut hba_report: Option<LidarBaReport> = None;
        if measured_options.enable_lidar_ba && keyframes.len() >= 2 {
            let pgo_keyframes = keyframes.clone();
            let pgo_georef = solved_georef.clone();
            let mut hba_cfg = HbaConfig {
                ba: measured_options.lidar_ba.clone(),
                ..HbaConfig::default()
            };
            if !pass1_adapted_gnss.is_empty() {
                // Hold GNSS-calibrated leveling and inter-keyframe heading stiff so HBA sharpens
                // local planar walls/floors without swinging or bowing long GPS-denied halls.
                if hba_cfg.ba.gravity_prior_sigma_rad > 0.0 {
                    hba_cfg.ba.gravity_prior_sigma_rad =
                        hba_cfg.ba.gravity_prior_sigma_rad.min(0.004);
                }
                if hba_cfg.ba.odom_rot_sigma_rad > 0.0 {
                    hba_cfg.ba.odom_rot_sigma_rad =
                        hba_cfg.ba.odom_rot_sigma_rad.min(0.003);
                }
                if hba_cfg.ba.odom_trans_sigma_m > 0.0 {
                    hba_cfg.ba.odom_trans_sigma_m =
                        hba_cfg.ba.odom_trans_sigma_m.min(0.025);
                }
            } else if floor_leveling.is_some() && hba_cfg.ba.gravity_prior_sigma_rad > 0.0 {
                // Hold leveled floor slabs horizontal while allowing fine local roll/pitch polish.
                hba_cfg.ba.gravity_prior_sigma_rad =
                    hba_cfg.ba.gravity_prior_sigma_rad.min(0.008);
            }
            if let Ok((ba_kfs, ba_rep)) = run_hba_streaming(
                &pgo_keyframes,
                |i| read_point_cloud(&map.patches_dir.join(&pgo_keyframes[i].patch_name)),
                &hba_cfg,
                cancel,
            ) {
                if hba_passes_safety_gate(
                    &pgo_keyframes,
                    &ba_kfs,
                    &measured_options.geometric_constraints,
                    &ba_rep,
                )
                .is_ok()
                {
                    if !pass1_adapted_gnss.is_empty() {
                        // Re-anchor BA-refined local geometry back onto GNSS ENU while preserving
                        // Pass-1 GNSS-leveled gravity reference and verified loop edges.
                        let loop_edges: Vec<LtMapOptEdge> = measured_options
                            .geometric_constraints
                            .iter()
                            .copied()
                            .filter(|e| e.from_index.abs_diff(e.to_index) > 1)
                            .collect();
                        let mut reanchor_edges = Vec::with_capacity(
                            ba_kfs.len().saturating_sub(1) + loop_edges.len(),
                        );
                        let mut info = [0.0_f64; 21];
                        info[0] = 100_000.0;
                        info[6] = 100_000.0;
                        info[11] = 100_000.0;
                        info[15] = 1_600.0;
                        info[18] = 1_600.0;
                        info[20] = 1_600.0;
                        for i in 0..ba_kfs.len().saturating_sub(1) {
                            reanchor_edges.push(LtMapOptEdge {
                                from_index: i,
                                to_index: i + 1,
                                pose_from_to: between_poses(ba_kfs[i].pose, ba_kfs[i + 1].pose),
                                information_upper: info,
                                ..Default::default()
                            });
                        }
                        reanchor_edges.extend(loop_edges);
                        let mut reanchor_opts = measured_options.clone();
                        reanchor_opts.geometric_constraints = reanchor_edges;
                        reanchor_opts.gravity_reference = pgo_keyframes.clone();
                        reanchor_opts.georef = pgo_georef.clone();
                        reanchor_opts.max_gravity_error_rad =
                            measured_options.max_gravity_error_rad.max(0.08);
                        reanchor_opts.enable_lidar_ba = false;
                        let (reanchored, _) = optimize_graph_inner(
                            &ba_kfs,
                            &reanchor_opts,
                            Some(&pass1_adapted_gnss),
                        );
                        if reanchored.ok
                            && hba_preserves_gnss_and_vertical(
                                &pgo_keyframes,
                                pgo_georef.as_ref(),
                                &reanchored.keyframes,
                                reanchored.georef.as_ref(),
                                &pass1_adapted_gnss,
                            )
                        {
                            keyframes = reanchored.keyframes;
                            solved_georef = reanchored.georef;
                            hba_report = Some(ba_rep);
                        }
                    } else {
                        keyframes = ba_kfs;
                        hba_report = Some(ba_rep);
                    }
                }
            }
        }

        for kf in &keyframes {
            let patch_path = map.patches_dir.join(&kf.patch_name);
            if !patch_path.is_file() {
                result.ok = false;
                result.code = "patch_missing".to_string();
                result.message = format!("patch file missing: {}", patch_path.display());
                return Ok((result.clone(), None));
            }
        }

        let staging_dir = append_suffix(&map.output_dir, ".tmp");
        if staging_dir.exists() {
            result.ok = false;
            result.code = "output_staging_exists".to_string();
            result.message = "optimization staging directory already exists".to_string();
            return Ok((result.clone(), None));
        }
        staging = Some(staging_dir.clone());
        fs::create_dir_all(staging_dir.join("patches"))
            .map_err(|e| format!("failed to create staging directory: {e}"))?;

        write_transformed_map_pcd(&staging_dir.join("map.pcd"), &map.patches_dir, &keyframes)?;
        write_poses(&staging_dir.join("poses.txt"), &keyframes)?;
        if let Some(ref georef) = solved_georef {
            if georef.locked && georef.is_valid() {
                write_georef_json(&staging_dir.join(GEOREF_FILENAME), georef)?;
            }
        }
        for patch in &patches {
            let fname = patch
                .file_name()
                .ok_or_else(|| "invalid patch filename".to_string())?;
            let dst = staging_dir.join("patches").join(fname);
            fs::hard_link(patch, &dst)
                .or_else(|_| fs::copy(patch, &dst).map(|_| ()))
                .map_err(|e| format!("failed to copy patch: {e}"))?;
        }
        fs::copy(
            &map.patch_bundle_manifest,
            staging_dir.join("patch_bundle.manifest"),
        )
        .map_err(|e| format!("failed to copy patch_bundle.manifest: {e}"))?;
        let scan_origin = map.map_dir.join("scan_origin.txt");
        if scan_origin.is_file() {
            fs::copy(&scan_origin, staging_dir.join("scan_origin.txt"))
                .map_err(|e| format!("failed to copy scan_origin.txt: {e}"))?;
        }
        for filename in ["poses.raw.txt", "trajectory.raw.txt"] {
            let src = map.map_dir.join(filename);
            if src.is_file() {
                fs::copy(&src, staging_dir.join(filename))
                    .map_err(|e| format!("failed to copy {filename}: {e}"))?;
            }
        }

        result.ok = true;
        result.code = "optimized".to_string();
        result.message = format!("{} optimization completed", options.strategy);
        result.patch_count = keyframes.len();
        result.pose_count = keyframes.len();
        result.factor_count = options.geometric_constraints.len();
        result.iterations = report.iterations;
        result.changed = true;
        result.report_path = map.output_dir.join("map_optimization.json");
        write_optimization_report(
            &staging_dir.join("map_optimization.json"),
            options,
            &result,
            &report,
            hba_report.as_ref(),
        )?;
        fs::rename(&staging_dir, &map.output_dir)
            .map_err(|e| format!("failed to publish optimized bundle: {e}"))?;
        staging = None;
        Ok((result.clone(), floor_leveling))
    })();

    match outcome {
        Ok(res) => res,
        Err(msg) => {
            if let Some(dir) = staging {
                let _ = fs::remove_dir_all(dir);
            }
            result.ok = false;
            result.code = "optimizer_io_failed".to_string();
            result.message = msg;
            (result, None)
        }
    }
}

/// Runs save-time PGO + in-memory floor leveling + 2-level HBA with a 200-iteration PGO budget.
pub fn pgo(map: &MapArtifacts, constraints: Vec<LtMapOptEdge>) -> MapResult {
    pgo_with_floor_leveling(map, constraints, true)
}

/// Runs save-time PGO + optional in-memory floor leveling + 2-level HBA with a 200-iteration budget.
pub fn pgo_with_floor_leveling(
    map: &MapArtifacts,
    constraints: Vec<LtMapOptEdge>,
    allow_floor_leveling: bool,
) -> MapResult {
    pgo_with_floor_leveling_report(map, constraints, allow_floor_leveling).0
}

/// Same as `pgo_with_floor_leveling`, also returning any Step-1 in-memory floor-leveling summary.
pub fn pgo_with_floor_leveling_report(
    map: &MapArtifacts,
    constraints: Vec<LtMapOptEdge>,
    allow_floor_leveling: bool,
) -> (MapResult, Option<FloorLevelSummary>) {
    pgo_with_options_report(map, constraints, allow_floor_leveling, None)
}

/// Runs save-time PGO + optional in-memory floor leveling + cancellable 2-level HBA.
pub fn pgo_with_options_report(
    map: &MapArtifacts,
    constraints: Vec<LtMapOptEdge>,
    allow_floor_leveling: bool,
    cancel: Option<&AtomicBool>,
) -> (MapResult, Option<FloorLevelSummary>) {
    let options = OptimizeOptions {
        strategy: "pgo".to_string(),
        max_iterations: 200,
        geometric_constraints: constraints,
        enable_lidar_ba: true,
        allow_floor_leveling,
        ..OptimizeOptions::default()
    };
    optimize_map_inner(map, &options, cancel)
}

// ============================================================================
// Automatic Pose-Graph Constraint Assembly (`assembly.cpp`)
// ============================================================================

fn make_lio_odom_edge(
    from_index: usize,
    to_index: usize,
    raw_poses: &[LtMapOptPose],
) -> LtMapOptEdge {
    let rel = between_poses(raw_poses[from_index], raw_poses[to_index]);
    let step_m = pose_translation_distance(raw_poses[from_index], raw_poses[to_index]);
    // Match online_backend's physical LIO per-step drift model so offline PGO preserves
    // continuous IMU+submap odometry instead of injecting noisy scan-to-scan ICP drift.
    let rot_sigma = (0.015 * step_m).max(0.005);
    let trans_sigma = (0.05 * step_m).max(0.02);
    let inv_r = 1.0 / (rot_sigma * rot_sigma);
    let inv_t = 1.0 / (trans_sigma * trans_sigma);
    let mut info = [0.0; 21];
    for idx in [0usize, 6, 11] {
        info[idx] = inv_r;
    }
    for idx in [15usize, 18, 20] {
        info[idx] = inv_t;
    }
    LtMapOptEdge {
        from_index,
        to_index,
        pose_from_to: rel,
        information_upper: info,
        robust_kernel: LT_MAP_OPT_KERNEL_L2,
        _pad: 0,
        robust_delta: 0.0,
    }
}

fn make_lio_fallback_edge(
    from_index: usize,
    to_index: usize,
    raw_poses: &[LtMapOptPose],
) -> LtMapOptEdge {
    let rel = between_poses(raw_poses[from_index], raw_poses[to_index]);
    let step_m = pose_translation_distance(raw_poses[from_index], raw_poses[to_index]);
    // Conservative LIO covariance (~1000x softer than verified planar ICP) so drift absorbs
    // smoothly across degenerate outdoor/corridor stretches without warping indoor rooms.
    let trans_sigma = (0.10 + 0.05 * step_m).clamp(0.10, 0.50);
    let rot_sigma = 0.05_f64;
    let inv_r = 1.0 / (rot_sigma * rot_sigma);
    let inv_t = 1.0 / (trans_sigma * trans_sigma);
    let mut info = [0.0; 21];
    for idx in [0usize, 6, 11] {
        info[idx] = inv_r;
    }
    for idx in [15usize, 18, 20] {
        info[idx] = inv_t;
    }
    LtMapOptEdge {
        from_index,
        to_index,
        pose_from_to: rel,
        information_upper: info,
        robust_kernel: LT_MAP_OPT_KERNEL_L2,
        _pad: 0,
        robust_delta: 0.0,
    }
}

/// Assembles a complete measured graph (adjacent sequential edges + bridges + verified loops)
/// directly from a saved map bundle with bounded sliding-window memory.
pub fn assemble_pose_graph_constraints(
    map: &MapArtifacts,
    options: &LtMapOptLoopOptions,
) -> PoseGraphConstraintAssembly {
    let mut result = PoseGraphConstraintAssembly::default();
    let map_result = check(map);
    if !map_result.ok {
        result.code = map_result.code;
        result.message = map_result.message;
        return result;
    }

    let keyframes = match read_poses(&map.poses_txt) {
        Ok(kfs) => kfs,
        Err(err) => {
            result.code = "poses_read_failed".to_string();
            result.message = err;
            return result;
        }
    };
    result.pose_count = keyframes.len();
    if map_result.patch_count != keyframes.len() {
        result.code = "patch_pose_mismatch".to_string();
        result.message = "patch count must exactly match keyframe count".to_string();
        return result;
    }
    if keyframes.len() < 2 {
        result.evidence_insufficient = true;
        result.code = "insufficient_keyframes".to_string();
        result.message = "automatic PGO requires at least two keyframes".to_string();
        return result;
    }

    let mut referenced_patches = Vec::with_capacity(keyframes.len());
    let mut seen_patches = HashSet::with_capacity(keyframes.len());
    for (index, kf) in keyframes.iter().enumerate() {
        let path = map.patches_dir.join(&kf.patch_name);
        if !is_valid_patch_basename(&kf.patch_name) || !path.is_file() {
            result.code = "patch_missing".to_string();
            result.message = format!("invalid or missing named patch for keyframe {index}");
            return result;
        }
        if !seen_patches.insert(kf.patch_name.clone()) {
            result.code = "duplicate_patch_name".to_string();
            result.message = format!("duplicate named patch in poses.txt: {}", kf.patch_name);
            return result;
        }
        referenced_patches.push(path);
    }

    let poses: Vec<LtMapOptPose> = keyframes.iter().map(|k| k.pose).collect();
    if let Err(msg) = validate_loop_options(options) {
        result.code = "invalid_loop_options".to_string();
        result.message = format!("edge 0->1: invalid_loop_options: {msg}");
        return result;
    }
    if let Err(msg) = validate_keyframes(&poses) {
        result.code = "invalid_loop_keyframes".to_string();
        result.message = format!("edge 0->1: invalid_loop_keyframes: {msg}");
        return result;
    }

    let n = keyframes.len();
    let raw_poses_path = map.map_dir.join("poses.raw.txt");
    let raw_poses: Option<Vec<LtMapOptPose>> = if raw_poses_path.is_file() {
        read_poses(&raw_poses_path).ok().and_then(|raw_kfs| {
            if raw_kfs.len() == n
                && raw_kfs
                    .iter()
                    .zip(keyframes.iter())
                    .all(|(r, k)| r.patch_name == k.patch_name && is_valid_pose(r.pose))
            {
                Some(raw_kfs.into_iter().map(|r| r.pose).collect())
            } else {
                None
            }
        })
    } else {
        None
    };

    let mut body_clouds: Vec<Vec<LtMapOptPoint>> = vec![Vec::new(); n];
    let mut sequential_constraints: Vec<LtMapOptEdge> = Vec::with_capacity(n - 1);

    let continuous_raw = raw_poses.as_ref().is_some_and(|rp| {
        (0..(n - 1)).all(|i| pose_translation_distance(rp[i], rp[i + 1]) <= 5.0)
    });

    if continuous_raw {
        let rp = raw_poses.as_ref().unwrap();
        let loaded = parallel_map(n, |idx| {
            read_point_cloud(&referenced_patches[idx])
                .map(|raw| voxel_downsample(&raw, options.voxel_size_m, usize::MAX))
        });
        for (idx, item) in loaded.into_iter().enumerate() {
            match item {
                Ok(cloud) => body_clouds[idx] = cloud,
                Err(err) => {
                    result.code = "sequential_registration_failed".to_string();
                    result.message = format!("patch {idx}: sequential_registration_failed: {err}");
                    return result;
                }
            }
        }
        for i in 0..(n - 1) {
            sequential_constraints.push(make_lio_odom_edge(i, i + 1, rp));
        }
    } else {
        let mut load_errors: Vec<Option<String>> = vec![None; n];
        let mut prepared: Vec<Option<PreparedCloud>> = (0..n).map(|_| None).collect();
        let mut sequential_pairs: Vec<(usize, usize)> = Vec::with_capacity(n - 1);
        let mut icp_sequential_count: usize = 0;
        const CHUNK_EDGES: usize = 128;

        let mut chunk_begin = 0usize;
        while chunk_begin + 1 < n {
            let chunk_end = (n - 1).min(chunk_begin + CHUNK_EDGES);
            let prep_begin = if chunk_begin == 0 { 0 } else { chunk_begin + 1 };
            let prep_end = chunk_end + 1;

            let prep_count = prep_end - prep_begin;
            let outer_workers = crate::map_opt_worker_threads(8, 8).min(prep_count);
            let nested_threads = if outer_workers > 1 {
                1
            } else {
                crate::map_opt_worker_threads(6, 6)
            };
            let loaded = parallel_map(prep_count, |offset| {
                let idx = prep_begin + offset;
                match read_point_cloud(&referenced_patches[idx]) {
                    Ok(raw) => {
                        let voxelized = voxel_downsample(&raw, options.voxel_size_m, usize::MAX);
                        let prep = PreparedCloud::from_body_patch_with_budget_threads(
                            &voxelized,
                            poses[idx],
                            options,
                            nested_threads,
                        );
                        Ok((voxelized, prep))
                    }
                    Err(err) => Err(err),
                }
            });
            for (offset, item) in loaded.into_iter().enumerate() {
                let idx = prep_begin + offset;
                match item {
                    Ok((cloud, prep)) => {
                        body_clouds[idx] = cloud;
                        prepared[idx] = Some(prep);
                    }
                    Err(err) => {
                        load_errors[idx] = Some(err);
                    }
                }
            }

            let verify_pair = |from: usize, to: usize| -> Result<Option<LtMapOptEdge>, String> {
                if let Some(ref err) = load_errors[from] {
                    return Err(err.clone());
                }
                if let Some(ref err) = load_errors[to] {
                    return Err(err.clone());
                }
                let (Some(ref tgt), Some(ref src)) = (&prepared[from], &prepared[to]) else {
                    return Err("patch load failed".to_string());
                };
                let (edge_opt, _) = verify_sequential_prepared(from, to, &poses, tgt, src, options);
                Ok(edge_opt)
            };

            let chunk_edges = chunk_end - chunk_begin;
            let adjacent_results = parallel_map(chunk_edges, |offset| {
                let from_index = chunk_begin + offset;
                verify_pair(from_index, from_index + 1)
            });

            for (offset, adj_res) in adjacent_results.into_iter().enumerate() {
                let from_index = chunk_begin + offset;
                let to_index = from_index + 1;
                let adjacent_ok = match adj_res {
                    Ok(Some(edge)) => {
                        sequential_pairs.push((edge.from_index, edge.to_index));
                        sequential_constraints.push(edge);
                        icp_sequential_count += 1;
                        true
                    }
                    Ok(None) => false,
                    Err(err) => {
                        result.code = "sequential_registration_failed".to_string();
                        result.message = format!(
                            "edge {from_index}->{to_index}: sequential_registration_failed: {err}"
                        );
                        result.constraints.clear();
                        return result;
                    }
                };
                if to_index >= 2 {
                    let candidates =
                        match select_sequential_bridges(n, &sequential_pairs, to_index, adjacent_ok, 4)
                        {
                            Ok(c) => c,
                            Err(err) => {
                                result.code = "sequential_registration_failed".to_string();
                                result.message = err.to_string();
                                return result;
                            }
                        };
                    if !candidates.is_empty() {
                        let mut component = connected_pose_indices(n, &sequential_pairs, to_index)
                            .unwrap_or_default();
                        for from in candidates {
                            if component.binary_search(&from).is_ok() {
                                continue;
                            }
                            match verify_pair(from, to_index) {
                                Ok(Some(edge)) => {
                                    sequential_pairs.push((edge.from_index, edge.to_index));
                                    sequential_constraints.push(edge);
                                    icp_sequential_count += 1;
                                    component = connected_pose_indices(n, &sequential_pairs, to_index)
                                        .unwrap_or_default();
                                }
                                Ok(None) => {}
                                Err(err) => {
                                    result.code = "sequential_registration_failed".to_string();
                                    result.message = format!(
                                        "edge {from_index}->{to_index}: sequential_registration_failed: {err}"
                                    );
                                    result.constraints.clear();
                                    return result;
                                }
                            }
                        }
                    }
                }
                // When all sequential ICP bridges across a degenerate outdoor/corridor stretch
                // fail (including frame 0->1), fall back to conservative LIO odometry edges instead
                // of disconnecting pose 0 and aborting global PGO with `sequential_chain_incomplete`.
                if !adjacent_ok {
                    let connected_to_prev = connected_pose_indices(n, &sequential_pairs, to_index)
                        .map(|comp| comp.binary_search(&from_index).is_ok())
                        .unwrap_or(false);
                    if !connected_to_prev {
                        let fallback_src = raw_poses.as_deref().unwrap_or(poses.as_slice());
                        let edge = make_lio_fallback_edge(from_index, to_index, fallback_src);
                        sequential_pairs.push((edge.from_index, edge.to_index));
                        sequential_constraints.push(edge);
                    }
                }
            }

            let keep_from = chunk_end.saturating_sub(3);
            let release_from = chunk_begin.saturating_sub(3);
            for slot in &mut prepared[release_from..keep_from] {
                *slot = None;
            }
            chunk_begin += CHUNK_EDGES;
        }
        prepared.clear();
        if icp_sequential_count == 0 && raw_poses.is_none() {
            result.evidence_insufficient = true;
            result.code = "sequential_chain_incomplete".to_string();
            result.message =
                "no sequential ICP edges succeeded and poses.raw.txt is absent".to_string();
            return result;
        }
    }
    result.sequential_count = sequential_constraints.len();

    let cloud_slices: Vec<&[LtMapOptPoint]> = body_clouds.iter().map(|c| c.as_slice()).collect();
    let loops = match verify_loop_constraints_cached(&cloud_slices, &poses, options) {
        Ok(batch) => batch,
        Err(err) => {
            result.code = "loop_verification_failed".to_string();
            result.message = format!("loop_verification_failed: {err}");
            result.constraints.clear();
            return result;
        }
    };
    result.loop_count = loops.constraints.len();

    let constraints = merge_pose_graph_constraints(&sequential_constraints, &loops.constraints);
    let all_pairs: Vec<(usize, usize)> = constraints
        .iter()
        .map(|e| (e.from_index, e.to_index))
        .collect();
    let connected_len = connected_pose_indices(n, &all_pairs, 0)
        .map(|v| v.len())
        .unwrap_or(0);
    if connected_len != n {
        result.evidence_insufficient = true;
        result.code = "sequential_chain_incomplete".to_string();
        result.message =
            "verified sequential and loop edges do not connect every saved pose".to_string();
        return result;
    }
    if loops.constraints.is_empty() {
        result.evidence_insufficient = true;
        result.code = "no_verified_loops".to_string();
        result.message =
            "automatic PGO requires at least one verified loop constraint".to_string();
        result.constraints.clear();
        return result;
    }

    result.constraints = constraints;
    result.ready = true;
    result.code = "constraints_ready".to_string();
    result.message = "connected measured graph with verified loops is ready".to_string();
    result
}

/// Extracts unbiased floor-normal gravity priors from flat 2D floor segments in a
/// multi-floor trajectory (with tight-band patch fallback for strictly 1D corridors),
/// excluding steep staircase/ramp transitions (`|dz/ds| > 0.10`).
pub fn build_floor_gravity_priors(
    poses: &[LtMapOptPose],
    body_clouds: &[&[LtMapOptPoint]],
    weight: f64,
) -> Vec<LtMapOptGravityPrior> {
    let n = poses.len();
    if n < 2 || !weight.is_finite() || !(weight > 0.0) {
        return Vec::new();
    }

    // Mark staircase/ramp intervals (`|dz/ds| > 0.10` or step `|dz| > 0.10 m`), dilated by +/-3
    // frames so stair entries and mid-landings never contaminate flat-floor plane fits.
    let mut is_stair = vec![false; n];
    for i in 0..n {
        let lo = i.saturating_sub(3);
        let hi = (i + 3).min(n - 1);
        let ds = (poses[hi].x - poses[lo].x)
            .hypot(poses[hi].y - poses[lo].y)
            .max(0.25);
        let slope = (poses[hi].z - poses[lo].z).abs() / ds;
        let step_dz = if i + 1 < n {
            (poses[i + 1].z - poses[i].z).abs()
        } else {
            0.0
        };
        if slope > 0.075 || step_dz > 0.10 {
            let d_lo = i.saturating_sub(3);
            let d_hi = (i + 3).min(n - 1);
            for slot in &mut is_stair[d_lo..=d_hi] {
                *slot = true;
            }
        }
    }

    let max_tilt_cos = 8.0_f64.to_radians().cos();
    let mut priors = Vec::new();
    let mut i = 0usize;
    while i < n {
        if is_stair[i] {
            i += 1;
            continue;
        }
        let seg_start = i;
        while i < n && !is_stair[i] {
            i += 1;
        }
        let seg_end = i;
        let seg_len = seg_end - seg_start;
        if seg_len < 12 {
            continue;
        }

        // Check 2D XY spread of this flat-floor segment so only true 2D floors (not 1D ramps)
        // derive their gravity normal directly from the unbiased multi-meter trajectory plane.
        let inv_m = 1.0 / (seg_len as f64);
        let (mut mx, mut my) = (0.0, 0.0);
        for p in &poses[seg_start..seg_end] {
            mx += p.x;
            my += p.y;
        }
        mx *= inv_m;
        my *= inv_m;
        let (mut cxx, mut cyy, mut cxy) = (0.0, 0.0, 0.0);
        for p in &poses[seg_start..seg_end] {
            let dx = p.x - mx;
            let dy = p.y - my;
            cxx += dx * dx;
            cyy += dy * dy;
            cxy += dx * dy;
        }
        cxx *= inv_m;
        cyy *= inv_m;
        cxy *= inv_m;
        let tr = cxx + cyy;
        let det = ((cxx - cyy) * (cxx - cyy) + 4.0 * cxy * cxy).max(0.0).sqrt();
        let lam_max = 0.5 * (tr + det);
        let lam_min = 0.5 * (tr - det);

        if lam_max >= 9.0 && lam_min >= 2.0 {
            // 2-pass least-squares plane `z = a*x + b*y + c` rejecting >0.30 m outlier poses
            // (e.g. initial standing/crouching offset) for a zero-bias world floor normal.
            let mut active: Vec<usize> = (seg_start..seg_end).collect();
            let mut coef = [0.0_f64; 3];
            let mut resid_std = f64::INFINITY;
            for _pass in 0..2 {
                if active.len() < 10 {
                    resid_std = f64::INFINITY;
                    break;
                }
                let mut ata = [[0.0_f64; 3]; 3];
                let mut atb = [0.0_f64; 3];
                for &idx in &active {
                    let row = [poses[idx].x - mx, poses[idx].y - my, 1.0];
                    let z = poses[idx].z;
                    for r in 0..3 {
                        atb[r] += row[r] * z;
                        for c in 0..3 {
                            ata[r][c] += row[r] * row[c];
                        }
                    }
                }
                let Some(sol) = solve_3x3(&ata, &atb) else {
                    resid_std = f64::INFINITY;
                    break;
                };
                coef = sol;
                let mut sum_sq = 0.0;
                for &idx in &active {
                    let r = poses[idx].z
                        - (coef[0] * (poses[idx].x - mx) + coef[1] * (poses[idx].y - my) + coef[2]);
                    sum_sq += r * r;
                }
                resid_std = (sum_sq / (active.len() as f64)).sqrt();
                let filtered: Vec<usize> = active
                    .iter()
                    .copied()
                    .filter(|&idx| {
                        let r = poses[idx].z
                            - (coef[0] * (poses[idx].x - mx)
                                + coef[1] * (poses[idx].y - my)
                                + coef[2]);
                        r.abs() < 0.25
                    })
                    .collect();
                if filtered.len() >= 10 {
                    active = filtered;
                }
            }

            let n_norm = (coef[0] * coef[0] + coef[1] * coef[1] + 1.0).sqrt();
            let nw = [-coef[0] / n_norm, -coef[1] / n_norm, 1.0 / n_norm];
            if resid_std < 0.18 && nw[2] >= max_tilt_cos {
                for idx in seg_start..seg_end {
                    let rot = rot_from_pose(poses[idx]);
                    // Transform unbiased world floor normal into keyframe `idx`'s body frame: `R^T * nw`.
                    let body_up = [
                        rot[0][0] * nw[0] + rot[1][0] * nw[1] + rot[2][0] * nw[2],
                        rot[0][1] * nw[0] + rot[1][1] * nw[1] + rot[2][1] * nw[2],
                        rot[0][2] * nw[0] + rot[1][2] * nw[1] + rot[2][2] * nw[2],
                    ];
                    priors.push(LtMapOptGravityPrior {
                        node_index: idx,
                        body_gravity: body_up,
                        weight,
                    });
                }
                continue;
            }
        }

        // Fallback for strictly 1D corridor segments: only apply when end-to-end slope stays
        // below 0.06 (~3.4 deg) so real 5 deg ADA ramps are never flattened, and use a tight
        // floor-only height band to reject wall baseboards.
        let end_xy = (poses[seg_end - 1].x - poses[seg_start].x)
            .hypot(poses[seg_end - 1].y - poses[seg_start].y)
            .max(1.0);
        let end_slope = (poses[seg_end - 1].z - poses[seg_start].z).abs() / end_xy;
        if body_clouds.len() >= seg_end && end_slope <= 0.06 {
            for idx in seg_start..seg_end {
                let rot = rot_from_pose(poses[idx]);
                let mut floor_pts: Vec<[f64; 3]> = Vec::new();
                for p in body_clouds[idx] {
                    if !p.is_finite() {
                        continue;
                    }
                    let pb = [p.x as f64, p.y as f64, p.z as f64];
                    let pw = mat3_vec(&rot, pb);
                    if pw[0].hypot(pw[1]) < 4.0 && (-0.58..=-0.26).contains(&pw[2]) {
                        floor_pts.push(pb);
                    }
                }
                if floor_pts.len() < 60 {
                    continue;
                }
                let inv_f = 1.0 / (floor_pts.len() as f64);
                let mut mean = [0.0_f64; 3];
                for p in &floor_pts {
                    mean[0] += p[0];
                    mean[1] += p[1];
                    mean[2] += p[2];
                }
                mean = [mean[0] * inv_f, mean[1] * inv_f, mean[2] * inv_f];
                let mut cov = [[0.0_f64; 3]; 3];
                for p in &floor_pts {
                    let d = [p[0] - mean[0], p[1] - mean[1], p[2] - mean[2]];
                    for r in 0..3 {
                        for c in r..3 {
                            cov[r][c] += d[r] * d[c];
                        }
                    }
                }
                for r in 0..3 {
                    for c in r..3 {
                        cov[r][c] *= inv_f;
                        cov[c][r] = cov[r][c];
                    }
                }
                if let Some((evals, evecs)) = sym_eigen::<3>(&cov) {
                    let e0 = evals[0].max(0.0);
                    let e1 = evals[1].max(1e-9);
                    let mut nb = [evecs[0][0], evecs[1][0], evecs[2][0]];
                    if mat3_vec(&rot, nb)[2] < 0.0 {
                        nb = [-nb[0], -nb[1], -nb[2]];
                    }
                    let nw = mat3_vec(&rot, nb);
                    if e0.sqrt() < 0.020 && (e0 / e1) < 0.004 && nw[2] >= max_tilt_cos {
                        priors.push(LtMapOptGravityPrior {
                            node_index: idx,
                            body_gravity: nb,
                            weight,
                        });
                    }
                }
            }
        }
    }
    priors
}

fn solve_3x3(a: &[[f64; 3]; 3], b: &[f64; 3]) -> Option<[f64; 3]> {
    let mut m = [
        [a[0][0], a[0][1], a[0][2], b[0]],
        [a[1][0], a[1][1], a[1][2], b[1]],
        [a[2][0], a[2][1], a[2][2], b[2]],
    ];
    for col in 0..3 {
        let mut piv = col;
        for r in (col + 1)..3 {
            if m[r][col].abs() > m[piv][col].abs() {
                piv = r;
            }
        }
        if !m[piv][col].is_finite() || m[piv][col].abs() < 1e-12 {
            return None;
        }
        if piv != col {
            m.swap(col, piv);
        }
        let diag = m[col][col];
        for r in (col + 1)..3 {
            let f = m[r][col] / diag;
            for c in col..4 {
                m[r][c] -= f * m[col][c];
            }
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        let mut s = m[r][3];
        for c in (r + 1)..3 {
            s -= m[r][c] * x[c];
        }
        let v = s / m[r][r];
        if !v.is_finite() {
            return None;
        }
        x[r] = v;
    }
    Some(x)
}

/// Shortest-arc roll/pitch rotation mapping unit vector `from_up` onto `[0, 0, 1]`.
fn level_rotation_to_z(from_up: [f64; 3]) -> [[f64; 3]; 3] {
    let n = (from_up[0] * from_up[0] + from_up[1] * from_up[1] + from_up[2] * from_up[2]).sqrt();
    if !n.is_finite() || n <= 1e-9 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let u = [from_up[0] / n, from_up[1] / n, from_up[2] / n];
    // axis = u x e_z = [u_y, -u_x, 0], sin(theta) = ||axis||, cos(theta) = u_z
    let ax = u[1];
    let ay = -u[0];
    let s = ax.hypot(ay);
    if s <= 1e-12 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let theta = s.atan2(u[2].clamp(-1.0, 1.0));
    crate::se3::so3_exp([ax / s * theta, ay / s * theta, 0.0])
}

/// Levels tilted multi-floor trajectories using 6-DoF soft-gravity PGO (`solve_6dof_gravity_pgo`),
/// allowing staircase transitions to absorb accumulated pitch drift while preserving flat-floor
/// rigidity and any supplied loop constraints.
pub fn level_poses_with_floor_priors(
    poses: &[LtMapOptPose],
    extra_loop_edges: &[LtMapOptEdge],
    gravity_priors: &[LtMapOptGravityPrior],
    max_iterations: usize,
) -> (Vec<LtMapOptPose>, LtMapOptPgoReport) {
    let n = poses.len();
    if n < 2 || gravity_priors.is_empty() {
        let mut rep = LtMapOptPgoReport::default();
        rep.status = LT_MAP_OPT_PGO_OK;
        rep.converged = 1;
        return (poses.to_vec(), rep);
    }

    // Pre-level the entire pose graph rigidly around pose 0's position using the anchor floor's
    // gravity prior (preserving all relative edges and body-frame gravity priors identically) so
    // an initially tilted pose 0 does not fight floor leveling through the fixed gauge anchor.
    let mut leveled_init = poses.to_vec();
    if let Some(anchor_pr) = gravity_priors
        .iter()
        .filter(|pr| pr.node_index <= 5)
        .min_by_key(|pr| pr.node_index)
    {
        let r_anc = rot_from_pose(poses[anchor_pr.node_index]);
        let world_up = mat3_vec(&r_anc, anchor_pr.body_gravity);
        let r_lvl = level_rotation_to_z(world_up);
        let p0 = [poses[0].x, poses[0].y, poses[0].z];
        for p in &mut leveled_init {
            let dp = [p.x - p0[0], p.y - p0[1], p.z - p0[2]];
            let t_new = crate::se3::add3(p0, mat3_vec(&r_lvl, dp));
            let r_new = crate::se3::mat3_mul(&r_lvl, &rot_from_pose(*p));
            *p = crate::se3::pose_from_rt(&r_new, t_new);
        }
    }

    let mut edges = Vec::with_capacity((n - 1) + extra_loop_edges.len());
    for i in 0..(n - 1) {
        let rel = between_poses(leveled_init[i], leveled_init[i + 1]);
        let ds = ((leveled_init[i + 1].x - leveled_init[i].x)
            .hypot(leveled_init[i + 1].y - leveled_init[i].y))
        .max(0.10);
        let slope = (leveled_init[i + 1].z - leveled_init[i].z).abs() / ds;
        // High-slope stair transitions carry ~25x higher roll/pitch drift uncertainty than
        // flat corridors, so relaxing stair roll/pitch stiffness concentrates unbending inside
        // the stairwell hinge while keeping each floor slab rigid.
        let is_stair = slope > 0.10 || (leveled_init[i + 1].z - leveled_init[i].z).abs() > 0.08;
        let rp_info = if is_stair {
            1.0 / (0.08_f64.powi(2))
        } else {
            1.0 / (0.003_f64.powi(2))
        };
        let yaw_info = 1.0 / (0.004_f64.powi(2));
        let trans_info = 1.0 / (0.02_f64.powi(2));
        let mut info = [0.0_f64; 21];
        info[0] = rp_info;
        info[6] = rp_info;
        info[11] = yaw_info;
        info[15] = trans_info;
        info[18] = trans_info;
        info[20] = trans_info;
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
    edges.extend_from_slice(extra_loop_edges);

    let cfg = LtMapOptPgoConfig {
        max_iterations: max_iterations.max(20),
        relative_error_tol: 1e-9,
        absolute_error_tol: 1e-9,
        lambda_initial: 1e-4,
        lambda_factor: 10.0,
        ..LtMapOptPgoConfig::default()
    };
    solve_6dof_gravity_pgo(&leveled_init, &edges, gravity_priors, &cfg)
}

#[derive(Clone, Copy, Debug)]
pub struct FloorLevelSummary {
    pub before_max_tilt_deg: f64,
    pub after_max_tilt_deg: f64,
    pub priors: usize,
    pub revisits: usize,
    pub iterations: usize,
}

/// Returns the maximum plane tilt (degrees) among detected 2D flat-floor segments
/// (`lam_max >= 9 m^2`, `lam_min >= 2 m^2`, `resid_std < 0.18 m`), or `0.0` if none.
pub fn detect_max_2d_floor_tilt_deg(poses: &[LtMapOptPose]) -> f64 {
    let priors = build_floor_gravity_priors(poses, &[], 1.0);
    let mut max_tilt = 0.0_f64;
    for pr in &priors {
        let nw = mat3_vec(&rot_from_pose(poses[pr.node_index]), pr.body_gravity);
        let tilt = nw[2].clamp(-1.0, 1.0).acos().to_degrees();
        if tilt.is_finite() && tilt > max_tilt {
            max_tilt = tilt;
        }
    }
    max_tilt
}

fn build_same_floor_revisit_edges(poses: &[LtMapOptPose]) -> Vec<LtMapOptEdge> {
    let mut revisit_edges = Vec::new();
    let mut info = [0.0_f64; 21];
    let rot_info = 1.0 / (0.008_f64.powi(2));
    let trans_info = 1.0 / (0.03_f64.powi(2));
    info[0] = rot_info;
    info[6] = rot_info;
    info[11] = rot_info;
    info[15] = trans_info;
    info[18] = trans_info;
    info[20] = trans_info;
    let n = poses.len();
    for i in (0..n).step_by(4) {
        let mut best_j = None;
        let mut best_xy = 1.2_f64;
        for j in (i + 25)..n {
            if !((poses[i].z - poses[j].z).abs() < 0.35) {
                continue;
            }
            let xy_dist = (poses[i].x - poses[j].x).hypot(poses[i].y - poses[j].y);
            if xy_dist < best_xy {
                best_xy = xy_dist;
                best_j = Some(j);
            }
        }
        if let Some(j) = best_j {
            revisit_edges.push(LtMapOptEdge {
                from_index: i,
                to_index: j,
                pose_from_to: between_poses(poses[i], poses[j]),
                information_upper: info,
                robust_kernel: LT_MAP_OPT_KERNEL_HUBER,
                _pad: 0,
                robust_delta: 2.0,
            });
        }
    }
    revisit_edges
}

fn level_keyframes_in_memory_if_tilted(
    keyframes: &[Keyframe],
    min_tilt_deg: f64,
) -> Option<(Vec<Keyframe>, FloorLevelSummary)> {
    if keyframes.len() < 24 {
        return None;
    }
    let poses: Vec<LtMapOptPose> = keyframes.iter().map(|k| k.pose).collect();
    let before_max_tilt_deg = detect_max_2d_floor_tilt_deg(&poses);
    if !before_max_tilt_deg.is_finite()
        || before_max_tilt_deg < min_tilt_deg
        || before_max_tilt_deg > 8.0
    {
        return None;
    }
    let priors = build_floor_gravity_priors(&poses, &[], 1.0 / (0.025_f64.powi(2)));
    if priors.is_empty() {
        return None;
    }
    let revisits = build_same_floor_revisit_edges(&poses);
    let (solved, report) = level_poses_with_floor_priors(&poses, &revisits, &priors, 80);
    if report.status != LT_MAP_OPT_PGO_OK || solved.len() != keyframes.len() {
        return None;
    }
    let after_max_tilt_deg = detect_max_2d_floor_tilt_deg(&solved);
    if !(after_max_tilt_deg < before_max_tilt_deg * 0.5 && after_max_tilt_deg < 0.6) {
        return None;
    }
    let leveled_kfs: Vec<Keyframe> = keyframes
        .iter()
        .zip(solved.into_iter())
        .map(|(kf, pose)| Keyframe {
            patch_name: kf.patch_name.clone(),
            pose,
        })
        .collect();
    Some((
        leveled_kfs,
        FloorLevelSummary {
            before_max_tilt_deg,
            after_max_tilt_deg,
            priors: priors.len(),
            revisits: revisits.len(),
            iterations: report.iterations,
        },
    ))
}

/// Levels tilted indoor keyframes in memory via 6-DoF floor-normal PGO when a 2D floor
/// segment exceeds `min_tilt_deg` (up to 8 deg). Returns `None` if already level or <24 frames.
pub fn level_keyframes_if_tilted(
    keyframes: &[Keyframe],
    min_tilt_deg: f64,
) -> Option<(Vec<Keyframe>, FloorLevelSummary)> {
    level_keyframes_in_memory_if_tilted(keyframes, min_tilt_deg)
}

/// Automatically levels a disposable map work directory in place when a 2D floor segment
/// exceeds `min_tilt_deg` (and stays below 8 deg) and every keyframe patch is present,
/// following with 2-level HBA so leveled walls and floors tighten before the single map write.
/// Returns `Ok(None)` without modifying files if already level or lacking complete patches.
pub fn level_map_bundle_in_place_if_tilted(
    map_dir: &Path,
    min_tilt_deg: f64,
) -> Result<Option<FloorLevelSummary>, String> {
    level_map_bundle_in_place_if_tilted_with_cancel(map_dir, min_tilt_deg, None)
}

/// Same as `level_map_bundle_in_place_if_tilted`, honoring a cooperative cancellation flag.
pub fn level_map_bundle_in_place_if_tilted_with_cancel(
    map_dir: &Path,
    min_tilt_deg: f64,
    cancel: Option<&AtomicBool>,
) -> Result<Option<FloorLevelSummary>, String> {
    // Never flatten real outdoor RTK/georeferenced slopes.
    if map_dir.join(GNSS_PRIORS_FILENAME).is_file() || map_dir.join(GEOREF_FILENAME).is_file() {
        return Ok(None);
    }
    let poses_path = map_dir.join("poses.txt");
    let patches_dir = map_dir.join("patches");
    if !poses_path.is_file() || !patches_dir.is_dir() {
        return Ok(None);
    }
    let keyframes = read_poses(&poses_path)?;
    if keyframes.len() < 24 {
        return Ok(None);
    }
    if keyframes
        .iter()
        .any(|kf| !is_valid_patch_basename(&kf.patch_name) || !patches_dir.join(&kf.patch_name).is_file())
    {
        return Ok(None);
    }
    let Some((mut leveled_kfs, summary)) =
        level_keyframes_in_memory_if_tilted(&keyframes, min_tilt_deg)
    else {
        return Ok(None);
    };
    let mut hba_cfg = HbaConfig::default();
    hba_cfg.ba.gravity_prior_sigma_rad = hba_cfg.ba.gravity_prior_sigma_rad.min(0.008);
    if let Ok((ba_kfs, ba_rep)) = run_hba_streaming(
        &leveled_kfs,
        |i| read_point_cloud(&patches_dir.join(&leveled_kfs[i].patch_name)),
        &hba_cfg,
        cancel,
    ) {
        if hba_passes_safety_gate(&leveled_kfs, &ba_kfs, &[], &ba_rep).is_ok() {
            leveled_kfs = ba_kfs;
        }
    }
    let tmp_pcd = map_dir.join("map.pcd.level_tmp");
    let tmp_poses = map_dir.join("poses.txt.level_tmp");
    let write_res = write_poses(&tmp_poses, &leveled_kfs)
        .and_then(|()| write_transformed_map_pcd(&tmp_pcd, &patches_dir, &leveled_kfs));
    if let Err(err) = write_res {
        let _ = fs::remove_file(&tmp_poses);
        let _ = fs::remove_file(&tmp_pcd);
        return Err(err);
    }
    fs::rename(&tmp_poses, &poses_path)
        .map_err(|e| format!("failed to replace leveled poses.txt: {e}"))?;
    fs::rename(&tmp_pcd, map_dir.join("map.pcd"))
        .map_err(|e| format!("failed to replace leveled map.pcd: {e}"))?;
    Ok(Some(summary))
}

/// Offline-levels an existing saved map bundle (`poses.txt` + `patches/*.pcd`) into
/// `out_map_dir` (`poses.txt` + `map.pcd`) using 6-DoF floor-normal gravity priors
/// while keeping same-floor revisited corridor loops rigidly locked together.
pub fn level_map_bundle(
    src_map_dir: &Path,
    out_map_dir: &Path,
    prior_weight: f64,
) -> Result<(usize, usize, LtMapOptPgoReport), String> {
    let poses_path = src_map_dir.join("poses.txt");
    let patches_dir = src_map_dir.join("patches");
    let keyframes = read_poses(&poses_path)?;
    if keyframes.len() < 2 {
        return Err("level_map_bundle requires at least two keyframes".to_string());
    }
    let poses: Vec<LtMapOptPose> = keyframes.iter().map(|k| k.pose).collect();

    let loaded: Vec<Result<Vec<LtMapOptPoint>, String>> = parallel_map(keyframes.len(), |i| {
        let p = patches_dir.join(&keyframes[i].patch_name);
        read_point_cloud(&p)
    });
    let mut clouds = Vec::with_capacity(keyframes.len());
    for res in loaded {
        clouds.push(res?);
    }
    let slices: Vec<&[LtMapOptPoint]> = clouds.iter().map(|c| c.as_slice()).collect();
    let priors = build_floor_gravity_priors(&poses, &slices, prior_weight);
    if priors.is_empty() {
        return Err("no flat-floor keyframes found for gravity leveling".to_string());
    }

    let revisit_edges = build_same_floor_revisit_edges(&poses);
    let (solved, report) = level_poses_with_floor_priors(&poses, &revisit_edges, &priors, 80);
    if report.status != LT_MAP_OPT_PGO_OK || solved.len() != keyframes.len() {
        return Err(format!(
            "6-DoF floor leveling failed (status={}, iters={})",
            report.status, report.iterations
        ));
    }

    let leveled_kfs: Vec<Keyframe> = keyframes
        .into_iter()
        .zip(solved.into_iter())
        .map(|(kf, pose)| Keyframe {
            patch_name: kf.patch_name,
            pose,
        })
        .collect();
    fs::create_dir_all(out_map_dir)
        .map_err(|e| format!("failed to create output directory: {e}"))?;
    write_poses(&out_map_dir.join("poses.txt"), &leveled_kfs)?;
    write_transformed_map_pcd(&out_map_dir.join("map.pcd"), &patches_dir, &leveled_kfs)?;
    Ok((priors.len(), revisit_edges.len(), report))
}

#[cfg(test)]
mod tests {
    use std::time::{SystemTime, UNIX_EPOCH};

    use super::*;
    use crate::cloud_io::write_pcd_binary;
    use crate::map::files;

    fn room_patch(body_x: f64, phase: f32) -> Vec<LtMapOptPoint> {
        let mut pts = Vec::with_capacity(25 * 25 * 3);
        for a in -12..=12 {
            for b in -12..=12 {
                let u = (a as f32) * 0.20;
                let v = (b as f32) * 0.20;
                let noise = 0.006 * (0.7 * u + 0.3 * v + phase).sin();
                let bx = body_x as f32;
                pts.push(LtMapOptPoint { x: u - bx, y: v, z: noise, intensity: 1.0 });
                pts.push(LtMapOptPoint { x: u - bx, y: -2.2 + noise, z: v, intensity: 1.0 });
                pts.push(LtMapOptPoint { x: 2.4 + noise - bx, y: u, z: v, intensity: 1.0 });
            }
        }
        pts
    }

    fn flat_outdoor_patch() -> Vec<LtMapOptPoint> {
        let mut pts = Vec::with_capacity(121);
        for a in -5..=5 {
            for b in -5..=5 {
                pts.push(LtMapOptPoint {
                    x: (a as f32) * 0.4,
                    y: (b as f32) * 0.4,
                    z: 0.0,
                    intensity: 1.0,
                });
            }
        }
        pts
    }

    // Degenerate 6-frame outdoor stretch (>4-frame ICP bridge horizon) must fall back to
    // poses.raw.txt LIO odometry edges instead of aborting global offline PGO.
    #[test]
    fn lio_fallback_bridges_outdoor() {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = std::env::temp_dir().join(format!(
            "lingtu-pipe-lio-fallback-{}-{nonce}",
            std::process::id()
        ));
        let map_dir = dir.join("map");
        let out_dir = dir.join("out");
        fs::create_dir_all(map_dir.join("patches")).unwrap();

        let mut positions = Vec::new();
        for x in 0..=12 {
            positions.push(x as f64);
        }
        for x in (0..=11).rev() {
            positions.push(x as f64);
        }
        let mut poses_txt = String::new();
        for (idx, &pos) in positions.iter().enumerate() {
            let name = format!("{idx}.pcd");
            let est_x = pos + 0.005 * (idx as f64);
            poses_txt.push_str(&format!("{name} {est_x} 0 0 1 0 0 0\n"));
            // Frames 7..=12 form a 6 m flat outdoor stretch where all ICP & 4-frame bridges fail.
            let cloud = if (7..=12).contains(&idx) {
                flat_outdoor_patch()
            } else {
                room_patch(pos, (idx as f32) * 0.37)
            };
            write_pcd_binary(&map_dir.join("patches").join(&name), &cloud).unwrap();
        }
        fs::write(map_dir.join("poses.txt"), &poses_txt).unwrap();
        fs::write(map_dir.join("poses.raw.txt"), &poses_txt).unwrap();
        write_pcd_binary(&map_dir.join("map.pcd"), &room_patch(0.0, 0.0)).unwrap();
        fs::write(
            map_dir.join("patch_bundle.manifest"),
            format!(
                "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\n\
                 last_sequence {}\npatch_count {}\n",
                positions.len() - 1,
                positions.len()
            ),
        )
        .unwrap();

        let artifacts = files(&map_dir, Some(&out_dir));
        let assembly = assemble_pose_graph_constraints(&artifacts, &LtMapOptLoopOptions::default());
        assert!(
            assembly.ready,
            "expected LIO fallback to keep graph connected, got {}: {}",
            assembly.code,
            assembly.message
        );
        assert!(assembly.loop_count >= 1);
        assert!(assembly.sequential_count >= positions.len() - 1);

        let solved = pgo(&artifacts, assembly.constraints);
        assert!(
            solved.ok && solved.changed && solved.code == "optimized",
            "expected offline PGO to succeed across outdoor fallback: {} {}",
            solved.code,
            solved.message
        );

        // Regression for map_1226_1656LX: omitting poses.raw.txt must still bridge the
        // degenerate stretch using poses.txt instead of failing sequential_chain_incomplete.
        fs::remove_file(map_dir.join("poses.raw.txt")).unwrap();
        let out_dir2 = dir.join("out_no_raw");
        let artifacts2 = files(&map_dir, Some(&out_dir2));
        let assembly2 = assemble_pose_graph_constraints(&artifacts2, &LtMapOptLoopOptions::default());
        assert!(
            assembly2.ready,
            "expected poses.txt fallback when poses.raw.txt is absent, got {}: {}",
            assembly2.code,
            assembly2.message
        );
        // Verified offline loop edges must carry Cauchy redescending kernels while sequential
        // edges remain L2.
        assert!(
            assembly2
                .constraints
                .iter()
                .any(|e| e.robust_kernel == LT_MAP_OPT_KERNEL_CAUCHY && e.robust_delta > 0.0),
            "expected Cauchy robust kernel on offline loop edges"
        );

        // Regression: frame 0->1 ICP failure must bridge via LIO fallback instead of aborting
        // with sequential_chain_incomplete.
        write_pcd_binary(&map_dir.join("patches").join("0.pcd"), &flat_outdoor_patch()).unwrap();
        let out_dir3 = dir.join("out_frame0");
        let artifacts3 = files(&map_dir, Some(&out_dir3));
        let assembly3 = assemble_pose_graph_constraints(&artifacts3, &LtMapOptLoopOptions::default());
        assert!(
            assembly3.ready,
            "expected frame 0->1 LIO fallback to keep graph connected, got {}: {}",
            assembly3.code,
            assembly3.message
        );
        let _ = fs::remove_dir_all(&dir);
    }

    // Auto-leveling must leave flat maps, missing-patch bundles, and path-traversal entries
    // untouched (Ok(None)), and clean up temp files on corrupt patch read errors.
    #[test]
    fn stress_auto_level_faults_and_flat_noop() {
        use crate::se3::{compose_pose, pose_with_rpy};

        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = std::env::temp_dir().join(format!(
            "lingtu-pipe-level-faults-{}-{nonce}",
            std::process::id()
        ));
        let patches = dir.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let make_loop = |tilt_deg: f64| -> Vec<LtMapOptPose> {
            let mut poses = Vec::new();
            let mut cur = LtMapOptPose::identity();
            let dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
            for &(dx, dy) in &dirs {
                for _ in 0..8 {
                    cur = compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
                    poses.push(cur);
                }
            }
            for _ in 0..8 {
                let rel = pose_with_rpy(
                    LtMapOptPose { x: 0.5, y: 0.0, z: -0.4, ..Default::default() },
                    0.0,
                    (tilt_deg / 8.0).to_radians(),
                    0.0,
                );
                cur = compose_pose(cur, rel);
                poses.push(cur);
            }
            for &(dx, dy) in &dirs {
                for _ in 0..8 {
                    cur = compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
                    poses.push(cur);
                }
            }
            poses
        };
        let write_bundle = |poses: &[LtMapOptPose]| -> String {
            let mut txt = String::new();
            for (i, p) in poses.iter().enumerate() {
                let name = format!("p_{i:04}.pcd");
                write_pcd_binary(&patches.join(&name), &flat_outdoor_patch()).unwrap();
                txt.push_str(&format!(
                    "{name} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}\n",
                    p.x, p.y, p.z, p.qw, p.qx, p.qy, p.qz
                ));
            }
            fs::write(dir.join("poses.txt"), &txt).unwrap();
            write_pcd_binary(&dir.join("map.pcd"), &flat_outdoor_patch()).unwrap();
            txt
        };

        // 1. Flat map (0.2 deg < 1.2 deg): Ok(None), poses.txt byte-identical.
        let flat_txt = write_bundle(&make_loop(0.2));
        assert!(level_map_bundle_in_place_if_tilted(&dir, 1.2).unwrap().is_none());
        assert_eq!(fs::read_to_string(dir.join("poses.txt")).unwrap(), flat_txt);

        // 2. Tilted map (3.0 deg) with a missing patch: Ok(None), untouched.
        let tilted_txt = write_bundle(&make_loop(3.0));
        fs::remove_file(patches.join("p_0005.pcd")).unwrap();
        assert!(level_map_bundle_in_place_if_tilted(&dir, 1.2).unwrap().is_none());
        assert_eq!(fs::read_to_string(dir.join("poses.txt")).unwrap(), tilted_txt);

        // 3. Tilted map with a corrupt patch file: Err, zero orphan *.level_tmp files left behind.
        fs::write(patches.join("p_0005.pcd"), b"CORRUPT_NOT_A_PCD").unwrap();
        let err = level_map_bundle_in_place_if_tilted(&dir, 1.2);
        assert!(err.is_err(), "corrupt patch must return Err");
        assert!(!dir.join("poses.txt.level_tmp").exists(), "orphan poses tmp left behind");
        assert!(!dir.join("map.pcd.level_tmp").exists(), "orphan map.pcd tmp left behind");
        assert_eq!(fs::read_to_string(dir.join("poses.txt")).unwrap(), tilted_txt);

        let _ = fs::remove_dir_all(&dir);
    }

    // Step-1 PGO must return its in-memory FloorLevelSummary so SaveMap metadata records
    // `floor_leveling.performed == true` without needing a redundant Step-1b pass.
    // HBA gate must accept bounded local polish while rejecting hall yaw swings and Z bows.
    #[test]
    fn hba_gate_blocks_hall_yaw_swing() {
        let n = 60usize;
        let pgo_kfs: Vec<Keyframe> = (0..n)
            .map(|i| Keyframe {
                patch_name: format!("p_{i:04}.pcd"),
                pose: LtMapOptPose {
                    x: i as f64,
                    y: 0.0,
                    z: 0.0,
                    ..Default::default()
                },
            })
            .collect();
        let g_pgo = MapGeoRef {
            origin_lat_deg: 48.8,
            origin_lon_deg: 9.3,
            origin_alt_m: 300.0,
            t_enu_to_map_m: [0.0, 0.0, 0.0],
            yaw_enu_to_map_rad: 0.0,
            locked: true,
            ..Default::default()
        };
        let gnss: Vec<GnssKeyframePrior> = (0..10)
            .map(|i| GnssKeyframePrior {
                node_index: i,
                enu_xyz: [i as f64, 0.0, 0.0],
                pos_info: [400.0, 400.0, 100.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: 4,
            })
            .collect();

        // Bounded local polish (0.03 deg yaw, 0.06 m far-end XY, 0.04 m Z) passes.
        let mut polish_kfs = pgo_kfs.clone();
        for (i, kf) in polish_kfs.iter_mut().enumerate() {
            if i >= 10 {
                let frac = (i - 10) as f64 / 50.0;
                kf.pose.y += 0.06 * frac;
                kf.pose.z += 0.04 * frac;
            }
        }
        let mut g_polish = g_pgo.clone();
        g_polish.yaw_enu_to_map_rad = 0.03_f64.to_radians();
        assert!(hba_preserves_gnss_and_vertical(
            &pgo_kfs,
            Some(&g_pgo),
            &polish_kfs,
            Some(&g_polish),
            &gnss
        ));

        // Cantilevered hall yaw swing (0.25 deg / 0.30 m lateral swing) is rejected.
        let mut swing_kfs = pgo_kfs.clone();
        for (i, kf) in swing_kfs.iter_mut().enumerate() {
            if i >= 10 {
                let frac = (i - 10) as f64 / 50.0;
                kf.pose.y -= 0.30 * frac;
            }
        }
        let mut g_swing = g_pgo.clone();
        g_swing.yaw_enu_to_map_rad = 0.25_f64.to_radians();
        assert!(!hba_preserves_gnss_and_vertical(
            &pgo_kfs,
            Some(&g_pgo),
            &swing_kfs,
            Some(&g_swing),
            &gnss
        ));

        // Vertical bow (0.18 m at far end) is rejected even with zero yaw change.
        let mut bow_kfs = pgo_kfs.clone();
        for (i, kf) in bow_kfs.iter_mut().enumerate() {
            if i >= 10 {
                let frac = (i - 10) as f64 / 50.0;
                kf.pose.z += 0.18 * frac;
            }
        }
        assert!(!hba_preserves_gnss_and_vertical(
            &pgo_kfs,
            Some(&g_pgo),
            &bow_kfs,
            Some(&g_pgo),
            &gnss
        ));
    }

    #[test]
    fn step1_pgo_reports_leveling() {
        use crate::se3::{compose_pose, pose_with_rpy};

        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = std::env::temp_dir().join(format!(
            "lingtu-pipe-step1-level-{}-{nonce}",
            std::process::id()
        ));
        let map_dir = dir.join("map");
        let out_dir = dir.join("out");
        let patches = map_dir.join("patches");
        fs::create_dir_all(&patches).unwrap();

        let mut poses = Vec::new();
        let mut cur = LtMapOptPose::identity();
        let dirs = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
        for &(dx, dy) in &dirs {
            for _ in 0..8 {
                cur = compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
                poses.push(cur);
            }
        }
        for _ in 0..8 {
            let rel = pose_with_rpy(
                LtMapOptPose { x: 0.5, y: 0.0, z: -0.4, ..Default::default() },
                0.0,
                (3.0_f64 / 8.0).to_radians(),
                0.0,
            );
            cur = compose_pose(cur, rel);
            poses.push(cur);
        }
        for &(dx, dy) in &dirs {
            for _ in 0..8 {
                cur = compose_pose(cur, LtMapOptPose { x: dx, y: dy, z: 0.0, ..Default::default() });
                poses.push(cur);
            }
        }

        let mut poses_txt = String::new();
        for (i, p) in poses.iter().enumerate() {
            let name = format!("p_{i:04}.pcd");
            write_pcd_binary(&patches.join(&name), &flat_outdoor_patch()).unwrap();
            poses_txt.push_str(&format!(
                "{name} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}\n",
                p.x, p.y, p.z, p.qw, p.qx, p.qy, p.qz
            ));
        }
        fs::write(map_dir.join("poses.txt"), &poses_txt).unwrap();
        write_pcd_binary(&map_dir.join("map.pcd"), &flat_outdoor_patch()).unwrap();
        fs::write(
            map_dir.join("patch_bundle.manifest"),
            format!(
                "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\n\
                 last_sequence {}\npatch_count {}\n",
                poses.len() - 1,
                poses.len()
            ),
        )
        .unwrap();

        let mut info = [0.0_f64; 21];
        for idx in [0usize, 6, 11, 15, 18, 20] {
            info[idx] = 100.0;
        }
        let edges: Vec<LtMapOptEdge> = (0..(poses.len() - 1))
            .map(|i| LtMapOptEdge {
                from_index: i,
                to_index: i + 1,
                pose_from_to: between_poses(poses[i], poses[i + 1]),
                information_upper: info,
                ..Default::default()
            })
            .collect();

        let artifacts = files(&map_dir, Some(&out_dir));
        let (res, summary) = pgo_with_floor_leveling_report(&artifacts, edges, true);
        assert!(res.ok && res.changed, "PGO failed: {} {}", res.code, res.message);
        let sum = summary.expect("expected Step-1 FloorLevelSummary");
        assert!(sum.before_max_tilt_deg > 2.5, "before={}", sum.before_max_tilt_deg);
        assert!(sum.after_max_tilt_deg < 0.5, "after={}", sum.after_max_tilt_deg);

        let _ = fs::remove_dir_all(&dir);
    }
}
