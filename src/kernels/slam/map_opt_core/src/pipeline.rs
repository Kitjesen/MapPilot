//! High-level offline map-optimization pipelines:
//! - Pose-graph validation and fixed-gravity solve (`optimize_graph`, `optimize_map`, `pgo`)
//! - Chunked parallel constraint assembly (`assemble_pose_graph_constraints`)
//! - Saved-map loop verification & JSON audit report (`generate_loop_constraints_for_map`,
//!   `write_loop_constraints_report`)
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use std::collections::HashSet;
use std::ffi::OsString;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::assembly::{merge_pose_graph_constraints, select_sequential_bridges};
use crate::cloud_io::{
    is_valid_patch_basename, read_point_cloud, read_poses, sorted_point_cloud_files, write_poses,
    write_transformed_map_pcd, Keyframe,
};
use crate::loop_icp::{
    collect_needed_indices, collect_spatial_queries, reason_to_cstr_bytes, validate_keyframes,
    validate_loop_options, verify_loop_constraints_cached, verify_sequential_prepared,
    voxel_downsample, LtMapOptCandidateDiag, LtMapOptLoopOptions, PreparedCloud,
};
use crate::map::{
    check, json_escape, path_is_within, read_patch_bundle_manifest, MapArtifacts, MapResult,
};
use crate::pgo::{
    connected_pose_indices, solve_gravity_pgo, valid_information_upper, LtMapOptEdge,
    LtMapOptPgoConfig, LtMapOptPgoReport, LT_MAP_OPT_KERNEL_L2, LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT,
    LT_MAP_OPT_PGO_INVALID_GRAVITY_REF, LT_MAP_OPT_PGO_OK, LT_MAP_OPT_PGO_QUALITY_FAILED,
    LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY,
};
use crate::pose_math::is_valid_pose;
use crate::se3::{between_poses, pose_translation_distance, LtMapOptPoint, LtMapOptPose};

#[derive(Clone, Debug)]
pub struct OptimizeOptions {
    pub strategy: String,
    pub max_iterations: usize,
    pub geometric_constraints: Vec<LtMapOptEdge>,
    pub gravity_reference: Vec<Keyframe>,
    pub max_gravity_error_rad: f64,
}

impl Default for OptimizeOptions {
    fn default() -> Self {
        Self {
            strategy: "pgo".to_string(),
            max_iterations: 30,
            geometric_constraints: Vec::new(),
            gravity_reference: Vec::new(),
            max_gravity_error_rad: 0.03,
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

#[derive(Clone, Debug)]
pub struct LoopConstraintReport {
    pub schema_version: String,
    pub algorithm_version: String,
    pub threshold_version: String,
    pub frame_convention: String,
    pub information_convention: String,
    pub options: LtMapOptLoopOptions,
    pub pose_count: usize,
    pub patch_count: usize,
    pub candidate_count: usize,
    pub geometrically_verified_count: usize,
    pub accepted_constraint_count: usize,
    pub consensus_support_count: usize,
    pub rejected_count: usize,
    pub elapsed_ms: f64,
    pub candidates: Vec<LtMapOptCandidateDiag>,
}

impl Default for LoopConstraintReport {
    fn default() -> Self {
        Self {
            schema_version: "lingtu.loop_constraints.v4".to_string(),
            algorithm_version: "lingtu.loop_verify.3".to_string(),
            threshold_version: "lingtu.loop_thresholds.v3".to_string(),
            frame_convention: "patch=body_local,pose=T_map_body,constraint=T_from_to".to_string(),
            information_convention: "body_right_tangent=[omega,upsilon];\
                information_upper=row_major_6x6;forward_signed_point_to_plane_only"
                .to_string(),
            options: LtMapOptLoopOptions::default(),
            pose_count: 0,
            patch_count: 0,
            candidate_count: 0,
            geometrically_verified_count: 0,
            accepted_constraint_count: 0,
            consensus_support_count: 0,
            rejected_count: 0,
            elapsed_ms: 0.0,
            candidates: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct LoopConstraintResult {
    pub ok: bool,
    pub code: String,
    pub message: String,
    pub constraints: Vec<LtMapOptEdge>,
    pub report: LoopConstraintReport,
}

pub fn reason_code_str(code: u32) -> &'static str {
    let bytes = reason_to_cstr_bytes(code);
    let end = bytes.len().saturating_sub(1);
    std::str::from_utf8(&bytes[..end]).unwrap_or("")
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
    let hw = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .clamp(1, 8)
        .min(count);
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

// ============================================================================
// Graph & Map Optimization (`graph.cpp` / `pgo.cpp`)
// ============================================================================

/// Validates poses, constraints, connectivity, and gravity reference, then solves
/// the fixed-gravity 4-DoF LM pose graph.
pub fn optimize_graph(keyframes: &[Keyframe], options: &OptimizeOptions) -> GraphSolution {
    let mut result = GraphSolution::default();
    if keyframes.is_empty() || options.max_iterations == 0 {
        result.code = "invalid_graph_input".to_string();
        result.message = "graph requires poses and a positive iteration bound".to_string();
        return result;
    }
    if options.geometric_constraints.is_empty() {
        result.code = "no_independent_constraints".to_string();
        result.message = "pose estimates alone do not define graph measurements".to_string();
        return result;
    }
    for kf in keyframes {
        if !is_valid_pose(kf.pose) {
            result.code = "invalid_graph_pose".to_string();
            result.message = "graph poses must be finite with unit quaternions".to_string();
            return result;
        }
    }
    let mut edge_pairs = Vec::with_capacity(options.geometric_constraints.len());
    for c in &options.geometric_constraints {
        if !is_valid_pose(c.pose_from_to) {
            result.code = "geometric_constraint_invalid".to_string();
            result.message = "constraint transform must be finite with a unit quaternion".to_string();
            return result;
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
            return result;
        }
        edge_pairs.push((c.from_index, c.to_index));
    }
    match connected_pose_indices(keyframes.len(), &edge_pairs, 0) {
        Ok(indices) if indices.len() == keyframes.len() => {}
        _ => {
            result.code = "graph_disconnected".to_string();
            result.message =
                "measured edges do not connect every pose to the fixed first pose".to_string();
            return result;
        }
    }
    if !options.max_gravity_error_rad.is_finite() || options.max_gravity_error_rad <= 0.0 {
        result.code = "invalid_gravity_reference".to_string();
        return result;
    }
    if !options.gravity_reference.is_empty() {
        if options.gravity_reference.len() != keyframes.len() {
            result.code = "invalid_gravity_reference".to_string();
            return result;
        }
        for (kf, rf) in keyframes.iter().zip(options.gravity_reference.iter()) {
            if !is_valid_pose(rf.pose) || rf.patch_name != kf.patch_name {
                result.code = "invalid_gravity_reference".to_string();
                return result;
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
        .map(|c| LtMapOptEdge {
            robust_kernel: LT_MAP_OPT_KERNEL_L2,
            _pad: 0,
            robust_delta: 0.0,
            ..*c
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

    let (solved, report) = solve_gravity_pgo(&init_poses, &ref_poses, &edges, &cfg);
    result.report = report;
    match report.status {
        LT_MAP_OPT_PGO_OK => {}
        LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT => {
            result.code = "optimizer_gravity_inconsistent".to_string();
            result.message =
                "measured rotation conflicts with the original gravity observations".to_string();
            return result;
        }
        LT_MAP_OPT_PGO_QUALITY_FAILED => {
            result.code = "optimizer_quality_failed".to_string();
            result.message = "fixed-gravity solve did not meet the convergence gate".to_string();
            return result;
        }
        LT_MAP_OPT_PGO_INVALID_GRAVITY_REF => {
            result.code = "invalid_gravity_reference".to_string();
            result.message = "invalid gravity reference".to_string();
            return result;
        }
        other => {
            result.code = "optimizer_failed".to_string();
            result.message = format!("fixed-gravity PGO kernel returned status {other}");
            return result;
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
    result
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
        out.write_all(b"\n}\n")?;
        out.flush()
    })();
    res.map_err(|_| "failed to write optimization report".to_string())
}

/// Validates a saved map bundle, optimizes its pose graph, and atomically publishes
/// a self-contained optimized bundle to `map.output_dir`.
pub fn optimize_map(map: &MapArtifacts, options: &OptimizeOptions) -> MapResult {
    let mut result = check(map);
    if !result.ok {
        return result;
    }

    let mut staging: Option<PathBuf> = None;
    let outcome: Result<MapResult, String> = (|| {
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
            return Ok(result.clone());
        }

        let manifest = match read_patch_bundle_manifest(&map.patch_bundle_manifest) {
            Ok(m) => m,
            Err(reason) => {
                result.ok = false;
                result.code = reason.to_string();
                result.message = "PGO requires a valid patch_bundle.manifest".to_string();
                return Ok(result.clone());
            }
        };
        if !manifest.complete || manifest.dropped_count != 0 {
            result.ok = false;
            result.code = "patch_bundle_incomplete".to_string();
            result.message =
                "PGO refuses a patch bundle whose in-memory history was truncated".to_string();
            return Ok(result.clone());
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
            return Ok(result.clone());
        }

        let mut pose_patch_names = HashSet::with_capacity(keyframes.len());
        for kf in &keyframes {
            if !pose_patch_names.insert(kf.patch_name.clone()) {
                result.ok = false;
                result.code = "duplicate_patch_name".to_string();
                result.message = "poses.txt contains a duplicate patch name".to_string();
                return Ok(result.clone());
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
            return Ok(result.clone());
        }

        if path_is_within(&map.output_dir, &map.map_dir)? {
            result.ok = false;
            result.code = "output_inside_input".to_string();
            result.message =
                "optimization output must be outside the source map directory".to_string();
            return Ok(result.clone());
        }
        if map.output_dir.exists() {
            result.ok = false;
            result.code = "output_exists".to_string();
            result.message = "optimization output directory already exists".to_string();
            return Ok(result.clone());
        }

        let mut measured_options = options.clone();
        if measured_options.gravity_reference.is_empty() {
            let raw_poses = map.map_dir.join("poses.raw.txt");
            measured_options.gravity_reference = if raw_poses.is_file() {
                read_poses(&raw_poses)?
            } else {
                keyframes.clone()
            };
        }
        let solution = optimize_graph(&keyframes, &measured_options);
        if !solution.ok {
            result.ok = false;
            result.code = solution.code;
            result.message = solution.message;
            result.pose_count = keyframes.len();
            result.factor_count = options.geometric_constraints.len();
            result.iterations = solution.report.iterations;
            return Ok(result.clone());
        }
        keyframes = solution.keyframes;
        let report = solution.report;

        for kf in &keyframes {
            let patch_path = map.patches_dir.join(&kf.patch_name);
            if !patch_path.is_file() {
                result.ok = false;
                result.code = "patch_missing".to_string();
                result.message = format!("patch file missing: {}", patch_path.display());
                return Ok(result.clone());
            }
        }

        let staging_dir = append_suffix(&map.output_dir, ".tmp");
        if staging_dir.exists() {
            result.ok = false;
            result.code = "output_staging_exists".to_string();
            result.message = "optimization staging directory already exists".to_string();
            return Ok(result.clone());
        }
        staging = Some(staging_dir.clone());
        fs::create_dir_all(staging_dir.join("patches"))
            .map_err(|e| format!("failed to create staging directory: {e}"))?;

        write_transformed_map_pcd(&staging_dir.join("map.pcd"), &map.patches_dir, &keyframes)?;
        write_poses(&staging_dir.join("poses.txt"), &keyframes)?;
        for patch in &patches {
            let fname = patch
                .file_name()
                .ok_or_else(|| "invalid patch filename".to_string())?;
            fs::copy(patch, staging_dir.join("patches").join(fname))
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
        )?;
        fs::rename(&staging_dir, &map.output_dir)
            .map_err(|e| format!("failed to publish optimized bundle: {e}"))?;
        staging = None;
        Ok(result.clone())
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
            result
        }
    }
}

/// Runs save-time PGO with the standard 200-iteration budget (`pgo.cpp`).
pub fn pgo(map: &MapArtifacts, constraints: Vec<LtMapOptEdge>) -> MapResult {
    let options = OptimizeOptions {
        strategy: "pgo".to_string(),
        max_iterations: 200,
        geometric_constraints: constraints,
        ..OptimizeOptions::default()
    };
    optimize_map(map, &options)
}

// ============================================================================
// Automatic Pose-Graph Constraint Assembly (`assembly.cpp`)
// ============================================================================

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
    let mut load_errors: Vec<Option<String>> = vec![None; n];
    let mut prepared: Vec<Option<PreparedCloud>> = (0..n).map(|_| None).collect();

    let mut sequential_constraints: Vec<LtMapOptEdge> = Vec::with_capacity(n - 1);
    let mut sequential_pairs: Vec<(usize, usize)> = Vec::with_capacity(n - 1);
    const CHUNK_EDGES: usize = 128;

    let mut chunk_begin = 0usize;
    while chunk_begin + 1 < n {
        let chunk_end = (n - 1).min(chunk_begin + CHUNK_EDGES);
        let prep_begin = if chunk_begin == 0 { 0 } else { chunk_begin + 1 };
        let prep_end = chunk_end + 1;

        let loaded = parallel_map(prep_end - prep_begin, |offset| {
            let idx = prep_begin + offset;
            match read_point_cloud(&referenced_patches[idx]) {
                Ok(raw) => {
                    let sampled =
                        voxel_downsample(&raw, options.voxel_size_m, options.max_points_per_submap);
                    let prep = PreparedCloud::from_body_patch(&sampled, poses[idx], options);
                    Ok((sampled, prep))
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
            // fail, fall back to the raw LIO odometry edge instead of aborting global PGO.
            if !adjacent_ok {
                let connected_to_prev = connected_pose_indices(n, &sequential_pairs, to_index)
                    .map(|comp| comp.binary_search(&from_index).is_ok())
                    .unwrap_or(false);
                if !connected_to_prev {
                    if let Some(ref raw) = raw_poses {
                        let edge = make_lio_fallback_edge(from_index, to_index, raw);
                        sequential_pairs.push((edge.from_index, edge.to_index));
                        sequential_constraints.push(edge);
                    }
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

// ============================================================================
// Saved-Map Loop Verification & JSON Audit Report (`loop_constraints.cpp`)
// ============================================================================

/// Runs saved-map loop-closure verification, loading only spatially relevant patches.
pub fn generate_loop_constraints_for_map(
    map: &MapArtifacts,
    keyframes: &[Keyframe],
    options: &LtMapOptLoopOptions,
) -> LoopConstraintResult {
    let started = Instant::now();
    let mut result = LoopConstraintResult::default();
    result.report.options = *options;
    result.report.pose_count = keyframes.len();

    let poses: Vec<LtMapOptPose> = keyframes.iter().map(|k| k.pose).collect();
    if let Err(msg) = validate_loop_options(options) {
        result.code = "invalid_loop_options".to_string();
        result.message = msg.to_string();
        result.report.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
        return result;
    }
    if let Err(msg) = validate_keyframes(&poses) {
        result.code = "invalid_loop_keyframes".to_string();
        result.message = msg;
        result.report.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
        return result;
    }
    let map_check = check(map);
    if !map_check.ok {
        result.code = map_check.code;
        result.message = map_check.message;
        result.report.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
        return result;
    }
    if keyframes.is_empty() {
        result.code = "poses_empty".to_string();
        result.message = "no keyframes are available for loop verification".to_string();
        result.report.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
        return result;
    }

    let sorted_patches = sorted_point_cloud_files(&map.patches_dir);
    result.report.patch_count = sorted_patches.len();
    if sorted_patches.len() != keyframes.len() {
        result.code = "patch_pose_mismatch".to_string();
        result.message = "patch count must exactly match keyframe count".to_string();
        result.report.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
        return result;
    }

    let run = (|| -> Result<(), String> {
        let mut referenced_patches = Vec::with_capacity(keyframes.len());
        let mut referenced_names = HashSet::with_capacity(keyframes.len());
        for (index, kf) in keyframes.iter().enumerate() {
            if kf.patch_name.is_empty() {
                return Err(
                    "patch provenance requires a basename in every poses.txt row".to_string(),
                );
            }
            let path = map.patches_dir.join(&kf.patch_name);
            if !is_valid_patch_basename(&kf.patch_name) || !path.is_file() {
                return Err(format!(
                    "invalid or missing named patch for keyframe {index}"
                ));
            }
            if !referenced_names.insert(kf.patch_name.clone()) {
                return Err(format!("duplicate named patch in poses.txt: {}", kf.patch_name));
            }
            referenced_patches.push(path);
        }

        let queries = collect_spatial_queries(&poses, options);
        let (_, needed) = collect_needed_indices(&queries, poses.len(), options.submap_half_window);
        let loaded = parallel_map(needed.len(), |k| {
            let idx = needed[k];
            read_point_cloud(&referenced_patches[idx]).map(|raw| {
                (
                    idx,
                    voxel_downsample(&raw, options.voxel_size_m, options.max_points_per_submap),
                )
            })
        });
        let mut body_clouds: Vec<Vec<LtMapOptPoint>> = vec![Vec::new(); keyframes.len()];
        for item in loaded {
            let (idx, cloud) = item?;
            body_clouds[idx] = cloud;
        }
        let slices: Vec<&[LtMapOptPoint]> = body_clouds.iter().map(|c| c.as_slice()).collect();
        let batch = verify_loop_constraints_cached(&slices, &poses, options)?;

        result.constraints = batch.constraints;
        result.report.candidates = batch.diagnostics;
        result.report.candidate_count = batch.candidate_count;
        result.report.geometrically_verified_count = batch.geometrically_verified_count;
        result.report.accepted_constraint_count = batch.accepted_constraint_count;
        result.report.consensus_support_count = batch.consensus_support_count;
        result.report.rejected_count = batch.rejected_count;
        result.ok = true;
        if result.constraints.is_empty() {
            result.code = "no_verified_loops".to_string();
            result.message = "loop verification completed without an accepted loop".to_string();
        } else {
            result.code = "verified_loops".to_string();
            result.message =
                "loop verification produced graph-ready independent constraints".to_string();
        }
        Ok(())
    })();

    if let Err(err) = run {
        result.ok = false;
        result.code = "loop_verification_failed".to_string();
        result.message = err;
    }
    result.report.elapsed_ms = started.elapsed().as_secs_f64() * 1000.0;
    result
}

fn write_pose_json<W: Write>(out: &mut W, p: LtMapOptPose) -> std::io::Result<()> {
    out.write_all(b"{\"x\":")?;
    write_json_number(out, p.x)?;
    out.write_all(b",\"y\":")?;
    write_json_number(out, p.y)?;
    out.write_all(b",\"z\":")?;
    write_json_number(out, p.z)?;
    out.write_all(b",\"qw\":")?;
    write_json_number(out, p.qw)?;
    out.write_all(b",\"qx\":")?;
    write_json_number(out, p.qx)?;
    out.write_all(b",\"qy\":")?;
    write_json_number(out, p.qy)?;
    out.write_all(b",\"qz\":")?;
    write_json_number(out, p.qz)?;
    out.write_all(b"}")
}

fn write_loop_options_json<W: Write>(out: &mut W, o: &LtMapOptLoopOptions) -> std::io::Result<()> {
    write!(
        out,
        "{{\"min_index_separation\":{},\"min_path_separation_m\":",
        o.min_index_separation
    )?;
    write_json_number(out, o.min_path_separation_m)?;
    out.write_all(b",\"candidate_xy_radius_m\":")?;
    write_json_number(out, o.candidate_xy_radius_m)?;
    out.write_all(b",\"candidate_max_abs_z_m\":")?;
    write_json_number(out, o.candidate_max_abs_z_m)?;
    write!(
        out,
        ",\"submap_half_window\":{},\"voxel_size_m\":",
        o.submap_half_window
    )?;
    write_json_number(out, o.voxel_size_m)?;
    write!(
        out,
        ",\"max_points_per_submap\":{},\"angular_bins\":{},\"radial_bins\":{},\"height_bins\":{},\"descriptor_max_radius_m\":",
        o.max_points_per_submap, o.angular_bins, o.radial_bins, o.height_bins
    )?;
    write_json_number(out, o.descriptor_max_radius_m)?;
    out.write_all(b",\"descriptor_min_z_m\":")?;
    write_json_number(out, o.descriptor_min_z_m)?;
    out.write_all(b",\"descriptor_max_z_m\":")?;
    write_json_number(out, o.descriptor_max_z_m)?;
    out.write_all(b",\"descriptor_min_similarity\":")?;
    write_json_number(out, o.descriptor_min_similarity)?;
    out.write_all(b",\"descriptor_min_margin\":")?;
    write_json_number(out, o.descriptor_min_margin)?;
    out.write_all(b",\"descriptor_min_yaw_margin\":")?;
    write_json_number(out, o.descriptor_min_yaw_margin)?;
    write!(
        out,
        ",\"yaw_hypotheses\":{},\"max_spatial_candidates_per_anchor\":{},\"max_candidates_per_anchor\":{},\"max_total_candidates\":{},\"max_correspondence_distance_m\":",
        o.yaw_hypotheses,
        o.max_spatial_candidates_per_anchor,
        o.max_candidates_per_anchor,
        o.max_total_candidates
    )?;
    write_json_number(out, o.max_correspondence_distance_m)?;
    write!(
        out,
        ",\"max_icp_iterations\":{},\"trim_fraction\":",
        o.max_icp_iterations
    )?;
    write_json_number(out, o.trim_fraction)?;
    write!(out, ",\"min_inliers\":{},\"min_inlier_ratio\":", o.min_inliers)?;
    write_json_number(out, o.min_inlier_ratio)?;
    out.write_all(b",\"max_rmse_m\":")?;
    write_json_number(out, o.max_rmse_m)?;
    out.write_all(b",\"max_p95_m\":")?;
    write_json_number(out, o.max_p95_m)?;
    out.write_all(b",\"min_xy_span_m\":")?;
    write_json_number(out, o.min_xy_span_m)?;
    out.write_all(b",\"min_z_span_m\":")?;
    write_json_number(out, o.min_z_span_m)?;
    out.write_all(b",\"normal_radius_m\":")?;
    write_json_number(out, o.normal_radius_m)?;
    write!(
        out,
        ",\"normal_min_neighbors\":{},\"normal_max_small_to_middle_ratio\":",
        o.normal_min_neighbors
    )?;
    write_json_number(out, o.normal_max_small_to_middle_ratio)?;
    out.write_all(b",\"normal_min_middle_to_large_ratio\":")?;
    write_json_number(out, o.normal_min_middle_to_large_ratio)?;
    out.write_all(b",\"normal_min_middle_variance_m2\":")?;
    write_json_number(out, o.normal_min_middle_variance_m2)?;
    write!(
        out,
        ",\"min_planar_inliers\":{},\"min_planar_inlier_ratio\":",
        o.min_planar_inliers
    )?;
    write_json_number(out, o.min_planar_inlier_ratio)?;
    out.write_all(b",\"min_point_to_plane_eigenvalue\":")?;
    write_json_number(out, o.min_point_to_plane_eigenvalue)?;
    out.write_all(b",\"max_point_to_plane_condition\":")?;
    write_json_number(out, o.max_point_to_plane_condition)?;
    out.write_all(b",\"max_correction_xy_m\":")?;
    write_json_number(out, o.max_correction_xy_m)?;
    out.write_all(b",\"max_correction_z_m\":")?;
    write_json_number(out, o.max_correction_z_m)?;
    out.write_all(b",\"max_correction_yaw_rad\":")?;
    write_json_number(out, o.max_correction_yaw_rad)?;
    out.write_all(b",\"max_inverse_translation_m\":")?;
    write_json_number(out, o.max_inverse_translation_m)?;
    out.write_all(b",\"max_inverse_yaw_rad\":")?;
    write_json_number(out, o.max_inverse_yaw_rad)?;
    write!(
        out,
        ",\"require_consensus\":{},\"min_consistent_matches\":{},\"consensus_anchor_tolerance\":{},\"consensus_step_tolerance\":{},\"consensus_translation_m\":",
        if o.require_consensus != 0 { "true" } else { "false" },
        o.min_consistent_matches,
        o.consensus_anchor_tolerance,
        o.consensus_step_tolerance
    )?;
    write_json_number(out, o.consensus_translation_m)?;
    out.write_all(b",\"consensus_yaw_rad\":")?;
    write_json_number(out, o.consensus_yaw_rad)?;
    out.write_all(b"}")
}

/// Atomically writes a loop-verification JSON audit report without overwriting existing files.
pub fn write_loop_constraints_report(
    path: &Path,
    result: &LoopConstraintResult,
) -> Result<(), String> {
    if path.as_os_str().is_empty() {
        return Err("loop report path is empty".to_string());
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create loop report directory: {e}"))?;
        }
    }
    if path.exists() {
        return Err(format!(
            "refusing to overwrite an existing loop report: {}",
            path.display()
        ));
    }
    let nonce = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let mut temp_path: Option<PathBuf> = None;
    for attempt in 0..100usize {
        let candidate = append_suffix(path, &format!(".tmp-{nonce}-{attempt}"));
        if !candidate.exists() {
            temp_path = Some(candidate);
            break;
        }
    }
    let temp = temp_path
        .ok_or_else(|| "failed to allocate a temporary loop report path".to_string())?;

    let write_res = (|| -> Result<(), String> {
        let file = File::create(&temp)
            .map_err(|_| format!("failed to open temporary loop report: {}", temp.display()))?;
        let mut out = BufWriter::new(file);
        let io_res: std::io::Result<()> = (|| {
            let rep = &result.report;
            writeln!(out, "{{")?;
            writeln!(
                out,
                "  \"schema_version\":\"{}\",",
                json_escape(&rep.schema_version)
            )?;
            writeln!(
                out,
                "  \"algorithm_version\":\"{}\",",
                json_escape(&rep.algorithm_version)
            )?;
            writeln!(
                out,
                "  \"threshold_version\":\"{}\",",
                json_escape(&rep.threshold_version)
            )?;
            writeln!(out, "  \"mode\":\"constraint_producer\",")?;
            writeln!(
                out,
                "  \"ok\":{},",
                if result.ok { "true" } else { "false" }
            )?;
            writeln!(out, "  \"code\":\"{}\",", json_escape(&result.code))?;
            writeln!(out, "  \"message\":\"{}\",", json_escape(&result.message))?;
            writeln!(
                out,
                "  \"frame_convention\":\"{}\",",
                json_escape(&rep.frame_convention)
            )?;
            writeln!(
                out,
                "  \"information_convention\":\"{}\",",
                json_escape(&rep.information_convention)
            )?;
            out.write_all(b"  \"options\":")?;
            write_loop_options_json(&mut out, &rep.options)?;
            writeln!(out, ",")?;
            writeln!(out, "  \"pose_count\":{},", rep.pose_count)?;
            writeln!(out, "  \"patch_count\":{},", rep.patch_count)?;
            writeln!(out, "  \"candidate_count\":{},", rep.candidate_count)?;
            writeln!(
                out,
                "  \"geometrically_verified_count\":{},",
                rep.geometrically_verified_count
            )?;
            writeln!(
                out,
                "  \"accepted_constraint_count\":{},",
                rep.accepted_constraint_count
            )?;
            writeln!(
                out,
                "  \"consensus_support_count\":{},",
                rep.consensus_support_count
            )?;
            writeln!(out, "  \"rejected_count\":{},", rep.rejected_count)?;
            out.write_all(b"  \"elapsed_ms\":")?;
            write_json_number(&mut out, rep.elapsed_ms)?;
            out.write_all(b",\n  \"constraints\":[")?;
            for (idx, c) in result.constraints.iter().enumerate() {
                if idx > 0 {
                    out.write_all(b",")?;
                }
                write!(
                    out,
                    "{{\"from_index\":{},\"to_index\":{},\"pose_from_to\":",
                    c.from_index, c.to_index
                )?;
                write_pose_json(&mut out, c.pose_from_to)?;
                out.write_all(b",\"information_upper\":[")?;
                for (axis, &val) in c.information_upper.iter().enumerate() {
                    if axis > 0 {
                        out.write_all(b",")?;
                    }
                    write_json_number(&mut out, val)?;
                }
                out.write_all(b"]}")?;
            }
            out.write_all(b"],\n  \"candidates\":[")?;
            for (idx, d) in rep.candidates.iter().enumerate() {
                if idx > 0 {
                    out.write_all(b",")?;
                }
                write!(
                    out,
                    "{{\"from_index\":{},\"to_index\":{},\"accepted\":{},\"reason\":\"{}\",\"descriptor_score\":",
                    d.from_index,
                    d.to_index,
                    if d.accepted != 0 { "true" } else { "false" },
                    json_escape(reason_code_str(d.reason_code))
                )?;
                write_json_number(&mut out, d.descriptor_score)?;
                out.write_all(b",\"descriptor_margin\":")?;
                write_json_number(&mut out, d.descriptor_margin)?;
                out.write_all(b",\"descriptor_yaw_margin\":")?;
                write_json_number(&mut out, d.descriptor_yaw_margin)?;
                out.write_all(b",\"yaw_hypothesis_rad\":")?;
                write_json_number(&mut out, d.yaw_hypothesis_rad)?;
                write!(
                    out,
                    ",\"source_points\":{},\"target_points\":{},\"inliers\":{},\"inlier_ratio\":",
                    d.source_points, d.target_points, d.inliers
                )?;
                write_json_number(&mut out, d.inlier_ratio)?;
                out.write_all(b",\"rmse_m\":")?;
                write_json_number(&mut out, d.rmse_m)?;
                out.write_all(b",\"p50_m\":")?;
                write_json_number(&mut out, d.p50_m)?;
                out.write_all(b",\"p95_m\":")?;
                write_json_number(&mut out, d.p95_m)?;
                write!(
                    out,
                    ",\"planar_inliers\":{},\"planar_inlier_ratio\":",
                    d.planar_inliers
                )?;
                write_json_number(&mut out, d.planar_inlier_ratio)?;
                out.write_all(b",\"point_to_plane_eigenvalues\":[")?;
                for (axis, &val) in d.point_to_plane_eigenvalues.iter().enumerate() {
                    if axis > 0 {
                        out.write_all(b",")?;
                    }
                    write_json_number(&mut out, val)?;
                }
                out.write_all(b"],\"point_to_plane_weak_mode\":[")?;
                for (axis, &val) in d.point_to_plane_weak_mode.iter().enumerate() {
                    if axis > 0 {
                        out.write_all(b",")?;
                    }
                    write_json_number(&mut out, val)?;
                }
                out.write_all(b"],\"point_to_plane_condition\":")?;
                write_json_number(&mut out, d.point_to_plane_condition)?;
                out.write_all(b",\"correction_xy_m\":")?;
                write_json_number(&mut out, d.correction_xy_m)?;
                out.write_all(b",\"correction_z_m\":")?;
                write_json_number(&mut out, d.correction_z_m)?;
                out.write_all(b",\"correction_yaw_rad\":")?;
                write_json_number(&mut out, d.correction_yaw_rad)?;
                out.write_all(b",\"inverse_translation_error_m\":")?;
                write_json_number(&mut out, d.inverse_translation_error_m)?;
                out.write_all(b",\"inverse_yaw_error_rad\":")?;
                write_json_number(&mut out, d.inverse_yaw_error_rad)?;
                write!(out, ",\"iterations\":{}}}", d.iterations)?;
            }
            out.write_all(b"]\n}\n")?;
            out.flush()
        })();
        io_res.map_err(|_| format!("failed while writing loop report: {}", path.display()))?;
        drop(out);
        fs::rename(&temp, path)
            .map_err(|e| format!("failed to publish loop report atomically: {e}"))
    })();

    if write_res.is_err() {
        let _ = fs::remove_file(&temp);
    }
    write_res
}

#[cfg(test)]
mod tests {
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
        let _ = fs::remove_dir_all(&dir);
    }
}
