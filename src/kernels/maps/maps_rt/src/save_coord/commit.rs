use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::UNIX_EPOCH;

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_map_core_rs::dufo::{clean_static_map, CleanStaticOptions};
use lingtu_map_core_rs::grids::{
    compute_esdf_2d, encode_esdf_npz, encode_occupancy_npz, encode_pgm_p5,
    encode_traversability_npz, fuse_traversability_2d, occupancy_to_cost_2d, LtMapGridMeta,
    LtMapTraversabilityParams,
};
use lingtu_map_core_rs::pcd::{
    load_pcd_file, load_pcd_sampled_file, read_pcd_declared_point_count, validate_pcd_file,
    write_binary_xyz_pcd_file,
};
use lingtu_map_core_rs::spatial_chunks::{
    build_spatial_chunk_plan, clamp_chunk_size, DEFAULT_CHUNK_SIZE_M,
    DEFAULT_MIN_POINTS_FOR_CHUNKING,
};
use serde_json::json;

use crate::store::{
    atomic_commit_dir, copy_dir_recursive, copy_preserved_annotations, create_staging_dir,
    verify_staged_map_artifacts, write_text_atomic, MapLock, MapStore,
};

use super::pgo::{copy_saved_aux_artifacts, run_pgo_stage};
use super::{now_unix_ms, SaveCommitSummary, PREVIEW_MAX_POINTS};

/// Atomically commits a captured `map.pcd` using an isolated work copy (running `lingtu_map_opt_core`
/// PGO loop-closure optimization before pure-Rust DUFOMap dynamic cleanup when `patches/` + `poses.txt`
/// exist) and a crash-safe staged directory swap into `<root>/<map_id>`.
pub fn commit_captured_map(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
) -> Result<(i64, u64), String> {
    let summary =
        commit_captured_map_inner(store, map_id, capture_dir, src_pcd, frame_id, false, |_, _, _| {})?;
    Ok((summary.content_epoch, summary.point_count))
}

pub(super) fn commit_captured_map_inner<F>(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
    force_reoptimize: bool,
    on_phase: F,
) -> Result<SaveCommitSummary, String>
where
    F: FnMut(&str, f64, &str),
{
    commit_captured_map_with_cancel(
        store,
        map_id,
        capture_dir,
        src_pcd,
        frame_id,
        force_reoptimize,
        None,
        on_phase,
    )
}

pub(super) fn commit_captured_map_with_cancel<F>(
    store: &MapStore,
    map_id: &str,
    capture_dir: &Path,
    src_pcd: &Path,
    frame_id: &str,
    force_reoptimize: bool,
    cancel: Option<&AtomicBool>,
    mut on_phase: F,
) -> Result<SaveCommitSummary, String>
where
    F: FnMut(&str, f64, &str),
{
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::SeqCst));
    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("VALIDATE", 0.22, "validating captured point cloud");
    let id = MapStore::normalize_map_id(map_id)?;
    let frame = if frame_id.trim().is_empty() {
        "map"
    } else {
        frame_id.trim()
    };
    let Some(_lock) = MapLock::try_acquire(store.root_dir(), &id, "save-map-commit") else {
        return Err(format!("map write in progress: {id}"));
    };
    if store.read_active_map_id_strict()? == id {
        return Err(format!("active map conflict: {id}"));
    }
    validate_pcd_file(src_pcd).map_err(|e| format!("invalid captured map.pcd: {}", e.message))?;

    let target_dir = store.map_path(&id)?;

    // Work on an isolated copy inside store root so retries/reoptimize preserve the raw capture
    // and any failure/panic leaves zero stray directories behind.
    let work_guard = create_staging_dir(store.root_dir(), "save_work", &id)?;
    let source_work = work_guard.path().join("source");
    let optimized_work = work_guard.path().join("optimized");
    if capture_dir.is_dir() {
        copy_dir_recursive(capture_dir, &source_work)?;
    } else {
        fs::create_dir_all(&source_work)
            .map_err(|e| format!("failed to create work source dir: {e}"))?;
    }
    let work_pcd = source_work.join("map.pcd");
    let same_as_capture_pcd = fs::canonicalize(src_pcd)
        .ok()
        .zip(fs::canonicalize(capture_dir.join("map.pcd")).ok())
        .is_some_and(|(a, b)| a == b);
    if !same_as_capture_pcd || !work_pcd.is_file() {
        fs::copy(src_pcd, &work_pcd)
            .map_err(|e| format!("failed to copy captured map.pcd to work dir: {e}"))?;
    }

    if is_cancelled() {
        return Err("cancelled".into());
    }
    // 1. Auto/explicit PGO loop-closure optimization BEFORE DUFO dynamic pruning.
    on_phase("OPTIMIZE_SOURCE", 0.35, "optimizing pose graph");
    let pgo_outcome = run_pgo_stage(&source_work, &optimized_work, force_reoptimize)?;
    let processed_dir = pgo_outcome.source_dir.as_path();
    if is_cancelled() {
        return Err("cancelled".into());
    }

    // 2. DUFOMap dynamic-point pruning against PGO-corrected poses and patches.
    on_phase("PROCESS_SOURCE", 0.55, "cleaning dynamic points");
    let has_patch_bundle =
        processed_dir.join("patches").is_dir() && processed_dir.join("poses.txt").is_file();
    let mut dufo_applied = false;
    let mut dufo_success = true;
    let mut dufo_removed = 0u64;
    let mut under_floor_removed = 0u64;
    let mut under_floor_evaluated = false;
    let mut under_floor_skip_reason: Option<String> = None;
    let mut dufo_code = if has_patch_bundle {
        "skipped"
    } else {
        "no_patch_bundle"
    };
    if has_patch_bundle {
        let mut opts = CleanStaticOptions::default();
        opts.map_dir = processed_dir.to_path_buf();
        opts.apply_to_map = true;
        opts.overwrite = true;
        let clean_res = clean_static_map(&opts);
        if clean_res.stats.success != 0 && clean_res.stats.applied != 0 {
            dufo_applied = true;
            dufo_removed = clean_res.stats.removed_points;
            under_floor_removed = clean_res.under_floor.removed;
            under_floor_evaluated = clean_res.under_floor.evaluated;
            if !clean_res.under_floor.skip_reason.is_empty() {
                eprintln!(
                    "save_coord: under_floor skipped for map '{id}': {} (frames={}, floor_frames={})",
                    clean_res.under_floor.skip_reason,
                    clean_res.under_floor.frames,
                    clean_res.under_floor.floor_frames,
                );
                under_floor_skip_reason = Some(clean_res.under_floor.skip_reason);
            }
            dufo_code = "cleaned";
        } else if clean_res.stats.success == 0 {
            dufo_success = false;
            dufo_code = "dynamic_filter_failed";
            eprintln!(
                "save_coord: dynamic clean failed for map '{id}' ({}): {}",
                clean_res.reason_code, clean_res.message,
            );
        }
    }

    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("BUILD_ARTIFACTS", 0.72, "building navigation maps");
    let processed_pcd = processed_dir.join("map.pcd");
    let pts = load_pcd_file(&processed_pcd)
        .map_err(|e| format!("failed to read processed map.pcd: {}", e.message))?;
    let point_count = pts.len() as u64;
    if point_count == 0 {
        return Err("committed map.pcd has zero finite points".into());
    }

    // 3. Stage ALL artifacts into a sibling directory on the same filesystem.
    let staging = create_staging_dir(store.root_dir(), "save_staging", &id)?;
    let staging_dir = staging.path().to_path_buf();

    write_map_pcd_with_preview(&staging_dir, &pts)?;
    let _ = prewarm_spatial_chunks(&staging_dir.join("map.pcd"), &pts);
    on_phase("BUILD_ARTIFACTS", 0.82, "generating 2D navigation grids");
    let occ_ok = build_2d_artifacts(&staging_dir, &pts).is_ok();
    copy_saved_aux_artifacts(processed_dir, &source_work, &staging_dir, pgo_outcome.performed)?;
    copy_preserved_annotations(&target_dir, &staging_dir)?;

    let epoch = store.allocate_content_epoch()?;
    write_text_atomic(&staging_dir.join(".content_epoch"), &format!("{epoch}\n"))?;
    let mut artifacts = json!({
        "map_pcd": {
            "path": "map.pcd",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
            "point_count": point_count,
        }
    });
    if occ_ok {
        artifacts["occupancy_grid"] = json!({
            "path": "occupancy.npz",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
        });
        artifacts["esdf"] = json!({
            "path": "esdf.npz",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
        });
        artifacts["traversability"] = json!({
            "path": "traversability.npz",
            "frame_id": frame,
            "data_source": "mapd_rust",
            "source_profile": "save_map",
        });
    }
    let metadata = json!({
        "schema_version": "lingtu.saved_map_artifacts.v1",
        "map_name": id,
        "frame_id": frame,
        "data_source": "mapd_rust",
        "source_profile": "save_map",
        "created_at": now_unix_ms().to_string(),
        "point_count": point_count,
        "pgo": {
            "performed": pgo_outcome.performed,
            "code": pgo_outcome.code,
            "pose_count": pgo_outcome.pose_count,
            "sequential_count": pgo_outcome.sequential_count,
            "loop_count": pgo_outcome.loop_count,
        },
        "dynamic_clean": {
            "applied": dufo_applied,
            "removed_points": dufo_removed,
            "under_floor_removed_points": under_floor_removed,
            "under_floor_evaluated": under_floor_evaluated,
            "under_floor_skip_reason": under_floor_skip_reason.as_deref(),
        },
        "artifacts": artifacts,
    });
    write_text_atomic(&staging_dir.join("metadata.json"), &metadata.to_string())?;

    // 4. Verify required artifacts exist & are non-empty, then atomically swap into place.
    on_phase("VERIFY", 0.92, "verifying map artifacts");
    verify_staged_map_artifacts(&staging_dir)?;
    if is_cancelled() {
        return Err("cancelled".into());
    }
    on_phase("COMMIT", 0.96, "committing map");
    atomic_commit_dir(store.root_dir(), &id, staging, &target_dir, true)?;

    let source_report = json!({
        "optimization": {
            "performed": pgo_outcome.performed,
            "success": true,
            "code": pgo_outcome.code,
            "pose_count": pgo_outcome.pose_count,
            "loop_count": pgo_outcome.loop_count,
        },
        "dynamic_filter": {
            "performed": dufo_applied,
            "success": dufo_success,
            "code": dufo_code,
            "removed_points": dufo_removed,
            "under_floor_removed_points": under_floor_removed,
            "under_floor_evaluated": under_floor_evaluated,
            "under_floor_skip_reason": under_floor_skip_reason.as_deref(),
        },
    });
    Ok(SaveCommitSummary {
        content_epoch: epoch,
        point_count,
        source_report,
    })
}

/// Builds 2D occupancy (`occupancy.npz`, `map.pgm`, `map.yaml`), `esdf.npz`, and
/// `traversability.npz` from 3D points using `lingtu_map_core_rs::grids`.
pub fn build_2d_artifacts(
    map_dir: &Path,
    pts: &[lingtu_map_core_rs::common::LtMapPointXyz],
) -> Result<LtMapGridMeta, String> {
    if pts.is_empty() {
        return Err("cannot build 2D grids from empty point cloud".into());
    }
    let resolution = 0.1_f64;
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in pts {
        let (x, y) = (p.x as f64, p.y as f64);
        if x.is_finite() && y.is_finite() {
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
    }
    if !min_x.is_finite() {
        return Err("no finite XY points".into());
    }
    let pad = 0.5_f64;
    let origin_x = (min_x - pad).floor();
    let origin_y = (min_y - pad).floor();
    let cols = (((max_x + pad - origin_x) / resolution).ceil() as i32).clamp(1, 4096);
    let rows = (((max_y + pad - origin_y) / resolution).ceil() as i32).clamp(1, 4096);
    let n = (rows as usize) * (cols as usize);
    let mut grid = vec![-1i8; n];
    for p in pts {
        let col = (((p.x as f64) - origin_x) / resolution).floor() as i32;
        let row = (((p.y as f64) - origin_y) / resolution).floor() as i32;
        if col < 0 || col >= cols || row < 0 || row >= rows {
            continue;
        }
        let idx = (row as usize) * (cols as usize) + (col as usize);
        if p.z > 0.25 && p.z < 1.8 {
            grid[idx] = 100;
        } else if grid[idx] < 0 {
            grid[idx] = 0;
        }
    }
    let meta = LtMapGridMeta {
        rows,
        cols,
        resolution,
        origin_x,
        origin_y,
    };

    let occ_npz = encode_occupancy_npz(&grid, &meta).map_err(|e| e.message)?;
    fs::write(map_dir.join("occupancy.npz"), occ_npz).map_err(|e| e.to_string())?;
    let pgm = encode_pgm_p5(&grid, rows, cols).map_err(|e| e.message)?;
    fs::write(map_dir.join("map.pgm"), pgm).map_err(|e| e.to_string())?;
    let yaml = format!(
        "image: map.pgm\nresolution: {resolution}\norigin: [{origin_x}, {origin_y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    );
    write_text_atomic(&map_dir.join("map.yaml"), &yaml)?;

    let cost = occupancy_to_cost_2d(&grid);
    let (dist, gx, gy) = compute_esdf_2d(&cost, rows, cols, resolution, 50.0).map_err(|e| e.message)?;
    let esdf_npz = encode_esdf_npz(&dist, &gx, &gy, &meta).map_err(|e| e.message)?;
    fs::write(map_dir.join("esdf.npz"), esdf_npz).map_err(|e| e.to_string())?;

    let trav = fuse_traversability_2d(
        &cost,
        None,
        Some(&dist),
        None,
        &LtMapTraversabilityParams::default(),
    )
    .map_err(|e| e.message)?;
    let trav_npz = encode_traversability_npz(&trav, &meta).map_err(|e| e.message)?;
    fs::write(map_dir.join("traversability.npz"), trav_npz).map_err(|e| e.to_string())?;
    Ok(meta)
}

/// Writes `map.pcd` as binary XYZ and maintains `preview.pcd` (uniformly sampled to
/// `PREVIEW_MAX_POINTS` when larger, removed when <= threshold).
pub fn write_map_pcd_with_preview(
    map_dir: &Path,
    points: &[LtMapPointXyz],
) -> Result<(), String> {
    write_binary_xyz_pcd_file(&map_dir.join("map.pcd"), points)
        .map_err(|e| format!("failed to write binary map.pcd: {}", e.message))?;
    let preview_path = map_dir.join("preview.pcd");
    if points.len() <= PREVIEW_MAX_POINTS {
        let _ = fs::remove_file(&preview_path);
        return Ok(());
    }
    let total = points.len() as u64;
    let mut preview = Vec::with_capacity(PREVIEW_MAX_POINTS);
    for i in 0..PREVIEW_MAX_POINTS {
        let idx = ((i as u64 * total) / (PREVIEW_MAX_POINTS as u64)) as usize;
        preview.push(points[idx]);
    }
    write_binary_xyz_pcd_file(&preview_path, &preview)
        .map_err(|e| format!("failed to write preview.pcd: {}", e.message))
}

/// Ensures legacy or copied large maps have a downsampled `preview.pcd` beside
/// `map.pcd` so the Web UI never downloads tens of megabytes for initial display.
pub fn ensure_preview_pcd(map_dir: &Path) -> Result<bool, String> {
    let map_pcd = map_dir.join("map.pcd");
    if !map_pcd.is_file() {
        return Ok(false);
    }
    let preview_path = map_dir.join("preview.pcd");
    if let (Ok(map_meta), Ok(prev_meta)) = (fs::metadata(&map_pcd), fs::metadata(&preview_path)) {
        if prev_meta.len() > 0 {
            if let (Ok(map_m), Ok(prev_m)) = (map_meta.modified(), prev_meta.modified()) {
                if prev_m >= map_m {
                    return Ok(false);
                }
            }
        }
    }
    let count = read_pcd_declared_point_count(&map_pcd).unwrap_or(0) as usize;
    if count <= PREVIEW_MAX_POINTS {
        return Ok(false);
    }
    let sampled = load_pcd_sampled_file(&map_pcd, PREVIEW_MAX_POINTS as u64)
        .map_err(|e| format!("failed to sample map.pcd for preview: {}", e.message))?;
    if sampled.points.is_empty() {
        return Ok(false);
    }
    let tmp_path = map_dir.join("preview.pcd.tmp");
    write_binary_xyz_pcd_file(&tmp_path, &sampled.points)
        .map_err(|e| format!("failed to write preview.pcd.tmp: {}", e.message))?;
    fs::rename(&tmp_path, &preview_path)
        .map_err(|e| format!("failed to rename preview.pcd.tmp: {e}"))?;
    Ok(true)
}

pub(super) fn file_stamp(path: &Path) -> Result<(u64, i64), String> {
    let meta = fs::metadata(path).map_err(|e| format!("failed to stat {}: {e}", path.display()))?;
    let size = meta.len();
    let modified = meta
        .modified()
        .map_err(|e| format!("failed to read mtime {}: {e}", path.display()))?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(dur) => dur.as_nanos().min(i64::MAX as u128) as i64,
        Err(err) => -(err.duration().as_nanos().min(i64::MAX as u128) as i64),
    };
    Ok((size, mtime_ns))
}

pub(super) fn write_bytes_atomic(final_path: &Path, bytes: &[u8]) -> Result<(), String> {
    let mut tmp_os = final_path.as_os_str().to_os_string();
    tmp_os.push(".tmp");
    let tmp_path = PathBuf::from(tmp_os);
    {
        let mut file = File::create(&tmp_path)
            .map_err(|e| format!("failed to create {}: {e}", tmp_path.display()))?;
        file.write_all(bytes)
            .and_then(|_| file.flush())
            .map_err(|e| format!("failed to write {}: {e}", tmp_path.display()))?;
    }
    if fs::rename(&tmp_path, final_path).is_ok() {
        return Ok(());
    }
    #[cfg(windows)]
    {
        let _ = fs::remove_file(final_path);
        if fs::rename(&tmp_path, final_path).is_ok() {
            return Ok(());
        }
    }
    let _ = fs::remove_file(&tmp_path);
    Err(format!("failed to rename {} -> {}", tmp_path.display(), final_path.display()))
}

pub(super) fn default_chunk_options() -> (f32, usize) {
    let chunk_size_m = std::env::var("LINGTU_SLAM_CHUNK_SIZE_M")
        .ok()
        .and_then(|v| v.parse::<f32>().ok())
        .map(clamp_chunk_size)
        .unwrap_or(DEFAULT_CHUNK_SIZE_M);
    let min_points = std::env::var("LINGTU_SLAM_CHUNK_MIN_POINTS")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(DEFAULT_MIN_POINTS_FOR_CHUNKING);
    (chunk_size_m, min_points)
}

/// Pre-warms `.chunks/` (`LTCHNK01` v1) beside `pcd_path` using env/default chunking thresholds.
/// Removes any stale `.chunks/` directory when `points` falls below threshold.
pub fn prewarm_spatial_chunks(
    pcd_path: &Path,
    points: &[LtMapPointXyz],
) -> Result<bool, String> {
    let (chunk_size_m, min_points) = default_chunk_options();
    prewarm_spatial_chunks_with_options(pcd_path, points, chunk_size_m, min_points)
}

/// Pre-warms `.chunks/` (`LTCHNK01` v1) beside `pcd_path` with explicit chunking options.
pub fn prewarm_spatial_chunks_with_options(
    pcd_path: &Path,
    points: &[LtMapPointXyz],
    chunk_size_m: f32,
    min_points_for_chunking: usize,
) -> Result<bool, String> {
    let (pcd_size_bytes, pcd_mtime_ns) = file_stamp(pcd_path)?;
    let plan = build_spatial_chunk_plan(
        points,
        chunk_size_m,
        min_points_for_chunking,
        pcd_size_bytes,
        pcd_mtime_ns,
    );
    let chunks_dir = pcd_path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(".chunks");
    if !plan.should_write {
        let _ = fs::remove_dir_all(&chunks_dir);
        return Ok(false);
    }
    let _ = fs::remove_dir_all(&chunks_dir);
    fs::create_dir_all(&chunks_dir)
        .map_err(|e| format!("failed to create .chunks dir: {e}"))?;

    for tile in &plan.tiles {
        let tile_path = chunks_dir.join(format!("c_{}_{}.bin", tile.cx, tile.cy));
        if let Err(e) = write_bytes_atomic(&tile_path, &tile.payload_bytes) {
            let _ = fs::remove_dir_all(&chunks_dir);
            return Err(e);
        }
    }
    if let Err(e) = write_bytes_atomic(&chunks_dir.join("manifest.bin"), &plan.manifest_bytes) {
        let _ = fs::remove_dir_all(&chunks_dir);
        return Err(e);
    }
    Ok(true)
}
