//! End-to-end static-map cleaning pipeline: pose loading, keyframe selection, DUFO + under-floor pruning.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufRead, BufReader};
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Mutex;

use lingtu_map_io::common::{fast_map_with_capacity, FastHashMap, MapError, MapResult};
use crate::under_floor::{mark_under_floor_threads, UnderFloorStats};

use super::bitblock::{merge_block_maps, BitBlock};
use super::pcd_io::{partition_pcd, read_pcd_xyzi};
use super::types::*;
use super::{fill_remove_mask_from_grid, ScanScratch, ValidatedConfig};

// ============================================================================
// Poses, Sensor Origin, Transactional Save & Full Cleaning Pipeline
// ============================================================================

fn read_lingtu_poses(path: &Path) -> MapResult<(HashMap<String, LtMapDufoPose>, Vec<String>)> {
    let file = File::open(path)
        .map_err(|_| MapError::io(format!("failed to open poses.txt: {}", path.display())))?;
    let reader = BufReader::new(file);
    let mut poses = HashMap::new();
    let mut order = Vec::new();
    for line_res in reader.lines() {
        let line = line_res
            .map_err(|e| MapError::io(format!("failed to read poses.txt: {e}")))?;
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.len() < 8 {
            continue;
        }
        let parse_f64 = |s: &str| {
            s.parse::<f64>()
                .map_err(|_| MapError::format(format!("invalid numeric pose field: {s}")))
        };
        let pose = LtMapDufoPose {
            tx: parse_f64(parts[1])?,
            ty: parse_f64(parts[2])?,
            tz: parse_f64(parts[3])?,
            qw: parse_f64(parts[4])?,
            qx: parse_f64(parts[5])?,
            qy: parse_f64(parts[6])?,
            qz: parse_f64(parts[7])?,
        };
        let name = parts[0].to_string();
        if poses.contains_key(&name) {
            return Err(MapError::format(format!(
                "duplicate scan in poses.txt: {name}"
            )));
        }
        poses.insert(name.clone(), pose);
        order.push(name);
    }
    Ok((poses, order))
}

fn read_sensor_origin(path: &Path) -> MapResult<Option<[f32; 3]>> {
    let Ok(file) = File::open(path) else {
        return Ok(None);
    };
    let reader = BufReader::new(file);
    for line_res in reader.lines() {
        let line = line_res
            .map_err(|e| MapError::io(format!("failed to read scan_origin.txt: {e}")))?;
        let parts: Vec<&str> = line.split_whitespace().collect();
        if parts.is_empty() || parts[0] != "lidar_origin_in_patch" {
            continue;
        }
        if parts.len() != 4 {
            return Err(MapError::format(format!(
                "invalid lidar_origin_in_patch in {}",
                path.display()
            )));
        }
        let parse_f32 = |s: &str| {
            s.parse::<f32>().map_err(|_| {
                MapError::format(format!(
                    "invalid lidar_origin_in_patch in {}",
                    path.display()
                ))
            })
        };
        return Ok(Some([
            parse_f32(parts[1])?,
            parse_f32(parts[2])?,
            parse_f32(parts[3])?,
        ]));
    }
    Ok(None)
}

fn generic_path_string(path: &Path) -> String {
    if path.as_os_str().is_empty() {
        return String::new();
    }
    let s = path.to_string_lossy();
    if cfg!(windows) {
        s.replace('\\', "/")
    } else {
        s.into_owned()
    }
}

fn normalize_absolute_path(path: &Path) -> MapResult<PathBuf> {
    let abs = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir()
            .map_err(|e| MapError::io(format!("failed to resolve current directory: {e}")))?
            .join(path)
    };
    let mut out = PathBuf::new();
    for comp in abs.components() {
        match comp {
            Component::CurDir => {}
            Component::ParentDir => {
                if !out.pop() {
                    out.push(comp.as_os_str());
                }
            }
            other => out.push(other.as_os_str()),
        }
    }
    Ok(out)
}

fn same_file(left: &Path, right: &Path) -> bool {
    if left == right {
        return true;
    }
    if left.exists() && right.exists() {
        if let (Ok(cl), Ok(cr)) = (fs::canonicalize(left), fs::canonicalize(right)) {
            return cl == cr;
        }
    }
    false
}

pub fn write_cleaned_map(options: &SaveMapOptions, remove_mask: &[u8]) -> CleanStaticResult {
    if options.apply_to_map && remove_mask.iter().all(|&v| v == 1) {
        return CleanStaticResult::fail(
            "empty_clean_map",
            "refusing to replace map.pcd with an empty result; use --dry-run to inspect",
        );
    }

    if let Some(parent) = options.clean_pcd.parent() {
        if !parent.as_os_str().is_empty() {
            if let Err(e) = fs::create_dir_all(parent) {
                return CleanStaticResult::fail("exception", format!("failed to create directory: {e}"));
            }
        }
    }
    if let Some(parent) = options.removed_pcd.parent() {
        if !parent.as_os_str().is_empty() {
            if let Err(e) = fs::create_dir_all(parent) {
                return CleanStaticResult::fail("exception", format!("failed to create directory: {e}"));
            }
        }
    }

    if let Err(e) = partition_pcd(
        &options.map_pcd,
        &options.clean_pcd,
        &options.removed_pcd,
        remove_mask,
    ) {
        return CleanStaticResult::fail("exception", e.message);
    }

    if options.apply_to_map {
        // Hardlink first on the same filesystem so atomic rename of map.pcd
        // preserves the original inode without copying hundreds of megabytes.
        if !options.backup_pcd.exists() {
            if fs::hard_link(&options.map_pcd, &options.backup_pcd).is_err() {
                if let Err(e) = fs::copy(&options.map_pcd, &options.backup_pcd) {
                    return CleanStaticResult::fail(
                        "backup_failed",
                        format!(
                            "failed to backup map.pcd to {}: {e}",
                            options.backup_pcd.display()
                        ),
                    );
                }
            }
        }

        if options.overwrite && options.tmp_map_pcd.exists() {
            if let Err(e) = fs::remove_file(&options.tmp_map_pcd) {
                return CleanStaticResult::fail(
                    "tmp_remove_failed",
                    format!(
                        "failed to remove stale temp map: {}: {e}",
                        options.tmp_map_pcd.display()
                    ),
                );
            }
        }

        if let Err(e) = fs::copy(&options.clean_pcd, &options.tmp_map_pcd) {
            return CleanStaticResult::fail(
                "tmp_write_failed",
                format!(
                    "failed to stage cleaned map: {}: {e}",
                    options.tmp_map_pcd.display()
                ),
            );
        }

        let mut rename_err = fs::rename(&options.tmp_map_pcd, &options.map_pcd).err();
        if rename_err.is_some() && options.map_pcd.exists() {
            if fs::remove_file(&options.map_pcd).is_ok() {
                rename_err = fs::rename(&options.tmp_map_pcd, &options.map_pcd).err();
            }
        }
        if let Some(e) = rename_err {
            if !options.map_pcd.exists() {
                let _ = fs::copy(&options.backup_pcd, &options.map_pcd);
            }
            let _ = fs::remove_file(&options.tmp_map_pcd);
            return CleanStaticResult::fail(
                "replace_failed",
                format!(
                    "failed to replace map.pcd with cleaned map; backup is {}: {e}",
                    options.backup_pcd.display()
                ),
            );
        }
    }

    let mut res = CleanStaticResult {
        stats: LtMapDufoCleanStats {
            success: 1,
            applied: u8::from(options.apply_to_map),
            ..LtMapDufoCleanStats::default()
        },
        reason_code: "saved".to_string(),
        message: "cleaned map outputs written".to_string(),
        clean_pcd: generic_path_string(&options.clean_pcd),
        removed_pcd: generic_path_string(&options.removed_pcd),
        backup_pcd: if options.apply_to_map {
            generic_path_string(&options.backup_pcd)
        } else {
            String::new()
        },
        under_floor: UnderFloorStats::default(),
    };
    res.stats.dry_run = 0;
    res
}

struct ScanSpanMeta {
    len: usize,
    first_world: Option<[f32; 3]>,
    last_world: Option<[f32; 3]>,
}

pub(super) struct MatchedScan {
    pub(super) path: PathBuf,
    pub(super) name: String,
    pub(super) pose: LtMapDufoPose,
}

pub(super) fn select_keyframes(matched: Vec<MatchedScan>, keyframe_step_m: f64) -> Vec<MatchedScan> {
    if keyframe_step_m <= 0.0 || matched.len() <= 2 {
        return matched;
    }
    // Keep first/last scans and any scan moving >= step or rotating >= 14.3 deg.
    const COS_HALF_ROT_THRESH: f64 = 0.992197667229329; // cos(0.25 / 2)
    let step_sq = keyframe_step_m * keyframe_step_m;
    let quat_norm = |p: &LtMapDufoPose| -> [f64; 4] {
        let inv = 1.0 / (p.qw * p.qw + p.qx * p.qx + p.qy * p.qy + p.qz * p.qz).sqrt();
        [p.qw * inv, p.qx * inv, p.qy * inv, p.qz * inv]
    };

    let mut selected = Vec::with_capacity(matched.len());
    let mut iter = matched.into_iter();
    let first = iter.next().unwrap();
    let mut last_q = quat_norm(&first.pose);
    selected.push(first);

    let rest: Vec<MatchedScan> = iter.collect();
    let last_idx = rest.len() - 1;
    for (idx, scan) in rest.into_iter().enumerate() {
        if idx == last_idx {
            selected.push(scan);
            break;
        }
        let prev = &selected.last().unwrap().pose;
        let cur = &scan.pose;
        let dx = cur.tx - prev.tx;
        let dy = cur.ty - prev.ty;
        let dz = cur.tz - prev.tz;
        let cur_q = quat_norm(cur);
        let dot = (last_q[0] * cur_q[0]
            + last_q[1] * cur_q[1]
            + last_q[2] * cur_q[2]
            + last_q[3] * cur_q[3])
            .abs();
        if dx * dx + dy * dy + dz * dz >= step_sq || dot < COS_HALF_ROT_THRESH {
            last_q = cur_q;
            selected.push(scan);
        }
    }
    selected
}

#[inline(always)]
fn all_points_finite(points: &[LtMapDufoPointXyzi]) -> bool {
    points
        .iter()
        .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
}

pub fn clean_static_map(options: &CleanStaticOptions) -> CleanStaticResult {
    if options.map_dir.as_os_str().is_empty() {
        return CleanStaticResult::fail("missing_map_dir", "missing --map-dir");
    }
    if !options.voxel_size_m.is_finite() || options.voxel_size_m <= 0.0 {
        return CleanStaticResult::fail("bad_voxel_size", "voxel size must be positive");
    }
    if !options.max_range_m.is_finite()
        || (options.max_range_m <= 0.0 && options.max_range_m != -1.0)
    {
        return CleanStaticResult::fail("bad_max_range", "max range must be positive or -1");
    }
    if !options.keyframe_step_m.is_finite() || options.keyframe_step_m < 0.0 {
        return CleanStaticResult::fail(
            "bad_keyframe_step",
            "keyframe step must be non-negative",
        );
    }
    if options.dry_run && options.apply_to_map {
        return CleanStaticResult::fail(
            "conflicting_mode",
            "--dry-run cannot be combined with --apply",
        );
    }

    let map_dir = match normalize_absolute_path(&options.map_dir) {
        Ok(p) => p,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    let map_pcd = map_dir.join("map.pcd");
    let patches_dir = map_dir.join("patches");
    let poses_path = map_dir.join("poses.txt");
    let clean_raw = options
        .output_clean_pcd
        .clone()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| map_dir.join("map.clean.pcd"));
    let removed_raw = options
        .output_removed_pcd
        .clone()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| map_dir.join("map.removed.pcd"));
    let clean_path = match normalize_absolute_path(&clean_raw) {
        Ok(p) => p,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    let removed_path = match normalize_absolute_path(&removed_raw) {
        Ok(p) => p,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    let canonical_backup = map_dir.join("map.before_clean.pcd");
    let legacy_backup = map_dir.join("map.pcd.preclean");
    let backup_path = if canonical_backup.exists() || !legacy_backup.exists() {
        canonical_backup.clone()
    } else {
        legacy_backup.clone()
    };
    let tmp_map_path = map_dir.join("map.pcd.tmpclean");
    let scan_origin_path = map_dir.join("scan_origin.txt");

    if !map_pcd.is_file() {
        return CleanStaticResult::fail(
            "missing_map_pcd",
            format!("map.pcd not found: {}", map_pcd.display()),
        );
    }
    if !patches_dir.is_dir() {
        return CleanStaticResult::fail(
            "missing_patches",
            format!("patches directory not found: {}", patches_dir.display()),
        );
    }
    if !poses_path.is_file() {
        return CleanStaticResult::fail(
            "missing_poses",
            format!("poses.txt not found: {}", poses_path.display()),
        );
    }

    let sensor_origin = match options.sensor_origin {
        Some(origin) => origin,
        None => match read_sensor_origin(&scan_origin_path) {
            Ok(Some(origin)) => origin,
            Ok(None) => {
                return CleanStaticResult::fail(
                    "missing_sensor_origin",
                    "provide calibrated --sensor-origin X Y Z or scan_origin.txt",
                );
            }
            Err(e) => return CleanStaticResult::fail("exception", e.message),
        },
    };
    if !sensor_origin.iter().all(|v| v.is_finite()) {
        return CleanStaticResult::fail("bad_sensor_origin", "sensor origin must be finite");
    }

    if same_file(&clean_path, &removed_path) {
        return CleanStaticResult::fail("bad_output_path", "clean and removed outputs must differ");
    }
    for protected in [
        &map_pcd,
        &poses_path,
        &canonical_backup,
        &legacy_backup,
        &tmp_map_path,
        &scan_origin_path,
    ] {
        if same_file(&clean_path, protected) || same_file(&removed_path, protected) {
            return CleanStaticResult::fail(
                "bad_output_path",
                "outputs cannot overwrite source, poses, backup or staging files",
            );
        }
    }
    if !options.dry_run
        && !options.overwrite
        && (clean_path.exists()
            || removed_path.exists()
            || (options.apply_to_map && (backup_path.exists() || tmp_map_path.exists())))
    {
        return CleanStaticResult::fail("output_exists", "output exists; pass --overwrite");
    }

    let mut patches = Vec::new();
    let dir_entries = match fs::read_dir(&patches_dir) {
        Ok(it) => it,
        Err(e) => {
            return CleanStaticResult::fail(
                "exception",
                format!("failed to read patches directory: {e}"),
            );
        }
    };
    for entry_res in dir_entries {
        let entry = match entry_res {
            Ok(e) => e,
            Err(e) => return CleanStaticResult::fail("exception", e.to_string()),
        };
        let path = entry.path();
        if path.is_file() && path.extension().and_then(|s| s.to_str()) == Some("pcd") {
            patches.push(path);
        }
    }
    patches.sort();
    if patches.is_empty() {
        return CleanStaticResult::fail(
            "no_patches",
            format!("no patch PCD files found in {}", patches_dir.display()),
        );
    }
    for patch in &patches {
        if same_file(&clean_path, patch) || same_file(&removed_path, patch) {
            return CleanStaticResult::fail(
                "bad_output_path",
                "outputs cannot overwrite scan patches",
            );
        }
    }

    let (poses, patch_order) = match read_lingtu_poses(&poses_path) {
        Ok(v) => v,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    if poses.is_empty() {
        return CleanStaticResult::fail(
            "no_poses",
            format!("no usable LingTu poses found in {}", poses_path.display()),
        );
    }

    let mut order_map = HashMap::with_capacity(patch_order.len());
    for (idx, name) in patch_order.iter().enumerate() {
        order_map.entry(name.as_str()).or_insert(idx);
    }
    let fallback_rank = patch_order.len();
    patches.sort_by_key(|p| {
        p.file_name()
            .and_then(|s| s.to_str())
            .and_then(|name| order_map.get(name).copied())
            .unwrap_or(fallback_rank)
    });

    let source_map = match read_pcd_xyzi(&map_pcd) {
        Ok(pts) => pts,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };
    if source_map.is_empty() {
        return CleanStaticResult::fail("empty_source_map", "map.pcd contains no points");
    }
    if !all_points_finite(&source_map) {
        return CleanStaticResult::fail(
            "invalid_map_point",
            "map.pcd contains non-finite coordinates",
        );
    }

    let mut matched_scans = Vec::with_capacity(patches.len());
    for patch in &patches {
        let Some(patch_name) = patch.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(&pose) = poses.get(patch_name) else {
            continue;
        };
        let norm2 = pose.qw * pose.qw + pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz;
        if !pose.tx.is_finite()
            || !pose.ty.is_finite()
            || !pose.tz.is_finite()
            || !norm2.is_finite()
            || norm2 < 1e-12
        {
            return CleanStaticResult::fail(
                "invalid_scan_pose",
                format!("scan pose is not a finite rigid transform: {patch_name}"),
            );
        }
        matched_scans.push(MatchedScan {
            path: patch.clone(),
            name: patch_name.to_string(),
            pose,
        });
    }

    let matched_patches = matched_scans.len() as u64;
    let all_frames: Vec<(String, PathBuf, LtMapDufoPose)> = if options.remove_under_floor {
        matched_scans
            .iter()
            .map(|s| (s.name.clone(), s.path.clone(), s.pose))
            .collect()
    } else {
        Vec::new()
    };
    let selected_scans = select_keyframes(matched_scans, options.keyframe_step_m);

    let dufo_cfg = match ValidatedConfig::from_raw(&LtMapDufoConfig {
        resolution_m: options.voxel_size_m,
        max_range_m: options.max_range_m as f32,
        num_threads: options.num_threads as u32,
        ..LtMapDufoConfig::default()
    }) {
        Ok(c) => c,
        Err(e) => return CleanStaticResult::fail("exception", e.message),
    };

    // Each scan's `seen_free` contribution is independent and combined via bitwise OR,
    // enabling lock-free parallel scan reading + ray casting + erosion across threads.
    let shared_seen_free: Mutex<FastHashMap<u64, BitBlock>> =
        Mutex::new(fast_map_with_capacity(256));
    let shared_scan_meta: Mutex<HashMap<String, ScanSpanMeta>> =
        Mutex::new(HashMap::with_capacity(if options.remove_under_floor {
            selected_scans.len()
        } else {
            0
        }));
    let collect_meta = options.remove_under_floor;
    let has_scan_points = AtomicBool::new(false);
    let next_scan = AtomicUsize::new(0);
    let first_error: Mutex<Option<(usize, String, String)>> = Mutex::new(None);
    let failed_flag = AtomicBool::new(false);

    let worker_count = dufo_cfg.num_threads.min(selected_scans.len().max(1));

    std::thread::scope(|scope| {
        for _ in 0..worker_count {
            scope.spawn(|| {
                let mut scratch = ScanScratch::new();
                let mut local_seen = fast_map_with_capacity::<u64, BitBlock>(128);
                let mut local_meta = Vec::new();
                loop {
                    if failed_flag.load(Ordering::Relaxed) {
                        break;
                    }
                    let idx = next_scan.fetch_add(1, Ordering::Relaxed);
                    if idx >= selected_scans.len() {
                        break;
                    }
                    let scan = &selected_scans[idx];
                    let points = match read_pcd_xyzi(&scan.path) {
                        Ok(pts) => pts,
                        Err(e) => {
                            record_scan_error(&first_error, &failed_flag, idx, "exception", e.message);
                            break;
                        }
                    };
                    if !all_points_finite(&points) {
                        record_scan_error(
                            &first_error,
                            &failed_flag,
                            idx,
                            "invalid_scan_point",
                            format!("scan contains non-finite coordinates: {}", scan.name),
                        );
                        break;
                    }
                    if !points.is_empty() {
                        has_scan_points.store(true, Ordering::Relaxed);
                    }
                    if collect_meta {
                        let xf = PoseTransform::from_pose(&scan.pose);
                        let first_world = points.first().map(|p| xf.apply_xyz(p.x, p.y, p.z));
                        let last_world = points.last().map(|p| xf.apply_xyz(p.x, p.y, p.z));
                        local_meta.push((
                            scan.name.clone(),
                            ScanSpanMeta {
                                len: points.len(),
                                first_world,
                                last_world,
                            },
                        ));
                    }
                    if let Err(e) = scratch.integrate_single_scan(
                        &dufo_cfg,
                        &points,
                        &scan.pose,
                        sensor_origin,
                        &mut local_seen,
                    ) {
                        record_scan_error(&first_error, &failed_flag, idx, "exception", e.message);
                        break;
                    }
                    if local_seen.len() >= LOCAL_SEEN_FREE_FLUSH_BLOCKS {
                        let flushed =
                            std::mem::replace(&mut local_seen, fast_map_with_capacity(128));
                        let mut guard = shared_seen_free.lock().unwrap_or_else(|e| e.into_inner());
                        merge_block_maps(&mut guard, flushed);
                    }
                }
                if !local_seen.is_empty() {
                    let mut guard = shared_seen_free.lock().unwrap_or_else(|e| e.into_inner());
                    merge_block_maps(&mut guard, local_seen);
                }
                if !local_meta.is_empty() {
                    let mut guard = shared_scan_meta.lock().unwrap_or_else(|e| e.into_inner());
                    for (name, meta) in local_meta {
                        guard.insert(name, meta);
                    }
                }
            });
        }
    });

    if let Some((_, reason, message)) = first_error.into_inner().unwrap_or_else(|e| e.into_inner())
    {
        return CleanStaticResult::fail(reason, message);
    }

    if matched_patches == 0 || !has_scan_points.load(Ordering::Relaxed) {
        return CleanStaticResult::fail(
            "no_matched_patch_evidence",
            "no patch PCD files matched poses.txt",
        );
    }

    let seen_free = shared_seen_free
        .into_inner()
        .unwrap_or_else(|e| e.into_inner());
    let mut remove_mask = vec![0u8; source_map.len()];
    fill_remove_mask_from_grid(
        &seen_free,
        dufo_cfg.resolution_m,
        dufo_cfg.num_threads,
        &source_map,
        &mut remove_mask,
    );

    let mut under_floor = UnderFloorStats::default();
    if !options.remove_under_floor {
        under_floor.skip_reason = "disabled".into();
    } else {
        // Verify that `source_map` is the patches transformed and concatenated in
        // `poses.txt` order using the metadata already collected in the scan pass.
        let mut scan_meta = shared_scan_meta
            .into_inner()
            .unwrap_or_else(|e| e.into_inner());
        let mut frame_poses = Vec::with_capacity(all_frames.len());
        let mut frame_spans = Vec::with_capacity(all_frames.len());
        let mut offset = 0usize;
        let mut matched = true;
        let close = |q: &LtMapDufoPointXyzi, p: [f32; 3]| {
            (q.x - p[0]).abs() < 1e-3 && (q.y - p[1]).abs() < 1e-3 && (q.z - p[2]).abs() < 1e-3
        };
        for (name, path, pose) in &all_frames {
            let meta = if let Some(m) = scan_meta.remove(name) {
                m
            } else {
                // Only reached when --keyframe-step skipped this patch in the DUFOMap pass.
                let pts = match read_pcd_xyzi(path) {
                    Ok(pts) => pts,
                    Err(e) => return CleanStaticResult::fail("exception", e.message),
                };
                let xf = PoseTransform::from_pose(pose);
                ScanSpanMeta {
                    len: pts.len(),
                    first_world: pts.first().map(|p| xf.apply_xyz(p.x, p.y, p.z)),
                    last_world: pts.last().map(|p| xf.apply_xyz(p.x, p.y, p.z)),
                }
            };
            let end = offset.saturating_add(meta.len);
            if end > source_map.len() {
                matched = false;
                break;
            }
            if let Some(fw) = meta.first_world {
                if !close(&source_map[offset], fw) {
                    matched = false;
                    break;
                }
            }
            if let Some(lw) = meta.last_world {
                if !close(&source_map[end - 1], lw) {
                    matched = false;
                    break;
                }
            }
            frame_poses.push(*pose);
            frame_spans.push((offset, end));
            offset = end;
        }
        if matched && offset == source_map.len() {
            under_floor = mark_under_floor_threads(
                &frame_poses,
                sensor_origin,
                &frame_spans,
                &source_map,
                &mut remove_mask,
                dufo_cfg.num_threads,
            );
        } else {
            under_floor.frames = all_frames.len();
            under_floor.skip_reason = "map_patch_mismatch".into();
        }
    }

    let removed_points = remove_mask.iter().filter(|&&v| v == 1).count() as u64;
    let source_points = source_map.len() as u64;
    let kept_points = source_points - removed_points;

    let mut result = CleanStaticResult {
        stats: LtMapDufoCleanStats {
            success: 1,
            dry_run: u8::from(options.dry_run),
            applied: 0,
            _pad: [0; 5],
            unmatched_patch_count: patches.len() as u64 - matched_patches,
            patch_count: matched_patches,
            pose_count: poses.len() as u64,
            source_points,
            kept_points,
            removed_points,
        },
        reason_code: if options.dry_run {
            "analyzed".to_string()
        } else {
            "cleaned".to_string()
        },
        message: if options.dry_run {
            "analysis completed; no files written".to_string()
        } else {
            "DUFOMap saved-map cleanup completed".to_string()
        },
        clean_pcd: String::new(),
        removed_pcd: String::new(),
        backup_pcd: String::new(),
        under_floor,
    };

    if !options.dry_run {
        let save_opts = SaveMapOptions {
            map_pcd,
            clean_pcd: clean_path.clone(),
            removed_pcd: removed_path.clone(),
            backup_pcd: backup_path,
            tmp_map_pcd: tmp_map_path,
            overwrite: options.overwrite,
            apply_to_map: options.apply_to_map,
        };
        let saved = write_cleaned_map(&save_opts, &remove_mask);
        if saved.stats.success == 0 {
            result.stats.success = 0;
            result.reason_code = saved.reason_code;
            result.message = saved.message;
            return result;
        }
        result.clean_pcd = generic_path_string(&clean_path);
        result.removed_pcd = generic_path_string(&removed_path);
        result.backup_pcd = saved.backup_pcd;
        result.stats.applied = u8::from(options.apply_to_map);
    }

    result
}

fn record_scan_error(
    slot: &Mutex<Option<(usize, String, String)>>,
    failed_flag: &AtomicBool,
    idx: usize,
    reason: &str,
    message: String,
) {
    failed_flag.store(true, Ordering::Relaxed);
    let mut guard = slot.lock().unwrap_or_else(|e| e.into_inner());
    let replace = match &*guard {
        Some((prev_idx, _, _)) => idx < *prev_idx,
        None => true,
    };
    if replace {
        *guard = Some((idx, reason.to_string(), message));
    }
}
