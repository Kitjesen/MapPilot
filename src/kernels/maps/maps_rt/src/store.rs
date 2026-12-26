//! On-disk saved-map store matching `src/maps/cpp/storage/store.cpp`.
//!
//! Layout under `<map_root>`:
//! - `active_map.txt`          (single line: active map_id or empty)
//! - `.content_epoch_counter`  (monotonic i64 counter)
//! - `.map_locks/<name>/`      (RAII directory lock with `owner.state`)
//! - `<map_id>/`
//!   - `.content_epoch`
//!   - `metadata.json`
//!   - `map.pcd`
//!   - optional `occupancy.npz`, `octomap.ot`, `octomap.bt`, `esdf.npz`,
//!     `traversability.npz`, `semantic_map.bin`, `preview.pcd`, `lifecycle_state.txt`

use std::fs::{self, File};
use std::io::{BufRead, BufReader, Write};
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use lingtu_map_core_rs::pcd::validate_pcd_file;
use serde_json::Value;

const ACTIVE_STATE_FILENAME: &str = "active_map.txt";
const CONTENT_EPOCH_FILENAME: &str = ".content_epoch";
const CONTENT_EPOCH_COUNTER: &str = ".content_epoch_counter";
const LIFECYCLE_STATE_FILENAME: &str = "lifecycle_state.txt";
const ACTIVE_MAP_LOCK_ID: &str = "__active_map__";
const CONTENT_EPOCH_LOCK_ID: &str = "__content_epoch__";
const DELETED_MAPS_DIR: &str = ".deleted";
const MAX_EXACT_JSON_INT: i64 = 9_007_199_254_740_991;
const MAX_SMALL_TEXT_BYTES: u64 = 4 * 1024 * 1024;
const MAP_LOCK_MAX_ATTEMPTS: usize = 5;
const MAP_LOCK_RETRY_BACKOFF: Duration = Duration::from_millis(20);
#[cfg(any(not(unix), test))]
const WINDOWS_STALE_LOCK_TTL_SECS: u64 = 600;

static ATOMIC_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapState {
    Draft,
    Stale,
    Validated,
    Active,
    Retired,
    Failed,
}

impl MapState {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Draft => "CREATED",
            Self::Stale => "STALE",
            Self::Validated => "READY",
            Self::Active => "ACTIVE",
            Self::Retired => "RETIRED",
            Self::Failed => "FAILED",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArtifactType {
    PointCloud,
    Occupancy2D,
    Octomap3D,
    Esdf,
    Traversability,
    Semantic,
}

impl ArtifactType {
    pub fn upper_name(self) -> &'static str {
        match self {
            Self::PointCloud => "POINTCLOUD",
            Self::Occupancy2D => "OCCUPANCY_2D",
            Self::Octomap3D => "OCTOMAP_3D",
            Self::Esdf => "ESDF",
            Self::Traversability => "TRAVERSABILITY",
            Self::Semantic => "SEMANTIC",
        }
    }
}

struct ArtifactSpec {
    name: &'static str,
    filename: &'static str,
    kind: ArtifactType,
    capability: &'static str,
    role: &'static str,
    map_class: &'static str,
}

const ARTIFACT_SPECS: &[ArtifactSpec] = &[
    ArtifactSpec {
        name: "map_pcd",
        filename: "map.pcd",
        kind: ArtifactType::PointCloud,
        capability: "source_pointcloud",
        role: "saved_map_source",
        map_class: "saved_point_cloud",
    },
    ArtifactSpec {
        name: "occupancy_grid",
        filename: "occupancy.npz",
        kind: ArtifactType::Occupancy2D,
        capability: "path_planning_2d",
        role: "static_grid_helper",
        map_class: "static_2d_occupancy",
    },
    ArtifactSpec {
        name: "octomap",
        filename: "octomap.ot",
        kind: ArtifactType::Octomap3D,
        capability: "navigation_safety_3d",
        role: "octoplanner3d_global_planning",
        map_class: "global_3d_occupancy",
    },
    ArtifactSpec {
        name: "octomap",
        filename: "octomap.bt",
        kind: ArtifactType::Octomap3D,
        capability: "navigation_safety_3d",
        role: "octomap_compatibility",
        map_class: "global_3d_occupancy",
    },
    ArtifactSpec {
        name: "esdf",
        filename: "esdf.npz",
        kind: ArtifactType::Esdf,
        capability: "trajectory_optimization",
        role: "distance_field",
        map_class: "esdf",
    },
    ArtifactSpec {
        name: "traversability",
        filename: "traversability.npz",
        kind: ArtifactType::Traversability,
        capability: "traversability",
        role: "navigation_cost_layer",
        map_class: "traversability",
    },
    ArtifactSpec {
        name: "semantic",
        filename: "semantic_map.bin",
        kind: ArtifactType::Semantic,
        capability: "semantic_query",
        role: "semantic_layer",
        map_class: "semantic",
    },
];

#[derive(Clone, Debug)]
pub struct MapArtifact {
    pub artifact_type: ArtifactType,
    pub uri: String,
    pub source_map_id: String,
    pub generator: String,
    pub name: &'static str,
    pub capability: &'static str,
    pub role: &'static str,
    pub map_class: &'static str,
}

#[derive(Clone, Debug)]
pub struct MapRecord {
    pub map_id: String,
    pub lineage_id: String,
    pub content_epoch: i64,
    pub state: MapState,
    pub frame_id: String,
    pub artifacts: Vec<MapArtifact>,
    pub content_dir: PathBuf,
}

#[derive(Clone, Debug, Default)]
pub struct ArtifactCheck {
    pub exists: bool,
    pub format_ok: bool,
    pub path: Option<PathBuf>,
}

#[derive(Clone, Debug, Default)]
pub struct ValidationOptions {
    pub require_octomap: bool,
    pub require_occupancy: bool,
    pub validate_metadata_identity: bool,
    pub expected_frame_id: String,
    pub expected_data_source: String,
    pub expected_source_profile: String,
    pub read_contents: bool,
}

#[derive(Clone, Debug, Default)]
pub struct ValidationResult {
    pub ok: bool,
    pub map_found: bool,
    pub metadata_ok: bool,
    pub metadata_identity_ok: bool,
    pub map_id: String,
    pub content_epoch: i64,
    pub checked_frame_id: String,
    pub expected_frame_id: String,
    pub checked_data_source: String,
    pub checked_source_profile: String,
    pub map_pcd: ArtifactCheck,
    pub octomap: ArtifactCheck,
    pub occupancy_grid: ArtifactCheck,
    pub metadata_blockers: Vec<String>,
    pub blockers: Vec<String>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LifecycleMarker {
    Missing,
    Retired,
    Corrupt,
}

/// Cross-process directory lock under `<root>/.map_locks/<id>`, matching C++ `MapLock`.
pub struct MapLock {
    path: PathBuf,
    nonce: String,
}

impl MapLock {
    pub fn try_acquire(root_dir: &Path, lock_id: &str, reason: &str) -> Option<Self> {
        let locks_dir = root_dir.join(".map_locks");
        fs::create_dir_all(&locks_dir).ok()?;
        let lock_dir = locks_dir.join(lock_id);

        for attempt in 0..MAP_LOCK_MAX_ATTEMPTS {
            match fs::create_dir(&lock_dir) {
                Ok(()) => return Some(Self::finalize(lock_dir, reason)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists || lock_dir.exists() => {
                    if is_stale_lock(&lock_dir) {
                        let _ = fs::remove_dir_all(&lock_dir);
                        if fs::create_dir(&lock_dir).is_ok() {
                            return Some(Self::finalize(lock_dir, reason));
                        }
                    }
                    if attempt + 1 < MAP_LOCK_MAX_ATTEMPTS {
                        thread::sleep(MAP_LOCK_RETRY_BACKOFF);
                    }
                }
                Err(_) => return None,
            }
        }
        None
    }

    fn finalize(lock_dir: PathBuf, reason: &str) -> Self {
        let nonce = new_nonce();
        let state_path = lock_dir.join("owner.state");
        let content = format!(
            "pid={}\nnonce={nonce}\nreason={reason}\n",
            std::process::id()
        );
        let _ = fs::write(&state_path, content);
        Self {
            path: lock_dir,
            nonce,
        }
    }
}

impl Drop for MapLock {
    fn drop(&mut self) {
        let state_path = self.path.join("owner.state");
        if let Ok(text) = fs::read_to_string(&state_path) {
            if text.lines().any(|l| l == format!("nonce={}", self.nonce)) {
                let _ = fs::remove_dir_all(&self.path);
            }
        } else {
            let _ = fs::remove_dir_all(&self.path);
        }
    }
}

fn new_nonce() -> String {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    let seq = ATOMIC_SEQ.fetch_add(1, Ordering::Relaxed);
    format!("{nanos:016x}{:08x}{seq:08x}", std::process::id())
}

fn lock_age_secs(path: &Path) -> u64 {
    fs::metadata(path)
        .and_then(|m| m.modified())
        .ok()
        .and_then(|t| SystemTime::now().duration_since(t).ok())
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

fn is_stale_lock(lock_dir: &Path) -> bool {
    let state_path = lock_dir.join("owner.state");
    let Ok(text) = fs::read_to_string(&state_path) else {
        // Recover locks poisoned by crash/ENOSPC between create_dir and writing owner.state.
        return lock_age_secs(lock_dir) >= 10;
    };
    let Some(pid_line) = text.lines().find(|l| l.starts_with("pid=")) else {
        return lock_age_secs(&state_path) >= 10;
    };
    let Ok(pid) = pid_line[4..].trim().parse::<u32>() else {
        return true;
    };
    if pid == 0 {
        return true;
    }
    #[cfg(unix)]
    {
        !process_alive(pid)
    }
    #[cfg(not(unix))]
    {
        !process_alive_with_age(pid, lock_age_secs(&state_path))
    }
}

#[cfg(unix)]
fn process_alive(pid: u32) -> bool {
    unsafe {
        if libc::kill(pid as libc::pid_t, 0) == 0 {
            return true;
        }
        std::io::Error::last_os_error().raw_os_error() == Some(libc::EPERM)
    }
}

#[cfg(any(not(unix), test))]
fn process_alive_with_age(pid: u32, age_secs: u64) -> bool {
    // On Windows without extra FFI crates, treat own PID as alive and recover
    // foreign-PID locks older than the stale TTL instead of deadlocking forever.
    if pid == std::process::id() {
        return true;
    }
    age_secs <= WINDOWS_STALE_LOCK_TTL_SECS
}

pub fn write_text_atomic(path: &Path, content: &str) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create directory {}: {e}", parent.display()))?;
        }
    }
    let seq = ATOMIC_SEQ.fetch_add(1, Ordering::Relaxed);
    let fname = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("file");
    let tmp = path
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(format!("{fname}.tmp-{}-{seq}", std::process::id()));
    {
        let mut file = File::create(&tmp)
            .map_err(|e| format!("failed to create temp file {}: {e}", tmp.display()))?;
        file.write_all(content.as_bytes())
            .and_then(|_| file.flush())
            .and_then(|_| file.sync_data())
            .map_err(|e| format!("failed to write temp file {}: {e}", tmp.display()))?;
    }
    if let Err(err) = fs::rename(&tmp, path) {
        // On Windows `fs::rename` fails if destination exists; remove-then-rename fallback.
        #[cfg(windows)]
        {
            if path.exists() {
                let _ = fs::remove_file(path);
                if fs::rename(&tmp, path).is_ok() {
                    return Ok(());
                }
            }
        }
        let _ = fs::remove_file(&tmp);
        return Err(format!(
            "failed to promote {} -> {}: {err}",
            tmp.display(),
            path.display()
        ));
    }
    Ok(())
}

/// RAII guard that removes a temporary staging/work directory on drop unless disarmed.
pub struct TempDirGuard {
    path: Option<PathBuf>,
}

impl TempDirGuard {
    pub fn new(path: PathBuf) -> Self {
        Self { path: Some(path) }
    }

    pub fn path(&self) -> &Path {
        self.path.as_deref().unwrap_or_else(|| Path::new(""))
    }

    pub fn disarm(&mut self) {
        self.path = None;
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        if let Some(ref path) = self.path {
            let _ = fs::remove_dir_all(path);
        }
    }
}

fn unique_dot_dir(root: &Path, prefix: &str, tag: &str) -> PathBuf {
    let ms = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0);
    let seq = ATOMIC_SEQ.fetch_add(1, Ordering::Relaxed);
    root.join(format!(".{prefix}_{tag}_{ms}_{}_{seq}", std::process::id()))
}

/// Creates a unique dot-prefixed directory inside `root` (same filesystem) protected by RAII drop cleanup.
pub fn create_staging_dir(
    root: &Path,
    prefix: &str,
    map_id: &str,
) -> Result<TempDirGuard, String> {
    fs::create_dir_all(root)
        .map_err(|e| format!("failed to create map root {}: {e}", root.display()))?;
    for _ in 0..16 {
        let candidate = unique_dot_dir(root, prefix, map_id);
        match fs::create_dir(&candidate) {
            Ok(()) => return Ok(TempDirGuard::new(candidate)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => {
                return Err(format!(
                    "failed to create staging dir {}: {e}",
                    candidate.display()
                ))
            }
        }
    }
    Err(format!("failed to allocate unique staging dir for {map_id}"))
}

fn sync_path_best_effort(path: &Path) {
    if let Ok(file) = File::open(path) {
        let _ = file.sync_all();
    }
}

pub fn sync_tree(root: &Path) {
    let mut files = Vec::new();
    let mut dirs = Vec::new();
    collect_sync_targets(root, &mut files, &mut dirs);
    if files.len() >= 2 {
        let workers = files.len().min(8);
        let chunk = files.len().div_ceil(workers);
        std::thread::scope(|s| {
            for slice in files.chunks(chunk) {
                s.spawn(move || {
                    for p in slice {
                        sync_path_best_effort(p);
                    }
                });
            }
        });
    } else {
        for p in &files {
            sync_path_best_effort(p);
        }
    }
    #[cfg(unix)]
    for d in &dirs {
        sync_path_best_effort(d);
    }
    #[cfg(not(unix))]
    let _ = dirs;
}

fn collect_sync_targets(dir: &Path, files: &mut Vec<PathBuf>, dirs: &mut Vec<PathBuf>) {
    let Ok(entries) = fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let name = entry.file_name();
        // Skip regenerable cache directories (.chunks, .nav, .builds) so large maps
        // do not stall commit with hundreds of unnecessary per-tile fsyncs.
        if name == ".chunks" || name == ".nav" || name == ".builds" {
            continue;
        }
        let path = entry.path();
        if path.is_dir() {
            collect_sync_targets(&path, files, dirs);
        } else if path.is_file() {
            files.push(path);
        }
    }
    dirs.push(dir.to_path_buf());
}

/// Hard-links a regular file on the same filesystem, falling back to a full copy across filesystems.
pub fn hard_link_or_copy_file(src: &Path, dst: &Path) -> Result<(), String> {
    if fs::hard_link(src, dst).is_ok() {
        return Ok(());
    }
    fs::copy(src, dst)
        .map(|_| ())
        .map_err(|e| format!("failed to copy {}: {e}", src.display()))
}

/// Moves a file via same-FS `rename`, falling back to `copy` across filesystems.
pub fn move_or_copy_file(src: &Path, dst: &Path) -> Result<(), String> {
    if fs::rename(src, dst).is_ok() {
        return Ok(());
    }
    fs::copy(src, dst)
        .map(|_| ())
        .map_err(|e| format!("failed to stage {}: {e}", src.display()))
}

/// Moves a directory via same-FS `rename`, falling back to recursive copy across filesystems.
pub fn move_or_copy_dir(src: &Path, dst: &Path) -> Result<(), String> {
    if fs::rename(src, dst).is_ok() {
        return Ok(());
    }
    copy_dir_recursive(src, dst)
}

/// Stages an isolated capture work directory: skips control/stale-chunk dirs and hard-links
/// immutable `patches/` files on the same filesystem (with automatic copy fallback).
pub fn copy_capture_dir_for_work(src: &Path, dst: &Path) -> Result<(), String> {
    copy_capture_dir_inner(src, dst, false)
}

fn copy_capture_dir_inner(src: &Path, dst: &Path, link_files: bool) -> Result<(), String> {
    fs::create_dir_all(dst).map_err(|e| format!("failed to create {}: {e}", dst.display()))?;
    for entry in fs::read_dir(src).map_err(|e| format!("failed to read {}: {e}", src.display()))? {
        let entry = entry.map_err(|e| e.to_string())?;
        let name = entry.file_name();
        if name == ".builds" || name == ".save_lock" || name == ".chunks" {
            continue;
        }
        let file_type = entry.file_type().map_err(|e| e.to_string())?;
        if file_type.is_symlink() {
            return Err(format!(
                "symlinks are not allowed in map snapshots: {}",
                entry.path().display()
            ));
        }
        let src_path = entry.path();
        let dst_path = dst.join(&name);
        if file_type.is_dir() {
            let child_link = link_files || name == "patches";
            copy_capture_dir_inner(&src_path, &dst_path, child_link)?;
        } else if file_type.is_file() {
            if link_files || name == "map.pcd" || name == "dufo_cache.bin" {
                hard_link_or_copy_file(&src_path, &dst_path)?;
            } else {
                fs::copy(&src_path, &dst_path)
                    .map_err(|e| format!("failed to copy {}: {e}", src_path.display()))?;
            }
        }
    }
    Ok(())
}

/// Copies regular files and subdirectories recursively, rejecting symlinks and skipping control dirs.
pub fn copy_dir_recursive(src: &Path, dst: &Path) -> Result<(), String> {
    fs::create_dir_all(dst).map_err(|e| format!("failed to create {}: {e}", dst.display()))?;
    for entry in fs::read_dir(src).map_err(|e| format!("failed to read {}: {e}", src.display()))? {
        let entry = entry.map_err(|e| e.to_string())?;
        let name = entry.file_name();
        if name == ".builds" || name == ".save_lock" {
            continue;
        }
        let file_type = entry.file_type().map_err(|e| e.to_string())?;
        if file_type.is_symlink() {
            return Err(format!(
                "symlinks are not allowed in map snapshots: {}",
                entry.path().display()
            ));
        }
        let src_path = entry.path();
        let dst_path = dst.join(&name);
        if file_type.is_dir() {
            copy_dir_recursive(&src_path, &dst_path)?;
        } else if file_type.is_file() {
            fs::copy(&src_path, &dst_path)
                .map_err(|e| format!("failed to copy {}: {e}", src_path.display()))?;
        }
    }
    Ok(())
}

/// Copies preserved user annotations from an existing map directory into staging before atomic swap.
pub fn copy_preserved_annotations(existing_dir: &Path, staging_dir: &Path) -> Result<(), String> {
    if !existing_dir.is_dir() {
        return Ok(());
    }
    for name in ["no_go.json", "pois.tsv", "stairs.json"] {
        let src = existing_dir.join(name);
        if src.is_file() {
            fs::copy(&src, staging_dir.join(name))
                .map_err(|e| format!("failed to preserve {name}: {e}"))?;
        }
    }
    for name in ["semantic_map.bin", "terrain_semantics.bin"] {
        let aux_dst = staging_dir.join(name);
        let aux_src = existing_dir.join(name);
        if !aux_dst.exists() && aux_src.is_file() {
            fs::copy(&aux_src, &aux_dst)
                .map_err(|e| format!("failed to preserve {name}: {e}"))?;
        }
    }
    Ok(())
}

/// Verifies required artifacts (`map.pcd`, `metadata.json`, `.content_epoch`) are present and valid in staging.
pub fn verify_staged_map_artifacts(staging_dir: &Path) -> Result<(), String> {
    let pcd_path = staging_dir.join("map.pcd");
    if !fs::metadata(&pcd_path)
        .map(|m| m.is_file() && m.len() > 0)
        .unwrap_or(false)
    {
        return Err("staged map.pcd is missing or empty".into());
    }
    validate_pcd_file(&pcd_path)
        .map_err(|e| format!("staged map.pcd failed validation: {}", e.message))?;

    let meta = read_metadata_json(staging_dir)
        .ok_or_else(|| "staged metadata.json is missing or invalid JSON".to_owned())?;
    if !json_str_at(&meta, &["frame_id"]).is_some_and(|f| !f.is_empty()) {
        return Err("staged metadata.json is missing frame_id".into());
    }

    let epoch = read_content_epoch(staging_dir);
    if epoch <= 0 || !staging_dir.join(CONTENT_EPOCH_FILENAME).is_file() {
        return Err("staged .content_epoch is missing or invalid".into());
    }
    Ok(())
}

/// Atomically swaps `staging` into `target_dir` inside `root`, backing up and restoring any existing map on error.
pub fn atomic_commit_dir(
    root: &Path,
    map_id: &str,
    mut staging: TempDirGuard,
    target_dir: &Path,
    allow_overwrite: bool,
) -> Result<(), String> {
    let had_existing = target_dir.exists();
    if had_existing && !allow_overwrite {
        return Err(format!("target exists: {map_id}"));
    }
    sync_tree(staging.path());
    let backup_dir = unique_dot_dir(root, "save_backup", map_id);
    if had_existing {
        fs::rename(target_dir, &backup_dir)
            .map_err(|e| format!("failed to back up existing map {map_id}: {e}"))?;
    }
    match fs::rename(staging.path(), target_dir) {
        Ok(()) => {
            staging.disarm();
            #[cfg(unix)]
            sync_path_best_effort(root);
            if had_existing {
                let _ = fs::remove_dir_all(&backup_dir);
            }
            Ok(())
        }
        Err(commit_err) => {
            if had_existing {
                if let Err(restore_err) = fs::rename(&backup_dir, target_dir) {
                    return Err(format!(
                        "failed to commit staged map ({commit_err}); backup restore failed ({restore_err})"
                    ));
                }
                #[cfg(unix)]
                sync_path_best_effort(root);
            }
            Err(format!("failed to commit staged map dir: {commit_err}"))
        }
    }
}

fn read_small_text(path: &Path) -> Option<String> {
    let meta = fs::metadata(path).ok()?;
    if !meta.is_file() || meta.len() > MAX_SMALL_TEXT_BYTES {
        return None;
    }
    fs::read_to_string(path).ok()
}

fn read_lifecycle_marker(map_dir: &Path) -> LifecycleMarker {
    let path = map_dir.join(LIFECYCLE_STATE_FILENAME);
    match fs::metadata(&path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => LifecycleMarker::Missing,
        Err(_) => LifecycleMarker::Corrupt,
        Ok(m) if !m.is_file() => LifecycleMarker::Corrupt,
        Ok(_) => match read_small_text(&path) {
            Some(text) => {
                let mut lines = text.lines();
                match (lines.next(), lines.next()) {
                    (Some(first), None) if first.trim() == "RETIRED" => LifecycleMarker::Retired,
                    _ => LifecycleMarker::Corrupt,
                }
            }
            None => LifecycleMarker::Corrupt,
        },
    }
}

fn read_content_epoch(map_dir: &Path) -> i64 {
    if !map_dir.is_dir() {
        return 0;
    }
    let path = map_dir.join(CONTENT_EPOCH_FILENAME);
    match fs::metadata(&path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => 1,
        Err(_) => 0,
        Ok(m) if !m.is_file() => 0,
        Ok(_) => match read_small_text(&path) {
            Some(text) => match text.trim().parse::<i64>() {
                Ok(v) if v > 0 && v <= MAX_EXACT_JSON_INT => v,
                _ => 0,
            },
            None => 0,
        },
    }
}

fn read_metadata_json(map_dir: &Path) -> Option<Value> {
    let text = read_small_text(&map_dir.join("metadata.json"))?;
    let parsed: Value = serde_json::from_str(&text).ok()?;
    parsed.is_object().then_some(parsed)
}

fn json_str_at<'a>(val: &'a Value, path: &[&str]) -> Option<&'a str> {
    let mut cur = val;
    for key in path {
        cur = cur.get(*key)?;
    }
    cur.as_str()
}

fn has_octomap_header(path: &Path) -> bool {
    let Ok(file) = File::open(path) else {
        return false;
    };
    let mut reader = BufReader::new(file);
    let mut line = String::new();
    if reader.read_line(&mut line).unwrap_or(0) == 0 || !line.starts_with("# Octomap OcTree") {
        return false;
    }
    for _ in 0..8 {
        line.clear();
        if reader.read_line(&mut line).unwrap_or(0) == 0 {
            break;
        }
        if line.trim_end_matches(['\r', '\n']) == "data" {
            let buf = reader.fill_buf().unwrap_or(&[]);
            return !buf.is_empty();
        }
    }
    false
}

fn is_valid_artifact(artifact: &MapArtifact) -> bool {
    let path = Path::new(&artifact.uri);
    match artifact.artifact_type {
        ArtifactType::PointCloud => validate_pcd_file(path).is_ok(),
        ArtifactType::Octomap3D => has_octomap_header(path),
        _ => fs::metadata(path)
            .map(|m| m.is_file() && m.len() > 0)
            .unwrap_or(false),
    }
}

fn has_navigation_artifacts(dir: &Path) -> bool {
    if [
        "octomap.ot",
        "octomap.bt",
        "occupancy.npz",
        "esdf.npz",
        "traversability.npz",
    ]
    .iter()
    .any(|name| dir.join(name).is_file())
    {
        return true;
    }
    // PCD-native OctoPlanner3D activates directly from map.pcd + valid metadata.json.
    if dir.join("map.pcd").is_file() {
        if let Some(meta) = read_metadata_json(dir) {
            let invalidated = meta
                .get("invalidated")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let frame_ok = json_str_at(&meta, &["frame_id"]).is_some_and(|f| !f.is_empty());
            if !invalidated && frame_ok {
                return true;
            }
        }
    }
    false
}

#[derive(Clone, Debug)]
pub struct MapStore {
    root_dir: PathBuf,
}

impl MapStore {
    pub fn new(root_dir: impl Into<PathBuf>) -> Result<Self, String> {
        let root_dir = root_dir.into();
        if root_dir.as_os_str().is_empty() {
            return Err("MapStore root_dir is required".into());
        }
        fs::create_dir_all(&root_dir)
            .map_err(|e| format!("failed to create map_root {}: {e}", root_dir.display()))?;
        Ok(Self { root_dir })
    }

    pub fn root_dir(&self) -> &Path {
        &self.root_dir
    }

    pub fn active_state_path(&self) -> PathBuf {
        self.root_dir.join(ACTIVE_STATE_FILENAME)
    }

    pub fn is_valid_map_id(map_id: &str) -> bool {
        let trimmed = map_id.trim();
        if trimmed.is_empty() || trimmed.len() != map_id.len() {
            return false;
        }
        if trimmed.starts_with('.') || trimmed.starts_with('-') || trimmed.contains("..") {
            return false;
        }
        if !trimmed
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b'.'))
        {
            return false;
        }
        let mut comps = Path::new(trimmed).components();
        matches!((comps.next(), comps.next()), (Some(Component::Normal(_)), None))
    }

    pub fn normalize_map_id(map_id: &str) -> Result<String, String> {
        let trimmed = map_id.trim();
        if !Self::is_valid_map_id(trimmed) {
            return Err(format!("invalid map id: {map_id}"));
        }
        Ok(trimmed.to_owned())
    }

    pub fn map_path(&self, map_id: &str) -> Result<PathBuf, String> {
        Ok(self.root_dir.join(Self::normalize_map_id(map_id)?))
    }

    pub fn list_map_ids(&self) -> Vec<String> {
        let mut out = Vec::new();
        let Ok(entries) = fs::read_dir(&self.root_dir) else {
            return out;
        };
        for entry in entries.flatten() {
            if !entry.path().is_dir() {
                continue;
            }
            let Some(name) = entry.file_name().to_str().map(str::to_owned) else {
                continue;
            };
            if name == "active" || !Self::is_valid_map_id(&name) {
                continue;
            }
            out.push(name);
        }
        out.sort();
        out
    }

    pub fn read_active_map_id_strict(&self) -> Result<String, String> {
        let path = self.active_state_path();
        if !path.exists() {
            return Ok(String::new());
        }
        let text = fs::read_to_string(&path).map_err(|_| "active map state is unreadable")?;
        let mut lines = text.lines();
        let Some(first) = lines.next() else {
            return Err("active map state is corrupt".into());
        };
        let value = first.trim();
        if !value.is_empty() && !Self::is_valid_map_id(value) {
            return Err("active map state is corrupt".into());
        }
        for trailing in lines {
            if !trailing.trim().is_empty() {
                return Err("active map state is corrupt".into());
            }
        }
        Ok(value.to_owned())
    }

    pub fn active_map_id(&self) -> String {
        self.read_active_map_id_strict().unwrap_or_default()
    }

    pub fn validate_active_state(&self) -> Result<(), String> {
        self.read_active_map_id_strict().map(|_| ())
    }

    pub fn allocate_content_epoch(&self) -> Result<i64, String> {
        let Some(_lock) = MapLock::try_acquire(
            &self.root_dir,
            CONTENT_EPOCH_LOCK_ID,
            "allocate-content-epoch",
        ) else {
            return Err("map content epoch allocator is busy".into());
        };
        let counter_path = self.root_dir.join(CONTENT_EPOCH_COUNTER);
        let mut floor: i64 = 0;
        if counter_path.exists() {
            let text = read_small_text(&counter_path)
                .ok_or_else(|| "map content epoch counter is unreadable".to_owned())?;
            floor = text
                .trim()
                .parse::<i64>()
                .map_err(|_| "map content epoch counter is invalid".to_owned())?;
            if floor <= 0 || floor >= MAX_EXACT_JSON_INT {
                return Err("map content epoch counter is invalid".into());
            }
        }
        for id in self.list_map_ids() {
            floor = floor.max(read_content_epoch(&self.root_dir.join(&id)));
        }
        let now_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis().min((MAX_EXACT_JSON_INT - 1) as u128) as i64)
            .unwrap_or(1)
            .max(1);
        floor = floor.max(now_ms);
        if floor >= MAX_EXACT_JSON_INT {
            return Err("map content epoch counter is exhausted".into());
        }
        let next = floor + 1;
        write_text_atomic(&counter_path, &format!("{next}\n"))?;
        Ok(next)
    }

    pub fn get_map_record(&self, map_id: &str) -> Option<MapRecord> {
        let id = Self::normalize_map_id(map_id).ok()?;
        let dir = self.root_dir.join(&id);
        if !dir.is_dir() || dir.join(".build_lock").exists() {
            return None;
        }
        let epoch_before = read_content_epoch(&dir);
        if epoch_before <= 0 {
            return None;
        }
        let lifecycle = read_lifecycle_marker(&dir);
        let state = if lifecycle == LifecycleMarker::Corrupt {
            MapState::Failed
        } else if lifecycle == LifecycleMarker::Retired {
            MapState::Retired
        } else if self.active_map_id() == id {
            MapState::Active
        } else if has_navigation_artifacts(&dir) {
            MapState::Validated
        } else if dir.join("map.pcd").is_file() {
            MapState::Stale
        } else {
            MapState::Draft
        };
        let record = self.scan_record(&id, state);
        if dir.join(".build_lock").exists()
            || read_content_epoch(&dir) != epoch_before
            || record.content_epoch != epoch_before
        {
            return None;
        }
        Some(record)
    }

    fn scan_record(&self, map_id: &str, state: MapState) -> MapRecord {
        let dir = self.root_dir.join(map_id);
        let frame_id = read_metadata_json(&dir)
            .and_then(|v| json_str_at(&v, &["frame_id"]).map(str::to_owned))
            .unwrap_or_default();
        let mut artifacts = Vec::new();
        for spec in ARTIFACT_SPECS {
            let path = dir.join(spec.filename);
            if !path.is_file() {
                continue;
            }
            artifacts.push(MapArtifact {
                artifact_type: spec.kind,
                uri: path.to_string_lossy().into_owned(),
                source_map_id: map_id.to_owned(),
                generator: "lingtu_maps_store".to_owned(),
                name: spec.name,
                capability: spec.capability,
                role: spec.role,
                map_class: spec.map_class,
            });
        }
        MapRecord {
            map_id: map_id.to_owned(),
            lineage_id: map_id.to_owned(),
            content_epoch: read_content_epoch(&dir),
            state,
            frame_id,
            artifacts,
            content_dir: dir,
        }
    }

    pub fn check_map_activation(&self, map_id: &str, read_contents: bool) -> ValidationResult {
        let Ok(id) = Self::normalize_map_id(map_id) else {
            return ValidationResult {
                map_id: map_id.to_owned(),
                blockers: vec![format!("invalid map id: {map_id}")],
                ..Default::default()
            };
        };
        // Read-only check: rely on atomic swap + content_epoch verification inside
        // get_map_record instead of acquiring an exclusive write MapLock.
        self.check_map_activation_unlocked(&id, read_contents)
    }

    pub fn check_map_activation_unlocked(
        &self,
        map_id: &str,
        read_contents: bool,
    ) -> ValidationResult {
        self.validate_artifacts_unlocked(
            map_id,
            &ValidationOptions {
                require_octomap: false,
                require_occupancy: false,
                validate_metadata_identity: false,
                expected_frame_id: "map".into(),
                expected_data_source: String::new(),
                expected_source_profile: String::new(),
                read_contents,
            },
        )
    }

    pub fn validate_artifacts(&self, map_id: &str, opts: &ValidationOptions) -> ValidationResult {
        let Ok(id) = Self::normalize_map_id(map_id) else {
            return ValidationResult {
                map_id: map_id.to_owned(),
                expected_frame_id: opts.expected_frame_id.clone(),
                blockers: vec![format!("invalid map id: {map_id}")],
                ..Default::default()
            };
        };
        // Read-only artifact validation must not contend with exclusive write MapLocks.
        self.validate_artifacts_unlocked(&id, opts)
    }

    pub fn validate_artifacts_unlocked(
        &self,
        map_id: &str,
        opts: &ValidationOptions,
    ) -> ValidationResult {
        let mut res = ValidationResult {
            map_id: map_id.to_owned(),
            expected_frame_id: opts.expected_frame_id.clone(),
            ..Default::default()
        };
        let dir = self.root_dir.join(map_id);
        res.map_found = dir.is_dir();
        if !res.map_found {
            res.blockers.push(format!("map not found: {map_id}"));
            return res;
        }
        let Some(record) = self.get_map_record(map_id) else {
            res.blockers.push(format!("map not found: {map_id}"));
            return res;
        };
        res.content_epoch = record.content_epoch;

        let metadata = read_metadata_json(&dir);
        res.metadata_ok = metadata.is_some();
        res.metadata_identity_ok = res.metadata_ok;
        res.checked_frame_id = metadata
            .as_ref()
            .and_then(|m| json_str_at(m, &["frame_id"]))
            .unwrap_or("")
            .to_owned();

        let find_art = |k: ArtifactType| record.artifacts.iter().find(|a| a.artifact_type == k);
        let pointcloud = find_art(ArtifactType::PointCloud);
        let octomap = find_art(ArtifactType::Octomap3D);
        let occupancy = find_art(ArtifactType::Occupancy2D);

        if opts.validate_metadata_identity {
            let mut add_meta_blocker = |b: String| {
                res.metadata_identity_ok = false;
                res.metadata_blockers.push(b.clone());
                res.blockers.push(b);
            };
            if let Some(meta) = &metadata {
                res.checked_data_source =
                    json_str_at(meta, &["data_source"]).unwrap_or("").to_owned();
                res.checked_source_profile = json_str_at(meta, &["source_profile"])
                    .unwrap_or("")
                    .to_owned();
                if res.checked_data_source.is_empty() {
                    add_meta_blocker("metadata.data_source missing".into());
                }
                if res.checked_source_profile.is_empty() {
                    add_meta_blocker("metadata.source_profile missing".into());
                }
                if !opts.expected_data_source.is_empty()
                    && res.checked_data_source != opts.expected_data_source
                {
                    add_meta_blocker(
                        "metadata.data_source does not match expected data source".into(),
                    );
                }
                if !opts.expected_source_profile.is_empty()
                    && res.checked_source_profile != opts.expected_source_profile
                {
                    add_meta_blocker(
                        "metadata.source_profile does not match expected source profile".into(),
                    );
                }
                if res.checked_frame_id != "map" && res.checked_frame_id != "odom" {
                    add_meta_blocker("metadata.frame_id is not supported".into());
                }
                if !opts.expected_frame_id.is_empty()
                    && res.checked_frame_id != opts.expected_frame_id
                {
                    add_meta_blocker(format!(
                        "frame mismatch: expected {}, got {}",
                        opts.expected_frame_id, res.checked_frame_id
                    ));
                }
            } else {
                res.metadata_identity_ok = false;
                res.metadata_blockers
                    .push("metadata.json is missing or invalid".into());
            }
        }

        let fill = |art: Option<&MapArtifact>| -> ArtifactCheck {
            let Some(a) = art else {
                return ArtifactCheck::default();
            };
            let p = PathBuf::from(&a.uri);
            let exists = p.is_file();
            let format_ok = exists
                && if opts.read_contents {
                    is_valid_artifact(a)
                } else {
                    fs::metadata(&p).map(|m| m.len() > 0).unwrap_or(false)
                };
            ArtifactCheck {
                exists,
                format_ok,
                path: Some(p),
            }
        };
        res.map_pcd = fill(pointcloud);
        res.octomap = fill(octomap);
        res.occupancy_grid = fill(occupancy);

        if record.state == MapState::Retired {
            res.blockers.push("map_is_retired".into());
        }
        if record.state == MapState::Failed {
            res.blockers.push("map_record_failed".into());
        }
        if pointcloud.is_none() {
            res.blockers.push("map.pcd is missing".into());
        } else if !res.map_pcd.format_ok {
            res.blockers.push("map.pcd is empty or unreadable".into());
        }
        if !res.metadata_ok {
            res.blockers
                .push("metadata.json is missing or invalid".into());
        }
        if opts.require_octomap {
            if octomap.is_none() {
                res.blockers.push("octomap artifact is missing".into());
            } else if !res.octomap.format_ok {
                res.blockers
                    .push("octomap artifact is empty or unreadable".into());
            }
        }
        if opts.require_occupancy {
            if occupancy.is_none() {
                res.blockers.push("occupancy artifact is missing".into());
            } else if !res.occupancy_grid.format_ok {
                res.blockers
                    .push("occupancy artifact is empty or unreadable".into());
            }
        }
        if !opts.validate_metadata_identity
            && !opts.expected_frame_id.is_empty()
            && res.checked_frame_id != opts.expected_frame_id
        {
            res.blockers.push(format!(
                "frame mismatch: expected {}, got {}",
                opts.expected_frame_id, res.checked_frame_id
            ));
        }
        res.ok = res.blockers.is_empty();
        res
    }

    pub fn set_active_map_unlocked(
        &self,
        map_id: &str,
        strict: bool,
        expected_active: Option<&str>,
    ) -> Result<MapRecord, String> {
        let id = Self::normalize_map_id(map_id)?;
        let dir = self.root_dir.join(&id);
        if !dir.is_dir() {
            return Err(format!("map not found: {id}"));
        }
        match read_lifecycle_marker(&dir) {
            LifecycleMarker::Corrupt => {
                return Err(format!("map lifecycle state is corrupt: {id}"))
            }
            LifecycleMarker::Retired => return Err(format!("map is retired: {id}")),
            LifecycleMarker::Missing => {}
        }
        if strict {
            let gate = self.check_map_activation_unlocked(&id, true);
            if !gate.ok {
                return Err(format!(
                    "saved map artifact gate failed: {}",
                    gate.blockers.join("; ")
                ));
            }
        }
        let Some(_active_lock) =
            MapLock::try_acquire(&self.root_dir, ACTIVE_MAP_LOCK_ID, "set-active-map-state")
        else {
            return Err("active map write in progress".into());
        };
        let prev = self.read_active_map_id_strict()?;
        if let Some(exp) = expected_active {
            if prev != exp {
                return Err(format!("active map changed: expected {exp}, got {prev}"));
            }
        }
        write_text_atomic(&self.active_state_path(), &format!("{id}\n"))?;
        Ok(self.scan_record(&id, MapState::Active))
    }

    pub fn clear_active_map(&self, expected_active: Option<&str>) -> Result<String, String> {
        let Some(_active_lock) =
            MapLock::try_acquire(&self.root_dir, ACTIVE_MAP_LOCK_ID, "clear-active-map-state")
        else {
            return Err("active map write in progress".into());
        };
        let prev = self.read_active_map_id_strict()?;
        if let Some(exp) = expected_active {
            if prev != exp {
                return Err(format!("active map changed: expected {exp}, got {prev}"));
            }
        }
        write_text_atomic(&self.active_state_path(), "\n")?;
        Ok(prev)
    }

    pub fn create_map(&self, map_id: &str) -> Result<MapRecord, String> {
        let id = Self::normalize_map_id(map_id)?;
        let Some(_lock) = MapLock::try_acquire(&self.root_dir, &id, "create-map") else {
            return Err(format!("map write in progress: {id}"));
        };
        let dir = self.root_dir.join(&id);
        if dir.exists() {
            return Err(format!("map exists: {id}"));
        }
        fs::create_dir_all(&dir).map_err(|e| format!("failed to create map dir: {e}"))?;
        let epoch = match self.allocate_content_epoch() {
            Ok(ep) => ep,
            Err(e) => {
                let _ = fs::remove_dir_all(&dir);
                return Err(e);
            }
        };
        if let Err(e) = write_text_atomic(&dir.join(CONTENT_EPOCH_FILENAME), &format!("{epoch}\n"))
        {
            let _ = fs::remove_dir_all(&dir);
            return Err(e);
        }
        Ok(self.scan_record(&id, MapState::Draft))
    }

    pub fn delete_map(&self, map_id: &str) -> Result<(), String> {
        let id = Self::normalize_map_id(map_id)?;
        let Some(_lock) = MapLock::try_acquire(&self.root_dir, &id, "delete-map") else {
            return Err(format!("map write in progress: {id}"));
        };
        let dir = self.root_dir.join(&id);
        if !dir.is_dir() {
            return Err(format!("map not found: {id}"));
        }
        let Some(_active_lock) =
            MapLock::try_acquire(&self.root_dir, ACTIVE_MAP_LOCK_ID, "delete-map-active-state")
        else {
            return Err("active map write in progress".into());
        };
        let active = self.read_active_map_id_strict()?;
        if active == id {
            return Err(format!("active map conflict: {id}"));
        }
        let trash = self.root_dir.join(DELETED_MAPS_DIR);
        fs::create_dir_all(&trash).map_err(|e| format!("failed to create trash dir: {e}"))?;
        let seq = ATOMIC_SEQ.fetch_add(1, Ordering::Relaxed);
        let staged = trash.join(format!("{id}-{}-{seq}", std::process::id()));
        fs::rename(&dir, &staged).map_err(|e| format!("failed to stage map deletion: {e}"))?;
        let _ = fs::remove_dir_all(&staged);
        let _ = fs::remove_dir(&trash);
        Ok(())
    }

    pub fn rename_map(&self, map_id: &str, new_map_id: &str) -> Result<MapRecord, String> {
        let src_id = Self::normalize_map_id(map_id)?;
        let dst_id = Self::normalize_map_id(new_map_id)?;
        let Some(_src_lock) = MapLock::try_acquire(&self.root_dir, &src_id, "rename-map-source")
        else {
            return Err(format!("map write in progress: {src_id}"));
        };
        let Some(_dst_lock) = MapLock::try_acquire(&self.root_dir, &dst_id, "rename-map-target")
        else {
            return Err(format!("map write in progress: {dst_id}"));
        };
        let src = self.root_dir.join(&src_id);
        let dst = self.root_dir.join(&dst_id);
        if !src.is_dir() {
            return Err(format!("map not found: {src_id}"));
        }
        let Some(_active_lock) =
            MapLock::try_acquire(&self.root_dir, ACTIVE_MAP_LOCK_ID, "rename-map-active-state")
        else {
            return Err("active map write in progress".into());
        };
        let active = self.read_active_map_id_strict()?;
        if active == src_id {
            return Err(format!("active map conflict: {src_id}"));
        }
        if dst.exists() {
            return Err(format!("target exists: {dst_id}"));
        }
        fs::rename(&src, &dst).map_err(|e| format!("failed to rename map: {e}"))?;
        self.get_map_record(&dst_id)
            .ok_or_else(|| format!("renamed map unreadable: {dst_id}"))
    }

    pub fn retire_map(&self, map_id: &str) -> Result<MapRecord, String> {
        let id = Self::normalize_map_id(map_id)?;
        let Some(_lock) = MapLock::try_acquire(&self.root_dir, &id, "retire-map") else {
            return Err(format!("map write in progress: {id}"));
        };
        let dir = self.root_dir.join(&id);
        if !dir.is_dir() {
            return Err(format!("map not found: {id}"));
        }
        let Some(_active_lock) =
            MapLock::try_acquire(&self.root_dir, ACTIVE_MAP_LOCK_ID, "retire-map-active-state")
        else {
            return Err("active map write in progress".into());
        };
        let active = self.read_active_map_id_strict()?;
        if active == id {
            return Err(format!("active map conflict: {id}"));
        }
        write_text_atomic(&dir.join(LIFECYCLE_STATE_FILENAME), "RETIRED\n")?;
        Ok(self.scan_record(&id, MapState::Retired))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_map_core_rs::common::LtMapPointXyz;
    use lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file;

    fn temp_store_root(tag: &str) -> PathBuf {
        let seq = ATOMIC_SEQ.fetch_add(1, Ordering::Relaxed);
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!(
            "lingtu_store_test_{tag}_{}_{seq}_{nanos}",
            std::process::id()
        ));
        fs::create_dir_all(&dir).expect("create temp store dir");
        dir
    }

    // Read-only check_map_activation and validate_artifacts must succeed while a writer
    // holds MapLock, without returning spurious map_write_in_progress blockers.
    #[test]
    fn readonly_checks_ignore_write_lock() {
        let root = temp_store_root("readonly_checks");
        let store = MapStore::new(&root).unwrap();
        let map_dir = store.map_path("site_ro").unwrap();
        fs::create_dir_all(&map_dir).unwrap();
        write_binary_xyz_pcd_file(
            &map_dir.join("map.pcd"),
            &[LtMapPointXyz { x: 0.0, y: 0.0, z: 0.0 }],
        )
        .unwrap();
        fs::write(map_dir.join(".content_epoch"), "7\n").unwrap();
        fs::write(
            map_dir.join("metadata.json"),
            r#"{"frame_id":"map","data_source":"test","source_profile":"unit"}"#,
        )
        .unwrap();

        let _lock = MapLock::try_acquire(&root, "site_ro", "writer").expect("acquire lock");
        let act = store.check_map_activation("site_ro", true);
        assert!(act.ok, "check_map_activation blocked under write lock: {:?}", act.blockers);
        let val = store.validate_artifacts(
            "site_ro",
            &ValidationOptions {
                expected_frame_id: "map".into(),
                read_contents: true,
                ..Default::default()
            },
        );
        assert!(val.ok, "validate_artifacts blocked under write lock: {:?}", val.blockers);

        drop(_lock);
        let _ = fs::remove_dir_all(&root);
    }

    // Brief transient contention (< 80 ms) succeeds via bounded backoff retry inside try_acquire.
    #[test]
    fn map_lock_retries_transient_contention() {
        let root = temp_store_root("lock_retry");
        let held = MapLock::try_acquire(&root, "site_tx", "first").expect("first lock");
        let releaser = thread::spawn(move || {
            thread::sleep(Duration::from_millis(30));
            drop(held);
        });
        let second = MapLock::try_acquire(&root, "site_tx", "second");
        releaser.join().unwrap();
        assert!(second.is_some(), "expected retry to acquire lock after 30 ms release");
        drop(second);
        let _ = fs::remove_dir_all(&root);
    }

    // Windows stale lock helper keeps own PID alive, keeps fresh foreign PID alive,
    // and expires foreign PIDs past WINDOWS_STALE_LOCK_TTL_SECS.
    #[test]
    fn windows_stale_pid_ttl_policy() {
        let self_pid = std::process::id();
        let foreign_pid = self_pid.wrapping_add(1).max(1);
        assert!(process_alive_with_age(self_pid, WINDOWS_STALE_LOCK_TTL_SECS + 1000));
        assert!(process_alive_with_age(foreign_pid, 0));
        assert!(process_alive_with_age(foreign_pid, WINDOWS_STALE_LOCK_TTL_SECS));
        assert!(!process_alive_with_age(foreign_pid, WINDOWS_STALE_LOCK_TTL_SECS + 1));
    }
}
