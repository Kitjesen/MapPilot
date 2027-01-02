#![forbid(unsafe_code)]

//! Online loop-closure backend, adaptive preview grid, and keyframe patch archive.
//!
//! Wraps `lingtu_map_opt_core::{OnlineBackend, OnlinePreviewGrid, cloud_io, loop_icp, se3}`
//! directly in pure safe Rust (`#![forbid(unsafe_code)]`), replacing the C++ online
//! mapping worker/archive wrappers in `src/localization/online_mapping/`.

use std::collections::VecDeque;
use std::fs::{self, File, OpenOptions};
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use lingtu_map_opt_core::cloud_io::{
    read_point_cloud, read_poses, write_pcd_binary, write_poses, write_transformed_clouds_pcd,
    write_transformed_map_pcd, Keyframe,
};
use lingtu_map_opt_core::loop_icp::voxel_downsample;
use lingtu_map_opt_core::online_backend::{
    online_reason_to_cstr_bytes, LtMapOptOnlineConfig, LtMapOptOnlineLoopResult, OnlineBackend,
    OnlinePreviewGrid,
};
use lingtu_map_opt_core::se3::{
    compose_pose, inverse_pose, pose_translation_distance, pose_yaw_difference, LtMapOptPoint,
    LtMapOptPose,
};
use serde_json::json;

use crate::gnss_fusion::OnlineGnssPrior;
use crate::types::{Cloud, PointXyzit, Pose3d};

pub fn pose_to_opt(p: &Pose3d) -> LtMapOptPose {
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

pub fn opt_to_pose(p: LtMapOptPose) -> Pose3d {
    Pose3d {
        x: p.x,
        y: p.y,
        z: p.z,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
        qw: p.qw,
    }
}

fn reason_str(code: u32) -> &'static str {
    let bytes = online_reason_to_cstr_bytes(code);
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..len]).unwrap_or("unknown")
}

const DEFAULT_MAX_PATCH_SNAPSHOTS: usize = 12_000;
const DEFAULT_PATCH_RAM_CACHE_LIMIT: usize = 512;
const STATIONARY_TRANSLATION_M: f64 = 0.10;
const STATIONARY_YAW_RAD: f64 = 0.15;
const POINT_RECORD_BYTES: usize = 16;

static SPILL_FILE_SEQ: AtomicU64 = AtomicU64::new(1);

#[derive(Clone, Debug)]
pub struct OnlineMappingConfig {
    pub enabled: bool,
    pub keyframe_distance_m: f64,
    pub keyframe_angle_rad: f64,
    pub keyframe_min_interval_s: f64,
    pub keyframe_max_time_s: f64,
    pub preview_voxel_m: f64,
    pub preview_max_points: usize,
    pub patch_voxel_m: f64,
    pub patch_max_points: usize,
    pub max_patch_snapshots: usize,
    /// Bounded in-RAM body-cloud cache window; older clouds spill to a temp binary file.
    pub patch_ram_cache_limit: usize,
    /// Optional directory for spilled keyframe clouds (defaults to `LINGTU_SLAM_SPILL_DIR`,
    /// `/var/tmp/lingtu` on Unix, or the system temp directory on Windows; never `/run`).
    pub spill_dir: Option<PathBuf>,
    pub online_config: LtMapOptOnlineConfig,
}

impl Default for OnlineMappingConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            keyframe_distance_m: 0.20,
            keyframe_angle_rad: 0.087_266_462_6,
            keyframe_min_interval_s: 0.0,
            keyframe_max_time_s: 0.0,
            preview_voxel_m: 0.25,
            preview_max_points: 120_000,
            patch_voxel_m: 0.06,
            patch_max_points: 25_000,
            max_patch_snapshots: DEFAULT_MAX_PATCH_SNAPSHOTS,
            patch_ram_cache_limit: DEFAULT_PATCH_RAM_CACHE_LIMIT,
            spill_dir: None,
            online_config: LtMapOptOnlineConfig::default(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct SpillSlot {
    offset_bytes: u64,
    point_count: usize,
}

/// Append-only temporary binary spill store for older body-frame keyframe clouds.
/// Shared via `Arc` between `OnlineLoopCore` and in-flight `SaveArchiveSnapshot`s;
/// closes the writer handle before unlinking on last drop (required on Windows).
#[derive(Debug)]
struct PatchSpillFile {
    path: PathBuf,
    writer: Mutex<Option<File>>,
    next_offset: AtomicU64,
}

fn is_tmpfs_run_path(path: &Path) -> bool {
    let s = path.to_string_lossy();
    s == "/run" || s.starts_with("/run/")
}

fn resolve_spill_dir(explicit_dir: Option<&Path>, env_spill_dir: Option<&str>) -> PathBuf {
    if let Some(dir) = explicit_dir {
        return dir.to_path_buf();
    }
    if let Some(raw) = env_spill_dir {
        let trimmed = raw.trim();
        if !trimmed.is_empty() && !is_tmpfs_run_path(Path::new(trimmed)) {
            return PathBuf::from(trimmed);
        }
    }
    #[cfg(unix)]
    {
        PathBuf::from("/var/tmp/lingtu")
    }
    #[cfg(not(unix))]
    {
        std::env::temp_dir()
    }
}

impl PatchSpillFile {
    fn create(explicit_dir: Option<&Path>) -> Result<Self, String> {
        let env_dir = std::env::var("LINGTU_SLAM_SPILL_DIR").ok();
        let base_dir = resolve_spill_dir(explicit_dir, env_dir.as_deref());
        fs::create_dir_all(&base_dir)
            .map_err(|e| format!("failed to create patch spill dir {}: {e}", base_dir.display()))?;
        let pid = std::process::id();
        for _ in 0..16 {
            let seq = SPILL_FILE_SEQ.fetch_add(1, Ordering::Relaxed);
            let path = base_dir.join(format!(".lingtu_patch_spill_{pid}_{seq}.bin"));
            match OpenOptions::new()
                .read(true)
                .write(true)
                .create_new(true)
                .open(&path)
            {
                Ok(file) => {
                    return Ok(Self {
                        path,
                        writer: Mutex::new(Some(file)),
                        next_offset: AtomicU64::new(0),
                    });
                }
                Err(err) if err.kind() == std::io::ErrorKind::AlreadyExists => continue,
                Err(err) => {
                    return Err(format!(
                        "failed to create patch spill file {}: {err}",
                        path.display()
                    ));
                }
            }
        }
        Err("failed to allocate unique patch spill file".to_owned())
    }

    fn append_cloud(&self, points: &[LtMapOptPoint]) -> Result<SpillSlot, String> {
        let byte_len = points
            .len()
            .checked_mul(POINT_RECORD_BYTES)
            .ok_or_else(|| "patch spill size overflow".to_owned())?;
        let mut raw = Vec::with_capacity(byte_len);
        for p in points {
            raw.extend_from_slice(&p.x.to_le_bytes());
            raw.extend_from_slice(&p.y.to_le_bytes());
            raw.extend_from_slice(&p.z.to_le_bytes());
            raw.extend_from_slice(&p.intensity.to_le_bytes());
        }
        let mut guard = self
            .writer
            .lock()
            .map_err(|_| "patch spill writer lock poisoned".to_owned())?;
        let file = guard
            .as_mut()
            .ok_or_else(|| "patch spill writer closed".to_owned())?;
        let offset_bytes = self.next_offset.load(Ordering::Relaxed);
        file.seek(SeekFrom::Start(offset_bytes))
            .and_then(|_| file.write_all(&raw))
            .and_then(|_| file.flush())
            .map_err(|e| format!("failed writing patch spill {}: {e}", self.path.display()))?;
        self.next_offset
            .store(offset_bytes.saturating_add(byte_len as u64), Ordering::Release);
        Ok(SpillSlot {
            offset_bytes,
            point_count: points.len(),
        })
    }

    fn read_cloud(&self, slot: SpillSlot) -> Result<Arc<[LtMapOptPoint]>, String> {
        if slot.point_count == 0 {
            return Ok(Arc::from([]));
        }
        let byte_len = slot
            .point_count
            .checked_mul(POINT_RECORD_BYTES)
            .ok_or_else(|| "patch spill read size overflow".to_owned())?;
        let mut file = File::open(&self.path)
            .map_err(|e| format!("failed opening patch spill {}: {e}", self.path.display()))?;
        file.seek(SeekFrom::Start(slot.offset_bytes))
            .map_err(|e| format!("failed seeking patch spill {}: {e}", self.path.display()))?;
        let mut raw = vec![0u8; byte_len];
        file.read_exact(&mut raw)
            .map_err(|e| format!("failed reading patch spill {}: {e}", self.path.display()))?;
        let mut pts = Vec::with_capacity(slot.point_count);
        for chunk in raw.chunks_exact(POINT_RECORD_BYTES) {
            pts.push(LtMapOptPoint {
                x: f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]),
                y: f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]),
                z: f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]),
                intensity: f32::from_le_bytes([chunk[12], chunk[13], chunk[14], chunk[15]]),
            });
        }
        Ok(pts.into())
    }
}

impl Drop for PatchSpillFile {
    fn drop(&mut self) {
        if let Ok(mut guard) = self.writer.lock() {
            guard.take();
        }
        let _ = fs::remove_file(&self.path);
    }
}

#[derive(Clone, Debug)]
enum PatchCloud {
    Empty,
    InRam(Arc<[LtMapOptPoint]>),
    Spilled(SpillSlot),
}

impl PatchCloud {
    #[inline]
    fn is_retained(&self) -> bool {
        !matches!(self, Self::Empty)
    }

    #[inline]
    fn is_spilled(&self) -> bool {
        matches!(self, Self::Spilled(_))
    }

    #[inline]
    fn point_count(&self) -> usize {
        match self {
            Self::Empty => 0,
            Self::InRam(pts) => pts.len(),
            Self::Spilled(slot) => slot.point_count,
        }
    }

    #[inline]
    fn ram_point_bytes(&self) -> usize {
        match self {
            Self::InRam(pts) => pts.len() * std::mem::size_of::<LtMapOptPoint>(),
            Self::Empty | Self::Spilled(_) => 0,
        }
    }

    #[inline]
    fn as_in_ram(&self) -> Option<&[LtMapOptPoint]> {
        match self {
            Self::InRam(pts) => Some(pts),
            Self::Empty | Self::Spilled(_) => None,
        }
    }

    fn load(&self, spill: Option<&PatchSpillFile>) -> Result<Arc<[LtMapOptPoint]>, String> {
        match self {
            Self::Empty => Ok(Arc::from([])),
            Self::InRam(pts) => Ok(Arc::clone(pts)),
            Self::Spilled(slot) => spill
                .ok_or_else(|| "missing_patch_spill_store".to_owned())?
                .read_cloud(*slot),
        }
    }
}

#[derive(Clone, Debug)]
struct KeyframeRecord {
    stamp_s: f64,
    patch_name: String,
    raw_odom: LtMapOptPose,
    body_cloud: PatchCloud,
}

fn keyframe_motion_due(
    last_odom: LtMapOptPose,
    cur_odom: LtMapOptPose,
    dt: f64,
    cfg: &OnlineMappingConfig,
) -> bool {
    if cfg.keyframe_min_interval_s > 0.0 && dt < cfg.keyframe_min_interval_s {
        return false;
    }
    let dist = pose_translation_distance(last_odom, cur_odom);
    let yaw = pose_yaw_difference(last_odom, cur_odom);
    // Never append pure-time duplicate keyframes while stationary.
    let stationary = dist < STATIONARY_TRANSLATION_M && yaw < STATIONARY_YAW_RAD;
    let time_due = !stationary && cfg.keyframe_max_time_s > 0.0 && dt >= cfg.keyframe_max_time_s;
    dist >= cfg.keyframe_distance_m || yaw >= cfg.keyframe_angle_rad || time_due
}

/// Owned snapshot of keyframe archive state so background save workers can
/// write all map artifacts off the sensor thread without holding locks.
#[derive(Clone, Debug)]
pub struct SaveArchiveSnapshot {
    keyframes: Vec<KeyframeRecord>,
    opt_poses: Vec<LtMapOptPose>,
    loop_results: Vec<(LtMapOptOnlineLoopResult, Vec<usize>)>,
    accepted_loops: usize,
    optimizations: usize,
    graph_error: f64,
    filtered_point_bytes: usize,
    dropped_frames: usize,
    patch_complete: bool,
    spill: Option<Arc<PatchSpillFile>>,
}

impl SaveArchiveSnapshot {
    fn empty() -> Self {
        Self {
            keyframes: Vec::new(),
            opt_poses: Vec::new(),
            loop_results: Vec::new(),
            accepted_loops: 0,
            optimizations: 0,
            graph_error: 0.0,
            filtered_point_bytes: 0,
            dropped_frames: 0,
            patch_complete: true,
            spill: None,
        }
    }

    pub fn write_to_dir(
        &self,
        map_dir: &Path,
        fallback_cloud: &[LtMapOptPoint],
        lidar_origin_in_patch: [f64; 3],
    ) -> Result<usize, String> {
        write_archive_parts(
            map_dir,
            &self.keyframes,
            &self.opt_poses,
            &self.loop_results,
            self.accepted_loops,
            self.optimizations,
            self.graph_error,
            self.filtered_point_bytes,
            self.dropped_frames,
            self.patch_complete,
            self.spill.as_deref(),
            fallback_cloud,
            lidar_origin_in_patch,
        )
    }
}

#[derive(Clone, Debug, Default)]
pub struct OnlineLoopSummary {
    pub revision: u64,
    pub keyframes: usize,
    pub registered_keyframes: usize,
    pub retained_patches: usize,
    pub spilled_patches: usize,
    pub max_patch_snapshots: usize,
    pub patch_point_bytes: usize,
    pub filtered_point_bytes: usize,
    pub rejected_keyframes: usize,
    pub dropped_frames: usize,
    pub loops: usize,
    pub optimizations: usize,
    pub optimization_failures: usize,
    pub busy: bool,
    pub state: String,
    pub latest_map_odom: Option<Pose3d>,
}

pub const KFC1_MAGIC: u32 = 0x3143_464b; // "KFC1" LE
pub const PGT1_MAGIC: u32 = 0x3154_4750; // "PGT1" LE
pub const KEYFRAME_CHUNK_ZENOH_KEY: &str = "rt/slam/keyframe_chunk";
pub const POSE_GRAPH_TABLE_ZENOH_KEY: &str = "rt/slam/pose_graph_table";

struct OnlineLoopCore {
    cfg: OnlineMappingConfig,
    backend: OnlineBackend,
    preview: OnlinePreviewGrid,
    keyframes: Vec<KeyframeRecord>,
    loop_results: Vec<(LtMapOptOnlineLoopResult, Vec<usize>)>,
    session_epoch: u64,
    revision: u64,
    rejected_keyframes: usize,
    dropped_frames: usize,
    optimizations: usize,
    optimization_failures: usize,
    next_patch_idx: usize,
    patch_stride: usize,
    retained_patches: usize,
    ram_cached_indices: VecDeque<usize>,
    ram_cached_count: usize,
    spilled_patches: usize,
    spill: Option<Arc<PatchSpillFile>>,
    stamp_offset_s: f64,
    needs_stamp_rebase: bool,
}

impl OnlineLoopCore {
    fn new(cfg: OnlineMappingConfig) -> Result<Self, String> {
        let backend = OnlineBackend::new(cfg.online_config).map_err(|e| e.to_owned())?;
        let preview = OnlinePreviewGrid::new(cfg.preview_voxel_m, cfg.preview_max_points)
            .map_err(|e| e.to_owned())?;
        Ok(Self {
            cfg,
            backend,
            preview,
            keyframes: Vec::new(),
            loop_results: Vec::new(),
            session_epoch: 1,
            revision: 0,
            rejected_keyframes: 0,
            dropped_frames: 0,
            optimizations: 0,
            optimization_failures: 0,
            next_patch_idx: 0,
            patch_stride: 1,
            retained_patches: 0,
            ram_cached_indices: VecDeque::new(),
            ram_cached_count: 0,
            spilled_patches: 0,
            spill: None,
            stamp_offset_s: 0.0,
            needs_stamp_rebase: false,
        })
    }

    // Dyadic stride eviction keeps anchor index 0 and <= max_patch_snapshots
    // full clouds spread evenly across the trajectory without shifting graph indices.
    fn store_patch_cloud(
        &mut self,
        index: usize,
        incoming: Arc<[LtMapOptPoint]>,
    ) -> PatchCloud {
        let limit = self.cfg.max_patch_snapshots;
        if limit > 0 {
            if index % self.patch_stride != 0 {
                return PatchCloud::Empty;
            }
            while self.retained_patches >= limit {
                self.patch_stride = self.patch_stride.saturating_mul(2).max(2);
                for (i, kf) in self.keyframes.iter_mut().enumerate() {
                    if kf.body_cloud.is_retained() && i % self.patch_stride != 0 {
                        match kf.body_cloud {
                            PatchCloud::InRam(_) => {
                                self.ram_cached_count = self.ram_cached_count.saturating_sub(1);
                            }
                            PatchCloud::Spilled(_) => {
                                self.spilled_patches = self.spilled_patches.saturating_sub(1);
                            }
                            PatchCloud::Empty => {}
                        }
                        kf.body_cloud = PatchCloud::Empty;
                        self.retained_patches -= 1;
                    }
                }
                if index % self.patch_stride != 0 || self.retained_patches >= limit {
                    return PatchCloud::Empty;
                }
            }
        }
        self.retained_patches += 1;
        self.ram_cached_count += 1;
        self.ram_cached_indices.push_back(index);
        PatchCloud::InRam(incoming)
    }

    fn spill_excess_ram_clouds(&mut self) {
        let limit = self.cfg.patch_ram_cache_limit;
        if limit == 0 {
            return;
        }
        while self.ram_cached_count > limit {
            let Some(evict_idx) = self.ram_cached_indices.pop_front() else {
                break;
            };
            let Some(in_ram) = self.keyframes.get(evict_idx).and_then(|kf| match &kf.body_cloud {
                PatchCloud::InRam(pts) => Some(Arc::clone(pts)),
                _ => None,
            }) else {
                continue;
            };
            let spill = match self.spill.as_ref() {
                Some(s) => Arc::clone(s),
                None => match PatchSpillFile::create(self.cfg.spill_dir.as_deref()) {
                    Ok(s) => {
                        let arc = Arc::new(s);
                        self.spill = Some(Arc::clone(&arc));
                        arc
                    }
                    Err(err) => {
                        eprintln!(
                            "online_loop: patch spill file creation failed (ram_cached={}): {err}",
                            self.ram_cached_count
                        );
                        self.ram_cached_indices.push_front(evict_idx);
                        break;
                    }
                },
            };
            match spill.append_cloud(&in_ram) {
                Ok(slot) => {
                    self.keyframes[evict_idx].body_cloud = PatchCloud::Spilled(slot);
                    self.ram_cached_count = self.ram_cached_count.saturating_sub(1);
                    self.spilled_patches += 1;
                }
                Err(err) => {
                    eprintln!(
                        "online_loop: patch spill write failed for keyframe {evict_idx} (ram_cached={}): {err}",
                        self.ram_cached_count
                    );
                    self.ram_cached_indices.push_front(evict_idx);
                    break;
                }
            }
        }
    }

    fn load_keyframe_cloud(&self, index: usize) -> Result<Option<Arc<[LtMapOptPoint]>>, String> {
        let Some(kf) = self.keyframes.get(index) else {
            return Ok(None);
        };
        if !kf.body_cloud.is_retained() {
            return Ok(None);
        }
        kf.body_cloud.load(self.spill.as_deref()).map(Some)
    }

    fn configure(&mut self, cfg: OnlineMappingConfig) -> Result<(), String> {
        self.backend
            .configure(cfg.online_config)
            .map_err(|e| e.to_owned())?;
        self.preview
            .reset(cfg.preview_voxel_m, cfg.preview_max_points)
            .map_err(|e| e.to_owned())?;
        self.cfg = cfg;
        self.clear_records();
        Ok(())
    }

    fn reset(&mut self) {
        self.backend.reset();
        let _ = self
            .preview
            .reset(self.cfg.preview_voxel_m, self.cfg.preview_max_points);
        self.clear_records();
    }

    fn clear_records(&mut self) {
        self.keyframes.clear();
        self.loop_results.clear();
        self.session_epoch = self.session_epoch.saturating_add(1);
        self.revision = 0;
        self.rejected_keyframes = 0;
        self.dropped_frames = 0;
        self.optimizations = 0;
        self.optimization_failures = 0;
        self.next_patch_idx = 0;
        self.patch_stride = 1;
        self.retained_patches = 0;
        self.ram_cached_indices.clear();
        self.ram_cached_count = 0;
        self.spilled_patches = 0;
        self.spill = None;
        self.stamp_offset_s = 0.0;
        self.needs_stamp_rebase = false;
    }

    fn effective_stamp_s(&self, raw_stamp_s: f64) -> f64 {
        if self.needs_stamp_rebase {
            if let Some(last) = self.keyframes.last() {
                if raw_stamp_s <= last.stamp_s {
                    return last.stamp_s + 0.1;
                }
            }
            return raw_stamp_s;
        }
        raw_stamp_s + self.stamp_offset_s
    }

    fn should_accept_keyframe(
        &self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        force: bool,
    ) -> bool {
        if !self.cfg.enabled {
            return false;
        }
        let Some(last) = self.keyframes.last() else {
            return true;
        };
        if !stamp_s.is_finite() {
            return false;
        }
        let eff_stamp = self.effective_stamp_s(stamp_s);
        if eff_stamp <= last.stamp_s {
            return false;
        }
        if force {
            return true;
        }
        keyframe_motion_due(
            last.raw_odom,
            pose_to_opt(odom_pose),
            eff_stamp - last.stamp_s,
            &self.cfg,
        )
    }

    fn append_keyframe(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        body_points: &[PointXyzit],
        relocalized: bool,
        gnss_prior: Option<OnlineGnssPrior>,
    ) -> Result<LtMapOptOnlineLoopResult, String> {
        let raw_cloud: Vec<LtMapOptPoint> = body_points
            .iter()
            .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .map(|p| LtMapOptPoint {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: p.intensity,
            })
            .collect();
        if raw_cloud.is_empty() {
            self.rejected_keyframes += 1;
            return Err("empty_keyframe_cloud".to_owned());
        }
        let body_cloud: Arc<[LtMapOptPoint]> = if self.cfg.patch_voxel_m > 0.0 {
            voxel_downsample(&raw_cloud, self.cfg.patch_voxel_m, self.cfg.patch_max_points).into()
        } else {
            raw_cloud.into()
        };
        let odom_opt = pose_to_opt(odom_pose);
        let initial_map_opt = initial_map_pose.map(pose_to_opt);
        if self.needs_stamp_rebase {
            if let Some(last) = self.keyframes.last() {
                self.stamp_offset_s = if stamp_s <= last.stamp_s {
                    (last.stamp_s - stamp_s) + 0.1
                } else {
                    0.0
                };
            } else {
                self.stamp_offset_s = 0.0;
            }
            self.needs_stamp_rebase = false;
        }
        let adj_stamp_s = stamp_s + self.stamp_offset_s;
        let loops_before = self.backend.loops();
        let loop_res = match self.backend.append_anchored(
            adj_stamp_s,
            odom_opt,
            initial_map_opt,
            &body_cloud,
            relocalized,
            None,
        ) {
            Ok(res) => res,
            Err(err) => {
                self.rejected_keyframes += 1;
                self.optimization_failures += 1;
                return Err(err.to_owned());
            }
        };

        let index = self.keyframes.len();
        let patch_num = self.next_patch_idx.max(index);
        self.next_patch_idx = patch_num + 1;
        let patch_name = format!("patch_{patch_num:06}.pcd");
        let stored_cloud = self.store_patch_cloud(index, Arc::clone(&body_cloud));
        self.keyframes.push(KeyframeRecord {
            stamp_s: adj_stamp_s,
            patch_name,
            raw_odom: odom_opt,
            body_cloud: stored_cloud,
        });
        self.spill_excess_ram_clouds();

        let target_frames = self
            .backend
            .record_target_frames(index)
            .map(|s| s.to_vec())
            .unwrap_or_default();
        self.loop_results.push((loop_res, target_frames));

        let loop_accepted = self.backend.loops() > loops_before || loop_res.accepted != 0;
        let gnss_optimized = gnss_prior.is_some_and(|gp| {
            self.backend.attach_gnss_prior(
                index,
                gp.map_pos,
                gp.pos_std_xy_m,
                gp.pos_std_z_m,
                gp.map_yaw,
            )
        });
        let window_ba_optimized = !loop_accepted
            && !gnss_optimized
            && self.backend.run_local_window_ba();
        if loop_accepted || gnss_optimized || window_ba_optimized {
            self.optimizations += 1;
            self.rebuild_preview();
        } else if let Some(&pose) = self.backend.poses().last() {
            self.preview.add_transformed_points(&body_cloud, pose);
        }
        self.revision += 1;
        Ok(loop_res)
    }

    fn rebuild_preview(&mut self) {
        let voxel_m = self.preview.resolution_m().max(self.cfg.preview_voxel_m);
        let _ = self.preview.reset(voxel_m, self.cfg.preview_max_points);
        let poses = self.backend.poses();
        let mut filtered_buf = Vec::new();
        for (idx, (kf, &pose)) in self.keyframes.iter().zip(poses.iter()).enumerate() {
            if self.backend.copy_frame_filtered(idx, &mut filtered_buf) {
                self.preview.add_transformed_points(&filtered_buf, pose);
            } else if let Ok(cloud) = kf.body_cloud.load(self.spill.as_deref()) {
                if !cloud.is_empty() {
                    self.preview.add_transformed_points(&cloud, pose);
                }
            }
        }
    }

    fn latest_map_odom(&self) -> Option<Pose3d> {
        let last_kf = self.keyframes.last()?;
        let &opt_pose = self.backend.poses().last()?;
        Some(opt_to_pose(compose_pose(opt_pose, inverse_pose(last_kf.raw_odom))))
    }

    fn optimized_poses(&self) -> Vec<Pose3d> {
        self.backend.poses().iter().copied().map(opt_to_pose).collect()
    }

    /// Encodes a single body-frame quantized keyframe chunk (`KFC1`, 52-byte aligned header
    /// + `6 * N` bytes of `i16` XYZ at `ONLINE_BODY_QUANT_STEP_M`) sent once per keyframe.
    fn encode_keyframe_chunk(&self, kf_id: usize) -> Option<Vec<u8>> {
        let &pose = self.backend.poses().get(kf_id)?;
        let mut pts = Vec::new();
        if !self.backend.copy_frame_quantized_xyz(kf_id, &mut pts) {
            return None;
        }
        let scale = lingtu_map_opt_core::online_backend::ONLINE_BODY_QUANT_STEP_M;
        let mut buf = Vec::with_capacity(52 + pts.len() * 6);
        buf.extend_from_slice(&KFC1_MAGIC.to_le_bytes());
        buf.extend_from_slice(&self.session_epoch.to_le_bytes());
        buf.extend_from_slice(&(kf_id as u32).to_le_bytes());
        buf.extend_from_slice(&(pts.len() as u32).to_le_bytes());
        buf.extend_from_slice(&scale.to_le_bytes());
        for f in [
            pose.x as f32,
            pose.y as f32,
            pose.z as f32,
            pose.qx as f32,
            pose.qy as f32,
            pose.qz as f32,
            pose.qw as f32,
        ] {
            buf.extend_from_slice(&f.to_le_bytes());
        }
        for [qx, qy, qz] in pts {
            buf.extend_from_slice(&qx.to_le_bytes());
            buf.extend_from_slice(&qy.to_le_bytes());
            buf.extend_from_slice(&qz.to_le_bytes());
        }
        Some(buf)
    }

    /// Encodes the compact pose-graph table (`PGT1`, 32-byte header + `32 * N` bytes) for
    /// zero-VBO-reupload WebGL keyframe deformation on loop closure / GNSS PGO updates.
    fn encode_pose_graph_table(&self) -> Vec<u8> {
        let poses = self.backend.poses();
        let mut buf = Vec::with_capacity(32 + poses.len() * 32);
        buf.extend_from_slice(&PGT1_MAGIC.to_le_bytes());
        buf.extend_from_slice(&self.session_epoch.to_le_bytes());
        buf.extend_from_slice(&self.revision.to_le_bytes());
        buf.extend_from_slice(&(self.backend.loops() as u32).to_le_bytes());
        buf.extend_from_slice(&(self.optimizations as u32).to_le_bytes());
        buf.extend_from_slice(&(poses.len() as u32).to_le_bytes());
        for (kf_id, pose) in poses.iter().enumerate() {
            buf.extend_from_slice(&(kf_id as u32).to_le_bytes());
            for f in [
                pose.x as f32,
                pose.y as f32,
                pose.z as f32,
                pose.qx as f32,
                pose.qy as f32,
                pose.qz as f32,
                pose.qw as f32,
            ] {
                buf.extend_from_slice(&f.to_le_bytes());
            }
        }
        buf
    }

    fn preview_cloud(&self, stamp_s: f64, frame_id: &str) -> Cloud {
        let count = self.preview.len();
        let mut buf = vec![LtMapOptPoint::default(); count];
        let copied = self.preview.copy_points_into(&mut buf).unwrap_or(0);
        buf.truncate(copied);
        let points = buf
            .into_iter()
            .map(|p| PointXyzit {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: p.intensity,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            })
            .collect();
        Cloud {
            stamp_s,
            frame_id: frame_id.to_owned(),
            points,
        }
    }

    fn summary(&self, busy: bool, extra_dropped: usize) -> OnlineLoopSummary {
        let state = if !self.cfg.enabled {
            "disabled"
        } else if self.keyframes.is_empty() {
            "idle"
        } else {
            "active"
        };
        let patch_point_bytes: usize = self
            .keyframes
            .iter()
            .map(|k| k.body_cloud.ram_point_bytes())
            .sum();
        OnlineLoopSummary {
            revision: self.revision,
            keyframes: self.keyframes.len(),
            registered_keyframes: self.backend.poses().len(),
            retained_patches: self.retained_patches,
            spilled_patches: self.spilled_patches,
            max_patch_snapshots: self.cfg.max_patch_snapshots,
            patch_point_bytes,
            filtered_point_bytes: self.backend.filtered_point_bytes(),
            rejected_keyframes: self.rejected_keyframes,
            dropped_frames: self.dropped_frames + extra_dropped,
            loops: self.backend.loops(),
            optimizations: self.optimizations,
            optimization_failures: self.optimization_failures,
            busy,
            state: state.to_owned(),
            latest_map_odom: self.latest_map_odom(),
        }
    }

    fn snapshot_for_save(&self) -> SaveArchiveSnapshot {
        // Cloning `KeyframeRecord` is O(keyframes) (Arc refcount bump or Copy SpillSlot).
        // Reserve `patch_complete = false` for actual post-admission dropped, evicted, or failed patches.
        let post_admission_dropped = self.dropped_frames.saturating_add(self.rejected_keyframes);
        SaveArchiveSnapshot {
            keyframes: self.keyframes.clone(),
            opt_poses: self.backend.poses().to_vec(),
            loop_results: self.loop_results.clone(),
            accepted_loops: self.backend.loops(),
            optimizations: self.optimizations,
            graph_error: self.backend.error(),
            filtered_point_bytes: self.backend.filtered_point_bytes(),
            dropped_frames: post_admission_dropped,
            patch_complete: post_admission_dropped == 0 && self.patch_stride == 1,
            spill: self.spill.clone(),
        }
    }

    fn restore_archive(&mut self, map_dir: &Path) -> Result<usize, String> {
        let poses_path = map_dir.join("poses.txt");
        let patches_dir = map_dir.join("patches");
        let keyframes = read_poses(&poses_path)?;
        let raw_keyframes = read_poses(&map_dir.join("poses.raw.txt")).ok();
        let timestamps = load_keyframe_timestamps(&map_dir.join("keyframes.timestamps.txt"));

        self.reset();
        let mut last_stamp_s = 0.0_f64;
        for (idx, kf) in keyframes.iter().enumerate() {
            let patch_path = patches_dir.join(&kf.patch_name);
            let cloud = read_point_cloud(&patch_path)?;
            if cloud.is_empty() {
                continue;
            }
            let restored_idx = self.keyframes.len();
            let raw_stamp = timestamps
                .get(idx)
                .copied()
                .filter(|t| t.is_finite())
                .unwrap_or((idx + 1) as f64);
            let stamp_s = if restored_idx > 0 && raw_stamp <= last_stamp_s {
                last_stamp_s + 0.1
            } else {
                raw_stamp
            };
            last_stamp_s = stamp_s;
            let raw_odom = raw_keyframes
                .as_ref()
                .and_then(|v| v.get(idx))
                .map(|r| r.pose)
                .unwrap_or(kf.pose);

            let archived_rec = LtMapOptOnlineLoopResult {
                current: restored_idx,
                stamp_s,
                previous: -1,
                accepted: 0,
                ..LtMapOptOnlineLoopResult::default()
            };
            let res = self
                .backend
                .append_anchored(
                    stamp_s,
                    kf.pose,
                    None,
                    &cloud,
                    false,
                    Some((&archived_rec, &[])),
                )
                .map_err(|e| format!("restore_append_failed: {e}"))?;
            let target_frames = self
                .backend
                .record_target_frames(restored_idx)
                .map(|s| s.to_vec())
                .unwrap_or_default();
            if let Some(num) = parse_patch_number(&kf.patch_name) {
                self.next_patch_idx = self.next_patch_idx.max(num + 1);
            }
            let stored_cloud = self.store_patch_cloud(restored_idx, cloud.into());
            self.keyframes.push(KeyframeRecord {
                stamp_s,
                patch_name: kf.patch_name.clone(),
                raw_odom,
                body_cloud: stored_cloud,
            });
            self.spill_excess_ram_clouds();
            self.loop_results.push((res, target_frames));
        }
        self.next_patch_idx = self.next_patch_idx.max(self.keyframes.len());
        self.needs_stamp_rebase = !self.keyframes.is_empty();
        self.rebuild_preview();
        self.revision += 1;
        Ok(self.keyframes.len())
    }
}

struct QueuedAppend {
    stamp_s: f64,
    odom_pose: Pose3d,
    initial_map_pose: Option<Pose3d>,
    cloud: Arc<Cloud>,
    relocalized: bool,
    gnss_prior: Option<OnlineGnssPrior>,
}

enum WorkerCmd {
    Wake,
    Snapshot(mpsc::Sender<SaveArchiveSnapshot>),
    OptimizedPoses(mpsc::Sender<Vec<Pose3d>>),
    LoadCloud(usize, mpsc::Sender<Result<Option<Arc<[LtMapOptPoint]>>, String>>),
    Flush(mpsc::Sender<()>),
    Shutdown,
}

#[derive(Clone, Default)]
struct PublishedAsyncState {
    summary: OnlineLoopSummary,
    preview: Option<Arc<Cloud>>,
    pending_kf_chunks: VecDeque<Vec<u8>>,
    pending_pose_table: Option<Vec<u8>>,
}

struct OnlineLoopWorker {
    tx: mpsc::SyncSender<WorkerCmd>,
    handle: Option<JoinHandle<OnlineLoopCore>>,
    published: Arc<Mutex<PublishedAsyncState>>,
    in_flight: Arc<AtomicUsize>,
    dropped_async: Arc<AtomicUsize>,
    pending_discontinuity: Arc<AtomicBool>,
    append_queue: Arc<Mutex<VecDeque<QueuedAppend>>>,
    map_frame: String,
}

const ASYNC_WORKER_QUEUE_CAP: usize = 16;
const ASYNC_FORCED_QUEUE_CAP: usize = 64;
const ASYNC_PREVIEW_MIN_INTERVAL: Duration = Duration::from_millis(800);
const MAX_PENDING_KF_CHUNKS: usize = 512;

impl OnlineLoopWorker {
    fn spawn(core: OnlineLoopCore, map_frame: String) -> Self {
        let mut initial_chunks = VecDeque::new();
        for i in 0..core.keyframes.len() {
            if let Some(chunk) = core.encode_keyframe_chunk(i) {
                if initial_chunks.len() >= MAX_PENDING_KF_CHUNKS {
                    initial_chunks.pop_front();
                }
                initial_chunks.push_back(chunk);
            }
        }
        let initial_pub = PublishedAsyncState {
            summary: core.summary(false, 0),
            preview: if core.keyframes.is_empty() {
                None
            } else {
                let ts = core.keyframes.last().map(|k| k.stamp_s).unwrap_or(0.0);
                Some(Arc::new(core.preview_cloud(ts, &map_frame)))
            },
            pending_kf_chunks: initial_chunks,
            pending_pose_table: Some(core.encode_pose_graph_table()),
        };
        let published = Arc::new(Mutex::new(initial_pub));
        let in_flight = Arc::new(AtomicUsize::new(0));
        let dropped_async = Arc::new(AtomicUsize::new(0));
        let pending_discontinuity = Arc::new(AtomicBool::new(false));
        let append_queue: Arc<Mutex<VecDeque<QueuedAppend>>> =
            Arc::new(Mutex::new(VecDeque::with_capacity(ASYNC_WORKER_QUEUE_CAP)));
        let (tx, rx) = mpsc::sync_channel::<WorkerCmd>(ASYNC_WORKER_QUEUE_CAP);

        let pub_w = Arc::clone(&published);
        let inflight_w = Arc::clone(&in_flight);
        let dropped_w = Arc::clone(&dropped_async);
        let discont_w = Arc::clone(&pending_discontinuity);
        let queue_w = Arc::clone(&append_queue);
        let frame_w = map_frame.clone();
        let handle = thread::Builder::new()
            .name("lt-online-loop".to_owned())
            .spawn(move || {
                let mut core = core;
                let mut last_preview_at: Option<Instant> = None;
                let mut last_preview_optimizations = core.optimizations;
                let run_append = |core: &mut OnlineLoopCore,
                                  last_preview_at: &mut Option<Instant>,
                                  last_preview_optimizations: &mut usize,
                                  stamp_s: f64,
                                  odom_pose: &Pose3d,
                                  initial_map_pose: Option<&Pose3d>,
                                  cloud: &Cloud,
                                  relocalized: bool,
                                  gnss_prior: Option<OnlineGnssPrior>| {
                    if discont_w.swap(false, Ordering::AcqRel) {
                        core.needs_stamp_rebase = true;
                    }
                    let prev_kf_len = core.keyframes.len();
                    let _ = core.append_keyframe(
                        stamp_s,
                        odom_pose,
                        initial_map_pose,
                        &cloud.points,
                        relocalized,
                        gnss_prior,
                    );
                    let new_chunk = if core.keyframes.len() > prev_kf_len {
                        core.encode_keyframe_chunk(core.keyframes.len() - 1)
                    } else {
                        None
                    };
                    let remaining =
                        inflight_w.fetch_sub(1, Ordering::AcqRel).saturating_sub(1);
                    let dropped = dropped_w.load(Ordering::Relaxed);
                    let summary = core.summary(remaining > 0, dropped);
                    let loop_optimized = core.optimizations > *last_preview_optimizations;
                    let preview_due = loop_optimized
                        || last_preview_at
                            .is_none_or(|t| t.elapsed() >= ASYNC_PREVIEW_MIN_INTERVAL);
                    let new_pose_table = if loop_optimized || preview_due || new_chunk.is_some() {
                        Some(core.encode_pose_graph_table())
                    } else {
                        None
                    };
                    let new_preview = if core.keyframes.is_empty() {
                        Some(None)
                    } else if preview_due {
                        *last_preview_at = Some(Instant::now());
                        *last_preview_optimizations = core.optimizations;
                        Some(Some(Arc::new(core.preview_cloud(stamp_s, &frame_w))))
                    } else {
                        None
                    };
                    if let Ok(mut g) = pub_w.lock() {
                        g.summary = summary;
                        if let Some(preview) = new_preview {
                            g.preview = preview;
                        }
                        if let Some(chunk) = new_chunk {
                            if g.pending_kf_chunks.len() >= MAX_PENDING_KF_CHUNKS {
                                g.pending_kf_chunks.pop_front();
                            }
                            g.pending_kf_chunks.push_back(chunk);
                        }
                        if let Some(pt) = new_pose_table {
                            g.pending_pose_table = Some(pt);
                        }
                    }
                };
                while let Ok(cmd) = rx.recv() {
                    while let Some(item) = queue_w.lock().ok().and_then(|mut q| q.pop_front()) {
                        run_append(
                            &mut core,
                            &mut last_preview_at,
                            &mut last_preview_optimizations,
                            item.stamp_s,
                            &item.odom_pose,
                            item.initial_map_pose.as_ref(),
                            &item.cloud,
                            item.relocalized,
                            item.gnss_prior,
                        );
                    }
                    match cmd {
                        WorkerCmd::Wake => {}
                        WorkerCmd::Snapshot(reply) => {
                            let _ = reply.send(core.snapshot_for_save());
                        }
                        WorkerCmd::OptimizedPoses(reply) => {
                            let _ = reply.send(core.optimized_poses());
                        }
                        WorkerCmd::LoadCloud(index, reply) => {
                            let _ = reply.send(core.load_keyframe_cloud(index));
                        }
                        WorkerCmd::Flush(reply) => {
                            let dropped = dropped_w.load(Ordering::Relaxed);
                            let summary = core.summary(false, dropped);
                            let preview = if core.keyframes.is_empty() {
                                None
                            } else {
                                last_preview_at = Some(Instant::now());
                                last_preview_optimizations = core.optimizations;
                                let ts = core.keyframes.last().map(|k| k.stamp_s).unwrap_or(0.0);
                                Some(Arc::new(core.preview_cloud(ts, &frame_w)))
                            };
                            if let Ok(mut g) = pub_w.lock() {
                                g.summary = summary;
                                g.preview = preview;
                            }
                            let _ = reply.send(());
                        }
                        WorkerCmd::Shutdown => break,
                    }
                }
                core
            })
            .expect("spawn online loop worker");

        Self {
            tx,
            handle: Some(handle),
            published,
            in_flight,
            dropped_async,
            pending_discontinuity,
            append_queue,
            map_frame,
        }
    }

    fn stop(mut self) -> OnlineLoopCore {
        let _ = self.tx.send(WorkerCmd::Shutdown);
        self.handle
            .take()
            .expect("worker handle missing")
            .join()
            .expect("online loop worker panicked")
    }
}

enum PendingSaveSnapshotInner {
    Ready(SaveArchiveSnapshot),
    Queued {
        rx: mpsc::Receiver<SaveArchiveSnapshot>,
    },
    DeferredSend {
        tx: mpsc::SyncSender<WorkerCmd>,
        cmd: WorkerCmd,
        rx: mpsc::Receiver<SaveArchiveSnapshot>,
    },
}

/// Non-blocking save snapshot handle resolved on the spawned save thread so the
/// 50 Hz `slamd` loop never stalls behind in-flight `lt-online-loop` PGO/ICP work.
pub struct PendingSaveSnapshot {
    inner: PendingSaveSnapshotInner,
}

impl PendingSaveSnapshot {
    pub fn recv(self) -> SaveArchiveSnapshot {
        match self.inner {
            PendingSaveSnapshotInner::Ready(snap) => snap,
            PendingSaveSnapshotInner::Queued { rx } => {
                rx.recv().ok().unwrap_or_else(SaveArchiveSnapshot::empty)
            }
            PendingSaveSnapshotInner::DeferredSend { tx, cmd, rx } => {
                if tx.send(cmd).is_err() {
                    return SaveArchiveSnapshot::empty();
                }
                rx.recv().ok().unwrap_or_else(SaveArchiveSnapshot::empty)
            }
        }
    }
}

pub struct OnlineLoopBackend {
    cfg: OnlineMappingConfig,
    sync_core: Option<OnlineLoopCore>,
    worker: Option<OnlineLoopWorker>,
    last_submitted_stamp_s: Option<f64>,
    last_submitted_odom: Option<LtMapOptPose>,
    local_stamp_offset_s: f64,
    local_needs_rebase: bool,
    last_polled_revision: u64,
    sync_sent_session_epoch: u64,
    sync_sent_kf_count: usize,
    sync_sent_revision: u64,
}

impl Drop for OnlineLoopBackend {
    fn drop(&mut self) {
        if let Some(worker) = self.worker.take() {
            let core = worker.stop();
            self.sync_core = Some(core);
        }
    }
}

impl OnlineLoopBackend {
    pub fn new(cfg: OnlineMappingConfig) -> Result<Self, String> {
        let core = OnlineLoopCore::new(cfg.clone())?;
        Ok(Self {
            cfg,
            sync_core: Some(core),
            worker: None,
            last_submitted_stamp_s: None,
            last_submitted_odom: None,
            local_stamp_offset_s: 0.0,
            local_needs_rebase: false,
            last_polled_revision: 0,
            sync_sent_session_epoch: 0,
            sync_sent_kf_count: 0,
            sync_sent_revision: 0,
        })
    }

    /// Moves loop-closure ICP/PGO and preview updates onto a dedicated background thread
    /// fed by a bounded channel so the LiDAR sensor thread never blocks.
    pub fn enable_async_worker(&mut self, map_frame: String) {
        if let Some(ref mut w) = self.worker {
            if w.map_frame == map_frame {
                return;
            }
            let core = self.worker.take().unwrap().stop();
            self.sync_core = Some(core);
        }
        if let Some(core) = self.sync_core.take() {
            self.sync_tracking_from_core(&core);
            self.worker = Some(OnlineLoopWorker::spawn(core, map_frame));
        }
    }

    pub fn is_async_worker_enabled(&self) -> bool {
        self.worker.is_some()
    }

    fn sync_tracking_from_core(&mut self, core: &OnlineLoopCore) {
        if let Some(last) = core.keyframes.last() {
            self.last_submitted_stamp_s = Some(last.stamp_s);
            self.last_submitted_odom = Some(last.raw_odom);
        } else {
            self.last_submitted_stamp_s = None;
            self.last_submitted_odom = None;
        }
        self.local_stamp_offset_s = core.stamp_offset_s;
        self.local_needs_rebase = core.needs_stamp_rebase;
        self.last_polled_revision = core.revision;
    }

    fn with_core_mut<R>(&mut self, f: impl FnOnce(&mut OnlineLoopCore) -> R) -> R {
        if let Some(worker) = self.worker.take() {
            let frame = worker.map_frame.clone();
            let mut core = worker.stop();
            let res = f(&mut core);
            self.sync_tracking_from_core(&core);
            self.worker = Some(OnlineLoopWorker::spawn(core, frame));
            res
        } else {
            let core = self.sync_core.as_mut().expect("sync_core present");
            let res = f(core);
            let last = core.keyframes.last().map(|k| (k.stamp_s, k.raw_odom));
            let offset = core.stamp_offset_s;
            let rebase = core.needs_stamp_rebase;
            let rev = core.revision;
            if let Some((ts, odom)) = last {
                self.last_submitted_stamp_s = Some(ts);
                self.last_submitted_odom = Some(odom);
            } else {
                self.last_submitted_stamp_s = None;
                self.last_submitted_odom = None;
            }
            self.local_stamp_offset_s = offset;
            self.local_needs_rebase = rebase;
            self.last_polled_revision = rev;
            res
        }
    }

    pub fn flush_worker(&self) {
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::Flush(tx)).is_ok() {
                let _ = rx.recv();
            }
        }
    }

    pub fn config(&self) -> &OnlineMappingConfig {
        &self.cfg
    }

    pub fn configure(&mut self, cfg: OnlineMappingConfig) -> Result<(), String> {
        let cfg_clone = cfg.clone();
        self.with_core_mut(|core| core.configure(cfg_clone))?;
        self.cfg = cfg;
        Ok(())
    }

    pub fn reset(&mut self) {
        self.with_core_mut(|core| core.reset());
    }

    /// Marks an upstream sensor time discontinuity so the next keyframe rebases
    /// timestamps monotonically without wiping accumulated mapping history.
    pub fn mark_session_discontinuity(&mut self) {
        self.local_needs_rebase = true;
        if let Some(ref mut core) = self.sync_core {
            core.needs_stamp_rebase = true;
        } else if let Some(ref worker) = self.worker {
            worker.pending_discontinuity.store(true, Ordering::Release);
        }
    }

    pub fn should_accept_keyframe(
        &self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        force: bool,
    ) -> bool {
        if let Some(ref core) = self.sync_core {
            return core.should_accept_keyframe(stamp_s, odom_pose, force);
        }
        if !self.cfg.enabled {
            return false;
        }
        let (Some(last_stamp), Some(last_odom)) =
            (self.last_submitted_stamp_s, self.last_submitted_odom)
        else {
            return true;
        };
        if !stamp_s.is_finite() {
            return false;
        }
        let eff_stamp = if self.local_needs_rebase {
            if stamp_s <= last_stamp {
                last_stamp + 0.1
            } else {
                stamp_s
            }
        } else {
            stamp_s + self.local_stamp_offset_s
        };
        if eff_stamp <= last_stamp {
            return false;
        }
        if force {
            return true;
        }
        keyframe_motion_due(
            last_odom,
            pose_to_opt(odom_pose),
            eff_stamp - last_stamp,
            &self.cfg,
        )
    }

    /// Non-blocking submission for real-time LiDAR threads when async worker is active.
    /// Returns `true` if accepted into the bounded worker queue; drops cleanly if overloaded.
    pub fn submit_keyframe_async(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        cloud: Arc<Cloud>,
        relocalized: bool,
        force: bool,
    ) -> bool {
        self.submit_keyframe_with_gnss_async(
            stamp_s,
            odom_pose,
            initial_map_pose,
            cloud,
            relocalized,
            force,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_keyframe_with_gnss_async(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        cloud: Arc<Cloud>,
        relocalized: bool,
        force: bool,
        gnss_prior: Option<OnlineGnssPrior>,
    ) -> bool {
        let Some(ref worker) = self.worker else {
            return self
                .append_keyframe_with_gnss(
                    stamp_s,
                    odom_pose,
                    initial_map_pose,
                    &cloud.points,
                    relocalized,
                    gnss_prior,
                )
                .is_ok();
        };
        // Single chronological FIFO queue guarantees monotonic keyframe order and
        // never blocks the 50 Hz sensor thread even when `force == true`.
        let mut accounted_in_flight = false;
        let sent = if let Ok(mut q) = worker.append_queue.lock() {
            if !force && q.len() >= ASYNC_WORKER_QUEUE_CAP {
                worker.dropped_async.fetch_add(1, Ordering::Relaxed);
                false
            } else {
                if q.len() >= ASYNC_FORCED_QUEUE_CAP {
                    let _ = q.pop_front();
                    worker.dropped_async.fetch_add(1, Ordering::Relaxed);
                    accounted_in_flight = true;
                }
                q.push_back(QueuedAppend {
                    stamp_s,
                    odom_pose: *odom_pose,
                    initial_map_pose: initial_map_pose.copied(),
                    cloud,
                    relocalized,
                    gnss_prior,
                });
                drop(q);
                match worker.tx.try_send(WorkerCmd::Wake) {
                    Ok(()) | Err(mpsc::TrySendError::Full(_)) => true,
                    Err(mpsc::TrySendError::Disconnected(_)) => false,
                }
            }
        } else {
            false
        };
        if sent {
            if !accounted_in_flight {
                worker.in_flight.fetch_add(1, Ordering::AcqRel);
            }
            let adj_stamp = if self.local_needs_rebase {
                let off = match self.last_submitted_stamp_s {
                    Some(last) if stamp_s <= last => (last - stamp_s) + 0.1,
                    _ => 0.0,
                };
                self.local_stamp_offset_s = off;
                self.local_needs_rebase = false;
                stamp_s + off
            } else {
                stamp_s + self.local_stamp_offset_s
            };
            self.last_submitted_stamp_s = Some(adj_stamp);
            self.last_submitted_odom = Some(pose_to_opt(odom_pose));
        }
        sent
    }

    /// Non-blocking poll returning newly published `(summary, preview_cloud)` when the worker advances.
    pub fn poll_async_update(&mut self) -> Option<(OnlineLoopSummary, Option<Arc<Cloud>>)> {
        let worker = self.worker.as_ref()?;
        let guard = worker.published.lock().ok()?;
        if guard.summary.revision <= self.last_polled_revision {
            return None;
        }
        self.last_polled_revision = guard.summary.revision;
        let mut sum = guard.summary.clone();
        sum.busy = worker.in_flight.load(Ordering::Acquire) > 0;
        sum.dropped_frames = sum
            .dropped_frames
            .max(worker.dropped_async.load(Ordering::Relaxed));
        Some((sum, guard.preview.clone()))
    }

    /// Appends a body-frame scan keyframe to the incremental pose graph and preview grid.
    /// `odom_pose` must be the raw frontend `odom`-frame body pose; when anchoring after
    /// relocalization or `restore_mapping`, supply the resolved `map`-frame pose in
    /// `initial_map_pose` so `latest_map_odom()` stays consistent.
    pub fn append_keyframe(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        body_points: &[PointXyzit],
        relocalized: bool,
    ) -> Result<LtMapOptOnlineLoopResult, String> {
        self.append_keyframe_with_gnss(
            stamp_s,
            odom_pose,
            initial_map_pose,
            body_points,
            relocalized,
            None,
        )
    }

    pub fn append_keyframe_with_gnss(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        body_points: &[PointXyzit],
        relocalized: bool,
        gnss_prior: Option<OnlineGnssPrior>,
    ) -> Result<LtMapOptOnlineLoopResult, String> {
        self.with_core_mut(|core| {
            core.append_keyframe(
                stamp_s,
                odom_pose,
                initial_map_pose,
                body_points,
                relocalized,
                gnss_prior,
            )
        })
    }

    pub fn has_submitted_keyframe(&self) -> bool {
        if let Some(ref core) = self.sync_core {
            return !core.keyframes.is_empty();
        }
        self.last_submitted_stamp_s.is_some()
    }

    pub fn keyframe_count(&self) -> usize {
        if let Some(ref core) = self.sync_core {
            return core.keyframes.len();
        }
        if let Some(ref worker) = self.worker {
            if let Ok(g) = worker.published.lock() {
                return g.summary.keyframes;
            }
        }
        0
    }

    pub fn latest_map_odom(&self) -> Option<Pose3d> {
        if let Some(ref core) = self.sync_core {
            return core.latest_map_odom();
        }
        self.worker
            .as_ref()
            .and_then(|w| w.published.lock().ok())
            .and_then(|g| g.summary.latest_map_odom)
    }

    pub fn optimized_poses(&self) -> Vec<Pose3d> {
        if let Some(ref core) = self.sync_core {
            return core.optimized_poses();
        }
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::OptimizedPoses(tx)).is_ok() {
                return rx.recv().unwrap_or_default();
            }
        }
        Vec::new()
    }

    /// Reads back a retained body-frame keyframe cloud on demand (from RAM cache or disk spill).
    pub fn load_keyframe_cloud(&self, index: usize) -> Result<Option<Arc<[LtMapOptPoint]>>, String> {
        if let Some(ref core) = self.sync_core {
            return core.load_keyframe_cloud(index);
        }
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::LoadCloud(index, tx)).is_ok() {
                return rx
                    .recv()
                    .map_err(|_| "online loop worker disconnected".to_owned())?;
            }
        }
        Ok(None)
    }

    pub fn preview_cloud(&self, stamp_s: f64, frame_id: &str) -> Cloud {
        if let Some(ref core) = self.sync_core {
            return core.preview_cloud(stamp_s, frame_id);
        }
        if let Some(ref worker) = self.worker {
            if let Ok(g) = worker.published.lock() {
                if let Some(ref cloud) = g.preview {
                    return (**cloud).clone();
                }
            }
        }
        Cloud {
            stamp_s,
            frame_id: frame_id.to_owned(),
            points: Vec::new(),
        }
    }

    pub fn summary(&self) -> OnlineLoopSummary {
        if let Some(ref core) = self.sync_core {
            return core.summary(false, 0);
        }
        if let Some(ref worker) = self.worker {
            if let Ok(g) = worker.published.lock() {
                let mut sum = g.summary.clone();
                sum.busy = worker.in_flight.load(Ordering::Acquire) > 0;
                sum.dropped_frames = sum
                    .dropped_frames
                    .max(worker.dropped_async.load(Ordering::Relaxed));
                return sum;
            }
        }
        OnlineLoopSummary::default()
    }

    pub fn filtered_point_bytes(&self) -> usize {
        if let Some(ref core) = self.sync_core {
            return core.backend.filtered_point_bytes();
        }
        self.summary().filtered_point_bytes
    }

    /// Drains newly encoded `KFC1` keyframe chunks and any updated `PGT1` pose-graph table
    /// for zero-VBO-reupload WebGL deformation. Safe & non-blocking in both sync and async modes.
    pub fn drain_keyframe_map_updates(&mut self) -> (Vec<Vec<u8>>, Option<Vec<u8>>) {
        if let Some(ref worker) = self.worker {
            if let Ok(mut g) = worker.published.lock() {
                let chunks: Vec<Vec<u8>> = g.pending_kf_chunks.drain(..).collect();
                let pose_table = g.pending_pose_table.take();
                return (chunks, pose_table);
            }
            return (Vec::new(), None);
        }
        if let Some(ref core) = self.sync_core {
            let mut chunks = Vec::new();
            let epoch_changed = core.session_epoch != self.sync_sent_session_epoch;
            if epoch_changed {
                self.sync_sent_session_epoch = core.session_epoch;
                self.sync_sent_kf_count = 0;
                self.sync_sent_revision = u64::MAX;
            }
            let total = core.keyframes.len();
            while self.sync_sent_kf_count < total {
                if let Some(c) = core.encode_keyframe_chunk(self.sync_sent_kf_count) {
                    chunks.push(c);
                }
                self.sync_sent_kf_count += 1;
            }
            let pose_table = if epoch_changed || core.revision != self.sync_sent_revision {
                self.sync_sent_revision = core.revision;
                Some(core.encode_pose_graph_table())
            } else {
                None
            };
            return (chunks, pose_table);
        }
        (Vec::new(), None)
    }

    /// Enqueues a save-snapshot request without blocking on `lt-online-loop`; resolve
    /// via `PendingSaveSnapshot::recv()` on the background save worker thread.
    pub fn request_snapshot_for_save(&self) -> PendingSaveSnapshot {
        if let Some(ref core) = self.sync_core {
            return PendingSaveSnapshot {
                inner: PendingSaveSnapshotInner::Ready(core.snapshot_for_save()),
            };
        }
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            match worker.tx.try_send(WorkerCmd::Snapshot(tx)) {
                Ok(()) => {
                    return PendingSaveSnapshot {
                        inner: PendingSaveSnapshotInner::Queued { rx },
                    };
                }
                Err(mpsc::TrySendError::Full(cmd)) => {
                    return PendingSaveSnapshot {
                        inner: PendingSaveSnapshotInner::DeferredSend {
                            tx: worker.tx.clone(),
                            cmd,
                            rx,
                        },
                    };
                }
                Err(mpsc::TrySendError::Disconnected(_)) => {}
            }
        }
        PendingSaveSnapshot {
            inner: PendingSaveSnapshotInner::Ready(SaveArchiveSnapshot::empty()),
        }
    }

    pub fn snapshot_for_save(&self) -> SaveArchiveSnapshot {
        if let Some(ref core) = self.sync_core {
            return core.snapshot_for_save();
        }
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::Snapshot(tx)).is_ok() {
                if let Ok(snap) = rx.recv() {
                    return snap;
                }
            }
        }
        SaveArchiveSnapshot::empty()
    }

    /// Writes `map.pcd`, `patches/*.pcd`, `poses.txt`, `poses.raw.txt`, `trajectory.txt`,
    /// `trajectory.raw.txt`, `keyframes.timestamps.txt`, `patch_bundle.manifest`,
    /// `scan_origin.txt`, `sam_loops.json`, `map_optimization.json`, and `mapping_state.yaml`.
    pub fn write_archive(
        &self,
        map_dir: &Path,
        fallback_cloud: &[LtMapOptPoint],
        lidar_origin_in_patch: [f64; 3],
    ) -> Result<usize, String> {
        let snap = self.snapshot_for_save();
        snap.write_to_dir(map_dir, fallback_cloud, lidar_origin_in_patch)
    }

    /// Restores a previously saved keyframe archive so online mapping can resume.
    pub fn restore_archive(&mut self, map_dir: &Path) -> Result<usize, String> {
        self.with_core_mut(|core| core.restore_archive(map_dir))
    }
}

fn parse_patch_number(name: &str) -> Option<usize> {
    let stem = name.strip_prefix("patch_")?.strip_suffix(".pcd")?;
    stem.parse::<usize>().ok()
}

#[allow(clippy::too_many_arguments)]
fn write_archive_parts(
    map_dir: &Path,
    keyframes: &[KeyframeRecord],
    opt_poses: &[LtMapOptPose],
    loop_results: &[(LtMapOptOnlineLoopResult, Vec<usize>)],
    accepted_loops: usize,
    optimizations: usize,
    graph_error: f64,
    filtered_point_bytes: usize,
    dropped_frames: usize,
    patch_complete: bool,
    spill: Option<&PatchSpillFile>,
    fallback_cloud: &[LtMapOptPoint],
    lidar_origin_in_patch: [f64; 3],
) -> Result<usize, String> {
    fs::create_dir_all(map_dir)
        .map_err(|e| format!("failed to create map directory {}: {e}", map_dir.display()))?;
    let patches_dir = map_dir.join("patches");
    fs::create_dir_all(&patches_dir)
        .map_err(|e| format!("failed to create patches dir: {e}"))?;

    let mut saved_records: Vec<&KeyframeRecord> = Vec::with_capacity(keyframes.len());
    let mut orig_to_saved: Vec<Option<usize>> = vec![None; keyframes.len()];
    let mut opt_keyframes = Vec::with_capacity(keyframes.len());
    let mut raw_keyframes = Vec::with_capacity(keyframes.len());
    let mut total_points = 0usize;
    let mut any_spilled = false;

    for (idx, kf) in keyframes.iter().enumerate() {
        if !kf.body_cloud.is_retained() || kf.body_cloud.point_count() == 0 {
            continue;
        }
        orig_to_saved[idx] = Some(saved_records.len());
        let opt_pose = opt_poses.get(idx).copied().unwrap_or(kf.raw_odom);
        saved_records.push(kf);
        opt_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose: opt_pose,
        });
        raw_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose: kf.raw_odom,
        });
        total_points += kf.body_cloud.point_count();
        any_spilled |= kf.body_cloud.is_spilled();
    }

    // Write `patches/*.pcd` (in parallel when >=4 keyframes, reading spilled clouds one at a time
    // to bound RAM). Stream `map.pcd` in parallel when all clouds are in RAM, or stream from
    // written patches after spill write so peak RAM stays O(1) for 2h / 12k-keyframe runs.
    let map_pcd_path = map_dir.join("map.pcd");
    if !opt_keyframes.is_empty() {
        let first_err: Mutex<Option<String>> = Mutex::new(None);
        let in_mem_clouds: Vec<(&[LtMapOptPoint], LtMapOptPose)> = if !any_spilled {
            saved_records
                .iter()
                .zip(opt_keyframes.iter())
                .filter_map(|(kf, okf)| kf.body_cloud.as_in_ram().map(|pts| (pts, okf.pose)))
                .collect()
        } else {
            Vec::new()
        };
        let hw = thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .max(1);
        let cap = 6usize.min(hw).max(1);
        let budget = std::env::var("LINGTU_MAP_OPT_THREADS")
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
            .unwrap_or_else(|| 2usize.clamp(1, cap));
        let patches_ref = &patches_dir;
        let err_ref = &first_err;
        let write_patches = move |slice: &[&KeyframeRecord]| {
            for kf in slice {
                if err_ref.lock().map(|g| g.is_some()).unwrap_or(true) {
                    return;
                }
                let res = kf
                    .body_cloud
                    .load(spill)
                    .and_then(|pts| write_pcd_binary(&patches_ref.join(&kf.patch_name), &pts));
                if let Err(e) = res {
                    if let Ok(mut g) = err_ref.lock() {
                        if g.is_none() {
                            *g = Some(e);
                        }
                    }
                    return;
                }
            }
        };
        if budget <= 1 {
            write_patches(&saved_records);
            if let Some(err) = first_err.into_inner().ok().flatten() {
                return Err(err);
            }
            if !any_spilled {
                write_transformed_clouds_pcd(&map_pcd_path, &in_mem_clouds)?;
            }
        } else {
            std::thread::scope(|s| {
                let map_h = (!any_spilled)
                    .then(|| s.spawn(|| write_transformed_clouds_pcd(&map_pcd_path, &in_mem_clouds)));
                let patch_budget = if map_h.is_some() { budget - 1 } else { budget };
                if saved_records.len() >= 4 && patch_budget > 1 {
                    let workers = patch_budget.min(saved_records.len());
                    let chunk_len = saved_records.len().div_ceil(workers);
                    let mut chunks = saved_records.chunks(chunk_len);
                    if let Some(first) = chunks.next() {
                        for slice in chunks {
                            s.spawn(move || write_patches(slice));
                        }
                        write_patches(first);
                    }
                } else {
                    write_patches(&saved_records);
                }
                if let Some(h) = map_h {
                    if let Err(e) = h
                        .join()
                        .unwrap_or_else(|_| Err("map.pcd write panicked".to_owned()))
                    {
                        if let Ok(mut g) = first_err.lock() {
                            if g.is_none() {
                                *g = Some(e);
                            }
                        }
                    }
                }
            });
            if let Some(err) = first_err.into_inner().ok().flatten() {
                return Err(err);
            }
        }
        if any_spilled {
            write_transformed_map_pcd(&map_pcd_path, &patches_dir, &opt_keyframes)?;
        }
    } else if !fallback_cloud.is_empty() {
        let fallback_patch = "patch_000000.pcd".to_owned();
        write_pcd_binary(&patches_dir.join(&fallback_patch), fallback_cloud)?;
        write_pcd_binary(&map_pcd_path, fallback_cloud)?;
        opt_keyframes.push(Keyframe {
            patch_name: fallback_patch.clone(),
            pose: LtMapOptPose::identity(),
        });
        raw_keyframes.push(Keyframe {
            patch_name: fallback_patch,
            pose: LtMapOptPose::identity(),
        });
        total_points = fallback_cloud.len();
    } else {
        return Err("no_map_points_to_save".to_owned());
    }

    write_poses(&map_dir.join("poses.txt"), &opt_keyframes)?;
    write_poses(&map_dir.join("poses.raw.txt"), &raw_keyframes)?;
    write_trajectory(&map_dir.join("trajectory.txt"), &saved_records, &opt_keyframes)?;
    write_trajectory(&map_dir.join("trajectory.raw.txt"), &saved_records, &raw_keyframes)?;

    {
        let file = File::create(map_dir.join("keyframes.timestamps.txt"))
            .map_err(|e| format!("failed to write keyframes.timestamps.txt: {e}"))?;
        let mut w = BufWriter::new(file);
        for (idx, kf) in opt_keyframes.iter().enumerate() {
            let ts = saved_records.get(idx).map(|k| k.stamp_s).unwrap_or(0.0);
            writeln!(w, "{} {:.9}", kf.patch_name, ts)
                .map_err(|e| format!("failed writing timestamps: {e}"))?;
        }
        w.flush()
            .map_err(|e| format!("failed flushing timestamps: {e}"))?;
    }

    {
        let file = File::create(map_dir.join("patch_bundle.manifest"))
            .map_err(|e| format!("failed to write patch_bundle.manifest: {e}"))?;
        let mut w = BufWriter::new(file);
        let patch_count = opt_keyframes.len();
        let last_seq = patch_count.saturating_sub(1);
        let complete_flag = if patch_complete && dropped_frames == 0 { 1 } else { 0 };
        writeln!(w, "LINGTU_PATCH_BUNDLE_V1")
            .and_then(|_| writeln!(w, "complete {complete_flag}"))
            .and_then(|_| writeln!(w, "dropped_count {dropped_frames}"))
            .and_then(|_| writeln!(w, "first_sequence 0"))
            .and_then(|_| writeln!(w, "last_sequence {last_seq}"))
            .and_then(|_| writeln!(w, "patch_count {patch_count}"))
            .and_then(|_| w.flush())
            .map_err(|e| format!("failed writing patch_bundle.manifest: {e}"))?;
    }

    let origin = lidar_origin_in_patch;
    fs::write(
        map_dir.join("scan_origin.txt"),
        format!(
            "lidar_origin_in_patch {:.12} {:.12} {:.12}\n",
            origin[0], origin[1], origin[2]
        ),
    )
    .map_err(|e| format!("failed to write scan_origin.txt: {e}"))?;

    let loop_entries: Vec<serde_json::Value> = loop_results
        .iter()
        .filter_map(|(res, targets)| {
            let saved_current = orig_to_saved.get(res.current).copied().flatten()?;
            let saved_previous = if res.previous < 0 {
                -1_i64
            } else {
                orig_to_saved
                    .get(res.previous as usize)
                    .copied()
                    .flatten()? as i64
            };
            let saved_targets: Vec<usize> = targets
                .iter()
                .filter_map(|&idx| orig_to_saved.get(idx).copied().flatten())
                .collect();
            Some(json!({
                "current": saved_current,
                "previous": saved_previous,
                "original_current": res.current,
                "original_previous": res.previous,
                "stamp_s": res.stamp_s,
                "accepted": res.accepted != 0,
                "reason": reason_str(res.reason_code),
                "fitness": res.fitness,
                "overlap": res.overlap,
                "inlier_rmse_m": res.inlier_rmse_m,
                "correction_translation_m": res.correction_translation_m,
                "correction_rotation_rad": res.correction_rotation_rad,
                "target_frames": saved_targets,
            }))
        })
        .collect();
    fs::write(
        map_dir.join("sam_loops.json"),
        serde_json::to_string_pretty(&json!({
            "keyframes": opt_keyframes.len(),
            "original_keyframes": keyframes.len(),
            "accepted_loops": accepted_loops,
            "loops": loop_entries,
        }))
        .unwrap_or_else(|_| "{}".to_owned()),
    )
    .map_err(|e| format!("failed to write sam_loops.json: {e}"))?;

    let performed = accepted_loops > 0 && optimizations > 0;
    fs::write(
        map_dir.join("map_optimization.json"),
        serde_json::to_string_pretty(&json!({
            "schema": "lingtu.map_optimization.v1",
            "backend": "online_pgo",
            "success": true,
            "performed": performed,
            "code": if performed { "online_graph_snapshot" } else { "online_no_loops" },
            "pose_count": opt_keyframes.len(),
            "loop_count": accepted_loops,
            "keyframes": opt_keyframes.len(),
            "original_keyframes": keyframes.len(),
            "loops": accepted_loops,
            "optimizations": optimizations,
            "graph_error": graph_error,
            "points": total_points,
            "filtered_point_bytes": filtered_point_bytes,
        }))
        .unwrap_or_else(|_| "{}".to_owned()),
    )
    .map_err(|e| format!("failed to write map_optimization.json: {e}"))?;

    let last_stamp = saved_records.last().map(|k| k.stamp_s).unwrap_or(0.0);
    fs::write(
        map_dir.join("mapping_state.yaml"),
        format!(
            "version: 1\nkeyframes: {}\nloops: {}\nlast_stamp_s: {:.9}\nscan_origin_z_m: {:.6}\n",
            opt_keyframes.len(),
            accepted_loops,
            last_stamp,
            origin[2]
        ),
    )
    .map_err(|e| format!("failed to write mapping_state.yaml: {e}"))?;

    Ok(total_points)
}

fn write_trajectory(
    path: &Path,
    records: &[&KeyframeRecord],
    keyframes: &[Keyframe],
) -> Result<(), String> {
    let file =
        File::create(path).map_err(|e| format!("failed to create {}: {e}", path.display()))?;
    let mut w = BufWriter::new(file);
    for (idx, kf) in keyframes.iter().enumerate() {
        let ts = records.get(idx).map(|r| r.stamp_s).unwrap_or(0.0);
        let p = kf.pose;
        writeln!(
            w,
            "{:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9}",
            ts, p.x, p.y, p.z, p.qx, p.qy, p.qz, p.qw
        )
        .map_err(|e| format!("failed writing {}: {e}", path.display()))?;
    }
    w.flush()
        .map_err(|e| format!("failed flushing {}: {e}", path.display()))
}

fn load_keyframe_timestamps(path: &Path) -> Vec<f64> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let _name = parts.next();
        if let Some(ts_str) = parts.next() {
            if let Ok(ts) = ts_str.parse::<f64>() {
                out.push(ts);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn room_body_cloud(pose: &Pose3d) -> Vec<PointXyzit> {
        let mut pts = Vec::new();
        for ix in -16..=16 {
            let x = (ix as f64) * 0.25;
            for iz in 0..=8 {
                let z = (iz as f64) * 0.25;
                for &y in &[-2.5_f64, 2.5_f64] {
                    pts.push((x, y, z));
                }
            }
        }
        for iy in -10..=10 {
            let y = (iy as f64) * 0.25;
            for iz in 0..=8 {
                let z = (iz as f64) * 0.25;
                for &x in &[-4.0_f64, 4.0_f64] {
                    pts.push((x, y, z));
                }
            }
        }
        for ix in -16..=16 {
            for iy in -10..=10 {
                pts.push(((ix as f64) * 0.25, (iy as f64) * 0.25, 0.0));
            }
        }
        pts.into_iter()
            .map(|(wx, wy, wz)| PointXyzit {
                x: (wx - pose.x) as f32,
                y: (wy - pose.y) as f32,
                z: (wz - pose.z) as f32,
                intensity: 1.0,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            })
            .collect()
    }

    // Verify loop-closure correction is applied once and subsequent keyframes do not compound Delta^2.
    #[test]
    fn loop_closure_single_delta() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();

        let mut last_odom = Pose3d::default();
        for i in 0..22 {
            let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = room_body_cloud(&truth);
            ol.append_keyframe(stamp, &odom, None, &cloud, false)
                .unwrap();
            last_odom = odom;
        }
        assert!(ol.summary().loops > 0, "expected loop closure");
        let loop_mo = ol.latest_map_odom().expect("map_odom after loop");
        assert!(
            loop_mo.z.abs() > 1e-3,
            "expected non-trivial loop correction in z, got {}",
            loop_mo.z
        );

        let sparse = vec![PointXyzit {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        }];
        for step in 1..=3 {
            let next_odom = Pose3d::translation(
                last_odom.x + (step as f64) * 0.4,
                0.2 * (step as f64),
                last_odom.z,
            );
            ol.append_keyframe(100.0 + step as f64, &next_odom, None, &sparse, false)
                .unwrap();
            let mo = ol.latest_map_odom().unwrap();
            assert!(
                pose_translation_distance(pose_to_opt(&mo), pose_to_opt(&loop_mo)) < 1e-9,
                "map_odom drifted after loop at step {step}: {mo:?} vs {loop_mo:?}"
            );
            let opt = *ol.optimized_poses().last().unwrap();
            let expected = opt_to_pose(compose_pose(pose_to_opt(&loop_mo), pose_to_opt(&next_odom)));
            assert!(
                pose_translation_distance(pose_to_opt(&opt), pose_to_opt(&expected)) < 1e-9,
                "keyframe pose compounded loop delta at step {step}"
            );
        }
    }

    // Verify restore_archive + relocalized anchor at T_reloc != I preserves T_reloc without teleporting.
    #[test]
    fn restore_anchor_preserves_reloc() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.online_config.min_time_s = 1000.0;
        let mut ol = OnlineLoopBackend::new(cfg.clone()).unwrap();
        let sparse = vec![PointXyzit {
            x: 1.0,
            y: 0.5,
            z: 0.2,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        }];
        for i in 0..3 {
            let p = Pose3d::translation((i as f64) * 0.5, 0.0, 0.0);
            ol.append_keyframe((i + 1) as f64, &p, None, &sparse, false)
                .unwrap();
        }
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-restore-{nanos}"));
        ol.write_archive(&dir, &[], [0.0; 3]).unwrap();

        let mut restored = OnlineLoopBackend::new(cfg).unwrap();
        assert_eq!(restored.restore_archive(&dir).unwrap(), 3);

        // Relocalized at T_reloc = (5.0, -2.5, 0.3, yaw=90 deg) while Session 2 odom starts at (0.1, 0, 0).
        let half = std::f64::consts::FRAC_PI_4;
        let t_reloc = Pose3d {
            x: 5.0,
            y: -2.5,
            z: 0.3,
            qx: 0.0,
            qy: 0.0,
            qz: half.sin(),
            qw: half.cos(),
        };
        let odom0 = Pose3d::translation(0.1, 0.0, 0.0);
        let map_body0 = opt_to_pose(compose_pose(pose_to_opt(&t_reloc), pose_to_opt(&odom0)));
        restored
            .append_keyframe(50.0, &odom0, Some(&map_body0), &sparse, true)
            .unwrap();
        let mo0 = restored.latest_map_odom().unwrap();
        assert!(
            pose_translation_distance(pose_to_opt(&mo0), pose_to_opt(&t_reloc)) < 1e-9,
            "first restored keyframe teleported: {mo0:?}"
        );
        assert!(pose_yaw_difference(pose_to_opt(&mo0), pose_to_opt(&t_reloc)) < 1e-9);

        let odom1 = Pose3d::translation(0.6, 0.2, 0.0);
        restored
            .append_keyframe(51.0, &odom1, None, &sparse, false)
            .unwrap();
        let mo1 = restored.latest_map_odom().unwrap();
        assert!(
            pose_translation_distance(pose_to_opt(&mo1), pose_to_opt(&t_reloc)) < 1e-9,
            "subsequent restored keyframe drifted: {mo1:?}"
        );
        let opt1 = *restored.optimized_poses().last().unwrap();
        let expected1 = opt_to_pose(compose_pose(pose_to_opt(&t_reloc), pose_to_opt(&odom1)));
        assert!(pose_translation_distance(pose_to_opt(&opt1), pose_to_opt(&expected1)) < 1e-9);

        let _ = fs::remove_dir_all(&dir);
    }

    // Verify async worker closes loops off-thread and flushes deterministically before save.
    #[test]
    fn async_worker_closes_loop_and_flushes() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();
        ol.enable_async_worker("map".to_owned());

        for i in 0..22 {
            let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = Arc::new(Cloud {
                stamp_s: stamp,
                frame_id: "body".to_owned(),
                points: room_body_cloud(&truth),
            });
            let _ = ol.poll_async_update();
            assert!(ol.submit_keyframe_async(stamp, &odom, None, cloud, false, true));
        }
        ol.flush_worker();
        let snap = ol.snapshot_for_save();
        assert_eq!(snap.keyframes.len(), 22);
        assert!(snap.accepted_loops > 0, "expected async worker to accept loop");
    }

    // Verify max_patch_snapshots bounds stored patch cloud memory while keeping all pose nodes,
    // loop closure, and clean archive write/restore intact.
    #[test]
    fn patch_cap_bounds_memory() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.max_patch_snapshots = 8;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg.clone()).unwrap();

        let mut single_frame_pts = 0usize;
        for i in 0..22 {
            let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = room_body_cloud(&truth);
            single_frame_pts = cloud.len();
            ol.append_keyframe(stamp, &odom, None, &cloud, false)
                .unwrap();
        }
        assert_eq!(ol.keyframe_count(), 22);
        assert_eq!(ol.optimized_poses().len(), 22);
        assert!(ol.summary().loops > 0, "loop closure must still fire under patch cap");

        let snap = ol.snapshot_for_save();
        assert_eq!(snap.keyframes.len(), 22);
        assert!(snap.keyframes[0].body_cloud.is_retained(), "anchor 0 must remain retained");
        let retained: usize = snap
            .keyframes
            .iter()
            .filter(|k| k.body_cloud.is_retained())
            .count();
        let stored_pts: usize = snap.keyframes.iter().map(|k| k.body_cloud.point_count()).sum();
        assert!(retained <= 8 && retained >= 4, "retained={retained}");
        assert!(stored_pts <= 8 * single_frame_pts, "stored_pts={stored_pts}");

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-cap-{nanos}"));
        let written_pts = ol.write_archive(&dir, &[], [0.0; 3]).unwrap();
        assert_eq!(written_pts, stored_pts);
        let poses = read_poses(&dir.join("poses.txt")).unwrap();
        assert_eq!(poses.len(), retained);
        let pcd_count = fs::read_dir(dir.join("patches")).unwrap().count();
        assert_eq!(pcd_count, retained);

        let mut restored = OnlineLoopBackend::new(cfg).unwrap();
        assert_eq!(restored.restore_archive(&dir).unwrap(), retained);
        let _ = fs::remove_dir_all(&dir);
    }

    // Verify evicted-patch compaction remaps sam_loops.json indices into 0..keyframes,
    // aligns mapping_state.yaml last_stamp_s with the last saved record, and surfaces
    // filtered_point_bytes in summary and map_optimization.json.
    #[test]
    fn patch_cap_loop_archive() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.max_patch_snapshots = 8;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();

        for i in 0..22usize {
            let x = (if i <= 10 { i } else { 20usize.abs_diff(i) }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = room_body_cloud(&truth);
            ol.append_keyframe(stamp, &odom, None, &cloud, false)
                .unwrap();
        }

        let sum = ol.summary();
        assert_eq!(sum.keyframes, 22);
        assert_eq!(sum.max_patch_snapshots, 8);
        assert_eq!(sum.retained_patches, 6);
        assert!(sum.loops > 0, "expected accepted loops in 22-frame revisit");
        assert!(sum.filtered_point_bytes > 0);
        assert_eq!(ol.filtered_point_bytes(), sum.filtered_point_bytes);
        assert!(sum.patch_point_bytes > 0);

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-loop-remap-{nanos}"));
        ol.write_archive(&dir, &[], [0.0; 3]).unwrap();

        let loops_doc: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(dir.join("sam_loops.json")).unwrap()).unwrap();
        let saved_kfs = loops_doc["keyframes"].as_u64().unwrap() as usize;
        assert_eq!(saved_kfs, 6);
        assert_eq!(loops_doc["original_keyframes"].as_u64().unwrap(), 22);
        let loops = loops_doc["loops"].as_array().unwrap();
        assert!(!loops.is_empty());
        for entry in loops {
            let cur = entry["current"].as_u64().unwrap() as usize;
            let prev = entry["previous"].as_i64().unwrap();
            assert!(cur < saved_kfs, "current={cur} out of 0..{saved_kfs}");
            assert!(
                prev == -1 || (0 <= prev && (prev as usize) < saved_kfs),
                "previous={prev} out of -1 or 0..{saved_kfs}"
            );
            for t in entry["target_frames"].as_array().unwrap() {
                let ti = t.as_u64().unwrap() as usize;
                assert!(ti < saved_kfs, "target={ti} out of 0..{saved_kfs}");
            }
        }

        // Frame 21 (stamp 64.0) is evicted under stride=4; frame 20 (stamp 61.0) is last saved.
        let timestamps = load_keyframe_timestamps(&dir.join("keyframes.timestamps.txt"));
        let expected_last_stamp = *timestamps.last().unwrap();
        assert!((expected_last_stamp - 61.0).abs() < 1e-6);
        let yaml = fs::read_to_string(dir.join("mapping_state.yaml")).unwrap();
        let last_stamp_line = yaml
            .lines()
            .find_map(|l| l.strip_prefix("last_stamp_s:"))
            .expect("last_stamp_s present");
        let parsed_last_stamp: f64 = last_stamp_line.trim().parse().unwrap();
        assert!((parsed_last_stamp - expected_last_stamp).abs() < 1e-6);

        let opt_doc: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(dir.join("map_optimization.json")).unwrap())
                .unwrap();
        assert_eq!(opt_doc["original_keyframes"].as_u64().unwrap(), 22);
        assert_eq!(
            opt_doc["filtered_point_bytes"].as_u64().unwrap() as usize,
            sum.filtered_point_bytes
        );

        let _ = fs::remove_dir_all(&dir);
    }

    // Pure-time keyframes are skipped while stationary (dist < 0.10 m && yaw < 0.15 rad).
    #[test]
    fn stationary_time_duplicates_skipped() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.keyframe_distance_m = 0.50;
        cfg.keyframe_angle_rad = 0.25;
        cfg.keyframe_min_interval_s = 1.0;
        cfg.keyframe_max_time_s = 5.0;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();
        let sparse = vec![PointXyzit {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        }];
        ol.append_keyframe(1.0, &Pose3d::default(), None, &sparse, false)
            .unwrap();

        // Stationary jitter below (0.10 m, 0.15 rad) must NOT trigger even after 60 s.
        let jitter_yaw = 0.05_f64;
        let jitter = Pose3d {
            x: 0.04,
            y: -0.03,
            z: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: (0.5 * jitter_yaw).sin(),
            qw: (0.5 * jitter_yaw).cos(),
        };
        assert!(!ol.should_accept_keyframe(61.0, &jitter, false));

        // Translating >= 0.10 m breaks stationary deadband and allows max_time trigger.
        let creep = Pose3d::translation(0.12, 0.0, 0.0);
        assert!(ol.should_accept_keyframe(10.0, &creep, false));

        // Rotating >= 0.15 rad also breaks stationary deadband and allows max_time trigger.
        let turn_yaw = 0.18_f64;
        let turn = Pose3d {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: (0.5 * turn_yaw).sin(),
            qw: (0.5 * turn_yaw).cos(),
        };
        assert!(ol.should_accept_keyframe(10.0, &turn, false));
    }

    // Spilled keyframe body clouds bound RAM cache, read back bit-for-bit identically,
    // stream cleanly through write_archive + restore_archive, and unlink on drop.
    #[test]
    fn disk_spill_readback_bit_exact() {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let work_dir = std::env::temp_dir().join(format!("lingtu-ol-spill-{nanos}"));
        let spill_dir = work_dir.join("spill");
        let archive_dir = work_dir.join("archive");

        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.max_patch_snapshots = 12_000;
        cfg.patch_ram_cache_limit = 4;
        cfg.spill_dir = Some(spill_dir.clone());
        cfg.online_config.min_time_s = 1000.0;

        let mut ol = OnlineLoopBackend::new(cfg.clone()).unwrap();
        let mut expected_clouds: Vec<Vec<LtMapOptPoint>> = Vec::new();
        for kf_idx in 0..16usize {
            let mut pts = Vec::with_capacity(24);
            let mut exp = Vec::with_capacity(24);
            for j in 0..24usize {
                let x = (kf_idx as f32) * 1.125 + (j as f32) * 0.03125 + 0.1;
                let y = -((j as f32) * 0.1875) + (kf_idx as f32) * 0.0625;
                let z = ((kf_idx ^ j) as f32) * 0.015625;
                let intensity = (kf_idx * 100 + j) as f32 + 0.25;
                pts.push(PointXyzit {
                    x,
                    y,
                    z,
                    intensity,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
                exp.push(LtMapOptPoint { x, y, z, intensity });
            }
            let pose = Pose3d::translation(kf_idx as f64 * 0.6, 0.0, 0.0);
            ol.append_keyframe(1.0 + kf_idx as f64 * 2.0, &pose, None, &pts, false)
                .unwrap();
            expected_clouds.push(exp);
        }

        let sum = ol.summary();
        assert_eq!(sum.keyframes, 16);
        assert_eq!(sum.retained_patches, 16);
        assert_eq!(sum.spilled_patches, 12);
        assert_eq!(sum.max_patch_snapshots, 12_000);
        // Only the 4 newest clouds (4 * 24 * 16 bytes) remain in RAM.
        assert_eq!(sum.patch_point_bytes, 4 * 24 * std::mem::size_of::<LtMapOptPoint>());

        // Every cloud (both spilled 0..12 and in-RAM 12..16) reads back bit-for-bit identically.
        for (idx, exp) in expected_clouds.iter().enumerate() {
            let loaded = ol
                .load_keyframe_cloud(idx)
                .expect("readback ok")
                .expect("retained");
            assert_eq!(loaded.len(), exp.len());
            for (got, want) in loaded.iter().zip(exp.iter()) {
                assert_eq!(got.x.to_bits(), want.x.to_bits());
                assert_eq!(got.y.to_bits(), want.y.to_bits());
                assert_eq!(got.z.to_bits(), want.z.to_bits());
                assert_eq!(got.intensity.to_bits(), want.intensity.to_bits());
            }
        }

        // write_archive streams all 16 patches + map.pcd without dropping spilled clouds.
        let written = ol.write_archive(&archive_dir, &[], [0.0; 3]).unwrap();
        assert_eq!(written, 16 * 24);
        let saved_poses = read_poses(&archive_dir.join("poses.txt")).unwrap();
        assert_eq!(saved_poses.len(), 16);
        for (idx, exp) in expected_clouds.iter().enumerate() {
            let disk_pts =
                read_point_cloud(&archive_dir.join("patches").join(format!("patch_{idx:06}.pcd")))
                    .unwrap();
            assert_eq!(disk_pts.len(), exp.len());
            for (got, want) in disk_pts.iter().zip(exp.iter()) {
                assert_eq!(got.x.to_bits(), want.x.to_bits());
                assert_eq!(got.y.to_bits(), want.y.to_bits());
                assert_eq!(got.z.to_bits(), want.z.to_bits());
                assert_eq!(got.intensity.to_bits(), want.intensity.to_bits());
            }
        }
        let map_pts = read_point_cloud(&archive_dir.join("map.pcd")).unwrap();
        assert_eq!(map_pts.len(), 16 * 24);

        // Dropping OnlineLoopBackend closes and unlinks the temp spill file cleanly.
        drop(ol);
        let remaining_spill_files = fs::read_dir(&spill_dir)
            .map(|rd| rd.count())
            .unwrap_or(0);
        assert_eq!(remaining_spill_files, 0, "spill temp file leaked on drop");

        let mut restored = OnlineLoopBackend::new(cfg).unwrap();
        assert_eq!(restored.restore_archive(&archive_dir).unwrap(), 16);
        assert_eq!(restored.summary().spilled_patches, 12);
        drop(restored);

        let _ = fs::remove_dir_all(&work_dir);
    }

    // rebuild_preview preserves already-coarsened resolution_m and covers evicted patches via 0.4 m filtered clouds.
    #[test]
    fn preview_preserves_res() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.preview_voxel_m = 0.25;
        cfg.preview_max_points = 40;
        cfg.max_patch_snapshots = 2;
        cfg.online_config.min_time_s = 1000.0;
        let mut core = OnlineLoopCore::new(cfg).unwrap();

        let cloud = room_body_cloud(&Pose3d::default());
        for i in 0..4 {
            let pose = Pose3d::translation(i as f64 * 4.0, 0.0, 0.0);
            core.append_keyframe(1.0 + i as f64, &pose, None, &cloud, false, None)
                .unwrap();
        }
        let coarsened = core.preview.resolution_m();
        assert!(coarsened > 0.25, "expected resolution doubling, got {coarsened}");

        core.rebuild_preview();
        assert!(
            core.preview.resolution_m() >= coarsened,
            "rebuild_preview regressed resolution_m from {coarsened} to {}",
            core.preview.resolution_m()
        );
        assert!(!core.preview.is_empty());
    }

    // request_snapshot_for_save returns without blocking and delivers snapshot on a background thread.
    #[test]
    fn async_save_snapshot_nonblocking() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.online_config.min_time_s = 1000.0;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();
        ol.enable_async_worker("map".to_owned());

        let cloud = Arc::new(Cloud {
            stamp_s: 1.0,
            frame_id: "body".to_owned(),
            points: room_body_cloud(&Pose3d::default()),
        });
        assert!(ol.submit_keyframe_async(1.0, &Pose3d::default(), None, cloud, false, true));
        let pending = ol.request_snapshot_for_save();
        let snap = thread::spawn(move || pending.recv()).join().unwrap();
        assert_eq!(snap.keyframes.len(), 1);
    }

    // Default spill directory never uses /run tmpfs and honors persistent LINGTU_SLAM_SPILL_DIR.
    #[test]
    fn default_spill_dir_avoids_run() {
        let fallback = resolve_spill_dir(None, None);
        assert!(!is_tmpfs_run_path(&fallback), "default spill dir hit /run: {fallback:?}");
        let reject_run = resolve_spill_dir(None, Some("/run/lingtu"));
        assert_eq!(reject_run, fallback, "/run env override must be rejected");
        let custom = resolve_spill_dir(None, Some("/var/tmp/custom_spill"));
        assert_eq!(custom, PathBuf::from("/var/tmp/custom_spill"));
    }

    // Pre-admission try_send(Full) throttling leaves patch_bundle.manifest complete 1.
    #[test]
    fn async_throttle_keeps_patch_complete() {
        assert_eq!(ASYNC_WORKER_QUEUE_CAP, 16);
        let mut cfg = OnlineMappingConfig::default();
        cfg.online_config.min_time_s = 1000.0;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();
        ol.enable_async_worker("map".to_owned());

        let cloud = Arc::new(Cloud {
            stamp_s: 1.0,
            frame_id: "body".to_owned(),
            points: room_body_cloud(&Pose3d::default()),
        });
        assert!(ol.submit_keyframe_async(1.0, &Pose3d::default(), None, cloud, false, true));
        ol.flush_worker();

        // Simulate pre-admission try_send(Full) throttling counter without losing admitted patches.
        ol.worker
            .as_ref()
            .unwrap()
            .dropped_async
            .store(3, Ordering::Relaxed);
        assert_eq!(ol.summary().dropped_frames, 3);

        let snap = ol.snapshot_for_save();
        assert!(snap.patch_complete);
        assert_eq!(snap.dropped_frames, 0);

        let pending_snap = ol.request_snapshot_for_save().recv();
        assert!(pending_snap.patch_complete);
        assert_eq!(pending_snap.dropped_frames, 0);

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-throttle-{nanos}"));
        snap.write_to_dir(&dir, &[], [0.0; 3]).unwrap();
        let manifest = fs::read_to_string(dir.join("patch_bundle.manifest")).unwrap();
        assert!(manifest.contains("complete 1"), "manifest={manifest}");
        assert!(manifest.contains("dropped_count 0"), "manifest={manifest}");
        let _ = fs::remove_dir_all(&dir);
    }

    // Forced async submission must never block the caller thread even when the channel is saturated.
    #[test]
    fn forced_submit_never_blocks() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.online_config.min_time_s = 1000.0;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();
        ol.enable_async_worker("map".to_owned());

        let cloud = Arc::new(Cloud {
            stamp_s: 1.0,
            frame_id: "body".to_owned(),
            points: room_body_cloud(&Pose3d::default()),
        });
        let t0 = Instant::now();
        for i in 0..32 {
            let pose = Pose3d::translation(i as f64 * 0.5, 0.0, 0.0);
            let _ = ol.submit_keyframe_async(
                1.0 + i as f64,
                &pose,
                None,
                Arc::clone(&cloud),
                false,
                i == 31,
            );
        }
        assert!(
            t0.elapsed() < Duration::from_secs(2),
            "forced async submit stalled caller"
        );
        ol.flush_worker();
        assert!(ol.summary().keyframes >= 1);
    }

    // KFC1 keyframe chunks emit once per keyframe and PGT1 preserves session_epoch across
    // appends/loops while bumping session_epoch on hard reset.
    #[test]
    fn keyframe_chunk_and_pose_table_wire() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.online_config.min_time_s = 1000.0;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();
        let cloud = room_body_cloud(&Pose3d::default());

        ol.append_keyframe(1.0, &Pose3d::translation(0.0, 0.0, 0.0), None, &cloud, false)
            .unwrap();
        ol.append_keyframe(2.0, &Pose3d::translation(1.0, 0.5, 0.0), None, &cloud, false)
            .unwrap();

        let (chunks, pt) = ol.drain_keyframe_map_updates();
        assert_eq!(chunks.len(), 2, "each keyframe must emit exactly one KFC1 chunk");
        let pt = pt.expect("PGT1 pose table must be emitted");
        let c0 = &chunks[0];
        assert_eq!(u32::from_le_bytes(c0[0..4].try_into().unwrap()), KFC1_MAGIC);
        let epoch1 = u64::from_le_bytes(c0[4..12].try_into().unwrap());
        let kf0 = u32::from_le_bytes(c0[12..16].try_into().unwrap());
        let n_pts = u32::from_le_bytes(c0[16..20].try_into().unwrap()) as usize;
        assert_eq!(kf0, 0);
        assert!(n_pts > 10);
        assert_eq!(c0.len(), 52 + n_pts * 6);

        assert_eq!(u32::from_le_bytes(pt[0..4].try_into().unwrap()), PGT1_MAGIC);
        assert_eq!(u64::from_le_bytes(pt[4..12].try_into().unwrap()), epoch1);
        assert_eq!(u32::from_le_bytes(pt[28..32].try_into().unwrap()), 2);
        assert_eq!(pt.len(), 32 + 2 * 32);

        // Second drain with no new keyframes emits nothing.
        let (chunks2, pt2) = ol.drain_keyframe_map_updates();
        assert!(chunks2.is_empty());
        assert!(pt2.is_none());

        // Hard reset bumps session_epoch and emits empty PGT1 table.
        ol.reset();
        let (chunks3, pt3) = ol.drain_keyframe_map_updates();
        assert!(chunks3.is_empty());
        let pt3 = pt3.expect("reset must emit empty PGT1 with new session_epoch");
        let epoch2 = u64::from_le_bytes(pt3[4..12].try_into().unwrap());
        assert!(epoch2 > epoch1);
        assert_eq!(u32::from_le_bytes(pt3[28..32].try_into().unwrap()), 0);
    }
}
