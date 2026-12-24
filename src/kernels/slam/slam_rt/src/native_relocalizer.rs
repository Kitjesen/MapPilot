#![forbid(unsafe_code)]

//! Native saved-map relocalizer combining `SpatialChunkStore`, `MapIcp`,
//! saved-pose candidate selection (`lingtu_slam_core::reloc_core`), and an
//! extensible `GlobalLocalizer` trait for Phase 2 BBS3D integration.
//!
//! Ported from `src/localization/slam/cpp/native_relocalizer.{hpp,cpp}`.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};
use std::sync::Arc;
use std::time::UNIX_EPOCH;

use lingtu_slam_core::bbs3d::{Bbs3dConfig, Bbs3dLocalizer};
use lingtu_slam_core::math::row_major_to_mat3;
use lingtu_slam_core::reloc_core::{
    body_to_gravity_frame, compose_map_odom, load_saved_pose_candidates, pose_to_matrix,
    select_saved_pose_candidate, with_measured_tilt, LtSlamPose3d, LtSlamSavedCandidateEval,
    LT_SLAM_CANDIDATE_CANCELLED, LT_SLAM_CANDIDATE_FAILED, LT_SLAM_CANDIDATE_GEN_MISMATCH,
    LT_SLAM_CANDIDATE_OK, LT_SLAM_SAVED_SELECT_AMBIGUOUS, LT_SLAM_SAVED_SELECT_CANCELLED,
    LT_SLAM_SAVED_SELECT_GEN_MISMATCH, LT_SLAM_SAVED_SELECT_OK,
};

use crate::map_chunks::{ChunkPoint, SpatialChunkStore};
use crate::map_icp::{MapIcp, MapIcpConfig, MapIcpResult};
use crate::semantic_map_client::SEMANTIC_MAP_ARTIFACT_FILENAME;
use crate::types::{LoadedMapMetadata, Pose3d};

const IDENTITY_COL_MAJOR: [f32; 16] = [
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 1.0, 0.0, //
    0.0, 0.0, 0.0, 1.0,
];

#[derive(Clone, Debug)]
pub struct GlobalLocalizationResult {
    pub success: bool,
    pub pose_col_major: [f32; 16],
    pub score_percentage: f64,
    pub elapsed_ms: f64,
    pub message: String,
}

impl Default for GlobalLocalizationResult {
    fn default() -> Self {
        Self {
            success: false,
            pose_col_major: IDENTITY_COL_MAJOR,
            score_percentage: 0.0,
            elapsed_ms: 0.0,
            message: String::new(),
        }
    }
}

pub const RELOC_PHASE_IDLE: u8 = 0;
pub const RELOC_PHASE_SAVED_POSE: u8 = 1;
pub const RELOC_PHASE_GLOBAL_SEARCH: u8 = 2;
pub const RELOC_PHASE_ICP_REFINE: u8 = 3;

/// Lock-free progress handle shared between `NativeRelocalizer` and `LtlioBackend`.
#[derive(Default)]
pub struct RelocalizationProgress {
    phase: AtomicU8,
    permille: AtomicU32,
    bbs_permille: AtomicU32,
}

impl RelocalizationProgress {
    pub fn reset(&self) {
        self.phase.store(RELOC_PHASE_IDLE, Ordering::Release);
        self.permille.store(0, Ordering::Release);
        self.bbs_permille.store(0, Ordering::Release);
    }

    pub fn set(&self, phase: u8, permille: u32) {
        self.phase.store(phase, Ordering::Release);
        self.permille.fetch_max(permille.min(1000), Ordering::AcqRel);
    }

    pub fn snapshot(&self) -> (&'static str, f64) {
        let phase = self.phase.load(Ordering::Acquire);
        let base = self.permille.load(Ordering::Acquire);
        let effective = if phase == RELOC_PHASE_GLOBAL_SEARCH {
            let bbs = self.bbs_permille.load(Ordering::Acquire).min(1000);
            base.max(200 + (680 * bbs) / 1000)
        } else {
            base
        };
        let label = match phase {
            RELOC_PHASE_SAVED_POSE => "saved_pose",
            RELOC_PHASE_GLOBAL_SEARCH => "global_search",
            RELOC_PHASE_ICP_REFINE => "icp_refine",
            _ => "waiting_scan",
        };
        (label, (effective.min(1000) as f64) / 1000.0)
    }
}

const BBS3D_CACHE_FILENAME: &str = "bbs3d.cache.bin";

/// Pluggable 3D global localizer interface.
///
/// Phase 2 wraps `lingtu_slam_core::bbs3d::Bbs3dLocalizer` directly behind this
/// trait without modifying `NativeRelocalizer` or `LtlioBackend`.
pub trait GlobalLocalizer: Send + Sync {
    fn available(&self) -> bool;
    fn set_map(&mut self, points: &[ChunkPoint]) -> Result<(), String>;
    fn load_map_from_pcd(&mut self, _pcd_path: &Path) -> Result<bool, String> {
        Ok(false)
    }
    fn try_load_map_cache(&mut self, _pcd_path: &Path) -> bool {
        false
    }
    fn save_map_cache_for_pcd(&self, _pcd_path: &Path) {}
    fn has_map(&self) -> bool;
    fn localize(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
    ) -> GlobalLocalizationResult;
    fn localize_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        _progress: Option<&AtomicU32>,
    ) -> GlobalLocalizationResult {
        self.localize(scan_body, body_to_level_row_major)
    }
    fn clear_map(&mut self) {}
    fn cancel(&self) {}
    fn clear_cancel(&self) {}
    fn cancel_flag(&self) -> Option<Arc<AtomicBool>> {
        None
    }

    fn update_bbs3d_config(&mut self, _cfg: &Bbs3dConfig) -> bool {
        false
    }

    fn bbs3d_config(&self) -> Option<Bbs3dConfig> {
        None
    }
}

fn chunk_points_to_f32(points: &[ChunkPoint]) -> Vec<[f32; 3]> {
    points.iter().map(|p| [p.x, p.y, p.z]).collect()
}

fn load_finite_chunk_points(pcd_path: &Path) -> Option<Vec<ChunkPoint>> {
    let raw = lingtu_map_core_rs::pcd::load_pcd_file(pcd_path).ok()?;
    let pts: Vec<ChunkPoint> = raw
        .iter()
        .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
        .map(|p| ChunkPoint {
            x: p.x,
            y: p.y,
            z: p.z,
            intensity: 0.0,
        })
        .collect();
    if pts.is_empty() {
        None
    } else {
        Some(pts)
    }
}

impl GlobalLocalizer for Bbs3dLocalizer {
    fn available(&self) -> bool {
        true
    }

    fn set_map(&mut self, points: &[ChunkPoint]) -> Result<(), String> {
        if Bbs3dLocalizer::set_map_from_slice(self, points, |p| {
            [p.x as f64, p.y as f64, p.z as f64]
        }) {
            Ok(())
        } else {
            Err("bbs3d_set_map_failed".to_owned())
        }
    }

    fn has_map(&self) -> bool {
        Bbs3dLocalizer::has_map(self)
    }

    fn localize(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
    ) -> GlobalLocalizationResult {
        <Self as GlobalLocalizer>::localize_with_progress(self, scan_body, body_to_level_row_major, None)
    }

    fn localize_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        progress: Option<&AtomicU32>,
    ) -> GlobalLocalizationResult {
        let scan = chunk_points_to_f32(scan_body);
        let rot = row_major_to_mat3(body_to_level_row_major);
        let res = Bbs3dLocalizer::localize_f32_with_progress(self, &scan, rot, None, progress);
        GlobalLocalizationResult {
            success: res.success,
            pose_col_major: res.pose_to_col_major_f32(),
            score_percentage: res.score_percentage,
            elapsed_ms: res.elapsed_ms,
            message: res.message,
        }
    }

    fn clear_map(&mut self) {
        Bbs3dLocalizer::clear_map(self);
    }
}

/// Pure-Rust `Bbs3dLocalizer` adapter with cooperative cancellation for `NativeRelocalizer`.
pub struct Bbs3dGlobalLocalizer {
    inner: Bbs3dLocalizer,
    cancel_flag: Arc<AtomicBool>,
}

impl Default for Bbs3dGlobalLocalizer {
    fn default() -> Self {
        Self::new(Bbs3dConfig::indoor_field())
    }
}

impl Bbs3dGlobalLocalizer {
    pub fn new(config: Bbs3dConfig) -> Self {
        Self::with_cancel_flag(config, Arc::new(AtomicBool::new(false)))
    }

    pub fn with_cancel_flag(config: Bbs3dConfig, cancel_flag: Arc<AtomicBool>) -> Self {
        Self {
            inner: Bbs3dLocalizer::new(config),
            cancel_flag,
        }
    }
}

impl GlobalLocalizer for Bbs3dGlobalLocalizer {
    fn available(&self) -> bool {
        true
    }

    fn set_map(&mut self, points: &[ChunkPoint]) -> Result<(), String> {
        if self
            .inner
            .set_map_from_slice(points, |p| [p.x as f64, p.y as f64, p.z as f64])
        {
            Ok(())
        } else {
            Err("bbs3d_set_map_failed".to_owned())
        }
    }

    fn try_load_map_cache(&mut self, pcd_path: &Path) -> bool {
        let Some((size, mtime_ns)) = file_stamp(pcd_path) else {
            return false;
        };
        let cache_path = pcd_path.with_file_name(BBS3D_CACHE_FILENAME);
        self.inner.load_pyramid_cache(&cache_path, size, mtime_ns)
    }

    fn save_map_cache_for_pcd(&self, pcd_path: &Path) {
        if let Some((size, mtime_ns)) = file_stamp(pcd_path) {
            let cache_path = pcd_path.with_file_name(BBS3D_CACHE_FILENAME);
            let _ = self.inner.save_pyramid_cache(&cache_path, size, mtime_ns);
        }
    }

    fn load_map_from_pcd(&mut self, pcd_path: &Path) -> Result<bool, String> {
        let Some((size, mtime_ns)) = file_stamp(pcd_path) else {
            return Ok(false);
        };
        let cache_path = pcd_path.with_file_name(BBS3D_CACHE_FILENAME);
        if self.inner.load_pyramid_cache(&cache_path, size, mtime_ns) {
            return Ok(true);
        }
        let raw = lingtu_map_core_rs::pcd::load_pcd_file(pcd_path)
            .map_err(|e| format!("bbs3d_pcd_load_failed: {}", e.message))?;
        let ok = self
            .inner
            .set_map_from_slice(&raw, |p| [p.x as f64, p.y as f64, p.z as f64]);
        drop(raw);
        if !ok {
            return Err("bbs3d_set_map_failed".to_owned());
        }
        let _ = self.inner.save_pyramid_cache(&cache_path, size, mtime_ns);
        Ok(true)
    }

    fn has_map(&self) -> bool {
        self.inner.has_map()
    }

    fn localize(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
    ) -> GlobalLocalizationResult {
        <Self as GlobalLocalizer>::localize_with_progress(self, scan_body, body_to_level_row_major, None)
    }

    fn localize_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        progress: Option<&AtomicU32>,
    ) -> GlobalLocalizationResult {
        let scan = chunk_points_to_f32(scan_body);
        let rot = row_major_to_mat3(body_to_level_row_major);
        let res = self.inner.localize_f32_with_progress(
            &scan,
            rot,
            Some(&self.cancel_flag),
            progress,
        );
        GlobalLocalizationResult {
            success: res.success,
            pose_col_major: res.pose_to_col_major_f32(),
            score_percentage: res.score_percentage,
            elapsed_ms: res.elapsed_ms,
            message: res.message,
        }
    }

    fn clear_map(&mut self) {
        self.inner.clear_map();
    }

    fn cancel(&self) {
        self.cancel_flag.store(true, Ordering::Release);
    }

    fn clear_cancel(&self) {
        self.cancel_flag.store(false, Ordering::Release);
    }

    fn cancel_flag(&self) -> Option<Arc<AtomicBool>> {
        Some(Arc::clone(&self.cancel_flag))
    }

    fn update_bbs3d_config(&mut self, cfg: &Bbs3dConfig) -> bool {
        if self.inner.config() == cfg {
            return false;
        }
        self.inner = Bbs3dLocalizer::new(cfg.clone());
        true
    }

    fn bbs3d_config(&self) -> Option<Bbs3dConfig> {
        Some(self.inner.config().clone())
    }
}

/// Default fallback global localizer when no BBS3D backend is attached.
#[derive(Clone, Copy, Debug, Default)]
pub struct UnavailableGlobalLocalizer;

impl GlobalLocalizer for UnavailableGlobalLocalizer {
    fn available(&self) -> bool {
        false
    }

    fn set_map(&mut self, _points: &[ChunkPoint]) -> Result<(), String> {
        Ok(())
    }

    fn has_map(&self) -> bool {
        false
    }

    fn localize(
        &self,
        _scan_body: &[ChunkPoint],
        _body_to_level_row_major: &[f64; 9],
    ) -> GlobalLocalizationResult {
        GlobalLocalizationResult {
            success: false,
            message: "global_localizer_unavailable".to_owned(),
            ..GlobalLocalizationResult::default()
        }
    }
}

#[derive(Clone, Debug)]
pub struct NativeRelocalizerConfig {
    pub map_icp: MapIcpConfig,
    pub bbs3d: Bbs3dConfig,
    pub chunk_size_m: f32,
    pub chunk_load_radius_m: f64,
    pub min_points_for_chunking: usize,
    pub recenter_distance_m: f64,
    pub global_max_fitness: f64,
    pub global_min_overlap: f64,
    pub scan_max_range_m: f64,
}

impl Default for NativeRelocalizerConfig {
    fn default() -> Self {
        Self {
            map_icp: MapIcpConfig::default(),
            bbs3d: Bbs3dConfig::indoor_field(),
            chunk_size_m: SpatialChunkStore::DEFAULT_CHUNK_SIZE_M,
            chunk_load_radius_m: SpatialChunkStore::DEFAULT_LOAD_RADIUS_M as f64,
            min_points_for_chunking: SpatialChunkStore::DEFAULT_MIN_POINTS_FOR_CHUNKING,
            recenter_distance_m: 15.0,
            global_max_fitness: 0.12 * 0.12,
            global_min_overlap: 0.80,
            scan_max_range_m: 0.0,
        }
    }
}

fn filter_scan_by_range(scan_body: &[ChunkPoint], max_range_m: f64) -> Option<Vec<ChunkPoint>> {
    if max_range_m <= 0.0 || !max_range_m.is_finite() {
        return None;
    }
    let max_sq = max_range_m * max_range_m;
    let filtered: Vec<ChunkPoint> = scan_body
        .iter()
        .copied()
        .filter(|p| {
            let x = p.x as f64;
            let y = p.y as f64;
            let z = p.z as f64;
            x * x + y * y + z * z <= max_sq
        })
        .collect();
    if filtered.len() >= 50 {
        Some(filtered)
    } else {
        None
    }
}

#[derive(Clone, Debug, Default)]
pub struct RelocalizeOutcome {
    pub ok: bool,
    pub cancelled: bool,
    pub ambiguous: bool,
    pub engine: String,
    pub message: String,
    pub map_body: Pose3d,
    pub map_odom: Pose3d,
    pub icp: MapIcpResult,
}

fn pose_to_lt(p: &Pose3d) -> LtSlamPose3d {
    LtSlamPose3d {
        x: p.x,
        y: p.y,
        z: p.z,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
        qw: p.qw,
    }
}

fn lt_to_pose(p: LtSlamPose3d) -> Pose3d {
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

fn file_stamp(path: &Path) -> Option<(u64, i64)> {
    let meta = fs::metadata(path).ok()?;
    let modified = meta.modified().ok()?;
    let mtime_ns = match modified.duration_since(UNIX_EPOCH) {
        Ok(dur) => dur.as_nanos().min(i64::MAX as u128) as i64,
        Err(err) => -(err.duration().as_nanos().min(i64::MAX as u128) as i64),
    };
    Some((meta.len(), mtime_ns))
}

fn resolve_map_pcd_path(path: &Path) -> PathBuf {
    if path.is_dir() {
        path.join("map.pcd")
    } else {
        path.to_path_buf()
    }
}

pub struct NativeRelocalizer {
    cfg: NativeRelocalizerConfig,
    map_icp: Arc<MapIcp>,
    progress: Arc<RelocalizationProgress>,
    chunk_store: SpatialChunkStore,
    global_localizer: Box<dyn GlobalLocalizer>,
    saved_pose_candidates: Vec<LtSlamPose3d>,
    metadata: LoadedMapMetadata,
    chunked: bool,
    active_center: Option<(f64, f64)>,
    map_path: Option<PathBuf>,
    loaded_file_stamp: Option<(u64, i64)>,
    loaded_semantic_stamp: Option<(u64, i64)>,
    map_loaded: bool,
    semantic_loaded: bool,
    direct_cloud: Vec<ChunkPoint>,
}

impl NativeRelocalizer {
    pub fn new(cfg: NativeRelocalizerConfig) -> Self {
        let bbs = cfg.bbs3d.clone();
        Self::with_bbs3d(cfg, bbs)
    }

    pub fn with_bbs3d(mut cfg: NativeRelocalizerConfig, bbs_cfg: Bbs3dConfig) -> Self {
        cfg.bbs3d = bbs_cfg.clone();
        Self::with_global_localizer(cfg, Box::new(Bbs3dGlobalLocalizer::new(bbs_cfg)))
    }

    pub fn with_global_localizer(
        cfg: NativeRelocalizerConfig,
        global_localizer: Box<dyn GlobalLocalizer>,
    ) -> Self {
        Self {
            map_icp: Arc::new(MapIcp::new(cfg.map_icp)),
            progress: Arc::new(RelocalizationProgress::default()),
            chunk_store: SpatialChunkStore::default(),
            global_localizer,
            saved_pose_candidates: Vec::new(),
            metadata: LoadedMapMetadata::default(),
            chunked: false,
            active_center: None,
            map_path: None,
            loaded_file_stamp: None,
            loaded_semantic_stamp: None,
            map_loaded: false,
            semantic_loaded: false,
            direct_cloud: Vec::new(),
            cfg,
        }
    }

    pub fn progress_handle(&self) -> Arc<RelocalizationProgress> {
        Arc::clone(&self.progress)
    }

    pub fn set_global_localizer(&mut self, mut global_localizer: Box<dyn GlobalLocalizer>) {
        if global_localizer.available() {
            if self.chunked {
                if let Some(full_pts) = self
                    .map_path
                    .as_deref()
                    .and_then(|p| load_finite_chunk_points(p))
                {
                    let _ = global_localizer.set_map(&full_pts);
                } else if !self.direct_cloud.is_empty() {
                    let _ = global_localizer.set_map(&self.direct_cloud);
                }
            } else if !self.direct_cloud.is_empty() {
                let _ = global_localizer.set_map(&self.direct_cloud);
            }
        }
        self.global_localizer = global_localizer;
    }

    pub fn set_config(&mut self, cfg: NativeRelocalizerConfig) {
        let map_icp_cfg = cfg.map_icp;
        let bbs3d_cfg = cfg.bbs3d.clone();
        self.cfg = cfg;
        self.map_icp.set_config(map_icp_cfg);
        if self.global_localizer.update_bbs3d_config(&bbs3d_cfg) && self.map_loaded {
            if self.chunked {
                let loaded_from_pcd = self
                    .map_path
                    .as_deref()
                    .and_then(|p| self.global_localizer.load_map_from_pcd(p).ok())
                    .unwrap_or(false);
                if !loaded_from_pcd {
                    if let Some(full_pts) = self
                        .map_path
                        .as_deref()
                        .and_then(|p| load_finite_chunk_points(p))
                    {
                        let _ = self.global_localizer.set_map(&full_pts);
                    } else if !self.direct_cloud.is_empty() {
                        let _ = self.global_localizer.set_map(&self.direct_cloud);
                    }
                }
            } else if !self.direct_cloud.is_empty() {
                let _ = self.global_localizer.set_map(&self.direct_cloud);
                if let Some(p) = self.map_path.as_deref() {
                    self.global_localizer.save_map_cache_for_pcd(p);
                }
            }
        }
    }

    pub fn config(&self) -> NativeRelocalizerConfig {
        self.cfg.clone()
    }

    pub fn bbs3d_config(&self) -> Option<Bbs3dConfig> {
        self.global_localizer.bbs3d_config()
    }

    pub fn map_icp(&self) -> &Arc<MapIcp> {
        &self.map_icp
    }

    pub fn global_cancel_flag(&self) -> Option<Arc<AtomicBool>> {
        self.global_localizer.cancel_flag()
    }

    pub fn has_map(&self) -> bool {
        self.map_loaded && self.map_icp.has_map()
    }

    pub fn metadata(&self) -> LoadedMapMetadata {
        self.metadata
    }

    pub fn saved_pose_candidates(&self) -> &[LtSlamPose3d] {
        &self.saved_pose_candidates
    }

    pub fn global_localizer_available(&self) -> bool {
        self.global_localizer.available()
    }

    pub fn is_chunked(&self) -> bool {
        self.chunked
    }

    pub fn semantic_loaded(&self) -> bool {
        self.semantic_loaded
    }

    pub fn saved_map_cloud(&self) -> &[ChunkPoint] {
        &self.direct_cloud
    }

    pub fn map_path(&self) -> Option<&Path> {
        self.map_path.as_deref()
    }

    /// Returns true if the requested map path matches the currently loaded map
    /// and its on-disk file stamp is unchanged.
    pub fn matches_loaded_map(&self, path: &Path) -> bool {
        if !self.has_map() {
            return false;
        }
        let Some(loaded_path) = self.map_path.as_deref() else {
            return false;
        };
        let pcd_path = resolve_map_pcd_path(path);
        let same_path = loaded_path == pcd_path
            || match (fs::canonicalize(loaded_path), fs::canonicalize(&pcd_path)) {
                (Ok(a), Ok(b)) => a == b,
                _ => false,
            };
        if !same_path {
            return false;
        }
        let map_dir = pcd_path.parent().unwrap_or_else(|| Path::new(""));
        let semantic_path = map_dir.join(SEMANTIC_MAP_ARTIFACT_FILENAME);
        let current_semantic_stamp = semantic_path.is_file().then(|| file_stamp(&semantic_path)).flatten();
        if self.semantic_loaded {
            return self.loaded_file_stamp == file_stamp(&pcd_path)
                && self.loaded_semantic_stamp.is_some()
                && current_semantic_stamp == self.loaded_semantic_stamp;
        }
        if current_semantic_stamp.is_some() {
            return false;
        }
        self.loaded_file_stamp.is_some() && file_stamp(&pcd_path) == self.loaded_file_stamp
    }

    /// Re-reads lightweight pose candidates (`poses.txt` / `track_seed.json`)
    /// when reusing an already-loaded map across mode transitions.
    pub fn refresh_saved_pose_candidates(&mut self) {
        if let Some(pcd_path) = self.map_path.as_deref() {
            self.saved_pose_candidates = load_saved_pose_candidates(pcd_path);
        }
    }

    pub fn cancel(&self) {
        self.map_icp.cancel();
        self.global_localizer.cancel();
    }

    pub fn clear_cancel(&self) {
        self.map_icp.clear_cancel();
        self.global_localizer.clear_cancel();
    }

    pub fn clear(&mut self) {
        self.map_icp.clear();
        self.global_localizer.clear_map();
        self.chunk_store = SpatialChunkStore::default();
        self.saved_pose_candidates.clear();
        self.metadata = LoadedMapMetadata::default();
        self.chunked = false;
        self.active_center = None;
        self.map_path = None;
        self.loaded_file_stamp = None;
        self.loaded_semantic_stamp = None;
        self.map_loaded = false;
        self.semantic_loaded = false;
        self.direct_cloud.clear();
    }

    /// Loads a map directory or `.pcd` file.
    /// Priority: sibling `semantic_map.bin` -> `SpatialChunkStore::open_or_build` on `map.pcd`.
    pub fn load_map(&mut self, path: &Path) -> Result<LoadedMapMetadata, String> {
        self.clear();
        let pcd_path = resolve_map_pcd_path(path);
        let map_dir = pcd_path.parent().unwrap_or_else(|| Path::new(""));
        self.saved_pose_candidates = load_saved_pose_candidates(&pcd_path);

        let semantic_path = map_dir.join(SEMANTIC_MAP_ARTIFACT_FILENAME);
        if semantic_path.is_file() {
            if let Ok((_, snapshot)) = self.map_icp.load_semantic_map(&semantic_path) {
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
                if self.global_localizer.available() {
                    let _ = self.global_localizer.set_map(&pts);
                }
                self.metadata = self.map_icp.metadata();
                self.direct_cloud = pts;
                self.loaded_file_stamp = file_stamp(&pcd_path);
                self.loaded_semantic_stamp = file_stamp(&semantic_path);
                self.map_path = Some(pcd_path);
                self.map_loaded = true;
                self.semantic_loaded = true;
                return Ok(self.metadata);
            }
        }

        let opened = self.chunk_store.open_or_build(
            &pcd_path,
            self.cfg.chunk_size_m,
            self.cfg.min_points_for_chunking,
        );
        if !opened.ok {
            return Err(opened.error);
        }

        self.metadata = opened.metadata;
        self.chunked = opened.chunked;
        self.map_path = Some(pcd_path.clone());

        if !opened.chunked {
            let map_icp = &self.map_icp;
            let global_localizer = &mut self.global_localizer;
            let direct_cloud = &opened.direct_cloud;
            let icp_res = std::thread::scope(|s| {
                let bbs_handle = if global_localizer.available() {
                    Some(s.spawn(|| {
                        if !global_localizer.try_load_map_cache(&pcd_path) {
                            if global_localizer.set_map(direct_cloud).is_ok() {
                                global_localizer.save_map_cache_for_pcd(&pcd_path);
                            }
                        }
                    }))
                } else {
                    None
                };
                let res = map_icp.set_map_points(direct_cloud);
                if let Some(h) = bbs_handle {
                    let _ = h.join();
                }
                res
            });
            icp_res?;
            self.direct_cloud = opened.direct_cloud;
        } else {
            let seed_xy = self
                .saved_pose_candidates
                .first()
                .map(|p| (p.x, p.y))
                .or_else(|| self.chunk_store.nearest_tile_center(0.0, 0.0))
                .unwrap_or((0.0, 0.0));
            let local_pts =
                self.chunk_store
                    .load_radius(seed_xy.0, seed_xy.1, self.cfg.chunk_load_radius_m);
            if local_pts.is_empty() {
                return Err("chunked_map_empty_window".to_owned());
            }
            let covers_full_map = self.metadata.point_count > 0
                && local_pts.len() >= self.metadata.point_count;
            let map_icp = &self.map_icp;
            let global_localizer = &mut self.global_localizer;
            let icp_res = std::thread::scope(|s| {
                let bbs_handle = if global_localizer.available() {
                    Some(s.spawn(|| {
                        // Reuse bbs3d.cache.bin when fresh; otherwise build directly from PCD or in-memory full window.
                        if global_localizer.try_load_map_cache(&pcd_path) {
                            return;
                        }
                        if covers_full_map {
                            if global_localizer.set_map(&local_pts).is_ok() {
                                global_localizer.save_map_cache_for_pcd(&pcd_path);
                            }
                        } else if matches!(global_localizer.load_map_from_pcd(&pcd_path), Ok(true)) {
                            return;
                        } else if let Some(full_pts) = load_finite_chunk_points(&pcd_path) {
                            let _ = global_localizer.set_map(&full_pts);
                        } else {
                            let _ = global_localizer.set_map(&local_pts);
                        }
                    }))
                } else {
                    None
                };
                let res = map_icp.set_map_points(&local_pts);
                if let Some(h) = bbs_handle {
                    let _ = h.join();
                }
                res
            });
            icp_res?;
            self.active_center = Some(seed_xy);
            self.direct_cloud = local_pts;
        }

        self.loaded_file_stamp = file_stamp(&pcd_path);
        self.loaded_semantic_stamp = None;
        self.map_loaded = true;
        Ok(self.metadata)
    }

    /// Loads an in-memory cloud directly (used by unit/integration tests and live handoffs).
    pub fn load_points(
        &mut self,
        points: &[ChunkPoint],
        saved_poses: Vec<Pose3d>,
    ) -> Result<LoadedMapMetadata, String> {
        self.clear();
        self.map_icp.set_map_points(points)?;
        if self.global_localizer.available() {
            let _ = self.global_localizer.set_map(points);
        }
        self.metadata = self.map_icp.metadata();
        self.saved_pose_candidates = saved_poses.iter().map(pose_to_lt).collect();
        self.direct_cloud = points.to_vec();
        self.map_loaded = true;
        Ok(self.metadata)
    }

    pub fn ensure_local_map_around(&mut self, x: f64, y: f64) -> Result<(), String> {
        if !self.chunked || !self.chunk_store.is_open() {
            return Ok(());
        }
        if let Some((cx, cy)) = self.active_center {
            if (x - cx).hypot(y - cy) < self.cfg.recenter_distance_m {
                return Ok(());
            }
        }
        let local_pts = self
            .chunk_store
            .load_radius(x, y, self.cfg.chunk_load_radius_m);
        if local_pts.is_empty() {
            return Ok(());
        }
        self.map_icp.set_map_points(&local_pts)?;
        self.active_center = Some((x, y));
        Ok(())
    }

    /// Seeded relocalization or periodic prediction refinement against the loaded map.
    pub fn relocalize(
        &mut self,
        scan_body: &[ChunkPoint],
        odom_body: &Pose3d,
        guess_map_body: &Pose3d,
        refine_prediction: bool,
    ) -> RelocalizeOutcome {
        if !self.has_map() {
            return RelocalizeOutcome {
                engine: if refine_prediction {
                    "icp_refine"
                } else {
                    "seeded_gicp"
                }
                .to_owned(),
                message: "map_not_loaded".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }
        if !guess_map_body.is_finite() || !odom_body.is_finite() {
            return RelocalizeOutcome {
                engine: if refine_prediction {
                    "icp_refine"
                } else {
                    "seeded_gicp"
                }
                .to_owned(),
                message: "invalid_pose_input".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }

        if !refine_prediction {
            self.progress.reset();
            self.progress.set(RELOC_PHASE_ICP_REFINE, 350);
        }
        let _ = self.ensure_local_map_around(guess_map_body.x, guess_map_body.y);
        let odom_lt = pose_to_lt(odom_body);
        let raw_guess = pose_to_matrix(&pose_to_lt(guess_map_body));
        let is_yaw_only_seed =
            guess_map_body.qx.abs() < 1.0e-12 && guess_map_body.qy.abs() < 1.0e-12;
        let seed_mat = if refine_prediction || !is_yaw_only_seed {
            raw_guess
        } else {
            with_measured_tilt(&raw_guess, &odom_lt)
        };
        let gen = self.map_icp.generation();

        let filtered = filter_scan_by_range(scan_body, self.cfg.scan_max_range_m);
        let icp_scan = filtered.as_deref().unwrap_or(scan_body);
        let icp = if refine_prediction {
            self.map_icp.refine(icp_scan, &seed_mat, Some(gen))
        } else {
            self.progress.set(RELOC_PHASE_ICP_REFINE, 600);
            let res = self.map_icp.verify_seed(icp_scan, &seed_mat, Some(gen));
            self.progress.set(RELOC_PHASE_ICP_REFINE, 950);
            res
        };

        let engine = if refine_prediction {
            "icp_refine"
        } else {
            "seeded_gicp"
        };
        if icp.cancelled {
            return RelocalizeOutcome {
                cancelled: true,
                engine: engine.to_owned(),
                message: "relocalization_cancelled".to_owned(),
                icp,
                ..RelocalizeOutcome::default()
            };
        }
        if !icp.ok {
            return RelocalizeOutcome {
                engine: engine.to_owned(),
                message: icp.message.clone(),
                icp,
                ..RelocalizeOutcome::default()
            };
        }

        let (map_body_lt, map_odom_lt) = compose_map_odom(&icp.transform_col_major, &odom_lt);
        RelocalizeOutcome {
            ok: true,
            cancelled: false,
            ambiguous: false,
            engine: engine.to_owned(),
            message: icp.message.clone(),
            map_body: lt_to_pose(map_body_lt),
            map_odom: lt_to_pose(map_odom_lt),
            icp,
        }
    }

    fn passes_global_quality(&self, icp: &MapIcpResult) -> bool {
        icp.ok
            && icp.fitness >= 0.0
            && icp.fitness <= self.cfg.global_max_fitness
            && icp.overlap_inlier_ratio >= self.cfg.global_min_overlap
    }

    /// Global relocalization: tries saved `poses.txt` endpoint candidates first,
    /// then delegates to the plugged `GlobalLocalizer` + `MapIcp::refine`.
    pub fn global_relocalize(
        &mut self,
        scan_body: &[ChunkPoint],
        odom_body: &Pose3d,
    ) -> RelocalizeOutcome {
        if !self.has_map() {
            return RelocalizeOutcome {
                engine: "global_relocalize".to_owned(),
                message: "map_not_loaded".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }
        self.progress.reset();
        let odom_lt = pose_to_lt(odom_body);
        let filtered = filter_scan_by_range(scan_body, self.cfg.scan_max_range_m);
        let icp_scan = filtered.as_deref().unwrap_or(scan_body);

        // Phase 1: Saved-pose endpoint verification (`poses.txt`).
        let mut last_saved_icp = MapIcpResult::default();
        if !self.saved_pose_candidates.is_empty() {
            let candidates = self.saved_pose_candidates.clone();
            let total_cands = candidates.len().max(1) as u32;
            self.progress.set(RELOC_PHASE_SAVED_POSE, 100);
            let mut evals = Vec::with_capacity(candidates.len());
            let mut icp_results = Vec::with_capacity(candidates.len());

            for (cand_idx, cand) in candidates.iter().enumerate() {
                let _ = self.ensure_local_map_around(cand.x, cand.y);
                let gen = self.map_icp.generation();
                let seed_mat = with_measured_tilt(&pose_to_matrix(cand), &odom_lt);
                let res = self.map_icp.verify_seed(icp_scan, &seed_mat, Some(gen));
                self.progress.set(
                    RELOC_PHASE_SAVED_POSE,
                    100 + ((cand_idx as u32 + 1) * 100) / total_cands,
                );
                // Require the same overlap/fitness bar as Phase 2 so a 180-deg flipped scan
                // in a symmetric corridor falls through to full 360-deg global search.
                let status = if res.cancelled {
                    LT_SLAM_CANDIDATE_CANCELLED
                } else if res.generation_mismatch {
                    LT_SLAM_CANDIDATE_GEN_MISMATCH
                } else if self.passes_global_quality(&res) {
                    LT_SLAM_CANDIDATE_OK
                } else {
                    LT_SLAM_CANDIDATE_FAILED
                };
                evals.push(LtSlamSavedCandidateEval {
                    map_body_col_major: res.transform_col_major,
                    quality: res.fitness,
                    status,
                    _pad: [0; 7],
                });
                let stop = res.cancelled || res.generation_mismatch;
                last_saved_icp = res.clone();
                icp_results.push(res);
                if stop {
                    break;
                }
            }

            let selected = select_saved_pose_candidate(&evals, &odom_lt);
            match selected.status {
                LT_SLAM_SAVED_SELECT_OK => {
                    let idx = selected.selected_index.max(0) as usize;
                    let icp = icp_results.get(idx).cloned().unwrap_or_default();
                    return RelocalizeOutcome {
                        ok: true,
                        cancelled: false,
                        ambiguous: false,
                        engine: "saved_pose_icp".to_owned(),
                        message: "saved_pose_verified".to_owned(),
                        map_body: lt_to_pose(selected.map_body),
                        map_odom: lt_to_pose(selected.map_odom),
                        icp,
                    };
                }
                LT_SLAM_SAVED_SELECT_CANCELLED => {
                    return RelocalizeOutcome {
                        cancelled: true,
                        engine: "saved_pose_icp".to_owned(),
                        message: "relocalization_cancelled".to_owned(),
                        icp: last_saved_icp,
                        ..RelocalizeOutcome::default()
                    };
                }
                LT_SLAM_SAVED_SELECT_GEN_MISMATCH => {
                    return RelocalizeOutcome {
                        engine: "saved_pose_icp".to_owned(),
                        message: "map_generation_changed".to_owned(),
                        icp: last_saved_icp,
                        ..RelocalizeOutcome::default()
                    };
                }
                LT_SLAM_SAVED_SELECT_AMBIGUOUS => {
                    // Fall through to Phase 2 global BBS3D when available instead of aborting early.
                    if !(self.global_localizer.available() && self.global_localizer.has_map()) {
                        return RelocalizeOutcome {
                            ok: false,
                            cancelled: false,
                            ambiguous: true,
                            engine: "saved_pose_icp".to_owned(),
                            message: "saved_pose_ambiguous".to_owned(),
                            icp: last_saved_icp,
                            ..RelocalizeOutcome::default()
                        };
                    }
                }
                _ => {}
            }
        }

        // Phase 2: Pluggable global localizer (e.g. BBS3D) + ICP refinement.
        if self.global_localizer.available() && self.global_localizer.has_map() {
            self.progress.set(RELOC_PHASE_GLOBAL_SEARCH, 200);
            let body_to_level = body_to_gravity_frame(&odom_lt);
            let gl_res = self.global_localizer.localize_with_progress(
                scan_body,
                &body_to_level,
                Some(&self.progress.bbs_permille),
            );
            if self.map_icp.is_cancelled()
                || self
                    .global_localizer
                    .cancel_flag()
                    .is_some_and(|f| f.load(Ordering::Acquire))
            {
                return RelocalizeOutcome {
                    cancelled: true,
                    engine: "bbs3d_gicp".to_owned(),
                    message: "relocalization_cancelled".to_owned(),
                    ..RelocalizeOutcome::default()
                };
            }
            if !gl_res.success {
                return RelocalizeOutcome {
                    engine: "bbs3d_gicp".to_owned(),
                    message: if gl_res.message.is_empty() {
                        "global_localization_failed".to_owned()
                    } else {
                        gl_res.message
                    },
                    ..RelocalizeOutcome::default()
                };
            }

            self.progress.set(RELOC_PHASE_ICP_REFINE, 900);
            let guess_x = gl_res.pose_col_major[12] as f64;
            let guess_y = gl_res.pose_col_major[13] as f64;
            let _ = self.ensure_local_map_around(guess_x, guess_y);
            let gen = self.map_icp.generation();
            let refined = self
                .map_icp
                .refine(icp_scan, &gl_res.pose_col_major, Some(gen));
            self.progress.set(RELOC_PHASE_ICP_REFINE, 970);
            if refined.cancelled {
                return RelocalizeOutcome {
                    cancelled: true,
                    engine: "bbs3d_gicp".to_owned(),
                    message: "relocalization_cancelled".to_owned(),
                    icp: refined,
                    ..RelocalizeOutcome::default()
                };
            }
            if !self.passes_global_quality(&refined) {
                return RelocalizeOutcome {
                    engine: "bbs3d_gicp".to_owned(),
                    message: "global_icp_quality_rejected".to_owned(),
                    icp: refined,
                    ..RelocalizeOutcome::default()
                };
            }

            let (map_body_lt, map_odom_lt) =
                compose_map_odom(&refined.transform_col_major, &odom_lt);
            return RelocalizeOutcome {
                ok: true,
                cancelled: false,
                ambiguous: false,
                engine: "bbs3d_gicp".to_owned(),
                message: "global_relocalized".to_owned(),
                map_body: lt_to_pose(map_body_lt),
                map_odom: lt_to_pose(map_odom_lt),
                icp: refined,
            };
        }

        if !self.saved_pose_candidates.is_empty() {
            RelocalizeOutcome {
                engine: "saved_pose_icp".to_owned(),
                message: "saved_pose_icp_failed".to_owned(),
                icp: last_saved_icp,
                ..RelocalizeOutcome::default()
            }
        } else {
            RelocalizeOutcome {
                engine: "bbs3d_gicp".to_owned(),
                message: "global_localizer_unavailable".to_owned(),
                ..RelocalizeOutcome::default()
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::semantic_map_client::{write_semantic_map_binary_atomic, SemanticMapBinaryChunk};

    #[test]
    fn semantic_reloc_invalidates_on_pcd_change() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_native_reloc_stamp_{}",
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let pcd_path = dir.join("map.pcd");
        fs::write(
            &pcd_path,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA ascii\n0 0 0\n1 0 0\n",
        )
        .unwrap();

        let mut chunk = SemanticMapBinaryChunk {
            generation: 1,
            voxel_size_m: 0.2,
            frame_id: "map".to_owned(),
            taxonomy: "lingtu-room".to_owned(),
            taxonomy_version: 1,
            ..SemanticMapBinaryChunk::default()
        };
        for i in 0..4 {
            chunk.index_x.push(i);
            chunk.index_y.push(0);
            chunk.index_z.push(0);
            chunk.center_x_m.push(i as f32);
            chunk.center_y_m.push(0.0);
            chunk.center_z_m.push(0.0);
            chunk.occupancy_probability.push(0.9);
            chunk.hit_count.push(2);
            chunk.miss_count.push(0);
            chunk.point_count.push(2);
            chunk.mean_x_m.push(i as f32);
            chunk.mean_y_m.push(0.0);
            chunk.mean_z_m.push(0.0);
            chunk.covariance_xx.push(0.0);
            chunk.covariance_xy.push(0.0);
            chunk.covariance_xz.push(0.0);
            chunk.covariance_yy.push(0.0);
            chunk.covariance_yz.push(0.0);
            chunk.covariance_zz.push(0.0);
            chunk.dominant_label.push(1);
            chunk.semantic_confidence.push(0.9);
        }
        write_semantic_map_binary_atomic(&dir.join(SEMANTIC_MAP_ARTIFACT_FILENAME), &chunk).unwrap();

        let mut reloc = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc.load_map(&dir).is_ok());
        assert!(reloc.matches_loaded_map(&dir));

        // Rewriting map.pcd with a different size invalidates semantic_loaded cache even if semantic_map.bin wasn't touched.
        fs::write(
            &pcd_path,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 3\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 3\nDATA ascii\n0 0 0\n1 0 0\n2 0 0\n",
        )
        .unwrap();
        assert!(!reloc.matches_loaded_map(&dir));
        let _ = fs::remove_dir_all(&dir);
    }

    // Verify NativeRelocalizer writes bbs3d.cache.bin, hits it on reload, and invalidates on rewrite.
    #[test]
    fn bbs3d_cache_hits_and_invalidates() {
        let dir = std::env::temp_dir().join(format!(
            "lt_bbs3d_reloc_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let pcd_path = dir.join("map.pcd");
        let mut pts = Vec::new();
        for ix in -10..=10 {
            for iy in -10..=10 {
                pts.push(lingtu_map_core_rs::common::LtMapPointXyz {
                    x: ix as f32 * 0.4,
                    y: iy as f32 * 0.4,
                    z: 0.0,
                });
            }
        }
        lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file(&pcd_path, &pts).unwrap();

        let mut reloc = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc.load_map(&dir).is_ok());
        let cache_path = dir.join(BBS3D_CACHE_FILENAME);
        assert!(cache_path.is_file());

        let mut reloc2 = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc2.load_map(&dir).is_ok());
        let sample: Vec<ChunkPoint> = pts
            .iter()
            .step_by(8)
            .map(|p| ChunkPoint {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: 0.0,
            })
            .collect();
        let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        let r1 = reloc.global_localizer.localize(&sample, &ident);
        let r2 = reloc2.global_localizer.localize(&sample, &ident);
        assert_eq!(r1.success, r2.success);
        assert_eq!(r1.score_percentage, r2.score_percentage);

        // Rewrite map.pcd with different size so cache misses and regenerates.
        pts.push(lingtu_map_core_rs::common::LtMapPointXyz {
            x: 5.0,
            y: 5.0,
            z: 1.0,
        });
        lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file(&pcd_path, &pts).unwrap();
        let mut reloc3 = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc3.load_map(&dir).is_ok());
        assert!(cache_path.is_file());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn scan_range_filter_behavior() {
        let mk_pts = |near: usize, far: usize| -> Vec<ChunkPoint> {
            let mut pts = Vec::with_capacity(near + far);
            for i in 0..near {
                pts.push(ChunkPoint {
                    x: 1.0 + (i as f32) * 0.05,
                    y: 0.0,
                    z: 0.0,
                    intensity: 0.0,
                });
            }
            for i in 0..far {
                pts.push(ChunkPoint {
                    x: 15.0 + (i as f32) * 0.05,
                    y: 0.0,
                    z: 0.0,
                    intensity: 0.0,
                });
            }
            pts
        };

        let pts = mk_pts(55, 10);
        assert!(filter_scan_by_range(&pts, 0.0).is_none());
        assert!(filter_scan_by_range(&pts, -5.0).is_none());
        let kept = filter_scan_by_range(&pts, 12.0).expect("filtered scan");
        assert_eq!(kept.len(), 55);
        assert!(kept.iter().all(|p| p.x <= 12.0));

        let too_few = mk_pts(49, 20);
        assert!(filter_scan_by_range(&too_few, 12.0).is_none());
    }

    // Release benchmark measuring PCD load, cold/warm BBS3D pyramid setup, and localize parity.
    #[test]
    #[ignore]
    fn bench_bbs3d_load_wall() {
        use std::time::Instant;
        let src_pcd = PathBuf::from(
            r"D:\inovxio\brain\lingtu\artifacts\maps\wall-repair-20261107\native-auto\map.pcd",
        );
        if !src_pcd.is_file() {
            return;
        }
        let tmp = std::env::temp_dir().join(format!("lt_bbs_wall_{}", std::process::id()));
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(&tmp).unwrap();
        let pcd_path = tmp.join("map.pcd");
        if fs::hard_link(&src_pcd, &pcd_path).is_err() {
            fs::copy(&src_pcd, &pcd_path).unwrap();
        }

        let t_pcd = Instant::now();
        let raw = lingtu_map_core_rs::pcd::load_pcd_file(&pcd_path).unwrap();
        let load_pcd_ms = t_pcd.elapsed().as_secs_f64() * 1e3;
        let n_pts = raw.len();
        let sample: Vec<ChunkPoint> = raw
            .iter()
            .step_by((raw.len() / 200).max(1))
            .take(200)
            .map(|p| ChunkPoint {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: 0.0,
            })
            .collect();
        drop(raw);

        let mut bbs = Bbs3dGlobalLocalizer::new(Bbs3dConfig::indoor_field());
        let t_cold = Instant::now();
        assert!(bbs.load_map_from_pcd(&pcd_path).unwrap());
        let cold_ms = t_cold.elapsed().as_secs_f64() * 1e3;
        let pyr_mb = bbs.inner.pyramid_memory_bytes() as f64 / (1024.0 * 1024.0);
        let cache_mb = fs::metadata(tmp.join(BBS3D_CACHE_FILENAME))
            .map(|m| m.len() as f64 / (1024.0 * 1024.0))
            .unwrap_or(0.0);
        drop(bbs);

        let mut bbs2 = Bbs3dGlobalLocalizer::new(Bbs3dConfig::indoor_field());
        let t_warm = Instant::now();
        assert!(bbs2.load_map_from_pcd(&pcd_path).unwrap());
        let warm_ms = t_warm.elapsed().as_secs_f64() * 1e3;

        let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        let loc = bbs2.localize(&sample, &ident);
        println!(
            "[BBS3D_LOAD_WALL] pts={n_pts} | load_pcd_ms={load_pcd_ms:.1} | cold_ms={cold_ms:.1} | warm_ms={warm_ms:.1} | pyr_mb={pyr_mb:.2} | cache_mb={cache_mb:.2} | loc_ok={} score={:.3}",
            loc.success, loc.score_percentage
        );
        let _ = fs::remove_dir_all(&tmp);
    }
}
