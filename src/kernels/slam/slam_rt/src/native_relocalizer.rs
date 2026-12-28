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

use lingtu_map_core_rs::common::LtMapPointXyz;
use lingtu_slam_core::bbs3d::{
    Bbs3dConfig, Bbs3dLocalizer, Bbs3dResult, DEFAULT_LOCAL_TILE_HALF_EXTENTS_M,
};
use lingtu_slam_core::icp_core::PreparedTargetCloud;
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
    pub timed_out: bool,
    pub pose_col_major: [f32; 16],
    pub score_percentage: f64,
    pub elapsed_ms: f64,
    pub message: String,
}

impl Default for GlobalLocalizationResult {
    fn default() -> Self {
        Self {
            success: false,
            timed_out: false,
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
const PHASE1_PRESCREEN_MIN_SCORE: f64 = 0.35;
const BBS3D_RUNNER_UP_SCORE_MARGIN: f64 = 0.08;
const STACKED_FLOOR_PROBE_MIN_SCORE: f64 = 0.72;
const CROSS_FLOOR_AMBIGUITY_MIN_DZ_M: f64 = 1.8;
const CROSS_FLOOR_AMBIGUITY_MIN_OVERLAP: f64 = 0.80;
const CROSS_FLOOR_AMBIGUITY_MAX_FITNESS: f64 = 0.025;
const CROSS_FLOOR_AMBIGUITY_OVERLAP_GAP: f64 = 0.10;
const AMBIGUITY_SEP_XY_M: f64 = 0.75;
const AMBIGUITY_SEP_Z_M: f64 = 0.30;
const AMBIGUITY_SEP_YAW_RAD: f64 = 15.0 * std::f64::consts::PI / 180.0;
const LOCAL_RECOVERY_HALF_XY_M: f64 = 8.0;
const LOCAL_RECOVERY_HALF_Z_M: f64 = 2.0;
const MULTI_FLOOR_Z_SPAN_M: f64 = 2.5;
const MULTI_FLOOR_TOTAL_Z_SPAN_M: f64 = 4.5;
const OUTDOOR_FALLBACK_MAX_RANGE_M: f64 = 45.0;
const DEGENERATE_TRACK_COV_TRACE: f64 = 1.0;
const MAX_PREPARED_CHUNK_CACHE: usize = 8;
const LOCAL_CROP_POINT_THRESHOLD: usize = 60_000;
const LOCAL_TILE_RECENTER_Z_M: f64 = 4.0;

fn scan_vertical_span_m(scan_body: &[ChunkPoint], odom_lt: &LtSlamPose3d) -> f64 {
    let r = body_to_gravity_frame(odom_lt);
    let (mut zmin, mut zmax) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in scan_body {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            continue;
        }
        let gz = r[6] * (p.x as f64) + r[7] * (p.y as f64) + r[8] * (p.z as f64);
        if gz.is_finite() {
            zmin = zmin.min(gz);
            zmax = zmax.max(gz);
        }
    }
    if zmax >= zmin {
        zmax - zmin
    } else {
        0.0
    }
}

fn is_degenerate_cov_trace(trace: f64) -> bool {
    !trace.is_finite() || trace < 0.0 || trace > DEGENERATE_TRACK_COV_TRACE
}

struct CachedPreparedChunk {
    center: [f64; 3],
    has_z_crop: bool,
    prepared: Arc<PreparedTargetCloud>,
    metadata: LoadedMapMetadata,
}

fn chunk_covers_query(
    center: [f64; 3],
    has_z_crop: bool,
    x: f64,
    y: f64,
    z: Option<f64>,
    recenter_xy: f64,
) -> bool {
    if (x - center[0]).hypot(y - center[1]) >= recenter_xy {
        return false;
    }
    if !has_z_crop {
        return true;
    }
    match z {
        Some(qz) => (qz - center[2]).abs() < LOCAL_TILE_RECENTER_Z_M,
        None => false,
    }
}

fn cache_path_for_source(source_path: &Path) -> PathBuf {
    source_path.with_file_name(BBS3D_CACHE_FILENAME)
}

fn bbs3d_result_to_candidates(
    res: Bbs3dResult,
) -> (GlobalLocalizationResult, Vec<([f32; 16], f64)>) {
    let pose_col_major = res.pose_to_col_major_f32();
    let runner_ups = res
        .runner_ups
        .iter()
        .map(|c| (c.pose_to_col_major_f32(), c.score_percentage))
        .collect();
    let timed_out = res.timed_out || res.message == "bbs3d_timeout_best_effort";
    (
        GlobalLocalizationResult {
            success: res.success,
            timed_out,
            pose_col_major,
            score_percentage: res.score_percentage,
            elapsed_ms: res.elapsed_ms,
            message: res.message,
        },
        runner_ups,
    )
}

// Probe other floors directly above/below the top BBS3D match so transient clutter
// (>8% dynamic points on the true floor) cannot hide a competing stacked floor.
fn append_stacked_floor_probes<F>(
    best: &GlobalLocalizationResult,
    runner_ups: &mut Vec<([f32; 16], f64)>,
    z_min: f64,
    z_max: f64,
    mut score_pose: F,
) where
    F: FnMut(&[f32; 16]) -> Option<f64>,
{
    if !best.success
        || best.timed_out
        || !best.score_percentage.is_finite()
        || !(z_max - z_min >= MULTI_FLOOR_TOTAL_Z_SPAN_M)
    {
        return;
    }
    let z0 = best.pose_col_major[14] as f64;
    if !z0.is_finite() {
        return;
    }
    if runner_ups.iter().any(|&(p, sc)| {
        sc + BBS3D_RUNNER_UP_SCORE_MARGIN >= best.score_percentage
            && ((p[14] as f64) - z0).abs() >= CROSS_FLOOR_AMBIGUITY_MIN_DZ_M
    }) {
        return;
    }

    // Left-multiply R by R_z(pi) = diag(-1, -1, 1) to test 180 deg reversed stacked corridors
    // while keeping gravity roll/pitch (row 2) identical.
    let mut flip_180 = best.pose_col_major;
    for col in 0..3 {
        flip_180[col * 4] = -flip_180[col * 4];
        flip_180[col * 4 + 1] = -flip_180[col * 4 + 1];
    }

    let mut peaks: Vec<(f64, f64, [f32; 16])> = Vec::new();
    let step = 0.5_f64;
    let steps = ((z_max - z_min) / step).ceil().clamp(0.0, 200.0) as usize;
    for k in 0..=steps {
        let z = (z_min + k as f64 * step).min(z_max);
        if (z - z0).abs() < CROSS_FLOOR_AMBIGUITY_MIN_DZ_M {
            continue;
        }
        for base in [best.pose_col_major, flip_180] {
            let mut cand = base;
            cand[14] = z as f32;
            let Some(sc) = score_pose(&cand) else {
                continue;
            };
            if sc < STACKED_FLOOR_PROBE_MIN_SCORE {
                continue;
            }
            if let Some(existing) = peaks
                .iter_mut()
                .find(|p| (p.1 - z).abs() < CROSS_FLOOR_AMBIGUITY_MIN_DZ_M)
            {
                if sc > existing.0 {
                    *existing = (sc, z, cand);
                }
            } else {
                peaks.push((sc, z, cand));
            }
        }
    }
    peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, _, pose) in peaks.into_iter().take(2) {
        runner_ups.push((pose, best.score_percentage));
    }
}

fn poses_ambiguous_separated(a: &[f32; 16], b: &[f32; 16]) -> bool {
    let dxy = ((a[12] - b[12]) as f64).hypot((a[13] - b[13]) as f64);
    if dxy > AMBIGUITY_SEP_XY_M {
        return true;
    }
    let dz = ((a[14] - b[14]) as f64).abs();
    if dz > AMBIGUITY_SEP_Z_M {
        return true;
    }
    // Relative yaw from R_a * R_b^T:
    let r00 = (a[0] * b[0] + a[4] * b[4] + a[8] * b[8]) as f64;
    let r10 = (a[1] * b[0] + a[5] * b[4] + a[9] * b[8]) as f64;
    r10.atan2(r00).abs() > AMBIGUITY_SEP_YAW_RAD
}

/// Pluggable 3D global localizer interface.
///
/// Phase 2 wraps `lingtu_slam_core::bbs3d::Bbs3dLocalizer` directly behind this
/// trait without modifying `NativeRelocalizer` or `LtlioBackend`.
pub trait GlobalLocalizer: Send + Sync {
    fn available(&self) -> bool;
    fn set_map(&mut self, points: &[ChunkPoint]) -> Result<(), String>;
    fn set_map_xyz(&mut self, points: &[LtMapPointXyz]) -> Result<(), String> {
        let chunks: Vec<ChunkPoint> = points
            .iter()
            .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .map(|p| ChunkPoint {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: 0.0,
            })
            .collect();
        self.set_map(&chunks)
    }
    fn load_map_from_pcd(&mut self, _pcd_path: &Path) -> Result<bool, String> {
        Ok(false)
    }
    fn try_load_map_cache(&mut self, _pcd_path: &Path) -> bool {
        false
    }
    fn save_map_cache_for_pcd(&self, _pcd_path: &Path) {}
    fn has_map(&self) -> bool;
    fn score_pose(&self, _scan_body: &[ChunkPoint], _pose_col_major: &[f32; 16]) -> Option<f64> {
        None
    }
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
    fn localize_candidates_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        progress: Option<&AtomicU32>,
    ) -> (GlobalLocalizationResult, Vec<([f32; 16], f64)>) {
        (
            self.localize_with_progress(scan_body, body_to_level_row_major, progress),
            Vec::new(),
        )
    }
    fn localize_in_range_with_progress(
        &mut self,
        _scan_body: &[ChunkPoint],
        _body_to_level_row_major: &[f64; 9],
        _min_xyz: [f64; 3],
        _max_xyz: [f64; 3],
        _progress: Option<&AtomicU32>,
    ) -> Option<(GlobalLocalizationResult, Vec<([f32; 16], f64)>)> {
        None
    }
    fn trans_search_range(&self) -> Option<([f64; 3], [f64; 3])> {
        None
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

    fn set_map_xyz(&mut self, points: &[LtMapPointXyz]) -> Result<(), String> {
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

    fn score_pose(&self, scan_body: &[ChunkPoint], pose_col_major: &[f32; 16]) -> Option<f64> {
        let scan = chunk_points_to_f32(scan_body);
        Bbs3dLocalizer::score_pose(self, &scan, pose_col_major)
    }

    fn localize(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
    ) -> GlobalLocalizationResult {
        <Self as GlobalLocalizer>::localize_with_progress(
            self,
            scan_body,
            body_to_level_row_major,
            None,
        )
    }

    fn localize_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        progress: Option<&AtomicU32>,
    ) -> GlobalLocalizationResult {
        self.localize_candidates_with_progress(scan_body, body_to_level_row_major, progress)
            .0
    }

    fn localize_candidates_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        progress: Option<&AtomicU32>,
    ) -> (GlobalLocalizationResult, Vec<([f32; 16], f64)>) {
        let scan = chunk_points_to_f32(scan_body);
        let rot = row_major_to_mat3(body_to_level_row_major);
        let res = Bbs3dLocalizer::localize_f32_with_progress(self, &scan, rot, None, progress);
        bbs3d_result_to_candidates(res)
    }

    fn localize_in_range_with_progress(
        &mut self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
        progress: Option<&AtomicU32>,
    ) -> Option<(GlobalLocalizationResult, Vec<([f32; 16], f64)>)> {
        let (orig_min, orig_max) = Bbs3dLocalizer::trans_search_range(self)?;
        let lo = [
            min_xyz[0].max(orig_min[0]),
            min_xyz[1].max(orig_min[1]),
            min_xyz[2].max(orig_min[2]),
        ];
        let hi = [
            max_xyz[0].min(orig_max[0]),
            max_xyz[1].min(orig_max[1]),
            max_xyz[2].min(orig_max[2]),
        ];
        if lo[0] > hi[0] || lo[1] > hi[1] || lo[2] > hi[2] {
            return None;
        }
        if !Bbs3dLocalizer::set_trans_search_range(self, lo, hi) {
            return None;
        }
        let out = self.localize_candidates_with_progress(
            scan_body,
            body_to_level_row_major,
            progress,
        );
        let _ = Bbs3dLocalizer::set_trans_search_range(self, orig_min, orig_max);
        Some(out)
    }

    fn trans_search_range(&self) -> Option<([f64; 3], [f64; 3])> {
        Bbs3dLocalizer::trans_search_range(self)
    }

    fn clear_map(&mut self) {
        Bbs3dLocalizer::clear_map(self);
    }

    fn update_bbs3d_config(&mut self, cfg: &Bbs3dConfig) -> bool {
        Bbs3dLocalizer::update_config(self, cfg.clone())
    }

    fn bbs3d_config(&self) -> Option<Bbs3dConfig> {
        Some(Bbs3dLocalizer::config(self).clone())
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

    fn set_map_xyz(&mut self, points: &[LtMapPointXyz]) -> Result<(), String> {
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
        let cache_path = cache_path_for_source(pcd_path);
        self.inner.load_pyramid_cache(&cache_path, size, mtime_ns)
    }

    fn save_map_cache_for_pcd(&self, pcd_path: &Path) {
        if let Some((size, mtime_ns)) = file_stamp(pcd_path) {
            let cache_path = cache_path_for_source(pcd_path);
            let _ = self.inner.save_pyramid_cache(&cache_path, size, mtime_ns);
        }
    }

    fn load_map_from_pcd(&mut self, pcd_path: &Path) -> Result<bool, String> {
        let Some((size, mtime_ns)) = file_stamp(pcd_path) else {
            return Ok(false);
        };
        let cache_path = cache_path_for_source(pcd_path);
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

    fn score_pose(&self, scan_body: &[ChunkPoint], pose_col_major: &[f32; 16]) -> Option<f64> {
        let scan = chunk_points_to_f32(scan_body);
        self.inner.score_pose(&scan, pose_col_major)
    }

    fn localize(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
    ) -> GlobalLocalizationResult {
        <Self as GlobalLocalizer>::localize_with_progress(
            self,
            scan_body,
            body_to_level_row_major,
            None,
        )
    }

    fn localize_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        progress: Option<&AtomicU32>,
    ) -> GlobalLocalizationResult {
        self.localize_candidates_with_progress(scan_body, body_to_level_row_major, progress)
            .0
    }

    fn localize_candidates_with_progress(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        progress: Option<&AtomicU32>,
    ) -> (GlobalLocalizationResult, Vec<([f32; 16], f64)>) {
        let scan = chunk_points_to_f32(scan_body);
        let rot = row_major_to_mat3(body_to_level_row_major);
        let res = self.inner.localize_f32_with_progress(
            &scan,
            rot,
            Some(&self.cancel_flag),
            progress,
        );
        bbs3d_result_to_candidates(res)
    }

    fn localize_in_range_with_progress(
        &mut self,
        scan_body: &[ChunkPoint],
        body_to_level_row_major: &[f64; 9],
        min_xyz: [f64; 3],
        max_xyz: [f64; 3],
        progress: Option<&AtomicU32>,
    ) -> Option<(GlobalLocalizationResult, Vec<([f32; 16], f64)>)> {
        let (orig_min, orig_max) = self.inner.trans_search_range()?;
        let lo = [
            min_xyz[0].max(orig_min[0]),
            min_xyz[1].max(orig_min[1]),
            min_xyz[2].max(orig_min[2]),
        ];
        let hi = [
            max_xyz[0].min(orig_max[0]),
            max_xyz[1].min(orig_max[1]),
            max_xyz[2].min(orig_max[2]),
        ];
        if lo[0] > hi[0] || lo[1] > hi[1] || lo[2] > hi[2] {
            return None;
        }
        if !self.inner.set_trans_search_range(lo, hi) {
            return None;
        }
        let out = self.localize_candidates_with_progress(
            scan_body,
            body_to_level_row_major,
            progress,
        );
        let _ = self.inner.set_trans_search_range(orig_min, orig_max);
        Some(out)
    }

    fn trans_search_range(&self) -> Option<([f64; 3], [f64; 3])> {
        self.inner.trans_search_range()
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
        self.inner.update_config(cfg.clone())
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
    active_center: Option<[f64; 3]>,
    active_has_z_crop: bool,
    prepared_chunk_cache: Vec<CachedPreparedChunk>,
    map_path: Option<PathBuf>,
    loaded_file_stamp: Option<(u64, i64)>,
    map_loaded: bool,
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
            active_has_z_crop: false,
            prepared_chunk_cache: Vec::new(),
            map_path: None,
            loaded_file_stamp: None,
            map_loaded: false,
            direct_cloud: Vec::new(),
            cfg,
        }
    }

    pub fn progress_handle(&self) -> Arc<RelocalizationProgress> {
        Arc::clone(&self.progress)
    }

    pub fn set_global_localizer(&mut self, global_localizer: Box<dyn GlobalLocalizer>) {
        // Keep full-map BBS3D pyramid lazy until explicit `global_relocalize()`.
        self.global_localizer = global_localizer;
    }

    pub fn set_config(&mut self, cfg: NativeRelocalizerConfig) {
        let map_icp_cfg = cfg.map_icp;
        let bbs3d_cfg = cfg.bbs3d.clone();
        let invalidate_cache = (self.cfg.map_icp.refine_map_resolution
            - map_icp_cfg.refine_map_resolution)
            .abs()
            > 1.0e-9
            || self.cfg.map_icp.max_map_points != map_icp_cfg.max_map_points
            || (self.cfg.chunk_load_radius_m - cfg.chunk_load_radius_m).abs() > 1.0e-9;
        self.cfg = cfg;
        self.map_icp.set_config(map_icp_cfg);
        if invalidate_cache {
            self.prepared_chunk_cache.clear();
        }
        let _ = self.global_localizer.update_bbs3d_config(&bbs3d_cfg);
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
        self.active_has_z_crop = false;
        self.prepared_chunk_cache.clear();
        self.map_path = None;
        self.loaded_file_stamp = None;
        self.map_loaded = false;
        self.direct_cloud.clear();
    }

    /// Loads a map directory or `.pcd` file via `SpatialChunkStore::open_or_build`.
    /// Does not eagerly build a full-map BBS3D pyramid: seeded/manual recovery builds a
    /// compact `+- [28, 28, 12] m` local-tile pyramid on demand, and explicit
    /// `global_relocalize()` lazily builds the full-map pyramid only if invoked.
    pub fn load_map(&mut self, path: &Path) -> Result<LoadedMapMetadata, String> {
        self.clear();
        let pcd_path = resolve_map_pcd_path(path);
        self.saved_pose_candidates = load_saved_pose_candidates(&pcd_path);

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
            self.map_icp.set_map_points(&opened.direct_cloud)?;
            self.direct_cloud = opened.direct_cloud;
        } else {
            let (seed_center, has_z) = self
                .saved_pose_candidates
                .first()
                .map(|p| ([p.x, p.y, p.z], true))
                .or_else(|| {
                    self.chunk_store
                        .nearest_tile_center(0.0, 0.0)
                        .map(|(x, y)| ([x, y, 0.0], false))
                })
                .unwrap_or(([0.0, 0.0, 0.0], false));
            let load_r = if has_z {
                self.local_tile_load_radius_m()
            } else {
                self.cfg.chunk_load_radius_m
            };
            let local_pts = self
                .chunk_store
                .load_radius(seed_center[0], seed_center[1], load_r);
            if local_pts.is_empty() {
                return Err("chunked_map_empty_window".to_owned());
            }
            let installed_z_crop = if has_z {
                let half = self.local_tile_half_extents();
                let c32 = [
                    seed_center[0] as f32,
                    seed_center[1] as f32,
                    seed_center[2] as f32,
                ];
                if self.map_icp.set_map_points_cropped(&local_pts, c32, half).is_ok() {
                    true
                } else {
                    self.map_icp.set_map_points(&local_pts)?;
                    false
                }
            } else {
                self.map_icp.set_map_points(&local_pts)?;
                false
            };
            self.active_center = Some(seed_center);
            self.active_has_z_crop = installed_z_crop;
            self.cache_active_prepared_chunk(seed_center, installed_z_crop);
            self.direct_cloud = local_pts;
        }

        self.loaded_file_stamp = file_stamp(&pcd_path);
        self.map_loaded = true;
        Ok(self.metadata)
    }

    /// Loads an in-memory cloud directly without eagerly building a full-map BBS3D pyramid.
    pub fn load_points(
        &mut self,
        points: &[ChunkPoint],
        saved_poses: Vec<Pose3d>,
    ) -> Result<LoadedMapMetadata, String> {
        self.clear();
        self.map_icp.set_map_points(points)?;
        self.metadata = self.map_icp.metadata();
        self.saved_pose_candidates = saved_poses.iter().map(pose_to_lt).collect();
        self.direct_cloud = points.to_vec();
        self.map_loaded = true;
        Ok(self.metadata)
    }

    /// Lazily populates the full-map `GlobalLocalizer` pyramid on demand (only when an
    /// explicit `global_relocalize()` call needs blind whole-map search).
    pub fn ensure_global_map_loaded(&mut self) -> bool {
        if !self.map_loaded || !self.global_localizer.available() {
            return false;
        }
        if self.global_localizer.has_map() {
            return true;
        }
        if let Some(pcd_path) = self.map_path.as_deref() {
            if self.global_localizer.try_load_map_cache(pcd_path) {
                return true;
            }
            if !self.chunked && !self.direct_cloud.is_empty() {
                if self.global_localizer.set_map(&self.direct_cloud).is_ok() {
                    self.global_localizer.save_map_cache_for_pcd(pcd_path);
                    return true;
                }
                return false;
            }
            match self.global_localizer.load_map_from_pcd(pcd_path) {
                Ok(true) => return true,
                Ok(false) => {
                    if let Some(full_pts) = load_finite_chunk_points(pcd_path) {
                        if self.global_localizer.set_map(&full_pts).is_ok() {
                            self.global_localizer.save_map_cache_for_pcd(pcd_path);
                            return true;
                        }
                    }
                }
                Err(_) => {}
            }
        }
        if !self.direct_cloud.is_empty() {
            return self.global_localizer.set_map(&self.direct_cloud).is_ok();
        }
        false
    }

    fn localize_local_tile_bbs3d(
        &self,
        scan_body: &[ChunkPoint],
        body_to_level: &[f64; 9],
        guess: &Pose3d,
        local_min: [f64; 3],
        local_max: [f64; 3],
    ) -> Option<(GlobalLocalizationResult, Vec<([f32; 16], f64)>)> {
        let bbs_cfg = self
            .global_localizer
            .bbs3d_config()
            .unwrap_or_else(|| self.cfg.bbs3d.clone());
        let tile_radius_m = DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[0]
            .hypot(DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[1]);
        let chunked_pts;
        let source_pts: &[ChunkPoint] = if self.chunked && self.chunk_store.is_open() {
            chunked_pts = self
                .chunk_store
                .load_radius(guess.x, guess.y, tile_radius_m);
            &chunked_pts
        } else {
            &self.direct_cloud
        };
        if source_pts.is_empty() {
            return None;
        }

        let mut local_bbs = Bbs3dLocalizer::new(bbs_cfg);
        let tile_center_z = 0.5 * (local_min[2] + local_max[2]);
        let tile_half_z = (0.5 * (local_max[2] - local_min[2])
            + DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[2])
            .max(DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[2]);
        let tile_half_extents = [
            DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[0],
            DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[1],
            tile_half_z,
        ];
        if !local_bbs.build_local_tile_pyramid(
            source_pts,
            |p| [p.x as f64, p.y as f64, p.z as f64],
            [guess.x, guess.y, tile_center_z],
            tile_half_extents,
        ) {
            return None;
        }
        let (pyr_min, pyr_max) = local_bbs.trans_search_range()?;
        let lo = [
            local_min[0].max(pyr_min[0]),
            local_min[1].max(pyr_min[1]),
            local_min[2].max(pyr_min[2]),
        ];
        let hi = [
            local_max[0].min(pyr_max[0]),
            local_max[1].min(pyr_max[1]),
            local_max[2].min(pyr_max[2]),
        ];
        if lo[0] > hi[0] || lo[1] > hi[1] || lo[2] > hi[2] {
            return None;
        }
        if !local_bbs.set_trans_search_range(lo, hi) {
            return None;
        }
        let scan_f32 = chunk_points_to_f32(scan_body);
        let rot = row_major_to_mat3(body_to_level);
        let cancel = self.global_localizer.cancel_flag();
        let res = local_bbs.localize_f32_with_progress(
            &scan_f32,
            rot,
            cancel.as_deref(),
            Some(&self.progress.bbs_permille),
        );
        let (gl_res, mut runner_ups) = bbs3d_result_to_candidates(res);
        append_stacked_floor_probes(&gl_res, &mut runner_ups, lo[2], hi[2], |p| {
            local_bbs.score_pose(&scan_f32, p)
        });
        Some((gl_res, runner_ups))
    }

    fn local_tile_half_extents(&self) -> [f32; 3] {
        let xy = DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[0]
            .min(self.cfg.chunk_load_radius_m)
            .max(10.0) as f32;
        let z = DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[2] as f32;
        [xy, xy, z]
    }

    fn local_tile_load_radius_m(&self) -> f64 {
        let half = self.local_tile_half_extents();
        (half[0] as f64)
            .hypot(half[1] as f64)
            .min(self.cfg.chunk_load_radius_m)
    }

    fn cache_active_prepared_chunk(&mut self, center: [f64; 3], has_z_crop: bool) {
        let Some((prepared, metadata)) = self.map_icp.prepared_target() else {
            return;
        };
        self.prepared_chunk_cache.insert(
            0,
            CachedPreparedChunk {
                center,
                has_z_crop,
                prepared,
                metadata,
            },
        );
        if self.prepared_chunk_cache.len() > MAX_PREPARED_CHUNK_CACHE {
            self.prepared_chunk_cache.truncate(MAX_PREPARED_CHUNK_CACHE);
        }
    }

    pub fn ensure_local_map_around(&mut self, x: f64, y: f64) -> Result<(), String> {
        self.ensure_local_map_around_impl(x, y, None)
    }

    pub fn ensure_local_map_around_xyz(&mut self, x: f64, y: f64, z: f64) -> Result<(), String> {
        self.ensure_local_map_around_impl(x, y, Some(z))
    }

    fn ensure_local_map_around_impl(
        &mut self,
        x: f64,
        y: f64,
        z: Option<f64>,
    ) -> Result<(), String> {
        let use_chunks = self.chunked && self.chunk_store.is_open();
        let use_direct_crop =
            !self.chunked && z.is_some() && self.direct_cloud.len() > LOCAL_CROP_POINT_THRESHOLD;
        if !use_chunks && !use_direct_crop {
            return Ok(());
        }

        let recenter_xy = self.cfg.recenter_distance_m;
        if let Some(active) = self.active_center {
            if chunk_covers_query(active, self.active_has_z_crop, x, y, z, recenter_xy) {
                return Ok(());
            }
        }

        if let Some(pos) = self.prepared_chunk_cache.iter().position(|entry| {
            chunk_covers_query(entry.center, entry.has_z_crop, x, y, z, recenter_xy)
        }) {
            let entry = self.prepared_chunk_cache.remove(pos);
            let center = entry.center;
            let has_z_crop = entry.has_z_crop;
            let prepared = Arc::clone(&entry.prepared);
            let metadata = entry.metadata;
            self.prepared_chunk_cache.insert(0, entry);
            self.map_icp.set_prepared_target(prepared, metadata)?;
            self.active_center = Some(center);
            self.active_has_z_crop = has_z_crop;
            return Ok(());
        }

        let half = self.local_tile_half_extents();
        if use_chunks {
            let load_r = if z.is_some() {
                self.local_tile_load_radius_m()
            } else {
                self.cfg.chunk_load_radius_m
            };
            let local_pts = self.chunk_store.load_radius(x, y, load_r);
            if local_pts.is_empty() {
                return Ok(());
            }
            let (center, has_z_crop) = if let Some(qz) = z {
                let c32 = [x as f32, y as f32, qz as f32];
                if self.map_icp.set_map_points_cropped(&local_pts, c32, half).is_ok() {
                    ([x, y, qz], true)
                } else {
                    self.map_icp.set_map_points(&local_pts)?;
                    ([x, y, 0.0], false)
                }
            } else {
                self.map_icp.set_map_points(&local_pts)?;
                ([x, y, 0.0], false)
            };
            self.active_center = Some(center);
            self.active_has_z_crop = has_z_crop;
            self.cache_active_prepared_chunk(center, has_z_crop);
            return Ok(());
        }

        if let Some(qz) = z {
            let c32 = [x as f32, y as f32, qz as f32];
            if self
                .map_icp
                .set_map_points_cropped(&self.direct_cloud, c32, half)
                .is_ok()
            {
                let center = [x, y, qz];
                self.active_center = Some(center);
                self.active_has_z_crop = true;
                self.cache_active_prepared_chunk(center, true);
            }
        }
        Ok(())
    }

    fn is_multi_floor_map(&self, scan_body: &[ChunkPoint], odom_lt: &LtSlamPose3d) -> bool {
        if !self.metadata.bounds_valid
            || !self.metadata.min_z.is_finite()
            || !self.metadata.max_z.is_finite()
        {
            return false;
        }
        let map_z_span = self.metadata.max_z - self.metadata.min_z;
        if map_z_span < MULTI_FLOOR_Z_SPAN_M {
            return false;
        }
        // Single-story rooms span ~2.5-3.5 m matching one scan's own vertical extent;
        // treat a map as multi-story when it extends >= 2.5 m beyond the scan's span
        // (or >= 4.5 m total, where stacked floors can coexist with an atrium/stairwell).
        let scan_z_span = scan_vertical_span_m(scan_body, odom_lt);
        map_z_span >= MULTI_FLOOR_TOTAL_Z_SPAN_M
            || (map_z_span - scan_z_span) >= MULTI_FLOOR_Z_SPAN_M
    }

    fn local_recovery_z_bounds(&self, guess_z: f64) -> (f64, f64) {
        let guess_lo = guess_z - LOCAL_RECOVERY_HALF_Z_M;
        let guess_hi = guess_z + LOCAL_RECOVERY_HALF_Z_M;
        if self.metadata.bounds_valid
            && self.metadata.min_z.is_finite()
            && self.metadata.max_z.is_finite()
            && self.metadata.max_z >= self.metadata.min_z
        {
            let margin = self.cfg.bbs3d.trans_search_margin.max(LOCAL_RECOVERY_HALF_Z_M);
            (
                (self.metadata.min_z - margin).min(guess_lo),
                (self.metadata.max_z + margin).max(guess_hi),
            )
        } else {
            (guess_lo, guess_hi)
        }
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

        let odom_lt = pose_to_lt(odom_body);
        if !refine_prediction {
            self.progress.reset();
            // On multi-story maps, verify the full Z column with ambiguity checking
            // rather than accepting a loose single verify_seed hit on the wrong floor.
            if self.global_localizer.available()
                && (self.global_localizer.has_map()
                    || self.global_localizer.bbs3d_config().is_some())
                && self.is_multi_floor_map(scan_body, &odom_lt)
            {
                return self.local_bbs3d_relocalize(scan_body, odom_body, guess_map_body);
            }
            self.progress.set(RELOC_PHASE_ICP_REFINE, 350);
        }
        let _ = self.ensure_local_map_around_xyz(
            guess_map_body.x,
            guess_map_body.y,
            guess_map_body.z,
        );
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
        let mut icp = if refine_prediction {
            self.map_icp.refine(icp_scan, &seed_mat, Some(gen))
        } else {
            self.progress.set(RELOC_PHASE_ICP_REFINE, 600);
            let res = self.map_icp.verify_seed(icp_scan, &seed_mat, Some(gen));
            self.progress.set(RELOC_PHASE_ICP_REFINE, 950);
            res
        };
        // Wide outdoor plazas may have only flat ground inside scan_max_range_m (e.g. 25 m)
        // while constraining buildings sit at 26..45 m; retry once at extended range.
        if refine_prediction
            && !icp.cancelled
            && filtered.is_some()
            && self.cfg.scan_max_range_m < OUTDOOR_FALLBACK_MAX_RANGE_M
            && is_degenerate_cov_trace(icp.pos_cov_trace)
        {
            let extended = filter_scan_by_range(scan_body, OUTDOOR_FALLBACK_MAX_RANGE_M);
            let fallback_scan = extended.as_deref().unwrap_or(scan_body);
            if fallback_scan.len() > icp_scan.len() {
                if self.active_has_z_crop {
                    if self.chunked && self.chunk_store.is_open() {
                        let _ = self.ensure_local_map_around(guess_map_body.x, guess_map_body.y);
                    } else if !self.direct_cloud.is_empty() {
                        let wide_half = [
                            OUTDOOR_FALLBACK_MAX_RANGE_M as f32,
                            OUTDOOR_FALLBACK_MAX_RANGE_M as f32,
                            DEFAULT_LOCAL_TILE_HALF_EXTENTS_M[2] as f32,
                        ];
                        let c32 = [
                            guess_map_body.x as f32,
                            guess_map_body.y as f32,
                            guess_map_body.z as f32,
                        ];
                        if self
                            .map_icp
                            .set_map_points_cropped(&self.direct_cloud, c32, wide_half)
                            .is_ok()
                        {
                            self.active_center = None;
                            self.active_has_z_crop = false;
                        }
                    }
                }
                let fallback_gen = self.map_icp.generation();
                let retry = self.map_icp.refine(fallback_scan, &seed_mat, Some(fallback_gen));
                if retry.cancelled || (retry.ok && !is_degenerate_cov_trace(retry.pos_cov_trace)) {
                    icp = retry;
                }
            }
        }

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
            // When explicit seeded ICP fails (e.g. LIO drift > 0.75 m capture window), try
            // bounded local BBS3D recovery around `guess +- [8, 8, 2] m` using a compact
            // on-demand `+- [28, 28, 12] m` local-tile pyramid (never forcing a full-map build).
            if !refine_prediction && self.global_localizer.available() {
                let local_outcome =
                    self.local_bbs3d_relocalize(scan_body, odom_body, guess_map_body);
                if local_outcome.cancelled || local_outcome.ok || local_outcome.ambiguous {
                    return local_outcome;
                }
            }
            return RelocalizeOutcome {
                engine: engine.to_owned(),
                message: icp.message.clone(),
                icp,
                ..RelocalizeOutcome::default()
            };
        }

        if refine_prediction {
            let max_mse = self.cfg.map_icp.seed_max_mse.max(self.cfg.global_max_fitness);
            let min_overlap = self.cfg.map_icp.seed_min_overlap_ratio.max(0.0);
            if !icp.fitness.is_finite()
                || (max_mse > 0.0 && icp.fitness > max_mse)
                || !icp.overlap_inlier_ratio.is_finite()
                || icp.overlap_inlier_ratio < min_overlap
            {
                return RelocalizeOutcome {
                    engine: engine.to_owned(),
                    message: "icp_quality_rejected".to_owned(),
                    icp,
                    ..RelocalizeOutcome::default()
                };
            }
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

    /// Bounded `+- [8, 8, 2] m` local BBS3D + ambiguity-checked 6-DoF ICP recovery around
    /// `guess_map_body`, skipping `verify_seed` when the caller already proved the guess is
    /// outside the local ICP basin.
    pub fn local_bbs3d_relocalize(
        &mut self,
        scan_body: &[ChunkPoint],
        odom_body: &Pose3d,
        guess_map_body: &Pose3d,
    ) -> RelocalizeOutcome {
        self.local_bbs3d_relocalize_bounded(
            scan_body,
            odom_body,
            guess_map_body,
            LOCAL_RECOVERY_HALF_XY_M,
        )
    }

    /// Bounded `+- [half_xy_m, half_xy_m, 2] m` local BBS3D + ambiguity-checked 6-DoF ICP
    /// recovery around `guess_map_body` (used by local recovery and GNSS-seeded localization).
    pub fn local_bbs3d_relocalize_bounded(
        &mut self,
        scan_body: &[ChunkPoint],
        odom_body: &Pose3d,
        guess_map_body: &Pose3d,
        half_xy_m: f64,
    ) -> RelocalizeOutcome {
        if !self.has_map() {
            return RelocalizeOutcome {
                engine: "local_bbs3d_gicp".to_owned(),
                message: "map_not_loaded".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }
        if !guess_map_body.is_finite() || !odom_body.is_finite() {
            return RelocalizeOutcome {
                engine: "local_bbs3d_gicp".to_owned(),
                message: "invalid_pose_input".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }
        if !self.global_localizer.available() {
            return RelocalizeOutcome {
                engine: "local_bbs3d_gicp".to_owned(),
                message: "global_localizer_unavailable".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }
        let half_xy = if half_xy_m.is_finite() {
            half_xy_m.clamp(4.0, 28.0)
        } else {
            LOCAL_RECOVERY_HALF_XY_M
        };
        let odom_lt = pose_to_lt(odom_body);
        let filtered = filter_scan_by_range(scan_body, self.cfg.scan_max_range_m);
        let icp_scan = filtered.as_deref().unwrap_or(scan_body);
        let (z_min, z_max) = self.local_recovery_z_bounds(guess_map_body.z);
        let local_min = [
            guess_map_body.x - half_xy,
            guess_map_body.y - half_xy,
            z_min,
        ];
        let local_max = [
            guess_map_body.x + half_xy,
            guess_map_body.y + half_xy,
            z_max,
        ];
        let body_to_level = body_to_gravity_frame(&odom_lt);
        self.progress.set(RELOC_PHASE_GLOBAL_SEARCH, 650);
        let local_search = if self.global_localizer.has_map() {
            self.global_localizer
                .localize_in_range_with_progress(
                    scan_body,
                    &body_to_level,
                    local_min,
                    local_max,
                    Some(&self.progress.bbs_permille),
                )
                .map(|(gl_res, mut runner_ups)| {
                    append_stacked_floor_probes(
                        &gl_res,
                        &mut runner_ups,
                        local_min[2],
                        local_max[2],
                        |p| self.global_localizer.score_pose(icp_scan, p),
                    );
                    (gl_res, runner_ups)
                })
        } else if self.global_localizer.bbs3d_config().is_some() {
            self.localize_local_tile_bbs3d(
                scan_body,
                &body_to_level,
                guess_map_body,
                local_min,
                local_max,
            )
        } else {
            None
        };
        let Some((gl_res, runner_ups)) = local_search else {
            return RelocalizeOutcome {
                engine: "local_bbs3d_gicp".to_owned(),
                message: "local_bbs3d_unavailable".to_owned(),
                ..RelocalizeOutcome::default()
            };
        };
        self.refine_global_candidates(
            icp_scan,
            &odom_lt,
            gl_res,
            &runner_ups,
            "local_bbs3d_gicp",
        )
    }

    fn passes_global_quality(&self, icp: &MapIcpResult) -> bool {
        let max_mse = if self.cfg.global_max_fitness.is_finite() && self.cfg.global_max_fitness > 0.0
        {
            self.cfg.global_max_fitness
        } else {
            self.cfg.map_icp.seed_max_mse.max(0.0)
        };
        let min_overlap = self
            .cfg
            .global_min_overlap
            .max(self.cfg.map_icp.seed_min_overlap_ratio.max(0.0));
        icp.ok
            && icp.converged
            && icp.fitness.is_finite()
            && icp.fitness >= 0.0
            && icp.fitness <= max_mse
            && icp.overlap_inlier_ratio.is_finite()
            && icp.overlap_inlier_ratio >= min_overlap
    }

    fn refine_global_candidates(
        &mut self,
        icp_scan: &[ChunkPoint],
        odom_lt: &LtSlamPose3d,
        gl_res: GlobalLocalizationResult,
        runner_ups: &[([f32; 16], f64)],
        engine: &str,
    ) -> RelocalizeOutcome {
        if self.map_icp.is_cancelled()
            || self
                .global_localizer
                .cancel_flag()
                .is_some_and(|f| f.load(Ordering::Acquire))
        {
            return RelocalizeOutcome {
                cancelled: true,
                engine: engine.to_owned(),
                message: "relocalization_cancelled".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }
        // Never accept an incomplete timed-out BBS3D search: the true pose and competing
        // floors/corridors may never have been visited before the deadline fired.
        if gl_res.timed_out || gl_res.message == "bbs3d_timeout_best_effort" {
            return RelocalizeOutcome {
                engine: engine.to_owned(),
                message: "global_localization_timed_out".to_owned(),
                ..RelocalizeOutcome::default()
            };
        }
        // Never invoke unguarded ICP refinement when BBS3D fails or reports zero/NaN score.
        if !gl_res.success
            || !gl_res.score_percentage.is_finite()
            || gl_res.score_percentage <= 0.0
        {
            return RelocalizeOutcome {
                engine: engine.to_owned(),
                message: if gl_res.message.is_empty() {
                    "global_localization_failed".to_owned()
                } else {
                    gl_res.message
                },
                ..RelocalizeOutcome::default()
            };
        }

        let mut guesses: Vec<[f32; 16]> = Vec::with_capacity(1 + runner_ups.len());
        guesses.push(gl_res.pose_col_major);
        for &(pose, score) in runner_ups {
            if score + BBS3D_RUNNER_UP_SCORE_MARGIN >= gl_res.score_percentage {
                guesses.push(pose);
            }
        }

        self.progress.set(RELOC_PHASE_ICP_REFINE, 900);
        let mut passing: Vec<MapIcpResult> = Vec::with_capacity(guesses.len());
        let mut first_icp = MapIcpResult::default();
        for (idx, guess) in guesses.iter().enumerate() {
            let guess_x = guess[12] as f64;
            let guess_y = guess[13] as f64;
            let guess_z = guess[14] as f64;
            let _ = self.ensure_local_map_around_xyz(guess_x, guess_y, guess_z);
            let gen = self.map_icp.generation();
            let refined = self.map_icp.refine(icp_scan, guess, Some(gen));
            if idx == 0 {
                first_icp = refined.clone();
            }
            if refined.cancelled {
                return RelocalizeOutcome {
                    cancelled: true,
                    engine: engine.to_owned(),
                    message: "relocalization_cancelled".to_owned(),
                    icp: refined,
                    ..RelocalizeOutcome::default()
                };
            }
            if self.passes_global_quality(&refined) {
                passing.push(refined);
            }
        }
        self.progress.set(RELOC_PHASE_ICP_REFINE, 970);

        if passing.is_empty() {
            return RelocalizeOutcome {
                engine: engine.to_owned(),
                message: "global_icp_quality_rejected".to_owned(),
                icp: first_icp,
                ..RelocalizeOutcome::default()
            };
        }

        passing.sort_by(|a, b| {
            let ov_diff = b.overlap_inlier_ratio - a.overlap_inlier_ratio;
            if ov_diff.abs() > 0.03 {
                b.overlap_inlier_ratio.total_cmp(&a.overlap_inlier_ratio)
            } else {
                a.fitness.total_cmp(&b.fitness)
            }
        });
        let best = passing[0].clone();
        for alt in &passing[1..] {
            if !poses_ambiguous_separated(&best.transform_col_major, &alt.transform_col_major) {
                continue;
            }
            let fitness_gap = (alt.fitness - best.fitness).abs();
            let overlap_gap = (alt.overlap_inlier_ratio - best.overlap_inlier_ratio).abs();
            let fitness_tol = 0.0005_f64.max(best.fitness * 0.5);
            let dz = ((best.transform_col_major[14] - alt.transform_col_major[14]) as f64).abs();
            let cross_floor_near_tie = dz >= CROSS_FLOOR_AMBIGUITY_MIN_DZ_M
                && alt.overlap_inlier_ratio >= CROSS_FLOOR_AMBIGUITY_MIN_OVERLAP
                && alt.fitness <= CROSS_FLOOR_AMBIGUITY_MAX_FITNESS
                && fitness_gap <= fitness_tol
                && overlap_gap <= CROSS_FLOOR_AMBIGUITY_OVERLAP_GAP;
            if (fitness_gap <= fitness_tol && overlap_gap <= 0.03) || cross_floor_near_tie {
                return RelocalizeOutcome {
                    ok: false,
                    cancelled: false,
                    ambiguous: true,
                    engine: engine.to_owned(),
                    message: "global_relocalize_ambiguous".to_owned(),
                    icp: best,
                    ..RelocalizeOutcome::default()
                };
            }
        }

        let (map_body_lt, map_odom_lt) = compose_map_odom(&best.transform_col_major, odom_lt);
        RelocalizeOutcome {
            ok: true,
            cancelled: false,
            ambiguous: false,
            engine: engine.to_owned(),
            message: "global_relocalized".to_owned(),
            map_body: lt_to_pose(map_body_lt),
            map_odom: lt_to_pose(map_odom_lt),
            icp: best,
        }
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
        // On multi-story maps, bypass Phase-1 short-circuit when Phase-2 BBS3D is available
        // so booting on Floor 2 never silently locks onto a similar Floor 1 lobby endpoint.
        let skip_phase1 =
            self.global_localizer.available() && self.is_multi_floor_map(scan_body, &odom_lt);
        let mut last_saved_icp = MapIcpResult::default();
        if !skip_phase1 && !self.saved_pose_candidates.is_empty() {
            let candidates = self.saved_pose_candidates.clone();
            let total_cands = candidates.len().max(1) as u32;
            self.progress.set(RELOC_PHASE_SAVED_POSE, 100);
            let mut evals = Vec::with_capacity(candidates.len());
            let mut icp_results = Vec::with_capacity(candidates.len());
            let can_prescreen =
                self.global_localizer.available() && self.global_localizer.has_map();

            for (cand_idx, cand) in candidates.iter().enumerate() {
                let seed_mat = with_measured_tilt(&pose_to_matrix(cand), &odom_lt);
                // Pre-screen endpoint with a <1 ms single-pose BBS3D voxel check before
                // rebuilding the local 200k-point MapIcp chunk neighborhood.
                if can_prescreen {
                    if let Some(pre_score) = self.global_localizer.score_pose(icp_scan, &seed_mat) {
                        if pre_score < PHASE1_PRESCREEN_MIN_SCORE {
                            self.progress.set(
                                RELOC_PHASE_SAVED_POSE,
                                100 + ((cand_idx as u32 + 1) * 100) / total_cands,
                            );
                            evals.push(LtSlamSavedCandidateEval {
                                map_body_col_major: seed_mat,
                                quality: -1.0,
                                status: LT_SLAM_CANDIDATE_FAILED,
                                _pad: [0; 7],
                            });
                            icp_results.push(MapIcpResult {
                                message: "prescreen_rejected".to_owned(),
                                ..MapIcpResult::default()
                            });
                            continue;
                        }
                    }
                }
                let _ = self.ensure_local_map_around_xyz(cand.x, cand.y, cand.z);
                let gen = self.map_icp.generation();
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
                    if !self.global_localizer.available() {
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

        // Phase 2: Explicit global relocalization lazily builds the full-map pyramid on demand.
        if self.global_localizer.available() && self.ensure_global_map_loaded() {
            self.progress.set(RELOC_PHASE_GLOBAL_SEARCH, 200);
            let body_to_level = body_to_gravity_frame(&odom_lt);
            let (gl_res, mut runner_ups) = self.global_localizer.localize_candidates_with_progress(
                scan_body,
                &body_to_level,
                Some(&self.progress.bbs_permille),
            );
            if self.is_multi_floor_map(icp_scan, &odom_lt) {
                let (z_min, z_max) = self.local_recovery_z_bounds(gl_res.pose_col_major[14] as f64);
                append_stacked_floor_probes(&gl_res, &mut runner_ups, z_min, z_max, |p| {
                    self.global_localizer.score_pose(icp_scan, p)
                });
            }
            return self.refine_global_candidates(
                icp_scan,
                &odom_lt,
                gl_res,
                &runner_ups,
                "bbs3d_gicp",
            );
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

    #[test]
    fn pcd_stamp_invalidates_loaded_map() {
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

        let mut reloc = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc.load_map(&dir).is_ok());
        assert!(reloc.matches_loaded_map(&dir));
        // load_map must stay lazy and skip building the full-map BBS3D pyramid.
        assert!(!reloc.global_localizer.has_map());

        fs::write(
            &pcd_path,
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 3\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 3\nDATA ascii\n0 0 0\n1 0 0\n2 0 0\n",
        )
        .unwrap();
        assert!(!reloc.matches_loaded_map(&dir));
        let _ = fs::remove_dir_all(&dir);
    }

    // Verify load_map skips eager full-map BBS3D build while lazy ensure_global_map_loaded
    // writes bbs3d.cache.bin, hits it on reload, and invalidates on rewrite.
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
        assert!(!reloc.global_localizer.has_map());
        assert!(!cache_path.is_file());
        assert!(reloc.ensure_global_map_loaded());
        assert!(cache_path.is_file());

        let mut reloc2 = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc2.load_map(&dir).is_ok());
        assert!(!reloc2.global_localizer.has_map());
        assert!(reloc2.ensure_global_map_loaded());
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

        // Rewrite map.pcd with different size so cache misses and regenerates lazily.
        pts.push(lingtu_map_core_rs::common::LtMapPointXyz {
            x: 5.0,
            y: 5.0,
            z: 1.0,
        });
        lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file(&pcd_path, &pts).unwrap();
        let mut reloc3 = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc3.load_map(&dir).is_ok());
        assert!(reloc3.ensure_global_map_loaded());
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

    fn build_room_cloud(z_off: f32, include_pillar: bool) -> Vec<ChunkPoint> {
        let mut pts = Vec::new();
        let step = 0.25_f32;
        let mut x = 0.0_f32;
        while x <= 8.0 + 1e-4 {
            let mut y = 0.0_f32;
            while y <= 6.0 + 1e-4 {
                pts.push(ChunkPoint { x, y, z: z_off, intensity: 1.0 });
                y += step;
            }
            let mut z = z_off;
            while z <= z_off + 2.5 + 1e-4 {
                pts.push(ChunkPoint { x, y: 0.0, z, intensity: 1.0 });
                pts.push(ChunkPoint { x, y: 6.0, z, intensity: 1.0 });
                z += step;
            }
            x += step;
        }
        let mut y = 0.0_f32;
        while y <= 6.0 + 1e-4 {
            let mut z = z_off;
            while z <= z_off + 2.5 + 1e-4 {
                pts.push(ChunkPoint { x: 0.0, y, z, intensity: 1.0 });
                pts.push(ChunkPoint { x: 8.0, y, z, intensity: 1.0 });
                z += step;
            }
            y += step;
        }
        if include_pillar {
            let mut px = 1.5_f32;
            while px <= 2.5 + 1e-4 {
                let mut z = z_off;
                while z <= z_off + 2.5 + 1e-4 {
                    pts.push(ChunkPoint { x: px, y: 1.5, z, intensity: 1.0 });
                    pts.push(ChunkPoint { x: px, y: 2.5, z, intensity: 1.0 });
                    z += step;
                }
                px += step;
            }
            let mut py = 1.5_f32;
            while py <= 2.5 + 1e-4 {
                let mut z = z_off;
                while z <= z_off + 2.5 + 1e-4 {
                    pts.push(ChunkPoint { x: 1.5, y: py, z, intensity: 1.0 });
                    pts.push(ChunkPoint { x: 2.5, y: py, z, intensity: 1.0 });
                    z += step;
                }
                py += step;
            }
        }
        pts
    }

    // Search-only config updates must preserve the built pyramid; pyramid-affecting updates rebuild.
    #[test]
    fn config_update_keeps_pyramid() {
        let mut bbs = Bbs3dGlobalLocalizer::new(Bbs3dConfig::indoor_field());
        let cloud = build_room_cloud(0.0, true);
        assert!(bbs.set_map(&cloud).is_ok());
        assert!(bbs.has_map());

        let mut search_only = Bbs3dConfig::indoor_field();
        search_only.timeout_ms = 5_000;
        search_only.score_threshold = 0.65;
        search_only.num_threads = 1;
        assert!(!bbs.update_bbs3d_config(&search_only));
        assert!(bbs.has_map());
        assert_eq!(bbs.bbs3d_config().unwrap().timeout_ms, 5_000);

        let mut pyramid_chg = search_only;
        pyramid_chg.min_level_res = 0.4;
        assert!(bbs.update_bbs3d_config(&pyramid_chg));
        assert!(!bbs.has_map());
    }

    // Identical stacked Floor 1 & Floor 2 must flag `ambiguous = true` instead of silent wrong-floor lock.
    #[test]
    fn global_flags_identical_floors() {
        let mut map = build_room_cloud(0.0, true);
        let floor1_len = map.len();
        map.extend(build_room_cloud(4.0, true));

        let mut cfg = NativeRelocalizerConfig::default();
        cfg.bbs3d = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 10.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut reloc = NativeRelocalizer::new(cfg);
        assert!(reloc.load_points(&map, Vec::new()).is_ok());

        let t_true = [4.0_f32, 3.0, 0.8];
        let scan: Vec<ChunkPoint> = map[..floor1_len]
            .iter()
            .map(|p| ChunkPoint {
                x: p.x - t_true[0],
                y: p.y - t_true[1],
                z: p.z - t_true[2],
                intensity: 1.0,
            })
            .collect();
        let outcome = reloc.global_relocalize(&scan, &Pose3d::default());
        assert!(
            !outcome.ok && outcome.ambiguous,
            "identical floors must report ambiguous=true, got ok={} amb={} msg={}",
            outcome.ok,
            outcome.ambiguous,
            outcome.message
        );
    }

    // Multi-story map with saved Floor 1 endpoint must bypass Phase-1 short-circuit and run
    // Phase-2 ambiguity verification instead of silently locking onto Floor 1.
    #[test]
    fn multi_floor_global_bypasses_phase1() {
        let mut map = build_room_cloud(0.0, true);
        let floor1_len = map.len();
        map.extend(build_room_cloud(4.0, true));

        let mut cfg = NativeRelocalizerConfig::default();
        cfg.bbs3d = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 10.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut reloc = NativeRelocalizer::new(cfg);
        let floor1_saved = Pose3d::translation(4.0, 3.0, 0.8);
        assert!(reloc.load_points(&map, vec![floor1_saved]).is_ok());

        // Robot actually boots on Floor 2 (identical geometry to Floor 1).
        let scan: Vec<ChunkPoint> = map[floor1_len..]
            .iter()
            .map(|p| ChunkPoint {
                x: p.x - 4.0,
                y: p.y - 3.0,
                z: p.z - 4.8,
                intensity: 1.0,
            })
            .collect();
        let outcome = reloc.global_relocalize(&scan, &Pose3d::default());
        assert!(
            !outcome.ok && outcome.ambiguous,
            "multi-floor boot must bypass Phase 1 and flag ambiguity, got engine={} ok={} amb={} msg={}",
            outcome.engine,
            outcome.ok,
            outcome.ambiguous,
            outcome.message
        );
        assert_eq!(outcome.engine, "bbs3d_gicp");
    }

    // Manual 2D click (z=0) on a multi-floor map searches the full Z column: recovers a
    // distinct Floor 2 at z=4.8 and flags ambiguity when Floor 1 & Floor 2 are identical.
    #[test]
    fn manual_2d_click_recovers_second_floor() {
        let bbs_cfg = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 10.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };

        // Case 1: Floor 1 (with pillar) + Floor 2 (distinct layout: pillar shifted to x=5..6).
        let mut distinct_map = build_room_cloud(0.0, true);
        let floor2_start = distinct_map.len();
        distinct_map.extend(build_room_cloud(4.0, false));
        let mut px = 5.0_f32;
        while px <= 6.0 + 1e-4 {
            let mut z = 4.0_f32;
            while z <= 6.5 + 1e-4 {
                distinct_map.push(ChunkPoint { x: px, y: 3.5, z, intensity: 1.0 });
                distinct_map.push(ChunkPoint { x: px, y: 4.5, z, intensity: 1.0 });
                z += 0.25;
            }
            px += 0.25;
        }
        let mut py = 3.5_f32;
        while py <= 4.5 + 1e-4 {
            let mut z = 4.0_f32;
            while z <= 6.5 + 1e-4 {
                distinct_map.push(ChunkPoint { x: 5.0, y: py, z, intensity: 1.0 });
                distinct_map.push(ChunkPoint { x: 6.0, y: py, z, intensity: 1.0 });
                z += 0.25;
            }
            py += 0.25;
        }

        let mut cfg = NativeRelocalizerConfig::default();
        cfg.bbs3d = bbs_cfg.clone();
        let mut reloc = NativeRelocalizer::new(cfg);
        assert!(reloc.load_points(&distinct_map, Vec::new()).is_ok());

        let floor2_scan: Vec<ChunkPoint> = distinct_map[floor2_start..]
            .iter()
            .map(|p| ChunkPoint {
                x: p.x - 4.0,
                y: p.y - 3.0,
                z: p.z - 4.8,
                intensity: 1.0,
            })
            .collect();
        // 2D web click puts guess at z=0.0 (4.8 m below the robot on Floor 2!).
        let click_2d = Pose3d::translation(4.2, 2.8, 0.0);
        let out = reloc.relocalize(&floor2_scan, &Pose3d::default(), &click_2d, false);
        assert!(out.ok, "2D click failed to recover Floor 2: engine={} msg={}", out.engine, out.message);
        assert!(
            (out.map_body.z - 4.8).abs() < 0.25,
            "expected Floor 2 z~4.8, got {:.3}",
            out.map_body.z
        );

        // Case 2: Identical floors must flag ambiguity on a 2D click instead of locking Floor 1.
        let mut ident_map = build_room_cloud(0.0, true);
        let f2_idx = ident_map.len();
        ident_map.extend(build_room_cloud(4.0, true));
        let mut cfg2 = NativeRelocalizerConfig::default();
        cfg2.bbs3d = bbs_cfg;
        let mut reloc2 = NativeRelocalizer::new(cfg2);
        assert!(reloc2.load_points(&ident_map, Vec::new()).is_ok());
        let ident_scan: Vec<ChunkPoint> = ident_map[f2_idx..]
            .iter()
            .map(|p| ChunkPoint {
                x: p.x - 4.0,
                y: p.y - 3.0,
                z: p.z - 4.8,
                intensity: 1.0,
            })
            .collect();
        let out2 = reloc2.relocalize(&ident_scan, &Pose3d::default(), &Pose3d::translation(4.0, 3.0, 0.8), false);
        assert!(
            !out2.ok && out2.ambiguous,
            "identical multi-floor 2D click must report ambiguous=true, got ok={} amb={} msg={}",
            out2.ok,
            out2.ambiguous,
            out2.message
        );
    }

    // Wide outdoor plaza where buildings sit at 30..36 m: 25 m filtered scan is flat-ground
    // degenerate, so refine_prediction retries once up to 45 m and recovers well-conditioned cov.
    #[test]
    fn outdoor_25m_truncation_fallback() {
        let mut map = Vec::new();
        // Flat plaza ground within [-6, 6] x [-6, 6] (inside 25 m, 0.25 m spacing
        // giving >= 9 neighbors within PreparedTargetCloud's 0.5 m PCA normal radius).
        let mut gx = -6.0_f32;
        while gx <= 6.0 + 1e-4 {
            let mut gy = -6.0_f32;
            while gy <= 6.0 + 1e-4 {
                map.push(ChunkPoint { x: gx, y: gy, z: 0.0, intensity: 1.0 });
                gy += 0.25;
            }
            gx += 0.25;
        }
        // Orthogonal building walls outside 25 m (at x = 32 m and y = 32 m, inside 45 m).
        let mut s = -4.0_f32;
        while s <= 4.0 + 1e-4 {
            let mut z = 0.0_f32;
            while z <= 3.0 + 1e-4 {
                map.push(ChunkPoint { x: 32.0, y: s, z, intensity: 1.0 });
                map.push(ChunkPoint { x: s, y: 32.0, z, intensity: 1.0 });
                z += 0.25;
            }
            s += 0.25;
        }

        let mut cfg = NativeRelocalizerConfig::default();
        cfg.scan_max_range_m = 25.0;
        let mut reloc = NativeRelocalizer::new(cfg);
        assert!(reloc.load_points(&map, Vec::new()).is_ok());

        // Confirm 25 m filtered scan alone is geometrically degenerate.
        let near_only = filter_scan_by_range(&map, 25.0).expect("near ground points");
        let seed_mat = pose_to_matrix(&LtSlamPose3d::default());
        let near_icp = reloc.map_icp().refine(&near_only, &seed_mat, None);
        assert!(
            is_degenerate_cov_trace(near_icp.pos_cov_trace),
            "expected degenerate 25 m plaza scan, got trace={}",
            near_icp.pos_cov_trace
        );

        let guess = Pose3d::translation(0.05, -0.04, 0.0);
        let outcome = reloc.relocalize(&map, &Pose3d::default(), &guess, true);
        assert!(outcome.ok, "outdoor 45 m fallback failed: {}", outcome.message);
        assert!(
            !is_degenerate_cov_trace(outcome.icp.pos_cov_trace),
            "expected well-conditioned pos_cov_trace after 45 m fallback, got {}",
            outcome.icp.pos_cov_trace
        );
    }

    // Seeded relocalize with >0.75 m drift recovers via on-demand local-tile BBS3D
    // (+-[8,8,2] m search inside +-[28,28,12] m tile) without eagerly building a full-map pyramid.
    #[test]
    fn bounded_local_bbs3d_recovers() {
        let map = build_room_cloud(0.0, true);
        let mut cfg = NativeRelocalizerConfig::default();
        cfg.bbs3d = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 10.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut reloc = NativeRelocalizer::new(cfg);
        assert!(reloc.load_points(&map, Vec::new()).is_ok());
        assert!(
            !reloc.global_localizer.has_map(),
            "load_points must skip eager full-map BBS3D pyramid build"
        );

        let t_true = [4.5_f64, 3.2, 0.8];
        let scan: Vec<ChunkPoint> = map
            .iter()
            .map(|p| ChunkPoint {
                x: p.x - t_true[0] as f32,
                y: p.y - t_true[1] as f32,
                z: p.z - t_true[2] as f32,
                intensity: 1.0,
            })
            .collect();
        // Drifted seed 5.7 m XY, 0.9 m Z, and 43 deg yaw off (well outside verify_seed's
        // +-[0.75, 0.75, 0.60] m / 15 deg window, inside +-[8, 8, 2] m local BBS3D recovery).
        let yaw_err = 0.75_f64;
        let mut drifted_guess =
            Pose3d::translation(t_true[0] - 4.5, t_true[1] + 3.5, t_true[2] + 0.9);
        drifted_guess.qz = (0.5 * yaw_err).sin();
        drifted_guess.qw = (0.5 * yaw_err).cos();
        let outcome = reloc.relocalize(&scan, &Pose3d::default(), &drifted_guess, false);
        assert!(
            outcome.ok,
            "bounded local BBS3D recovery failed: engine={} msg={}",
            outcome.engine,
            outcome.message
        );
        assert_eq!(outcome.engine, "local_bbs3d_gicp");
        let err = ((outcome.map_body.x - t_true[0]).powi(2)
            + (outcome.map_body.y - t_true[1]).powi(2)
            + (outcome.map_body.z - t_true[2]).powi(2))
        .sqrt();
        assert!(err < 0.15, "recovered pose error too high: {err:.3} m");
        assert!(
            !reloc.global_localizer.has_map(),
            "on-demand local-tile recovery must not trigger full-map pyramid build"
        );
    }

    // Zero-score or failed BBS3D result must never trigger unguarded MapIcp::refine false lock.
    #[test]
    fn zero_score_bbs3d_rejected() {
        let map = build_room_cloud(0.0, true);
        let mut reloc = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc.load_points(&map, Vec::new()).is_ok());

        let zero_score = GlobalLocalizationResult {
            success: true,
            timed_out: false,
            pose_col_major: IDENTITY_COL_MAJOR,
            score_percentage: 0.0,
            elapsed_ms: 1.0,
            message: "zero_score".to_owned(),
        };
        let odom = LtSlamPose3d::default();
        let out = reloc.refine_global_candidates(&map, &odom, zero_score, &[], "bbs3d_gicp");
        assert!(!out.ok, "score==0.0 BBS3D output must never be accepted");

        let failed = GlobalLocalizationResult {
            success: false,
            timed_out: false,
            pose_col_major: IDENTITY_COL_MAJOR,
            score_percentage: 0.0,
            elapsed_ms: 1.0,
            message: "bbs3d_no_match".to_owned(),
        };
        let out2 = reloc.refine_global_candidates(&map, &odom, failed, &[], "bbs3d_gicp");
        assert!(!out2.ok, "success==false BBS3D output must never be accepted");

        // Timed-out best-effort BBS3D must never silently lock onto an unproven partial search.
        let timed_out = GlobalLocalizationResult {
            success: true,
            timed_out: true,
            pose_col_major: IDENTITY_COL_MAJOR,
            score_percentage: 0.92,
            elapsed_ms: 15_000.0,
            message: "bbs3d_timeout_best_effort".to_owned(),
        };
        let out3 = reloc.refine_global_candidates(&map, &odom, timed_out, &[], "bbs3d_gicp");
        assert!(!out3.ok, "timed-out best-effort BBS3D must never be accepted");
        assert_eq!(out3.message, "global_localization_timed_out");
    }

    // Stacked identical 2-floor corridor where 10% transient clutter on Floor 1 lowers true
    // Floor 1 overlap from 1.00 to ~0.90 while empty Floor 2 scores ~0.95 must return ambiguous
    // rather than silently locking onto the wrong floor.
    #[test]
    fn stress_stacked_floor_clutter_marks_ambiguous() {
        let mut map = build_room_cloud(0.0, true);
        map.extend(build_room_cloud(4.0, true));
        let mut reloc = NativeRelocalizer::new(NativeRelocalizerConfig::default());
        assert!(reloc.load_points(&map, Vec::new()).is_ok());

        // Scan from Floor 1 (z=0.0) plus ~8% transient dynamic points (human/chair) absent from map.
        let mut scan = build_room_cloud(0.0, true);
        let extra = (scan.len() / 12).max(10);
        for k in 0..extra {
            let a = (k as f32) * 0.25;
            scan.push(ChunkPoint {
                x: 2.0 + 0.3 * a.cos(),
                y: 2.0 + 0.3 * a.sin(),
                z: 0.8 + (k % 5) as f32 * 0.15,
                intensity: 1.0,
            });
        }
        let mut f2_pose = IDENTITY_COL_MAJOR;
        f2_pose[14] = 4.0;
        let gl_res = GlobalLocalizationResult {
            success: true,
            timed_out: false,
            pose_col_major: f2_pose,
            score_percentage: 0.92,
            elapsed_ms: 100.0,
            message: "ok".to_owned(),
        };
        let odom = LtSlamPose3d::default();
        let out = reloc.refine_global_candidates(
            &scan,
            &odom,
            gl_res,
            &[(IDENTITY_COL_MAJOR, 0.88)],
            "local_bbs3d_gicp",
        );
        assert!(
            !out.ok && out.ambiguous,
            "stacked floor with 8% transient clutter must be flagged ambiguous, got ok={} amb={} msg={}",
            out.ok,
            out.ambiguous,
            out.message
        );
    }

    // Stacked-floor vertical Z probe must discover a competing floor (including 180 deg
    // reversed corridor) omitted by BBS3D's 8% margin, and stay a no-op on single-floor maps.
    #[test]
    fn stress_stacked_floor_probe_finds_hidden_floor() {
        let mut f2_pose = IDENTITY_COL_MAJOR;
        f2_pose[14] = 0.1;
        let best = GlobalLocalizationResult {
            success: true,
            timed_out: false,
            pose_col_major: f2_pose,
            score_percentage: 0.97,
            elapsed_ms: 50.0,
            message: "ok".to_owned(),
        };

        // 1. Single-floor Z span (< 4.5 m): no probes appended.
        let mut ru_single = Vec::new();
        append_stacked_floor_probes(&best, &mut ru_single, -0.5, 2.5, |_| Some(0.95));
        assert!(ru_single.is_empty());

        // 2. Multi-floor Z span with a 180-deg reversed match on 1F (z = -3.9): probe finds it!
        let mut ru_multi = Vec::new();
        append_stacked_floor_probes(&best, &mut ru_multi, -6.0, 4.0, |cand| {
            let z = cand[14] as f64;
            let flipped = cand[0] < -0.5 && cand[5] < -0.5 && cand[10] > 0.5;
            if (z - (-3.9)).abs() < 0.3 && flipped {
                Some(0.93)
            } else {
                Some(0.20)
            }
        });
        assert_eq!(ru_multi.len(), 1, "expected 1 stacked-floor probe candidate");
        assert!((ru_multi[0].0[14] as f64 - (-3.9)).abs() < 0.35);
        assert!(ru_multi[0].0[0] < -0.5 && ru_multi[0].0[10] > 0.5);

        // 3. When BBS3D already supplied a cross-floor runner-up within margin: no duplicate probe.
        let mut f1_pose = IDENTITY_COL_MAJOR;
        f1_pose[14] = -3.9;
        let mut ru_existing = vec![(f1_pose, 0.92)];
        append_stacked_floor_probes(&best, &mut ru_existing, -6.0, 4.0, |_| Some(0.99));
        assert_eq!(ru_existing.len(), 1);
    }

    // Phase-1 single-pose BBS3D pre-screen rejects distant poses.txt endpoints without
    // recentering/rebuilding the chunked local ICP map.
    #[test]
    fn phase1_prescreen_skips_distant() {
        let dir = std::env::temp_dir().join(format!(
            "lt_prescreen_{}_{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        let mut pts = Vec::new();
        for p in build_room_cloud(0.0, true) {
            pts.push(LtMapPointXyz { x: p.x, y: p.y, z: p.z });
        }
        // Second distinct room 80 m away (different tile).
        for p in build_room_cloud(0.0, false) {
            pts.push(LtMapPointXyz { x: p.x + 80.0, y: p.y, z: p.z });
        }
        let pcd_path = dir.join("map.pcd");
        lingtu_map_core_rs::pcd::write_binary_xyz_pcd_file(&pcd_path, &pts).unwrap();
        // poses.txt puts saved endpoint at (84, 3, 0.8) — 80 m away from our scan in room 0!
        fs::write(dir.join("poses.txt"), "0 84.0 3.0 0.8 1.0 0.0 0.0 0.0\n").unwrap();

        let mut cfg = NativeRelocalizerConfig::default();
        cfg.chunk_size_m = 20.0;
        cfg.chunk_load_radius_m = 25.0;
        cfg.min_points_for_chunking = 500;
        cfg.bbs3d = Bbs3dConfig {
            min_level_res: 0.5,
            max_level: 4,
            trans_search_margin: 1.0,
            roll_pitch_margin: 0.02,
            score_threshold: 0.80,
            source_voxel_size: 0.5,
            source_max_range: 10.0,
            timeout_ms: 15_000,
            num_threads: 2,
            ..Bbs3dConfig::default()
        };
        let mut reloc = NativeRelocalizer::new(cfg);
        assert!(reloc.load_map(&dir).is_ok());
        assert!(reloc.is_chunked());
        assert!(!reloc.global_localizer.has_map());
        assert!(reloc.ensure_global_map_loaded());
        // Pre-center local map on room 0 and record ICP map generation.
        assert!(reloc.ensure_local_map_around(4.0, 3.0).is_ok());
        let gen_before = reloc.map_icp().generation();

        // Scan at room 0 (x=4, y=3, z=0.8) has pillar + walls; endpoint at x=84 lacks pillar &
        // we shift scan in Z/X so endpoint at (84, 3, 0.8) fails pre-screen -> zero recenter to x=84!
        let scan: Vec<ChunkPoint> = build_room_cloud(0.0, true)
            .into_iter()
            .map(|p| ChunkPoint {
                x: p.x - 4.0,
                y: p.y - 3.0,
                z: p.z - 0.8,
                intensity: 1.0,
            })
            .collect();
        // Verify pre-screen score at (4, 3, 0.8) is high while at (40, 40, 0.8) is 0.0.
        let near_mat = pose_to_matrix(&LtSlamPose3d {
            x: 4.0,
            y: 3.0,
            z: 0.8,
            qw: 1.0,
            ..LtSlamPose3d::default()
        });
        let far_mat = pose_to_matrix(&LtSlamPose3d {
            x: 40.0,
            y: 40.0,
            z: 0.8,
            qw: 1.0,
            ..LtSlamPose3d::default()
        });
        assert!(reloc.global_localizer.score_pose(&scan, &near_mat).unwrap() > 0.85);
        assert!(reloc.global_localizer.score_pose(&scan, &far_mat).unwrap() < 0.05);

        // Replace poses.txt candidate with empty-space (40, 40, 0.8) and run global_relocalize:
        // Phase 1 must pre-screen it out WITHOUT recentering MapIcp (generation unchanged!).
        reloc.saved_pose_candidates = vec![LtSlamPose3d {
            x: 40.0,
            y: 40.0,
            z: 0.8,
            qw: 1.0,
            ..LtSlamPose3d::default()
        }];
        let outcome = reloc.global_relocalize(&scan, &Pose3d::default());
        assert!(outcome.ok, "global_relocalize failed: {}", outcome.message);
        assert_eq!(outcome.engine, "bbs3d_gicp");
        assert_eq!(
            reloc.map_icp().generation(),
            gen_before,
            "Phase-1 pre-screen should have skipped recentering to distant endpoint (40, 40)"
        );
        let _ = fs::remove_dir_all(&dir);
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
